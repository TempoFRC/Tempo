package com.tempo.internal;

import com.sun.jna.Native;
import com.sun.jna.NativeLibrary;
import java.io.File;
import java.io.IOException;
import java.io.InputStream;
import java.net.URISyntaxException;
import java.net.URL;
import java.nio.channels.FileChannel;
import java.nio.channels.FileLock;
import java.nio.channels.OverlappingFileLockException;
import java.nio.channels.SeekableByteChannel;
import java.nio.file.DirectoryStream;
import java.nio.file.Files;
import java.nio.file.LinkOption;
import java.nio.file.NoSuchFileException;
import java.nio.file.OpenOption;
import java.nio.file.Path;
import java.nio.file.SecureDirectoryStream;
import java.nio.file.StandardCopyOption;
import java.nio.file.StandardOpenOption;
import java.nio.file.attribute.PosixFileAttributeView;
import java.nio.file.attribute.PosixFileAttributes;
import java.nio.file.attribute.UserPrincipal;
import java.util.Set;

/**
 * Loads the {@code tempo_core} native library using the search order below.
 *
 * <h2>Search order</h2>
 * <ol>
 *   <li>{@code jna.library.path}, when it names a directory containing
 *       this platform's library. The property is set by whoever started the
 *       JVM and outranks the other two entries; it is how the Gradle test tasks
 *       and desk builds point at a freshly compiled Rust library.</li>
 *   <li>the native packaged in this JAR for this platform, staged to a
 *       private directory and put at the front of JNA's per-library search
 *       path.</li>
 *   <li>Whatever the system loader finds for the bare name.</li>
 * </ol>
 *
 * <p>step 2 exists because JNA reaches its JAR-extraction branch only after a
 * bare-name load has already failed, and a bare-name load resolves through
 * {@code LD_LIBRARY_PATH} and {@code ld.so.cache}. On a roboRIO, GradleRIO
 * deploys third-party natives into {@code /usr/local/frc/third-party/lib} and
 * chmods that tree 0777, so any account on the robot could drop a
 * {@code libtempo_core.so} there and have this process prefer it over the one
 * that shipped in the JAR. An ambient library also defeats
 * {@code verifyNativePackaging}: a robot with the C++ vendordep installed loads
 * the ambient copy and never touches the JAR's, and because JNA resolves
 * symbols lazily a mismatch surfaces as an {@link UnsatisfiedLinkError} on
 * some control tick mid-match rather than at boot.
 *
 * <p>the staged copy is removed when the JVM exits normally. A JVM that is
 * killed leaves it behind, and robot code is killed on every deploy and
 * restart, so each start also removes the staging directories of earlier JVMs
 * that no longer run ({@link #removeStaleStaging}). On a roboRIO the temp
 * directory is held in RAM and a copy is about 6 MB.
 *
 * <p>{@link TempoNative#INSTANCE} and {@link TempoNativeFast} both load
 * through here, so the order above holds whichever one a program touches
 * first, with no requirement to call {@link #ensureLoaded()} beforehand.
 *
 * <p>Call {@link #ensureLoaded()} early in robot init to move the load cost off
 * the first control tick and to surface a failure at a predictable moment. In
 * tests, JUnit's first access to {@code TempoNative.INSTANCE} triggers the same
 * load, so an explicit call adds nothing.
 */
public final class NativeLoader {

    private NativeLoader() {
        // static-only
    }

    /** the library name as JNA maps it: tempo_core.dll, libtempo_core.so, libtempo_core.dylib. */
    static final String LIBRARY_NAME = "tempo_core";

    private static volatile boolean loaded = false;

    /**
     * guards the search-path setup. This is a separate lock from the NativeLoader
     * class monitor: {@link #ensureLoaded()} holds that monitor while it
     * triggers TempoNative's class initializer, and that initializer calls
     * back in here; sharing one lock would let two threads deadlock, one
     * holding the monitor and waiting on the class-init lock while the other
     * holds the class-init lock and waits on the monitor.
     */
    private static final Object SEARCH_PATH_LOCK = new Object();

    private static boolean searchPathPrepared = false;

    /** what {@link #prepareSearchPath()} did, reported by the failure diagnostic. */
    private static volatile String stagingNote = "not attempted yet";

    /** the name every staging directory starts with. */
    static final String STAGING_PREFIX = "tempo-native";

    /**
     * the file in a staging directory that its JVM keeps locked while it runs.
     * The operating system drops the lock when the process ends, however it
     * ends, so a directory whose file can be locked belongs to no live JVM.
     */
    static final String STAGING_LOCK_NAME = "in-use.lock";

    /**
     * a staging directory changed more recently than this is never removed: its
     * JVM may be between creating it and locking its file.
     */
    static final long STAGING_GRACE_MS = 60_000;

    /** this JVM's hold on its staging directory; referenced so the lock lives as long as the JVM. */
    private static FileChannel stagingLockChannel;

    private static FileLock stagingLock;

    /**
     * Load the {@code tempo_core} native library. Calls after the first success
     * do nothing.
     *
     * @throws TempoLoadException if the native library cannot be loaded.
     *         the exception message lists the search paths that were tried
     *         and the platform Java is running on.
     */
    public static void ensureLoaded() {
        // a WPILib this artifact was not built for refuses here, on every call.
        WpilibVersionGuard.require();
        if (loaded) {
            return;
        }
        synchronized (NativeLoader.class) {
            if (loaded) {
                return;
            }
            try {
                // touching INSTANCE forces TempoNative's class init, which is
                // what runs loadTempoNative() below.
                TempoNative ignored = TempoNative.INSTANCE;
                loaded = true;
            } catch (TempoLoadException alreadyDiagnosed) {
                throw alreadyDiagnosed;
            } catch (UnsatisfiedLinkError cause) {
                throw new TempoLoadException(buildDiagnostic(cause), cause);
            } catch (ExceptionInInitializerError wrapped) {
                // the load throws from inside TempoNative's static
                // initializer, so the JVM hands back the wrapper.
                Throwable cause = wrapped.getCause();
                if (cause instanceof TempoLoadException) {
                    throw (TempoLoadException) cause;
                }
                if (cause instanceof com.tempo.TempoException) {
                    throw (com.tempo.TempoException) cause;
                }
                if (cause instanceof UnsatisfiedLinkError) {
                    throw new TempoLoadException(
                        buildDiagnostic((UnsatisfiedLinkError) cause), cause);
                }
                throw wrapped;
            }
        }
    }

    /**
     * load the JNA interface mapping. Called from {@link TempoNative}'s field
     * initializer so the search order is set before the library is opened, no
     * matter which class touches the native first.
     */
    static TempoNative loadTempoNative() {
        // this runs in TempoNative's initializer, where a throw would leave the class
        // unusable; a refused WPILib gets a stand-in that throws the refusal per call.
        String refused = WpilibVersionGuard.refusal();
        if (refused != null) {
            return refusedNative(refused);
        }
        prepareSearchPath();
        try {
            return Native.load(LIBRARY_NAME, TempoNative.class);
        } catch (UnsatisfiedLinkError cause) {
            throw new TempoLoadException(buildDiagnostic(cause), cause);
        }
    }

    /**
     * a {@link TempoNative} whose every method throws {@code refused} as a
     * {@link com.tempo.TempoException}; {@code Object} methods answer as for any object.
     */
    static TempoNative refusedNative(String refused) {
        return (TempoNative) java.lang.reflect.Proxy.newProxyInstance(
            TempoNative.class.getClassLoader(), new Class<?>[] {TempoNative.class},
            (proxy, method, args) -> {
                switch (method.getName()) {
                    case "toString":
                        if (method.getParameterCount() == 0) return "TempoNative (refused)";
                        break;
                    case "hashCode":
                        if (method.getParameterCount() == 0) return System.identityHashCode(proxy);
                        break;
                    case "equals":
                        if (method.getParameterCount() == 1) return proxy == args[0];
                        break;
                    default:
                        break;
                }
                throw new com.tempo.TempoException(refused);
            });
    }

    /**
     * the {@link NativeLibrary} the direct-mapped bindings register against,
     * with the same search order and the same failure message as the
     * interface mapping above.
     */
    static NativeLibrary nativeLibrary() {
        // prints a refusal when this is the first Tempo class to load; the direct-mapped
        // calls are the core's arithmetic and still register.
        WpilibVersionGuard.refusal();
        prepareSearchPath();
        try {
            return NativeLibrary.getInstance(LIBRARY_NAME);
        } catch (UnsatisfiedLinkError cause) {
            throw new TempoLoadException(buildDiagnostic(cause), cause);
        }
    }

    /**
     * Put the packaged native ahead of the system loader for {@code
     * tempo_core}. Idempotent, and must run before the first load attempt:
     * JNA caches its resolution per library name.
     */
    static void prepareSearchPath() {
        synchronized (SEARCH_PATH_LOCK) {
            if (searchPathPrepared) {
                return;
            }
            // set before doing the work: one attempt is enough, and a failure
            // here must degrade to JNA's own search rather than throwing on
            // every subsequent call.
            searchPathPrepared = true;

            String override = explicitOverrideDir();
            if (override != null) {
                // an explicit jna.library.path wins. JNA already searches it
                // before falling back to the bare-name load, so leaving its
                // order alone is what keeps that override on top: a custom
                // search path added here would be searched FIRST, ahead of it.
                stagingNote = "skipped, jna.library.path holds the library (" + override + ")";
                return;
            }
            try {
                String staged = stagePackagedNative();
                if (staged == null) {
                    stagingNote = "nothing packaged for " + expectedResourcePrefix();
                    return;
                }
                NativeLibrary.addSearchPath(LIBRARY_NAME, staged);
                stagingNote = "staged at " + staged;
            } catch (IOException | RuntimeException failure) {
                // not fatal on its own: JNA can still find the library, and if
                // it cannot, buildDiagnostic reports this as part of the story.
                stagingNote = "FAILED: " + failure;
            }
        }
    }

    /**
     * the library file name this platform's packaged native is stored under,
     * matching what the build writes into the JAR.
     */
    static String platformLibraryFileName() {
        if (com.sun.jna.Platform.isWindows()) {
            return "tempo_core.dll";
        }
        if (com.sun.jna.Platform.isMac()) {
            return "libtempo_core.dylib";
        }
        return "libtempo_core.so";
    }

    /**
     * The {@code jna.library.path} entry containing this platform's tempo_core,
     * or null if none does. An unset or stale path leaves the packaged library
     * ahead of the system loader.
     */
    static String explicitOverrideDir() {
        String property = System.getProperty("jna.library.path");
        if (property == null || property.isEmpty()) {
            return null;
        }
        String fileName = platformLibraryFileName();
        for (String entry : property.split(File.pathSeparator)) {
            if (entry.isEmpty()) {
                continue;
            }
            File candidate = new File(entry, fileName);
            if (candidate.isFile()) {
                return candidate.getParentFile().getAbsolutePath();
            }
        }
        return null;
    }

    /**
     * Make this JAR's native for the running platform available as a real
     * file under its real library name, and return the directory holding it,
     * or null when this JAR packages no native for this platform.
     */
    private static String stagePackagedNative() throws IOException {
        String fileName = platformLibraryFileName();
        String resource = "/" + expectedResourcePrefix() + "/" + fileName;
        URL url = NativeLoader.class.getResource(resource);
        if (url == null) {
            return null;
        }
        if ("file".equals(url.getProtocol())) {
            // exploded classpath (a Gradle test run, an IDE): the resource is
            // already a file with the right name, so point JNA at its
            // directory instead of copying it.
            try {
                File onDisk = new File(url.toURI());
                if (onDisk.isFile()) {
                    return onDisk.getParentFile().getAbsolutePath();
                }
            } catch (URISyntaxException notAPlainPath) {
                // Fall through to the copy below.
            }
        }
        // Inside a JAR. Files.createTempDirectory is 0700 on POSIX; staging into
        // a shared directory would reopen the world-writable hole this ordering
        // exists to close.
        Path dir = Files.createTempDirectory(STAGING_PREFIX);
        dir.toFile().deleteOnExit();
        holdStagingLock(dir);
        Path parent = dir.getParent();
        if (parent != null) {
            removeStaleStaging(parent, dir, System.currentTimeMillis());
        }
        Path target = dir.resolve(fileName);
        try (InputStream in = NativeLoader.class.getResourceAsStream(resource)) {
            if (in == null) {
                return null;
            }
            Files.copy(in, target, StandardCopyOption.REPLACE_EXISTING);
        }
        // Registered after the directory, and deleteOnExit runs last-in
        // first-out, so the file goes before the directory that holds it.
        target.toFile().deleteOnExit();
        return dir.toAbsolutePath().toString();
    }

    /**
     * Lock {@code dir}'s {@link #STAGING_LOCK_NAME} for the life of this JVM,
     * which tells a later JVM's {@link #removeStaleStaging} the directory is
     * in use. A failure leaves the directory unlocked: the load goes on, and a
     * later JVM may remove the directory once it is older than
     * {@link #STAGING_GRACE_MS}, after this JVM has opened the library.
     */
    private static void holdStagingLock(Path dir) {
        try {
            Path lockFile = dir.resolve(STAGING_LOCK_NAME);
            FileChannel channel = FileChannel.open(
                lockFile, StandardOpenOption.CREATE_NEW, StandardOpenOption.WRITE);
            lockFile.toFile().deleteOnExit();
            stagingLockChannel = channel;
            stagingLock = channel.tryLock();
        } catch (IOException | RuntimeException unlocked) {
            stagingLock = null;
        }
    }

    /** the files a staging directory holds: each platform's library name and the lock file. */
    private static final String[] STAGED_FILES = {
        "tempo_core.dll", "libtempo_core.so", "libtempo_core.dylib", STAGING_LOCK_NAME,
    };

    /**
     * Remove the staging directories in {@code parent} that no live JVM uses,
     * and return how many went. {@code own}, this JVM's, is left alone, and
     * so is every directory another user owns.
     *
     * <p>a directory is in use when it changed within
     * {@link #STAGING_GRACE_MS} of {@code nowMs}, or when its lock file is
     * locked by a running process, this one included. A directory with no lock
     * file (Tempo 1.0.0-rc.1.post29 and earlier staged without one) goes once
     * it is older than the grace period. A directory whose state cannot be
     * read is left alone. Only the files Tempo stages are deleted, by name.
     *
     * <p>the temp directory can be shared with other users, who could swap a
     * directory for a link between a check and a delete. Where the platform
     * opens directories by descriptor ({@link SecureDirectoryStream}), every
     * check and delete goes through the opened directory, which a swap cannot
     * redirect. Elsewhere the cleanup runs only where no other user can make
     * the swap: on a POSIX system when {@code parent} is sticky or writable
     * by its owner alone, and on other systems (Windows, whose temp directory
     * is per user) for directories this user owns. With neither safeguard
     * nothing is removed. No failure here reaches the load.
     */
    static int removeStaleStaging(Path parent, Path own, long nowMs) {
        try (DirectoryStream<Path> entries = Files.newDirectoryStream(parent, STAGING_PREFIX + "*")) {
            UserPrincipal self = Files.getOwner(own, LinkOption.NOFOLLOW_LINKS);
            if (entries instanceof SecureDirectoryStream) {
                return removeStaleByDescriptor((SecureDirectoryStream<Path>) entries, own, self, nowMs);
            }
            if (!swapProof(parent)) {
                return 0;
            }
            return removeStaleByPath(entries, own, self, nowMs);
        } catch (IOException | RuntimeException unreadable) {
            return 0;
        }
    }

    /** {@link #removeStaleStaging} through directories opened without following links. */
    static int removeStaleByDescriptor(
            SecureDirectoryStream<Path> parent, Path own, UserPrincipal self, long nowMs) {
        int removed = 0;
        for (Path entry : parent) {
            Path name = entry.getFileName();
            if (entry.equals(own) || name == null) {
                continue;
            }
            try (SecureDirectoryStream<Path> dir = parent.newDirectoryStream(name, LinkOption.NOFOLLOW_LINKS)) {
                PosixFileAttributes attributes =
                    dir.getFileAttributeView(PosixFileAttributeView.class).readAttributes();
                if (!attributes.owner().equals(self)
                        || young(attributes.lastModifiedTime().toMillis(), nowMs)
                        || lockedByDescriptor(dir)) {
                    continue;
                }
                for (String staged : STAGED_FILES) {
                    try {
                        dir.deleteFile(Path.of(staged));
                    } catch (NoSuchFileException absent) {
                        // not every platform's library is there
                    }
                }
            } catch (IOException | RuntimeException kept) {
                // a link, a plain file, a directory that cannot be read: left alone
                continue;
            }
            try {
                // fails on a directory that still holds something, and on a link
                parent.deleteDirectory(name);
                removed++;
            } catch (IOException | RuntimeException kept) {
                // it stays for a later start
            }
        }
        return removed;
    }

    private static boolean lockedByDescriptor(SecureDirectoryStream<Path> dir) throws IOException {
        Set<OpenOption> options = Set.of(StandardOpenOption.WRITE, LinkOption.NOFOLLOW_LINKS);
        try (SeekableByteChannel channel = dir.newByteChannel(Path.of(STAGING_LOCK_NAME), options)) {
            if (!(channel instanceof FileChannel)) {
                return true;
            }
            // closing the channel releases a lock taken here
            return ((FileChannel) channel).tryLock() == null;
        } catch (NoSuchFileException noLockFile) {
            return false;
        } catch (OverlappingFileLockException heldByThisJvm) {
            return true;
        }
    }

    /**
     * whether no other user can replace an entry of {@code parent} this user
     * owns: always on a system without POSIX permissions, where the entry's
     * owner is the check, and on a POSIX system when the directory is sticky
     * or neither group- nor world-writable.
     */
    static boolean swapProof(Path parent) {
        try {
            if (!parent.getFileSystem().supportedFileAttributeViews().contains("unix")) {
                return !parent.getFileSystem().supportedFileAttributeViews().contains("posix");
            }
            int mode = (Integer) Files.getAttribute(parent, "unix:mode");
            return (mode & 01000) != 0 || (mode & 0022) == 0;
        } catch (IOException | RuntimeException unknown) {
            return false;
        }
    }

    /** {@link #removeStaleStaging} by path, for a parent that is {@link #swapProof}. */
    static int removeStaleByPath(Iterable<Path> entries, Path own, UserPrincipal self, long nowMs) {
        int removed = 0;
        for (Path entry : entries) {
            try {
                if (entry.equals(own)
                        || !Files.isDirectory(entry, LinkOption.NOFOLLOW_LINKS)
                        || !Files.getOwner(entry, LinkOption.NOFOLLOW_LINKS).equals(self)
                        || young(Files.getLastModifiedTime(entry, LinkOption.NOFOLLOW_LINKS).toMillis(), nowMs)
                        || lockedByPath(entry.resolve(STAGING_LOCK_NAME))) {
                    continue;
                }
                for (String staged : STAGED_FILES) {
                    Files.deleteIfExists(entry.resolve(staged));
                }
                Files.delete(entry);
                removed++;
            } catch (IOException | RuntimeException kept) {
                // a file Windows still has mapped, or something else in the
                // directory: it stays for a later start
            }
        }
        return removed;
    }

    private static boolean lockedByPath(Path lockFile) throws IOException {
        if (!Files.exists(lockFile, LinkOption.NOFOLLOW_LINKS)) {
            return false;
        }
        if (!Files.isRegularFile(lockFile, LinkOption.NOFOLLOW_LINKS)) {
            return true;
        }
        try (FileChannel channel = FileChannel.open(lockFile, StandardOpenOption.WRITE)) {
            // closing the channel releases a lock taken here
            return channel.tryLock() == null;
        } catch (OverlappingFileLockException heldByThisJvm) {
            return true;
        }
    }

    /**
     * whether a directory last changed at {@code changedMs} is inside the
     * grace period. A robot's clock jumps when the driver station sets it, so
     * a time in the future is as old as one in the past.
     */
    private static boolean young(long changedMs, long nowMs) {
        return Math.abs(nowMs - changedMs) < STAGING_GRACE_MS;
    }

    /** the resource prefix of the one macOS native, a universal dylib with an arm64 and an x86-64 slice. */
    static final String MAC_RESOURCE_PREFIX = "darwin-universal";

    /**
     * the classpath resource prefix this JAR keeps the native for THIS
     * platform under (e.g. {@code linux-armel} on a roboRIO, {@code
     * win32-x86-64} on a Windows dev machine, {@code darwin-universal} on a
     * Mac).
     */
    static String expectedResourcePrefix() {
        return resourcePrefix(
            System.getProperty("os.name"), System.getProperty("os.arch"), com.sun.jna.Platform.RESOURCE_PREFIX);
    }

    /**
     * the resource prefix for a platform, from its {@code os.name} and {@code
     * os.arch} and the prefix JNA gives it. It is JNA's prefix everywhere but
     * macOS: JNA names {@code darwin-aarch64} and {@code darwin-x86-64}, and
     * the JAR holds one universal dylib that serves both, so storing it once
     * keeps the JAR a robot deploys about 5 MB smaller than storing it under
     * each. A Mac with another CPU keeps JNA's prefix, which holds nothing.
     */
    static String resourcePrefix(String osName, String osArch, String jnaPrefix) {
        String os = osName == null ? "" : osName.toLowerCase(java.util.Locale.ROOT);
        String arch = osArch == null ? "" : osArch.toLowerCase(java.util.Locale.ROOT);
        boolean mac = os.startsWith("mac") || os.contains("darwin");
        boolean universalSlice = arch.equals("aarch64") || arch.equals("arm64")
            || arch.equals("x86_64") || arch.equals("amd64");
        return mac && universalSlice ? MAC_RESOURCE_PREFIX : jnaPrefix;
    }

    /**
     * The tempo_core natives packaged in the running JAR/classpath,
     * as {@code prefix/filename} entries. Probes the JNA prefixes Tempo's
     * build can produce; an empty result means the JAR shipped with no
     * natives at all.
     */
    static java.util.List<String> packagedNatives() {
        String[] prefixes = {
            "win32-x86-64", "linux-x86-64", "linux-aarch64",
            MAC_RESOURCE_PREFIX, "darwin-x86-64", "darwin-aarch64", "linux-armel", "linux-arm",
        };
        String[] names = {"tempo_core.dll", "libtempo_core.so", "libtempo_core.dylib"};
        java.util.List<String> found = new java.util.ArrayList<>();
        for (String prefix : prefixes) {
            for (String name : names) {
                if (NativeLoader.class.getResource("/" + prefix + "/" + name) != null) {
                    found.add(prefix + "/" + name);
                }
            }
        }
        return found;
    }

    static String buildDiagnostic(UnsatisfiedLinkError cause) {
        String jnaPath = System.getProperty("jna.library.path", "(not set)");
        String javaPath = System.getProperty("java.library.path", "(not set)");
        String os = System.getProperty("os.name");
        String arch = System.getProperty("os.arch");
        String expected = expectedResourcePrefix();
        java.util.List<String> packaged = packagedNatives();

        // the JAR itself is missing this platform's native, so no path setting can
        // fix it; the message says that directly.
        boolean jarHasThisPlatform =
            packaged.stream().anyMatch(p -> p.startsWith(expected + "/"));
        String verdict = jarHasThisPlatform
            ? "This platform's native IS packaged; check the paths below (or a corrupt extract)."
            : "This JAR does NOT package a native for this platform. On a roboRIO or"
                + "\nSystemcore, that means the tempo-java JAR was built without the matching"
                + "\nrobot toolchain; rebuild and redeploy (publish refuses to ship such a"
                + "\nJAR unless the corresponding desk-only bypass flag is set).";

        return String.join("\n",
            "Failed to load tempo_core native library.",
            "",
            "Expected JNA resource prefix for this platform: " + expected,
            "Natives packaged in this JAR: " + (packaged.isEmpty() ? "NONE" : packaged),
            verdict,
            "",
            "Search order: jna.library.path when it holds this platform's library,",
            "then the native packaged in this JAR, then the system loader.",
            "  packaged native: " + stagingNote,
            "",
            "For desk builds: build the Rust library (cargo build --release",
            "--manifest-path rust/Cargo.toml) and ensure jna.library.path or",
            "java.library.path points at it.",
            "",
            "Robot JNA prefixes Tempo packages: linux-armel (roboRIO),",
            "linux-aarch64 (Systemcore). Desktop prefixes: win32-x86-64, linux-x86-64,",
            "linux-aarch64 and " + MAC_RESOURCE_PREFIX + " (macOS, one dylib for Apple silicon and Intel).",
            "",
            "Diagnostic information:",
            "  jna.library.path:  " + jnaPath,
            "  java.library.path: " + javaPath,
            "  OS:                " + os + " (" + arch + ")",
            "",
            "Underlying error: " + cause.getMessage());
    }

    /**
     * thrown when the native library cannot be loaded. Wraps the underlying
     * {@link UnsatisfiedLinkError} so the stack trace is preserved.
     */
    public static final class TempoLoadException extends RuntimeException {
        public TempoLoadException(String message, Throwable cause) {
            super(message, cause);
        }
    }
}
