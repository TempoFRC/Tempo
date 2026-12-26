package com.tempo.internal;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assumptions.assumeTrue;

import java.io.BufferedReader;
import java.io.IOException;
import java.io.InputStreamReader;
import java.nio.channels.FileChannel;
import java.nio.channels.FileLock;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.StandardOpenOption;
import java.nio.file.attribute.FileTime;
import java.util.List;
import java.util.concurrent.TimeUnit;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/**
 * the load-failure diagnostic names what a robot-side failure means: the JNA
 * resource prefix this platform needs, and the native libraries the JAR
 * packaged, so a missing linux-armel or linux-aarch64 native is stated outright
 * instead of being inferred from a generic UnsatisfiedLinkError.
 *
 * <p>the staged copy of the native is cleaned up by the next JVM: a directory
 * a killed JVM left goes, and one a running JVM holds stays.
 */
class NativeLoaderTest {

    private static final long HOUR_MS = 3_600_000L;

    /** a staging directory as a JVM leaves it: the library, a lock file when {@code lockFile}, last changed {@code ageMs} ago. */
    private static Path staged(Path parent, String suffix, boolean lockFile, long ageMs) throws IOException {
        Path dir = Files.createDirectory(parent.resolve(NativeLoader.STAGING_PREFIX + suffix));
        Files.write(dir.resolve(NativeLoader.platformLibraryFileName()), new byte[] {1, 2, 3});
        if (lockFile) {
            Files.createFile(dir.resolve(NativeLoader.STAGING_LOCK_NAME));
        }
        Files.setLastModifiedTime(dir, FileTime.fromMillis(System.currentTimeMillis() - ageMs));
        return dir;
    }

    @Test
    void aStartRemovesTheStagingDirectoriesNoLiveJvmUses(@TempDir Path tmp) throws IOException {
        Path own = staged(tmp, "-own", true, HOUR_MS);
        Path killed = staged(tmp, "-killed", true, HOUR_MS);
        Path fromOlderTempo = staged(tmp, "-older", false, HOUR_MS);
        Path clockJumped = staged(tmp, "-future", true, -HOUR_MS);
        Path justCreated = staged(tmp, "-young", false, 0);
        Path held = staged(tmp, "-held", true, HOUR_MS);
        Path withAStranger = staged(tmp, "-stranger", true, HOUR_MS);
        Files.write(withAStranger.resolve("notes.txt"), new byte[] {7});
        Files.setLastModifiedTime(withAStranger, FileTime.fromMillis(System.currentTimeMillis() - HOUR_MS));
        Path plainFile = Files.createFile(tmp.resolve(NativeLoader.STAGING_PREFIX + "-file"));
        Path unrelated = Files.createDirectory(tmp.resolve("someone-else"));

        try (FileChannel channel = FileChannel.open(
                    held.resolve(NativeLoader.STAGING_LOCK_NAME), StandardOpenOption.WRITE);
                FileLock lock = channel.lock()) {
            int removed = NativeLoader.removeStaleStaging(tmp, own, System.currentTimeMillis());
            assertEquals(3, removed, "the killed JVM's, the older Tempo's and the clock-jumped one");
        }
        assertFalse(Files.exists(killed), "a directory whose lock is free belongs to no live JVM");
        assertFalse(Files.exists(fromOlderTempo), "a directory with no lock file, an hour old");
        assertFalse(Files.exists(clockJumped), "a time in the future is as old as one in the past");
        assertTrue(Files.exists(own.resolve(NativeLoader.platformLibraryFileName())), "this JVM's own");
        assertTrue(Files.exists(justCreated.resolve(NativeLoader.platformLibraryFileName())),
                "a directory just created may not hold its lock yet");
        assertTrue(Files.exists(held.resolve(NativeLoader.platformLibraryFileName())),
                "a directory whose lock is held is in use");
        assertTrue(Files.exists(withAStranger.resolve("notes.txt")), "only the staged files are deleted");
        assertTrue(Files.exists(plainFile) && Files.exists(unrelated));
    }

    private static boolean posix(Path dir) {
        return dir.getFileSystem().supportedFileAttributeViews().contains("unix");
    }

    @Test
    void theCleanupFollowsNoLinkOutOfTheTempDirectory(@TempDir Path tmp, @TempDir Path elsewhere)
            throws IOException {
        assumeTrue(posix(tmp));
        Path own = staged(tmp, "-own", true, HOUR_MS);
        // someone else's directory and file, old enough to remove if they were reached
        Path victimDir = staged(elsewhere, "-victim", true, HOUR_MS);
        Path victimFile = Files.write(elsewhere.resolve("keep.so"), new byte[] {9});
        // a link under a staging name, and a staging directory whose library is a link
        Path link = Files.createSymbolicLink(tmp.resolve(NativeLoader.STAGING_PREFIX + "-link"), victimDir);
        Path holdsALink = Files.createDirectory(tmp.resolve(NativeLoader.STAGING_PREFIX + "-holds-a-link"));
        Files.createSymbolicLink(holdsALink.resolve(NativeLoader.platformLibraryFileName()), victimFile);
        Files.setLastModifiedTime(holdsALink, FileTime.fromMillis(System.currentTimeMillis() - HOUR_MS));

        assertEquals(1, NativeLoader.removeStaleStaging(tmp, own, System.currentTimeMillis()));

        assertTrue(Files.exists(victimDir.resolve(NativeLoader.platformLibraryFileName())),
                "a link under a staging name is not followed");
        assertTrue(Files.exists(victimDir.resolve(NativeLoader.STAGING_LOCK_NAME)));
        assertTrue(Files.isSymbolicLink(link), "and is left where it is");
        assertFalse(Files.exists(holdsALink), "a staged name that is a link is unlinked");
        assertTrue(Files.exists(victimFile), "and its target is untouched");
    }

    @Test
    void withoutDirectoryDescriptorsTheCleanupRunsOnlyWhereNoOtherUserCanSwapAnEntry(@TempDir Path tmp)
            throws IOException {
        assumeTrue(posix(tmp));
        Path own = staged(tmp, "-own", true, HOUR_MS);
        Path killed = staged(tmp, "-killed", true, HOUR_MS);
        Path young = staged(tmp, "-young", true, 0);
        Path link = Files.createSymbolicLink(tmp.resolve(NativeLoader.STAGING_PREFIX + "-link"), own);

        Files.setAttribute(tmp, "unix:mode", 0777);
        assertFalse(NativeLoader.swapProof(tmp), "world-writable and not sticky: anyone can swap an entry");
        Files.setAttribute(tmp, "unix:mode", 01777);
        assertTrue(NativeLoader.swapProof(tmp), "sticky, as /tmp is");
        Files.setAttribute(tmp, "unix:mode", 0700);
        assertTrue(NativeLoader.swapProof(tmp), "writable by its owner alone");

        try (java.nio.file.DirectoryStream<Path> entries =
                Files.newDirectoryStream(tmp, NativeLoader.STAGING_PREFIX + "*")) {
            assertEquals(1, NativeLoader.removeStaleByPath(
                    entries, own, Files.getOwner(own), System.currentTimeMillis()));
        }
        assertFalse(Files.exists(killed));
        assertTrue(Files.exists(young) && Files.isSymbolicLink(link));
        assertTrue(Files.exists(own.resolve(NativeLoader.platformLibraryFileName())));
    }

    /** holds a staging directory's lock the way a robot program's JVM does, until it is killed. */
    public static final class LockHolder {
        public static void main(String[] args) throws Exception {
            try (FileChannel channel = FileChannel.open(Path.of(args[0]), StandardOpenOption.WRITE);
                    FileLock lock = channel.lock()) {
                System.out.println("locked");
                System.out.flush();
                Thread.sleep(600_000);
            }
        }
    }

    @Test
    void aSecondJvmKeepsItsStagingDirectoryUntilItIsKilled(@TempDir Path tmp) throws Exception {
        Path own = staged(tmp, "-own", true, HOUR_MS);
        Path other = staged(tmp, "-other", true, HOUR_MS);
        Path library = other.resolve(NativeLoader.platformLibraryFileName());
        ProcessBuilder builder = new ProcessBuilder(
                    Path.of(System.getProperty("java.home"), "bin", "java").toString(),
                    "-cp", System.getProperty("java.class.path"),
                    LockHolder.class.getName(),
                    other.resolve(NativeLoader.STAGING_LOCK_NAME).toString())
                .redirectErrorStream(true);
        // a JVM started with any of these prints a "Picked up" line ahead of "locked"
        builder.environment().keySet().removeAll(
                List.of("JAVA_TOOL_OPTIONS", "JDK_JAVA_OPTIONS", "_JAVA_OPTIONS"));
        Process jvm = builder.start();
        try {
            BufferedReader out = new BufferedReader(new InputStreamReader(jvm.getInputStream()));
            assertEquals("locked", out.readLine());
            assertEquals(0, NativeLoader.removeStaleStaging(tmp, own, System.currentTimeMillis()));
            assertTrue(Files.exists(library), "the other JVM is running");
        } finally {
            // killed with no shutdown hook, as robot code is on a deploy
            jvm.destroyForcibly();
        }
        assertTrue(jvm.waitFor(30, TimeUnit.SECONDS));
        assertEquals(1, NativeLoader.removeStaleStaging(tmp, own, System.currentTimeMillis()));
        assertFalse(Files.exists(other), "the killed JVM's directory goes at the next start");
    }

    @Test
    void packagedNativesFindsTheHostLibraryOnTheClasspath() {
        List<String> packaged = NativeLoader.packagedNatives();
        // the test classpath carries the same resources the JAR ships; the host
        // native must be there (tests load it), under JNA's prefix layout.
        assertFalse(packaged.isEmpty(), "no packaged natives found on the classpath");
        assertTrue(
                packaged.stream().anyMatch(p -> p.contains("tempo_core")),
                "expected a tempo_core native, got: " + packaged);
        assertTrue(
                packaged.stream().anyMatch(p -> p.startsWith(NativeLoader.expectedResourcePrefix() + "/")),
                "expected a native under this platform's prefix "
                        + NativeLoader.expectedResourcePrefix()
                        + ", got: "
                        + packaged);
    }

    @Test
    void aMacReadsTheOneUniversalNativeOnAppleSiliconAndOnIntel() {
        // os.name and os.arch as each JVM reports them, and JNA's prefix there
        assertEquals("darwin-universal", NativeLoader.resourcePrefix("Mac OS X", "aarch64", "darwin-aarch64"));
        assertEquals("darwin-universal", NativeLoader.resourcePrefix("Mac OS X", "x86_64", "darwin-x86-64"));
        assertEquals("darwin-universal", NativeLoader.resourcePrefix("Darwin", "arm64", "darwin-aarch64"));
        assertEquals("darwin-universal", NativeLoader.resourcePrefix("Mac OS X", "amd64", "darwin-x86-64"));
        // a CPU the dylib has no slice for keeps JNA's prefix, which the JAR does not hold
        assertEquals("darwin-ppc", NativeLoader.resourcePrefix("Mac OS X", "ppc", "darwin-ppc"));
    }

    @Test
    void everyOtherPlatformKeepsTheJnaPrefix() {
        assertEquals("linux-armel", NativeLoader.resourcePrefix("Linux", "arm", "linux-armel"));
        assertEquals("linux-aarch64", NativeLoader.resourcePrefix("Linux", "aarch64", "linux-aarch64"));
        assertEquals("linux-x86-64", NativeLoader.resourcePrefix("Linux", "amd64", "linux-x86-64"));
        assertEquals("win32-x86-64", NativeLoader.resourcePrefix("Windows 11", "amd64", "win32-x86-64"));
        assertEquals("linux-x86-64", NativeLoader.resourcePrefix(null, null, "linux-x86-64"));
        assertEquals(
                NativeLoader.resourcePrefix(
                        System.getProperty("os.name"), System.getProperty("os.arch"),
                        com.sun.jna.Platform.RESOURCE_PREFIX),
                NativeLoader.expectedResourcePrefix());
    }

    @Test
    void theMacNativeIsOneOfThePrefixesTheDiagnosticLooksUnder() {
        String msg = NativeLoader.buildDiagnostic(new UnsatisfiedLinkError("test-cause"));
        assertTrue(msg.contains("darwin-universal"), msg);
        // a classpath that carries the dylib lists it; the JAR does, a desk build's test classpath may not
        boolean packaged = NativeLoader.class.getResource("/darwin-universal/libtempo_core.dylib") != null;
        assertEquals(packaged,
                NativeLoader.packagedNatives().contains("darwin-universal/libtempo_core.dylib"));
    }

    @Test
    void diagnosticNamesTheExpectedPrefixAndThePackagedNatives() {
        String msg = NativeLoader.buildDiagnostic(new UnsatisfiedLinkError("test-cause"));
        assertTrue(
                msg.contains(NativeLoader.expectedResourcePrefix()),
                "diagnostic must name this platform's JNA resource prefix:\n" + msg);
        assertTrue(
                msg.contains("Natives packaged in this JAR"),
                "diagnostic must list what the JAR actually ships:\n" + msg);
        assertTrue(msg.contains("test-cause"), "diagnostic must keep the underlying error:\n" + msg);
        assertTrue(msg.contains("roboRIO"), "diagnostic must name the roboRIO robot target:\n" + msg);
        assertTrue(msg.contains("Systemcore"), "diagnostic must name the Systemcore robot target:\n" + msg);
        assertTrue(msg.contains("linux-armel"), "diagnostic must name the roboRIO JNA prefix:\n" + msg);
        assertTrue(msg.contains("linux-aarch64"), "diagnostic must name the Systemcore JNA prefix:\n" + msg);
    }
}
