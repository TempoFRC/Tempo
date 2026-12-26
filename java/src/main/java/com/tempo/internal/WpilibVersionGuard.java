package com.tempo.internal;

import java.io.IOException;
import java.io.InputStream;
import java.lang.reflect.Method;
import java.util.ArrayList;
import java.util.List;
import java.util.Properties;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/**
 * Compares the WPILib version this artifact was compiled against with the one the
 * robot runs, before Tempo's first native call.
 *
 * <p>Each Tempo artifact calls the WPILib API of one version. WPILib 2027's alphas
 * change that API between releases (alpha-7 renamed the command interruption
 * constants, made C++'s {@code Translation2d::Angle()} return an optional, and
 * changed the C signature of {@code HAL_SendError}), so an artifact running against
 * another alpha fails with a linkage error at whatever moment first reaches a changed
 * member, which can be the middle of an auto. A mismatch is reported once, as an
 * error on the Driver Station and a line on stdout naming both versions and the
 * fix, and every later check throws {@link com.tempo.TempoException} with the
 * same text, so no Tempo route ever starts against the wrong API. The versions are
 * fixed when the robot program is built, so the refusal shows on the first boot
 * or simulation run, not first in a match.
 *
 * <p>A release runs on that release and every later release of the same year:
 * WPILib keeps a season's API compatible across its point releases, and a later
 * one only adds to it, while an earlier one can lack what this artifact calls. A
 * pre-release matches only the same pre-release. From WPILib 2027's first beta a
 * version is {@code <year>.<image>-<major>.<minor>} with a stage name that carries no
 * compatibility ({@code 2027.1-1.0-beta}): an artifact runs on the same year, image and
 * major version from its own minor version up, which is WPILib's rule for vendordeps
 * with the lower bound added. A development build
 * ({@code 2027.0.0-alpha-7-120-g985dea119}) is checked as the release it follows
 * and prints a one-line note. A local WPILib build ({@code 2027.424242.0.0}) names
 * no release; it prints a note and runs unchecked within its year. A running
 * version that cannot be read prints a note and skips the check. A JVM without
 * WPILib on the classpath, such as a desk tool, has nothing to check.
 *
 * <p>The refusal never throws inside a class initializer. {@link NativeLoader}
 * hands {@link TempoNative#INSTANCE} a stand-in whose every call throws the
 * refusal, so whichever Tempo class first reaches the core, through a config
 * builder or a pose helper, gets the same {@link com.tempo.TempoException} on that
 * call and every later one instead of an {@link ExceptionInInitializerError}.
 * {@link TempoNativeFast} still registers: its calls are the core's arithmetic,
 * which calls no WPILib, and no route reaches them without first building a
 * runtime through {@code TempoNative}.
 *
 * <p>The rules and every message are pinned by
 * {@code tests/fixtures/api/wpilibVersionGuard.json}, which the C++ adapter's
 * check reads too.
 */
public final class WpilibVersionGuard {

    private WpilibVersionGuard() {}

    /** the classpath resource the build writes; see {@code writeWpilibBuildInfo}. */
    static final String BUILD_INFO = "/com/tempo/internal/wpilib-build.properties";

    /**
     * where each WPILib line keeps its version constant. The constant is a
     * compile-time String, so a direct field read would be inlined as the version
     * this artifact was compiled against; it is read reflectively instead. A 2026
     * artifact reads the first name and, on a WPILib 2027 robot, the second. The 2027
     * translation rewrites the first name to the second, so a 2027 artifact reads
     * that one twice and cannot see a 2026 WPILib, whose packages it cannot link to
     * anyway.
     */
    private static final String[] VERSION_CLASSES = {
        "edu.wpi.first.wpilibj.util.WPILibVersion",
        "org.wpilib.system.WPILibVersion",
    };

    /** Driver Station error reporters, 2027 first; each takes (String, boolean). */
    private static final String[] ERROR_REPORTERS = {
        "org.wpilib.driverstation.DriverStationErrors",
        "edu.wpi.first.wpilibj.DriverStation",
    };

    /** the outcome of one comparison. */
    public enum Outcome {
        /** the versions match; nothing is printed. */
        MATCH,
        /** the versions match through a development build; the message is printed. */
        NOTE,
        /** the versions differ; the message is an error and Tempo refuses to run. */
        MISMATCH,
        /** a version cannot be read; the message is printed and Tempo runs unchecked. */
        UNREADABLE,
    }

    /** a comparison's outcome and its text, null for {@link Outcome#MATCH}. */
    public record Verdict(Outcome kind, String message) {}

    /** a WPILib version that a Tempo artifact exists for, and the vendordep that installs it. */
    public record Line(String version, String vendordep) {}

    /**
     * a parsed version: the release it names, in WPILib's spelling, and whether the
     * text names commits after that release. A local WPILib build carries minor
     * version {@value #LOCAL_MINOR} and is a development build.
     *
     * <p>{@code image} is the SystemCore image version of a {@code 2027.1-1.0-beta}
     * spelling, whose major and minor versions are {@code minor} and {@code patch}, and
     * {@value #NO_IMAGE} for every other spelling.
     */
    public record Version(int year, int image, int minor, int patch, String preKind,
            int preNumber, boolean devBuild) {

        /** the release in WPILib's spelling, e.g. {@code 2027.0.0-alpha-7}. */
        public String release() {
            if (image != NO_IMAGE) {
                return year + "." + image + "-" + minor + "." + patch
                    + (preKind == null ? "" : "-" + preKind);
            }
            String base = year + "." + minor + "." + patch;
            return preKind == null ? base : base + "-" + preKind + "-" + preNumber;
        }

        /** whether this is a local WPILib build, which names no release. */
        public boolean localBuild() {
            return minor == LOCAL_MINOR;
        }

        /** whether an artifact built for {@code this} runs on {@code running}. */
        boolean runsOn(Version running) {
            if (year != running.year || image != running.image) {
                return false;
            }
            if (image != NO_IMAGE) {
                return minor == running.minor && running.patch >= patch;
            }
            if (preKind == null && running.preKind == null) {
                return running.minor > minor || (running.minor == minor && running.patch >= patch);
            }
            return minor == running.minor && patch == running.patch
                && java.util.Objects.equals(preKind, running.preKind)
                && preNumber == running.preNumber;
        }
    }

    /** the minor version WPILib's build gives a local, untagged build. */
    static final int LOCAL_MINOR = 424242;

    /** {@link Version#image} of a version whose spelling names no SystemCore image. */
    static final int NO_IMAGE = 0;

    // 2027.424242.0.0: a local WPILib build, with anything after it.
    private static final Pattern LOCAL = Pattern.compile(
        "(\\d{4})\\.424242\\.(\\d+)(?:\\.\\d+)?(?:[-+.].*)?");
    // 2027.0.0-alpha-7, then an optional git-describe suffix and -dirty.
    private static final Pattern WPILIB = Pattern.compile(
        "(\\d{4})\\.(\\d+)\\.(\\d+)(?:-(alpha|beta|rc)-(\\d+))?(-\\d+-g[0-9a-f]+)?(-dirty)?");
    // 2027.1-1.0-beta: year.image-major.minor and the stage, then the same suffixes.
    private static final Pattern IMAGE = Pattern.compile(
        "(\\d{4})\\.([1-9]\\d*)-([1-9]\\d*)\\.(\\d+)(?:-(alpha|beta|rc))?(-\\d+-g[0-9a-f]+)?(-dirty)?");
    // RobotPy's PEP 440 spelling: 2027.0.0a7, 2027.0.0a6.post1, 2026.2.1.1.
    private static final Pattern ROBOTPY = Pattern.compile(
        "(\\d{4})\\.(\\d+)\\.(\\d+)(?:(a|b|rc)(\\d+)|\\.\\d+)?(?:\\.post\\d+)?");

    /** the version {@code text} names, or null when it is not a version. */
    public static Version parse(String text) {
        if (text == null) {
            return null;
        }
        Matcher m = LOCAL.matcher(text);
        if (m.matches()) {
            return new Version(Integer.parseInt(m.group(1)), NO_IMAGE, LOCAL_MINOR,
                Integer.parseInt(m.group(2)), null, 0, true);
        }
        m = IMAGE.matcher(text);
        if (m.matches()) {
            return new Version(Integer.parseInt(m.group(1)), Integer.parseInt(m.group(2)),
                Integer.parseInt(m.group(3)), Integer.parseInt(m.group(4)), m.group(5), 0,
                m.group(6) != null || m.group(7) != null);
        }
        m = WPILIB.matcher(text);
        if (m.matches()) {
            return new Version(Integer.parseInt(m.group(1)), NO_IMAGE, Integer.parseInt(m.group(2)),
                Integer.parseInt(m.group(3)), m.group(4),
                m.group(5) == null ? 0 : Integer.parseInt(m.group(5)),
                m.group(6) != null || m.group(7) != null);
        }
        m = ROBOTPY.matcher(text);
        if (m.matches()) {
            String kind = m.group(4) == null ? null
                : switch (m.group(4)) {
                    case "a" -> "alpha";
                    case "b" -> "beta";
                    default -> "rc";
                };
            return new Version(Integer.parseInt(m.group(1)), NO_IMAGE, Integer.parseInt(m.group(2)),
                Integer.parseInt(m.group(3)), kind,
                m.group(5) == null ? 0 : Integer.parseInt(m.group(5)), false);
        }
        return null;
    }

    /**
     * check an artifact built for {@code built} against a robot running {@code running},
     * naming the fix from {@code supported}.
     */
    public static Verdict compare(String built, String running, List<Line> supported) {
        Version target = parse(built);
        Version actual = parse(running);
        if (target == null || actual == null) {
            return new Verdict(Outcome.UNREADABLE, "[Tempo] Cannot read the robot's WPILib version \""
                + running + "\"; this Tempo build targets WPILib " + built
                + ". Tempo runs without the version check.");
        }
        if (actual.localBuild() && actual.year() == target.year()) {
            return new Verdict(Outcome.NOTE, "[Tempo] The robot runs WPILib " + running
                + ", a local development build of WPILib " + actual.year()
                + "; Tempo cannot tell which release it follows and runs without checking it"
                + " against " + built + ".");
        }
        if (target.runsOn(actual)) {
            if (!actual.devBuild()) {
                return new Verdict(Outcome.MATCH, null);
            }
            return new Verdict(Outcome.NOTE, "[Tempo] The robot runs WPILib " + running
                + ", a development build after " + actual.release() + "; Tempo checks it as "
                + actual.release() + ".");
        }
        StringBuilder message = new StringBuilder("[Tempo] This Tempo build targets WPILib ")
            .append(built).append("; the robot runs WPILib ").append(running).append(". ");
        Line fit = null;
        for (Line line : supported) {
            Version candidate = parse(line.version());
            if (candidate != null && candidate.runsOn(actual)) {
                fit = line;
                break;
            }
        }
        if (fit != null) {
            message.append("Install Tempo's vendordep for WPILib ").append(fit.version())
                .append(" (").append(fit.vendordep()).append(") in place of this one, or install WPILib ")
                .append(built).append('.');
        } else {
            List<String> versions = new ArrayList<>();
            for (Line line : supported) {
                versions.add(line.version());
            }
            message.append("No Tempo build supports WPILib ")
                .append(actual.localBuild() ? running : actual.release())
                .append(". Tempo has builds for WPILib ").append(joinAnd(versions))
                .append("; move the robot project to one of those and install its Tempo vendordep.");
        }
        message.append(" Tempo does not run until the two match.");
        return new Verdict(Outcome.MISMATCH, message.toString());
    }

    /** "a", "a and b", "a, b and c". */
    static String joinAnd(List<String> items) {
        if (items.size() <= 1) {
            return items.isEmpty() ? "" : items.get(0);
        }
        return String.join(", ", items.subList(0, items.size() - 1))
            + " and " + items.get(items.size() - 1);
    }

    private static final Object LOCK = new Object();
    private static volatile boolean checked = false;
    private static volatile String refusal = null;

    // what the check reads, replaced by tests: the build record and the running version.
    private static Properties infoForTesting;
    private static String runningForTesting;
    private static int artifactsForTesting = -1;

    /**
     * Run the check once and refuse every later call after a mismatch. Every Tempo
     * entry that reaches WPILib or the core calls this first, directly or through
     * {@link NativeLoader}.
     *
     * @throws com.tempo.TempoException naming both versions and the fix when the robot
     *         runs a WPILib this artifact was not built for
     */
    public static void require() {
        String refused = refusal();
        if (refused != null) {
            throw new com.tempo.TempoException(refused);
        }
    }

    /**
     * the refusal message, or null when Tempo may run. Runs the check, and prints and
     * reports what it finds, on the first call; never throws, so a class initializer
     * can ask it.
     */
    public static String refusal() {
        if (checked) {
            return refusal;
        }
        synchronized (LOCK) {
            if (!checked) {
                refusal = runCheck();
                checked = true;
            }
            return refusal;
        }
    }

    /** the mismatch message, or null when Tempo may run. Prints what the verdict says to. */
    private static String runCheck() {
        int artifacts = artifactsForTesting >= 0 ? artifactsForTesting : tempoArtifactCount();
        if (artifacts > 1) {
            System.out.println(duplicateNotice(artifacts));
        }
        Properties info = infoForTesting != null ? infoForTesting : buildInfo();
        String built = info == null ? null : info.getProperty("wpilibVersion");
        String running = runningForTesting != null ? runningForTesting : runningVersion();
        if (built == null || running == null) {
            // a classpath without the build's record or without WPILib has nothing to compare.
            return null;
        }
        Verdict verdict = compare(built, running, supportedLines(info.getProperty("supported", "")));
        switch (verdict.kind()) {
            case MATCH:
                return null;
            case NOTE:
            case UNREADABLE:
                System.out.println(verdict.message());
                return null;
            default:
                System.out.println(verdict.message());
                reportError(verdict.message());
                return verdict.message();
        }
    }

    /**
     * the line printed when more than one Tempo JAR is on the classpath, such as the
     * 2027 beta's {@code Tempo.json} artifact beside a per-alpha one.
     */
    static String duplicateNotice(int artifacts) {
        return "[Tempo] " + artifacts + " Tempo JARs are on the classpath, and only one of them"
            + " runs. Keep the one Tempo vendordep for this robot's WPILib in vendordeps/ and"
            + " delete the others, such as a Tempo.json left from the 2027 beta, then rebuild.";
    }

    /** how many JARs on the classpath carry Tempo's native loader. */
    private static int tempoArtifactCount() {
        try {
            ClassLoader loader = WpilibVersionGuard.class.getClassLoader();
            java.util.Enumeration<java.net.URL> found =
                loader.getResources("com/tempo/internal/NativeLoader.class");
            int count = 0;
            while (found.hasMoreElements()) {
                found.nextElement();
                count++;
            }
            return count;
        } catch (IOException | RuntimeException unreadable) {
            return 1;
        }
    }

    /** {@code version=vendordep} pairs, comma separated, as the build writes them. */
    static List<Line> supportedLines(String text) {
        List<Line> lines = new ArrayList<>();
        for (String entry : text.split(",")) {
            int eq = entry.indexOf('=');
            if (eq > 0) {
                lines.add(new Line(entry.substring(0, eq).trim(), entry.substring(eq + 1).trim()));
            }
        }
        return lines;
    }

    private static Properties buildInfo() {
        try (InputStream in = WpilibVersionGuard.class.getResourceAsStream(BUILD_INFO)) {
            if (in == null) {
                return null;
            }
            Properties properties = new Properties();
            properties.load(in);
            return properties;
        } catch (IOException unreadable) {
            return null;
        }
    }

    /** the running WPILib's version, or null when no WPILib is on the classpath. */
    static String runningVersion() {
        for (String name : VERSION_CLASSES) {
            try {
                Object value = Class.forName(name).getField("Version").get(null);
                if (value instanceof String text) {
                    return text;
                }
            } catch (ReflectiveOperationException | LinkageError absent) {
                // not this year's WPILib; try the next name.
            }
        }
        return null;
    }

    /**
     * the Driver Station's error tab, through whichever reporter this WPILib has.
     * Reflection keeps this call independent of the WPILib this artifact was built for.
     */
    private static void reportError(String message) {
        for (String name : ERROR_REPORTERS) {
            try {
                Method report = Class.forName(name).getMethod("reportError", String.class, boolean.class);
                report.invoke(null, message, false);
                return;
            } catch (Throwable unavailable) {
                // no HAL (unit tests, desk tools) or another year's class; stdout already has it.
            }
        }
    }

    /**
     * check against {@code built} with {@code supported} and a robot running
     * {@code running}, as if {@code artifacts} Tempo JARs were on the classpath; null
     * {@code built} restores the real sources. Forgets the cached outcome. Tests only.
     */
    public static void useForTesting(String built, String supported, String running,
            int artifacts) {
        synchronized (LOCK) {
            if (built == null) {
                infoForTesting = null;
                runningForTesting = null;
                artifactsForTesting = -1;
            } else {
                Properties info = new Properties();
                info.setProperty("wpilibVersion", built);
                info.setProperty("supported", supported);
                infoForTesting = info;
                runningForTesting = running;
                artifactsForTesting = artifacts;
            }
            checked = false;
            refusal = null;
        }
    }

    /** forget the cached outcome. Tests only. */
    static void resetForTesting() {
        useForTesting(null, null, null, -1);
    }
}
