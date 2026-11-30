package com.tempo.internal;

import static org.junit.jupiter.api.Assertions.assertDoesNotThrow;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.google.gson.JsonElement;
import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import com.tempo.TempoException;
import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.PrintStream;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Properties;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;

/**
 * the WPILib version check against tests/fixtures/api/wpilibVersionGuard.json, the
 * table the C++ and Python checks read too, and the build record this artifact
 * carries against the WPILib on the test classpath.
 */
class WpilibVersionGuardTest {

    private static final Path FIXTURE = Path.of("../tests/fixtures/api/wpilibVersionGuard.json");

    private static JsonObject fixture() throws IOException {
        return JsonParser.parseString(Files.readString(FIXTURE)).getAsJsonObject();
    }

    private static String stringOrNull(JsonElement element) {
        return element == null || element.isJsonNull() ? null : element.getAsString();
    }

    @Test
    void parsesEveryFixtureVersion() throws IOException {
        for (JsonElement element : fixture().getAsJsonArray("parse")) {
            JsonObject row = element.getAsJsonObject();
            String text = row.get("text").getAsString();
            WpilibVersionGuard.Version parsed = WpilibVersionGuard.parse(text);
            String expected = stringOrNull(row.get("version"));
            if (expected == null) {
                assertNull(parsed, "'" + text + "' is not a version");
                continue;
            }
            assertNotNull(parsed, "'" + text + "' parses");
            assertEquals(expected, parsed.release(), "release of '" + text + "'");
            assertEquals(row.get("devBuild").getAsBoolean(), parsed.devBuild(),
                "devBuild of '" + text + "'");
        }
    }

    @Test
    void comparesEveryFixturePair() throws IOException {
        JsonObject table = fixture();
        List<WpilibVersionGuard.Line> supported = new ArrayList<>();
        for (JsonElement element : table.getAsJsonArray("supported")) {
            JsonObject line = element.getAsJsonObject();
            supported.add(new WpilibVersionGuard.Line(
                line.get("version").getAsString(), line.get("vendordep").getAsString()));
        }
        for (JsonElement element : table.getAsJsonArray("compare")) {
            JsonObject row = element.getAsJsonObject();
            String built = row.get("built").getAsString();
            String running = row.get("running").getAsString();
            WpilibVersionGuard.Verdict verdict = WpilibVersionGuard.compare(built, running, supported);
            String label = built + " built, " + running + " running";
            assertEquals(row.get("verdict").getAsString().toUpperCase(Locale.ROOT),
                verdict.kind().name(), label);
            assertEquals(stringOrNull(row.get("message")), verdict.message(), label);
        }
    }

    @Test
    void readsTheSupportedTableAsTheBuildWritesIt() {
        List<WpilibVersionGuard.Line> lines = WpilibVersionGuard.supportedLines(
            "2026.2.1=Tempo.json,2027.0.0-alpha-7=Tempo-wpilib2027-alpha7.json");
        assertEquals(List.of(
            new WpilibVersionGuard.Line("2026.2.1", "Tempo.json"),
            new WpilibVersionGuard.Line("2027.0.0-alpha-7", "Tempo-wpilib2027-alpha7.json")), lines);
        assertTrue(WpilibVersionGuard.supportedLines("").isEmpty());
    }

    @Test
    void joinsVersionListsInProse() {
        assertEquals("", WpilibVersionGuard.joinAnd(List.of()));
        assertEquals("a", WpilibVersionGuard.joinAnd(List.of("a")));
        assertEquals("a and b", WpilibVersionGuard.joinAnd(List.of("a", "b")));
        assertEquals("a, b and c", WpilibVersionGuard.joinAnd(List.of("a", "b", "c")));
    }

    /**
     * the build record names the version this artifact compiled against, which is
     * the WPILib on the test classpath, so the check passes in silence.
     */
    @Test
    void thisArtifactMatchesTheWpilibItWasBuiltAgainst() throws IOException {
        Properties info = new Properties();
        try (InputStream in = WpilibVersionGuard.class.getResourceAsStream(WpilibVersionGuard.BUILD_INFO)) {
            assertNotNull(in, WpilibVersionGuard.BUILD_INFO + " is on the classpath");
            info.load(in);
        }
        String built = info.getProperty("wpilibVersion");
        String running = WpilibVersionGuard.runningVersion();
        assertNotNull(running, "the test classpath carries WPILib");
        assertEquals(built, running);
        // the compile-time constant is the version this source set compiled against.
        assertEquals(edu.wpi.first.wpilibj.util.WPILibVersion.Version, built);

        List<WpilibVersionGuard.Line> supported =
            WpilibVersionGuard.supportedLines(info.getProperty("supported", ""));
        assertTrue(supported.stream().anyMatch(line -> line.version().equals(built)),
            "the supported table lists this artifact's own version: " + supported);
        assertTrue(supported.stream().anyMatch(line -> line.vendordep().equals("Tempo.json")),
            "the 2026 line installs through Tempo.json: " + supported);
        assertFalse(supported.stream().anyMatch(line -> line.version().equals("2027.0.0-alpha-7")
                && !line.vendordep().equals("Tempo-wpilib2027-alpha7.json")),
            "alpha-7 installs through its own vendordep: " + supported);

        WpilibVersionGuard.resetForTesting();
        assertDoesNotThrow(WpilibVersionGuard::require);
    }

    private static final String SUPPORTED =
        "2026.2.1=Tempo.json,2027.0.0-alpha-6=Tempo-wpilib2027-alpha6.json,"
            + "2027.0.0-alpha-7=Tempo-wpilib2027-alpha7.json";
    private static final String REFUSAL =
        "[Tempo] This Tempo build targets WPILib 2027.0.0-alpha-7; the robot runs WPILib "
            + "2027.0.0-alpha-6. Install Tempo's vendordep for WPILib 2027.0.0-alpha-6 "
            + "(Tempo-wpilib2027-alpha6.json) in place of this one, or install WPILib "
            + "2027.0.0-alpha-7. Tempo does not run until the two match.";

    /** stdout while {@code body} runs. */
    private static String stdoutOf(Runnable body) {
        PrintStream real = System.out;
        ByteArrayOutputStream captured = new ByteArrayOutputStream();
        System.setOut(new PrintStream(captured, true, StandardCharsets.UTF_8));
        try {
            body.run();
        } finally {
            System.setOut(real);
        }
        return captured.toString(StandardCharsets.UTF_8);
    }

    @Test
    void aMismatchRefusesEveryCallAndPrintsOnce() {
        try {
            WpilibVersionGuard.useForTesting("2027.0.0-alpha-7", SUPPORTED, "2027.0.0-alpha-6", 1);
            String out = stdoutOf(() -> {
                for (int i = 0; i < 3; i++) {
                    TempoException refused =
                        assertThrows(TempoException.class, WpilibVersionGuard::require);
                    assertEquals(REFUSAL, refused.getMessage());
                }
            });
            assertEquals(REFUSAL + System.lineSeparator(), out);
            assertEquals(REFUSAL, WpilibVersionGuard.refusal());
        } finally {
            WpilibVersionGuard.resetForTesting();
        }
    }

    /** the loader refuses on every call, also after the native loaded in this JVM. */
    @Test
    void ensureLoadedRethrowsTheRefusal() {
        NativeLoader.ensureLoaded();
        try {
            WpilibVersionGuard.useForTesting("2027.0.0-alpha-7", SUPPORTED, "2027.0.0-alpha-6", 1);
            stdoutOf(() -> {
                for (int i = 0; i < 2; i++) {
                    TempoException refused =
                        assertThrows(TempoException.class, NativeLoader::ensureLoaded);
                    assertEquals(REFUSAL, refused.getMessage());
                }
            });
        } finally {
            WpilibVersionGuard.resetForTesting();
        }
        assertDoesNotThrow(NativeLoader::ensureLoaded);
    }

    @ParameterizedTest
    @ValueSource(strings = {"at", "named", "capture", "captureCommand", "command", "commandWithReset"})
    void publicWpilibEntriesRefuseBeforeUsingTheirArguments(String entry) {
        try {
            WpilibVersionGuard.useForTesting("2027.0.0-alpha-7", SUPPORTED, "2027.0.0-alpha-6", 1);
            Runnable call = switch (entry) {
                case "at" -> () -> com.tempo.wpi.Pose.at(1, 2);
                case "named" -> () -> com.tempo.wpi.Pose.named("missing");
                case "capture" -> () -> com.tempo.wpi.Pose.capture(null, null);
                case "captureCommand" -> () -> com.tempo.wpi.Pose.captureCommand(null, null);
                case "command" -> () -> new com.tempo.wpi.RouteCommand(null, null, null, null, null);
                case "commandWithReset" -> () ->
                    new com.tempo.wpi.RouteCommand(null, null, null, null, null, null);
                default -> throw new AssertionError(entry);
            };
            for (int i = 0; i < 2; i++) {
                assertEquals(REFUSAL, assertThrows(TempoException.class, call::run).getMessage());
            }
        } finally {
            WpilibVersionGuard.resetForTesting();
        }
    }

    @Test
    void commandInitializeRefusesBeforeReadingTheClockOrCallingRobotCode() {
        com.tempo.ChildJvm.prepare();
        WpilibVersionGuard.resetForTesting();
        var command = new com.tempo.wpi.RouteCommand(
            new edu.wpi.first.wpilibj2.command.Subsystem() { },
            () -> { throw new AssertionError("pose getter ran"); },
            pose -> { throw new AssertionError("pose setter ran"); },
            speeds -> { throw new AssertionError("velocity runner ran"); },
            () -> { throw new AssertionError("auto factory ran"); });
        try {
            WpilibVersionGuard.useForTesting("2027.0.0-alpha-7", SUPPORTED, "2027.0.0-alpha-6", 1);
            for (int i = 0; i < 2; i++) {
                assertEquals(REFUSAL,
                    assertThrows(TempoException.class, command::initialize).getMessage());
            }
        } finally {
            WpilibVersionGuard.resetForTesting();
        }
    }

    /** the stand-in the loader gives TempoNative throws the refusal from every core call. */
    @Test
    void theRefusedNativeThrowsTheRefusalPerCall() {
        TempoNative refused = NativeLoader.refusedNative(REFUSAL);
        for (int i = 0; i < 2; i++) {
            TempoException thrown =
                assertThrows(TempoException.class, () -> refused.tempo_math_hypot_v1(3, 4));
            assertEquals(REFUSAL, thrown.getMessage());
        }
        assertEquals("TempoNative (refused)", refused.toString());
        assertTrue(refused.equals(refused));
    }

    @Test
    void severalTempoJarsPrintTheNotice() {
        try {
            WpilibVersionGuard.useForTesting("2027.0.0-alpha-7", SUPPORTED, "2027.0.0-alpha-7", 2);
            String out = stdoutOf(WpilibVersionGuard::require);
            assertEquals(WpilibVersionGuard.duplicateNotice(2) + System.lineSeparator(), out);
            assertTrue(out.contains("Tempo.json"), out);
        } finally {
            WpilibVersionGuard.resetForTesting();
        }
    }

    /**
     * a refused WPILib, first reached through a config helper that calls the core before
     * anything loaded the native, gives the clean refusal on that call and every later
     * one, and never an ExceptionInInitializerError or NoClassDefFoundError. Class
     * initialization happens once per JVM, so this runs in a fresh one.
     */
    @Test
    void theFirstCoreCallRefusesWithoutPoisoningAClass() throws Exception {
        java.util.List<String> command = new java.util.ArrayList<>();
        command.add(java.nio.file.Path.of(System.getProperty("java.home"), "bin", "java").toString());
        command.add("-Djna.library.path=" + System.getProperty("jna.library.path", ""));
        command.add("-cp");
        command.add(System.getProperty("java.class.path"));
        command.add(RefusalProbe.class.getName());
        Process probe = new ProcessBuilder(command).redirectErrorStream(true).start();
        assertTrue(probe.waitFor(60, java.util.concurrent.TimeUnit.SECONDS), "the probe never finished");
        String output = new String(probe.getInputStream().readAllBytes(), StandardCharsets.UTF_8);
        assertEquals(0, probe.exitValue(), output);
        assertTrue(output.contains("probe: refused cleanly"), output);
        assertEquals(1, output.lines().filter(REFUSAL::equals).count(), output);
    }

    /** refuse alpha-6, then reach the core through each entry, twice each. */
    static final class RefusalProbe {
        public static void main(String[] args) {
            com.tempo.ChildJvm.prepare();
            WpilibVersionGuard.useForTesting("2027.0.0-alpha-7", SUPPORTED, "2027.0.0-alpha-6", 1);
            java.util.List<Runnable> entries = java.util.List.of(
                () -> com.tempo.config.RobotFootprint.square(0.88),
                () -> CoreMath.hypot(3, 4),
                NativeLoader::ensureLoaded,
                () -> com.tempo.wpi.Setlist.configure(() -> null, pose -> { }, speeds -> { }));
            for (int round = 0; round < 2; round++) {
                for (Runnable entry : entries) {
                    try {
                        entry.run();
                        System.out.println("probe: an entry ran");
                        System.exit(1);
                    } catch (TempoException expected) {
                        if (!REFUSAL.equals(expected.getMessage())) {
                            System.out.println("probe: wrong message " + expected.getMessage());
                            System.exit(1);
                        }
                    } catch (Throwable wrong) {
                        System.out.println("probe: " + wrong);
                        System.exit(1);
                    }
                }
            }
            System.out.println("probe: refused cleanly");
        }
    }
}
