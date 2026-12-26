package com.tempo.config;

import static edu.wpi.first.units.Units.Kilograms;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.google.gson.JsonParser;
import com.tempo.TrajectoryConstraints;
import com.tempo.internal.ConfigHandle;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.system.plant.DCMotor;
import org.junit.jupiter.api.Test;

/**
 * measured limits take the drive model's place in the configuration the core reads: in the
 * speed levels, the angular caps and the follower latency, with a stated limit kept as a
 * ceiling.
 */
class MeasuredConfigsTest {

    private static TestConfigs.Part swerve() {
        return c -> c.withModule(new ModuleConfigs().wheelRadius(0.0508).topSpeed(4.5).cof(1.1).motor(DCMotor.getKrakenX60Foc(1)).ratio(6.75).statorCurrentLimit(60).motorCount(1)).withMass(Kilograms.of(55)).withModuleOffsets(new Translation2d(0.3, 0.3), new Translation2d(0.3, -0.3), new Translation2d(-0.3, 0.3), new Translation2d(-0.3, -0.3));
    }

    private static TestConfigs.Part footprint() {
        return c -> c.withFootprint(RobotFootprint.circle(0.45));
    }

    private static MeasuredConfigs measured(double velocity, double acceleration) {
        return new MeasuredConfigs()
            .maxVelocity(velocity).maxAcceleration(acceleration).maxDeceleration(acceleration + 1)
            .maxAngularVelocity(9.0).maxAngularAcceleration(21.0)
            .lag(0.045).steeringLag(0.031)
            .turningAt(0.8, 7.0, 20.0).turningAt(1.7, 4.5, 15.0);
    }

    @Test
    void theSavedJsonReadsBack() {
        MeasuredConfigs limits = measured(3.4, 6.6);
        com.google.gson.JsonObject block = limits.toJson();
        block.addProperty("wheelRadiusM", 0.0495);
        String result = "{\"schema\":\"tempo.calibration/v1\",\"measured\":" + block + "}";
        MeasuredConfigs read = MeasuredConfigs.fromJson(result);
        assertEquals(block, read.toJson());
        assertEquals(0.0495, read.wheelRadiusM());
        assertArrayEquals(new double[] {1.7, 4.5, 15.0}, read.turning()[1]);
        assertEquals(6.6, read.planningAccelerationMps2());
        assertEquals(0.045, read.lagS());
        assertEquals(0.031, read.steeringLagS());
        assertTrue(new MeasuredConfigs().isEmpty());
        assertTrue(Double.isNaN(new MeasuredConfigs().steeringLagS()));
        assertTrue(!new MeasuredConfigs().steeringLag(0.0).isEmpty());
        // a steering lag of zero is a value: written, and read back as zero
        MeasuredConfigs atOnce = new MeasuredConfigs().lag(0.045).steeringLag(0.0);
        assertTrue(atOnce.toJson().toString().contains("steeringLagS"));
        MeasuredConfigs readAtOnce = MeasuredConfigs.fromJson(
            "{\"schema\":\"tempo.calibration/v1\",\"measured\":" + atOnce.toJson() + "}");
        assertEquals(0.0, readAtOnce.steeringLagS());
        assertEquals(0.045, readAtOnce.lagS());
    }

    @Test
    void theAccelerationCurveReadsBackAndGivesTheAccelerationFromRest() {
        MeasuredConfigs curve = new MeasuredConfigs()
            .accelerationAt(2.0, 5.5).accelerationAt(0.8, 7.0).accelerationAt(3.4, 0.0);
        assertArrayEquals(new double[] {0.8, 7.0}, curve.acceleration()[1]);
        assertEquals(7.0, curve.planningAccelerationMps2());
        assertEquals(6.0, curve.maxDeceleration(6.0).planningAccelerationMps2());
        MeasuredConfigs read = MeasuredConfigs.fromJson(curve.toJson().toString());
        assertEquals(curve.toJson(), read.toJson());
        assertTrue(!read.isEmpty());
        assertThrows(IllegalArgumentException.class,
            () -> new MeasuredConfigs().accelerationAt(1.0, -2.0));
    }

    /** a config refuses the curve a saved file could not hold. */
    @Test
    void aConfigRefusesACurveWhoseSlowestPointHasNoAcceleration() {
        MeasuredConfigs curve = new MeasuredConfigs()
            .accelerationAt(1.0, 2.0).accelerationAt(0.0, 0.0);
        IllegalArgumentException refused = assertThrows(IllegalArgumentException.class,
            () -> TestConfigs.assemble(swerve(), footprint(), c -> c.withMeasured(curve)));
        assertEquals("[Tempo] measured.acceleration: the slowest point needs a positive"
            + " acceleration", refused.getMessage());
        assertThrows(IllegalArgumentException.class,
            () -> MeasuredConfigs.fromJson(curve.toJson().toString()));
    }

    @Test
    void aValueThatIsNotALimitThrows() {
        assertThrows(IllegalArgumentException.class,
            () -> new MeasuredConfigs().maxVelocity(-1));
        assertThrows(IllegalArgumentException.class,
            () -> new MeasuredConfigs().maxAngularAcceleration(Double.NaN));
        assertThrows(IllegalArgumentException.class,
            () -> new MeasuredConfigs().lag(-0.01));
        assertThrows(IllegalArgumentException.class,
            () -> new MeasuredConfigs().steeringLag(-0.01));
        assertThrows(IllegalArgumentException.class,
            () -> new MeasuredConfigs().steeringLag(Double.NaN));
        assertThrows(IllegalArgumentException.class,
            () -> new MeasuredConfigs().turningAt(1.0, 2.0, 0.0));
    }

    @Test
    void measuredLimitsReplaceTheDerivedOnesInEitherDirection() {
        TempoConfig plain = TestConfigs.assemble(swerve(), footprint());
        TrajectoryConstraints derived = ConfigHandle.of(plain).speed(0);
        for (double share : new double[] {0.75, 1.1}) {
            double velocity = derived.maxVelocityMps() * share;
            double acceleration = derived.maxAccelerationMps2() * share;
            TempoConfig config = TestConfigs.assemble(swerve(), footprint(),
                c -> c.withMeasured(measured(velocity, acceleration)));
            TrajectoryConstraints full = ConfigHandle.of(config).speed(0);
            assertEquals(velocity, full.maxVelocityMps(), 1e-12);
            assertEquals(acceleration, full.maxAccelerationMps2(), 1e-12);
            assertArrayEquals(new double[] {9.0, 21.0}, ConfigHandle.of(config).angular(), 1e-12);
            assertEquals(0.045, config.followerLatencyS());
            assertTrue(JsonParser.parseString(ConfigHandle.blob(config)).getAsJsonObject()
                .has("measured"));
        }
    }

    @Test
    void aStatedLimitStaysACeilingAndAStatedLatencyWins() {
        TempoConfig config = TestConfigs.assemble(swerve(), c -> c.withLag(edu.wpi.first.units.Units.Milliseconds.of(20)), footprint(), c -> c.withLimits(new LimitsConfigs().maxVelocity(MetersPerSecond.of(3.0))),
            c -> c.withMeasured(measured(3.4, 6.6)));
        assertEquals(3.0, ConfigHandle.of(config).speed(0).maxVelocityMps(), 1e-12);
        assertEquals(6.6, ConfigHandle.of(config).speed(0).maxAccelerationMps2(), 1e-12);
        assertEquals(0.02, config.followerLatencyS(), 1e-12);
    }

    private static final String WHOLE = "{\"schema\":\"tempo.calibration/v1\",\"measured\":"
        + "{\"maxVelocityMps\":4.1,\"maxAccelerationMps2\":6.0}}";

    /** what {@code saved()} returns and prints with {@code content} as the file on the robot. */
    private static String[] savedWith(java.nio.file.Path file, String content) throws Exception {
        java.nio.file.Files.writeString(file, content);
        // a line an earlier test left queued prints before the capture starts
        com.tempo.internal.TempoConsole.flush();
        java.io.PrintStream err = System.err;
        var captured = new java.io.ByteArrayOutputStream();
        System.setErr(new java.io.PrintStream(captured, true, java.nio.charset.StandardCharsets.UTF_8));
        try {
            return new String[] {MeasuredConfigs.saved().toJson().toString(),
                captured.toString(java.nio.charset.StandardCharsets.UTF_8)};
        } finally {
            System.setErr(err);
        }
    }

    @Test
    void aDamagedSavedFileIsIgnoredWithOneWarning(@org.junit.jupiter.api.io.TempDir java.nio.file.Path dir)
            throws Exception {
        java.nio.file.Path file = dir.resolve("calibration.json");
        MeasuredConfigs.savedFileForTesting(file);
        try {
            for (String damaged : new String[] {"", WHOLE.substring(0, WHOLE.length() / 2),
                    "\u0000\u0000\u0000\u0000", "{\"measured\":{\"maxVelocityMps\":0.0}}", "[]"}) {
                String[] got = savedWith(file, damaged);
                assertEquals(new MeasuredConfigs().toJson().toString(), got[0], damaged);
                assertTrue(got[1].startsWith("[Tempo] ignored the saved calibration in " + file
                    + ": it cannot be read ("), got[1]);
                assertTrue(got[1].contains("Run the calibration again"), got[1]);
                assertEquals(1, got[1].lines().count(), got[1]);
            }
            String[] whole = savedWith(file, WHOLE);
            assertEquals(4.1, MeasuredConfigs.fromJson(whole[0]).maxVelocityMps());
            assertEquals("", whole[1]);
        } finally {
            MeasuredConfigs.savedFileForTesting(null);
        }
    }

    @Test
    void aDamagedSavedFileFallsBackToTheDeployCopy(@org.junit.jupiter.api.io.TempDir java.nio.file.Path dir)
            throws Exception {
        java.nio.file.Path file = dir.resolve("calibration.json");
        java.nio.file.Path deployed = dir.resolve("deployed.json");
        java.nio.file.Files.writeString(deployed, WHOLE);
        MeasuredConfigs.savedFileForTesting(file);
        MeasuredConfigs.deployFileForTesting(deployed);
        try {
            String[] got = savedWith(file, "");
            assertEquals(4.1, MeasuredConfigs.fromJson(got[0]).maxVelocityMps());
            assertTrue(got[1].contains("ignored the saved calibration in " + file), got[1]);
        } finally {
            MeasuredConfigs.savedFileForTesting(null);
            MeasuredConfigs.deployFileForTesting(null);
        }
    }

    @Test
    void aDamagedDeployCopyIsAnErrorThatNamesTheFile(@org.junit.jupiter.api.io.TempDir java.nio.file.Path dir)
            throws Exception {
        java.nio.file.Path deployed = dir.resolve("deployed.json");
        MeasuredConfigs.savedFileForTesting(dir.resolve("absent.json"));
        MeasuredConfigs.deployFileForTesting(deployed);
        try {
            for (String damaged : new String[] {"", WHOLE.substring(0, WHOLE.length() / 2)}) {
                java.nio.file.Files.writeString(deployed, damaged);
                var error = assertThrows(IllegalArgumentException.class, MeasuredConfigs::saved);
                assertTrue(error.getMessage().startsWith("[Tempo] cannot read " + deployed + ": "),
                    error.getMessage());
            }
        } finally {
            MeasuredConfigs.savedFileForTesting(null);
            MeasuredConfigs.deployFileForTesting(null);
        }
    }

    /** the shared cases: what loads, and what {@code saved()} skips on the robot with a warning. */
    @Test
    void theSharedSavedCalibrationCasesAreDecidedAsRecorded(
            @org.junit.jupiter.api.io.TempDir java.nio.file.Path dir) throws Exception {
        var fixture = JsonParser.parseString(java.nio.file.Files.readString(
            java.nio.file.Path.of("../tests/fixtures/api/savedCalibration.json"))).getAsJsonObject();
        java.nio.file.Path file = dir.resolve("calibration.json");
        MeasuredConfigs.savedFileForTesting(file);
        try {
            for (var element : fixture.getAsJsonArray("cases")) {
                var c = element.getAsJsonObject();
                String name = c.get("name").getAsString();
                String text = c.get("text").getAsString();
                boolean valid = c.get("valid").getAsBoolean();
                if (valid) {
                    MeasuredConfigs.fromJson(text);
                } else {
                    assertThrows(RuntimeException.class, () -> MeasuredConfigs.fromJson(text), name);
                }
                String[] got = savedWith(file, text);
                assertEquals(valid ? 0 : 1, got[1].lines().count(), name + ": " + got[1]);
                if (!valid) {
                    assertEquals(new MeasuredConfigs().toJson().toString(), got[0], name);
                    assertTrue(got[1].startsWith("[Tempo] ignored the saved calibration in " + file),
                        got[1]);
                }
            }
        } finally {
            MeasuredConfigs.savedFileForTesting(null);
        }
    }

    /** a file the core would refuse in a config never reaches one. */
    @Test
    void aCurveThatStartsAtNoAccelerationFallsBackToTheDeployCopy(
            @org.junit.jupiter.api.io.TempDir java.nio.file.Path dir) throws Exception {
        java.nio.file.Path file = dir.resolve("calibration.json");
        java.nio.file.Path deployed = dir.resolve("deployed.json");
        java.nio.file.Files.writeString(deployed, WHOLE);
        MeasuredConfigs.savedFileForTesting(file);
        MeasuredConfigs.deployFileForTesting(deployed);
        try {
            String[] got = savedWith(file, "{\"measured\":{\"acceleration\":[[0,0],[1,2]]}}");
            assertEquals(4.1, MeasuredConfigs.fromJson(got[0]).maxVelocityMps());
            assertEquals(6.0, MeasuredConfigs.fromJson(got[0]).planningAccelerationMps2());
            assertTrue(got[1].contains("the slowest point needs a positive acceleration"), got[1]);
        } finally {
            MeasuredConfigs.savedFileForTesting(null);
            MeasuredConfigs.deployFileForTesting(null);
        }
    }
}
