package com.tempo.config;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.tempo.FollowerGains;
import com.tempo.PIDConstants;
import com.tempo.Tempo;
import com.tempo.TrajectoryConstraints;
import com.tempo.internal.LiveConfig;
import edu.wpi.first.units.Units;
import java.nio.file.Path;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;

/**
 * a config section given a supplier in place of a number reads it when the config is built,
 * and {@link LiveConfig} installs a rebuilt config when a supplier answers something new, at
 * most every 200 ms.
 */
class LiveConfigTest {
    private static final Path PACK =
        Path.of("../tests/fixtures/planning/fields/rebuilt2026Legacy.toml");

    @AfterEach
    void tearDown() {
        Tempo.resetForTesting();
    }

    private static TempoConfig mecanum(LimitsConfigs limits) {
        return new TempoConfig().withMecanum(new MecanumConfigs())
            .withFootprint(RobotFootprint.circle(0.4))
            .withLimits(limits);
    }

    @Test
    void aConfigOfPlainNumbersIsNotLive() {
        TempoConfig config = mecanum(LimitsConfigs.of(TrajectoryConstraints.defaults()))
            .withPID(5.0, 4.0);
        assertFalse(LiveConfig.isLive(config));
    }

    @Test
    void suppliersAreReadWhenTheConfigIsBuilt() {
        double[] kp = {5.0};
        double[] speed = {3.0};
        TempoConfig config = mecanum(
                new LimitsConfigs().maxVelocity(() -> speed[0])
                    .maxAcceleration(Units.MetersPerSecondPerSecond.of(4.0)))
            .withTunablePID(() -> new PIDConstants(kp[0], 0.0, 0.2), () -> new PIDConstants(3.0))
            .withTolerance(() -> 0.08, () -> 0.1)
            .withObstacleMargin(() -> 0.2);
        assertTrue(LiveConfig.isLive(config));
        assertEquals(new FollowerGains(5.0, 0.0, 0.2, 3.0, 0.0, 0.0), config.gains());
        assertEquals(3.0, config.constraints().maxVelocityMps());
        assertEquals(0.08, config.defaultTranslationToleranceM());
        assertEquals(0.1, config.defaultRotationToleranceRad());
        assertEquals(0.2, config.obstacleMarginM());
    }

    @Test
    void aChangedSupplierInstallsARebuiltConfig() {
        double[] kp = {5.0};
        double[] speed = {3.0};
        double[] margin = {0.1};
        Tempo.configureForTesting(mecanum(
                new LimitsConfigs().maxVelocity(() -> speed[0])
                    .maxAcceleration(Units.MetersPerSecondPerSecond.of(4.0)))
            .withPID(() -> kp[0], () -> 3.0)
            .withObstacleMargin(() -> margin[0]), PACK);
        TempoConfig before = Tempo.config();
        assertFalse(LiveConfig.pollNow(), "nothing changed");
        assertSame(before, Tempo.config());

        kp[0] = 7.0;
        speed[0] = 2.5;
        margin[0] = 0.0;
        assertTrue(LiveConfig.pollNow());
        TempoConfig after = Tempo.config();
        assertNotSame(before, after);
        assertEquals(7.0, after.gains().kpXy());
        assertEquals(2.5, after.constraints().maxVelocityMps());
        assertEquals(0.0, after.obstacleMarginM());
        assertTrue(LiveConfig.isLive(after), "a rebuilt config stays live");
        assertFalse(LiveConfig.samePlanning(before, after));
    }

    @Test
    void aGainChangeAloneLeavesPlanningAsItWas() {
        double[] kp = {5.0};
        Tempo.configureForTesting(mecanum(
                LimitsConfigs.of(TrajectoryConstraints.defaults()))
            .withPID(() -> kp[0], () -> 3.0), PACK);
        TempoConfig before = Tempo.config();
        kp[0] = 9.0;
        assertTrue(LiveConfig.pollNow());
        assertTrue(LiveConfig.samePlanning(before, Tempo.config()));
    }

    @Test
    void sampleAtMostEvery200Milliseconds() {
        int[] reads = {0};
        Tempo.configureForTesting(mecanum(
                LimitsConfigs.of(TrajectoryConstraints.defaults()))
            .withPID(() -> {
                reads[0]++;
                return 5.0;
            }, () -> 3.0), PACK);
        int atBuild = reads[0];
        for (int tick = 0; tick < 50; tick++) {
            LiveConfig.poll(tick * 0.02);
        }
        // one second of 20 ms ticks samples at 0, 200, 400, 600 and 800 ms.
        assertEquals(5, reads[0] - atBuild);
    }

    @Test
    void anInvalidLiveValueKeepsTheActiveConfig() {
        double[] tolerance = {0.05};
        Tempo.configureForTesting(mecanum(
                LimitsConfigs.of(TrajectoryConstraints.defaults()))
            .withTolerance(() -> tolerance[0], () -> 0.05), PACK);
        TempoConfig before = Tempo.config();
        tolerance[0] = -1.0;
        assertFalse(LiveConfig.pollNow());
        assertSame(before, Tempo.config());
        tolerance[0] = 0.1;
        assertTrue(LiveConfig.pollNow());
        assertEquals(0.1, Tempo.config().defaultTranslationToleranceM());
    }

    @Test
    void aPlainNumberGivenAfterASupplierIsNotLive() {
        TempoConfig config = mecanum(LimitsConfigs.of(TrajectoryConstraints.defaults()))
            .withTolerance(() -> 0.08, () -> 0.1)
            .withTolerance(0.05, 0.05);
        assertFalse(LiveConfig.isLive(config));
    }

    @Test
    void anInvalidSupplierValueThrowsWhenResolved() {
        TempoConfig config = mecanum(LimitsConfigs.of(TrajectoryConstraints.defaults()))
            .withTolerance(() -> Double.NaN, () -> 0.05);
        assertThrows(IllegalArgumentException.class, config::constraints);
        assertThrows(IllegalArgumentException.class,
            () -> Tempo.configureForTesting(config, PACK));
    }

    @Test
    void aMecanumRotationLimitIsLiveInTheTrajectoryLimits() {
        int[] reads = {0};
        double[] degPerS = {120.0};
        Tempo.configureForTesting(mecanum(LimitsConfigs.of(TrajectoryConstraints.defaults())
            .maxAngularVelocity(() -> {
                reads[0]++;
                return Math.toRadians(degPerS[0]);
            })), PACK);
        int before = reads[0];
        assertFalse(LiveConfig.pollNow());
        assertEquals(1, reads[0] - before, "the supplier is sampled");
        degPerS[0] = 60.0;
        assertTrue(LiveConfig.pollNow());
        assertEquals(Math.toRadians(60.0),
            Tempo.config().constraints().maxAngularVelocityRadS(), 1e-12);
        assertEquals(0.0, Tempo.config().maxAngularVelocityRadps());
    }

    @Test
    void aThrowingSupplierPrintsOnceUntilASampleSucceeds() {
        boolean[] throwing = {false};
        Tempo.configureForTesting(mecanum(
                LimitsConfigs.of(TrajectoryConstraints.defaults()))
            .withPID(() -> {
                if (throwing[0]) {
                    throw new IllegalStateException("dashboard offline");
                }
                return 5.0;
            }, () -> 3.0), PACK);
        java.io.PrintStream original = System.err;
        java.io.ByteArrayOutputStream captured = new java.io.ByteArrayOutputStream();
        System.setErr(new java.io.PrintStream(captured, true));
        throwing[0] = true;
        try {
            for (int i = 0; i < 5; i++) {
                assertFalse(LiveConfig.pollNow());
            }
            com.tempo.internal.TempoConsole.flush();
            assertEquals(1, lines(captured, "dashboard offline"));
            throwing[0] = false;
            LiveConfig.pollNow();
            throwing[0] = true;
            LiveConfig.pollNow();
            LiveConfig.pollNow();
            com.tempo.internal.TempoConsole.flush();
            assertEquals(2, lines(captured, "dashboard offline"));
        } finally {
            System.setErr(original);
        }
    }

    private static int lines(java.io.ByteArrayOutputStream captured, String text) {
        return (int) captured.toString().lines()
            .filter(line -> line.startsWith("[Tempo] live config value ignored:")
                && line.contains(text))
            .count();
    }

    @Test
    void aCopyOrAChangedGroupLeavesTheLiveConfigAsBuilt() {
        double[] speed = {3.0};
        LimitsConfigs limits =
            new LimitsConfigs().maxVelocity(() -> speed[0])
                .maxAcceleration(Units.MetersPerSecondPerSecond.of(4.0));
        TempoConfig config = mecanum(limits);
        Tempo.configureForTesting(config, PACK);
        TempoConfig copy = Tempo.config().withTolerance(0.3, 0.3);
        assertNotSame(Tempo.config(), copy);
        assertEquals(0.3, copy.defaultTranslationToleranceM());
        assertTrue(LiveConfig.isLive(copy), "a copy of a live config stays live");
        limits.maxAcceleration(Units.MetersPerSecondPerSecond.of(1.0));
        config.withTolerance(0.2, 0.2);
        speed[0] = 2.0;
        assertTrue(LiveConfig.pollNow());
        assertEquals(2.0, Tempo.config().constraints().maxVelocityMps());
        assertEquals(4.0, Tempo.config().constraints().maxAccelerationMps2());
        assertEquals(0.05, Tempo.config().defaultTranslationToleranceM());
    }

    @Test
    void aSavedConfigInstalledAgainFollowsWhatItsSuppliersAnswerNow() {
        double[] speed = {3.0};
        Tempo.configureForTesting(mecanum(new LimitsConfigs().maxVelocity(() -> speed[0])
            .maxAcceleration(Units.MetersPerSecondPerSecond.of(4.0))), PACK);
        TempoConfig saved = Tempo.config();
        speed[0] = 2.0;
        assertTrue(LiveConfig.pollNow());
        assertEquals(2.0, Tempo.config().constraints().maxVelocityMps());

        Tempo.configureForTesting(saved, PACK);
        assertEquals(2.0, Tempo.config().constraints().maxVelocityMps(),
            "configure reads the supplier's current value");
        assertEquals(3.0, saved.constraints().maxVelocityMps(), "the saved copy stays as it was");
        assertFalse(LiveConfig.pollNow(), "nothing moved since that read");

        speed[0] = 1.5;
        assertTrue(LiveConfig.pollNow());
        assertEquals(1.5, Tempo.config().constraints().maxVelocityMps());
    }

    @Test
    void eachRebuiltConfigComparesAgainstTheAnswersItWasBuiltFrom() {
        double[] speed = {3.0};
        Tempo.configureForTesting(mecanum(new LimitsConfigs().maxVelocity(() -> speed[0])
            .maxAcceleration(Units.MetersPerSecondPerSecond.of(4.0))), PACK);
        speed[0] = 2.0;
        assertTrue(LiveConfig.pollNow());
        TempoConfig atTwo = Tempo.config();
        speed[0] = 1.5;
        assertTrue(LiveConfig.pollNow());

        Tempo.configureForTesting(atTwo, PACK);
        assertEquals(1.5, Tempo.config().constraints().maxVelocityMps());
        speed[0] = 2.0;
        assertTrue(LiveConfig.pollNow(), "a return to an earlier answer is still a change");
        assertEquals(2.0, Tempo.config().constraints().maxVelocityMps());
    }

    @Test
    void theFieldByFieldComparisonsAgreeWithTheRecords() {
        TrajectoryConstraints limits =
            new TrajectoryConstraints(3.0, 4.0, 5.0, 0.1, 0.2, 6.0, 7.0, 8.0);
        assertTrue(LiveConfig.sameLimits(limits,
            new TrajectoryConstraints(3.0, 4.0, 5.0, 0.1, 0.2, 6.0, 7.0, 8.0)));
        double[] values = {3.0, 4.0, 5.0, 0.1, 0.2, 6.0, 7.0, 8.0};
        for (int field = 0; field < values.length; field++) {
            double[] moved = values.clone();
            moved[field] += 0.5;
            TrajectoryConstraints other = new TrajectoryConstraints(moved[0], moved[1], moved[2],
                moved[3], moved[4], moved[5], moved[6], moved[7]);
            assertFalse(limits.equals(other));
            assertFalse(LiveConfig.sameLimits(limits, other), "field " + field);
        }

        com.tempo.ReplanSettings replan = com.tempo.ReplanSettings.defaults();
        assertTrue(LiveConfig.sameReplanning(replan, new com.tempo.ReplanSettings(replan.enabled(),
            replan.trackingErrorThresholdM(), replan.minIntervalS(), replan.blendDurationS(),
            replan.asyncReplan(), replan.mode())));
        assertTrue(LiveConfig.sameReplanning(null, null));
        assertFalse(LiveConfig.sameReplanning(replan, null));
        for (com.tempo.ReplanSettings other : new com.tempo.ReplanSettings[] {
            replan.disabled(),
            new com.tempo.ReplanSettings(replan.enabled(), replan.trackingErrorThresholdM() + 0.1,
                replan.minIntervalS(), replan.blendDurationS(), replan.asyncReplan(), replan.mode()),
            new com.tempo.ReplanSettings(replan.enabled(), replan.trackingErrorThresholdM(),
                replan.minIntervalS() + 0.1, replan.blendDurationS(), replan.asyncReplan(),
                replan.mode()),
            new com.tempo.ReplanSettings(replan.enabled(), replan.trackingErrorThresholdM(),
                replan.minIntervalS(), replan.blendDurationS() + 0.1, replan.asyncReplan(),
                replan.mode()),
            replan.asyncReplan(!replan.asyncReplan()),
            replan.mode(com.tempo.ReplanMode.NEW_PATH)}) {
            assertFalse(replan.equals(other));
            assertFalse(LiveConfig.sameReplanning(replan, other), other.toString());
        }
    }

    @Test
    void aSwerveRotationLimitIsLive() {
        int[] reads = {0};
        double[] degPerS = {180.0};
        TempoConfig config = new TempoConfig()
            .withModule(new ModuleConfigs().wheelRadius(0.0508).topSpeed(4.5).cof(1.1)
                .motor(edu.wpi.first.math.system.plant.DCMotor.getKrakenX60Foc(1)).ratio(6.75)
                .statorCurrentLimit(60.0))
            .withMass(Units.Kilograms.of(55))
            .withModuleOffsets(new edu.wpi.first.math.geometry.Translation2d(0.3, 0.3),
                new edu.wpi.first.math.geometry.Translation2d(0.3, -0.3),
                new edu.wpi.first.math.geometry.Translation2d(-0.3, 0.3),
                new edu.wpi.first.math.geometry.Translation2d(-0.3, -0.3))
            .withLimits(new LimitsConfigs().maxAngularVelocity(() -> {
                reads[0]++;
                return Math.toRadians(degPerS[0]);
            }))
            .withFootprint(RobotFootprint.circle(0.46));
        Tempo.configureForTesting(config, PACK);
        int before = reads[0];
        assertFalse(LiveConfig.pollNow());
        assertEquals(1, reads[0] - before, "the supplier is sampled");
        degPerS[0] = 90.0;
        assertTrue(LiveConfig.pollNow());
        assertEquals(Math.toRadians(90.0), Tempo.config().maxAngularVelocityRadps(), 1e-12);
        assertEquals(0.0, Tempo.config().constraints().maxAngularVelocityRadS());
    }
}
