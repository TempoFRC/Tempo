package com.tempo;

import com.tempo.config.MecanumConfigs;
import com.tempo.config.LimitsConfigs;
import com.tempo.config.ReplanningConfigs;
import com.tempo.config.Sensitivity;
import com.tempo.config.TankConfigs;
import com.tempo.config.TankSideConfigs;
import static com.tempo.TestPoses.wpiPose;

import com.tempo.internal.CoreSpeeds;

import com.tempo.internal.CorePose;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import com.tempo.internal.ComposerAccess;
import com.tempo.internal.LiveConfig;
import edu.wpi.first.units.Units;
import java.lang.reflect.Field;
import java.nio.file.Path;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;

/**
 * a live speed limit reaches every route built after it changes: a leg authored at a
 * {@link Speed} is resolved against the config its runtime is built from, while explicit
 * limits stay as written. Live gains retune a tank route's RAMSETE feedback.
 */
class LiveLimitsTest {
    private static final Path PACK =
        Path.of("../tests/fixtures/planning/fields/rebuilt2026Legacy.toml");

    @AfterEach
    void tearDown() {
        Tempo.resetForTesting();
    }

    @SuppressWarnings("unchecked")
    private static List<Composer.SegmentSpec> legs(TempoAuto auto) throws Exception {
        Field field = TempoAuto.class.getDeclaredField("segments");
        field.setAccessible(true);
        return (List<Composer.SegmentSpec>) field.get(auto);
    }

    @Test
    void aLegAtASpeedTakesTheLiveLimitAndExplicitLimitsStay() throws Exception {
        double[] speed = {3.0};
        Tempo.configureForTesting(new TempoConfig().withMecanum(new MecanumConfigs()).withFootprint(RobotFootprint.circle(0.4)).withLimits(new LimitsConfigs().maxVelocity(() -> speed[0])
                    .maxAcceleration(Units.MetersPerSecondPerSecond.of(4.0))), PACK);
        Composer route = Composer.startAt(wpiPose(2.0, 2.0, 0.0))
            .originAlliance(Alliance.BLUE)
            .to(4.0, 2.0)
            .speed(Speed.CAREFUL).to(6.0, 2.0)
            .limits(1.0, 1.0, 1.0).to(8.0, 2.0);
        TempoAuto first = ComposerAccess.newRuntime(route);
        TempoAuto second;
        try {
            assertEquals(3.0, legs(first).get(0).constraints().maxVelocityMps(), 1e-12);
            speed[0] = 2.0;
            assertTrue(LiveConfig.pollNow());
            second = ComposerAccess.newRuntime(route);
        } finally {
            first.close();
        }
        try {
            List<Composer.SegmentSpec> legs = legs(second);
            assertEquals(2.0, legs.get(0).constraints().maxVelocityMps(), 1e-12);
            assertEquals(Speed.CAREFUL.constraints(), legs.get(1).constraints());
            assertEquals(1.0, legs.get(2).constraints().maxVelocityMps(), 1e-12);
        } finally {
            second.close();
        }
    }

    private static TempoConfig mecanum() {
        return new TempoConfig().withMecanum(new MecanumConfigs())
            .withFootprint(RobotFootprint.circle(0.4))
            .withLimits(new LimitsConfigs().maxVelocity(3.0).maxAcceleration(4.0))
            .withReplanning(new ReplanningConfigs().drift(0.5).rate(4.0).blend(0.4));
    }

    private static Composer legRoute(ReplanningConfigs replanning) {
        return Composer.startAt(wpiPose(2.0, 2.0, 0.0))
            .originAlliance(Alliance.BLUE)
            .replanning(replanning)
            .to(4.0, 2.0)
            .to(6.0, 2.0);
    }

    @Test
    void aLegsReplanningSupplierIsReadWhenTheRouteIsBuilt() throws Exception {
        Tempo.configureForTesting(mecanum(), PACK);
        double[] drift = {0.3};
        double[] rate = {20.0};
        double[] blend = {0.1};
        int[] reads = {0};
        Composer route = legRoute(new ReplanningConfigs()
            .drift(() -> {
                reads[0]++;
                return drift[0];
            })
            .rate(() -> rate[0])
            .blend(() -> blend[0]));
        assertEquals(0, reads[0], "authoring a route reads nothing");

        drift[0] = 0.6;
        rate[0] = 10.0;
        blend[0] = 0.2;
        TempoAuto first = ComposerAccess.newRuntime(route);
        int atBuild = reads[0];
        assertEquals(1, atBuild, "the build reads it once");
        drift[0] = 0.9;
        rate[0] = 5.0;
        blend[0] = 0.3;
        TempoAuto second = ComposerAccess.newRuntime(route);
        try {
            for (TempoAuto auto : List.of(first, second)) {
                for (Composer.SegmentSpec leg : legs(auto)) {
                    assertEquals(0.6, leg.replanSettings().trackingErrorThresholdM());
                    assertEquals(0.1, leg.replanSettings().minIntervalS());
                    assertEquals(0.2, leg.replanSettings().blendDurationS());
                }
            }
            assertEquals(atBuild, reads[0], "the built route keeps the value it read");
        } finally {
            first.close();
            second.close();
        }

        TempoAuto rebuilt = ComposerAccess.newRuntime(legRoute(new ReplanningConfigs()
            .drift(() -> drift[0]).rate(() -> rate[0]).blend(() -> blend[0])));
        try {
            assertEquals(0.9, legs(rebuilt).get(0).replanSettings().trackingErrorThresholdM());
            assertEquals(0.2, legs(rebuilt).get(0).replanSettings().minIntervalS());
            assertEquals(0.3, legs(rebuilt).get(0).replanSettings().blendDurationS());
        } finally {
            rebuilt.close();
        }
    }

    @Test
    void aLegSupplierThatFailsLeavesItsSettingToTheRobotAndPrintsOneLine() throws Exception {
        Tempo.configureForTesting(mecanum(), PACK);
        Composer route = legRoute(new ReplanningConfigs()
            .drift(() -> {
                throw new IllegalStateException("dashboard offline");
            })
            .rate(() -> Double.NaN)
            .blend(0.1));
        java.io.PrintStream original = System.err;
        java.io.ByteArrayOutputStream captured = new java.io.ByteArrayOutputStream();
        System.setErr(new java.io.PrintStream(captured, true));
        TempoAuto auto;
        try {
            auto = ComposerAccess.newRuntime(route);
        } finally {
            System.setErr(original);
        }
        try {
            for (Composer.SegmentSpec leg : legs(auto)) {
                assertEquals(0.5, leg.replanSettings().trackingErrorThresholdM());
                assertEquals(0.25, leg.replanSettings().minIntervalS());
                assertEquals(0.1, leg.replanSettings().blendDurationS());
            }
        } finally {
            auto.close();
        }
        assertEquals(1, captured.toString().lines()
            .filter(line -> line.startsWith("[Tempo] live config value ignored:")).count());
    }

    @Test
    void aLegSupplierAnsweringInfinityLeavesItsSettingToTheRobot() throws Exception {
        Tempo.configureForTesting(mecanum(), PACK);
        Composer route = legRoute(new ReplanningConfigs()
            .drift(() -> Double.POSITIVE_INFINITY)
            .rate(() -> Double.POSITIVE_INFINITY)
            .blend(() -> Double.POSITIVE_INFINITY));
        java.io.PrintStream original = System.err;
        java.io.ByteArrayOutputStream captured = new java.io.ByteArrayOutputStream();
        System.setErr(new java.io.PrintStream(captured, true));
        TempoAuto auto;
        try {
            auto = ComposerAccess.newRuntime(route);
        } finally {
            System.setErr(original);
        }
        try {
            for (Composer.SegmentSpec leg : legs(auto)) {
                assertEquals(0.5, leg.replanSettings().trackingErrorThresholdM());
                assertEquals(0.25, leg.replanSettings().minIntervalS());
                assertEquals(0.4, leg.replanSettings().blendDurationS());
            }
        } finally {
            auto.close();
        }
        assertEquals(1, captured.toString().lines()
            .filter(line -> line.startsWith("[Tempo] live config value ignored:")).count());
    }

    @Test
    void aHelperThreadNeverRunsALegSupplierTheLoopDidNotRead() throws Exception {
        Tempo.configureForTesting(mecanum(), PACK);
        java.util.Set<String> threads = java.util.concurrent.ConcurrentHashMap.newKeySet();
        Composer route = legRoute(new ReplanningConfigs()
            .drift(() -> {
                threads.add(Thread.currentThread().getName());
                return 0.9;
            })
            .blend(0.1));
        java.io.PrintStream original = System.err;
        java.io.ByteArrayOutputStream captured = new java.io.ByteArrayOutputStream();
        System.setErr(new java.io.PrintStream(captured, true));
        TempoAuto auto;
        try {
            var build = com.tempo.internal.Background.submitUrgent(
                () -> ComposerAccess.newRuntime(route));
            long deadline = System.nanoTime() + 20_000_000_000L;
            while (!build.isDone() && System.nanoTime() < deadline) {
                Thread.sleep(1);
            }
            assertTrue(build.isDone(), "the helper finished the build");
            auto = build.join();
        } finally {
            System.setErr(original);
        }
        try {
            assertTrue(threads.isEmpty(), "the supplier ran on " + threads);
            for (Composer.SegmentSpec leg : legs(auto)) {
                assertEquals(0.5, leg.replanSettings().trackingErrorThresholdM());
                assertEquals(0.1, leg.replanSettings().blendDurationS());
            }
        } finally {
            auto.close();
        }
        assertEquals(1, captured.toString().lines()
            .filter(line -> line.startsWith("[Tempo] live config value ignored:")).count());
    }

    private static com.google.gson.JsonObject legReplan(String routeJson, int leg) {
        return com.google.gson.JsonParser.parseString(routeJson).getAsJsonObject()
            .getAsJsonArray("segments").get(leg).getAsJsonObject().getAsJsonObject("replan");
    }

    @Test
    void aLegFollowsTheLiveRobotForWhatItDoesNotState() throws Exception {
        double[] drift = {0.5};
        double[] rate = {4.0};
        double[] blend = {0.4};
        Tempo.configureForTesting(new TempoConfig().withMecanum(new MecanumConfigs())
            .withFootprint(RobotFootprint.circle(0.4))
            .withLimits(new LimitsConfigs().maxVelocity(3.0).maxAcceleration(4.0))
            .withReplanning(new ReplanningConfigs()
                .drift(() -> drift[0]).rate(() -> rate[0]).blend(() -> blend[0])), PACK);
        Composer route = Composer.startAt(wpiPose(2.0, 2.0, 0.0))
            .originAlliance(Alliance.BLUE)
            .to(4.0, 2.0)
            .replanning(new ReplanningConfigs().drift(0.7))
            .to(6.0, 2.0)
            .replanning(new ReplanningConfigs().drift(Sensitivity.HIGH).blend(0.1));
        TempoAuto first = ComposerAccess.newRuntime(route);
        String firstRoute = first.routeJson();

        drift[0] = 0.8;
        rate[0] = 8.0;
        blend[0] = 0.3;
        assertTrue(LiveConfig.pollNow());
        TempoAuto second = ComposerAccess.newRuntime(route);
        try {
            ReplanSettings stated = legs(second).get(0).replanSettings();
            assertEquals(0.7, stated.trackingErrorThresholdM(), "a stated drift stays");
            assertEquals(1.0 / 8.0, stated.minIntervalS(), "an unstated rate follows the robot");
            assertEquals(0.3, stated.blendDurationS(), "an unstated blend follows the robot");
            ReplanSettings scaled = legs(second).get(1).replanSettings();
            assertEquals(0.4, scaled.trackingErrorThresholdM(), 1e-12,
                "a sensitivity scales the robot's value now");
            assertEquals(1.0 / 8.0, scaled.minIntervalS());
            assertEquals(0.1, scaled.blendDurationS(), "a stated blend stays");

            // what the core runs, for the route built before the change and the one after
            assertEquals(0.25, legReplan(first.routeJson(), 0).get("minIntervalS").getAsDouble());
            assertEquals(firstRoute, first.routeJson(), "a built route keeps what it was built with");
            com.google.gson.JsonObject core = legReplan(second.routeJson(), 0);
            assertEquals(0.7, core.get("trackingErrorThresholdM").getAsDouble());
            assertEquals(0.125, core.get("minIntervalS").getAsDouble());
            assertEquals(0.3, core.get("blendDurationS").getAsDouble());
            assertEquals(0.1, legReplan(second.routeJson(), 1).get("blendDurationS").getAsDouble());
        } finally {
            first.close();
            second.close();
        }
    }

    @Test
    void aLegsStatedSupplierKeepsItsValueWhileItsUnstatedSettingsFollowTheRobot()
            throws Exception {
        double[] rate = {4.0};
        double[] legDrift = {0.6};
        int[] reads = {0};
        Tempo.configureForTesting(new TempoConfig().withMecanum(new MecanumConfigs())
            .withFootprint(RobotFootprint.circle(0.4))
            .withLimits(new LimitsConfigs().maxVelocity(3.0).maxAcceleration(4.0))
            .withReplanning(new ReplanningConfigs().rate(() -> rate[0])), PACK);
        Composer route = legRoute(new ReplanningConfigs().drift(() -> {
            reads[0]++;
            return legDrift[0];
        }));
        TempoAuto first = ComposerAccess.newRuntime(route);
        assertEquals(1, reads[0]);
        legDrift[0] = 0.9;
        rate[0] = 8.0;
        assertTrue(LiveConfig.pollNow());
        TempoAuto second = ComposerAccess.newRuntime(route);
        try {
            ReplanSettings leg = legs(second).get(0).replanSettings();
            assertEquals(0.6, leg.trackingErrorThresholdM());
            assertEquals(0.125, leg.minIntervalS());
            assertEquals(1, reads[0], "a built route does not read its supplier again");
        } finally {
            first.close();
            second.close();
        }
    }

    @Test
    void aRobotChangeALegDoesNotReadKeepsItsAuthoredRoute() throws Exception {
        double[] speed = {3.0};
        Tempo.configureForTesting(new TempoConfig().withMecanum(new MecanumConfigs())
            .withFootprint(RobotFootprint.circle(0.4))
            .withLimits(new LimitsConfigs().maxVelocity(() -> speed[0]).maxAcceleration(4.0))
            .withReplanning(new ReplanningConfigs().drift(0.5)), PACK);
        Composer route = legRoute(new ReplanningConfigs().blend(0.1));
        TempoAuto first = ComposerAccess.newRuntime(route);
        speed[0] = 2.0;
        assertTrue(LiveConfig.pollNow());
        TempoAuto second = ComposerAccess.newRuntime(route);
        try {
            org.junit.jupiter.api.Assertions.assertSame(authoredRoute(first), authoredRoute(second));
        } finally {
            first.close();
            second.close();
        }
    }

    private static com.tempo.internal.AuthoredRoute authoredRoute(TempoAuto auto)
            throws Exception {
        java.lang.reflect.Method built = TempoAuto.class.getDeclaredMethod("builtRoute");
        built.setAccessible(true);
        return ((com.tempo.internal.RouteKey) built.invoke(auto)).route();
    }

    private static final TankSideConfigs TANK_SIDE =
        new TankSideConfigs().motor(edu.wpi.first.math.system.plant.DCMotor.getKrakenX60Foc(1)).ratio(8.45).motorCount(2).wheelRadius(0.0762).statorCurrentLimit(60.0);

    /** a tank route started off its path, retuned at tick 40 when {@code retuned} is given. */
    private static double[][] tankRun(FollowerGains retuned) {
        Tempo.resetForTesting();
        Tempo.configureForTesting(new TempoConfig().withTank(new TankConfigs().left(TANK_SIDE).right(TANK_SIDE).topSpeed(5.5).trackWidth(0.6)).withMass(Units.Kilograms.of(55)).withFootprint(RobotFootprint.circle(0.3)).withLimits(LimitsConfigs.of(TrajectoryConstraints.defaults())).withPID(8.0, 6.0), PACK);
        Composer route = Composer.startAt(wpiPose(2.0, 2.0, 0.0))
            .originAlliance(Alliance.BLUE)
            .to(7.0, 2.0);
        TempoAuto auto = ComposerAccess.newRuntime(route);
        try {
            CorePose pose = new CorePose(2.0, 2.15, 0.1);
            double[][] out = new double[90][2];
            double t = 0.0;
            for (int i = 0; i < out.length; i++) {
                if (i == 40 && retuned != null) {
                    auto.applyGains(retuned);
                }
                CoreSpeeds cmd = auto.tick(pose, t);
                out[i][0] = cmd.vxMps();
                out[i][1] = cmd.omegaRadPs();
                // a plant that answers 80% of the command, so feedback has error to correct.
                double v = 0.8 * cmd.vxMps();
                double w = 0.8 * cmd.omegaRadPs();
                pose = new CorePose(
                    pose.xM() + v * Math.cos(pose.headingRad()) * 0.02,
                    pose.yM() + v * Math.sin(pose.headingRad()) * 0.02,
                    pose.headingRad() + w * 0.02);
                t += 0.02;
            }
            return out;
        } finally {
            auto.close();
        }
    }

    @Test
    void liveGainsRetuneARunningTankRoute() {
        double[][] untouched = tankRun(null);
        double[][] retuned = tankRun(new FollowerGains(2.0, 0.0, 0.0, 1.5, 0.0, 0.0));
        for (int i = 0; i < 40; i++) {
            assertEquals(untouched[i][0], retuned[i][0], 1e-12, "tick " + i);
            assertEquals(untouched[i][1], retuned[i][1], 1e-12, "tick " + i);
        }
        boolean diverged = false;
        for (int i = 40; i < untouched.length && !diverged; i++) {
            diverged = Math.abs(untouched[i][0] - retuned[i][0]) > 1e-6
                || Math.abs(untouched[i][1] - retuned[i][1]) > 1e-6;
        }
        assertTrue(diverged, "retuned gains must change the tank commands");
    }
}
