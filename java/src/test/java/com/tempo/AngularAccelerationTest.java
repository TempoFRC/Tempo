package com.tempo;

import com.tempo.config.ModuleConfigs;
import com.tempo.config.ReplanningConfigs;
import com.tempo.config.MecanumConfigs;
import com.tempo.config.LimitsConfigs;
import com.tempo.config.TestConfigs;
import edu.wpi.first.math.geometry.Pose2d;

import com.tempo.internal.CoreSpeeds;

import com.tempo.internal.CorePose;

import static edu.wpi.first.units.Units.*;
import static org.junit.jupiter.api.Assertions.*;

import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import com.tempo.internal.HeadingSpec;
import com.tempo.internal.Point2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.system.plant.DCMotor;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

class AngularAccelerationTest {
    private static final double ALPHA = 0.5;
    private static final CorePose START = new CorePose(2, 5, 0);
    @TempDir Path temporary;

    private void configure(double alpha) throws IOException {
        Path pack = temporary.resolve("field.toml");
        Files.writeString(pack, """
            [meta]
            name = "Angular acceleration"
            year = 2026
            version = 1
            [field]
            lengthM = 20.0
            widthM = 10.0
            origin = "alwaysBlue"
            symmetry = "none"
            """);
        TestConfigs.Part swerve = c -> c.withModule(new ModuleConfigs().wheelRadius(0.0508).topSpeed(4.5).cof(1.1).motor(DCMotor.getKrakenX60Foc(1)).ratio(6.75).statorCurrentLimit(60).motorCount(1)).withMass(Kilograms.of(55)).withModuleOffsets(new Translation2d(0.3, 0.3), new Translation2d(0.3, -0.3), new Translation2d(-0.3, 0.3), new Translation2d(-0.3, -0.3)).withLimits(new LimitsConfigs().maxAngularVelocity(RadiansPerSecond.of(2)).maxAngularAcceleration(RadiansPerSecondPerSecond.of(alpha)));
        Tempo.configureForTesting(TestConfigs.assemble(swerve, c -> c.withFootprint(RobotFootprint.circle(0.3)), c -> c.withReplanning(ReplanningConfigs.off())), pack);
    }

    @AfterEach
    void close() {
        Tempo.resetForTesting();
    }

    /**
     * asserts that the planned heading, sampled every 5 ms over the first ten seconds, turns no
     * faster than {@code omegaLimit} and changes its rate no faster than {@code alphaLimit}
     */
    private static void assertPlanWithin(Replanner replanner, double omegaLimit, double alphaLimit) {
        double dt = 0.005;
        double previousHeading = replanner.targetPose(0).getRotation().getRadians();
        double previousRate = Double.NaN;
        for (int i = 1; i <= 2000; i++) {
            double heading = replanner.targetPose(i * dt).getRotation().getRadians();
            double rate = Math.IEEEremainder(heading - previousHeading, 2 * Math.PI) / dt;
            assertTrue(Math.abs(rate) <= omegaLimit + 1e-6,
                "the plan turns at " + rate + " rad/s at " + i * dt + " s");
            if (!Double.isNaN(previousRate)) {
                assertTrue(Math.abs(rate - previousRate) <= alphaLimit * dt + 1e-6,
                    "the plan's turn rate changes at " + (rate - previousRate) / dt
                        + " rad/s^2 at " + i * dt + " s");
            }
            previousHeading = heading;
            previousRate = rate;
        }
    }

    /**
     * the commands of a route the robot follows exactly, heading integrated from each command:
     * with nothing for feedback to correct, they are the plan's own turn
     */
    private static double[] followedOmegas(TempoAuto auto, int ticks) {
        double[] omegas = new double[ticks + 1];
        double heading = START.headingRad();
        for (int i = 0; i <= ticks; i++) {
            omegas[i] = auto.tick(new CorePose(START.xM(), START.yM(), heading), i * 0.02)
                .omegaRadPs();
            heading += omegas[i] * 0.02;
        }
        return omegas;
    }

    @Test
    void standaloneReplannerLimitsItsPlanAndFeedbackExceedsIt() throws IOException {
        configure(ALPHA);
        try (Replanner replanner = Replanner.build(Tempo.pack(), Tempo.config(), Alliance.NEUTRAL,
                HeadingSpec.toAngle(0, Math.PI / 2), START, new Point2d(2.1, 5), 0)) {
            CorePose afterOneSecond = replanner.coreTargetPose(1);
            assertNotNull(afterOneSecond);
            assertTrue(afterOneSecond.headingRad() > 0);
            assertTrue(afterOneSecond.headingRad() <= ALPHA / 2 + 1e-6);
            assertEquals(Math.PI / 2, replanner.targetPose(1000).getRotation().getRadians(), 1e-6);
            assertPlanWithin(replanner, 2.0, ALPHA);
            // a robot held at its start falls behind the plan, and the heading feedback asks
            // for more than the plan's limits, as PathPlanner's and Choreo's followers do
            double previousOmega = replanner.tick(START, 0).omegaRadPs();
            double largestStep = 0;
            for (int i = 1; i <= 150; i++) {
                double omega = replanner.tick(START, i * 0.02).omegaRadPs();
                largestStep = Math.max(largestStep, Math.abs(omega - previousOmega));
                previousOmega = omega;
            }
            assertTrue(largestStep > ALPHA * 0.02, "feedback stayed inside the plan's limit");
        }
    }

    @Test
    void standalonePathAngularLimitsIntersectRobotCaps() throws IOException {
        for (double[] limits : new double[][] {
                {0.0, 0.1, 0.2}, {0.5, 0.1, 0.2}, {0.1, 3.0, 2.0}, {0.2, 0.0, 0.0}}) {
            configure(limits[0]);
            var linear = Tempo.config().constraints();
            var config = TestConfigs.withConstraints(Tempo.config(), new TrajectoryConstraints(
                linear.maxVelocityMps(), linear.maxAccelerationMps2(), linear.maxCentripetalMps2(),
                linear.startVelocityMps(), linear.endVelocityMps(), linear.maxSteerRateRadps(),
                limits[1], limits[2]));
            double omegaLimit = limits[1] > 0 ? Math.min(2.0, limits[1]) : 2.0;
            double alphaLimit = limits[2] > 0
                ? Math.min(limits[2], limits[0] > 0 ? limits[0] : Double.POSITIVE_INFINITY)
                : limits[0];
            try (Replanner replanner = Replanner.build(Tempo.pack(), config, Alliance.NEUTRAL,
                    HeadingSpec.toAngle(0, Math.PI / 2), START, new Point2d(2.1, 5), 0)) {
                assertTrue(replanner.targetPose(1).getRotation().getRadians() > 0);
                assertTrue(replanner.targetPose(1).getRotation().getRadians() <= alphaLimit / 2 + 1e-6);
                assertEquals(Math.PI / 2, replanner.targetPose(1000).getRotation().getRadians(), 1e-6);
                assertPlanWithin(replanner, omegaLimit, alphaLimit);
            }
            Tempo.resetForTesting();
        }
    }

    @Test
    void composerForwardsAngularAccelerationToTheCore() throws IOException {
        configure(ALPHA);
        Composer route = Composer.startAt(START).originAlliance(Alliance.NEUTRAL)
            .to(2.1, 5, Angles.deg(90));
        try (TempoAuto auto = com.tempo.internal.ComposerAccess.newRuntime(route)) {
            double[] omegas = followedOmegas(auto, 100);
            for (int i = 1; i < omegas.length; i++) {
                assertTrue(Math.abs(omegas[i] - omegas[i - 1]) <= ALPHA * 0.02 + 1e-6,
                    "the planned turn's rate changed too fast at tick " + i);
            }
            assertTrue(omegas[omegas.length - 1] > 0.1);
        }
    }

    @Test
    void legAngularLimitsReachTheRuntimeAndRemainSticky() throws IOException {
        for (double robotAlpha : new double[] {0.0, 0.5}) {
            configure(robotAlpha);
            Composer route = Composer.startAt(START).originAlliance(Alliance.NEUTRAL)
                .limits(4, 3, 4, 0.1, 0.2).to(2.1, 5, Angles.deg(90))
                .to(3, 5).limits(4, 3, 4).to(4, 5);
            try (TempoAuto auto = com.tempo.internal.ComposerAccess.newRuntime(route)) {
                assertEquals(0.2, auto.segmentsView().get(0).constraints().maxAngularAccelerationRadS2());
                assertEquals(0.2, auto.segmentsView().get(1).constraints().maxAngularAccelerationRadS2());
                assertEquals(0.0, auto.segmentsView().get(2).constraints().maxAngularAccelerationRadS2());
                double[] omegas = followedOmegas(auto, 100);
                for (int i = 1; i < omegas.length; i++) {
                    assertTrue(Math.abs(omegas[i]) <= 0.1 + 1e-6);
                    assertTrue(Math.abs(omegas[i] - omegas[i - 1]) <= 0.2 * 0.02 + 1e-6);
                }
                assertTrue(omegas[omegas.length - 1] > 0.01);
            }
            Tempo.resetForTesting();
        }
    }

    @Test
    void angularConstraintsValidateAndSurvivePresetScaling() {
        TrajectoryConstraints limits = new TrajectoryConstraints(4, 3, 2, 0, 0, 0, 1.2, 2.4);
        for (Speed speed : new Speed[] {Speed.FULL, Speed.CAREFUL}) {
            assertEquals(1.2, speed.of(limits).maxAngularVelocityRadS());
            assertEquals(2.4, speed.of(limits).maxAngularAccelerationRadS2());
        }
        assertEquals(0.6, Speed.HALF.of(limits).maxAngularVelocityRadS(), 1e-12);
        assertEquals(1.2, Speed.HALF.of(limits).maxAngularAccelerationRadS2(), 1e-12);
        assertEquals(0.3, Speed.CRAWL.of(limits).maxAngularVelocityRadS(), 1e-12);
        assertEquals(0.6, Speed.CRAWL.of(limits).maxAngularAccelerationRadS2(), 1e-12);
        var config = LimitsConfigs.of(limits)
            .maxAngularAcceleration(RadiansPerSecondPerSecond.of(0.7));
        var resolved = new TempoConfig().withMecanum(new MecanumConfigs()).withLimits(config)
            .withFootprint(RobotFootprint.circle(0.3)).constraints();
        assertEquals(1.2, resolved.maxAngularVelocityRadS());
        assertEquals(0.7, resolved.maxAngularAccelerationRadS2());
        for (double invalid : new double[] {-1, Double.NaN, Double.POSITIVE_INFINITY}) {
            assertThrows(IllegalArgumentException.class, () -> new TrajectoryConstraints(4, 3, 2, 0, 0, 0, invalid, 1));
            assertThrows(IllegalArgumentException.class, () -> new TrajectoryConstraints(4, 3, 2, 0, 0, 0, 1, invalid));
        }
    }

    @Test
    void invalidInputsSlowTheRobotWithoutRunningCallbacks() throws IOException {
        configure(ALPHA);
        for (boolean invalidTime : new boolean[] {false, true}) {
            int[] calls = {0};
            Composer route = Composer.startAt(START).originAlliance(Alliance.NEUTRAL)
                .to(2.1, 5, Angles.deg(90))
                .endWhen(() -> { calls[0]++; return false; });
            try (TempoAuto auto = com.tempo.internal.ComposerAccess.newRuntime(route)) {
                double omega = 0;
                for (int i = 0; i <= 100; i++) {
                    omega = auto.tick(START, i * 0.02).omegaRadPs();
                }
                assertTrue(omega > 0.1);
                int before = calls[0];
                CorePose pose = invalidTime ? START : new CorePose(Double.NaN, 5, 0);
                CoreSpeeds rejected = auto.tick(pose, invalidTime ? Double.NaN : 2.02);
                if (invalidTime) {
                    // no clock to slow the command over
                    assertEquals(CoreSpeeds.ZERO, rejected);
                } else {
                    // a loop without a pose slows the turn at the angular acceleration limit
                    assertTrue(rejected.omegaRadPs() < omega
                        && rejected.omegaRadPs() >= omega - ALPHA * 0.02 - 1e-9,
                        omega + " -> " + rejected);
                }
                assertEquals(before, calls[0]);
                assertTrue(auto.tick(START, 2.04).omegaRadPs() > 0.0);
            }
        }
    }
}
