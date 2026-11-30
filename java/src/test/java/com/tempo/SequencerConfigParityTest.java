package com.tempo;

import com.tempo.config.ModuleConfigs;
import com.tempo.config.LimitsConfigs;
import com.tempo.config.TestConfigs;
import static com.tempo.TestPoses.wpiPose;

import com.tempo.internal.CoreSpeeds;

import com.tempo.internal.CorePose;

import static org.junit.jupiter.api.Assertions.assertTrue;

import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import edu.wpi.first.units.Units;
import java.nio.file.Path;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;

/**
 * The robot-wide angular-velocity cap and follower latency lead reach the core sequencer
 * through the route JSON's {@code maxAngularVelocityRadS} and {@code followerLatencyS}
 * fields. The trace oracle's fixture config leaves both unset; these tests supply them
 * explicitly. The route turns fast enough to reach the angular-velocity cap.
 */
class SequencerConfigParityTest {

    @AfterEach
    void tearDown() {
        Tempo.resetForTesting();
    }

    private double[][] run() {
        return run(null, 90);
    }

    private double[][] run(FollowerGains applyAtTick40) {
        return run(applyAtTick40, 90);
    }

    private double[][] run(FollowerGains applyAtTick40, double capDegPerS) {
        Tempo.resetForTesting();
        Tempo.configureForTesting(
            new TempoConfig()
                .withModule(new ModuleConfigs().wheelRadius(0.0508).topSpeed(4.5).cof(1.1).motor(edu.wpi.first.math.system.plant.DCMotor.getKrakenX60Foc(1)).ratio(6.75).statorCurrentLimit(60.0).motorCount(1))
                .withMass(Units.Kilograms.of(55))
                .withModuleOffsets(
                            new edu.wpi.first.math.geometry.Translation2d(0.3, 0.3),
                            new edu.wpi.first.math.geometry.Translation2d(0.3, -0.3),
                            new edu.wpi.first.math.geometry.Translation2d(-0.3, 0.3),
                            new edu.wpi.first.math.geometry.Translation2d(-0.3, -0.3))
                .withFootprint(RobotFootprint.circle(0.46))
                .withPID(3.0, 4.0)
                // slow enough that a 170-degree turn over a short leg is
                // reference-limited, so the cap binds.
                .withLimits(LimitsConfigs.of(TrajectoryConstraints.defaults())
                    .maxAngularVelocity(Units.DegreesPerSecond.of(capDegPerS))),
            Path.of("../tests/fixtures/planning/fields/rebuilt2026Legacy.toml"));

        Composer route = Composer.startAt(wpiPose(1.5, 6.5, 0))
            .originAlliance(Alliance.BLUE)
            .to(2.5, 4.0, Angles.deg(170));
        TempoAuto auto = com.tempo.internal.ComposerAccess.newRuntime(route);
        try {
            CorePose pose = new CorePose(1.5, 6.5, 0);
            double[][] out = new double[120][3];
            double t = 0.0;
            for (int i = 0; i < out.length; i++) {
                if (i == 40 && applyAtTick40 != null) {
                    auto.applyGains(applyAtTick40);
                }
                CoreSpeeds cmd = auto.tick(pose, t);
                out[i][0] = cmd.vxMps();
                out[i][1] = cmd.vyMps();
                out[i][2] = cmd.omegaRadPs();
                double cos = Math.cos(pose.headingRad());
                double sin = Math.sin(pose.headingRad());
                pose = new CorePose(
                    pose.xM() + (cmd.vxMps() * cos - cmd.vyMps() * sin) * 0.02,
                    pose.yM() + (cmd.vxMps() * sin + cmd.vyMps() * cos) * 0.02,
                    pose.headingRad() + cmd.omegaRadPs() * 0.02);
                t += 0.02;
            }
            return out;
        } finally {
            auto.close();
        }
    }

    private static double peakOmega(double[][] run) {
        double peak = 0.0;
        for (double[] tick : run) {
            peak = Math.max(peak, Math.abs(tick[2]));
        }
        return peak;
    }

    @Test
    void theAngularCapBindsOnTheCoreSequencer() {
        // the cap shapes the planned turn, and heading feedback adds to it unbounded, as
        // PathPlanner's and Choreo's followers add theirs. A robot that drives its commands
        // exactly turns near the cap; feedback on the plan's own steps carries it a little past.
        double capped = peakOmega(run(null, 90));
        double wider = peakOmega(run(null, 180));
        assertTrue(capped > 0.1, "the probe route must exercise rotation");
        assertTrue(capped <= Math.toRadians(90) * 1.15,
            "maxAngularVelocity did not reach the core sequencer: saw "
                + Math.toDegrees(capped) + " deg/s");
        assertTrue(wider > capped * 1.3,
            "a 180 deg/s cap turned no faster than a 90 deg/s one: "
                + Math.toDegrees(wider) + " against " + Math.toDegrees(capped) + " deg/s");
    }

    /**
     * live dashboard gains (applyGains) reach the core sequencer mid-run: retuning at tick
     * 40 changes the commands, measured against an otherwise identical run that is left
     * untouched.
     */
    @Test
    void liveGainsReachTheCoreSequencerMidRun() {
        FollowerGains retuned = new FollowerGains(9.0, 0.0, 0.5, 10.0, 0.0, 0.4);
        double[][] core = run(retuned);
        double[][] untouched = run(null);
        boolean diverged = false;
        for (int i = 0; i < core.length && !diverged; i++) {
            for (int k = 0; k < 3; k++) {
                diverged |= Math.abs(core[i][k] - untouched[i][k]) > 1e-9;
            }
        }
        assertTrue(diverged, "the retuned gains must actually change the commands");
    }
}
