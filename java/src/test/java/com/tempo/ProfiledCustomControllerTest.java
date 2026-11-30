package com.tempo;

import com.tempo.config.TestConfigs;
import com.tempo.internal.CoreSpeeds;

import edu.wpi.first.math.kinematics.ChassisSpeeds;

import static com.tempo.TestPoses.wpiPose;

import com.tempo.internal.CorePose;

import static org.junit.jupiter.api.Assertions.*;

import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import com.tempo.internal.ComposerAccess;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.function.DoubleSupplier;
import java.util.concurrent.atomic.AtomicReference;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/** Stateful WPILib controllers track the native obstacle route without integral gain. */
class ProfiledCustomControllerTest {
    @TempDir Path directory;

    private static final class ProfileFollower implements PathFollower {
        private final PIDController x = new PIDController(4, 0, 0);
        private final PIDController y = new PIDController(4, 0, 0);
        private final ProfiledPIDController heading = new ProfiledPIDController(
            5, 0, 0, new TrapezoidProfile.Constraints(12, 24));
        private final DoubleSupplier measuredOmega;
        int resets;
        final List<Boolean> ended = new ArrayList<>();

        ProfileFollower(DoubleSupplier measuredOmega) {
            this.measuredOmega = measuredOmega;
            heading.enableContinuousInput(-Math.PI, Math.PI);
        }

        public void reset(ControlContext ctx) {
            resets++;
            x.reset();
            y.reset();
            heading.reset(ctx.robotPose().getRotation().getRadians(), measuredOmega.getAsDouble());
        }

        public ChassisSpeeds compute(ControlContext ctx) {
            double vx = ctx.setpointVxMps() + x.calculate(ctx.robotPose().getX(), ctx.setpointPose().getX());
            double vy = ctx.setpointVyMps() + y.calculate(ctx.robotPose().getY(), ctx.setpointPose().getY());
            double omega = heading.calculate(ctx.robotPose().getRotation().getRadians(),
                new TrapezoidProfile.State(ctx.setpointPose().getRotation().getRadians(), ctx.setpointOmegaRadPs()))
                + heading.getSetpoint().velocity;
            double cos = Math.cos(ctx.robotPose().getRotation().getRadians());
            double sin = Math.sin(ctx.robotPose().getRotation().getRadians());
            return new ChassisSpeeds(cos * vx + sin * vy, -sin * vx + cos * vy, omega);
        }

        public void end(boolean interrupted) { ended.add(interrupted); }
    }

    @AfterEach
    void cleanup() { Tempo.resetForTesting(); }

    @Test
    void profiledControllerPreservesTheObstacleRouteAndRepeatedAllianceRuns() throws Exception {
        Path pack = directory.resolve("obstacle.toml");
        Files.writeString(pack, """
            [meta]
            name = "Profiled controller"
            year = 2026
            version = 1
            [field]
            lengthM = 20.0
            widthM = 20.0
            origin = "alwaysBlue"
            symmetry = "rotational"
            fieldCenterM = [10.0, 10.0]
            [[obstacles]]
            id = "wall"
            shape = "rectangle"
            minM = [5.0, 4.0]
            maxM = [7.0, 6.0]
            alliance = "neutral"
            """);
        Tempo.configureForTesting(TestConfigs.exact(ReplanSettings.defaults(),
            TrajectoryConstraints.defaults(), FollowerGains.defaults(), RobotFootprint.circle(0.4)), pack);
        List<ProfileFollower> controllers = new ArrayList<>();
        double[] measuredOmega = {0};
        AtomicReference<Alliance> runtimeAlliance = new AtomicReference<>(Alliance.BLUE);
        com.tempo.internal.LiveAlliance.sourceForTesting(runtimeAlliance::get);
        Composer composer = Composer.startAt(wpiPose(2, 5, 3.05))
            .originAlliance(Alliance.BLUE).to(wpiPose(10, 5, -3.05))
            .control(Control.custom(() -> {
                ProfileFollower follower = new ProfileFollower(() -> measuredOmega[0]);
                controllers.add(follower);
                return follower;
            }));
        for (Alliance alliance : List.of(Alliance.BLUE, Alliance.RED, Alliance.BLUE)) {
            runtimeAlliance.set(alliance);
            measuredOmega[0] = 0;
            try (TempoAuto auto = ComposerAccess.newRuntime(composer)) {
                auto.warm();
                CorePose pose = auto.runtimeStartPose();
                double initialY = pose.yM();
                double deviation = 0;
                double now = 0;
                for (int tick = 0; tick < 1500 && !auto.isComplete(now); tick++) {
                    CoreSpeeds cmd = auto.tick(pose, now);
                    assertTrue(Double.isFinite(cmd.omegaRadPs()));
                    double cos = Math.cos(pose.headingRad());
                    double sin = Math.sin(pose.headingRad());
                    pose = new CorePose(pose.xM() + (cos * cmd.vxMps() - sin * cmd.vyMps()) * .02,
                        pose.yM() + (sin * cmd.vxMps() + cos * cmd.vyMps()) * .02,
                        pose.headingRad() + cmd.omegaRadPs() * .02);
                    measuredOmega[0] = cmd.omegaRadPs();
                    deviation = Math.max(deviation, Math.abs(pose.yM() - initialY));
                    if (alliance == Alliance.BLUE) {
                        assertFalse(pose.xM() > 4.8 && pose.xM() < 7.2
                            && pose.yM() > 3.8 && pose.yM() < 6.2, "entered obstacle clearance");
                    }
                    if (auto.arrivedByTolerance(pose, .06, .08)) auto.notifySegmentArrivedByTolerance(now);
                    if (auto.phase() == TempoAuto.Phase.POST_BLOCKING) auto.notifyBlockingDone(now);
                    now += .02;
                }
                assertTrue(auto.isComplete(now));
                assertEquals(0, auto.skippedSegments());
                assertEquals(0, auto.missedSegments());
                assertNull(auto.tickFault());
                if (alliance == Alliance.BLUE) assertTrue(deviation > 1.2);
                double expectedY = alliance == Alliance.BLUE ? 5 : 15;
                assertEquals(10, pose.xM(), .08);
                assertEquals(expectedY, pose.yM(), .08);
                assertEquals(List.of(false), controllers.get(controllers.size() - 1).ended);
            }
        }
        assertEquals(3, controllers.size());
        assertTrue(controllers.stream().allMatch(controller -> controller.resets >= 1));
    }
}
