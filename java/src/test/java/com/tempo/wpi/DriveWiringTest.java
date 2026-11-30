package com.tempo.wpi;

import com.tempo.config.MecanumConfigs;
import com.tempo.config.LimitsConfigs;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;

import com.tempo.Tempo;
import com.tempo.internal.ConfigAccess;
import com.tempo.TrajectoryConstraints;
import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Subsystem;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * each {@code Tempo.configure(getPose, resetPose, getRobotRelativeSpeeds, driveRobotRelative,
 * config[, isRedAlliance][, driveSubsystem])} form installs its config and binds the drivetrain it is given, with
 * and without the scheduler, from method references and lambdas alike, and refuses a missing
 * argument by name before it installs anything.
 */
class DriveWiringTest {

    /** a drivetrain with the methods robot code passes to {@code Tempo.configure}. */
    private static final class Drive implements Subsystem {
        final ChassisSpeeds measured = new ChassisSpeeds(1.5, 0.0, 0.0);
        ChassisSpeeds commanded;
        Pose2d reset;
        Pose2d getPose() { return new Pose2d(); }
        void resetPose(Pose2d pose) { reset = pose; }
        ChassisSpeeds getRobotRelativeSpeeds() { return measured; }
        void driveRobotRelative(ChassisSpeeds speeds) { commanded = speeds; }
    }

    private final Drive drive = new Drive();

    private static TempoConfig config() {
        return new TempoConfig().withMecanum(new MecanumConfigs()).withFootprint(RobotFootprint.square(0.2)).withLimits(LimitsConfigs.of(TrajectoryConstraints.defaults()));
    }

    @BeforeEach
    @AfterEach
    void reset() {
        Setlist.resetForTesting();
        Tempo.resetForTesting();
    }

    @Test
    void theSubsystemFormInstallsTheConfigAndBindsTheSubsystem() {
        TempoConfig config = config();
        Tempo.configure(drive::getPose, drive::resetPose, drive::getRobotRelativeSpeeds,
            drive::driveRobotRelative, config, drive);
        assertSame(ConfigAccess.frozen(config), Tempo.config());
        Setlist.Bindings bound = Setlist.sharedBindings();
        assertSame(drive, bound.drive());
        assertSame(drive.measured, bound.robotRelativeSpeeds().get());

        // each callback lands on the method it was passed for
        ChassisSpeeds command = new ChassisSpeeds(0.5, 0.0, 0.0);
        bound.velocityRunner().accept(command);
        assertSame(command, drive.commanded);
        Pose2d start = new Pose2d(1.0, 2.0, new edu.wpi.first.math.geometry.Rotation2d());
        bound.poseSetter().accept(start);
        assertSame(start, drive.reset);

        TempoConfig again = config();
        Tempo.configure(() -> new Pose2d(), pose -> { }, () -> drive.measured, speeds -> { },
            again, drive);
        assertSame(ConfigAccess.frozen(again), Tempo.config());
        assertSame(drive, Setlist.sharedBindings().drive());
        assertSame(drive.measured, Setlist.sharedBindings().robotRelativeSpeeds().get());
    }

    @Test
    void theSchedulerFreeFormInstallsTheConfigAndBindsNoSubsystem() {
        TempoConfig config = config();
        Tempo.configure(drive::getPose, drive::resetPose, drive::getRobotRelativeSpeeds,
            drive::driveRobotRelative, config);
        assertSame(ConfigAccess.frozen(config), Tempo.config());
        assertNotSame(drive, Setlist.sharedBindings().drive());
        assertSame(drive.measured, Setlist.sharedBindings().robotRelativeSpeeds().get());

        Tempo.configure(() -> new Pose2d(), pose -> { }, () -> null, speeds -> { }, config());
        assertNotSame(drive, Setlist.sharedBindings().drive());
        assertNull(Setlist.sharedBindings().robotRelativeSpeeds().get());
    }

    @Test
    void aMissingArgumentIsRefusedByNameBeforeAnythingIsInstalled() {
        TempoConfig config = config();
        assertEquals("getPose is required", assertThrows(NullPointerException.class,
            () -> Tempo.configure(null, drive::resetPose, drive::getRobotRelativeSpeeds,
                drive::driveRobotRelative, config, drive)).getMessage());
        assertEquals("resetPose is required", assertThrows(NullPointerException.class,
            () -> Tempo.configure(drive::getPose, null, drive::getRobotRelativeSpeeds,
                drive::driveRobotRelative, config, drive)).getMessage());
        assertEquals("getRobotRelativeSpeeds is required", assertThrows(NullPointerException.class,
            () -> Tempo.configure(drive::getPose, drive::resetPose, null,
                drive::driveRobotRelative, config, drive)).getMessage());
        assertEquals("getRobotRelativeSpeeds is required", assertThrows(NullPointerException.class,
            () -> Tempo.configure(drive::getPose, drive::resetPose, null,
                drive::driveRobotRelative, config)).getMessage());
        assertEquals("driveRobotRelative is required", assertThrows(NullPointerException.class,
            () -> Tempo.configure(drive::getPose, drive::resetPose,
                drive::getRobotRelativeSpeeds, null, config, drive)).getMessage());
        assertEquals("config is required", assertThrows(NullPointerException.class,
            () -> Tempo.configure(drive::getPose, drive::resetPose,
                drive::getRobotRelativeSpeeds, drive::driveRobotRelative, null, drive))
            .getMessage());
        assertEquals("driveSubsystem is required", assertThrows(NullPointerException.class,
            () -> Tempo.configure(drive::getPose, drive::resetPose,
                drive::getRobotRelativeSpeeds, drive::driveRobotRelative, config, (Object) null))
            .getMessage());
        assertEquals("driveSubsystem is required", assertThrows(NullPointerException.class,
            () -> Tempo.configure(drive::getPose, drive::resetPose,
                drive::getRobotRelativeSpeeds, drive::driveRobotRelative, config, () -> true,
                null)).getMessage());
        assertFalse(Tempo.isReady());
        assertFalse(Setlist.isConfigured());
    }

    @Test
    void anObjectThatIsNoSubsystemIsRefusedBeforeAnythingIsInstalled() {
        assertThrows(IllegalArgumentException.class,
            () -> Tempo.configure(drive::getPose, drive::resetPose,
                drive::getRobotRelativeSpeeds, drive::driveRobotRelative, config(),
                new Object()));
        assertFalse(Tempo.isReady());
        assertFalse(Setlist.isConfigured());
    }
}
