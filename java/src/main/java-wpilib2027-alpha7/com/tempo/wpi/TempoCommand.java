package com.tempo.wpi;

import com.tempo.TempoAuto;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import java.util.function.Consumer;
import java.util.function.Supplier;

/** A team-facing route command backed by the shared route runtime. */
public class TempoCommand extends RouteCommand {
    /** whether a run resets odometry to its route's start pose. */
    public enum ResetPolicy {
        /** reset when the route was authored with {@code resetOdometry(true)}. */
        AUTHORED,
        /** reset to the route's start pose on every run. */
        FORCE_RESET,
        /** never reset; the first leg plans from the robot's pose. */
        FORCE_NO_RESET
    }

    /**
     * a command that builds its route from {@code factory} as it initializes and drives it, with
     * the route's own odometry reset.
     *
     * @param drive the drive subsystem the command requires
     * @param pose returns the robot's current field-frame pose each loop
     * @param reset resets the robot's pose estimator
     * @param output applies robot-relative speeds; zero speeds stop the robot
     * @param factory builds the route runtime when the command initializes
     */
    public TempoCommand(Object drive, Supplier<Pose2d> pose, Consumer<Pose2d> reset,
            Consumer<ChassisVelocities> output, Supplier<TempoAuto> factory) {
        this(drive, pose, reset, output, factory, ResetPolicy.AUTHORED);
    }

    /**
     * a command that builds its route from {@code factory} as it initializes and drives it,
     * resetting odometry as {@code policy} says.
     *
     * @param drive the drive subsystem the command requires
     * @param pose returns the robot's current field-frame pose each loop
     * @param reset resets the robot's pose estimator
     * @param output applies robot-relative speeds; zero speeds stop the robot
     * @param factory builds the route runtime when the command initializes
     * @param policy whether a run resets odometry to the route's start pose
     */
    public TempoCommand(Object drive, Supplier<Pose2d> pose, Consumer<Pose2d> reset,
            Consumer<ChassisVelocities> output, Supplier<TempoAuto> factory, ResetPolicy policy) {
        super(drive, pose, reset, output, factory, RouteCommand.ResetPolicy.valueOf(java.util.Objects.requireNonNull(policy, "resetPolicy").name()));
    }

}
