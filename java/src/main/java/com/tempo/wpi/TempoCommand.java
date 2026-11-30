package com.tempo.wpi;

import com.tempo.TempoAuto;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import java.util.function.Consumer;
import java.util.function.Supplier;

/** A team-facing route command backed by the shared route runtime. */
public class TempoCommand extends com.tempo.internal.cmd2.CommandFacade {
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
            Consumer<ChassisSpeeds> output, Supplier<TempoAuto> factory) {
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
            Consumer<ChassisSpeeds> output, Supplier<TempoAuto> factory, ResetPolicy policy) {
        super(new RouteCommand(drive, pose, reset, output, factory, RouteCommand.ResetPolicy.valueOf(java.util.Objects.requireNonNull(policy, "resetPolicy").name())));
    }

    private RouteCommand route() { return (RouteCommand) body; }

    /**
     * the route runtime of the current run, for reading state only; after the run ends it stays
     * readable from its final snapshot.
     *
     * @return the runtime, or null before the run starts
     */
    public TempoAuto auto() { return route().auto(); }

    /**
     * how long the whole first {@code execute()} of this run took.
     *
     * @return the time in microseconds, or empty before that tick has happened
     */
    public java.util.OptionalDouble firstTickMicros() { return route().firstTickMicros(); }

    /**
     * how long the whole of {@code initialize()} took.
     *
     * @return the time in microseconds, or empty until it has finished
     */
    public java.util.OptionalDouble initMicros() { return route().initMicros(); }

    /**
     * how much of {@link #initMicros()} was the pose-reset callback.
     *
     * @return the time in microseconds, zero on a run that did not reset odometry, or empty until
     *     {@code initialize()} has finished
     */
    public java.util.OptionalDouble poseResetMicros() { return route().poseResetMicros(); }

    /**
     * what the run's first leg drove, in the words the {@code [Tempo] first tick} console line
     * prints, such as {@code warm-adopted plan} or {@code live plan (...)}.
     *
     * @return the plan source, or empty until the first tick has run
     */
    public java.util.Optional<String> planSource() { return route().planSource(); }
}
