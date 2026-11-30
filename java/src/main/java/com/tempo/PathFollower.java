package com.tempo;

import edu.wpi.first.math.kinematics.ChassisSpeeds;

/**
 * a team-supplied path-following algorithm, run on the Java side. Attach one
 * to a segment with {@link Control#custom(PathFollower)}.
 *
 * <p>called once per tick (~50 Hz) during the segment's DRIVING phase. Tempo
 * still plans the path, replans on drift, publishes the planned trajectory, and
 * decides segment completion by tolerance/timeout; this supplies only the
 * per-tick command.
 *
 * <p>Stateful controllers use {@code Control.custom(MyFollower::new)} to own
 * independent state for each driving leg and run. Callbacks execute on the
 * control-loop thread and must not schedule commands or write to the drivetrain.
 */
@FunctionalInterface
public interface PathFollower {
    /** compute this tick's robot-frame chassis command from the context. */
    ChassisSpeeds compute(ControlContext ctx);

    /** called before the first compute of a driving leg, never during warmup. */
    public default void initialize(ControlContext ctx) { reset(ctx); }

    /** reset controller history after a replaced/rebased plan or a native hold. */
    public default void reset(ControlContext ctx) {}

    /**
     * called once to release this leg's controller resources: true for cancellation, failure, or disposal.
     * a controller returned after its factory cancels the leg receives {@code end(true)}
     * without {@code initialize} or {@code compute} being called.
     */
    public default void end(boolean interrupted) {}
}
