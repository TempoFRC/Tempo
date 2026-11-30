package com.tempo;

import edu.wpi.first.math.geometry.Pose2d;
import java.util.Optional;

/**
 * an autonomous routine that runs with or without the command scheduler: a {@link Composer}
 * route or a {@code Setlist}. Authoring is the same for every team; only the lines that start
 * it differ.
 *
 * <pre>{@code
 * // command-based
 * public void autonomousInit() { auto.schedule(); }
 *
 * // without the command scheduler
 * public void autonomousInit() { auto.start(); }
 * public void robotPeriodic()  { Tempo.update(); }
 * public void disabledInit()   { Tempo.stop(); }
 * }</pre>
 *
 * <p>An action-tree or state-machine auto wraps {@link #start()} and {@link #isFinished()}.
 */
public interface Auto {
    /**
     * the starting pose in the current alliance's frame, empty unless every possible path
     * reaches a route with an authored start and all candidate first poses are identical.
     */
    default Optional<Pose2d> getStartPose() { return Optional.empty(); }

    /**
     * the ending pose in the current alliance's frame, empty unless every possible path
     * finishes its last route at the same fixed pose.
     */
    default Optional<Pose2d> getEndPose() { return Optional.empty(); }

    /**
     * schedule a fresh command that runs this auto on the command scheduler. {@link #isFinished()}
     * and {@link #cancel()} then act on this run.
     */
    void schedule();

    /**
     * start this auto. On a robot whose drivetrain was given without a subsystem it runs without
     * the command scheduler: any auto Tempo is running ends first, and {@link Tempo#update()}
     * runs it one loop at a time until it finishes. Given with its subsystem, it schedules the
     * auto's command.
     */
    void start();

    /**
     * whether the latest run, begun by {@link #start()} or {@link #schedule()}, has ended: it
     * finished, or {@link #cancel()}, {@link Tempo#stop()} or the command scheduler ended it.
     * False before the first run and while it runs.
     */
    boolean isFinished();

    /**
     * end the latest run, begun by {@link #start()} or {@link #schedule()}, and cancel the
     * command {@link #schedule()} scheduled.
     */
    void cancel();

    /**
     * build the routes and plans of the run {@link #start()} will begin while the robot is
     * disabled, so its first loop drives at once. Call it from {@code disabledPeriodic()} for the
     * selected auto; it does nothing while that run is live.
     */
    void warmup();
}
