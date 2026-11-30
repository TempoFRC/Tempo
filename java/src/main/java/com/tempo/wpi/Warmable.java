package com.tempo.wpi;

/**
 * A command that builds route runtimes, first plans, and later-leg plans with known starts
 * while the robot is disabled. A run driven as authored reuses those plans.
 *
 * <p>Implemented by Tempo's route-backed commands. A dashboard/robot-container
 * loop calls {@link #warmup()} from {@code disabledPeriodic} for the currently
 * selected auto; the call does nothing once warm, rebuilds if the
 * alliance changes, and is ignored while the command runs, scheduled or
 * inside a larger command. A command robot code stops warming, such as an auto deselected on
 * the chooser, frees what its warm-up built once 50 disabled loops have warmed other commands and
 * not it, and builds it again when it is warmed again; one auto starting frees the others'. A
 * decorator such as {@code withName} or {@code withTimeout} wraps the command in one that is not
 * warmable, so the chooser holds the Setlist's own command, which already carries the Setlist's
 * name.
 *
 * <p>the expensive work runs on a background thread. A call starts it, or takes in what it
 * finished, and returns; the call that follows the work being done changes nothing, so the loop
 * pays a field read. The command's {@code initialize()} adopts what is ready. On a robot it never
 * waits for what is not: the work moves to a helper at the loop's priority and the run starts on
 * the first loop after it lands. In the replay planning mode of a simulation it waits.
 */
public interface Warmable {
    /**
     * build this command's route runtimes and plans in the background while the robot is
     * disabled. Call it each disabled loop for the selected auto; it returns at once.
     */
    void warmup();

    /**
     * how this command's pre-planning stands: the plans its warm-up asked for, how many have
     * landed, and whether it has finished. A robot program can show it while disabled, for
     * example as a dashboard indicator that the selected auto is ready to run without planning.
     * Read it on the loop that calls {@link #warmup()}.
     *
     * @return the progress; not warmed (0 of 0, not ready) before a warm-up has built its
     *     runtimes
     */
    default WarmProgress warmProgress() {
        return WarmProgress.NOT_WARMED;
    }
}
