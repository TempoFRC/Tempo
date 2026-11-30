package com.tempo;

import java.util.Objects;

/**
 * Knobs that control when the replanner triggers and how it behaves.
 * see {@link #defaults()} for recommended starting values.
 *
 * @param enabled whether mid-leg replanning runs at all
 * @param trackingErrorThresholdM tracking error that triggers a replan, in meters
 * @param minIntervalS shortest time between two replans, in seconds
 * @param blendDurationS time over which the new plan blends in, in seconds
 * @param asyncReplan whether replans plan on a background thread while the
 *     current trajectory keeps running
 * @param mode where a replan heads after the robot is pushed off its path
 */
public record ReplanSettings(
    boolean enabled,
    double trackingErrorThresholdM,
    double minIntervalS,
    double blendDurationS,
    boolean asyncReplan,
    ReplanMode mode
) {

    /**
     * Refuses a null {@code mode}.
     *
     * @param enabled whether mid-leg replanning runs at all
     * @param trackingErrorThresholdM tracking error that triggers a replan, in meters
     * @param minIntervalS shortest time between two replans, in seconds
     * @param blendDurationS time over which the new plan blends in, in seconds
     * @param asyncReplan whether replans plan on a background thread
     * @param mode where a replan heads after the robot is pushed off its path
     */
    public ReplanSettings {
        Objects.requireNonNull(mode, "mode");
    }

    /**
     * conservative defaults: replanning on, 0.25m error threshold, 10Hz max
     * rate, 250ms blend window, synchronous replans that rejoin the planned
     * path. These match the Rust
     * core's {@code ReplanSettings::default()}.
     *
     * @return the default settings
     */
    public static ReplanSettings defaults() {
        return new ReplanSettings(true, 0.25, 0.1, 0.25, false, ReplanMode.REJOIN_PATH);
    }

    /**
     * a copy with replanning disabled.
     *
     * @return a new {@code ReplanSettings}
     */
    public ReplanSettings disabled() {
        return new ReplanSettings(
            false, trackingErrorThresholdM, minIntervalS, blendDurationS, asyncReplan, mode);
    }

    /**
     * A copy with asynchronous replanning toggled. When on, the tick that
     * trips the tracking-error threshold kicks planning onto a background thread
     * and keeps following the current trajectory; the new route is swapped in
     * (with the usual blend) on the first tick after planning completes. Keeps
     * the control loop wait-free: a route plan can take ~20 ms, a whole 50 Hz
     * loop period, and stalling the loop mid-drive is a control gap at speed.
     * Off by default: synchronous replans are deterministic tick-for-tick
     * (tests, replay). The initial segment plan is always synchronous; it
     * happens while the robot is stationary. In an auto on a robot the same flag
     * makes a leg longer than 8 m plan its opening first
     * ({@link com.tempo.config.ReplanningConfigs#openingFirst(boolean)}).
     *
     * @param on true to plan replans on a background thread
     * @return a new {@code ReplanSettings}
     */
    public ReplanSettings asyncReplan(boolean on) {
        return new ReplanSettings(
            enabled, trackingErrorThresholdM, minIntervalS, blendDurationS, on, mode);
    }

    /**
     * A copy with the given {@link ReplanMode}: where a replan heads after the
     * robot is pushed off its path. {@link ReplanMode#REJOIN_PATH} (the default)
     * returns to the planned path ahead and follows it;
     * {@link ReplanMode#NEW_PATH} plans a new path straight to the leg's end.
     *
     * @param mode where a replan heads; not null
     * @return a new {@code ReplanSettings}
     */
    public ReplanSettings mode(ReplanMode mode) {
        return new ReplanSettings(
            enabled, trackingErrorThresholdM, minIntervalS, blendDurationS, asyncReplan,
            Objects.requireNonNull(mode, "mode"));
    }
}
