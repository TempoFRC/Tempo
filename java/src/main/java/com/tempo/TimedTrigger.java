package com.tempo;

import com.tempo.internal.commands.Lifecycle;

/**
 * A command attached to a specific moment within a path segment (or
 * within the whole auto). Built by {@link Composer#run}; evaluated each tick by the
 * runtime command wrapper.
 *
 * @param lifecycle The command lifecycle started when the trigger fires.
 * @param value   Numeric threshold whose meaning depends on {@link #mode}:
 *                <ul>
 *                  <li>{@link TimingMode#FRACTION}: legacy, 0.0-1.0 fraction of
 *                      the current segment's planned duration. No authoring call
 *                      writes it; routes that carry it still load.</li>
 *                  <li>{@link TimingMode#SEGMENT_SECONDS}: seconds elapsed
 *                      since the current segment started driving.</li>
 *                  <li>{@link TimingMode#AUTO_SECONDS}: seconds elapsed since
 *                      the entire auto started.</li>
 *                  <li>{@link TimingMode#SPATIAL_PROGRESS}: 0.0-1.0 fraction of
 *                      the distance along the current segment's planned path
 *                      ({@link Condition#progress(double)}).</li>
 *                  <li>{@link TimingMode#PATH_PROGRESS}: 0.0-1.0 fraction of the
 *                      distance along the current segment's planned path, the start
 *                      of a window when {@code endFraction} is set; what
 *                      {@link Composer#run(double, Object)} writes.</li>
 *                  <li>{@link TimingMode#CONDITION}: the remaining distance in
 *                      meters for {@link Condition#remaining}, else unused.</li>
 *                </ul>
 * @param mode    Which clock the {@code value} is measured against.
 * @param declarationId Stable non-zero identity for an explicit Rust-owned
 *                      trigger, or zero for a legacy host trigger.
 * @param endFraction End of a path-distance window, or null for a point trigger.
 * @param condition the {@link Condition} a {@link TimingMode#CONDITION} trigger watches, or
 *                  null for every other mode.
 */
public record TimedTrigger(
        Lifecycle lifecycle, double value, TimingMode mode, int declarationId, Double endFraction,
        Condition condition
) implements com.tempo.wpi.CommandResults.Value {

    /**
     * A trigger without an explicit declaration or condition.
     *
     * @param command the command to run, a WPILib {@code Command}
     * @param value the threshold, read as {@code mode} says
     * @param mode which clock {@code value} is measured against
     */
    public TimedTrigger(Object command, double value, TimingMode mode) {
        this(command, value, mode, 0, null, null);
    }

    /**
     * A trigger without a condition payload.
     *
     * @param command the command to run, a WPILib {@code Command}
     * @param value the threshold, read as {@code mode} says
     * @param mode which clock {@code value} is measured against
     * @param declarationId stable non-zero identity for an explicit trigger, or zero for a
     *     legacy one
     * @param endFraction end of a path-distance window, or null for a point trigger
     */
    public TimedTrigger(
            Object command, double value, TimingMode mode, int declarationId, Double endFraction) {
        this(command, value, mode, declarationId, endFraction, null);
    }

    /**
     * A trigger from any command value.
     *
     * @param command the command to run, a WPILib {@code Command}
     * @param value the threshold, read as {@code mode} says
     * @param mode which clock {@code value} is measured against
     * @param declarationId stable non-zero identity for an explicit trigger, or zero for a
     *     legacy one
     * @param endFraction end of a path-distance window, or null for a point trigger
     * @param condition the condition a {@link TimingMode#CONDITION} trigger watches, or null
     */
    public TimedTrigger(Object command, double value, TimingMode mode, int declarationId,
            Double endFraction, Condition condition) {
        this(Lifecycle.from(command), value, mode, declarationId, endFraction, condition);
    }

    /**
     * checks that an explicit mode carries a non-zero declaration id, a legacy mode carries
     * zero, and only a {@link TimingMode#CONDITION} trigger carries a condition.
     *
     * @param lifecycle the command lifecycle started when the trigger fires
     * @param value the threshold, read as {@code mode} says
     * @param mode which clock {@code value} is measured against
     * @param declarationId stable non-zero identity for an explicit trigger, or zero for a
     *     legacy one
     * @param endFraction end of a path-distance window, or null for a point trigger
     * @param condition the condition a {@link TimingMode#CONDITION} trigger watches, or null
     */
    public TimedTrigger {
        java.util.Objects.requireNonNull(lifecycle, "command");
        java.util.Objects.requireNonNull(mode, "mode");
        if (mode.isExplicit() && declarationId <= 0) {
            throw new IllegalArgumentException("explicit trigger declarationId must be non-zero");
        }
        if (!mode.isExplicit() && declarationId != 0) {
            throw new IllegalArgumentException("legacy trigger declarationId must remain zero");
        }
        if ((mode == TimingMode.CONDITION) != (condition != null)) {
            throw new IllegalArgumentException("CONDITION triggers carry a Condition; others must not");
        }
    }

    /** which clock a trigger's {@code value} is measured against. */
    public enum TimingMode {
        /**
         * legacy: a fraction of the leg's planned duration. No authoring call writes it; routes
         * that carry it still load.
         */
        FRACTION,
        /** seconds since the current leg started driving. */
        SEGMENT_SECONDS,
        /** seconds since the auto started. */
        AUTO_SECONDS,
        /** seconds on the leg's nominal trajectory clock. */
        NOMINAL_TRAJECTORY_SECONDS,
        /** a fraction of the leg's nominal trajectory duration. */
        NOMINAL_TRAJECTORY_FRACTION,
        /** a fraction of distance along the leg's planned path. */
        SPATIAL_PROGRESS,
        /** a point or window, as fractions of distance along the leg's planned path. */
        PATH_PROGRESS,
        /** a fraction of the entire drive, across its authored waypoints. */
        DRIVE_PROGRESS,
        /**
         * fires when a {@link Condition} leaf (passed/entered/exited/when) goes true,
         * host-evaluated per tick.
         */
        CONDITION;

        /**
         * whether triggers of this mode carry a non-zero declaration id.
         *
         * @return true for the explicit modes
         */
        public boolean isExplicit() {
            return this == NOMINAL_TRAJECTORY_SECONDS
                    || this == NOMINAL_TRAJECTORY_FRACTION
                    || this == SPATIAL_PROGRESS
                    || this == PATH_PROGRESS
                    || this == DRIVE_PROGRESS;
        }
    }
}
