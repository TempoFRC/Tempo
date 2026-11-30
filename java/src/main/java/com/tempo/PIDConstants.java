package com.tempo;

/**
 * PID gains for a single control axis. Tempo's follower uses one
 * {@code PIDConstants} for translation (xy) and one for rotation (theta).
 *
 * <p>this mirrors PathPlanner's {@code PIDConstants}, so values already tuned
 * there carry straight over:
 * <pre>{@code
 * new PIDConstants(5.0)            // kP only
 * new PIDConstants(5.0, 0.1)      // kP and kD
 * new PIDConstants(5.0, 0.0, 0.1) // kP, kI, kD
 * }</pre>
 *
 * @param kP proportional gain
 * @param kI integral gain (usually 0 for a well-modelled drivetrain)
 * @param kD derivative gain
 */
public record PIDConstants(double kP, double kI, double kD) {

    /**
     * Proportional-only gains.
     *
     * @param kP proportional gain
     */
    public PIDConstants(double kP) {
        this(kP, 0.0, 0.0);
    }

    /**
     * Proportional + derivative gains, no integral term.
     *
     * @param kP proportional gain
     * @param kD derivative gain
     */
    public PIDConstants(double kP, double kD) {
        this(kP, 0.0, kD);
    }
}
