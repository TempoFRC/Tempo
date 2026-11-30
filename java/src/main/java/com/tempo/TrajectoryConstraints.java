package com.tempo;

/**
 * velocity, acceleration, and curvature limits the trajectory generator
 * respects when building a profile. Also the start/end velocities for the
 * profile (usually 0).
 *
 * @param maxVelocityMps top speed, in meters per second
 * @param maxAccelerationMps2 top linear acceleration, in meters per second squared
 * @param maxCentripetalMps2 top centripetal acceleration in turns, in meters per second squared
 * @param startVelocityMps speed at the start of the profile, in meters per second
 * @param endVelocityMps speed at the end of the profile, in meters per second
 * @param maxSteerRateRadps module steer-rate cap, in radians per second; 0 means no cap
 * @param maxAngularVelocityRadS top turn rate, in radians per second; 0 inherits the
 *     robot configuration's value
 * @param maxAngularAccelerationRadS2 top turn acceleration, in radians per second
 *     squared; 0 inherits the robot configuration's value
 */
public record TrajectoryConstraints(
    double maxVelocityMps,
    double maxAccelerationMps2,
    double maxCentripetalMps2,
    double startVelocityMps,
    double endVelocityMps,
    double maxSteerRateRadps,
    double maxAngularVelocityRadS,
    double maxAngularAccelerationRadS2
) {

    /**
     * the caps must be finite and strictly positive; the entry/exit velocities and
     * the optional steer-rate cap must be finite and non-negative (0 = at rest, and
     * 0 steer rate means "no cap").
     *
     * <p>unchecked, a zero or negative max velocity does not fail downstream: it
     * builds a trajectory whose every sample carries time 0, so the leg reports
     * arrival on its first tick with the robot parked on the start pose and the
     * phase still printing DRIVING. Rejecting the value here turns that silent miss
     * into a stack trace naming the offending field.
     *
     * @param maxVelocityMps top speed, in meters per second
     * @param maxAccelerationMps2 top linear acceleration, in meters per second squared
     * @param maxCentripetalMps2 top centripetal acceleration, in meters per second squared
     * @param startVelocityMps speed at the start of the profile, in meters per second
     * @param endVelocityMps speed at the end of the profile, in meters per second
     * @param maxSteerRateRadps module steer-rate cap, in radians per second; 0 means no cap
     * @param maxAngularVelocityRadS top turn rate, in radians per second; 0 inherits the
     *     robot configuration's value
     * @param maxAngularAccelerationRadS2 top turn acceleration, in radians per second
     *     squared; 0 inherits the robot configuration's value
     * @throws IllegalArgumentException if a value is out of range
     */
    public TrajectoryConstraints {
        requirePositive(maxVelocityMps, "maxVelocityMps");
        requirePositive(maxAccelerationMps2, "maxAccelerationMps2");
        requirePositive(maxCentripetalMps2, "maxCentripetalMps2");
        requireNonNegative(startVelocityMps, "startVelocityMps");
        requireNonNegative(endVelocityMps, "endVelocityMps");
        requireNonNegative(maxSteerRateRadps, "maxSteerRateRadps");
        requireNonNegative(maxAngularVelocityRadS, "maxAngularVelocityRadS");
        requireNonNegative(maxAngularAccelerationRadS2, "maxAngularAccelerationRadS2");
    }

    private static void requirePositive(double value, String label) {
        if (!Double.isFinite(value) || value <= 0.0) {
            throw new IllegalArgumentException(label + " must be positive; got " + value);
        }
    }

    /**
     * Linear constraints with angular limits inherited from the robot configuration.
     *
     * @param maxVelocityMps top speed, in meters per second
     * @param maxAccelerationMps2 top linear acceleration, in meters per second squared
     * @param maxCentripetalMps2 top centripetal acceleration, in meters per second squared
     * @param startVelocityMps speed at the start of the profile, in meters per second
     * @param endVelocityMps speed at the end of the profile, in meters per second
     * @param maxSteerRateRadps module steer-rate cap, in radians per second; 0 means no cap
     */
    public TrajectoryConstraints(double maxVelocityMps, double maxAccelerationMps2,
            double maxCentripetalMps2, double startVelocityMps, double endVelocityMps,
            double maxSteerRateRadps) {
        this(maxVelocityMps, maxAccelerationMps2, maxCentripetalMps2,
            startVelocityMps, endVelocityMps, maxSteerRateRadps, 0.0, 0.0);
    }

    private static void requireNonNegative(double value, String label) {
        if (!Double.isFinite(value) || value < 0.0) {
            throw new IllegalArgumentException(
                label + " must be finite and not negative; got " + value);
        }
    }

    /**
     * Five-argument form: leaves the optional module steer-rate cap disabled
     * ({@code 0.0}).
     *
     * @param maxVelocityMps top speed, in meters per second
     * @param maxAccelerationMps2 top linear acceleration, in meters per second squared
     * @param maxCentripetalMps2 top centripetal acceleration, in meters per second squared
     * @param startVelocityMps speed at the start of the profile, in meters per second
     * @param endVelocityMps speed at the end of the profile, in meters per second
     */
    public TrajectoryConstraints(
        double maxVelocityMps,
        double maxAccelerationMps2,
        double maxCentripetalMps2,
        double startVelocityMps,
        double endVelocityMps) {
      this(maxVelocityMps, maxAccelerationMps2, maxCentripetalMps2,
          startVelocityMps, endVelocityMps, 0.0);
    }

    /**
     * Reasonable defaults for a Kraken-swerve FRC robot: 5 m/s max, 6 m/s^2
     * max accel, 8.1 m/s^2 max centripetal, start and end at rest. The
     * centripetal limit ≈ {@code wheel_cof * g * 0.75} at the default
     * μ = 1.1: friction-limited cornering, the out-of-the-box default.
     * must stay byte-identical to the core/FFI default (conformance parity).
     *
     * @return the default constraints
     */
    public static TrajectoryConstraints defaults() {
        return new TrajectoryConstraints(5.0, 6.0, 8.1, 0.0, 0.0);
    }
}
