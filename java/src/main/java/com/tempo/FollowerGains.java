package com.tempo;

import java.util.Objects;

/**
 * PID gains for the trajectory follower: one {@link PIDConstants} for the
 * translation (xy) axis and one for the rotation (theta) axis.
 *
 * <p>construct it the PathPlanner way: two {@link PIDConstants}, so values
 * tuned in a {@code PPHolonomicDriveController} carry straight over:
 * <pre>{@code
 * new FollowerGains(
 *     new PIDConstants(8.0, 0.0, 0.0),   // translation
 *     new PIDConstants(6.0, 0.0, 0.0));  // rotation
 * }</pre>
 *
 * <p>the six-double shorthand is also accepted for terse configs:
 * <pre>{@code
 * new FollowerGains(3, 0, 0.1, 4, 0, 0.1);  // kpXy, kiXy, kdXy, kpTheta, kiTheta, kdTheta
 * }</pre>
 *
 * <p>Leave ki at 0 and start with a small kd to dampen oscillation;
 * {@link #defaults()} is a reasonable starting point.
 *
 * @param translation gains for the linear (xy) axis
 * @param rotation    gains for the angular (theta) axis
 */
public record FollowerGains(PIDConstants translation, PIDConstants rotation) {

    /**
     * gains for the translation and rotation axes; both are required.
     *
     * @param translation gains for the linear (xy) axis
     * @param rotation gains for the angular (theta) axis
     */
    public FollowerGains {
        Objects.requireNonNull(translation, "translation gains are required");
        Objects.requireNonNull(rotation, "rotation gains are required");
    }

    /**
     * Six-double shorthand: {@code (kpXy, kiXy, kdXy, kpTheta, kiTheta, kdTheta)}.
     * Equivalent to passing two {@link PIDConstants}.
     *
     * @param kpXy proportional gain on translation error
     * @param kiXy integral gain on translation error
     * @param kdXy derivative gain on translation error
     * @param kpTheta proportional gain on heading error
     * @param kiTheta integral gain on heading error
     * @param kdTheta derivative gain on heading error
     */
    public FollowerGains(
            double kpXy, double kiXy, double kdXy,
            double kpTheta, double kiTheta, double kdTheta) {
        this(new PIDConstants(kpXy, kiXy, kdXy), new PIDConstants(kpTheta, kiTheta, kdTheta));
    }

    /**
     * a starting point on every drivetrain: proportional gains 8 (translation) and 6 (rotation).
     *
     * @return the default gains
     */
    public static FollowerGains defaults() {
        return new FollowerGains(new PIDConstants(8.0, 0.0, 0.0), new PIDConstants(6.0, 0.0, 0.0));
    }

    // Flat accessors: used by the native FFI bridge (Replanner) and handy in tests.

    /**
     * proportional gain of the translation axis.
     *
     * @return {@code translation().kP()}
     */
    public double kpXy() { return translation.kP(); }

    /**
     * integral gain of the translation axis.
     *
     * @return {@code translation().kI()}
     */
    public double kiXy() { return translation.kI(); }

    /**
     * derivative gain of the translation axis.
     *
     * @return {@code translation().kD()}
     */
    public double kdXy() { return translation.kD(); }

    /**
     * proportional gain of the rotation axis.
     *
     * @return {@code rotation().kP()}
     */
    public double kpTheta() { return rotation.kP(); }

    /**
     * integral gain of the rotation axis.
     *
     * @return {@code rotation().kI()}
     */
    public double kiTheta() { return rotation.kI(); }

    /**
     * derivative gain of the rotation axis.
     *
     * @return {@code rotation().kD()}
     */
    public double kdTheta() { return rotation.kD(); }
}
