package com.tempo.config;

import edu.wpi.first.math.geometry.Translation2d;
import java.util.Arrays;
import java.util.List;

/**
 * a mecanum drivetrain. Holonomic: Tempo emits chassis speeds and the robot's
 * {@code MecanumDriveKinematics} turns them into wheel speeds. The planner limits speed by
 * direction relative to the robot, so strafing runs slower than driving forward, and the wheels
 * share their speed between translation and turning. Mecanum has no steerable modules to derive
 * limits from, so pair it with {@link TempoConfig#withLimits(LimitsConfigs)}.
 *
 * <pre>{@code
 * new MecanumConfigs()
 *     .strafeEfficiency(0.75)
 *     .wheelOffsets(frontLeft, frontRight, backLeft, backRight)
 * }</pre>
 *
 * <p>Without {@link #wheelOffsets}, the planner takes the turning radius from the footprint.
 */
public final class MecanumConfigs {

    /** the share of commanded sideways speed a mecanum wheel delivers when unset. */
    public static final double DEFAULT_STRAFE_EFFICIENCY = 0.8;

    private static final String[] WHEELS = {"front-left", "front-right", "back-left", "back-right"};

    private double strafeEfficiency = DEFAULT_STRAFE_EFFICIENCY;
    private double margin = 0.0;
    private List<Translation2d> wheelOffsets;

    /** a mecanum drivetrain strafing at the default efficiency (0.8). */
    public MecanumConfigs() {}

    MecanumConfigs copy() {
        MecanumConfigs out = new MecanumConfigs();
        out.strafeEfficiency = strafeEfficiency;
        out.margin = margin;
        out.wheelOffsets = wheelOffsets;
        return out;
    }

    /**
     * the share of commanded sideways speed the wheels deliver, since the rollers slip when
     * strafing. Finite, above 0 and at most 1; default 0.8. Measure it by commanding a pure
     * strafe and dividing the speed the robot reaches by the speed commanded.
     *
     * @param value the share of commanded sideways speed delivered, in (0, 1]
     * @return this {@code MecanumConfigs}, for chaining
     * @throws IllegalArgumentException if {@code value} is outside (0, 1]
     */
    public MecanumConfigs strafeEfficiency(double value) {
        strafeEfficiency = requireStrafeEfficiency(value);
        return this;
    }

    /**
     * the four wheel positions in the robot frame (+x forward, +y left, meters). The planner
     * takes the turning radius, the largest {@code |x| + |y|} over the wheels, from them;
     * without them it uses the footprint.
     *
     * @param frontLeft front-left wheel position in the robot frame, in meters
     * @param frontRight front-right wheel position in the robot frame, in meters
     * @param backLeft back-left wheel position in the robot frame, in meters
     * @param backRight back-right wheel position in the robot frame, in meters
     * @return this {@code MecanumConfigs}, for chaining
     * @throws IllegalArgumentException if an offset is not finite
     */
    public MecanumConfigs wheelOffsets(
            Translation2d frontLeft, Translation2d frontRight,
            Translation2d backLeft, Translation2d backRight) {
        wheelOffsets = requireWheelOffsets(
            Arrays.asList(frontLeft, frontRight, backLeft, backRight));
        return this;
    }

    /**
     * the fraction of wheel speed and acceleration held for battery sag and roller slip.
     *
     * @param value the fraction held back, in [0, 1); 0 by default
     * @return this {@code MecanumConfigs}, for chaining
     * @throws IllegalArgumentException if {@code value} is outside [0, 1)
     */
    public MecanumConfigs margin(double value) {
        margin = requireMecanumMargin(value);
        return this;
    }

    static double requireMecanumMargin(double margin) {
        if (!Double.isFinite(margin) || margin < 0.0 || margin >= 1.0) {
            throw new IllegalArgumentException(
                "[Tempo] mecanum margin must be finite, at least 0 and below 1");
        }
        return margin;
    }

    static double requireStrafeEfficiency(double efficiency) {
        if (!Double.isFinite(efficiency) || efficiency <= 0.0 || efficiency > 1.0) {
            throw new IllegalArgumentException(
                "[Tempo] mecanum strafe efficiency must be above 0 and at most 1; got "
                    + efficiency);
        }
        return efficiency;
    }

    /** the four offsets, FL, FR, BL, BR, checked wheel by wheel, as an unmodifiable list. */
    static List<Translation2d> requireWheelOffsets(List<Translation2d> offsets) {
        if (offsets.size() != WHEELS.length) {
            throw new IllegalArgumentException(
                "[Tempo] mecanum wheel offsets are four, FL, FR, BL, BR; got " + offsets.size());
        }
        for (int i = 0; i < WHEELS.length; i++) {
            Translation2d offset = offsets.get(i);
            if (offset == null) {
                throw new NullPointerException("[Tempo] mecanum wheel offsets need all four"
                    + " wheels; the " + WHEELS[i] + " offset is missing");
            }
            if (!Double.isFinite(offset.getX()) || !Double.isFinite(offset.getY())) {
                throw new IllegalArgumentException("[Tempo] mecanum wheel offsets must be"
                    + " finite; the " + WHEELS[i] + " offset is not");
            }
        }
        return List.copyOf(offsets);
    }

    TempoConfig.Mecanum resolve() {
        return new TempoConfig.Mecanum(strafeEfficiency, wheelOffsets, margin);
    }
}
