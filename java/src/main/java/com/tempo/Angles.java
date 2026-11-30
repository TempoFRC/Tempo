package com.tempo;

import edu.wpi.first.math.geometry.Rotation2d;

/**
 * static constructors for headings used by the rotation targeting surface
 * ({@link Composer#rotationTarget(double, Rotation2d)}). Returns WPILib {@link Rotation2d}.
 *
 * <p>keeps call sites unit-explicit: {@code Angles.deg(90)},
 * {@code Angles.turnFraction(0.25)}.
 *
 * <p>every angle here names a heading to face, never an amount to spin. The core
 * wraps each commanded heading into [-pi, pi] before the follower reads it, so
 * {@code deg(450)} and {@code deg(90)} are the same target. Angular rates live
 * on {@link Rates}, which wraps nothing.
 */
public final class Angles {

    private Angles() {}

    /**
     * a heading from degrees.
     *
     * @param degrees the heading, in degrees
     * @return the heading
     */
    public static Rotation2d deg(double degrees) {
        return Rotation2d.fromDegrees(degrees);
    }

    /**
     * a heading from radians.
     *
     * @param radians the heading, in radians
     * @return the heading
     */
    public static Rotation2d rad(double radians) {
        return new Rotation2d(radians);
    }

    /**
     * a heading from a fraction of a full turn: {@code 0.25} faces a quarter turn
     * counter-clockwise, {@code -0.5} faces the opposite direction. The value is not
     * wrapped here: {@code turnFraction(0.75)} is {@code Rotation2d.fromRotations(0.75)},
     * whose {@code getRadians()} reads 4.71 on WPILib 2026 and -1.57 on WPILib 2027. A
     * route faces the same heading either way, the one {@code -0.25} names.
     *
     * @param fraction the heading as a fraction of a full turn, counter-clockwise
     * @return the heading
     */
    public static Rotation2d turnFraction(double fraction) {
        return Rotation2d.fromRotations(fraction);
    }
}
