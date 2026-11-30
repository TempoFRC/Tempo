package com.tempo;

import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.AngularVelocity;

/**
 * static constructors for angular rates used by the rotation targeting surface
 * (the turn-rate caps of {@link Composer#rotationTarget} and {@link Composer#aimTarget}).
 * Returns WPILib {@link AngularVelocity}.
 *
 * <p>keeps call sites unit-explicit: {@code Rates.degPerSec(180)},
 * {@code Rates.rotPerSec(2)}.
 *
 * <p>a rate is a magnitude, so nothing here is wrapped: {@code rotPerSec(2)}
 * is two full turns per second. Headings live on {@link Angles}, which
 * the core does wrap into [-pi, pi].
 */
public final class Rates {

    private Rates() {}

    /**
     * an angular velocity in degrees per second.
     *
     * @param degreesPerSecond the rate, in degrees per second
     * @return the angular velocity
     */
    public static AngularVelocity degPerSec(double degreesPerSecond) {
        return Units.DegreesPerSecond.of(degreesPerSecond);
    }

    /**
     * an angular velocity in radians per second.
     *
     * @param radiansPerSecond the rate, in radians per second
     * @return the angular velocity
     */
    public static AngularVelocity radPerSec(double radiansPerSecond) {
        return Units.RadiansPerSecond.of(radiansPerSecond);
    }

    /**
     * an angular velocity in rotations (turns) per second.
     *
     * @param rotationsPerSecond the rate, in rotations per second
     * @return the angular velocity
     */
    public static AngularVelocity rotPerSec(double rotationsPerSecond) {
        return Units.RotationsPerSecond.of(rotationsPerSecond);
    }
}
