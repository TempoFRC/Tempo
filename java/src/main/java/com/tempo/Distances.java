package com.tempo;

import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Distance;

/**
 * static constructors for distance values, keeping call sites unit-explicit
 * (the distance analog of {@link Angles} and {@link Rates}): {@code Distances.inches(6)},
 * {@code Distances.meters(0.5)}.
 */
public final class Distances {
    private Distances() {}

    /**
     * a distance in meters.
     *
     * @param m the distance, in meters
     * @return the distance
     */
    public static Distance meters(double m) {
        return Units.Meters.of(m);
    }

    /**
     * a distance in inches.
     *
     * @param in the distance, in inches
     * @return the distance
     */
    public static Distance inches(double in) {
        return Units.Inches.of(in);
    }

    /**
     * a distance in feet.
     *
     * @param ft the distance, in feet
     * @return the distance
     */
    public static Distance feet(double ft) {
        return Units.Feet.of(ft);
    }
}
