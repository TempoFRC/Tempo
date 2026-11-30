package com.tempo.config;

/**
 * how touchy the replanner is about drift, relative to the derived threshold
 * (arrival tolerance + robot size). Used as the named values of
 * {@link ReplanningConfigs#drift(Sensitivity)}, which also accepts an
 * exact {@code Distance} for a measured threshold.
 */
public enum Sensitivity {
    /** Replan at half the derived drift threshold; reroutes sooner. */
    HIGH(0.5),
    /** Tolerate double the derived drift threshold before rerouting. */
    LOW(2.0);

    private final double scale;

    Sensitivity(double scale) {
        this.scale = scale;
    }

    double scale() {
        return scale;
    }
}
