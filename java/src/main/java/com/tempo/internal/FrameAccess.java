package com.tempo.internal;

import com.tempo.config.RobotFootprint;

import java.util.function.Function;

/**
 * internal access to the rectangular drivetrain frame and the bumpers a {@link RobotFootprint}
 * was composed from, which the default angular acceleration takes the chassis inertia from
 * ({@link AngularDefaults}).
 */
public final class FrameAccess {
    private static volatile Function<RobotFootprint, double[]> frame;

    private FrameAccess() {}

    /** installed once by {@link RobotFootprint} as it initializes. */
    public static void install(Function<RobotFootprint, double[]> frameOf) {
        frame = frameOf;
    }

    /**
     * {@code {length, width, front, back, left, right}} in meters: the frame {@code footprint}
     * wraps and its bumper thicknesses, else null.
     */
    public static double[] frameAndBumpersM(RobotFootprint footprint) {
        Function<RobotFootprint, double[]> current = frame;
        return current == null || footprint == null ? null : current.apply(footprint);
    }
}
