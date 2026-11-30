package com.tempo.internal;

/**
 * hypot, atan2, sin and cos from {@code tempo_core}, correctly rounded, the
 * values the planner computes. Robot radii, footprint outlines and aim headings
 * go through these so Java, Python and C++ hand the planner the same bits on
 * every target: {@link Math} rounds some arguments to the neighboring double,
 * and not always as glibc or the UCRT does.
 *
 * <p>internal, and public only to cross packages.
 */
public final class CoreMath {

    private CoreMath() {}

    /** {@code sqrt(x^2 + y^2)}, correctly rounded. */
    public static double hypot(double x, double y) {
        WpilibVersionGuard.require();
        return TempoNativeFast.tempo_math_hypot_v1(x, y);
    }

    /**
     * the angle of ({@code x}, {@code y}), correctly rounded. Aim
     * headings resolve every tick, so this one is direct-mapped.
     */
    public static double atan2(double y, double x) {
        return TempoNativeFast.tempo_math_atan2_v1(y, x);
    }

    /** {@code sin(x)}, correctly rounded. */
    public static double sin(double x) {
        return TempoNative.INSTANCE.tempo_math_sin_v1(x);
    }

    /** {@code cos(x)}, correctly rounded. */
    public static double cos(double x) {
        return TempoNative.INSTANCE.tempo_math_cos_v1(x);
    }
}
