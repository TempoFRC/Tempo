package com.tempo;

import com.tempo.internal.CorePose;

import com.tempo.internal.Point2d;

import com.tempo.internal.HeadingSpec;

/**
 * Pure-static helpers for the centerRotate alliance-mirror transform.
 *
 * <p>all overloads take the field's pivot point (from {@link GamePack#fieldCenter()}) and apply:
 * <pre>
 *   x' = 2·cx - x
 *   y' = 2·cy - y
 *   θ' = wrap(θ + π)
 * </pre>
 *
 * <p>this matches the {@code centerRotate} strategy declared in every Tempo
 * game pack's {@code [mirroring.alliance]} section.
 * for a standard FRC field whose center is at half-length, half-width, this
 * is equivalent to a 180° rotation about the field center.
 */
final class Mirroring {

    private Mirroring() {}

    record AllianceFrame(Alliance alliance, boolean flipped, Point2d center, int symmetry) {
        CorePose pose(CorePose authored) {
            return authored != null && flipped ? flip(authored, center, symmetry) : authored;
        }
    }

    static AllianceFrame resolve(Alliance origin, Alliance current) {
        Alliance alliance = current == null ? Alliance.NEUTRAL : current;
        boolean flipped = origin.isOppositeOf(alliance);
        return new AllianceFrame(alliance, flipped,
            flipped ? Tempo.pack().fieldCenter() : null,
            flipped ? Tempo.pack().symmetryCode() : 0);
    }

    /** Mirror a point across the field center. */
    static Point2d flip(Point2d p, Point2d center) {
        return new Point2d(2.0 * center.xM() - p.xM(), 2.0 * center.yM() - p.yM());
    }

    /**
     * Mirror a point for a {@code fieldCenter}-origin pack (WPILib 2027+).
     * Equivalent to {@link #flip(Point2d, Point2d)} with center {@code (0,0)},
     * which simplifies to coordinate negation.
     */
    static Point2d flip(Point2d p) {
        return new Point2d(-p.xM(), -p.yM());
    }

    /** Mirror a pose across the field center (position + heading). */
    static CorePose flip(CorePose p, Point2d center) {
        double x = 2.0 * center.xM() - p.xM();
        double y = 2.0 * center.yM() - p.yM();
        double theta = wrapPi(p.headingRad() + Math.PI);
        return new CorePose(x, y, theta);
    }

    /**
     * Mirror a pose for a {@code fieldCenter}-origin pack (WPILib 2027+).
     * Equivalent to {@link #flip(CorePose, Point2d)} with center {@code (0,0)}.
     */
    static CorePose flip(CorePose p) {
        return new CorePose(-p.xM(), -p.yM(), wrapPi(p.headingRad() + Math.PI));
    }

    /** Flip a heading angle by π, wrapped to [-π, π]. */
    public static double flipHeading(double rad) {
        return wrapPi(rad + Math.PI);
    }

    /**
     * Mirror a {@link HeadingSpec} across the field center.
     *
     * <p>each keyframe angle and the start heading are flipped by π (via
     * {@link #flipHeading}); {@code faceTravel} is preserved; a face-travel
     * segment's heading is derived from the already-mirrored path geometry.
     */
    static HeadingSpec flip(HeadingSpec rotation, Point2d center) {
        return rotation.flipped(flipHeading(rotation.startHeadingRad), Mirroring::flipHeading);
    }

    /**
     * Mirror a {@link HeadingSpec} for a {@code fieldCenter}-origin pack
     * (WPILib 2027+). The π flip is independent of the pivot, so this is
     * identical to {@link #flip(HeadingSpec, Point2d)}.
     */
    static HeadingSpec flip(HeadingSpec rotation) {
        return rotation.flipped(flipHeading(rotation.startHeadingRad), Mirroring::flipHeading);
    }

    // Symmetry-aware overloads. Codes match tempo_pack_symmetry:
    // 0 rotational, 1 mirror, 2 none (none keeps the historical rotate,
    // matching the core's runtime dispatch). Mirror reflects across the
    // vertical line x = cx: y is preserved and headings map θ -> π - θ,
    // exactly the transform the pack's own red-geometry derivation uses.

    static final int SYM_MIRROR = 1;

    static Point2d flip(Point2d p, Point2d center, int symmetry) {
        if (symmetry == SYM_MIRROR) {
            return new Point2d(2.0 * center.xM() - p.xM(), p.yM());
        }
        return flip(p, center);
    }

    static CorePose flip(CorePose p, Point2d center, int symmetry) {
        if (symmetry == SYM_MIRROR) {
            return new CorePose(
                2.0 * center.xM() - p.xM(), p.yM(), wrapPi(Math.PI - p.headingRad()));
        }
        return flip(p, center);
    }

    static double flipHeading(double rad, int symmetry) {
        return symmetry == SYM_MIRROR ? wrapPi(Math.PI - rad) : flipHeading(rad);
    }

    static HeadingSpec flip(HeadingSpec rotation, Point2d center, int symmetry) {
        if (symmetry == SYM_MIRROR) {
            return rotation.flipped(
                flipHeading(rotation.startHeadingRad, symmetry),
                r -> flipHeading(r, symmetry));
        }
        return flip(rotation, center);
    }

    private static final double TAU = 2.0 * Math.PI;

    /**
     * Wrap angle to [-π, π] with the core's {@code wrap_pi} arithmetic, so a flip returns
     * the core's bits (the cases in {@code tests/fixtures/api/mirroredHeadings.json}). An
     * angle in range comes back unchanged. Any other finite angle takes the truncated
     * remainder of 2π, which is exact, and one correction by 2π. A non-finite angle
     * comes back NaN, which the host's finite-pose checks refuse; the core maps it to 0.
     * {@link AimEvaluator} wraps with the same function. The C++ wrap matches it on every
     * angle; Python's matches on every finite angle and on NaN, and raises ValueError for
     * an infinite one.
     */
    static double wrapPi(double a) {
        if (a >= -Math.PI && a <= Math.PI) {
            return a;
        }
        if (!Double.isFinite(a)) {
            return Double.NaN;
        }
        double r = a % TAU;
        if (r > Math.PI) {
            return r - TAU;
        }
        if (r < -Math.PI) {
            return r + TAU;
        }
        return r;
    }
}
