package com.tempo;

/**
 * a custom region the robot should route around, defined by a simple shape: the form the
 * planner reads. Routes build one from a {@link Region} through {@link Composer#avoid(Region)};
 * pack avoid zones are switched per route with {@link Composer#ignore(Zone)} and
 * {@link Composer#allow(Zone)}.
 *
 * <pre>{@code
 * Composer.startAt(startPose)
 *     .avoid(Region.rectangle(3.0, 1.5, 5.0, 6.5))   // a rectangular staging area
 *     .avoid(Region.circle(8.27, 4.03, 1.2))         // a circular field structure
 *     .avoid(Region.square(6.0, 4.0, 2.0))           // a square by center and side length
 *     .to(target);
 * }</pre>
 *
 * <p>all avoid zones apply to all robots; there is no per-alliance filtering.
 */
public sealed interface AvoidZone
    permits AvoidZone.Rectangle, AvoidZone.Circle, AvoidZone.Square {

    /**
     * an axis-aligned rectangular zone. {@code minXM}/{@code minYM} is the
     * bottom-left corner; {@code maxXM}/{@code maxYM} is the top-right corner.
     * all coordinates are in meters.
     *
     * @param minXM the smaller x, in meters
     * @param minYM the smaller y, in meters
     * @param maxXM the larger x, in meters
     * @param maxYM the larger y, in meters
     */
    record Rectangle(
        double minXM, double minYM,
        double maxXM, double maxYM
    ) implements AvoidZone {}

    /**
     * a circular zone defined by its center and radius, both in meters.
     *
     * @param centerXM the center x, in meters
     * @param centerYM the center y, in meters
     * @param radiusM the radius, in meters
     */
    record Circle(
        double centerXM, double centerYM,
        double radiusM
    ) implements AvoidZone {}

    /**
     * an axis-aligned square zone defined by its center and side length, both
     * in meters. Equivalent to a {@link Rectangle} with equal width and height.
     *
     * @param centerXM the center x, in meters
     * @param centerYM the center y, in meters
     * @param sideLengthM the side length, in meters
     */
    record Square(
        double centerXM, double centerYM,
        double sideLengthM
    ) implements AvoidZone {}

    /**
     * Axis-aligned rectangle from bottom-left corner {@code (minX, minY)} to
     * top-right corner {@code (maxX, maxY)}, in meters.
     *
     * @param minX the smaller x, in meters
     * @param minY the smaller y, in meters
     * @param maxX the larger x, in meters; greater than {@code minX}
     * @param maxY the larger y, in meters; greater than {@code minY}
     * @return the rectangular avoid zone
     */
    static AvoidZone rectangle(double minX, double minY, double maxX, double maxY) {
        if (minX >= maxX || minY >= maxY) {
            throw new IllegalArgumentException(
                "rectangle avoid zone: minX/minY must be strictly less than maxX/maxY");
        }
        return new Rectangle(minX, minY, maxX, maxY);
    }

    /**
     * Circle avoid zone centered at {@code (centerX, centerY)} with the given
     * radius, in meters.
     *
     * @param centerX the center x, in meters
     * @param centerY the center y, in meters
     * @param radius the radius, in meters; positive
     * @return the circular avoid zone
     */
    static AvoidZone circle(double centerX, double centerY, double radius) {
        if (radius <= 0) {
            throw new IllegalArgumentException(
                "circle avoid zone: radius must be positive; got " + radius);
        }
        return new Circle(centerX, centerY, radius);
    }

    /**
     * Axis-aligned square avoid zone centered at {@code (centerX, centerY)}
     * with the given side length, in meters.
     *
     * @param centerX the center x, in meters
     * @param centerY the center y, in meters
     * @param side the side length, in meters; positive
     * @return the square avoid zone
     */
    static AvoidZone square(double centerX, double centerY, double side) {
        if (side <= 0) {
            throw new IllegalArgumentException(
                "square avoid zone: side length must be positive; got " + side);
        }
        return new Square(centerX, centerY, side);
    }
}
