package com.tempo;

/**
 * a convex region the planned path must stay <em>inside</em>; the keep-in
 * mirror of an {@link AvoidZone}. Build one directly with {@link #rectangle}
 * or {@link #circle}, or let the Composer's {@code stayWithin(...)} helpers
 * resolve a named field element or zone from the game pack.
 *
 * <p>all coordinates are in meters, in the authoring alliance's field frame
 * (Tempo mirrors them automatically for the opposite alliance). The robot's
 * footprint is kept inside the region; the planner erodes it inward by the
 * robot radius to contain the footprint at any heading. Only convex regions
 * are representable.
 */
public sealed interface KeepIn permits KeepIn.Rectangle, KeepIn.Circle {

    /**
     * Axis-aligned rectangle from {@code (minX, minY)} to {@code (maxX, maxY)}.
     *
     * @param minXM the smaller x, in meters
     * @param minYM the smaller y, in meters
     * @param maxXM the larger x, in meters
     * @param maxYM the larger y, in meters
     */
    record Rectangle(double minXM, double minYM, double maxXM, double maxYM) implements KeepIn {}

    /**
     * Disc centered at {@code (centerX, centerY)} with the given radius.
     *
     * @param centerXM the center x, in meters
     * @param centerYM the center y, in meters
     * @param radiusM the radius, in meters
     */
    record Circle(double centerXM, double centerYM, double radiusM) implements KeepIn {}

    /**
     * a rectangular keep-in region (meters).
     *
     * @param minX the smaller x, in meters
     * @param minY the smaller y, in meters
     * @param maxX the larger x, in meters; greater than {@code minX}
     * @param maxY the larger y, in meters; greater than {@code minY}
     * @return the rectangular keep-in
     */
    static KeepIn rectangle(double minX, double minY, double maxX, double maxY) {
        if (minX >= maxX || minY >= maxY) {
            throw new IllegalArgumentException(
                "keep-in rectangle: minX/minY must be strictly less than maxX/maxY");
        }
        return new Rectangle(minX, minY, maxX, maxY);
    }

    /**
     * a circular keep-in region (meters).
     *
     * @param centerX the center x, in meters
     * @param centerY the center y, in meters
     * @param radius the radius, in meters; positive
     * @return the circular keep-in
     */
    static KeepIn circle(double centerX, double centerY, double radius) {
        if (radius <= 0) {
            throw new IllegalArgumentException(
                "keep-in circle: radius must be positive; got " + radius);
        }
        return new Circle(centerX, centerY, radius);
    }

    /**
     * a copy of this region grown outward by {@code margin} meters: "stay within
     * {@code margin} of this region."
     *
     * @param margin how far to grow outward, in meters
     * @return the grown copy
     */
    default KeepIn grownBy(double margin) {
        if (this instanceof Rectangle r) {
            return new Rectangle(
                r.minXM() - margin, r.minYM() - margin,
                r.maxXM() + margin, r.maxYM() + margin);
        }
        Circle c = (Circle) this;
        return new Circle(c.centerXM(), c.centerYM(), c.radiusM() + margin);
    }
}
