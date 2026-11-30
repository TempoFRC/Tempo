package com.tempo;


import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Distance;
import java.util.Objects;

/**
 * an area of the field. The method it is passed to decides what the planner
 * does with it:
 *
 * <pre>{@code
 * .avoid(Region.circle(REEF_CENTER, Inches.of(24)))     // stay out of it
 * .stayWithin(Region.zone(Zone.named("allianceZone")))   // stay inside it
 * }</pre>
 *
 * <p>a region carries shape and coordinates only, so the same rectangle can be
 * handed to either verb. {@link KeepIn} and {@link AvoidZone} are the planner-side
 * forms, produced from a region by {@link #asKeepIn()} and {@link #asAvoidZone()}.
 *
 * <p>Coordinates are in the authoring alliance's field frame; Tempo mirrors them
 * for the opposite alliance. Only convex shapes are representable. Keep-in
 * constraints erode the region by the robot radius to contain the footprint
 * at any heading.
 */
public sealed interface Region permits Region.Rectangle, Region.Circle, Region.Square {

    /**
     * Axis-aligned rectangle, bottom-left {@code (minX, minY)} to top-right.
     *
     * @param minXM the smaller x, in meters
     * @param minYM the smaller y, in meters
     * @param maxXM the larger x, in meters
     * @param maxYM the larger y, in meters
     */
    record Rectangle(double minXM, double minYM, double maxXM, double maxYM) implements Region {}

    /**
     * Disc centered at {@code (centerX, centerY)}.
     *
     * @param centerXM the center x, in meters
     * @param centerYM the center y, in meters
     * @param radiusM the radius, in meters
     */
    record Circle(double centerXM, double centerYM, double radiusM) implements Region {}

    /**
     * Axis-aligned square centered at {@code (centerX, centerY)}.
     *
     * @param centerXM the center x, in meters
     * @param centerYM the center y, in meters
     * @param sideLengthM the side length, in meters
     */
    record Square(double centerXM, double centerYM, double sideLengthM) implements Region {}

    /**
     * Axis-aligned rectangle between two corners.
     *
     * @param bottomLeft the corner with the smaller x and y
     * @param topRight the corner with the larger x and y
     * @return the rectangle
     */
    static Region rectangle(
            edu.wpi.first.math.geometry.Translation2d bottomLeft,
            edu.wpi.first.math.geometry.Translation2d topRight) {
        Objects.requireNonNull(bottomLeft, "bottomLeft");
        Objects.requireNonNull(topRight, "topRight");
        return rectangle(bottomLeft.getX(), bottomLeft.getY(), topRight.getX(), topRight.getY());
    }

    /**
     * Axis-aligned rectangle, in meters.
     *
     * @param minX the smaller x, in meters
     * @param minY the smaller y, in meters
     * @param maxX the larger x, in meters; greater than {@code minX}
     * @param maxY the larger y, in meters; greater than {@code minY}
     * @return the rectangle
     */
    static Region rectangle(double minX, double minY, double maxX, double maxY) {
        if (minX >= maxX || minY >= maxY) {
            throw new IllegalArgumentException(
                "region rectangle: minX/minY must be strictly less than maxX/maxY");
        }
        return new Rectangle(minX, minY, maxX, maxY);
    }

    /**
     * Disc around {@code center}.
     *
     * @param center the center point
     * @param radius the radius; positive
     * @return the disc
     */
    static Region circle(edu.wpi.first.math.geometry.Translation2d center, Distance radius) {
        Objects.requireNonNull(center, "center");
        Objects.requireNonNull(radius, "radius");
        return circle(center.getX(), center.getY(), radius.in(Units.Meters));
    }

    /**
     * Disc around {@code (centerX, centerY)}, in meters.
     *
     * @param centerX the center x, in meters
     * @param centerY the center y, in meters
     * @param radius the radius, in meters; positive
     * @return the disc
     */
    static Region circle(double centerX, double centerY, double radius) {
        if (!(radius > 0)) {
            throw new IllegalArgumentException(
                "region circle: radius must be positive; got " + radius);
        }
        return new Circle(centerX, centerY, radius);
    }

    /**
     * Axis-aligned square around {@code center}.
     *
     * @param center the center point
     * @param sideLength the side length; positive
     * @return the square
     */
    static Region square(edu.wpi.first.math.geometry.Translation2d center, Distance sideLength) {
        Objects.requireNonNull(center, "center");
        Objects.requireNonNull(sideLength, "sideLength");
        return square(center.getX(), center.getY(), sideLength.in(Units.Meters));
    }

    /**
     * Axis-aligned square around {@code (centerX, centerY)}, in meters.
     *
     * @param centerX the center x, in meters
     * @param centerY the center y, in meters
     * @param sideLength the side length, in meters; positive
     * @return the square
     */
    static Region square(double centerX, double centerY, double sideLength) {
        if (!(sideLength > 0)) {
            throw new IllegalArgumentException(
                "region square: side length must be positive; got " + sideLength);
        }
        return new Square(centerX, centerY, sideLength);
    }

    /**
     * the bounds of a named game-pack element, a zone, an obstacle, whatever the
     * pack calls it. Resolved at composition time, so {@code Tempo.configure(...)}
     * must have run.
     *
     * @param zone the pack element
     * @return a rectangle covering the element's bounds
     */
    static Region zone(Zone zone) {
        Objects.requireNonNull(zone, "zone");
        return element(zone.id(), 0.0);
    }

    /**
     * {@link #zone(Zone)} grown outward by {@code margin}, "within this far of it".
     *
     * @param zone the pack element
     * @param margin how far to grow the element's bounds outward
     * @return a rectangle covering the element's bounds grown by {@code margin}
     */
    static Region near(Zone zone, Distance margin) {
        Objects.requireNonNull(zone, "zone");
        Objects.requireNonNull(margin, "margin");
        return element(zone.id(), margin.in(Units.Meters));
    }

    private static Region element(String id, double margin) {
        double[] bounds = Tempo.pack().elementBounds(id);
        if (bounds == null) {
            throw new TempoException("no field element named '" + id + "' in the game pack");
        }
        return new Rectangle(
            bounds[0] - margin, bounds[1] - margin,
            bounds[2] + margin, bounds[3] + margin);
    }

    /**
     * a copy grown outward by {@code margin} meters.
     *
     * @param margin how far to grow outward, in meters
     * @return the grown copy
     */
    default Region grownBy(double margin) {
        if (this instanceof Rectangle r) {
            return new Rectangle(
                r.minXM() - margin, r.minYM() - margin,
                r.maxXM() + margin, r.maxYM() + margin);
        }
        if (this instanceof Circle c) {
            return new Circle(c.centerXM(), c.centerYM(), c.radiusM() + margin);
        }
        Square s = (Square) this;
        return new Square(s.centerXM(), s.centerYM(), s.sideLengthM() + 2 * margin);
    }

    /**
     * this region as a keep-in constraint. A square lowers to its rectangle; the
     * planner's keep-in path has no square case, and they cover the same area.
     *
     * @return this region as a keep-in constraint
     */
    default KeepIn asKeepIn() {
        if (this instanceof Rectangle r) {
            return KeepIn.rectangle(r.minXM(), r.minYM(), r.maxXM(), r.maxYM());
        }
        if (this instanceof Circle c) {
            return KeepIn.circle(c.centerXM(), c.centerYM(), c.radiusM());
        }
        Square s = (Square) this;
        double half = s.sideLengthM() / 2.0;
        return KeepIn.rectangle(
            s.centerXM() - half, s.centerYM() - half,
            s.centerXM() + half, s.centerYM() + half);
    }

    /**
     * this region as an avoid zone.
     *
     * @return this region as an avoid zone
     */
    default AvoidZone asAvoidZone() {
        if (this instanceof Rectangle r) {
            return AvoidZone.rectangle(r.minXM(), r.minYM(), r.maxXM(), r.maxYM());
        }
        if (this instanceof Circle c) {
            return AvoidZone.circle(c.centerXM(), c.centerYM(), c.radiusM());
        }
        Square s = (Square) this;
        return AvoidZone.square(s.centerXM(), s.centerYM(), s.sideLengthM());
    }
}
