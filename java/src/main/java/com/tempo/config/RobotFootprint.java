package com.tempo.config;

import com.tempo.internal.CoreMath;
import com.tempo.internal.Point2d;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Distance;

import java.util.ArrayList;
import java.util.List;
import java.util.Objects;

/**
 * the robot's full outline, bumpers included, as an exact polygon in the robot frame
 * ({@code +X} forward, {@code +Y} left, origin at center). {@link #rectangle}, {@link #square},
 * {@link #circle}, {@link #hexagon} and {@link #polygon} build one from the overall outside
 * dimensions for {@link TempoConfig#withFootprint(RobotFootprint)}. A rectangular frame with
 * per-side bumpers is {@link TempoConfig#withFrame(double, double)} with
 * {@link TempoConfig#withBumpers(BumperConfigs)}.
 *
 * <p>{@link #circumradiusM()} (the farthest point from center) is what the path
 * planner uses for obstacle clearance; it is the only footprint measure that
 * is safe at every robot heading. {@link #vertices()} exposes the exact outline
 * for simulation, telemetry, and proximity features.
 */
public final class RobotFootprint {

    /** Points used to approximate each 90° rounded corner. */
    private static final int ROUND_CORNER_SEGMENTS = 4;
    /** Points used to approximate a circular footprint. */
    private static final int CIRCLE_SEGMENTS = 32;

    private final List<Point2d> vertices;
    private final List<edu.wpi.first.math.geometry.Translation2d> translations;
    private final double circumradiusM;
    /**
     * the rectangular drivetrain frame the outline wraps and its bumpers, {length, width,
     * front, back, left, right} in meters, null when unknown
     */
    private double[] frameAndBumpersM;

    static {
        com.tempo.internal.FrameAccess.install(footprint ->
            footprint.frameAndBumpersM == null ? null : footprint.frameAndBumpersM.clone());
    }

    private RobotFootprint(List<Point2d> vertices, double circumradiusM) {
        if (circumradiusM <= 0) {
            throw new IllegalArgumentException(
                "footprint circumradius must be positive; got " + circumradiusM);
        }
        this.vertices = List.copyOf(vertices);
        this.translations = Point2d.toTranslations(this.vertices);
        this.circumradiusM = circumradiusM;
    }

    private static RobotFootprint fromVertices(List<Point2d> vertices) {
        double max = 0.0;
        for (Point2d p : vertices) {
            max = Math.max(max, CoreMath.hypot(p.xM(), p.yM()));
        }
        return new RobotFootprint(vertices, max);
    }

    // Whole-robot shortcuts

    /**
     * Rectangular outside footprint.
     *
     * @param widthM  total left-to-right size (Y), meters
     * @param lengthM total front-to-back size (X), meters
     * @return the footprint
     * @throws IllegalArgumentException if a dimension is not positive
     */
    public static RobotFootprint rectangle(double widthM, double lengthM) {
        if (widthM <= 0 || lengthM <= 0) {
            throw new IllegalArgumentException(
                "footprint dimensions must be positive; got width=" + widthM + " length=" + lengthM);
        }
        double x = lengthM / 2.0;
        double y = widthM / 2.0;
        return fromVertices(List.of(
            new Point2d(x, -y), new Point2d(x, y),
            new Point2d(-x, y), new Point2d(-x, -y)));
    }

    /**
     * Rectangular outside footprint.
     *
     * @param width  total left-to-right size (Y)
     * @param length total front-to-back size (X)
     * @return the footprint
     * @throws IllegalArgumentException if a dimension is not positive
     */
    public static RobotFootprint rectangle(Distance width, Distance length) {
        return rectangle(Objects.requireNonNull(width, "width").in(Units.Meters),
            Objects.requireNonNull(length, "length").in(Units.Meters));
    }

    /**
     * Square outside footprint.
     *
     * @param sideM total side length, in meters; positive
     * @return the footprint
     */
    public static RobotFootprint square(double sideM) {
        return rectangle(sideM, sideM);
    }

    /**
     * Square outside footprint.
     *
     * @param side total side length; positive
     * @return the footprint
     */
    public static RobotFootprint square(Distance side) {
        return square(Objects.requireNonNull(side, "side").in(Units.Meters));
    }

    /**
     * Round-frame robot; {@code radiusM} is center to outer edge.
     *
     * @param radiusM distance from the center to the outer edge, in meters; positive
     * @return the footprint, a 32-sided polygon
     */
    public static RobotFootprint circle(double radiusM) {
        if (radiusM <= 0) {
            throw new IllegalArgumentException("circle radius must be positive; got " + radiusM);
        }
        List<Point2d> v = new ArrayList<>(CIRCLE_SEGMENTS);
        for (int i = 0; i < CIRCLE_SEGMENTS; i++) {
            double a = 2.0 * Math.PI * i / CIRCLE_SEGMENTS;
            v.add(new Point2d(radiusM * CoreMath.cos(a), radiusM * CoreMath.sin(a)));
        }
        return new RobotFootprint(v, radiusM);
    }

    /**
     * Round-frame robot; {@code radius} is center to outer edge.
     *
     * @param radius distance from the center to the outer edge; positive
     * @return the footprint, a 32-sided polygon
     */
    public static RobotFootprint circle(Distance radius) {
        return circle(Objects.requireNonNull(radius, "radius").in(Units.Meters));
    }

    /**
     * Regular hexagon; {@code inradiusM} is center to flat-side midpoint (apothem).
     *
     * @param inradiusM distance from the center to a flat side's midpoint, in meters; positive
     * @return the footprint
     */
    public static RobotFootprint hexagon(double inradiusM) {
        if (inradiusM <= 0) {
            throw new IllegalArgumentException("hexagon inradius must be positive; got " + inradiusM);
        }
        double circumradius = inradiusM / CoreMath.cos(Math.PI / 6.0);
        List<Point2d> v = new ArrayList<>(6);
        for (int i = 0; i < 6; i++) {
            double a = Math.PI / 6.0 + 2.0 * Math.PI * i / 6.0; // flats centered on axes
            v.add(new Point2d(circumradius * CoreMath.cos(a), circumradius * CoreMath.sin(a)));
        }
        return new RobotFootprint(v, circumradius);
    }

    /**
     * Regular hexagon; {@code inradius} is center to flat-side midpoint (apothem).
     *
     * @param inradius distance from the center to a flat side's midpoint; positive
     * @return the footprint
     */
    public static RobotFootprint hexagon(Distance inradius) {
        return hexagon(Objects.requireNonNull(inradius, "inradius").in(Units.Meters));
    }

    /**
     * Arbitrary outline; vertices in the robot frame.
     *
     * @param vertices at least three outline vertices in the robot frame, in meters
     * @return the footprint
     * @throws IllegalArgumentException if fewer than three vertices are given
     */
    public static RobotFootprint polygon(edu.wpi.first.math.geometry.Translation2d... vertices) {
        java.util.List<Point2d> converted = new java.util.ArrayList<>();
        for (edu.wpi.first.math.geometry.Translation2d vertex : vertices) {
            converted.add(new Point2d(vertex.getX(), vertex.getY()));
        }
        return polygon(converted);
    }

    static RobotFootprint polygon(List<Point2d> vertices) {
        if (vertices == null || vertices.size() < 3) {
            throw new IllegalArgumentException("footprint polygon needs at least 3 vertices");
        }
        return fromVertices(vertices);
    }

    /**
     * a rectangular frame with per-side, mix-and-match {@code bumpers}, as the exact outer
     * footprint.
     */
    static RobotFootprint framed(double widthM, double lengthM, BumperConfigs bumpers) {
        Objects.requireNonNull(bumpers, "bumpers");
        double halfLen = lengthM / 2.0;
        double halfWid = widthM / 2.0;
        double xF = halfLen + bumpers.frontM();   // +X face
        double xB = -(halfLen + bumpers.backM()); // -X face
        double yL = halfWid + bumpers.leftM();    // +Y face
        double yR = -(halfWid + bumpers.rightM()); // -Y face

        // Walk the outline counter-clockwise. Each corner has an arrival
        // direction (dIn) and a departure direction (dOut); a corner's shape is
        // rendered relative to those.
        List<Point2d> v = new ArrayList<>();
        addCorner(v, new Point2d(xF, yR), 1, 0, 0, 1, bumpers.shape(Corner.FRONT_RIGHT));
        addCorner(v, new Point2d(xF, yL), 0, 1, -1, 0, bumpers.shape(Corner.FRONT_LEFT));
        addCorner(v, new Point2d(xB, yL), -1, 0, 0, -1, bumpers.shape(Corner.BACK_LEFT));
        addCorner(v, new Point2d(xB, yR), 0, -1, 1, 0, bumpers.shape(Corner.BACK_RIGHT));
        RobotFootprint footprint = fromVertices(v);
        footprint.frameAndBumpersM = new double[] {lengthM, widthM,
            bumpers.frontM(), bumpers.backM(), bumpers.leftM(), bumpers.rightM()};
        return footprint;
    }

    /**
     * Append the vertices for one corner. {@code (dinX,dinY)} is the unit
     * arrival direction; {@code (doutX,doutY)} is the unit departure direction
     * (a +90° left turn for a CCW rectangle).
     */
    private static void addCorner(
            List<Point2d> out, Point2d corner,
            double dinX, double dinY, double doutX, double doutY,
            BumperConfigs.Shape shape) {
        double cx = corner.xM();
        double cy = corner.yM();
        if (shape.kind() == BumperConfigs.Shape.Kind.SQUARE) {
            out.add(corner);
            return;
        }
        if (shape.kind() == BumperConfigs.Shape.Kind.CHAMFER) {
            double t = shape.sizeM();
            out.add(new Point2d(cx - dinX * t, cy - dinY * t));   // entering tangent
            out.add(new Point2d(cx + doutX * t, cy + doutY * t)); // departing tangent
            return;
        }
        double rad = shape.sizeM();
        Point2d enter = new Point2d(cx - dinX * rad, cy - dinY * rad);
        // Arc center is offset r inward along both edges.
        double centerX = cx + (doutX - dinX) * rad;
        double centerY = cy + (doutY - dinY) * rad;
        double v0x = enter.xM() - centerX;
        double v0y = enter.yM() - centerY;
        for (int i = 0; i <= ROUND_CORNER_SEGMENTS; i++) {
            double a = (Math.PI / 2.0) * i / ROUND_CORNER_SEGMENTS; // CCW left turn
            double cos = CoreMath.cos(a);
            double sin = CoreMath.sin(a);
            double rx = v0x * cos - v0y * sin;
            double ry = v0x * sin + v0y * cos;
            out.add(new Point2d(centerX + rx, centerY + ry));
        }
    }

    // Accessors

    /**
     * the exact outline vertices in the robot frame.
     *
     * @return the vertices, in meters
     */
    public List<edu.wpi.first.math.geometry.Translation2d> vertices() { return translations; }

    /**
     * the farthest distance from the robot center to any point on the footprint.
     * this is what the planner uses for obstacle clearance (rotation-safe).
     *
     * @return the circumradius, in meters
     */
    public double circumradiusM() { return circumradiusM; }
}
