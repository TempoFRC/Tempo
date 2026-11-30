package com.tempo.config;

import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Distance;
import java.util.EnumMap;
import java.util.Map;
import java.util.Objects;

/**
 * the bumpers around the frame given to {@link TempoConfig#withFrame(double, double)}. Each side
 * can have its own thickness and each corner its own shape.
 *
 * <pre>{@code
 * new BumperConfigs()
 *     .thickness(0.083).frontThickness(0.089)
 *     .roundCorners(0.025)
 *     .chamferCorner(Corner.FRONT_LEFT, 0.10)
 *     .squareCorner(Corner.BACK_RIGHT)
 * }</pre>
 *
 * <p>A side's own thickness beats {@link #thickness(double)} and a corner's own shape beats
 * {@link #roundCorners(double)} and {@link #chamferCorners(double)}, in whichever order they are
 * written. Between those two the later call wins. A side with no thickness is 0 and a corner
 * with no shape is square.
 *
 * <p>Thicknesses are measured outward from the frame side, in the robot frame ({@code +X}
 * forward, {@code +Y} left): front is +X, back is -X, left is +Y and right is -Y.
 */
public final class BumperConfigs {

    /** how a corner is cut: its kind, and the size in meters of a round or chamfered corner. */
    record Shape(Kind kind, double sizeM) {
        enum Kind { SQUARE, CHAMFER, ROUND }
    }

    private static final Shape SQUARE = new Shape(Shape.Kind.SQUARE, 0.0);

    private Double allM;
    private Double frontM;
    private Double backM;
    private Double leftM;
    private Double rightM;
    private Shape allCorners;
    private final Map<Corner, Shape> corners = new EnumMap<>(Corner.class);

    /** no bumpers yet: every side 0 and every corner square. */
    public BumperConfigs() {}

    BumperConfigs copy() {
        BumperConfigs out = new BumperConfigs();
        out.allM = allM;
        out.frontM = frontM;
        out.backM = backM;
        out.leftM = leftM;
        out.rightM = rightM;
        out.allCorners = allCorners;
        out.corners.putAll(corners);
        return out;
    }

    private static double meters(Distance value, String name) {
        return Objects.requireNonNull(value, name).in(Units.Meters);
    }

    private static double requireThickness(double value) {
        if (!Double.isFinite(value) || value < 0) {
            throw new IllegalArgumentException(
                "bumper thickness must be finite and >= 0; got " + value);
        }
        return value;
    }

    private static Shape round(double radiusM) {
        if (Double.isNaN(radiusM) || radiusM <= 0) {
            throw new IllegalArgumentException("round radius must be positive; got " + radiusM);
        }
        return new Shape(Shape.Kind.ROUND, radiusM);
    }

    private static Shape chamfer(double sizeM) {
        if (Double.isNaN(sizeM) || sizeM <= 0) {
            throw new IllegalArgumentException("chamfer size must be positive; got " + sizeM);
        }
        return new Shape(Shape.Kind.CHAMFER, sizeM);
    }

    /**
     * the thickness of every side without one of its own.
     *
     * @param meters the thickness, in meters; finite and not negative
     * @return this {@code BumperConfigs}, for chaining
     */
    public BumperConfigs thickness(double meters) {
        allM = requireThickness(meters);
        return this;
    }

    /**
     * the thickness of every side without one of its own.
     *
     * @param thickness the thickness; finite and not negative
     * @return this {@code BumperConfigs}, for chaining
     */
    public BumperConfigs thickness(Distance thickness) {
        return thickness(meters(thickness, "thickness"));
    }

    /**
     * the front (+X) side's thickness.
     *
     * @param meters the thickness, in meters; finite and not negative
     * @return this {@code BumperConfigs}, for chaining
     */
    public BumperConfigs frontThickness(double meters) {
        frontM = requireThickness(meters);
        return this;
    }

    /**
     * the front (+X) side's thickness.
     *
     * @param thickness the thickness; finite and not negative
     * @return this {@code BumperConfigs}, for chaining
     */
    public BumperConfigs frontThickness(Distance thickness) {
        return frontThickness(meters(thickness, "thickness"));
    }

    /**
     * the back (-X) side's thickness.
     *
     * @param meters the thickness, in meters; finite and not negative
     * @return this {@code BumperConfigs}, for chaining
     */
    public BumperConfigs backThickness(double meters) {
        backM = requireThickness(meters);
        return this;
    }

    /**
     * the back (-X) side's thickness.
     *
     * @param thickness the thickness; finite and not negative
     * @return this {@code BumperConfigs}, for chaining
     */
    public BumperConfigs backThickness(Distance thickness) {
        return backThickness(meters(thickness, "thickness"));
    }

    /**
     * the left (+Y) side's thickness.
     *
     * @param meters the thickness, in meters; finite and not negative
     * @return this {@code BumperConfigs}, for chaining
     */
    public BumperConfigs leftThickness(double meters) {
        leftM = requireThickness(meters);
        return this;
    }

    /**
     * the left (+Y) side's thickness.
     *
     * @param thickness the thickness; finite and not negative
     * @return this {@code BumperConfigs}, for chaining
     */
    public BumperConfigs leftThickness(Distance thickness) {
        return leftThickness(meters(thickness, "thickness"));
    }

    /**
     * the right (-Y) side's thickness.
     *
     * @param meters the thickness, in meters; finite and not negative
     * @return this {@code BumperConfigs}, for chaining
     */
    public BumperConfigs rightThickness(double meters) {
        rightM = requireThickness(meters);
        return this;
    }

    /**
     * the right (-Y) side's thickness.
     *
     * @param thickness the thickness; finite and not negative
     * @return this {@code BumperConfigs}, for chaining
     */
    public BumperConfigs rightThickness(Distance thickness) {
        return rightThickness(meters(thickness, "thickness"));
    }

    /**
     * rounds every corner without a shape of its own.
     *
     * @param radius the arc radius, in meters; positive
     * @return this {@code BumperConfigs}, for chaining
     */
    public BumperConfigs roundCorners(double radius) {
        allCorners = round(radius);
        return this;
    }

    /**
     * rounds every corner without a shape of its own.
     *
     * @param radius the arc radius; positive
     * @return this {@code BumperConfigs}, for chaining
     */
    public BumperConfigs roundCorners(Distance radius) {
        return roundCorners(meters(radius, "radius"));
    }

    /**
     * chamfers every corner without a shape of its own.
     *
     * @param size how much is cut off each edge, in meters; positive
     * @return this {@code BumperConfigs}, for chaining
     */
    public BumperConfigs chamferCorners(double size) {
        allCorners = chamfer(size);
        return this;
    }

    /**
     * chamfers every corner without a shape of its own.
     *
     * @param size how much is cut off each edge; positive
     * @return this {@code BumperConfigs}, for chaining
     */
    public BumperConfigs chamferCorners(Distance size) {
        return chamferCorners(meters(size, "size"));
    }

    /**
     * rounds one corner.
     *
     * @param corner the corner
     * @param radius the arc radius, in meters; positive
     * @return this {@code BumperConfigs}, for chaining
     */
    public BumperConfigs roundCorner(Corner corner, double radius) {
        corners.put(Objects.requireNonNull(corner, "corner"), round(radius));
        return this;
    }

    /**
     * rounds one corner.
     *
     * @param corner the corner
     * @param radius the arc radius; positive
     * @return this {@code BumperConfigs}, for chaining
     */
    public BumperConfigs roundCorner(Corner corner, Distance radius) {
        return roundCorner(corner, meters(radius, "radius"));
    }

    /**
     * chamfers one corner.
     *
     * @param corner the corner
     * @param size how much is cut off each edge, in meters; positive
     * @return this {@code BumperConfigs}, for chaining
     */
    public BumperConfigs chamferCorner(Corner corner, double size) {
        corners.put(Objects.requireNonNull(corner, "corner"), chamfer(size));
        return this;
    }

    /**
     * chamfers one corner.
     *
     * @param corner the corner
     * @param size how much is cut off each edge; positive
     * @return this {@code BumperConfigs}, for chaining
     */
    public BumperConfigs chamferCorner(Corner corner, Distance size) {
        return chamferCorner(corner, meters(size, "size"));
    }

    /**
     * keeps one corner sharp, whatever the other corners are.
     *
     * @param corner the corner
     * @return this {@code BumperConfigs}, for chaining
     */
    public BumperConfigs squareCorner(Corner corner) {
        corners.put(Objects.requireNonNull(corner, "corner"), SQUARE);
        return this;
    }

    private double side(Double own) {
        return own != null ? own : allM != null ? allM : 0.0;
    }

    /**
     * the front (+X) thickness.
     *
     * @return the thickness, in meters
     */
    public double frontM() { return side(frontM); }

    /**
     * the back (-X) thickness.
     *
     * @return the thickness, in meters
     */
    public double backM() { return side(backM); }

    /**
     * the left (+Y) thickness.
     *
     * @return the thickness, in meters
     */
    public double leftM() { return side(leftM); }

    /**
     * the right (-Y) thickness.
     *
     * @return the thickness, in meters
     */
    public double rightM() { return side(rightM); }

    Shape shape(Corner corner) {
        Shape own = corners.get(corner);
        return own != null ? own : allCorners != null ? allCorners : SQUARE;
    }
}
