package com.tempo;

/**
 * Directional temporary growth of the robot footprint, in the robot frame
 * ({@code +X} front, {@code +Y} left).
 *
 * <p>use this for mechanisms that stick out during a path or state, without
 * forcing teams to model a whole alternate robot shape.
 */
public record RobotExtension(double frontM, double backM, double leftM, double rightM) {

    public RobotExtension {
        requireNonNegative(frontM, "frontM");
        requireNonNegative(backM, "backM");
        requireNonNegative(leftM, "leftM");
        requireNonNegative(rightM, "rightM");
    }

    public static RobotExtension none() {
        return new RobotExtension(0.0, 0.0, 0.0, 0.0);
    }

    public static RobotExtension front(double meters) {
        return rect(meters, 0.0, 0.0, 0.0);
    }

    public static RobotExtension back(double meters) {
        return rect(0.0, meters, 0.0, 0.0);
    }

    public static RobotExtension left(double meters) {
        return rect(0.0, 0.0, meters, 0.0);
    }

    public static RobotExtension right(double meters) {
        return rect(0.0, 0.0, 0.0, meters);
    }

    public static RobotExtension rect(double frontM, double backM, double leftM, double rightM) {
        return new RobotExtension(frontM, backM, leftM, rightM);
    }

    public boolean isNone() {
        return frontM == 0.0 && backM == 0.0 && leftM == 0.0 && rightM == 0.0;
    }

    /** Per-direction max of this extension and {@code other}; a null argument is treated as no extension. */
    public RobotExtension union(RobotExtension other) {
        if (other == null) return this;
        return new RobotExtension(
            Math.max(frontM, other.frontM),
            Math.max(backM, other.backM),
            Math.max(leftM, other.leftM),
            Math.max(rightM, other.rightM));
    }

    private static void requireNonNegative(double value, String name) {
        if (!Double.isFinite(value) || value < 0.0) {
            throw new IllegalArgumentException(name + " must be finite and >= 0; got " + value);
        }
    }
}
