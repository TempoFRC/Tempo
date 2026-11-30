package com.tempo.internal;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;


/**
 * Tempo's internal pose: position in meters plus heading in radians. The public API
 * takes and returns WPILib {@link Pose2d}; this record is what the bindings hand the
 * core, with the heading wrapped to {@code [-pi, pi]} at construction.
 */
public record CorePose(double xM, double yM, double headingRad) {

    public CorePose {
        headingRad = wrapPi(headingRad);
    }

    /** Pose at the origin with zero heading. */
    public static final CorePose ORIGIN = new CorePose(0.0, 0.0, 0.0);

    /** the internal pose of a WPILib pose: x and y as they are, the heading wrapped. */
    public static CorePose of(Pose2d pose) {
        return new CorePose(pose.getX(), pose.getY(), pose.getRotation().getRadians());
    }

    /** this pose as a WPILib pose. */
    public Pose2d toWpi() {
        return new Pose2d(xM, yM, new Rotation2d(headingRad));
    }

    /** each pose as a WPILib pose, in order. */
    public static Pose2d[] toWpi(CorePose[] poses) {
        Pose2d[] out = new Pose2d[poses.length];
        for (int i = 0; i < poses.length; i++) {
            out[i] = poses[i].toWpi();
        }
        return out;
    }

    /** a pose with the same (x, y) but a different heading. */
    public CorePose withHeading(double newHeadingRad) {
        return new CorePose(xM, yM, newHeadingRad);
    }

    /** the (x, y) component as a {@link Point2d}, heading dropped. */
    public Point2d toPoint() {
        return new Point2d(xM, yM);
    }
    /**
     * Wrap an angle to {@code [-π, π]} for pose construction.
     */
    private static double wrapPi(double angleRad) {
        double a = angleRad;
        // invalid sensor headings remain invalid for the runtime's finite-pose guard.
        if (!Double.isFinite(a)) return a;
        // Bound the reduction to at most 32 whole turns. Ordinary headings keep
        // their repeated-subtraction rounding and the inclusive ±π convention.
        if (Math.abs(a) > 64.0 * Math.PI) a %= 2.0 * Math.PI;
        while (a > Math.PI) a -= 2.0 * Math.PI;
        while (a < -Math.PI) a += 2.0 * Math.PI;
        return a;
    }

    @Override
    public String toString() {
        return String.format("CorePose(%.3fm, %.3fm, %.3frad)", xM, yM, headingRad);
    }
}
