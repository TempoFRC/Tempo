package com.tempo.internal;

import edu.wpi.first.math.geometry.Translation2d;

/**
 * internal 2D point: x and y in meters. Not part of the public API; the
 * public API uses WPILib {@link Translation2d}.
 */
public record Point2d(double xM, double yM) {

    public static final Point2d ORIGIN = new Point2d(0.0, 0.0);

    /** the internal twin of a WPILib translation. */
    public static Point2d of(Translation2d t) {
        return new Point2d(t.getX(), t.getY());
    }

    /** this point as a WPILib translation. */
    public Translation2d toWpi() {
        return new Translation2d(xM, yM);
    }

    /** each point as a WPILib translation, in order, as an unmodifiable list. */
    public static java.util.List<Translation2d> toTranslations(java.util.List<Point2d> points) {
        return points.stream().map(Point2d::toWpi).toList();
    }

    /** each WPILib translation as an internal point, in order, as an unmodifiable list. */
    public static java.util.List<Point2d> ofAll(java.util.List<Translation2d> translations) {
        return translations.stream().map(Point2d::of).toList();
    }

    /** Euclidean distance to another point, in meters. */
    public double distanceTo(Point2d other) {
        double dx = xM - other.xM;
        double dy = yM - other.yM;
        return Math.sqrt(dx * dx + dy * dy);
    }

    @Override
    public String toString() {
        return String.format("Point2d(%.3fm, %.3fm)", xM, yM);
    }
}
