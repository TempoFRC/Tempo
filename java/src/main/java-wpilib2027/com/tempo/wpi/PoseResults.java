package com.tempo.wpi;

import com.tempo.internal.CoreMath;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

/** The year-specific geometry signatures behind Pose's shared registry. */
public abstract class PoseResults {
    private final double x;
    private final double y;
    protected PoseResults(double x, double y, double radians) {
        this.x = x;
        this.y = y;
    }

    /** The named registry pose, including its captured heading. */
    public static Pose2d named(String name) { return Pose.lookupNamedPose(name); }
    public double getX() { return x; }
    public double getY() { return y; }

    /** A pose at the same position with the supplied heading in radians. */
    public Pose2d heading(double radians) { return new Pose2d(x, y, new Rotation2d(radians)); }
    /** A pose at the same position with the supplied heading in degrees. */
    public Pose2d headingDeg(double degrees) { return heading(Math.toRadians(degrees)); }
    /** A pose whose heading points at the supplied position. */
    public Pose2d facing(Pose2d other) {
        return heading(CoreMath.atan2(other.getY() - getY(), other.getX() - getX()));
    }
    /** This pose as a WPILib geometry value. */
    public Pose2d toPose2d() { return heading(0.0); }
}
