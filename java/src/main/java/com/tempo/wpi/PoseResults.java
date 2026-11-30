package com.tempo.wpi;

import com.tempo.internal.CoreMath;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;

/** The year-specific geometry signatures behind Pose's shared registry. */
public abstract class PoseResults extends Pose2d {
    protected PoseResults(double x, double y, double radians) {
        super(x, y, new Rotation2d(radians));
    }

    /** The named registry pose, including its captured heading. */
    public static Pose named(String name) {
        Pose2d pose = Pose.lookupNamedPose(name);
        return new Pose(pose.getX(), pose.getY(), pose.getRotation().getRadians());
    }

    /** A pose at the same position with the supplied heading in radians. */
    public Pose heading(double radians) { return new Pose(getX(), getY(), radians); }
    /** A pose at the same position with the supplied heading in degrees. */
    public Pose headingDeg(double degrees) { return heading(Math.toRadians(degrees)); }
    /** A pose whose heading points at the supplied position. */
    public Pose facing(Pose2d other) {
        return heading(CoreMath.atan2(other.getY() - getY(), other.getX() - getX()));
    }
    /** This pose as a WPILib geometry value. */
    public Pose2d toPose2d() { return this; }
}
