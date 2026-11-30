package com.tempo;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;

/** WPILib poses for tests, written as x, y and a heading in radians. */
public final class TestPoses {

    private TestPoses() {}

    /** the WPILib pose at ({@code x}, {@code y}) facing {@code headingRad}. */
    public static Pose2d wpiPose(double x, double y, double headingRad) {
        return new Pose2d(x, y, new Rotation2d(headingRad));
    }
}
