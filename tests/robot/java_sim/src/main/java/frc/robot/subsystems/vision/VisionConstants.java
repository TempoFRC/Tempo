// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.subsystems.vision;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.util.Units;

public class VisionConstants {

  // AprilTag layout
  public static AprilTagFieldLayout aprilTagLayout =
      AprilTagFieldLayout.loadField(AprilTagFields.kDefaultField);

  // Camera names, must match names configured on coprocessor
  public static String leftCamName = "leftCam";
  public static String rightCamName = "rightCam";

  /** the Limelight the robot has actually run with. */
  public static String limelightName = "limelight-front";

  /**
   * where the PhotonVision cameras sit on the robot.
   *
   * <p>the PhotonVision stack requires measured camera transforms for pose estimation. A Limelight
   * uses the transforms configured in its own web UI.
   */
  public static Transform3d leftCamTransform =
      new Transform3d(
          Units.inchesToMeters(-11.25),
          Units.inchesToMeters(-1.125),
          Units.inchesToMeters(8.625),
          new Rotation3d(
              Units.degreesToRadians(5.0),
              Units.degreesToRadians(25.0),
              Units.degreesToRadians(8.0) + Math.PI));

  public static Transform3d rightCamTransform =
      new Transform3d(
          Units.inchesToMeters(-11.25),
          Units.inchesToMeters(1.125),
          Units.inchesToMeters(8.375),
          new Rotation3d(
              Units.degreesToRadians(6.6),
              Units.degreesToRadians(27.4),
              Units.degreesToRadians(-12.0) + Math.PI));

  // Basic filtering thresholds
  public static double maxAmbiguity = 0.3;
  public static double maxZError = 0.75;

  // standard deviation baselines, for 1 meter dxistance and 1 tag
  // (Adjusted automatically based on distance and # of tags)
  public static double linearStdDevBaseline = 0.02; // Meters
  public static double angularStdDevBaseline = 0.06; // Radians

  // standard deviation multipliers for each camera
  // (Adjust to trust some cameras more than others)
  public static double[] cameraStdDevFactors =
      new double[] {
        1.0, // Camera 0
        1.0 // Camera 1
      };

  // Multipliers to apply for MegaTag 2 observations
  public static double linearStdDevMegatag2Factor = 0.5; // more stable than full 3D solve
  public static double angularStdDevMegatag2Factor =
      Double.POSITIVE_INFINITY; // no rotation data available
}
