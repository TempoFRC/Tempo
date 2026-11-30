// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.subsystems.vision;

import static frc.robot.subsystems.vision.VisionConstants.*;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.RobotState;
import frc.robot.subsystems.vision.VisionIO.PoseObservationType;
import frc.robot.util.LoggedTracer;
import java.util.ArrayList;
import java.util.List;
import org.littletonrobotics.junction.Logger;

public class Vision extends SubsystemBase {
  private static final Pose3d[] EMPTY_POSE3D = new Pose3d[0];

  private final VisionConsumer consumer;
  private final VisionIO[] io;
  private final VisionIOInputsAutoLogged[] inputs;
  private final Alert[] disconnectedAlerts;

  // Pre-computed log key strings to avoid per-loop string concatenation
  private final String[] cameraInputKeys;
  private final String[] cameraTagPoseKeys;
  private final String[] cameraRobotPoseKeys;
  private final String[] cameraRobotPoseAcceptedKeys;
  private final String[] cameraRobotPoseRejectedKeys;

  // Pre-allocated lists reused every loop to avoid GC pressure
  private final List<Pose3d> allTagPoses = new ArrayList<>();
  private final List<Pose3d> allRobotPoses = new ArrayList<>();
  private final List<Pose3d> allRobotPosesAccepted = new ArrayList<>();
  private final List<Pose3d> allRobotPosesRejected = new ArrayList<>();
  private final List<Pose3d> tagPoses = new ArrayList<>();
  private final List<Pose3d> robotPoses = new ArrayList<>();
  private final List<Pose3d> robotPosesAccepted = new ArrayList<>();
  private final List<Pose3d> robotPosesRejected = new ArrayList<>();

  public Vision(VisionConsumer consumer, VisionIO... io) {
    this.consumer = consumer;
    this.io = io;

    // initialize inputs
    this.inputs = new VisionIOInputsAutoLogged[io.length];
    for (int i = 0; i < inputs.length; i++) {
      inputs[i] = new VisionIOInputsAutoLogged();
    }

    // initialize disconnected alerts and pre-compute log key strings
    this.disconnectedAlerts = new Alert[io.length];
    cameraInputKeys = new String[io.length];
    cameraTagPoseKeys = new String[io.length];
    cameraRobotPoseKeys = new String[io.length];
    cameraRobotPoseAcceptedKeys = new String[io.length];
    cameraRobotPoseRejectedKeys = new String[io.length];
    for (int i = 0; i < inputs.length; i++) {
      disconnectedAlerts[i] =
          new Alert("Vision camera " + i + " is disconnected.", AlertType.kWarning);
      String prefix = "Vision/Camera" + i;
      cameraInputKeys[i] = prefix;
      cameraTagPoseKeys[i] = prefix + "/TagPoses";
      cameraRobotPoseKeys[i] = prefix + "/RobotPoses";
      cameraRobotPoseAcceptedKeys[i] = prefix + "/RobotPosesAccepted";
      cameraRobotPoseRejectedKeys[i] = prefix + "/RobotPosesRejected";
    }
  }

  /**
   * returns the X angle to the best target, which can be used for simple servoing with vision.
   *
   * @param cameraIndex The index of the camera to use.
   */
  public Rotation2d getTargetX(int cameraIndex) {
    return inputs[cameraIndex].latestTargetObservation.tx();
  }

  @Override
  public void periodic() {
    for (int i = 0; i < io.length; i++) {
      io[i].updateInputs(inputs[i]);
      Logger.processInputs(cameraInputKeys[i], inputs[i]);
    }

    // clear reusable summary lists
    allTagPoses.clear();
    allRobotPoses.clear();
    allRobotPosesAccepted.clear();
    allRobotPosesRejected.clear();

    // Loop over cameras
    for (int cameraIndex = 0; cameraIndex < io.length; cameraIndex++) {
      // update disconnected alert
      disconnectedAlerts[cameraIndex].set(!inputs[cameraIndex].connected);

      // clear reusable per-camera lists
      tagPoses.clear();
      robotPoses.clear();
      robotPosesAccepted.clear();
      robotPosesRejected.clear();

      // add tag poses
      for (int tagId : inputs[cameraIndex].tagIds) {
        var tagPose = aprilTagLayout.getTagPose(tagId);
        if (tagPose.isPresent()) {
          tagPoses.add(tagPose.get());
        }
      }

      // Loop over pose observations
      for (var observation : inputs[cameraIndex].poseObservations) {
        // check whether to reject pose
        boolean rejectPose =
            observation.tagCount() == 0 // must have at least one tag
                || (observation.tagCount() == 1
                    && observation.ambiguity() > maxAmbiguity) // Cannot be high ambiguity
                || Math.abs(observation.pose().getZ())
                    > maxZError // must have realistic Z coordinate

                // must be within the field boundaries
                || observation.pose().getX() < 0.0
                || observation.pose().getX() > aprilTagLayout.getFieldLength()
                || observation.pose().getY() < 0.0
                || observation.pose().getY() > aprilTagLayout.getFieldWidth();

        // add pose to log
        robotPoses.add(observation.pose());
        if (rejectPose) {
          robotPosesRejected.add(observation.pose());
        } else {
          robotPosesAccepted.add(observation.pose());
        }

        // skip if rejected
        if (rejectPose) {
          continue;
        }

        // calculate standard deviations
        double dist = observation.averageTagDistance();
        double stdDevFactor = dist * dist / observation.tagCount();
        double linearStdDev = linearStdDevBaseline * stdDevFactor;
        double angularStdDev = angularStdDevBaseline * stdDevFactor;
        if (observation.type() == PoseObservationType.MEGATAG_2) {
          linearStdDev *= linearStdDevMegatag2Factor;
          angularStdDev *= angularStdDevMegatag2Factor;
        }
        if (cameraIndex < cameraStdDevFactors.length) {
          linearStdDev *= cameraStdDevFactors[cameraIndex];
          angularStdDev *= cameraStdDevFactors[cameraIndex];
        }

        // Send vision observation
        RobotState.getInstance().markVisionActive();
        consumer.accept(
            observation.pose().toPose2d(),
            observation.timestamp(),
            VecBuilder.fill(linearStdDev, linearStdDev, angularStdDev));
      }

      // Log camera metadata
      Logger.recordOutput(cameraTagPoseKeys[cameraIndex], tagPoses.toArray(EMPTY_POSE3D));
      Logger.recordOutput(cameraRobotPoseKeys[cameraIndex], robotPoses.toArray(EMPTY_POSE3D));
      Logger.recordOutput(
          cameraRobotPoseAcceptedKeys[cameraIndex], robotPosesAccepted.toArray(EMPTY_POSE3D));
      Logger.recordOutput(
          cameraRobotPoseRejectedKeys[cameraIndex], robotPosesRejected.toArray(EMPTY_POSE3D));
      allTagPoses.addAll(tagPoses);
      allRobotPoses.addAll(robotPoses);
      allRobotPosesAccepted.addAll(robotPosesAccepted);
      allRobotPosesRejected.addAll(robotPosesRejected);
    }

    // Log summary data
    Logger.recordOutput("Vision/Summary/TagPoses", allTagPoses.toArray(EMPTY_POSE3D));
    Logger.recordOutput("Vision/Summary/RobotPoses", allRobotPoses.toArray(EMPTY_POSE3D));
    Logger.recordOutput(
        "Vision/Summary/RobotPosesAccepted", allRobotPosesAccepted.toArray(EMPTY_POSE3D));
    Logger.recordOutput(
        "Vision/Summary/RobotPosesRejected", allRobotPosesRejected.toArray(EMPTY_POSE3D));

    LoggedTracer.record("Vision");
  }

  @FunctionalInterface
  public static interface VisionConsumer {
    public void accept(
        Pose2d visionRobotPoseMeters,
        double timestampSeconds,
        Matrix<N3, N1> visionMeasurementStdDevs);
  }
}
