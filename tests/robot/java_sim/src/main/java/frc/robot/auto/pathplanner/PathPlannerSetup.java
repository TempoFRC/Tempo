// Copyright (c) 2026 FRC 10219
// https://github.com/Team10219
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.auto.pathplanner;

import static edu.wpi.first.units.Units.MetersPerSecond;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.pathfinding.Pathfinding;
import com.pathplanner.lib.util.PathPlannerLogging;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.drive.Drive;
import org.littletonrobotics.junction.Logger;

/**
 * binds PathPlanner to the drivetrain.
 *
 * <p>the mirror of {@code auto.tempo.TempoSetup}: same four drivetrain callables, called once from
 * RobotContainer. Every PathPlanner import in the robot lives in this package.
 */
public final class PathPlannerSetup {
  private static final PIDConstants translationPid = new PIDConstants(5.0, 0.0, 0.0);
  private static final PIDConstants rotationPid = new PIDConstants(5.0, 0.0, 0.0);

  private static final RobotConfig robotConfig =
      new RobotConfig(
          Drive.ROBOT_MASS_KG,
          Drive.ROBOT_MOI,
          new ModuleConfig(
              TunerConstants.FrontLeft.WheelRadius,
              TunerConstants.kSpeedAt12Volts.in(MetersPerSecond),
              Drive.WHEEL_COF,
              DCMotor.getKrakenX60Foc(1)
                  .withReduction(TunerConstants.FrontLeft.DriveMotorGearRatio),
              TunerConstants.FrontLeft.SlipCurrent,
              1),
          Drive.getModuleTranslations());

  private PathPlannerSetup() {}

  public static void configureDrive(Drive drive) {
    AutoBuilder.configure(
        drive::getPose,
        drive::setPose,
        drive::getChassisSpeeds,
        // runVelocityRaw, not runVelocity: PathPlanner's controller is a closed loop; the
        // state-based teleop speed multiplier must not rescale its commands (see TempoSetup).
        drive::runVelocityRaw,
        new PPHolonomicDriveController(translationPid, rotationPid),
        robotConfig,
        () -> DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Red,
        drive);

    Pathfinding.setPathfinder(new LocalADStarAK());
    PathPlannerLogging.setLogActivePathCallback(
        (activePath) ->
            Logger.recordOutput("Odometry/Trajectory", activePath.toArray(new Pose2d[0])));
    PathPlannerLogging.setLogTargetPoseCallback(
        (targetPose) -> Logger.recordOutput("Odometry/TrajectorySetpoint", targetPose));
  }
}
