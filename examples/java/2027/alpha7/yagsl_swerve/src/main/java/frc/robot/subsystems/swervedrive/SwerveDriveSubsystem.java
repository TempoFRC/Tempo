// This file is from YAGSL's examples/commands2 (tag v2026.11.24) and is under the
// GNU LGPL 2.1 (YAGSL-License.txt). Changed on 2026-11-29 for Tempo:
// configureTempo() replaces configurePathPlanner(), and driveToPose() uses Tempo.

package frc.robot.subsystems.swervedrive;


import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.Second;
import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Volts;

import com.ctre.phoenix6.hardware.Pigeon2;
import com.tempo.Tempo;
import com.tempo.config.ModuleConfigs;
import com.tempo.config.TempoConfig;
import frc.robot.Constants;
import frc.robot.Constants.DrivebaseConstants;
import java.io.File;
import java.util.function.DoubleSupplier;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.command2.sysid.SysIdRoutine;
import org.wpilib.framework.RobotBase;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.estimator.SwerveDrivePoseEstimator;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.system.Filesystem;
import swervelib.commands2.SwerveParser;
import swervelib.core.parser.SwerveParser.SwerveDriveDevices;
import yams.commands2.config.SwerveDriveConfig;
import yams.commands2.swerve.SwerveDrive;
import yams.commands2.swerve.SwerveInputStream;
import yams.core.mechanisms.swerve.SwerveModule;
import yams.core.motorcontrollers.SmartMotorController;
import yams.core.telemetry.SwerveDriveTelemetryConfig;
import yams.core.telemetry.enums.TelemetryVerbosity;

public class SwerveDriveSubsystem extends SubsystemBase
{

  private SwerveDrive                   drive;
  private Pigeon2                       gyro;


  public SwerveDriveSubsystem()
  {
    var cfg = new SwerveDriveConfig()
        .withStartingPose(new Pose2d(3, 3, Rotation2d.ZERO))
        .withSubsystem(this)
        .withTranslationController(new PIDController(4, 0, 0))
        // YAMS stops any module asked for less than 0.1 m/s (its default module velocity deadband), so a weak
        // rotation gain leaves heading control and driveToPoseYAMS short of their target. At kP = 3 that dead zone
        // is under 4.5 degrees.
        .withRotationController(new PIDController(3, 0, 0))
        .withTelemetry("swerve", new SwerveDriveTelemetryConfig(TelemetryVerbosity.HIGH));

    SwerveParser.parse(new File(Filesystem.getDeployDirectory(), "swerve/base"));
    SwerveDriveDevices<SwerveDrive> devices = SwerveParser.createSwerveDriveDevices(cfg);
    drive = devices.swerveDrive();
    gyro = (Pigeon2) devices.gyro();
    // You can also create the SwerveDrive without the ability to retrieve the devices like this.
    // drive = SwerveParser.createSwerveDrive(cfg);

    configureTempo();
  }

  /**
   * Configure Tempo from the swerve JSON files YAGSL parsed and {@link Constants}, so that Tempo autos can drive this
   * subsystem.
   */
  private void configureTempo()
  {
    var gearing = SwerveParser.physicalPropertiesJson.gearing.drive;

    TempoConfig config = new TempoConfig()
        .withModule(new ModuleConfigs()
                        .wheelRadius(Inches.of(gearing.diameter / 2))
                        .motor(drive.getModules()[0].getDriveMotorController().getDCMotor())
                        .ratio(gearing.gearRatio)
                        .statorCurrentLimit(SwerveParser.physicalPropertiesJson.statorCurrentLimit.drive))
        .withModuleOffsets(drive.getKinematics().getModules())
        .withMass(Constants.ROBOT_MASS)
        .withFrame(DrivebaseConstants.ROBOT_WIDTH, DrivebaseConstants.ROBOT_LENGTH);

    Tempo.configure(
        drive::getPose,
        drive::resetOdometry,
        drive::getRobotRelativeSpeed,
        drive::setRobotRelativeChassisSpeeds,
        config,
        this);
  }

  /**
   * Drive to the given pose with Tempo, which plans a path around the field's obstacles (from Tempo's game pack). The
   * robot comes to a stop at the pose.
   *
   * @param pose {@link Pose2d} to drive to. Field relative, blue-origin where 0deg is facing towards RED alliance.
   * @return {@link Command} that drives to the pose, ending when it arrives.
   */
  public Command driveToPose(Pose2d pose)
  {
    return Tempo.to(pose).command();
  }

  /**
   * Drive straight to the given pose with YAMS' {@link SwerveDrive#driveToPose(Pose2d)}, using the translation and
   * rotation PID controllers from the {@link SwerveDriveConfig}. No path planning, so nothing steers it around
   * obstacles; it runs until canceled.
   *
   * @param pose {@link Pose2d} to drive to. Field relative, blue-origin where 0deg is facing towards RED alliance.
   * @return {@link Command} that drives to the pose.
   */
  public Command driveToPoseYAMS(Pose2d pose)
  {
    return drive.driveToPose(pose);
  }

  /**
   * Zero the gyro, resetting the robot's heading to face away from the driver station (0deg, red alliance side).
   *
   * @return {@link Command} that zeroes the gyro.
   */
  public Command zeroGyro()
  {
    return Commands.runOnce(drive::zeroGyro, this).withName("Zero Gyro");
  }

  public SwerveInputStream getAngularVelocityStream(DoubleSupplier x, DoubleSupplier y, DoubleSupplier rot)
  {
    return SwerveInputStream.of(drive, x, y, rot);
  }

  /**
   * Get the current heading of the robot, as reported by odometry.
   *
   * @return {@link Rotation2d} of the robot's heading.
   */
  public Rotation2d getHeading()
  {
    return drive.getGyroRotation3d().toRotation2d();
  }

  /**
   * Get the gyro's full 3 axis orientation (roll, pitch, and yaw) as a {@link Rotation3d}.
   * <p>
   * {@link SwerveDrive#getGyroRotation3d()} already reports the robot's attitude, but yaw is the only axis MegaTag2
   * pose estimation actually requires. This subsystem reads the raw {@link Pigeon2} device (via
   * {@link SwerveParser#createSwerveDriveDevices}, see "How to access raw hardware devices" in the docs) to show how
   * to get at the IMU directly, e.g. for its roll and pitch rates. That's a
   * nice to have here, not a requirement. Any gyro that only reports yaw (NavX, ADIS16470, ADXRS450, or otherwise)
   * still works fine for MegaTag2, and feeding it real roll and pitch could help or hurt the resulting pose
   * depending on your camera mount and how noisy that data is, so don't treat it as free accuracy.
   *
   * @return {@link Rotation3d} of the gyro.
   */
  public Rotation3d getGyroRotation3d()
  {
    if (RobotBase.isSimulation())
    {
      // Only required if you cant simulate the gyro's orientation.'
      return new Rotation3d(0, 0, drive.getSimPose().getRotation().getRadians());
    }
    return gyro.getRotation3d();
  }

  // getGyroAngularVelocity() returned YALL's AngularVelocity3d for the Limelight subsystem (see disabled-vision/). YALL has no 2027_alpha7
  // vendordep yet, so it is commented out until it does.
//  /**
//   * Get the robot's full 3 axis angular velocity (roll, pitch, and yaw rates), read directly off the raw
//   * {@link Pigeon2} device obtained via {@link SwerveParser#createSwerveDriveDevices}. As with
//   * {@link #getGyroRotation3d()}, only the yaw rate is required for MegaTag2. The roll and pitch rates are extra
//   * accuracy this subsystem happens to have available because it grabbed the raw gyro, not something every robot
//   * needs to supply.
//   *
//   * @return {@link AngularVelocity3d} of the gyro's roll, pitch, and yaw rates.
//   */
//  public AngularVelocity3d getGyroAngularVelocity()
//  {
//    // Only required if you cant simulate the angular velocity of the gyro.
//    if (RobotBase.isSimulation())
//      return new AngularVelocity3d(RotationsPerSecond.zero(), RotationsPerSecond.zero(), RotationsPerSecond.zero());
//    return new AngularVelocity3d(gyro.getAngularVelocityXWorld().getValue(),
//                                 gyro.getAngularVelocityYWorld().getValue(),
//                                 gyro.getAngularVelocityZWorld().getValue());
//  }

  /**
   * Gets the measured pose (position and rotation) of the robot, as reported by odometry.
   *
   * @return The robot's pose.
   */
  public Pose2d getPose()
  {
    return drive.getPose();
  }

  /**
   * Reset the pose estimator (and, in simulation, the ground truth pose) to the given pose.
   *
   * @param pose Pose to reset to. Field relative, blue-origin.
   */
  public void resetOdometry(Pose2d pose)
  {
    drive.resetOdometry(pose);
  }

  /**
   * Get the {@link Field2d} used to display the robot's pose, so callers (e.g. vision subsystems) can publish
   * additional {@link org.wpilib.smartdashboard.FieldObject2d}s onto the same field widget instead of
   * creating their own.
   *
   * @return {@link Field2d} of the drive.
   */
  public Field2d getField2d()
  {
    return drive.getField2d();
  }

  /**
   * Fuse a vision-derived pose measurement, e.g. from {@link frc.robot.subsystems.vision.LimelightVisionSubsystem}, into the
   * drive's pose estimator.
   *
   * @param visionPose        Vision-measured {@link Pose2d}, field relative, blue-origin.
   * @param timestampSeconds  Timestamp the measurement was taken at, matching {@link org.wpilib.system.Timer#getTimestamp()}.
   */
  public void addVisionMeasurement(Pose2d visionPose, double timestampSeconds)
  {
    drive.addVisionMeasurement(visionPose, timestampSeconds);
  }

  /**
   * Drive with a field relative {@link SwerveInputStream}. YAMS converts the field relative velocities with the same
   * heading its heading controller uses (the gyro on a robot, the simulated heading in simulation).
   *
   * @param stream Field relative {@link SwerveInputStream}.
   * @return {@link Command} that drives with the stream.
   */
  public Command driveFieldRelative(SwerveInputStream stream)
  {
    return run(() -> drive.setFieldRelativeChassisSpeeds(stream.get())).withName("Drive Field Relative");
  }

  /**
   * Create a {@link Command} that runs a full SysId characterization routine (quasistatic and dynamic, forward and
   * reverse) on a single swerve module's drive motor. The module's azimuth is held pointed straight ahead for the
   * duration of the test so only the drive motor is characterized.
   *
   * @param moduleName Name of the module to test, e.g. "frontleft", "frontright", "backleft", or "backright".
   * @return {@link Command} that runs the full SysId routine on the given module.
   */
  public Command sysIdModule(String moduleName)
  {

    SwerveModule         module       = drive.getModule(moduleName).orElseThrow();
    SmartMotorController driveMotor   = module.getDriveMotorController();
    SmartMotorController azimuthMotor = module.getAzimuthMotorController();

    SysIdRoutine routine = new SysIdRoutine(
        new SysIdRoutine.Config(Volts.of(1).per(Second), Volts.of(7), Seconds.of(10)),
        new SysIdRoutine.Mechanism(
            azimuthMotor::setVoltage,
            log -> log.motor(moduleName + "-azimuth")
                      .voltage(azimuthMotor.getVoltage())
                      .angularPosition(azimuthMotor.getMechanismPosition())
                      .angularVelocity(azimuthMotor.getMechanismVelocity()),
            this,
            moduleName + "-azimuth"
        )
    );

    return Commands.runOnce(() -> azimuthMotor.setPosition(Rotation2d.ZERO.getMeasure()))
                   .andThen(routine.quasistatic(SysIdRoutine.Direction.FORWARD))
                   .andThen(Commands.waitSeconds(1))
                   .andThen(routine.quasistatic(SysIdRoutine.Direction.REVERSE))
                   .andThen(Commands.waitSeconds(1))
                   .andThen(routine.dynamic(SysIdRoutine.Direction.FORWARD))
                   .andThen(Commands.waitSeconds(1))
                   .andThen(routine.dynamic(SysIdRoutine.Direction.REVERSE))
                   .withName("SysId " + moduleName + " Azimuth");
  }

  @Override
  public void periodic()
  {
    drive.updateTelemetry();
  }

  @Override
  public void simulationPeriodic()
  {
    drive.simIterate();
  }

  public Pose2d getSimPose()
  {
    return drive.getSimPose();
  }

  public SwerveDrivePoseEstimator createPoseEstimator()
  {
    return new SwerveDrivePoseEstimator(drive.getKinematics(), gyro.getRotation2d(), drive.getModulePositions(), drive.getConfig().getInitialPose());
  }

  public void updatePoseEstimator(SwerveDrivePoseEstimator visionPoseEstimator)
  {
    visionPoseEstimator.update(gyro.getRotation2d(), drive.getModulePositions());
  }
}

