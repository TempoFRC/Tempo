// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.subsystems;

import com.tempo.Tempo;
import com.tempo.config.BumperConfigs;
import com.tempo.config.LimitsConfigs;
import com.tempo.config.MecanumConfigs;
import com.tempo.config.TempoConfig;
import org.wpilib.drivers.motor.PWMSparkMax;
import org.wpilib.hardware.imu.OnboardIMU;
import org.wpilib.hardware.rotation.QuadratureEncoder;
import org.wpilib.math.controller.PIDController;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.framework.TimedRobot;
import org.wpilib.math.controller.SimpleMotorFeedforward;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.MecanumDriveKinematics;
import org.wpilib.math.kinematics.MecanumDriveOdometry;
import org.wpilib.math.kinematics.MecanumDriveWheelPositions;
import org.wpilib.math.kinematics.MecanumDriveWheelVelocities;

/** Represents a mecanum drive style drivetrain. */
public class Drivetrain extends SubsystemBase {
  public static final double MAX_VELOCITY = 3.0; // 3 meters per second
  public static final double MAX_ANGULAR_VELOCITY = Math.PI; // 1/2 rotation per second
  public static final double MAX_ACCELERATION = 3.0; // meters per second squared

  private static final double WHEEL_RADIUS = 0.0508; // meters
  private static final int ENCODER_RESOLUTION = 4096;

  // Frame size without bumpers, and the bumper thickness, for Tempo's robot footprint
  private static final double FRAME_WIDTH = 0.81; // meters
  private static final double FRAME_LENGTH = 0.81; // meters
  private static final double BUMPER_THICKNESS = 0.08; // meters

  private final PWMSparkMax frontLeftMotor = new PWMSparkMax(1);
  private final PWMSparkMax frontRightMotor = new PWMSparkMax(2);
  private final PWMSparkMax backLeftMotor = new PWMSparkMax(3);
  private final PWMSparkMax backRightMotor = new PWMSparkMax(4);

  private final QuadratureEncoder frontLeftEncoder = new QuadratureEncoder(0, 1);
  private final QuadratureEncoder frontRightEncoder = new QuadratureEncoder(2, 3);
  private final QuadratureEncoder backLeftEncoder = new QuadratureEncoder(4, 5);
  private final QuadratureEncoder backRightEncoder = new QuadratureEncoder(6, 7);

  private final Translation2d frontLeftLocation = new Translation2d(0.381, 0.381);
  private final Translation2d frontRightLocation = new Translation2d(0.381, -0.381);
  private final Translation2d backLeftLocation = new Translation2d(-0.381, 0.381);
  private final Translation2d backRightLocation = new Translation2d(-0.381, -0.381);

  private final PIDController frontLeftPIDController = new PIDController(1, 0, 0);
  private final PIDController frontRightPIDController = new PIDController(1, 0, 0);
  private final PIDController backLeftPIDController = new PIDController(1, 0, 0);
  private final PIDController backRightPIDController = new PIDController(1, 0, 0);

  private final OnboardIMU imu = new OnboardIMU(OnboardIMU.MountOrientation.FLAT);

  private final MecanumDriveKinematics kinematics =
      new MecanumDriveKinematics(
          frontLeftLocation, frontRightLocation, backLeftLocation, backRightLocation);

  private final MecanumDriveOdometry odometry =
      new MecanumDriveOdometry(kinematics, imu.getRotation2d(), getCurrentWheelDistances());

  // Gains are for example purposes only - must be determined for your own robot!
  private final SimpleMotorFeedforward feedforward = new SimpleMotorFeedforward(1, 3);

  /** Constructs a MecanumDrive and resets the gyro. */
  public Drivetrain() {
    imu.resetYaw();

    // Set the distance per pulse for the drive encoders. We can simply use the
    // distance traveled for one rotation of the wheel divided by the encoder
    // resolution.
    frontLeftEncoder.setDistancePerPulse(2 * Math.PI * WHEEL_RADIUS / ENCODER_RESOLUTION);
    frontRightEncoder.setDistancePerPulse(2 * Math.PI * WHEEL_RADIUS / ENCODER_RESOLUTION);
    backLeftEncoder.setDistancePerPulse(2 * Math.PI * WHEEL_RADIUS / ENCODER_RESOLUTION);
    backRightEncoder.setDistancePerPulse(2 * Math.PI * WHEEL_RADIUS / ENCODER_RESOLUTION);

    // We need to invert one side of the drivetrain so that positive voltages
    // result in both sides moving forward. Depending on how your robot's
    // gearbox is constructed, you might have to invert the left side instead.
    frontRightMotor.setInverted(true);
    backRightMotor.setInverted(true);

    // Tempo drives the autonomous paths through this subsystem
    Tempo.configure(
        this::getPose,
        this::resetPose,
        this::getRobotRelativeVelocities,
        this::driveRobotRelative,
        new TempoConfig()
            .withMecanum(
                new MecanumConfigs()
                    .wheelOffsets(
                        frontLeftLocation, frontRightLocation, backLeftLocation, backRightLocation))
            .withLimits(
                new LimitsConfigs()
                    .maxVelocity(MAX_VELOCITY)
                    .maxAcceleration(MAX_ACCELERATION)
                    .maxAngularVelocity(MAX_ANGULAR_VELOCITY))
            .withFrame(FRAME_WIDTH, FRAME_LENGTH)
            .withBumpers(new BumperConfigs().thickness(BUMPER_THICKNESS)),
        this);
  }

  /**
   * Returns the current wheel distances measured by the drivetrain.
   *
   * @return The current wheel distances measured by the drivetrain.
   */
  public MecanumDriveWheelPositions getCurrentWheelDistances() {
    return new MecanumDriveWheelPositions(
        frontLeftEncoder.getDistance(),
        frontRightEncoder.getDistance(),
        backLeftEncoder.getDistance(),
        backRightEncoder.getDistance());
  }

  /**
   * Returns the current wheel velocities of the drivetrain.
   *
   * @return The current wheel velocities of the drivetrain.
   */
  public MecanumDriveWheelVelocities getCurrentWheelVelocities() {
    return new MecanumDriveWheelVelocities(
        frontLeftEncoder.getRate(),
        frontRightEncoder.getRate(),
        backLeftEncoder.getRate(),
        backRightEncoder.getRate());
  }

  /**
   * Returns the robot-relative chassis velocities measured by the wheel encoders.
   *
   * @return The robot-relative velocities.
   */
  public ChassisVelocities getRobotRelativeVelocities() {
    return kinematics.toChassisVelocities(getCurrentWheelVelocities());
  }

  /**
   * Set the desired velocities for each wheel.
   *
   * @param velocities The desired wheel velocities.
   */
  public void setVelocities(MecanumDriveWheelVelocities velocities) {
    final double frontLeftFeedforward = feedforward.calculate(velocities.frontLeft);
    final double frontRightFeedforward = feedforward.calculate(velocities.frontRight);
    final double backLeftFeedforward = feedforward.calculate(velocities.rearLeft);
    final double backRightFeedforward = feedforward.calculate(velocities.rearRight);

    final double frontLeftOutput =
        frontLeftPIDController.calculate(frontLeftEncoder.getRate(), velocities.frontLeft);
    final double frontRightOutput =
        frontRightPIDController.calculate(frontRightEncoder.getRate(), velocities.frontRight);
    final double backLeftOutput =
        backLeftPIDController.calculate(backLeftEncoder.getRate(), velocities.rearLeft);
    final double backRightOutput =
        backRightPIDController.calculate(backRightEncoder.getRate(), velocities.rearRight);

    frontLeftMotor.setVoltage(frontLeftOutput + frontLeftFeedforward);
    frontRightMotor.setVoltage(frontRightOutput + frontRightFeedforward);
    backLeftMotor.setVoltage(backLeftOutput + backLeftFeedforward);
    backRightMotor.setVoltage(backRightOutput + backRightFeedforward);
  }

  /**
   * Method to drive the robot using joystick info.
   *
   * @param xVelocity Velocity of the robot in the x direction (forward).
   * @param yVelocity Velocity of the robot in the y direction (sideways).
   * @param rot Angular rate of the robot.
   * @param fieldRelative Whether the provided x and y velocities are relative to the field.
   */
  public void drive(
      double xVelocity, double yVelocity, double rot, boolean fieldRelative, double period) {
    var chassisVelocities = new ChassisVelocities(xVelocity, yVelocity, rot);
    if (fieldRelative) {
      chassisVelocities = chassisVelocities.toRobotRelative(imu.getRotation2d());
    }
    setVelocities(
        kinematics
            .toWheelVelocities(chassisVelocities.discretize(period))
            .desaturate(MAX_VELOCITY));
  }

  /**
   * Drives the robot at the given robot-relative chassis velocities.
   *
   * @param velocities The robot-relative velocities.
   */
  public void driveRobotRelative(ChassisVelocities velocities) {
    drive(velocities.vx, velocities.vy, velocities.omega, false, TimedRobot.DEFAULT_PERIOD);
  }

  /** Updates the field relative position of the robot. */
  public void updateOdometry() {
    odometry.update(imu.getRotation2d(), getCurrentWheelDistances());
  }

  /**
   * Returns the field relative position of the robot.
   *
   * @return The robot's pose.
   */
  public Pose2d getPose() {
    return odometry.getPose();
  }

  /**
   * Resets the field relative position of the robot to the given pose.
   *
   * @param pose The pose to reset to.
   */
  public void resetPose(Pose2d pose) {
    odometry.resetPosition(imu.getRotation2d(), getCurrentWheelDistances(), pose);
  }

  @Override
  public void periodic() {
    updateOdometry();
  }
}
