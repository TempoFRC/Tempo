#
# Copyright (c) FIRST and other WPILib contributors.
# Open Source Software; you can modify and/or share it under the terms of
# the WPILib BSD license file in the root directory of this project.
#

from typing import Callable

from commands2 import Command, Subsystem
import wpilib
import wpilib.simulation
import wpimath
import wpimath.units
from tempo import BumperConfigs, LimitsConfigs, TankConfigs, TankSideConfigs, Tempo, TempoConfig

from constants import DriveConstants


class Drive(Subsystem):
    def __init__(self) -> None:
        """Creates a new Drive subsystem."""
        super().__init__()

        # The motors on the left side of the drive.
        self.leftLeader = wpilib.PWMSparkMax(DriveConstants.kLeftMotor1Port)
        self.leftFollower = wpilib.PWMSparkMax(DriveConstants.kLeftMotor2Port)

        # The motors on the right side of the drive.
        self.rightLeader = wpilib.PWMSparkMax(DriveConstants.kRightMotor1Port)
        self.rightFollower = wpilib.PWMSparkMax(DriveConstants.kRightMotor2Port)

        # The robot's drive
        self.drive = wpilib.DifferentialDrive(self.leftLeader, self.rightLeader)

        # The left-side drive encoder
        self.leftEncoder = wpilib.Encoder(
            DriveConstants.kLeftEncoderPorts[0],
            DriveConstants.kLeftEncoderPorts[1],
            DriveConstants.kLeftEncoderReversed,
        )

        # The right-side drive encoder
        self.rightEncoder = wpilib.Encoder(
            DriveConstants.kRightEncoderPorts[0],
            DriveConstants.kRightEncoderPorts[1],
            DriveConstants.kRightEncoderReversed,
        )

        self.imu = wpilib.OnboardIMU(wpilib.OnboardIMU.MountOrientation.FLAT)
        self.controller = wpimath.ProfiledPIDController(
            DriveConstants.kTurnP,
            DriveConstants.kTurnI,
            DriveConstants.kTurnD,
            wpimath.TrapezoidProfile.Constraints(
                DriveConstants.kMaxTurnRateDegPerS,
                DriveConstants.kMaxTurnAccelerationDegPerSSquared,
            ),
        )
        self.feedforward = wpimath.SimpleMotorFeedforwardMeters(
            DriveConstants.kS, DriveConstants.kV, DriveConstants.kA
        )

        self.leftLeader.addFollower(self.leftFollower)
        self.rightLeader.addFollower(self.rightFollower)

        # We need to invert one side of the drivetrain so that positive voltages
        # result in both sides moving forward. Depending on how your robot's
        # gearbox is constructed, you might have to invert the left side instead.
        self.rightLeader.setInverted(True)

        # Sets the distance per pulse for the encoders
        self.leftEncoder.setDistancePerPulse(DriveConstants.kEncoderDistancePerPulse)
        self.rightEncoder.setDistancePerPulse(DriveConstants.kEncoderDistancePerPulse)

        # Set the controller to be continuous (because it is an angle controller)
        self.controller.enableContinuousInput(-180, 180)
        # Set the controller tolerance - the delta tolerance ensures the robot is stationary at the
        # setpoint before it is considered as having reached the reference
        self.controller.setTolerance(
            DriveConstants.kTurnToleranceDeg, DriveConstants.kTurnRateToleranceDegPerS
        )

        self.kinematics = wpimath.DifferentialDriveKinematics(DriveConstants.kTrackWidth)

        # Here we use DifferentialDrivePoseEstimator so that we can fuse odometry readings. The
        # numbers used below are robot specific, and should be tuned.
        self.poseEstimator = wpimath.DifferentialDrivePoseEstimator(
            self.kinematics,
            self.imu.getRotation2d(),
            self.leftEncoder.getDistance(),
            self.rightEncoder.getDistance(),
            wpimath.Pose2d(),
            (0.05, 0.05, wpimath.units.degreesToRadians(5)),
            (0.5, 0.5, wpimath.units.degreesToRadians(30)),
        )
        self.field = wpilib.Field2d()
        wpilib.SmartDashboard.putData("Field", self.field)

        # Gains are for example purposes only - must be determined for your own robot!
        self.leftPIDController = wpimath.PIDController(1, 0, 0)
        self.rightPIDController = wpimath.PIDController(1, 0, 0)
        self.velocityFeedforward = wpimath.SimpleMotorFeedforwardMeters(1, 3)

        # Simulation classes
        self.leftEncoderSim = wpilib.simulation.EncoderSim(self.leftEncoder)
        self.rightEncoderSim = wpilib.simulation.EncoderSim(self.rightEncoder)
        self.imuSim = wpilib.simulation.OnboardIMUSim()
        self.drivetrainSystem = wpimath.Models.differentialDriveFromSysId(
            1.98, 0.2, 1.5, 0.3
        )
        self.drivetrainSimulator = wpilib.simulation.DifferentialDrivetrainSim(
            self.drivetrainSystem,
            DriveConstants.kTrackWidth,
            wpimath.DCMotor.CIM(2),
            DriveConstants.kGearing,
            DriveConstants.kWheelDiameter / 2,
        )

        # Tempo plans the autos and drives them through these methods
        side = (
            TankSideConfigs()
            .motor(wpimath.DCMotor.CIM(1))
            .motor_count(2)
            .ratio(DriveConstants.kGearing)
            .wheel_radius(DriveConstants.kWheelDiameter / 2)
            .stator_current_limit(DriveConstants.kCurrentLimit)
        )
        config = (
            TempoConfig()
            .with_tank(
                TankConfigs()
                .left(side)
                .right(side)
                # The top velocity at 12 V the velocity feedforward gives
                .top_speed(self.velocityFeedforward.maxAchievableVelocity(12, 0))
                .track_width(DriveConstants.kTrackWidth)
            )
            .with_limits(
                LimitsConfigs()
                .max_velocity(DriveConstants.kMaxVelocity)
                .max_acceleration(DriveConstants.kMaxAcceleration)
            )
            .with_mass(DriveConstants.kRobotMass)
            .with_frame(DriveConstants.kFrameWidth, DriveConstants.kFrameLength)
            .with_bumpers(BumperConfigs().thickness(DriveConstants.kBumperThickness))
        )
        Tempo.configure(
            self.getPose,
            self.resetPose,
            self.getRobotRelativeVelocities,
            self.driveRobotRelative,
            config,
            self,
        )

    def arcadeDriveCommand(
        self, fwd: Callable[[], float], rot: Callable[[], float]
    ) -> Command:
        """Returns a command that drives the robot with arcade controls.

        :param fwd: the commanded forward movement
        :param rot: the commanded rotation
        """
        # A split-stick arcade command, with forward/backward controlled by the left
        # hand, and turning controlled by the right.
        return self.run(lambda: self.drive.arcadeDrive(fwd(), rot())).withName(
            "arcadeDrive"
        )

    def driveDistanceCommand(self, distance: float, velocity: float) -> Command:
        """Returns a command that drives the robot forward a specified distance at a specified
        velocity.

        :param distance: The distance to drive forward in meters
        :param velocity: The fraction of max velocity at which to drive
        """
        return (
            self.runOnce(
                lambda: (
                    self.leftEncoder.reset(),
                    self.rightEncoder.reset(),
                )
            )
            .andThen(self.run(lambda: self.drive.arcadeDrive(velocity, 0)))
            .until(
                lambda: max(
                    self.leftEncoder.getDistance(), self.rightEncoder.getDistance()
                )
                >= distance
            )
            .finallyDo(lambda interrupted: self.drive.stopMotor())
        )

    def turnToAngleCommand(self, angleDeg: float) -> Command:
        """Returns a command that turns to robot to the specified angle using a motion profile and
        PID controller.

        :param angleDeg: The angle to turn to
        """

        def _reset() -> None:
            self.controller.reset(self.imu.getRotation2d().degrees())

        def _run() -> None:
            rotation_output = self.controller.calculate(
                self.imu.getRotation2d().degrees(), angleDeg
            )
            feedforward = self.feedforward.calculate(
                self.controller.getSetpoint().velocity
            )
            self.drive.arcadeDrive(
                0,
                rotation_output
                + feedforward / wpilib.RobotController.getBatteryVoltage(),
            )

        return (
            self.startRun(_reset, _run)
            .until(self.controller.atGoal)
            .finallyDo(lambda interrupted: self.drive.arcadeDrive(0, 0))
        )

    def getPose(self) -> wpimath.Pose2d:
        """Returns the field-relative position."""
        return self.poseEstimator.getEstimatedPosition()

    def resetPose(self, pose: wpimath.Pose2d) -> None:
        """Resets the field-relative position to the given pose."""
        self.poseEstimator.resetPosition(
            self.imu.getRotation2d(),
            self.leftEncoder.getDistance(),
            self.rightEncoder.getDistance(),
            pose,
        )

    def getRobotRelativeVelocities(self) -> wpimath.ChassisVelocities:
        """Returns the measured robot-relative chassis velocities."""
        return self.kinematics.toChassisVelocities(
            wpimath.DifferentialDriveWheelVelocities(
                self.leftEncoder.getRate(), self.rightEncoder.getRate()
            )
        )

    def driveRobotRelative(self, velocities: wpimath.ChassisVelocities) -> None:
        """Drives at the given robot-relative chassis velocities, with a velocity loop on
        each side."""
        wheelVelocities = self.kinematics.toWheelVelocities(velocities)
        leftFeedforward = self.velocityFeedforward.calculate(wheelVelocities.left)
        rightFeedforward = self.velocityFeedforward.calculate(wheelVelocities.right)

        leftOutput = self.leftPIDController.calculate(
            self.leftEncoder.getRate(), wheelVelocities.left
        )
        rightOutput = self.rightPIDController.calculate(
            self.rightEncoder.getRate(), wheelVelocities.right
        )
        self.leftLeader.setVoltage(leftOutput + leftFeedforward)
        self.rightLeader.setVoltage(rightOutput + rightFeedforward)
        self.drive.feed()

    def periodic(self) -> None:
        self.poseEstimator.update(
            self.imu.getRotation2d(),
            self.leftEncoder.getDistance(),
            self.rightEncoder.getDistance(),
        )
        self.field.setRobotPose(self.getPose())

    def simulationPeriodic(self) -> None:
        # To update our simulation, we set motor voltage inputs, update the
        # simulation, and write the simulated positions and velocities to our
        # simulated encoder and gyro.
        self.drivetrainSimulator.setInputs(
            self.leftLeader.getThrottle() * wpilib.RobotController.getInputVoltage(),
            self.rightLeader.getThrottle() * wpilib.RobotController.getInputVoltage(),
        )
        self.drivetrainSimulator.update(0.02)

        self.leftEncoderSim.setDistance(self.drivetrainSimulator.getLeftPosition())
        self.leftEncoderSim.setRate(self.drivetrainSimulator.getLeftVelocity())
        self.rightEncoderSim.setDistance(self.drivetrainSimulator.getRightPosition())
        self.rightEncoderSim.setRate(self.drivetrainSimulator.getRightVelocity())
        self.imuSim.setYaw(self.drivetrainSimulator.getHeading().radians())
