#
# Copyright (c) FIRST and other WPILib contributors.
# Open Source Software; you can modify and/or share it under the terms of
# the WPILib BSD license file in the root directory of this project.
#

import commands2
import wpilib
import wpilib.drive
from wpimath.controller import PIDController
from wpimath.geometry import Pose2d
from wpimath.kinematics import (
    ChassisSpeeds,
    MecanumDriveOdometry,
    MecanumDriveWheelPositions,
    MecanumDriveWheelSpeeds,
)

from tempo import Tempo

from constants import AutoConstants, DriveConstants


class DriveSubsystem(commands2.Subsystem):
    def __init__(self) -> None:
        """Creates a new DriveSubsystem."""
        super().__init__()

        self.frontLeft = wpilib.PWMSparkMax(DriveConstants.kFrontLeftMotorPort)
        self.rearLeft = wpilib.PWMSparkMax(DriveConstants.kRearLeftMotorPort)
        self.frontRight = wpilib.PWMSparkMax(DriveConstants.kFrontRightMotorPort)
        self.rearRight = wpilib.PWMSparkMax(DriveConstants.kRearRightMotorPort)

        self.mecanumDrive = wpilib.drive.MecanumDrive(
            self.frontLeft, self.rearLeft, self.frontRight, self.rearRight
        )

        # The front-left-side drive encoder
        self.frontLeftEncoder = wpilib.Encoder(
            DriveConstants.kFrontLeftEncoderPorts[0],
            DriveConstants.kFrontLeftEncoderPorts[1],
            DriveConstants.kFrontLeftEncoderReversed,
        )

        # The rear-left-side drive encoder
        self.rearLeftEncoder = wpilib.Encoder(
            DriveConstants.kRearLeftEncoderPorts[0],
            DriveConstants.kRearLeftEncoderPorts[1],
            DriveConstants.kRearLeftEncoderReversed,
        )

        # The front-right--side drive encoder
        self.frontRightEncoder = wpilib.Encoder(
            DriveConstants.kFrontRightEncoderPorts[0],
            DriveConstants.kFrontRightEncoderPorts[1],
            DriveConstants.kFrontRightEncoderReversed,
        )

        # The rear-right-side drive encoder
        self.rearRightEncoder = wpilib.Encoder(
            DriveConstants.kRearRightEncoderPorts[0],
            DriveConstants.kRearRightEncoderPorts[1],
            DriveConstants.kRearRightEncoderReversed,
        )

        # The gyro sensor
        self.gyro = wpilib.ADXRS450_Gyro()

        # Odometry class for tracking robot pose
        self.odometry = MecanumDriveOdometry(
            DriveConstants.kDriveKinematics,
            self.gyro.getRotation2d(),
            MecanumDriveWheelPositions(),
        )

        # Sets the distance per pulse for the encoders
        self.frontLeftEncoder.setDistancePerPulse(DriveConstants.kEncoderDistancePerPulse)
        self.rearLeftEncoder.setDistancePerPulse(DriveConstants.kEncoderDistancePerPulse)
        self.frontRightEncoder.setDistancePerPulse(DriveConstants.kEncoderDistancePerPulse)
        self.rearRightEncoder.setDistancePerPulse(DriveConstants.kEncoderDistancePerPulse)
        # We need to invert one side of the drivetrain so that positive voltages
        # result in both sides moving forward. Depending on how your robot's
        # gearbox is constructed, you might have to invert the left side instead.
        self.frontRight.setInverted(True)
        self.rearRight.setInverted(True)

        # Wheel velocity loops for driveRobotRelative, with the gains MecanumControllerCommand used
        self.frontLeftPIDController = PIDController(DriveConstants.kPFrontLeftVel, 0, 0)
        self.rearLeftPIDController = PIDController(DriveConstants.kPRearLeftVel, 0, 0)
        self.frontRightPIDController = PIDController(DriveConstants.kPFrontRightVel, 0, 0)
        self.rearRightPIDController = PIDController(DriveConstants.kPRearRightVel, 0, 0)

        # Tempo plans the autos and drives them through these methods
        Tempo.configure(
            self.getPose,
            self.resetOdometry,
            self.getRobotRelativeSpeeds,
            self.driveRobotRelative,
            AutoConstants.kTempoConfig,
            self,
        )

    def periodic(self) -> None:
        # Update the odometry in the periodic block
        self.odometry.update(self.gyro.getRotation2d(), self.getCurrentWheelDistances())

    def getPose(self) -> Pose2d:
        """
        Returns the currently-estimated pose of the robot.

        :returns: The pose.
        """
        return self.odometry.getPose()

    def resetOdometry(self, pose: Pose2d) -> None:
        """
        Resets the odometry to the specified pose.

        :param pose: The pose to which to set the odometry.
        """
        self.odometry.resetPosition(
            self.gyro.getRotation2d(), self.getCurrentWheelDistances(), pose
        )

    def drive(self, xSpeed: float, ySpeed: float, rot: float, fieldRelative: bool) -> None:
        """
        Drives the robot at given x, y and theta speeds. Speeds range from [-1, 1] and the linear
        speeds have no effect on the angular speed.

        :param xSpeed: Speed of the robot in the x direction (forward/backwards).
        :param ySpeed: Speed of the robot in the y direction (sideways).
        :param rot: Angular rate of the robot.
        :param fieldRelative: Whether the provided x and y speeds are relative to the field.
        """
        if fieldRelative:
            self.mecanumDrive.driveCartesian(xSpeed, ySpeed, rot, self.gyro.getRotation2d())
        else:
            self.mecanumDrive.driveCartesian(xSpeed, ySpeed, rot)

    def getRobotRelativeSpeeds(self) -> ChassisSpeeds:
        """Returns the measured robot-relative chassis speeds."""
        return DriveConstants.kDriveKinematics.toChassisSpeeds(self.getCurrentWheelSpeeds())

    def driveRobotRelative(self, speeds: ChassisSpeeds) -> None:
        """Drives the robot at the given robot-relative chassis speeds."""
        wheelSpeeds = DriveConstants.kDriveKinematics.toWheelSpeeds(speeds)
        wheelSpeeds.desaturate(AutoConstants.kMaxSpeedMetersPerSecond)
        current = self.getCurrentWheelSpeeds()
        feedforward = DriveConstants.kFeedforward
        self.setDriveMotorControllersVolts(
            feedforward.calculate(wheelSpeeds.frontLeft)
            + self.frontLeftPIDController.calculate(current.frontLeft, wheelSpeeds.frontLeft),
            feedforward.calculate(wheelSpeeds.frontRight)
            + self.frontRightPIDController.calculate(current.frontRight, wheelSpeeds.frontRight),
            feedforward.calculate(wheelSpeeds.rearLeft)
            + self.rearLeftPIDController.calculate(current.rearLeft, wheelSpeeds.rearLeft),
            feedforward.calculate(wheelSpeeds.rearRight)
            + self.rearRightPIDController.calculate(current.rearRight, wheelSpeeds.rearRight),
        )

    def setDriveMotorControllersVolts(
        self,
        frontLeftVoltage: float,
        frontRightVoltage: float,
        rearLeftVoltage: float,
        rearRightVoltage: float,
    ) -> None:
        """Sets the front left drive MotorController to a voltage."""
        self.frontLeft.setVoltage(frontLeftVoltage)
        self.rearLeft.setVoltage(rearLeftVoltage)
        self.frontRight.setVoltage(frontRightVoltage)
        self.rearRight.setVoltage(rearRightVoltage)
        self.mecanumDrive.feed()

    def resetEncoders(self) -> None:
        """Resets the drive encoders to currently read a position of 0."""
        self.frontLeftEncoder.reset()
        self.rearLeftEncoder.reset()
        self.frontRightEncoder.reset()
        self.rearRightEncoder.reset()

    def getFrontLeftEncoder(self) -> wpilib.Encoder:
        """
        Gets the front left drive encoder.

        :returns: the front left drive encoder
        """
        return self.frontLeftEncoder

    def getRearLeftEncoder(self) -> wpilib.Encoder:
        """
        Gets the rear left drive encoder.

        :returns: the rear left drive encoder
        """
        return self.rearLeftEncoder

    def getFrontRightEncoder(self) -> wpilib.Encoder:
        """
        Gets the front right drive encoder.

        :returns: the front right drive encoder
        """
        return self.frontRightEncoder

    def getRearRightEncoder(self) -> wpilib.Encoder:
        """
        Gets the rear right drive encoder.

        :returns: the rear right encoder
        """
        return self.rearRightEncoder

    def getCurrentWheelSpeeds(self) -> MecanumDriveWheelSpeeds:
        """
        Gets the current wheel speeds.

        :returns: the current wheel speeds in a MecanumDriveWheelSpeeds object.
        """
        return MecanumDriveWheelSpeeds(
            self.frontLeftEncoder.getRate(),
            self.frontRightEncoder.getRate(),
            self.rearLeftEncoder.getRate(),
            self.rearRightEncoder.getRate(),
        )

    def getCurrentWheelDistances(self) -> MecanumDriveWheelPositions:
        """
        Gets the current wheel distance measurements.

        :returns: the current wheel distance measurements in a MecanumDriveWheelPositions object.
        """
        positions = MecanumDriveWheelPositions()
        positions.frontLeft = self.frontLeftEncoder.getDistance()
        positions.frontRight = self.frontRightEncoder.getDistance()
        positions.rearLeft = self.rearLeftEncoder.getDistance()
        positions.rearRight = self.rearRightEncoder.getDistance()
        return positions

    def setMaxOutput(self, maxOutput: float) -> None:
        """
        Sets the max output of the drive. Useful for scaling the drive to drive more slowly.

        :param maxOutput: the maximum output to which the drive will be constrained
        """
        self.mecanumDrive.setMaxOutput(maxOutput)

    def zeroHeading(self) -> None:
        """Zeroes the heading of the robot."""
        self.gyro.reset()

    def getHeading(self) -> float:
        """
        Returns the heading of the robot.

        :returns: the robot's heading in degrees, from -180 to 180
        """
        return self.gyro.getRotation2d().degrees()

    def getTurnRate(self) -> float:
        """
        Returns the turn rate of the robot.

        :returns: The turn rate of the robot, in degrees per second
        """
        return -self.gyro.getRate()
