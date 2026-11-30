#
# Copyright (c) FIRST and other WPILib contributors.
# Open Source Software; you can modify and/or share it under the terms of
# the WPILib BSD license file in the root directory of this project.
#

"""
The constants module provides a convenient place for teams to hold robot-wide numerical or
boolean constants. This module should not be used for any other purpose. All constants should
be declared at module level or in classes.
"""

import math

from wpimath.controller import SimpleMotorFeedforwardMeters
from wpimath.geometry import Translation2d
from wpimath.kinematics import MecanumDriveKinematics
from wpimath.trajectory import TrapezoidProfile

from tempo import BumperConfigs, LimitsConfigs, MecanumConfigs, TempoConfig


class DriveConstants:
    kFrontLeftMotorPort = 0
    kRearLeftMotorPort = 1
    kFrontRightMotorPort = 2
    kRearRightMotorPort = 3

    kFrontLeftEncoderPorts = (0, 1)
    kRearLeftEncoderPorts = (2, 3)
    kFrontRightEncoderPorts = (4, 5)
    kRearRightEncoderPorts = (6, 7)

    kFrontLeftEncoderReversed = False
    kRearLeftEncoderReversed = True
    kFrontRightEncoderReversed = False
    kRearRightEncoderReversed = True

    kTrackWidth = 0.5
    # Distance between centers of right and left wheels on robot
    kWheelBase = 0.7
    # Distance between centers of front and back wheels on robot

    kDriveKinematics = MecanumDriveKinematics(
        Translation2d(kWheelBase / 2, kTrackWidth / 2),
        Translation2d(kWheelBase / 2, -kTrackWidth / 2),
        Translation2d(-kWheelBase / 2, kTrackWidth / 2),
        Translation2d(-kWheelBase / 2, -kTrackWidth / 2),
    )

    kEncoderCPR = 1024
    kWheelDiameterMeters = 0.15
    # Assumes the encoders are directly mounted on the wheel shafts
    kEncoderDistancePerPulse = (kWheelDiameterMeters * math.pi) / kEncoderCPR

    # These are example values only - DO NOT USE THESE FOR YOUR OWN ROBOT!
    # These characterization values MUST be determined either experimentally or theoretically
    # for *your* robot's drive.
    # The SysId tool provides a convenient method for obtaining these values for your robot.
    kFeedforward = SimpleMotorFeedforwardMeters(1, 0.8, 0.15)

    # Example value only - as above, this must be tuned for your drive!
    kPFrontLeftVel = 0.5
    kPRearLeftVel = 0.5
    kPFrontRightVel = 0.5
    kPRearRightVel = 0.5

    # Example values only: the frame size without bumpers, and the bumper thickness
    kFrameWidth = 0.6
    kFrameLength = 0.8
    kBumperThickness = 0.09


class OIConstants:
    kDriverControllerPort = 0


class AutoConstants:
    kMaxSpeedMetersPerSecond = 3
    kMaxAccelerationMetersPerSecondSquared = 3
    kMaxAngularSpeedRadiansPerSecond = math.pi
    kMaxAngularSpeedRadiansPerSecondSquared = math.pi

    kPXController = 0.5
    kPYController = 0.5
    kPThetaController = 0.5

    # Constraint for the motion profilied robot angle controller
    kThetaControllerConstraints = TrapezoidProfile.Constraints(
        kMaxAngularSpeedRadiansPerSecond, kMaxAngularSpeedRadiansPerSecondSquared
    )

    # The drivetrain and limits Tempo plans the autos with
    kTempoConfig = (
        TempoConfig()
        .with_mecanum(
            MecanumConfigs().wheel_offsets(
                (DriveConstants.kWheelBase / 2, DriveConstants.kTrackWidth / 2),
                (DriveConstants.kWheelBase / 2, -DriveConstants.kTrackWidth / 2),
                (-DriveConstants.kWheelBase / 2, DriveConstants.kTrackWidth / 2),
                (-DriveConstants.kWheelBase / 2, -DriveConstants.kTrackWidth / 2),
            )
        )
        .with_limits(
            LimitsConfigs()
            .max_velocity(kMaxSpeedMetersPerSecond)
            .max_acceleration(kMaxAccelerationMetersPerSecondSquared)
            .max_angular_velocity(kMaxAngularSpeedRadiansPerSecond)
            .max_angular_acceleration(kMaxAngularSpeedRadiansPerSecondSquared)
        )
        .with_frame(DriveConstants.kFrameWidth, DriveConstants.kFrameLength)
        .with_bumpers(BumperConfigs().thickness(DriveConstants.kBumperThickness))
    )
