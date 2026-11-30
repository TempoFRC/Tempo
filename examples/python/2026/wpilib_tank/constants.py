#
# Copyright (c) FIRST and other WPILib contributors.
# Open Source Software; you can modify and/or share it under the terms of
# the WPILib BSD license file in the root directory of this project.
#

"""
A place for the constant values in the code that may be used in more than one place. 
This offers a convenient resources to teams who need to make both quick and universal
changes.
"""

from wpimath.kinematics import DifferentialDriveKinematics
from wpimath.system.plant import DCMotor

from tempo import BumperConfigs, LimitsConfigs, TankConfigs, TankSideConfigs, TempoConfig

import math

# ID for the driver's joystick.
kDriverControllerPort = 0

# The PWM IDs for the drivetrain motor controllers.
kLeftMotor1Port = 0
kLeftMotor2Port = 1
kRightMotor1Port = 2
kRightMotor2Port = 3

# Encoders and their respective motor controllers.
kLeftEncoderPorts = (0, 1)
kRightEncoderPorts = (2, 3)
kLeftEncoderReversed = False
kRightEncoderReversed = True

# In meters, distance between wheels on each side of robot.
kTrackWidthMeters = 0.69
kDriveKinematics = DifferentialDriveKinematics(kTrackWidthMeters)

# Encoder counts per revolution/rotation.
kEncoderCPR = 1024
kWheelDiameterMeters = 0.15

# Assumes the encoders are directly mounted on the wheel shafts
kEncoderDistancePerPulse = (kWheelDiameterMeters * math.pi) / kEncoderCPR

# These are example values only - DO NOT USE THESE FOR YOUR OWN ROBOT!
# These characterization values MUST be determined either experimentally or theoretically
# for *your* robot's drive.
# The Robot Characterization Toolsuite provides a convenient tool for obtaining these
# values for your robot.
ksVolts = 0.22
kvVoltSecondsPerMeter = 1.98
kaVoltSecondsSquaredPerMeter = 0.2

# Example value only - as above, this must be tuned for your drive!
kPDriveVel = 8.5

# The max velocity and acceleration for our autonomous.
kMaxSpeedMetersPerSecond = 3
kMaxAccelerationMetersPerSecondSquared = 1

# Reasonable baseline values for a RAMSETE follower in units of meters and seconds.
kRamseteB = 2
kRamseteZeta = 0.7

# The number of motors on the robot.
kDrivetrainMotorCount = 4

# Example values only, like the characterization values above.
# Gear reduction from the motors to the wheels, which puts the NEOs' free speed just above
# the top speed the characterization gives.
kDriveGearing = 7.31
# Current limit per drive motor, in amps.
kDriveCurrentLimitAmps = 40
# Weight with the battery and bumpers on.
kRobotMassKg = 50
# Frame size without bumpers, and the bumper thickness, in meters.
kFrameWidthMeters = 0.81
kFrameLengthMeters = 0.69
kBumperThicknessMeters = 0.09

# The drivetrain as Tempo plans for it.
kTempoDriveSide = (
    TankSideConfigs()
    .motor(DCMotor.NEO(1))
    .motor_count(kDrivetrainMotorCount // 2)
    .ratio(kDriveGearing)
    .wheel_radius(kWheelDiameterMeters / 2)
    .stator_current_limit(kDriveCurrentLimitAmps)
)
kTempoConfig = (
    TempoConfig()
    .with_tank(
        TankConfigs()
        .left(kTempoDriveSide)
        .right(kTempoDriveSide)
        # Top speed at 12 V, from the characterization values
        .top_speed((12 - ksVolts) / kvVoltSecondsPerMeter)
        .track_width(kTrackWidthMeters)
    )
    .with_limits(
        LimitsConfigs()
        .max_velocity(kMaxSpeedMetersPerSecond)
        .max_acceleration(kMaxAccelerationMetersPerSecondSquared)
    )
    .with_mass(kRobotMassKg)
    .with_frame(kFrameWidthMeters, kFrameLengthMeters)
    .with_bumpers(BumperConfigs().thickness(kBumperThicknessMeters))
)
