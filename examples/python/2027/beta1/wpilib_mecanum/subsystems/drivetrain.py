#
# Copyright (c) FIRST and other WPILib contributors.
# Open Source Software; you can modify and/or share it under the terms of
# the WPILib BSD license file in the root directory of this project.
#
import math
from typing import override

import commands2
import wpilib
import wpilib_drivers
import wpimath
from tempo import BumperConfigs, LimitsConfigs, MecanumConfigs, Tempo, TempoConfig

import constants


class Drivetrain(commands2.Subsystem):
    """Represents a mecanum drive style drivetrain."""

    MAX_VELOCITY = 3.0  # 3 meters per second
    MAX_ANGULAR_VELOCITY = math.pi  # 1/2 rotation per second

    WHEEL_RADIUS = 0.0508  # meters
    ENCODER_RESOLUTION = 4096

    def __init__(self) -> None:
        super().__init__()

        self.front_left_motor = wpilib_drivers.PWMSparkMax(1)
        self.front_right_motor = wpilib_drivers.PWMSparkMax(2)
        self.back_left_motor = wpilib_drivers.PWMSparkMax(3)
        self.back_right_motor = wpilib_drivers.PWMSparkMax(4)

        self.front_left_encoder = wpilib.QuadratureEncoder(0, 1)
        self.front_right_encoder = wpilib.QuadratureEncoder(2, 3)
        self.back_left_encoder = wpilib.QuadratureEncoder(4, 5)
        self.back_right_encoder = wpilib.QuadratureEncoder(6, 7)

        # Set the distance per pulse for the drive encoders. We can simply use the
        # distance traveled for one rotation of the wheel divided by the encoder
        # resolution.
        for encoder in (
            self.front_left_encoder,
            self.front_right_encoder,
            self.back_left_encoder,
            self.back_right_encoder,
        ):
            encoder.set_distance_per_pulse(
                math.tau * self.WHEEL_RADIUS / self.ENCODER_RESOLUTION
            )

        self.front_left_location = wpimath.Translation2d(0.381, 0.381)
        self.front_right_location = wpimath.Translation2d(0.381, -0.381)
        self.back_left_location = wpimath.Translation2d(-0.381, 0.381)
        self.back_right_location = wpimath.Translation2d(-0.381, -0.381)

        self.front_left_pid_controller = wpimath.PIDController(1, 0, 0)
        self.front_right_pid_controller = wpimath.PIDController(1, 0, 0)
        self.back_left_pid_controller = wpimath.PIDController(1, 0, 0)
        self.back_right_pid_controller = wpimath.PIDController(1, 0, 0)

        self.imu = wpilib.OnboardIMU(wpilib.OnboardIMU.MountOrientation.FLAT)

        self.kinematics = wpimath.MecanumDriveKinematics(
            self.front_left_location,
            self.front_right_location,
            self.back_left_location,
            self.back_right_location,
        )

        self.odometry = wpimath.MecanumDriveOdometry(
            self.kinematics, self.imu.get_rotation2d(), self.get_current_distances()
        )

        # Gains are for example purposes only - must be determined for your own robot!
        self.feedforward = wpimath.SimpleMotorFeedforwardMeters(1, 3)

        self.imu.reset_yaw()

        # We need to invert one side of the drivetrain so that positive voltages
        # result in both sides moving forward. Depending on how your robot's
        # gearbox is constructed, you might have to invert the left side instead.
        self.front_right_motor.set_inverted(True)
        self.back_right_motor.set_inverted(True)

        # Tempo plans the autos and drives them through these methods
        config = (
            TempoConfig()
            .with_mecanum(
                MecanumConfigs().wheel_offsets(
                    self.front_left_location,
                    self.front_right_location,
                    self.back_left_location,
                    self.back_right_location,
                )
            )
            .with_limits(
                LimitsConfigs()
                .max_velocity(self.MAX_VELOCITY)
                .max_acceleration(constants.MAX_ACCELERATION)
                .max_angular_velocity(self.MAX_ANGULAR_VELOCITY)
            )
            .with_frame(constants.FRAME_WIDTH, constants.FRAME_LENGTH)
            .with_bumpers(BumperConfigs().thickness(constants.BUMPER_THICKNESS))
        )
        Tempo.configure(
            self.get_pose,
            self.reset_pose,
            self.get_robot_relative_velocities,
            self.drive_robot_relative,
            config,
            self,
        )

    def get_current_state(self) -> wpimath.MecanumDriveWheelVelocities:
        """Returns the current state of the drivetrain."""
        return wpimath.MecanumDriveWheelVelocities(
            self.front_left_encoder.get_rate(),
            self.front_right_encoder.get_rate(),
            self.back_left_encoder.get_rate(),
            self.back_right_encoder.get_rate(),
        )

    def get_current_distances(self) -> wpimath.MecanumDriveWheelPositions:
        """Returns the current distances measured by the drivetrain."""
        positions = wpimath.MecanumDriveWheelPositions()
        positions.front_left = self.front_left_encoder.get_distance()
        positions.front_right = self.front_right_encoder.get_distance()
        positions.rear_left = self.back_left_encoder.get_distance()
        positions.rear_right = self.back_right_encoder.get_distance()
        return positions

    def set_velocities(self, velocities: wpimath.MecanumDriveWheelVelocities) -> None:
        """Sets the desired velocities for each wheel."""
        front_left_feedforward = self.feedforward.calculate(velocities.front_left)
        front_right_feedforward = self.feedforward.calculate(velocities.front_right)
        back_left_feedforward = self.feedforward.calculate(velocities.rear_left)
        back_right_feedforward = self.feedforward.calculate(velocities.rear_right)

        front_left_output = self.front_left_pid_controller.calculate(
            self.front_left_encoder.get_rate(), velocities.front_left
        )
        front_right_output = self.front_right_pid_controller.calculate(
            self.front_right_encoder.get_rate(), velocities.front_right
        )
        back_left_output = self.front_left_pid_controller.calculate(
            self.back_left_encoder.get_rate(), velocities.rear_left
        )
        back_right_output = self.front_right_pid_controller.calculate(
            self.back_right_encoder.get_rate(), velocities.rear_right
        )

        self.front_left_motor.set_voltage(front_left_output + front_left_feedforward)
        self.front_right_motor.set_voltage(front_right_output + front_right_feedforward)
        self.back_left_motor.set_voltage(back_left_output + back_left_feedforward)
        self.back_right_motor.set_voltage(back_right_output + back_right_feedforward)

    def drive(
        self,
        x_velocity: float,
        y_velocity: float,
        rot: float,
        field_relative: bool,
        period_seconds: float,
    ) -> None:
        """Method to drive the robot using joystick info."""
        chassis_velocities = wpimath.ChassisVelocities(x_velocity, y_velocity, rot)
        if field_relative:
            chassis_velocities = chassis_velocities.to_robot_relative(
                self.imu.get_rotation2d()
            )

        self.set_velocities(
            self.kinematics.to_wheel_velocities(
                chassis_velocities.discretize(period_seconds)
            ).desaturate(self.MAX_VELOCITY)
        )

    def update_odometry(self) -> None:
        """Updates the field-relative position."""
        self.odometry.update(self.imu.get_rotation2d(), self.get_current_distances())

    def get_pose(self) -> wpimath.Pose2d:
        """Returns the field-relative position."""
        return self.odometry.get_pose()

    def reset_pose(self, pose: wpimath.Pose2d) -> None:
        """Resets the field-relative position to the given pose."""
        self.odometry.reset_position(
            self.imu.get_rotation2d(), self.get_current_distances(), pose
        )

    def get_robot_relative_velocities(self) -> wpimath.ChassisVelocities:
        """Returns the measured robot-relative chassis velocities."""
        return self.kinematics.to_chassis_velocities(self.get_current_state())

    def drive_robot_relative(self, velocities: wpimath.ChassisVelocities) -> None:
        """Drives at the given robot-relative chassis velocities."""
        self.set_velocities(
            self.kinematics.to_wheel_velocities(velocities).desaturate(self.MAX_VELOCITY)
        )

    @override
    def periodic(self) -> None:
        self.update_odometry()
