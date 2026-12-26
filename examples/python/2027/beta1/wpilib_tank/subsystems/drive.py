#
# Copyright (c) FIRST and other WPILib contributors.
# Open Source Software; you can modify and/or share it under the terms of
# the WPILib BSD license file in the root directory of this project.
#

from collections.abc import Callable
from typing import override

from commands2 import Command, Subsystem
import telemetry
import wpilib
import wpilib.simulation
import wpilib_drivers
import wpimath
import wpimath.units
from tempo import BumperConfigs, LimitsConfigs, TankConfigs, TankSideConfigs, Tempo, TempoConfig

from constants import DriveConstants


class Drive(Subsystem):
    def __init__(self) -> None:
        """Creates a new Drive subsystem."""
        super().__init__()

        # The motors on the left side of the drive.
        self.left_leader = wpilib_drivers.PWMSparkMax(DriveConstants.LEFT_MOTOR1_PORT)
        self.left_follower = wpilib_drivers.PWMSparkMax(DriveConstants.LEFT_MOTOR2_PORT)

        # The motors on the right side of the drive.
        self.right_leader = wpilib_drivers.PWMSparkMax(DriveConstants.RIGHT_MOTOR1_PORT)
        self.right_follower = wpilib_drivers.PWMSparkMax(
            DriveConstants.RIGHT_MOTOR2_PORT
        )

        # The robot's drive
        self.drive = wpilib.DifferentialDrive(self.left_leader, self.right_leader)

        # The left-side drive encoder
        self.left_encoder = wpilib.QuadratureEncoder(
            DriveConstants.LEFT_ENCODER_PORTS[0],
            DriveConstants.LEFT_ENCODER_PORTS[1],
            DriveConstants.LEFT_ENCODER_REVERSED,
        )

        # The right-side drive encoder
        self.right_encoder = wpilib.QuadratureEncoder(
            DriveConstants.RIGHT_ENCODER_PORTS[0],
            DriveConstants.RIGHT_ENCODER_PORTS[1],
            DriveConstants.RIGHT_ENCODER_REVERSED,
        )

        self.imu = wpilib.OnboardIMU(wpilib.OnboardIMU.MountOrientation.FLAT)
        self.controller = wpimath.ProfiledPIDController(
            DriveConstants.TURN_P,
            DriveConstants.TURN_I,
            DriveConstants.TURN_D,
            wpimath.TrapezoidProfile.Constraints(
                DriveConstants.MAX_TURN_RATE_DEG_PER_S,
                DriveConstants.MAX_TURN_ACCELERATION_DEG_PER_S_SQUARED,
            ),
        )
        self.feedforward = wpimath.SimpleMotorFeedforwardMeters(
            DriveConstants.S, DriveConstants.V, DriveConstants.A
        )

        self.left_leader.add_follower(self.left_follower)
        self.right_leader.add_follower(self.right_follower)

        # We need to invert one side of the drivetrain so that positive voltages
        # result in both sides moving forward. Depending on how your robot's
        # gearbox is constructed, you might have to invert the left side instead.
        self.right_leader.set_inverted(True)

        # Sets the distance per pulse for the encoders
        self.left_encoder.set_distance_per_pulse(
            DriveConstants.ENCODER_DISTANCE_PER_PULSE
        )
        self.right_encoder.set_distance_per_pulse(
            DriveConstants.ENCODER_DISTANCE_PER_PULSE
        )

        # Set the controller to be continuous (because it is an angle controller)
        self.controller.enable_continuous_input(-180, 180)
        # Set the controller tolerance - the delta tolerance ensures the robot is stationary at the
        # setpoint before it is considered as having reached the reference
        self.controller.set_tolerance(
            DriveConstants.TURN_TOLERANCE_DEG,
            DriveConstants.TURN_RATE_TOLERANCE_DEG_PER_S,
        )

        self.kinematics = wpimath.DifferentialDriveKinematics(DriveConstants.TRACK_WIDTH)

        # Here we use DifferentialDrivePoseEstimator so that we can fuse odometry readings. The
        # numbers used below are robot specific, and should be tuned.
        self.pose_estimator = wpimath.DifferentialDrivePoseEstimator(
            self.imu.get_rotation2d(),
            self.left_encoder.get_distance(),
            self.right_encoder.get_distance(),
            wpimath.Pose2d(),
            (0.05, 0.05, wpimath.units.degrees_to_radians(5)),
            (0.5, 0.5, wpimath.units.degrees_to_radians(30)),
        )
        self.field = wpilib.Field2d()

        # Gains are for example purposes only - must be determined for your own robot!
        self.left_pid_controller = wpimath.PIDController(1, 0, 0)
        self.right_pid_controller = wpimath.PIDController(1, 0, 0)
        self.velocity_feedforward = wpimath.SimpleMotorFeedforwardMeters(1, 3)

        # Simulation classes
        self.left_encoder_sim = wpilib.simulation.QuadratureEncoderSim(self.left_encoder)
        self.right_encoder_sim = wpilib.simulation.QuadratureEncoderSim(self.right_encoder)
        self.imu_sim = wpilib.simulation.OnboardIMUSim()
        self.drivetrain_system = wpimath.Models.differential_drive_from_sys_id(
            1.98, 0.2, 1.5, 0.3
        )
        self.drivetrain_simulator = wpilib.simulation.DifferentialDrivetrainSim(
            self.drivetrain_system,
            DriveConstants.TRACK_WIDTH,
            wpimath.DCMotor.cim(2),
            DriveConstants.GEARING,
            DriveConstants.WHEEL_DIAMETER / 2,
        )

        # Tempo plans the autos and drives them through these methods
        side = (
            TankSideConfigs()
            .motor(wpimath.DCMotor.cim(1))
            .motor_count(2)
            .ratio(DriveConstants.GEARING)
            .wheel_radius(DriveConstants.WHEEL_DIAMETER / 2)
            .stator_current_limit(DriveConstants.CURRENT_LIMIT)
        )
        config = (
            TempoConfig()
            .with_tank(
                TankConfigs()
                .left(side)
                .right(side)
                # The top velocity at 12 V the velocity feedforward gives
                .top_speed(self.velocity_feedforward.max_achievable_velocity(12, 0))
                .track_width(DriveConstants.TRACK_WIDTH)
            )
            .with_limits(
                LimitsConfigs()
                .max_velocity(DriveConstants.MAX_VELOCITY)
                .max_acceleration(DriveConstants.MAX_ACCELERATION)
            )
            .with_mass(DriveConstants.ROBOT_MASS)
            .with_frame(DriveConstants.FRAME_WIDTH, DriveConstants.FRAME_LENGTH)
            .with_bumpers(BumperConfigs().thickness(DriveConstants.BUMPER_THICKNESS))
        )
        Tempo.configure(
            self.get_pose,
            self.reset_pose,
            self.get_robot_relative_velocities,
            self.drive_robot_relative,
            config,
            self,
        )

    def arcade_drive_command(
        self, fwd: Callable[[], float], rot: Callable[[], float]
    ) -> Command:
        """Returns a command that drives the robot with arcade controls.

        :param fwd: the commanded forward movement
        :param rot: the commanded rotation
        """
        # A split-stick arcade command, with forward/backward controlled by the left
        # hand, and turning controlled by the right.
        return self.run(lambda: self.drive.arcade_drive(fwd(), rot())).with_name(
            "arcadeDrive"
        )

    def drive_distance_command(self, distance: float, velocity: float) -> Command:
        """Returns a command that drives the robot forward a specified distance at a specified
        velocity.

        :param distance: The distance to drive forward in meters
        :param velocity: The fraction of max velocity at which to drive
        """
        return (
            self.run_once(
                lambda: (
                    self.left_encoder.reset(),
                    self.right_encoder.reset(),
                )
            )
            .and_then(self.run(lambda: self.drive.arcade_drive(velocity, 0)))
            .until(
                lambda: max(
                    self.left_encoder.get_distance(), self.right_encoder.get_distance()
                )
                >= distance
            )
            .finally_do(lambda interrupted: self.drive.arcade_drive(0, 0))
        )

    def turn_to_angle_command(self, angle_deg: float) -> Command:
        """Returns a command that turns to robot to the specified angle using a motion profile and
        PID controller.

        :param angleDeg: The angle to turn to
        """

        def _reset() -> None:
            self.controller.reset(self.imu.get_rotation2d().degrees())

        def _run() -> None:
            rotation_output = self.controller.calculate(
                self.imu.get_rotation2d().degrees(), angle_deg
            )
            feedforward = self.feedforward.calculate(
                self.controller.get_setpoint().velocity
            )
            self.drive.arcade_drive(
                0,
                rotation_output
                + feedforward / wpilib.RobotController.get_battery_voltage(),
            )

        return (
            self.start_run(_reset, _run)
            .until(self.controller.at_goal)
            .finally_do(lambda interrupted: self.drive.arcade_drive(0, 0))
        )

    def get_pose(self) -> wpimath.Pose2d:
        """Returns the field-relative position."""
        return self.pose_estimator.get_estimated_position()

    def reset_pose(self, pose: wpimath.Pose2d) -> None:
        """Resets the field-relative position to the given pose."""
        self.pose_estimator.reset_position(
            self.imu.get_rotation2d(),
            self.left_encoder.get_distance(),
            self.right_encoder.get_distance(),
            pose,
        )

    def get_robot_relative_velocities(self) -> wpimath.ChassisVelocities:
        """Returns the measured robot-relative chassis velocities."""
        return self.kinematics.to_chassis_velocities(
            wpimath.DifferentialDriveWheelVelocities(
                self.left_encoder.get_rate(), self.right_encoder.get_rate()
            )
        )

    def drive_robot_relative(self, velocities: wpimath.ChassisVelocities) -> None:
        """Drives at the given robot-relative chassis velocities, with a velocity loop on
        each side."""
        wheel_velocities = self.kinematics.to_wheel_velocities(velocities)
        left_feedforward = self.velocity_feedforward.calculate(wheel_velocities.left)
        right_feedforward = self.velocity_feedforward.calculate(wheel_velocities.right)

        left_output = self.left_pid_controller.calculate(
            self.left_encoder.get_rate(), wheel_velocities.left
        )
        right_output = self.right_pid_controller.calculate(
            self.right_encoder.get_rate(), wheel_velocities.right
        )
        self.left_leader.set_voltage(left_output + left_feedforward)
        self.right_leader.set_voltage(right_output + right_feedforward)
        self.drive.feed()

    @override
    def periodic(self) -> None:
        self.pose_estimator.update(
            self.imu.get_rotation2d(),
            self.left_encoder.get_distance(),
            self.right_encoder.get_distance(),
        )
        self.field.set_robot_pose(self.get_pose())
        telemetry.log("Field", self.field)

    @override
    def simulation_periodic(self) -> None:
        # To update our simulation, we set motor voltage inputs, update the
        # simulation, and write the simulated positions and velocities to our
        # simulated encoder and gyro.
        self.drivetrain_simulator.set_inputs(
            self.left_leader.get_throttle()
            * wpilib.RobotController.get_battery_voltage(),
            self.right_leader.get_throttle()
            * wpilib.RobotController.get_battery_voltage(),
        )
        self.drivetrain_simulator.update(0.02)

        self.left_encoder_sim.set_distance(
            self.drivetrain_simulator.get_left_position()
        )
        self.left_encoder_sim.set_rate(self.drivetrain_simulator.get_left_velocity())
        self.right_encoder_sim.set_distance(
            self.drivetrain_simulator.get_right_position()
        )
        self.right_encoder_sim.set_rate(self.drivetrain_simulator.get_right_velocity())
        self.imu_sim.set_yaw(self.drivetrain_simulator.get_heading().radians())

    def arcade_drive_command(
        self, fwd: Callable[[], float], rot: Callable[[], float]
    ) -> Command:
        """Returns a command that drives the robot with arcade controls.

        :param fwd: the commanded forward movement
        :param rot: the commanded rotation
        """
        # A split-stick arcade command, with forward/backward controlled by the left
        # hand, and turning controlled by the right.
        return self.run(lambda: self.drive.arcade_drive(fwd(), rot())).with_name(
            "arcadeDrive"
        )

    def drive_distance_command(self, distance: float, velocity: float) -> Command:
        """Returns a command that drives the robot forward a specified distance at a specified
        velocity.

        :param distance: The distance to drive forward in meters
        :param velocity: The fraction of max velocity at which to drive
        """
        return (
            self.run_once(
                lambda: (
                    self.left_encoder.reset(),
                    self.right_encoder.reset(),
                )
            )
            .and_then(self.run(lambda: self.drive.arcade_drive(velocity, 0)))
            .until(
                lambda: max(
                    self.left_encoder.get_distance(), self.right_encoder.get_distance()
                )
                >= distance
            )
            .finally_do(lambda interrupted: self.drive.arcade_drive(0, 0))
        )

    def turn_to_angle_command(self, angle_deg: float) -> Command:
        """Returns a command that turns to robot to the specified angle using a motion profile and
        PID controller.

        :param angleDeg: The angle to turn to
        """

        def _reset() -> None:
            self.controller.reset(self.imu.get_rotation2d().degrees())

        def _run() -> None:
            rotation_output = self.controller.calculate(
                self.imu.get_rotation2d().degrees(), angle_deg
            )
            feedforward = self.feedforward.calculate(
                self.controller.get_setpoint().velocity
            )
            self.drive.arcade_drive(
                0,
                rotation_output
                + feedforward / wpilib.RobotController.get_battery_voltage(),
            )

        return (
            self.start_run(_reset, _run)
            .until(self.controller.at_goal)
            .finally_do(lambda interrupted: self.drive.arcade_drive(0, 0))
        )
