#
# Copyright (c) FIRST and other WPILib contributors.
# Open Source Software; you can modify and/or share it under the terms of
# the WPILib BSD license file in the root directory of this project.
#

import telemetry
import tunables
import wpimath

import commands2
import commands2.button
import commands2.cmd

from tempo import TempoAutos

import constants

import commands.autos

from subsystems.drivetrain import Drivetrain


class RobotContainer:
    """
    This class is where the bulk of the robot should be declared. Since Command-based is a
    "declarative" paradigm, very little robot logic should actually be handled in the :class:`.Robot`
    periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
    subsystems, commands, and button mappings) should be declared here.
    """

    def __init__(self) -> None:
        # The robot's subsystems
        self.mecanum = Drivetrain()

        # Retained command handles

        # A simple auto routine that drives forward a specified distance, and then stops.
        self.drive_forward = commands.autos.Autos.drive_forward()

        # An auto routine that drives an 's' curve.
        self.example_path = commands.autos.Autos.example_path()

        # The driver's controller
        self.driver_controller = commands2.button.CommandDualShock4Controller(
            constants.DRIVER_CONTROLLER_PORT
        )

        # Slew rate limiters to make joystick inputs more gentle; 1/3 sec from 0 to 1.
        self.x_velocity_limiter = wpimath.SlewRateLimiter(3)
        self.y_velocity_limiter = wpimath.SlewRateLimiter(3)
        self.rot_limiter = wpimath.SlewRateLimiter(3)

        # Configure default commands
        # Set the default drive command to field-relative mecanum drive
        self.mecanum.set_default_command(
            commands2.cmd.run(lambda: self.drive_with_joystick(True), self.mecanum)
        )

        # Chooser, with every Tempo auto and Drive forward selected
        self.chooser = TempoAutos.chooser(self.drive_forward)

        # Put the chooser on the dashboard
        tunables.publish("Autonomous", self.chooser)

    def drive_with_joystick(self, field_relative: bool) -> None:
        # Get the x velocity. We are inverting this because Xbox controllers return
        # negative values when we push forward.
        x_velocity = (
            -self.x_velocity_limiter.calculate(self.driver_controller.get_left_y())
            * Drivetrain.MAX_VELOCITY
        )

        # Get the y velocity or sideways/strafe velocity. We are inverting this because
        # we want a positive value when we pull to the left. Xbox controllers
        # return positive values when you pull to the right by default.
        y_velocity = (
            -self.y_velocity_limiter.calculate(self.driver_controller.get_left_x())
            * Drivetrain.MAX_VELOCITY
        )

        # Get the rate of angular rotation. We are inverting this because we want a
        # positive value when we pull to the left (remember, CCW is positive in
        # mathematics). Xbox controllers return positive values when you pull to
        # the right by default.
        rot = (
            -self.rot_limiter.calculate(self.driver_controller.get_right_x())
            * Drivetrain.MAX_ANGULAR_VELOCITY
        )

        # 0.02 seconds is the robot's loop period
        self.mecanum.drive(x_velocity, y_velocity, rot, field_relative, 0.02)

    def get_autonomous_command(self) -> commands2.Command:
        return self.chooser.get_selected()

    def update_telemetry(self) -> None:
        telemetry.log("Drivetrain", self.mecanum)
