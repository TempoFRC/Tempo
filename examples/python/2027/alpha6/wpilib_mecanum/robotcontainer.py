#
# Copyright (c) FIRST and other WPILib contributors.
# Open Source Software; you can modify and/or share it under the terms of
# the WPILib BSD license file in the root directory of this project.
#

import wpilib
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
        self.driveForward = commands.autos.Autos.driveForward()

        # An auto routine that drives an 's' curve.
        self.examplePath = commands.autos.Autos.examplePath()

        # The driver's controller
        self.driverController = commands2.button.CommandNiDsPS4Controller(
            constants.kDriverControllerPort
        )

        # Slew rate limiters to make joystick inputs more gentle; 1/3 sec from 0 to 1.
        self.xVelocityLimiter = wpimath.SlewRateLimiter(3)
        self.yVelocityLimiter = wpimath.SlewRateLimiter(3)
        self.rotLimiter = wpimath.SlewRateLimiter(3)

        # Configure default commands
        # Set the default drive command to field-relative mecanum drive
        self.mecanum.setDefaultCommand(
            commands2.cmd.run(lambda: self.driveWithJoystick(True), self.mecanum)
        )

        # Chooser, with every Tempo auto and Drive forward selected
        self.chooser = TempoAutos.chooser(self.driveForward)

        # Put the chooser on the dashboard
        wpilib.SmartDashboard.putData("Autonomous", self.chooser)

    def driveWithJoystick(self, fieldRelative: bool) -> None:
        # Get the x velocity. We are inverting this because Xbox controllers return
        # negative values when we push forward.
        xVelocity = (
            -self.xVelocityLimiter.calculate(self.driverController.getLeftY())
            * Drivetrain.MAX_VELOCITY
        )

        # Get the y velocity or sideways/strafe velocity. We are inverting this because
        # we want a positive value when we pull to the left. Xbox controllers
        # return positive values when you pull to the right by default.
        yVelocity = (
            -self.yVelocityLimiter.calculate(self.driverController.getLeftX())
            * Drivetrain.MAX_VELOCITY
        )

        # Get the rate of angular rotation. We are inverting this because we want a
        # positive value when we pull to the left (remember, CCW is positive in
        # mathematics). Xbox controllers return positive values when you pull to
        # the right by default.
        rot = (
            -self.rotLimiter.calculate(self.driverController.getRightX())
            * Drivetrain.MAX_ANGULAR_VELOCITY
        )

        # 0.02 seconds is the robot's loop period
        self.mecanum.drive(xVelocity, yVelocity, rot, fieldRelative, 0.02)

    def getAutonomousCommand(self) -> commands2.Command:
        return self.chooser.getSelected()
