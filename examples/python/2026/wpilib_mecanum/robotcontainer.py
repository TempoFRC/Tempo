#
# Copyright (c) FIRST and other WPILib contributors.
# Open Source Software; you can modify and/or share it under the terms of
# the WPILib BSD license file in the root directory of this project.
#

import math

import commands2
from commands2.button import JoystickButton
from wpilib import XboxController

from tempo import Alliance, Composer

from constants import OIConstants
from subsystems.drivesubsystem import DriveSubsystem


class RobotContainer:
    """
    This class is where the bulk of the robot should be declared. Since Command-based is a
    "declarative" paradigm, very little robot logic should actually be handled in the :class:`.Robot`
    periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
    subsystems, commands, and button mappings) should be declared here.
    """

    def __init__(self) -> None:
        """The container for the robot. Contains subsystems, OI devices, and commands."""
        # The robot's subsystems
        self.robotDrive = DriveSubsystem()

        # The driver's controller
        self.driverController = XboxController(OIConstants.kDriverControllerPort)

        # An example path on the blue side of the REBUILT field, in meters. It starts behind the
        # starting line facing the alliance wall and makes an 's' curve. Tempo resets odometry
        # to the start pose and mirrors the path on the red alliance.
        self.examplePath = (
            Composer.named("Example path")
            .start_at(3.5, 5.5, math.pi)
            .origin_alliance(Alliance.BLUE)
            .reset_odometry(True)
            .to(2.7, 5.1, math.pi)
            .to(1.9, 5.9, math.pi)
            .to(1.1, 5.5, math.pi)
        )

        # Configure the button bindings
        self.configureButtonBindings()

        # Configure default commands
        # Set the default drive command to split-stick arcade drive
        self.robotDrive.setDefaultCommand(
            # A split-stick arcade command, with forward/backward controlled by the left
            # hand, and turning controlled by the right.
            commands2.RunCommand(
                lambda: self.robotDrive.drive(
                    -self.driverController.getLeftY(),
                    -self.driverController.getRightX(),
                    -self.driverController.getLeftX(),
                    False,
                ),
                self.robotDrive,
            )
        )

    def configureButtonBindings(self) -> None:
        """
        Use this method to define your button->command mappings. Buttons can be created by
        instantiating a :GenericHID or one of its subclasses (Joystick or XboxController),
        and then passing it to a JoystickButton.
        """
        # Drive at half speed when the right bumper is held
        JoystickButton(self.driverController, XboxController.Button.kRightBumper).onTrue(
            commands2.InstantCommand(lambda: self.robotDrive.setMaxOutput(0.5))
        ).onFalse(commands2.InstantCommand(lambda: self.robotDrive.setMaxOutput(1)))

    def getAutonomousCommand(self) -> commands2.Command:
        """
        Use this to pass the autonomous command to the main :class:`.Robot` class.

        :returns: the command to run in autonomous
        """
        return self.examplePath.command()
