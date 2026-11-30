#
# Copyright (c) FIRST and other WPILib contributors.
# Open Source Software; you can modify and/or share it under the terms of
# the WPILib BSD license file in the root directory of this project.
#

import math

from wpilib import XboxController

from commands2 import InstantCommand, RunCommand
from commands2.button import JoystickButton

from tempo import Alliance, Composer

from subsystems.driveSubsystem import DriveSubsystem
import constants


class RobotContainer:
    """
    This class is where the bulk of the robot should be declared. Since Command-based is a
    "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
    periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
    subsystems, commands, and button mappings) should be declared here.
    """

    def __init__(self):
        # The robot's subsystems
        self.robotDrive = DriveSubsystem()

        # An example path on the blue side of the REBUILT field, in meters. It starts behind the
        # starting line facing the alliance wall and makes an 's' curve. Tempo resets odometry
        # to the start pose and mirrors the path on the red alliance.
        self.examplePath = (
            Composer.named("Example path")
            .start_at(3.5, 5.5, math.pi)
            .origin_alliance(Alliance.BLUE)
            .reset_odometry(True)
            .to(2.7, 5.1)
            .to(1.9, 5.9)
            .to(1.1, 5.5)
        )

        # The driver's controller.
        self.driverController = XboxController(constants.kDriverControllerPort)

        # Configure the button bindings
        self.configureButtons()

        # Configure default commands
        # Set the default drive command to split-stick arcade drive
        self.robotDrive.setDefaultCommand(
            # A split-stick arcade command, with forward/backward controlled by the left
            # hand, and turning controlled by the right.
            RunCommand(
                lambda: self.robotDrive.arcadeDrive(
                    -self.driverController.getLeftY(),
                    -self.driverController.getRightX(),
                ),
                self.robotDrive,
            )
        )

    def configureButtons(self):
        """
        Use this method to define your button->command mappings. Buttons can be created by
        instantiating a GenericHID or one of its subclasses (Joystick or XboxController),
        and then calling passing it to a JoystickButton.
        """

        # Drive at half speed when the right bumper is held
        (
            JoystickButton(self.driverController, XboxController.Button.kRightBumper)
            .onTrue(InstantCommand(lambda: self.robotDrive.setMaxOutput(0.5)))
            .onFalse(InstantCommand(lambda: self.robotDrive.setMaxOutput(1)))
        )

    def getAutonomousCommand(self):
        """Use this to pass the autonomous command to the main {@link Robot} class."""
        return self.examplePath.command()
