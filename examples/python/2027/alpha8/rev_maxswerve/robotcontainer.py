#
# Copyright (c) FIRST and other WPILib contributors.
# Open Source Software; you can modify and/or share it under the terms of
# the WPILib BSD license file in the root directory of this project.
#

import commands2
import commands2.button
import wpilib
import wpimath
from tempo import Alliance, Composer
from wpimath import Pose2d, Rotation2d, Translation2d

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
        self.robot_drive = DriveSubsystem()

        # The driver's controller
        self.driver_controller = wpilib.XboxController(
            OIConstants.DRIVER_CONTROLLER_PORT
        )

        # Configure the button bindings
        self.configure_button_bindings()

        # Configure default commands
        self.robot_drive.set_default_command(
            # The left stick controls translation of the robot.
            # Turning is controlled by the X axis of the right stick.
            commands2.RunCommand(
                lambda: self.robot_drive.drive(
                    -wpimath.apply_deadband(
                        self.driver_controller.get_left_y(), OIConstants.DRIVE_DEADBAND
                    ),
                    -wpimath.apply_deadband(
                        self.driver_controller.get_left_x(), OIConstants.DRIVE_DEADBAND
                    ),
                    -wpimath.apply_deadband(
                        self.driver_controller.get_right_x(), OIConstants.DRIVE_DEADBAND
                    ),
                    True,
                ),
                self.robot_drive,
            )
        )

    def configure_button_bindings(self) -> None:
        """
        Use this method to define your button->command mappings. Buttons can be
        created by instantiating a :class:`wpilib.GenericHID` or one of its
        subclasses (:class:`wpilib.Joystick` or :class:`wpilib.XboxController`),
        and then passing it to a :class:`commands2.button.JoystickButton`.
        """
        driver_hid = self.driver_controller.get_hid()

        commands2.button.JoystickButton(
            driver_hid, wpilib.XboxController.Button.RIGHT_BUMPER.value
        ).while_true(commands2.RunCommand(self.robot_drive.set_x, self.robot_drive))

        commands2.button.JoystickButton(
            driver_hid, wpilib.XboxController.Button.MENU.value
        ).on_true(
            commands2.InstantCommand(self.robot_drive.zero_heading, self.robot_drive)
        )

    def get_autonomous_command(self) -> commands2.Command:
        """Use this to pass the autonomous command to the main :class:`.Robot` class.

        :returns: the command to run in autonomous
        """
        # An example path on the REBUILT field, written for the blue alliance and
        # mirrored on red. All units in meters.
        example_path = (
            Composer.named("Example path")
            # Start against the starting line facing the +X direction
            .start_at(Pose2d(3.5, 2.0, Rotation2d(0)))
            .origin_alliance(Alliance.BLUE)
            # Reset odometry to the starting pose of the path
            .reset_odometry(True)
            # Pass through these two interior waypoints, making an 's' curve path
            .to(Translation2d(2.75, 2.75))
            .to(Translation2d(2.0, 1.25))
            # End 2.25 meters behind where we started, facing forward
            .to(Pose2d(1.25, 2.0, Rotation2d(0)))
        )

        return example_path.command()
