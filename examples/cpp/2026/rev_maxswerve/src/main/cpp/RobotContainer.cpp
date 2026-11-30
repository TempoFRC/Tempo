// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include "RobotContainer.h"

#include <frc/geometry/Pose2d.h>
#include <frc/geometry/Translation2d.h>
#include <frc/shuffleboard/Shuffleboard.h>
#include <frc2/command/InstantCommand.h>
#include <frc2/command/button/JoystickButton.h>
#include <tempo/Composer.h>
#include <tempo/wpi/Setlist.h>
#include <units/angle.h>
#include <units/velocity.h>

#include <utility>

#include "Constants.h"
#include "subsystems/DriveSubsystem.h"

using namespace DriveConstants;

RobotContainer::RobotContainer() {
  // Initialize all of your commands and subsystems here

  // Configure the button bindings
  ConfigureButtonBindings();

  // Set up default drive command
  // The left stick controls translation of the robot.
  // Turning is controlled by the X axis of the right stick.
  m_drive.SetDefaultCommand(frc2::RunCommand(
      [this] {
        m_drive.Drive(
            -units::meters_per_second_t{frc::ApplyDeadband(
                m_driverController.GetLeftY(), OIConstants::kDriveDeadband)},
            -units::meters_per_second_t{frc::ApplyDeadband(
                m_driverController.GetLeftX(), OIConstants::kDriveDeadband)},
            -units::radians_per_second_t{frc::ApplyDeadband(
                m_driverController.GetRightX(), OIConstants::kDriveDeadband)},
            true);
      },
      {&m_drive}));
}

void RobotContainer::ConfigureButtonBindings() {
  frc2::JoystickButton(&m_driverController,
                       frc::XboxController::Button::kRightBumper)
      .WhileTrue(new frc2::RunCommand([this] { m_drive.SetX(); }, {&m_drive}));
}

frc2::Command* RobotContainer::GetAutonomousCommand() {
  // An example path on the REBUILT field, written for the blue alliance and
  // mirrored on red.  All units in meters.
  m_autonomousCommand = tempo::wpi::command(
      tempo::Composer::named("Example path")
          // Start against the starting line facing the +X direction
          .start_at(frc::Pose2d{3.5_m, 2_m, 0_deg})
          .origin_alliance(tempo::Alliance::Blue)
          // Reset odometry to the starting pose of the path
          .reset_odometry(true)
          // Pass through these two interior waypoints, making an 's' curve path
          .to(frc::Translation2d{2.75_m, 2.75_m})
          .to(frc::Translation2d{2_m, 1.25_m})
          // End 2.25 meters behind where we started, facing forward
          .to(frc::Pose2d{1.25_m, 2_m, 0_deg}));

  return m_autonomousCommand->get();
}
