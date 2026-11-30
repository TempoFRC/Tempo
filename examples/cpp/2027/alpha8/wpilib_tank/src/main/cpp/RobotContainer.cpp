// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include "RobotContainer.hpp"

#include "commands/Autos.hpp"
#include "commands/ExampleCommand.hpp"
#include "wpi/commands2/button/Trigger.hpp"

RobotContainer::RobotContainer() {
  // Initialize all of your commands and subsystems here

  // Configure the button bindings
  ConfigureBindings();

  drive.SetDefaultCommand(drive.Run([this] { DriveWithJoystick(); }));
}

void RobotContainer::ConfigureBindings() {
  // Configure your trigger bindings here

  // Schedule `ExampleCommand` when `exampleCondition` changes to `true`
  wpi::cmd::Trigger([this] {
    return subsystem.ExampleCondition();
  }).OnTrue(ExampleCommand(&subsystem).ToPtr());

  // Schedule `ExampleMethodCommand` when the Gamepad's Face Right button is
  // pressed, cancelling on release.
  driverController.FaceRight().WhileTrue(subsystem.ExampleMethodCommand());
}

wpi::cmd::CommandPtr RobotContainer::GetAutonomousCommand() {
  // Tempo drives the example path in autonomous
  return autos::ExamplePath();
}

void RobotContainer::DriveWithJoystick() {
  // Get the x velocity. We are inverting this because gamepads return
  // negative values when we push forward.
  const auto xVelocity =
      -velocityLimiter.Calculate(driverController.GetLeftY()) *
      Drivetrain::MAX_VELOCITY;

  // Get the rate of angular rotation. We are inverting this because we want a
  // positive value when we pull to the left (remember, CCW is positive in
  // mathematics). Gamepads return positive values when you pull to
  // the right by default.
  const auto rot = -rotLimiter.Calculate(driverController.GetRightX()) *
                   Drivetrain::MAX_ANGULAR_VELOCITY;

  drive.Drive(xVelocity, rot);
}
