// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include "commands/Autos.h"

#include <frc/geometry/Pose2d.h>
#include <frc2/command/Commands.h>
#include <tempo/Composer.h>
#include <tempo/wpi/Setlist.h>

#include "commands/ExampleCommand.h"

frc2::CommandPtr autos::ExampleAuto(ExampleSubsystem* subsystem) {
  return frc2::cmd::Sequence(subsystem->ExampleMethodCommand(),
                             ExampleCommand(subsystem).ToPtr());
}

frc2::CommandPtr autos::ExamplePath() {
  return tempo::wpi::command(
      tempo::Composer::start_at(frc::Pose2d{3.4_m, 6.0_m, 180_deg})
          .origin_alliance(tempo::Alliance::Blue)
          .reset_odometry(true)
          .to(frc::Translation2d{2.2_m, 5.2_m})
          .to(frc::Translation2d{2.2_m, 2.5_m}));
}
