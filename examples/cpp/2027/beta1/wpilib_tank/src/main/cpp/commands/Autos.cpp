// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include "commands/Autos.hpp"

#include <tempo/Composer.h>
#include <tempo/wpi/Setlist.h>

#include "commands/ExampleCommand.hpp"
#include "wpi/commands2/Commands.hpp"
#include "wpi/math/geometry/Pose2d.hpp"

wpi::cmd::CommandPtr autos::ExampleAuto(ExampleSubsystem* subsystem) {
  return wpi::cmd::Sequence(subsystem->ExampleMethodCommand(),
                            ExampleCommand(subsystem).ToPtr());
}

wpi::cmd::CommandPtr autos::ExamplePath() {
  return tempo::wpi::command(
      tempo::Composer::start_at(wpi::math::Pose2d{4.87_m, -1.97_m, 0_deg})
          .origin_alliance(tempo::Alliance::Blue)
          .reset_odometry(true)
          .to(wpi::math::Translation2d{6.07_m, -1.17_m})
          .to(wpi::math::Translation2d{6.07_m, 1.53_m}));
}
