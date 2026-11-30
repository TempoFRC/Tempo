// minimal command-based Tempo and WPILib robot.
//
// Shows the whole Tempo wiring:
//   1. Build a tempo::TempoConfig (drivetrain, limits and outline).
//   2. Install the alliance source.
//   3. tempo::wpi::configure(...) with the drivetrain hooks and the config.
//   4. Author directly schedulable Composer and Setlist definitions.
//   5. List them on Tempo's chooser, which pre-plans the pick while disabled.
#pragma once

#include <memory>
#include <optional>
#include <vector>

#include <frc/TimedRobot.h>
#include <frc/XboxController.h>

#include "subsystems/Drivetrain.h"
#include <tempo/Tempo.h>
#include <tempo/wpi/Setlist.h>
#include <tempo/wpi/TempoAutos.h>

class Robot : public frc::TimedRobot {
 public:
  Robot();

  void RobotPeriodic() override;
  void AutonomousInit() override;
  void TeleopInit() override;

 private:
  Drivetrain m_drive;
  frc::XboxController m_controller{0};

  tempo::Composer m_hubRush;
  std::optional<tempo::Setlist> m_matchAuto;
  std::shared_ptr<tempo::wpi::AutoChooser> m_chooser;
  tempo::Auto* m_autoSelected = nullptr;
};
