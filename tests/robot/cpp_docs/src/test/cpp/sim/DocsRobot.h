// the robot the docs' C++ snippets are written inside: the subsystems,
// commands and field poses they name, wired the way the docs wire a robot. A
// snippet test derives from it and pastes the snippet into `Author()`, which
// runs from RobotInit with Tempo configured, then hands the route or auto it
// built to `run(...)` for autonomous to schedule.
#pragma once

#include <filesystem>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <frc/TimedRobot.h>
#include <frc/geometry/Pose2d.h>
#include <frc/geometry/Translation2d.h>
#include <frc/util/Color.h>
#include <frc2/command/CommandPtr.h>
#include <frc2/command/CommandScheduler.h>
#include <frc2/command/Commands.h>
#include <frc2/command/SubsystemBase.h>
#include <frc2/command/button/CommandXboxController.h>
#include <units/angle.h>
#include <units/length.h>

#include <tempo/GamePack.h>
#include <tempo/Setlist.h>
#include <tempo/SwerveModules.h>
#include <tempo/Tempo.h>
#include <tempo/TempoConfig.h>
#include <tempo/wpi/Setlist.h>

#include "RobotSim.h"
#include "SimRobot.h"

namespace tempo_docs {

using namespace units::literals;

/// the checkout this test was built from, located from this header's path.
inline std::filesystem::path repo_root() {
  return std::filesystem::path(__FILE__).parent_path() / "../../../../../../..";
}

/// the REEFSCAPE 2025 pack the guides use, from the website's
/// examples, read at run time from the checkout.
inline std::string teaching_pack_path() {
  return (repo_root() / "website/public/examples/reefscape-2025.toml").string();
}

enum class Goal { L4, Stow, Net, Deploy };

/// a command that holds its subsystem for `seconds`, under `name`.
inline frc2::CommandPtr timed(frc2::Subsystem* subsystem, const char* name, double seconds) {
  return frc2::cmd::Run([] {}, {subsystem}).WithTimeout(units::second_t{seconds}).WithName(name);
}

class Superstructure final : public frc2::SubsystemBase {
 public:
  void SetGoal(Goal goal) {
    goal_ = goal;
    ++goals_set;
  }
  bool IsShooting() const { return goal_ == Goal::Net; }
  frc2::CommandPtr ScoreL4() { return timed(this, "ScoreL4", 0.2); }
  frc2::CommandPtr Stow() { return timed(this, "Stow", 0.1); }
  frc2::CommandPtr PrepareL4() { return timed(this, "PrepareL4", 0.1); }
  frc2::CommandPtr Intake() { return timed(this, "Intake", 0.1); }
  frc2::CommandPtr Recover() { return timed(this, "Recover", 0.1); }
  Goal goal() const { return goal_; }
  int goals_set = 0;

 private:
  Goal goal_ = Goal::Stow;
};

class Intake final : public frc2::SubsystemBase {
 public:
  bool HasPiece() const { return has_piece_; }
  /// holds a piece from the start, as a robot that starts the auto preloaded.
  void Preload() { has_piece_ = true; }
  void SetGoal(Goal goal) { goal_ = goal; }
  /// picks up a piece the first loop it runs.
  frc2::CommandPtr IntakeCommand() {
    return RunOnce([this] { has_piece_ = true; }).WithName("IntakeCommand");
  }
  Goal goal() const { return goal_; }

 private:
  bool has_piece_ = false;
  Goal goal_ = Goal::Stow;
};

class Leds final : public frc2::SubsystemBase {
 public:
  /// named Solid, with Red or Green for those colors.
  frc2::CommandPtr SolidCommand(frc::Color color) {
    const char* name = color == frc::Color::kGreen ? "SolidGreen"
                       : color == frc::Color::kRed ? "SolidRed"
                                                   : "Solid";
    return Run([] {}).WithName(name);
  }
};

/// the field poses the guides name, on the REEFSCAPE 2025 pack.
struct Poses {
  const frc::Pose2d START_CENTER{7.58_m, 4.03_m, 180_deg};
  const frc::Pose2d START_LEFT{7.58_m, 5.85_m, 180_deg};
  const frc::Pose2d REEF_G{5.77_m, 4.03_m, 180_deg};
  const frc::Pose2d REEF_IR{5.13_m, 5.14_m, -120_deg};
  const frc::Pose2d REEF_KR{3.85_m, 5.14_m, -60_deg};
  const frc::Pose2d STATION_LEFT{1.13_m, 7.00_m, 126_deg};
  const frc::Pose2d NET_SHOT{7.60_m, 6.20_m, 0_deg};
  const frc::Pose2d BRANCH_G{5.77_m, 3.86_m, 180_deg};
  const frc::Pose2d CORAL_STATION{1.13_m, 7.00_m, 126_deg};
};

struct DocsOptions {
  /// plan on the REEFSCAPE 2025 pack; otherwise the bundled REBUILT 2026.
  bool teaching_pack = true;
  /// bind the drivetrain as a subsystem; otherwise with no requirements, as a
  /// robot without the command scheduler does.
  bool command_based = true;
};

/// the robot every snippet is written inside.
class DocsRobot : public frc::TimedRobot, public Poses {
 public:
  explicit DocsRobot(DocsOptions options = {}) {
    // robot-setup.mdx: the swerve the guides configure.
    auto config =
        tempo::TempoConfig{}
            .with_module(tempo::SwerveModules::SDS::MK4i(tempo::SwerveModules::SdsMk4iGear::L2,
                                                         tempo::DcMotor::kraken_x60_foc(), 60.0))
            .with_mass(55.0)
            .with_module_offsets({{0.3, 0.3}, {0.3, -0.3}, {-0.3, 0.3}, {-0.3, -0.3}})
            .with_frame(0.71, 0.71)
            .with_bumpers(tempo::BumperConfigs{}.thickness(0.09));
    if (options.teaching_pack) {
      tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::load(teaching_pack_path()));
    }
    // wpilib-wiring.mdx, with or without the scheduler. The drivetrain reports
    // no measured speeds, so every route starts from rest.
    frc2::Requirements requirements;
    if (options.command_based) {
      requirements = frc2::Requirements{&drive};
      drive.SetDefaultCommand(drive.Run([this] { drive.RunVelocity(frc::ChassisSpeeds{}); }));
    } else {
      drive.moves_on_command = true;
    }
    tempo::wpi::configure(
        [this] { return drive.GetPose(); },
        [this](const frc::Pose2d& pose) { drive.ResetPose(pose); },
        [] { return std::optional<frc::ChassisSpeeds>{}; },
        [this](const frc::ChassisSpeeds& speeds) { drive.RunVelocity(speeds); },
        config, std::move(requirements));
  }

  /// the snippet under test.
  virtual void Author() = 0;

  void RobotInit() override { Author(); }
  void RobotPeriodic() override { frc2::CommandScheduler::GetInstance().Run(); }
  void AutonomousInit() override {
    if (auto_ != nullptr) auto_->schedule();
  }
  void TeleopInit() override {
    if (auto_ != nullptr) auto_->cancel();
  }

  /// the auto autonomous schedules; a route it keeps alive here.
  void run(tempo::Composer&& route) {
    routes_.push_back(std::make_unique<tempo::Composer>(std::move(route)));
    auto_ = routes_.back().get();
  }
  void run(tempo::Setlist&& setlist) {
    setlists_.push_back(std::make_unique<tempo::Setlist>(std::move(setlist)));
    auto_ = setlists_.back().get();
  }
  /// keep a route alive without scheduling it.
  tempo::Composer& keep(tempo::Composer&& route) {
    routes_.push_back(std::make_unique<tempo::Composer>(std::move(route)));
    return *routes_.back();
  }

  tempo::Auto* scheduled_auto() const { return auto_; }

  tempo_sim::SimDrive drive{false};
  Superstructure superstructure;
  Intake intake;
  Leds leds;
  frc2::CommandXboxController driver{0};

  // the stored commands the snippets' hooks borrow.
  frc2::CommandPtr prepare_ = superstructure.PrepareL4();
  frc2::CommandPtr prepare_l4_ = superstructure.PrepareL4();
  frc2::CommandPtr score_ = superstructure.ScoreL4();
  frc2::CommandPtr score_l4_ = superstructure.ScoreL4();
  frc2::CommandPtr stow_ = superstructure.Stow();
  frc2::CommandPtr stow_again_ = superstructure.Stow();
  frc2::CommandPtr recover_ = superstructure.Recover();
  frc2::CommandPtr release_ = superstructure.ScoreL4();
  frc2::CommandPtr intakeCommand_ = intake.IntakeCommand();
  frc2::CommandPtr deploy_ = intake.IntakeCommand();
  frc2::CommandPtr red_ = leds.SolidCommand(frc::Color::kRed);
  frc2::CommandPtr green_ = leds.SolidCommand(frc::Color::kGreen);
  /// an align that takes the drivetrain for 0.3 s and counts its loops.
  frc2::CommandPtr align_ =
      frc2::cmd::Run([this] { ++align_loops; }, {&drive}).WithTimeout(0.3_s).WithName("Align");
  int align_loops = 0;

 protected:
  std::vector<std::unique_ptr<tempo::Composer>> routes_;
  std::vector<std::unique_ptr<tempo::Setlist>> setlists_;
  tempo::Auto* auto_ = nullptr;
};

}  // namespace tempo_docs
