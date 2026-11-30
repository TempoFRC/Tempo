// a command-based robot wired the way the docs teach: the drivetrain builds a
// TempoConfig from its parts, hands it to tempo::wpi::configure(...) and
// keeps Tempo's default Driver Station alliance source; the robot lists every
// registered auto on Tempo's chooser and runs the pick in autonomous. Each
// test authors its own autos into it.
#pragma once

#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <frc/Joystick.h>
#include <frc/TimedRobot.h>
#include <frc/geometry/Pose2d.h>
#include <frc/geometry/Twist2d.h>
#include <frc/kinematics/ChassisSpeeds.h>
#include <frc/smartdashboard/SmartDashboard.h>
#include <frc2/command/CommandPtr.h>
#include <frc2/command/CommandScheduler.h>
#include <frc2/command/Commands.h>
#include <frc2/command/SubsystemBase.h>
#include <networktables/NetworkTableInstance.h>

#include <tempo/Setlist.h>
#include <tempo/SwerveModules.h>
#include <tempo/Tempo.h>
#include <tempo/TempoConfig.h>
#include <tempo/wpi/Setlist.h>
#include <tempo/wpi/TempoAutos.h>

#include "RobotSim.h"

namespace tempo_sim {

/// an ideal drivetrain: each loop it moves by the robot-relative speeds it was
/// last told. A differential one cannot move sideways, so it drops vy and
/// remembers the largest it was asked for.
class SimDrive final : public frc2::SubsystemBase {
 public:
  explicit SimDrive(bool differential) : differential_(differential) {}

  void Periodic() override {
    if (!moves_on_command) advance();
  }

  frc::Pose2d GetPose() const { return pose_; }
  void ResetPose(const frc::Pose2d& pose) { pose_ = pose; }
  void RunVelocity(const frc::ChassisSpeeds& speeds) {
    speeds_ = speeds;
    ++commanded;
    largest_sideways_mps = std::max(largest_sideways_mps, std::abs(speeds.vy.value()));
    if (moves_on_command) advance();
  }
  frc::ChassisSpeeds GetRobotRelativeSpeeds() const { return speeds_; }

  bool differential() const { return differential_; }

  /// move by each command as it arrives, for a robot whose loop never runs
  /// the command scheduler and so never runs Periodic.
  bool moves_on_command = false;
  int commanded = 0;
  double largest_sideways_mps = 0.0;

 private:
  void advance() {
    const double vy = differential_ ? 0.0 : speeds_.vy.value();
    frc::Twist2d twist{speeds_.vx * kLoop, units::meters_per_second_t{vy} * kLoop,
                       speeds_.omega * kLoop};
    pose_ = pose_.Exp(twist);
  }

  bool differential_;
  frc::Pose2d pose_;
  frc::ChassisSpeeds speeds_;
};

/// a mechanism subsystem for hooks to require.
class Mechanism final : public frc2::SubsystemBase {
 public:
  Mechanism() = default;
};

struct SimRobotOptions {
  bool differential = false;
  /// plan on Tempo's helper threads, as a robot does, whatever
  /// TEMPO_PLANNING_MODE says.
  bool background_planning = false;
  /// a game pack named in code, as a part of the swerve config.
  std::optional<tempo::GamePacks::Id> game_pack;
};

class SimRobot final : public frc::TimedRobot {
 public:
  using Author = std::function<void(SimRobot&)>;

  explicit SimRobot(Author author, SimRobotOptions options = {})
      : drive(options.differential) {
    // the docs' drivetrain configuration: robot-setup.mdx for swerve,
    // differential-drive.mdx for tank.
    auto config = tempo::TempoConfig{}
                      .with_frame(0.71, 0.71)
                      .with_bumpers(tempo::BumperConfigs{}.thickness(0.09));
    if (options.differential) {
      const auto side = tempo::TankSideConfigs{}
                            .motor(tempo::DcMotor::kraken_x60_foc())
                            .ratio(8.45)
                            .motor_count(2)
                            .wheel_radius(0.0762)
                            .stator_current_limit(60.0);
      config.with_tank(tempo::TankConfigs{}.left(side).right(side).top_speed(5.2).track_width(0.6))
          .with_mass(54.0);
      if (options.background_planning) config.with_planning(background());
    } else {
      config
          .with_module(tempo::SwerveModules::SDS::MK4i(tempo::SwerveModules::SdsMk4iGear::L2,
                                                       tempo::DcMotor::kraken_x60_foc(), 60.0))
          .with_mass(55.0)
          .with_module_offsets({{0.3, 0.3}, {0.3, -0.3}, {-0.3, 0.3}, {-0.3, -0.3}});
      if (options.game_pack) {
        config.with_game_pack(*options.game_pack);
      } else if (options.background_planning) {
        config.with_planning(background());
      }
    }
    // wpilib-wiring.mdx.
    tempo::wpi::configure(
        [this] { return drive.GetPose(); },
        [this](const frc::Pose2d& pose) { drive.ResetPose(pose); },
        [this] { return drive.GetRobotRelativeSpeeds(); },
        [this](const frc::ChassisSpeeds& speeds) { drive.RunVelocity(speeds); },
        config, frc2::Requirements{&drive});

    // the drivetrain holds still by default; the mechanism idles by default.
    drive.SetDefaultCommand(drive.Run([this] { drive.RunVelocity(frc::ChassisSpeeds{}); }));
    mechanism.SetDefaultCommand(mechanism.Run([this] { ++mechanism_idle_loops; }));

    if (author) author(*this);

    // auto-chooser.mdx and first-auto.mdx.
    autos = tempo::wpi::TempoAutos::chooser();
    frc::SmartDashboard::PutData("Auto", autos.get());
  }

  void RobotPeriodic() override { frc2::CommandScheduler::GetInstance().Run(); }

  void DisabledInit() override { ++disabled_inits; }

  void AutonomousInit() override {
    selected = autos->GetSelected();
    if (selected) selected->schedule();
  }

  void TeleopInit() override {
    if (selected) selected->cancel();
  }

  /// keep a route alive as long as the robot.
  tempo::Composer& keep(tempo::Composer&& route) {
    routes.push_back(std::make_unique<tempo::Composer>(std::move(route)));
    return *routes.back();
  }
  /// keep a Setlist alive as long as the robot.
  tempo::Setlist& keep(tempo::Setlist&& setlist) {
    setlists.push_back(std::make_unique<tempo::Setlist>(std::move(setlist)));
    return *setlists.back();
  }
  /// keep a command alive as long as the robot; hooks borrow its pointer.
  frc2::Command* keep(frc2::CommandPtr&& command) {
    commands.push_back(std::move(command));
    return commands.back().get();
  }

  static tempo::PlanningConfigs background() {
    return tempo::PlanningConfigs{}.in_background(true);
  }

  SimDrive drive;
  Mechanism mechanism;
  frc::Joystick driver{0};
  int mechanism_idle_loops = 0;
  int disabled_inits = 0;

  std::vector<std::unique_ptr<tempo::Composer>> routes;
  std::vector<std::unique_ptr<tempo::Setlist>> setlists;
  std::vector<frc2::CommandPtr> commands;
  std::shared_ptr<tempo::wpi::AutoChooser> autos;
  tempo::Auto* selected = nullptr;
};

/// whether an auto `schedule()` started is still scheduled. `Auto::is_finished`
/// answers for `start()` runs only.
inline bool scheduled(const tempo::Auto* routine) {
  if (const auto* setlist = dynamic_cast<const tempo::Setlist*>(routine)) {
    return setlist->is_scheduled();
  }
  if (const auto* route = dynamic_cast<const tempo::Composer*>(routine)) {
    return route->is_scheduled();
  }
  return false;
}

/// pick an auto on the dashboard's "Auto" chooser, as a driver does.
inline void pick_auto(const std::string& name) {
  nt::NetworkTableInstance::GetDefault()
      .GetTable("SmartDashboard")
      ->GetSubTable("Auto")
      ->GetEntry("selected")
      .SetString(name);
}

}  // namespace tempo_sim
