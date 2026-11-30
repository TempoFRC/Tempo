#include "Robot.h"

#include <filesystem>
#include <utility>

#include <frc/Filesystem.h>
#include <frc/geometry/Pose2d.h>
#include <frc/geometry/Translation2d.h>
#include <frc/smartdashboard/SmartDashboard.h>
#include <frc2/command/CommandScheduler.h>
#include <frc2/command/Commands.h>

#include <tempo/Tempo.h>
#include <tempo/wpi/Setlist.h>
#include <tempo/wpi/TempoAutos.h>

namespace {

constexpr units::meters_per_second_t kMaxSpeed = 5_mps;
constexpr units::radians_per_second_t kMaxTurn = 8_rad_per_s;
constexpr double kDeadband = 0.1;

double Deadband(double v) {
  return std::abs(v) > kDeadband ? v : 0.0;
}

}  // namespace

Robot::Robot() {
  // Configure the drivetrain, its limits and outline, and discover the startup pack.
  const auto config =
      tempo::TempoConfig{}
          .with_module(tempo::SwerveModules::SDS::MK4i(tempo::SwerveModules::SdsMk4iGear::L2,
                                                       tempo::DcMotor::kraken_x60_foc(), 60.0))
          .with_limits(
              tempo::LimitsConfigs{}.max_velocity(5.0).max_acceleration(6.0).max_centripetal(7.0))
          .with_footprint(tempo::RobotFootprint::circle(0.46))
          .with_replanning(tempo::ReplanningConfigs{}.drift(0.25))
          .with_lag(0.0);

  tempo::wpi::configure(
      [this] { return m_drive.GetPose(); },
      [this](const frc::Pose2d& pose) { m_drive.ResetPose(pose); },
      // this simulated drivetrain measures no speeds.
      [] { return std::optional<frc::ChassisSpeeds>{}; },
      [this](const frc::ChassisSpeeds& speeds) { m_drive.RunVelocity(speeds); },
      config, {&m_drive});

  m_hubRush = tempo::Composer::start_at(frc::Pose2d{1.6_m, 6.5_m, 0_deg})
      .origin_alliance(tempo::Alliance::Blue)
      // the auto starts with the robot placed at the route's start.
      .reset_odometry(true)
      // sticky: every leg below inherits it until another speed() says otherwise.
      .speed(tempo::Speed::Full)
      .to(frc::Translation2d{3.3_m, 4.0_m})
      .to(frc::Translation2d{2.0_m, 5.5_m});

  auto intake = frc2::cmd::None();
  auto index = frc2::cmd::None();
  auto aim = frc2::cmd::None();
  auto settle = frc2::cmd::None();
  auto score = frc2::cmd::None();
  auto feed = frc2::cmd::None();
  auto match = tempo::Setlist::named("Hub Rush")
      .drive(m_hubRush)
      .parallel(std::move(intake), std::move(index))
      .race(std::move(aim), std::move(settle))
      .deadline(std::move(score), std::move(feed))
      .wait(units::second_t{0.1});
  m_matchAuto.emplace(std::move(match));

  // the named Setlist registered itself; the chooser is WPILib's own, listing
  // every registered auto, and Tempo pre-plans its pick while disabled.
  m_chooser = tempo::wpi::TempoAutos::chooser(*m_matchAuto);
  frc::SmartDashboard::PutData("Auto", m_chooser.get());

  // teleop default command
  m_drive.SetDefaultCommand(m_drive.Run([this] {
    m_drive.DriveFieldRelative(-Deadband(m_controller.GetLeftY()) * kMaxSpeed,
                               -Deadband(m_controller.GetLeftX()) * kMaxSpeed,
                               -Deadband(m_controller.GetRightX()) * kMaxTurn);
  }));
}

void Robot::RobotPeriodic() {
  frc2::CommandScheduler::GetInstance().Run();
}

void Robot::AutonomousInit() {
  m_autoSelected = m_chooser->GetSelected();
  if (m_autoSelected == nullptr) {
    // the route is an auto of its own and schedules without a Setlist.
    m_autoSelected = &m_hubRush;
  }
  m_autoSelected->schedule();
}

void Robot::TeleopInit() {
  if (m_autoSelected != nullptr) {
    m_autoSelected->cancel();
  }
}
