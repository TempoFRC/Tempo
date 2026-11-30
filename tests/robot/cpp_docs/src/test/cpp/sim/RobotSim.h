// whole-robot simulation harness: a real TimedRobot runs its own
// StartCompetition loop on a thread against the WPILib HAL simulation, with
// the robot clock paused and stepped one 20 ms loop at a time. The Driver
// Station is driven through DriverStationSim, as the sim GUI or a real Driver
// Station would drive it, and the robot reads it through its ordinary loop.
#pragma once

#include <cmath>
#include <filesystem>
#include <functional>
#include <memory>
#include <numbers>
#include <optional>
#include <random>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <frc/geometry/Pose2d.h>
#include <frc/simulation/DriverStationSim.h>
#include <frc/simulation/SimHooks.h>
#include <frc/event/EventLoop.h>
#include <frc2/command/CommandScheduler.h>
#include <hal/DriverStationTypes.h>
#include <networktables/NetworkTableInstance.h>
#include <units/time.h>

#include <tempo/Tempo.h>
#include <tempo/TempoAutos.h>
#include <tempo/wpi/Setlist.h>
#include <tempo/wpi/TempoLogging.h>

namespace tempo_sim {

inline constexpr units::second_t kLoop{0.02};

/// the Driver Station as an operator drives it.
struct DriverStation {
  static void station(HAL_AllianceStationID station) {
    frc::sim::DriverStationSim::SetAllianceStationId(station);
    frc::sim::DriverStationSim::NotifyNewData();
  }
  static void disable() {
    frc::sim::DriverStationSim::SetEnabled(false);
    frc::sim::DriverStationSim::SetAutonomous(false);
    frc::sim::DriverStationSim::SetTest(false);
    frc::sim::DriverStationSim::NotifyNewData();
  }
  static void autonomous() {
    frc::sim::DriverStationSim::SetAutonomous(true);
    frc::sim::DriverStationSim::SetTest(false);
    frc::sim::DriverStationSim::SetEnabled(true);
    frc::sim::DriverStationSim::NotifyNewData();
  }
  static void teleop() {
    frc::sim::DriverStationSim::SetAutonomous(false);
    frc::sim::DriverStationSim::SetTest(false);
    frc::sim::DriverStationSim::SetEnabled(true);
    frc::sim::DriverStationSim::NotifyNewData();
  }
  static void match_time(double seconds) {
    frc::sim::DriverStationSim::SetMatchTime(seconds);
    frc::sim::DriverStationSim::NotifyNewData();
  }
};

/// whether a station is on the red alliance.
inline bool is_red(HAL_AllianceStationID station) {
  return station == HAL_AllianceStationID_kRed1 || station == HAL_AllianceStationID_kRed2 ||
         station == HAL_AllianceStationID_kRed3;
}

inline std::string station_name(HAL_AllianceStationID station) {
  switch (station) {
    case HAL_AllianceStationID_kRed1: return "Red1";
    case HAL_AllianceStationID_kRed2: return "Red2";
    case HAL_AllianceStationID_kRed3: return "Red3";
    case HAL_AllianceStationID_kBlue1: return "Blue1";
    case HAL_AllianceStationID_kBlue2: return "Blue2";
    case HAL_AllianceStationID_kBlue3: return "Blue3";
    default: return "Unknown";
  }
}

/// the bundled 2026 field is rotationally symmetric: red sees each blue pose
/// turned 180 degrees about the field center.
inline constexpr double kFieldLengthM = 16.541;
inline constexpr double kFieldWidthM = 8.0693;

inline frc::Pose2d flip(const frc::Pose2d& blue) {
  return frc::Pose2d{units::meter_t{kFieldLengthM} - blue.X(),
                     units::meter_t{kFieldWidthM} - blue.Y(),
                     blue.Rotation() + frc::Rotation2d{units::radian_t{std::numbers::pi}}};
}

inline frc::Translation2d flip(const frc::Translation2d& blue) {
  return frc::Translation2d{units::meter_t{kFieldLengthM} - blue.X(),
                            units::meter_t{kFieldWidthM} - blue.Y()};
}

inline double distance(const frc::Pose2d& a, const frc::Pose2d& b) {
  return a.Translation().Distance(b.Translation()).value();
}

inline double distance(const frc::Pose2d& a, const frc::Translation2d& b) {
  return a.Translation().Distance(b).value();
}

/// the heading difference in radians, in [0, pi].
inline double heading_error(const frc::Rotation2d& a, const frc::Rotation2d& b) {
  return std::abs((a - b).Radians().value());
}

/// whether this platform lets a test count the process's threads.
#ifdef __linux__
inline constexpr bool kCountsThreads = true;
#else
inline constexpr bool kCountsThreads = false;
#endif

/// the number of threads this process runs, read from /proc on Linux; zero
/// where kCountsThreads is false.
inline std::size_t thread_count() {
  std::size_t count = 0;
#ifdef __linux__
  for (const auto& entry : std::filesystem::directory_iterator("/proc/self/task")) {
    (void)entry;
    ++count;
  }
#endif
  return count;
}

/// a name no other run of this binary uses at the same time, for a scratch
/// directory.
inline std::string unique_name(const std::string& prefix) {
  std::random_device random;
  return prefix + std::to_string(random()) + "-" + std::to_string(random());
}

/// clears the process-wide state a robot leaves behind: the scheduler's
/// commands and subsystems, Tempo's configuration, autos and logging, and the
/// simulated Driver Station.
inline void reset_process_state() {
  auto& scheduler = frc2::CommandScheduler::GetInstance();
  scheduler.CancelAll();
  scheduler.Run();
  tempo::wpi::Setlist::reset_for_testing();
  scheduler.Run();
  tempo::TempoLogging::off();
  tempo::TempoAutos::reset_for_testing();
  tempo::Tempo::reset_for_testing();
  scheduler.GetDefaultButtonLoop()->Clear();
  // a dashboard's pick outlives the chooser it was made on.
  nt::NetworkTableInstance::GetDefault()
      .GetTable("SmartDashboard")
      ->GetSubTable("Auto")
      ->GetEntry("selected")
      .Unpublish();
  frc::sim::DriverStationSim::ResetData();
  frc::sim::DriverStationSim::SetDsAttached(true);
  frc::sim::DriverStationSim::SetAllianceStationId(HAL_AllianceStationID_kUnknown);
  frc::sim::DriverStationSim::NotifyNewData();
}

/// a robot program of type R, constructed and run as `frc::StartRobot<R>()`
/// runs it, with the clock stepped by the test.
template <class R>
class RobotSim {
 public:
  template <class... Args>
  explicit RobotSim(Args&&... args) {
    frc::sim::PauseTiming();
    robot_ = std::make_unique<R>(std::forward<Args>(args)...);
    thread_ = std::thread([this] { robot_->StartCompetition(); });
    // returns once the robot's loop waits on its notifier.
    frc::sim::StepTiming(units::second_t{0});
  }

  ~RobotSim() {
    robot_->EndCompetition();
    thread_.join();
    auto& scheduler = frc2::CommandScheduler::GetInstance();
    scheduler.CancelAll();
    scheduler.Run();
    robot_.reset();
    frc::sim::ResumeTiming();
  }

  RobotSim(const RobotSim&) = delete;
  RobotSim& operator=(const RobotSim&) = delete;

  R& robot() { return *robot_; }

  /// run `n` robot loops.
  void loops(int n) {
    for (int i = 0; i < n; ++i) frc::sim::StepTiming(kLoop);
  }

  /// run robot loops for `seconds` of robot time.
  void seconds(double seconds) { loops(static_cast<int>(std::lround(seconds / kLoop.value()))); }

  /// run robot loops until `done` holds, at most `timeout_s` of robot time;
  /// returns whether it held.
  bool until(const std::function<bool()>& done, double timeout_s) {
    const int limit = static_cast<int>(std::lround(timeout_s / kLoop.value()));
    for (int i = 0; i < limit; ++i) {
      if (done()) return true;
      frc::sim::StepTiming(kLoop);
    }
    return done();
  }

 private:
  std::unique_ptr<R> robot_;
  std::thread thread_;
};

/// what Tempo's logging reported while a robot ran, collected on the robot
/// loop and read by the test between loops.
struct TempoLog {
  std::vector<tempo::TempoState> states;
  std::vector<tempo::TempoCommandEvent> commands;
  std::vector<tempo::TempoConnect> connects;
  std::vector<tempo::TempoArrival> arrivals;
  std::vector<tempo::TempoGiveUp> give_ups;
  std::vector<tempo::TempoRotationEvent> rotations;
  std::vector<tempo::TempoPrePlan> pre_plans;
  std::vector<tempo::TempoWarning> warnings;
  std::vector<frc::ChassisSpeeds> speeds;
  std::vector<frc::Pose2d> poses;
  /// the latest logged pose when each rotation event arrived.
  std::vector<frc::Pose2d> rotation_poses;

  /// install consumers for every item this log keeps. Routes that start after
  /// this report to it.
  void apply() {
    tempo::wpi::TempoLogging::state([this](const tempo::TempoState& s) { states.push_back(s); })
        .commands([this](const tempo::TempoCommandEvent& c) { commands.push_back(c); })
        .connects([this](const tempo::TempoConnect& c) { connects.push_back(c); })
        .arrivals([this](const tempo::TempoArrival& a) { arrivals.push_back(a); })
        .give_ups([this](const tempo::TempoGiveUp& g) { give_ups.push_back(g); })
        .rotation_events([this](const tempo::TempoRotationEvent& r) {
          rotations.push_back(r);
          rotation_poses.push_back(poses.empty() ? frc::Pose2d{} : poses.back());
        })
        .pre_plan([this](const tempo::TempoPrePlan& p) { pre_plans.push_back(p); })
        .warnings([this](const tempo::TempoWarning& w) { warnings.push_back(w); })
        .speeds([this](const frc::ChassisSpeeds& s) { speeds.push_back(s); })
        .pose([this](const frc::Pose2d& p) { poses.push_back(p); })
        .apply();
  }

  bool started(const std::string& command) const {
    for (const auto& c : commands) {
      if (c.name == command) return true;
    }
    return false;
  }
};

}  // namespace tempo_sim
