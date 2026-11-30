// Tempo's public C++ API on a whole robot under the WPILib HAL simulation: the
// docs' wiring, autos picked on the dashboard chooser, hooks and conditions,
// connecting drives, headings, bias, point-to-point, game pack selection and a
// differential drivetrain. Observations come from the robot's own drivetrain
// and mechanisms and from Tempo's logging consumers.
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <numbers>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include <frc/Timer.h>
#include <frc/geometry/Pose2d.h>
#include <frc/geometry/Translation2d.h>
#include <frc/simulation/DriverStationSim.h>
#include <frc2/command/Commands.h>
#include <frc2/command/button/JoystickButton.h>
#include <gtest/gtest.h>

#include <tempo/Angles.h>
#include <tempo/Bias.h>
#include <tempo/Composer.h>
#include <tempo/Condition.h>
#include <tempo/GamePacks.h>
#include <tempo/PlanningConfigs.h>

#include "RobotSim.h"
#include "SimRobot.h"

namespace {

using namespace units::literals;
using tempo_sim::DriverStation;
using tempo_sim::RobotSim;
using tempo_sim::SimRobot;
using tempo_sim::SimRobotOptions;

// open floor in the blue alliance zone of the bundled 2026 field.
const frc::Pose2d kStart{2.0_m, 1.0_m, 0_deg};
const frc::Translation2d kAcross{3.8_m, 1.0_m};
const frc::Translation2d kUp{3.2_m, 2.4_m};
const frc::Translation2d kHubCenter{4.63_m, 4.03_m};
constexpr double kArrivalM = 0.10;

double now_s() { return frc::Timer::GetFPGATimestamp().value(); }

class FeatureSimTest : public ::testing::Test {
 protected:
  void SetUp() override {
    tempo_sim::reset_process_state();
    DriverStation::station(HAL_AllianceStationID_kBlue1);
  }
  void TearDown() override { tempo_sim::reset_process_state(); }

  /// run the picked auto from disabled to its end; returns whether it ended.
  static bool run_auto(RobotSim<SimRobot>& sim, const std::string& name, double timeout_s = 20.0) {
    tempo_sim::pick_auto(name);
    sim.loops(5);
    DriverStation::autonomous();
    sim.loops(1);
    auto* picked = sim.robot().selected;
    if (picked == nullptr) {
      ADD_FAILURE() << "AutonomousInit found no pick for " << name;
      return false;
    }
    return sim.until([picked] { return !tempo_sim::scheduled(picked); }, timeout_s);
  }
};

// a driver picks either auto on the dashboard and it runs to its end on the
// alliance the Driver Station reports, through Tempo's default alliance source.
TEST_F(FeatureSimTest, TheDashboardPickRunsOnEitherAlliance) {
  for (const auto station : {HAL_AllianceStationID_kRed2, HAL_AllianceStationID_kBlue2}) {
    for (const std::string pick : {"Across", "Up"}) {
      tempo_sim::reset_process_state();
      DriverStation::station(station);
      RobotSim<SimRobot> sim([](SimRobot& robot) {
        robot.keep(tempo::Setlist::named("Across").drive(robot.keep(
            tempo::Composer::start_at(kStart).origin_alliance(tempo::Alliance::Blue)
                .reset_odometry(true).to(kAcross))));
        robot.keep(tempo::Setlist::named("Up").drive(robot.keep(
            tempo::Composer::start_at(kStart).origin_alliance(tempo::Alliance::Blue)
                .reset_odometry(true).to(kUp))));
      });
      ASSERT_TRUE(run_auto(sim, pick)) << pick << " on " << tempo_sim::station_name(station);
      frc::Translation2d end = pick == "Across" ? kAcross : kUp;
      if (tempo_sim::is_red(station)) end = tempo_sim::flip(end);
      EXPECT_LT(tempo_sim::distance(sim.robot().drive.GetPose(), end), kArrivalM)
          << pick << " on " << tempo_sim::station_name(station) << " ended at ("
          << sim.robot().drive.GetPose().X().value() << ", "
          << sim.robot().drive.GetPose().Y().value() << ")";
    }
  }
}

// a route's hooks start where the docs say: run(0.5) halfway along the leg
// while it keeps driving, run_after once stopped at the leg's end with the
// robot waiting for it, run_before at the next leg's start, a match_time
// condition one second after the auto starts, and finally_do once the route
// ends. Each takes the mechanism from its default command and gives it back.
TEST_F(FeatureSimTest, HooksAndConditionsStartWhereTheDocsSay) {
  struct Seen {
    std::optional<frc::Pose2d> halfway, after, before;
    std::optional<double> match_time_s;
    int finally_count = 0;
    int after_loops = 0;
    std::vector<frc::Pose2d> during_after;
  };
  Seen seen;
  double auto_start_s = 0.0;
  RobotSim<SimRobot> sim([&seen](SimRobot& robot) {
    auto* halfway = robot.keep(frc2::cmd::RunOnce(
        [&seen, &robot] { seen.halfway = robot.drive.GetPose(); }, {&robot.mechanism}));
    auto* after = robot.keep(frc2::cmd::Run([&seen, &robot] {
                               if (!seen.after) seen.after = robot.drive.GetPose();
                               seen.during_after.push_back(robot.drive.GetPose());
                             }, {&robot.mechanism})
                                 .WithTimeout(0.5_s));
    auto* before = robot.keep(frc2::cmd::RunOnce(
        [&seen, &robot] { seen.before = robot.drive.GetPose(); }, {&robot.mechanism}));
    auto* clock = robot.keep(frc2::cmd::RunOnce([&seen] { seen.match_time_s = now_s(); }));
    auto& route = robot.keep(tempo::Composer::start_at(kStart)
                                 .origin_alliance(tempo::Alliance::Blue)
                                 .reset_odometry(true)
                                 .arrival(tempo::Arrival::Stop()));
    route.to(kAcross)
        .run(0.5, halfway)
        .run(tempo::Condition::match_time(1.0), clock)
        .run_after(after);
    route.to(kUp).run_before(before).finally_do([&seen] { ++seen.finally_count; });
    robot.keep(tempo::Setlist::named("Hooks").drive(route));
  });
  tempo_sim::TempoLog log;
  log.apply();
  tempo_sim::pick_auto("Hooks");
  sim.loops(5);
  DriverStation::autonomous();
  auto_start_s = now_s();
  sim.loops(1);
  auto* picked = sim.robot().selected;
  ASSERT_NE(picked, nullptr);
  ASSERT_TRUE(sim.until([picked] { return !tempo_sim::scheduled(picked); }, 20.0));

  ASSERT_TRUE(seen.halfway.has_value()) << "run(0.5) never started";
  EXPECT_NEAR(seen.halfway->X().value(), 2.9, 0.15) << "run(0.5) starts halfway along the leg";
  ASSERT_TRUE(seen.after.has_value());
  EXPECT_LT(tempo_sim::distance(*seen.after, kAcross), kArrivalM) << "run_after starts at the end";
  ASSERT_FALSE(seen.during_after.empty());
  EXPECT_LT(tempo_sim::distance(seen.during_after.front(), seen.during_after.back()), 0.02)
      << "the robot waits at the leg's end while run_after runs";
  EXPECT_GE(seen.during_after.size(), 20u) << "run_after ran its 0.5 s";
  ASSERT_TRUE(seen.before.has_value());
  EXPECT_LT(tempo_sim::distance(*seen.before, kAcross), kArrivalM)
      << "run_before starts before the next leg moves";
  ASSERT_TRUE(seen.match_time_s.has_value());
  EXPECT_NEAR(*seen.match_time_s - auto_start_s, 1.0, 0.05)
      << "Condition::match_time counts from the auto's start";
  EXPECT_EQ(seen.finally_count, 1);
  EXPECT_LT(tempo_sim::distance(sim.robot().drive.GetPose(), kUp), kArrivalM);
  std::vector<int> legs;
  for (const auto& event : log.commands) legs.push_back(event.leg);
  EXPECT_EQ(legs, (std::vector<int>{0, 0, 0, 1}))
      << "the commands logging consumer saw each hook start on its leg";

  // the route is over: the default commands own both subsystems again.
  sim.loops(2);
  EXPECT_EQ(sim.robot().mechanism.GetCurrentCommand(), sim.robot().mechanism.GetDefaultCommand());
  EXPECT_EQ(sim.robot().drive.GetCurrentCommand(), sim.robot().drive.GetDefaultCommand());
}

// a zone condition fires as the robot drives the trench run out of the alliance
// zone and into the neutral zone, and a run_while window on a near() condition
// opens and closes around its point.
TEST_F(FeatureSimTest, ZoneAndNearConditionsFireOnTheTrenchRun) {
  struct Seen {
    std::optional<frc::Pose2d> exited, entered;
    std::optional<frc::Pose2d> window_open, window_close;
  };
  Seen seen;
  const frc::Pose2d trench_start{2.5_m, 7.43_m, 0_deg};
  const frc::Translation2d beyond{6.8_m, 7.43_m};
  RobotSim<SimRobot> sim([&](SimRobot& robot) {
    auto* exited = robot.keep(frc2::cmd::RunOnce([&] { seen.exited = robot.drive.GetPose(); }));
    auto* entered = robot.keep(frc2::cmd::RunOnce([&] { seen.entered = robot.drive.GetPose(); }));
    auto& route = robot.keep(tempo::Composer::start_at(trench_start)
                                 .origin_alliance(tempo::Alliance::Blue)
                                 .reset_odometry(true));
    route.to(beyond)
        .run(tempo::Condition::exited("allianceZone"), exited)
        .run(tempo::Condition::entered("neutralZone"), entered)
        .run_while(tempo::Condition::near(frc::Translation2d{5.0_m, 7.43_m}, 0.5_m),
                   [&] { seen.window_open = robot.drive.GetPose(); },
                   [&] { seen.window_close = robot.drive.GetPose(); });
    robot.keep(tempo::Setlist::named("Trench").drive(route));
  });
  ASSERT_TRUE(run_auto(sim, "Trench"));
  EXPECT_LT(tempo_sim::distance(sim.robot().drive.GetPose(), beyond), kArrivalM);
  ASSERT_TRUE(seen.exited.has_value()) << "exited(allianceZone) never fired";
  EXPECT_NEAR(seen.exited->X().value(), 4.02, 0.15);
  ASSERT_TRUE(seen.entered.has_value()) << "entered(neutralZone) never fired";
  EXPECT_NEAR(seen.entered->X().value(), 5.23, 0.15);
  ASSERT_TRUE(seen.window_open.has_value()) << "the near() window never opened";
  ASSERT_TRUE(seen.window_close.has_value()) << "the near() window never closed";
  EXPECT_NEAR(seen.window_open->X().value(), 4.5, 0.15);
  EXPECT_NEAR(seen.window_close->X().value(), 5.5, 0.15);
}

// before a Setlist route after the first, a robot outside the arrival
// tolerance of the route's start drives there first and the drive is logged;
// a route that starts where the last one ended runs with no connecting drive.
TEST_F(FeatureSimTest, ConnectingDrivesRunOnlyWhenTheNextRouteStartsElsewhere) {
  const frc::Pose2d elsewhere{2.6_m, 2.6_m, 0_deg};
  const frc::Translation2d elsewhere_end{3.4_m, 2.6_m};
  RobotSim<SimRobot> sim([&](SimRobot& robot) {
    auto& first = robot.keep(tempo::Composer::start_at(kStart)
                                 .origin_alliance(tempo::Alliance::Blue)
                                 .reset_odometry(true)
                                 .to(kAcross));
    auto& joined = robot.keep(
        tempo::Composer::start_at(frc::Pose2d{kAcross, 0_deg}).origin_alliance(tempo::Alliance::Blue)
            .to(kUp));
    auto& apart = robot.keep(
        tempo::Composer::start_at(elsewhere).origin_alliance(tempo::Alliance::Blue).to(elsewhere_end));
    robot.keep(tempo::Setlist::named("Joined").drive(first).drive(joined));
    auto& first_again = robot.keep(tempo::Composer::start_at(kStart)
                                       .origin_alliance(tempo::Alliance::Blue)
                                       .reset_odometry(true)
                                       .to(kAcross));
    robot.keep(tempo::Setlist::named("Apart").drive(first_again).drive(apart));
  });
  {
    tempo_sim::TempoLog log;
    log.apply();
    ASSERT_TRUE(run_auto(sim, "Joined"));
    EXPECT_TRUE(log.connects.empty()) << "a route starting where the last ended needs no drive";
    EXPECT_LT(tempo_sim::distance(sim.robot().drive.GetPose(), kUp), kArrivalM);
    DriverStation::disable();
    sim.loops(5);
  }
  {
    tempo_sim::TempoLog log;
    log.apply();
    ASSERT_TRUE(run_auto(sim, "Apart"));
    ASSERT_EQ(log.connects.size(), 1u) << "one connecting drive to the second route's start";
    EXPECT_EQ(log.connects.front().step, 1);
    EXPECT_LT(tempo_sim::distance(sim.robot().drive.GetPose(), elsewhere_end), kArrivalM);
  }
}

// rotation targets turn the robot to their heading by their fraction of the
// leg, an aim target keeps it facing its point and logs the aim, and a
// waypoint heading is the heading the robot arrives with.
TEST_F(FeatureSimTest, RotationTargetsAimAndArrivalHeadings) {
  std::vector<frc::Pose2d> poses;
  RobotSim<SimRobot> sim([](SimRobot& robot) {
    auto& route = robot.keep(tempo::Composer::start_at(kStart)
                                 .origin_alliance(tempo::Alliance::Blue)
                                 .reset_odometry(true)
                                 .arrival(tempo::Arrival::Stop()));
    route.to(kAcross).rotation_target(0.5, tempo::angles::deg(90));
    route.to(3.0, 1.6).aim_target(kHubCenter);
    route.to(2.4, 1.2, tempo::angles::deg(-45));
    robot.keep(tempo::Setlist::named("Headings").drive(route));
  });
  tempo_sim::TempoLog log;
  log.apply();
  tempo_sim::pick_auto("Headings");
  sim.loops(5);
  DriverStation::autonomous();
  sim.loops(1);
  auto* picked = sim.robot().selected;
  ASSERT_NE(picked, nullptr);
  std::optional<frc::Pose2d> at_first_end, at_aim_end;
  int last_waypoint = 0;
  ASSERT_TRUE(sim.until(
      [&] {
        const int waypoint = log.states.empty() ? 0 : log.states.back().waypoint;
        if (waypoint == 1 && last_waypoint == 0) at_first_end = sim.robot().drive.GetPose();
        if (waypoint == 2 && last_waypoint == 1) at_aim_end = sim.robot().drive.GetPose();
        last_waypoint = waypoint;
        poses.push_back(sim.robot().drive.GetPose());
        return !tempo_sim::scheduled(picked);
      },
      20.0));
  // halfway along the first leg the robot faces 90 degrees.
  bool faced = false;
  for (const auto& pose : poses) {
    if (pose.X().value() > 3.0 && pose.X().value() < 3.5 && std::abs(pose.Y().value() - 1.0) < 0.2 &&
        tempo_sim::heading_error(pose.Rotation(), frc::Rotation2d{90_deg}) < 0.1) {
      faced = true;
    }
  }
  EXPECT_TRUE(faced) << "no pose past halfway along the first leg faced 90 degrees";
  ASSERT_TRUE(at_aim_end.has_value()) << "the aim leg never ended";
  const auto to_hub = kHubCenter - at_aim_end->Translation();
  const frc::Rotation2d facing_hub{std::atan2(to_hub.Y().value(), to_hub.X().value()) * 1_rad};
  EXPECT_LT(tempo_sim::heading_error(at_aim_end->Rotation(), facing_hub), 0.1)
      << "the aim leg ends facing the hub";
  EXPECT_FALSE(log.rotations.empty()) << "the aim was logged as a rotation event";
  EXPECT_LT(tempo_sim::heading_error(sim.robot().drive.GetPose().Rotation(),
                                     frc::Rotation2d{-45_deg}),
            0.06)
      << "the last leg arrives with its waypoint heading";
}

// a bias makes the path cross its waypoint heading the bias's way: crossing
// (3.0, 1.6) toward +Y, where the unbiased path crosses it diagonally.
TEST_F(FeatureSimTest, ABiasSetsTheDirectionThroughItsWaypoint) {
  const auto direction_at = [](const std::vector<frc::Pose2d>& poses, const frc::Translation2d& point) {
    std::size_t closest = 0;
    for (std::size_t i = 0; i < poses.size(); ++i) {
      if (poses[i].Translation().Distance(point) < poses[closest].Translation().Distance(point)) {
        closest = i;
      }
    }
    const auto& a = poses[closest > 2 ? closest - 3 : 0];
    const auto& b = poses[std::min(closest + 3, poses.size() - 1)];
    return std::atan2((b.Y() - a.Y()).value(), (b.X() - a.X()).value());
  };
  const frc::Translation2d through{3.0_m, 1.6_m};
  std::vector<double> directions;
  for (const bool biased : {false, true}) {
    tempo_sim::reset_process_state();
    DriverStation::station(HAL_AllianceStationID_kBlue1);
    std::vector<frc::Pose2d> poses;
    RobotSim<SimRobot> sim([&](SimRobot& robot) {
      auto& route = robot.keep(tempo::Composer::start_at(kStart)
                                   .origin_alliance(tempo::Alliance::Blue)
                                   .reset_odometry(true));
      if (biased) {
        route.to(3.0, 1.6, tempo::Bias::Toward(90_deg, 0.8_m));
      } else {
        route.to(3.0, 1.6);
      }
      route.to(3.6, 2.6);
      robot.keep(tempo::Setlist::named("Bias").drive(route));
    });
    tempo_sim::pick_auto("Bias");
    sim.loops(5);
    DriverStation::autonomous();
    sim.loops(1);
    auto* picked = sim.robot().selected;
    ASSERT_NE(picked, nullptr);
    ASSERT_TRUE(sim.until(
        [&] {
          poses.push_back(sim.robot().drive.GetPose());
          return !tempo_sim::scheduled(picked);
        },
        20.0));
    directions.push_back(direction_at(poses, through));
  }
  EXPECT_LT(std::abs(directions[1] - std::numbers::pi / 2), 0.35)
      << "the biased path crosses the waypoint heading +Y; got " << directions[1];
  EXPECT_GT(std::abs(directions[1] - directions[0]), 0.2)
      << "the bias changed the direction through the waypoint";
}

// teleop point-to-point from a held button, as point-to-point.mdx binds it:
// held, the robot drives from wherever it is to the target and arrives facing
// its heading; released, it stops; held again, it finishes the drive.
TEST_F(FeatureSimTest, PointToPointFollowsAHeldButton) {
  const frc::Pose2d target{3.4_m, 2.2_m, 90_deg};
  RobotSim<SimRobot> sim([&](SimRobot& robot) {
    frc2::JoystickButton(&robot.driver, 1)
        .WhileTrue(tempo::wpi::command(tempo::Tempo::to(target)));
  });
  frc::sim::DriverStationSim::SetJoystickButtonCount(0, 4);
  sim.robot().drive.ResetPose(kStart);
  DriverStation::teleop();
  sim.loops(5);
  EXPECT_LT(tempo_sim::distance(sim.robot().drive.GetPose(), kStart), 1e-9);

  frc::sim::DriverStationSim::SetJoystickButton(0, 1, true);
  frc::sim::DriverStationSim::NotifyNewData();
  sim.seconds(0.3);
  const frc::Pose2d partway = sim.robot().drive.GetPose();
  EXPECT_GT(tempo_sim::distance(partway, kStart), 0.05) << "the held button drives the robot";
  frc::sim::DriverStationSim::SetJoystickButton(0, 1, false);
  frc::sim::DriverStationSim::NotifyNewData();
  sim.loops(2);
  const frc::Pose2d released = sim.robot().drive.GetPose();
  sim.loops(10);
  EXPECT_LT(tempo_sim::distance(sim.robot().drive.GetPose(), released), 1e-6)
      << "released, the robot stops";

  frc::sim::DriverStationSim::SetJoystickButton(0, 1, true);
  frc::sim::DriverStationSim::NotifyNewData();
  sim.loops(2);
  EXPECT_NE(sim.robot().drive.GetCurrentCommand(), sim.robot().drive.GetDefaultCommand())
      << "held again, Tempo takes the drivetrain";
  sim.seconds(4.0);
  EXPECT_LT(tempo_sim::distance(sim.robot().drive.GetPose(), target), kArrivalM);
  EXPECT_LT(tempo_sim::heading_error(sim.robot().drive.GetPose().Rotation(), target.Rotation()), 0.06);
}

// a point-to-point drive as a Setlist step starts from wherever the last step
// left the robot, never driving to a start of its own first.
TEST_F(FeatureSimTest, APointToPointStepStartsWhereTheRobotIs) {
  const frc::Translation2d station{2.2_m, 2.6_m};
  RobotSim<SimRobot> sim([&](SimRobot& robot) {
    auto& first = robot.keep(tempo::Composer::start_at(kStart)
                                 .origin_alliance(tempo::Alliance::Blue)
                                 .reset_odometry(true)
                                 .to(kAcross));
    auto& list = robot.keep(tempo::Setlist::named("Two step"));
    list.drive(first);
    list.drive(tempo::Tempo::to(station));
  });
  tempo_sim::TempoLog log;
  log.apply();
  ASSERT_TRUE(run_auto(sim, "Two step"));
  EXPECT_TRUE(log.connects.empty());
  EXPECT_LT(tempo_sim::distance(sim.robot().drive.GetPose(), station), kArrivalM);
}

// a disable in the middle of a hook ends the hook and the route; nothing Tempo
// started is left on either subsystem, and the auto runs again from its start.
TEST_F(FeatureSimTest, ADisableMidHookLeavesNothingScheduled) {
  int hook_ends = 0;
  RobotSim<SimRobot> sim([&](SimRobot& robot) {
    auto* long_hook = robot.keep(frc2::cmd::StartEnd([] {}, [&hook_ends] { ++hook_ends; },
                                                     {&robot.mechanism}));
    auto& route = robot.keep(tempo::Composer::start_at(kStart)
                                 .origin_alliance(tempo::Alliance::Blue)
                                 .reset_odometry(true));
    route.to(kAcross).run(0.0, 1.0, long_hook);
    robot.keep(tempo::Setlist::named("Held hook").drive(route));
  });
  tempo_sim::pick_auto("Held hook");
  sim.loops(5);
  DriverStation::autonomous();
  sim.seconds(0.4);
  ASSERT_NE(sim.robot().mechanism.GetCurrentCommand(), nullptr);
  EXPECT_NE(sim.robot().mechanism.GetCurrentCommand(), sim.robot().mechanism.GetDefaultCommand())
      << "the hook holds the mechanism";
  DriverStation::disable();
  sim.loops(3);
  EXPECT_EQ(hook_ends, 1) << "the disable ended the hook";
  EXPECT_EQ(sim.robot().mechanism.GetCurrentCommand(), nullptr);
  EXPECT_EQ(sim.robot().drive.GetCurrentCommand(), nullptr);
  EXPECT_TRUE(!tempo_sim::scheduled(sim.robot().selected));

  DriverStation::autonomous();
  sim.loops(2);
  EXPECT_LT(tempo_sim::distance(sim.robot().drive.GetPose(), kStart), 0.15)
      << "the rerun starts from the route's start";
  ASSERT_TRUE(sim.until([&] { return !tempo_sim::scheduled(sim.robot().selected); }, 20.0));
  EXPECT_EQ(hook_ends, 2) << "the hook ran again and ended at arrival";
  EXPECT_LT(tempo_sim::distance(sim.robot().drive.GetPose(), kAcross), kArrivalM);
}

// while disabled the scheduler loop pre-plans the dashboard's pick, and the
// pre-planning logging consumer reports it ready before autonomous starts.
TEST_F(FeatureSimTest, TheDisabledRobotWarmsTheDashboardPick) {
  RobotSim<SimRobot> sim([](SimRobot& robot) {
    robot.keep(tempo::Setlist::named("Warm").drive(robot.keep(
        tempo::Composer::start_at(kStart).origin_alliance(tempo::Alliance::Blue)
            .reset_odometry(true).to(kAcross).to(kUp))));
    robot.keep(tempo::Setlist::named("Other").drive(robot.keep(
        tempo::Composer::start_at(kStart).origin_alliance(tempo::Alliance::Blue)
            .reset_odometry(true).to(kUp))));
  });
  tempo_sim::TempoLog log;
  log.apply();
  tempo_sim::pick_auto("Warm");
  ASSERT_TRUE(sim.until([&] { return !log.pre_plans.empty() && log.pre_plans.back().ready; }, 5.0))
      << "the pick never warmed";
  EXPECT_EQ(log.pre_plans.back().auto_name, "Warm");
  EXPECT_GT(log.pre_plans.back().plans_total, 0);
  EXPECT_EQ(log.pre_plans.back().plans_ready, log.pre_plans.back().plans_total);
  ASSERT_TRUE(run_auto(sim, "Warm"));
  EXPECT_LT(tempo_sim::distance(sim.robot().drive.GetPose(), kUp), kArrivalM);
}

// with planning on Tempo's helper threads, as on a robot, the auto still runs
// to its end; robot loops are paced by the wall clock so the helpers can land
// their plans between them.
TEST_F(FeatureSimTest, BackgroundPlanningRunsTheAutoAsOnARobot) {
  SimRobotOptions options;
  options.background_planning = true;
  RobotSim<SimRobot> sim(
      [](SimRobot& robot) {
        robot.keep(tempo::Setlist::named("Background").drive(robot.keep(
            tempo::Composer::start_at(kStart).origin_alliance(tempo::Alliance::Blue)
                .reset_odometry(true).to(kAcross).to(kUp))));
      },
      options);
  tempo_sim::pick_auto("Background");
  for (int i = 0; i < 50; ++i) {
    sim.loops(1);
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  DriverStation::autonomous();
  sim.loops(1);
  auto* picked = sim.robot().selected;
  ASSERT_NE(picked, nullptr);
  const bool done = sim.until(
      [&] {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
        return !tempo_sim::scheduled(picked);
      },
      20.0);
  ASSERT_TRUE(done);
  EXPECT_LT(tempo_sim::distance(sim.robot().drive.GetPose(), kUp), kArrivalM);
}

// a differential robot configured as differential-drive.mdx shows runs the
// auto on either alliance and is never asked to move sideways.
TEST_F(FeatureSimTest, ADifferentialRobotRunsTheAutoWithoutSidewaysSpeed) {
  for (const auto station : {HAL_AllianceStationID_kBlue3, HAL_AllianceStationID_kRed3}) {
    tempo_sim::reset_process_state();
    DriverStation::station(station);
    SimRobotOptions options;
    options.differential = true;
    RobotSim<SimRobot> sim(
        [](SimRobot& robot) {
          auto& route = robot.keep(tempo::Composer::start_at(kStart)
                                       .origin_alliance(tempo::Alliance::Blue)
                                       .reset_odometry(true));
          route.to(kAcross).to(kUp);
          robot.keep(tempo::Setlist::named("Tank").drive(route));
        },
        options);
    ASSERT_TRUE(run_auto(sim, "Tank")) << tempo_sim::station_name(station);
    const frc::Translation2d end = tempo_sim::is_red(station) ? tempo_sim::flip(kUp) : kUp;
    EXPECT_LT(tempo_sim::distance(sim.robot().drive.GetPose(), end), 0.15)
        << tempo_sim::station_name(station) << " ended at ("
        << sim.robot().drive.GetPose().X().value() << ", "
        << sim.robot().drive.GetPose().Y().value() << ")";
    EXPECT_GT(sim.robot().drive.commanded, 0);
    EXPECT_LT(sim.robot().drive.largest_sideways_mps, 1e-9);
  }
}

/// a working directory holding `src/main/deploy/tempo/game.toml` for the
/// lifetime of the object; WPILib's simulated deploy directory follows it.
class DeployDirectory {
 public:
  explicit DeployDirectory(const std::string& toml) {
    root_ = std::filesystem::temp_directory_path() / tempo_sim::unique_name("tempo-sim-deploy-");
    std::filesystem::create_directories(root_ / "src/main/deploy/tempo");
    std::ofstream(root_ / "src/main/deploy/tempo/game.toml") << toml;
    previous_ = std::filesystem::current_path();
    std::filesystem::current_path(root_);
  }
  ~DeployDirectory() {
    std::filesystem::current_path(previous_);
    std::filesystem::remove_all(root_);
  }

 private:
  std::filesystem::path root_;
  std::filesystem::path previous_;
};

// a field with a wall across the straight line from kStart to kAcross.
constexpr const char* kDeployedPack = R"toml([meta]
name = "Sim deploy test field"
year = 2026
version = 1

[field]
lengthM = 16.541
widthM = 8.0693
origin = "alwaysBlue"
symmetry = "rotational"

[[obstacles]]
id = "simDeployWall"
shape = "rectangle"
minM = [2.8, 0.0]
maxM = [3.0, 1.9]
)toml";

/// the largest distance from the straight line y = 1.0 over a run of "Wall".
double run_wall_route(SimRobotOptions options) {
  double largest = 0.0;
  RobotSim<SimRobot> sim(
      [](SimRobot& robot) {
        robot.keep(tempo::Setlist::named("Wall").drive(robot.keep(
            tempo::Composer::start_at(kStart).origin_alliance(tempo::Alliance::Blue)
                .reset_odometry(true).to(kAcross))));
      },
      options);
  EXPECT_TRUE(sim.robot().autos != nullptr);
  tempo_sim::pick_auto("Wall");
  sim.loops(5);
  DriverStation::autonomous();
  sim.loops(1);
  auto* picked = sim.robot().selected;
  EXPECT_NE(picked, nullptr);
  if (picked == nullptr) return largest;
  EXPECT_TRUE(sim.until(
      [&] {
        largest = std::max(largest, std::abs(sim.robot().drive.GetPose().Y().value() - 1.0));
        return !tempo_sim::scheduled(picked);
      },
      20.0));
  EXPECT_LT(tempo_sim::distance(sim.robot().drive.GetPose(), kAcross), kArrivalM);
  return largest;
}

// with no pack in code and none deployed the robot plans on the bundled field;
// a deploy/tempo/game.toml replaces it; a pack named in code wins over the
// deployed one.
TEST_F(FeatureSimTest, GamePacksLoadFromCodeThenDeployThenTheDefault) {
  {
    const double straight = run_wall_route({});
    EXPECT_TRUE(tempo::Tempo::pack().has_element("hub")) << "the bundled pack";
    EXPECT_LT(straight, 0.05) << "the bundled field leaves the line clear";
  }
  tempo_sim::reset_process_state();
  DriverStation::station(HAL_AllianceStationID_kBlue1);
  {
    DeployDirectory deploy(kDeployedPack);
    const double around = run_wall_route({});
    EXPECT_TRUE(tempo::Tempo::pack().has_element("simDeployWall")) << "the deployed pack";
    EXPECT_FALSE(tempo::Tempo::pack().has_element("hub"));
    EXPECT_GT(around, 0.9) << "the route goes around the deployed wall";
  }
  tempo_sim::reset_process_state();
  DriverStation::station(HAL_AllianceStationID_kBlue1);
  {
    DeployDirectory deploy(kDeployedPack);
    SimRobotOptions options;
    options.game_pack = tempo::GamePacks::kRebuilt2026;
    const double straight = run_wall_route(options);
    EXPECT_TRUE(tempo::Tempo::pack().has_element("hub")) << "the pack named in code";
    EXPECT_FALSE(tempo::Tempo::pack().has_element("simDeployWall"));
    EXPECT_LT(straight, 0.05);
  }
}

}  // namespace
