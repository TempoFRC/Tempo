// the example robot program from src/main under the WPILib HAL simulation. Every
// observation is one a dashboard could make: the pose comes from the Field2d
// the drivetrain publishes, the chooser is set through NetworkTables, and the
// alliance and mode come from the simulated Driver Station.
#include <chrono>
#include <optional>
#include <thread>
#include <string>
#include <vector>

#include <frc/geometry/Pose2d.h>
#include <gtest/gtest.h>
#include <networktables/NetworkTableInstance.h>

#include "Robot.h"
#include "RobotSim.h"

namespace {

using tempo_sim::DriverStation;
using tempo_sim::RobotSim;

// the example's Hub Rush route, authored for blue.
const frc::Pose2d kHubRushStart{1.6_m, 6.5_m, 0_deg};
const frc::Translation2d kHubRushEnd{2.0_m, 5.5_m};
constexpr double kArrivalM = 0.10;

/// the pose the example's drivetrain publishes on its Field2d.
frc::Pose2d published_pose() {
  const auto values = nt::NetworkTableInstance::GetDefault()
                          .GetTable("SmartDashboard")
                          ->GetSubTable("Field")
                          ->GetEntry("Robot")
                          .GetDoubleArray({});
  if (values.size() < 3) return {};
  return frc::Pose2d{units::meter_t{values[0]}, units::meter_t{values[1]},
                     units::degree_t{values[2]}};
}

tempo::Setlist* hub_rush() {
  return dynamic_cast<tempo::Setlist*>(tempo::TempoAutos::get("Hub Rush"));
}

class ExampleRobotSimTest : public ::testing::Test {
 protected:
  void SetUp() override { tempo_sim::reset_process_state(); }
  void TearDown() override { tempo_sim::reset_process_state(); }
};

struct StationCase {
  HAL_AllianceStationID station;
  bool red;
};

class ExampleRobotStationTest : public ExampleRobotSimTest,
                                public ::testing::WithParamInterface<StationCase> {};

// the auto starts where the route starts, mirrored for red, and ends at the
// route's end on the same side, for every station and with no alliance
// reported, which runs the blue route as written.
TEST_P(ExampleRobotStationTest, TheHubRushRunsOnTheReportedAlliance) {
  const StationCase c = GetParam();
  DriverStation::station(c.station);
  RobotSim<Robot> sim;
  sim.loops(25);  // disabled: the scheduler loop pre-plans the default pick
  ASSERT_NE(hub_rush(), nullptr) << "the named Setlist registered itself";

  DriverStation::autonomous();
  sim.loops(1);
  ASSERT_TRUE(hub_rush()->is_scheduled()) << "AutonomousInit scheduled the chooser's default";
  const frc::Pose2d start = c.red ? tempo_sim::flip(kHubRushStart) : kHubRushStart;
  sim.loops(1);
  EXPECT_LT(tempo_sim::distance(published_pose(), start), 0.15)
      << "the first route reset odometry to its start; got (" << published_pose().X().value()
      << ", " << published_pose().Y().value() << ")";

  ASSERT_TRUE(sim.until([] { return !hub_rush()->is_scheduled(); }, 15.0))
      << "the auto did not finish";
  const frc::Translation2d end = c.red ? tempo_sim::flip(kHubRushEnd) : kHubRushEnd;
  const frc::Pose2d final_pose = published_pose();
  EXPECT_LT(tempo_sim::distance(final_pose, end), kArrivalM)
      << "ended at (" << final_pose.X().value() << ", " << final_pose.Y().value() << ")";
  // the robot stays where the auto left it.
  sim.loops(25);
  EXPECT_LT(tempo_sim::distance(published_pose(), final_pose), 1e-6);
}

INSTANTIATE_TEST_SUITE_P(
    EveryStation, ExampleRobotStationTest,
    ::testing::Values(StationCase{HAL_AllianceStationID_kRed1, true},
                      StationCase{HAL_AllianceStationID_kRed2, true},
                      StationCase{HAL_AllianceStationID_kRed3, true},
                      StationCase{HAL_AllianceStationID_kBlue1, false},
                      StationCase{HAL_AllianceStationID_kBlue2, false},
                      StationCase{HAL_AllianceStationID_kBlue3, false},
                      StationCase{HAL_AllianceStationID_kUnknown, false}),
    [](const ::testing::TestParamInfo<StationCase>& info) {
      return tempo_sim::station_name(info.param.station);
    });

// the alliance the Driver Station reports when autonomous starts wins over the
// one the disabled robot pre-planned for, in both directions.
class ExampleRobotAllianceChangeTest : public ExampleRobotSimTest,
                                       public ::testing::WithParamInterface<bool> {};

TEST_P(ExampleRobotAllianceChangeTest, AnAllianceChangeWhileDisabledIsHonored) {
  const bool to_red = GetParam();
  DriverStation::station(to_red ? HAL_AllianceStationID_kBlue2 : HAL_AllianceStationID_kRed2);
  RobotSim<Robot> sim;
  sim.loops(50);
  DriverStation::station(to_red ? HAL_AllianceStationID_kRed3 : HAL_AllianceStationID_kBlue3);
  sim.loops(1);
  DriverStation::autonomous();
  sim.loops(2);
  const frc::Pose2d start = to_red ? tempo_sim::flip(kHubRushStart) : kHubRushStart;
  EXPECT_LT(tempo_sim::distance(published_pose(), start), 0.15);
  ASSERT_TRUE(sim.until([] { return !hub_rush()->is_scheduled(); }, 15.0));
  const frc::Translation2d end = to_red ? tempo_sim::flip(kHubRushEnd) : kHubRushEnd;
  EXPECT_LT(tempo_sim::distance(published_pose(), end), kArrivalM)
      << "ended at (" << published_pose().X().value() << ", " << published_pose().Y().value()
      << ")";
}

INSTANTIATE_TEST_SUITE_P(BothDirections, ExampleRobotAllianceChangeTest, ::testing::Bool(),
                         [](const ::testing::TestParamInfo<bool>& info) {
                           return info.param ? std::string("BlueToRed") : std::string("RedToBlue");
                         });

// the chooser is on the dashboard as "Auto", lists the registered auto, and
// names it as its default.
TEST_F(ExampleRobotSimTest, TheChooserIsPublishedWithTheSetlistAsItsDefault) {
  RobotSim<Robot> sim;
  sim.loops(3);
  auto table = nt::NetworkTableInstance::GetDefault().GetTable("SmartDashboard")->GetSubTable("Auto");
  EXPECT_EQ(table->GetEntry("default").GetString(""), "Hub Rush");
  EXPECT_EQ(table->GetEntry("options").GetStringArray({}), std::vector<std::string>{"Hub Rush"});
}

// teleop cancels the running auto and the default command takes the
// drivetrain: with the sticks centered the robot stops where it is.
TEST_F(ExampleRobotSimTest, TeleopInterruptsTheAuto) {
  DriverStation::station(HAL_AllianceStationID_kBlue1);
  RobotSim<Robot> sim;
  sim.loops(10);
  DriverStation::autonomous();
  sim.seconds(0.5);
  ASSERT_TRUE(hub_rush()->is_scheduled());
  const frc::Pose2d moving = published_pose();
  EXPECT_GT(tempo_sim::distance(moving, kHubRushStart), 0.05) << "the auto drove";
  DriverStation::teleop();
  sim.loops(2);
  EXPECT_FALSE(hub_rush()->is_scheduled());
  const frc::Pose2d stopped = published_pose();
  sim.loops(25);
  EXPECT_LT(tempo_sim::distance(published_pose(), stopped), 1e-6)
      << "the default command holds the robot with the sticks centered";
}

// a disable in the middle of the auto stops the robot; the next autonomous
// period runs the same auto again from its start, and two complete runs end
// in the same place.
TEST_F(ExampleRobotSimTest, DisableMidAutoThenRerunTheSameAutoTwice) {
  DriverStation::station(HAL_AllianceStationID_kRed1);
  RobotSim<Robot> sim;
  sim.loops(10);
  DriverStation::autonomous();
  sim.seconds(0.4);
  ASSERT_TRUE(hub_rush()->is_scheduled());
  DriverStation::disable();
  sim.loops(2);
  EXPECT_FALSE(hub_rush()->is_scheduled()) << "the disable ended the auto";
  const frc::Pose2d halted = published_pose();
  sim.loops(25);
  EXPECT_LT(tempo_sim::distance(published_pose(), halted), 0.02)
      << "the robot keeps moving after the auto ended: from (" << halted.X().value() << ", "
      << halted.Y().value() << ") to (" << published_pose().X().value() << ", "
      << published_pose().Y().value() << ")";

  std::vector<frc::Pose2d> finals;
  for (int run = 0; run < 2; ++run) {
    DriverStation::autonomous();
    sim.loops(2);
    EXPECT_LT(tempo_sim::distance(published_pose(), tempo_sim::flip(kHubRushStart)), 0.15)
        << "run " << run << " starts from the route's start";
    ASSERT_TRUE(sim.until([] { return !hub_rush()->is_scheduled(); }, 15.0)) << "run " << run;
    finals.push_back(published_pose());
    DriverStation::disable();
    sim.loops(10);
  }
  EXPECT_LT(tempo_sim::distance(finals[0], tempo_sim::flip(kHubRushEnd)), kArrivalM);
  EXPECT_LT(tempo_sim::distance(finals[0], finals[1]), 1e-9) << "replay runs repeat exactly";
}

// constructing, running and destroying the robot leaves no thread behind:
// the planner's helpers are the same set on every cycle. Threads a robot ends
// may take a moment of wall time to exit, so each count is read once it has
// held still, within a deadline.
std::size_t settled_thread_count(std::optional<std::size_t> at_most) {
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
  std::size_t last = tempo_sim::thread_count();
  auto still_since = std::chrono::steady_clock::now();
  while (std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    const std::size_t now = tempo_sim::thread_count();
    if (now != last) {
      last = now;
      still_since = std::chrono::steady_clock::now();
      continue;
    }
    const bool held = std::chrono::steady_clock::now() - still_since >= std::chrono::milliseconds(300);
    if (held && (!at_most || now <= *at_most)) break;
  }
  return last;
}

TEST_F(ExampleRobotSimTest, RepeatedRobotLifetimesLeakNoThreads) {
  if (!tempo_sim::kCountsThreads) {
    GTEST_SKIP() << "threads are counted from /proc/self/task, which only Linux has";
  }
  std::optional<std::size_t> settled;
  for (int cycle = 0; cycle < 3; ++cycle) {
    {
      DriverStation::station(HAL_AllianceStationID_kBlue3);
      RobotSim<Robot> sim;
      sim.loops(10);
      DriverStation::autonomous();
      ASSERT_TRUE(sim.until([] { return hub_rush() && !hub_rush()->is_scheduled(); }, 15.0));
      DriverStation::disable();
      sim.loops(2);
    }
    tempo_sim::reset_process_state();
    const std::size_t threads = settled_thread_count(settled);
    if (settled) {
      EXPECT_EQ(threads, *settled) << "cycle " << cycle;
    } else {
      settled = threads;
    }
  }
}

}  // namespace
