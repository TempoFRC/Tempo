// a route that resets odometry rests until the pose getter shows the reset,
// for a getter that shows it some loops late, as one reading a once-per-loop
// state snapshot does. The route then drives from the reset pose, never from
// the pose read before it, on either alliance; the red route resets to the
// blue start mirrored. Mirrors python/robot_sim/test_team_style.py and
// rust/core/tests/delayed_pose_reset.rs.
#include "internal/AllianceSource.h"
#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <numbers>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "internal/DirectRuns.h"
#include "internal/DirectScheduler.h"
#include "setlist_harness.h"
#include "tempo/Tempo.h"
#include "geometry.h"

namespace {

class DelayedResetTest : public ::testing::Test {
protected:
    void TearDown() override { tempo::Tempo::reset_for_testing(); }
};

/// where odometry stood before the reset.
const tempo_test::Pose2d kStale{12.0, 12.0, 0.0};

struct Drive {
    /// the pose the route reset odometry to
    std::optional<tempo_test::Pose2d> reset_to;
    /// loops after the reset on which the route first commanded motion
    std::optional<int> moved_on;
    /// that first command
    tempo::detail::RobotSpeeds first;
};

/// run a blue route that resets odometry to (2, 2, 0) and drives to (8, 2)
/// on `alliance`, from the robot standing at `start`, its getter showing the
/// reset `late` loops after it was made.
Drive drive(tempo::Alliance alliance, const tempo_test::Pose2d& start, int late) {
    tempo::detail::RobotConfig config;
    config.robot_radius_m = 0.2;
    tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(setlist_test::kPack));
    tempo::Tempo::configure(config);
    tempo::detail::alliance_source_for_testing([alliance] { return alliance; });
    setlist_test::Harness harness;
    harness.place(start);
    Drive run;
    const tempo::detail::RouteIo io = harness.io();
    std::optional<int> since_reset;
    std::vector<tempo::detail::RobotSpeeds> written;
    tempo::Tempo::configure(
        [&since_reset, late, read = io.pose] {
            return since_reset && *since_reset >= late ? tempo_test::Pose2d(read()) : kStale;
        },
        [&since_reset, &run, reset = io.reset_pose](const tempo_test::Pose2d& at) {
            since_reset = 0;
            run.reset_to = at;
            reset(at);
        },
        &tempo_test::no_measured_speeds,
        [&written, out = io.output](const tempo_test::ChassisSpeeds& speeds) {
            written.push_back(speeds);
            out(speeds);
        },
        config);
    tempo::detail::set_drive_clock_for_testing(io.clock);
    auto route = tempo::Composer::start_at(2, 2, 0).origin_alliance(tempo::Alliance::Blue)
        .reset_odometry(true);
    route.limits(2.0, 6.0, 8.0).to(8.0, 2.0);
    route.start();
    for (int i = 0; i < 2000 && !run.moved_on; ++i) {
        written.clear();
        tempo::Tempo::update();
        for (const auto& speeds : written) {
            if (std::hypot(speeds.vx_mps, speeds.vy_mps) > 0.0 && since_reset) {
                run.moved_on = *since_reset;
                run.first = speeds;
                break;
            }
        }
        harness.advance();
        if (since_reset) ++*since_reset;
        // a build the start handed to a helper lands while the loop waits
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    tempo::Tempo::stop();
    tempo::detail::reset_direct_scheduler_for_testing();
    return run;
}

void expect_started_from_the_reset(tempo::Alliance alliance, const tempo_test::Pose2d& start,
                                   int late) {
    const Drive run = drive(alliance, start, late);
    const std::string which = std::string(alliance == tempo::Alliance::Red ? "red" : "blue") +
                              ", " + std::to_string(late) + " loops late";
    ASSERT_TRUE(run.reset_to.has_value()) << which << ": the route never reset odometry";
    EXPECT_NEAR(run.reset_to->x_m, start.x_m, 1e-9) << which;
    EXPECT_NEAR(run.reset_to->y_m, start.y_m, 1e-9) << which;
    EXPECT_NEAR(std::remainder(run.reset_to->heading_rad - start.heading_rad, 2 * std::numbers::pi), 0.0,
                1e-9)
        << which;
    ASSERT_TRUE(run.moved_on.has_value()) << which << ": the route never drove";
    EXPECT_GE(*run.moved_on, late) << which << ": it moved before the reset showed";
    // the first target lies straight ahead of the start on either alliance. A
    // plan from the stale pose heads off to the side.
    EXPECT_GT(run.first.vx_mps, 0.0) << which;
    EXPECT_NEAR(run.first.vy_mps, 0.0, 1e-3) << which;
}

TEST_F(DelayedResetTest, TheRouteRestsUntilTheResetShowsThenDrivesFromIt) {
    for (int late : {1, 2, 5}) {
        expect_started_from_the_reset(tempo::Alliance::Blue, {2.0, 2.0, 0.0}, late);
    }
}

TEST_F(DelayedResetTest, ARedRouteWaitsForTheResetToItsMirroredStart) {
    // the blue start (2, 2, 0) turned half a turn about the field's center (10, 10)
    for (int late : {2, 5}) {
        expect_started_from_the_reset(tempo::Alliance::Red, {18.0, 18.0, std::numbers::pi}, late);
    }
}

}  // namespace
