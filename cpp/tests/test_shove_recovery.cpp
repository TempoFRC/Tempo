#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>

#include "tempo/Tempo.h"
#include "tempo/sim/TempoSimulator.h"
#include "geometry.h"

// replanner shove recovery (C++ half). Drives the simulated robot down a
// straight cross-field run, kicks it 1.2 m sideways mid-run, and asserts the
// replanner notices, re-routes, and still finishes on target.
//
// the scenario constants here are the canonical scenario shared with the Rust
// core test (rust/core/tests/replanner_shove.rs) and the Java/Python
// wrapper tests; all four carry the same values.

namespace {

namespace fs = std::filesystem;

// canonical scenario
const Pose2d kStart{2.0, 5.0, 0.0};
const Translation2d kEnd{10.0, 5.0};
constexpr double kShoveAtS = 1.2;
constexpr double kShoveDx = 0.0;
constexpr double kShoveDy = 1.2;

tempo::TempoConfig test_config() {
    tempo::detail::RobotConfig c;
    c.robot_radius_m = 0.46;
    return c;
}

TEST(ShoveRecoveryTest, ReplannerRecoversFromMidRunShove) {
    auto pack = tempo::GamePack::load(fs::path(TEMPO_REPO_ROOT) / "tests" / "fixtures" / "planning" / "fields" / "rebuilt2026Legacy.toml");
    tempo::Tempo::use_game_pack_for_testing(std::move(pack));
    tempo::Tempo::configure(test_config());

    tempo::detail::TempoSimulator sim(
        kStart, kEnd, tempo::Alliance::Blue, std::nullopt, 0.0,
        tempo::detail::TempoSimulator::Shove{kShoveAtS, kShoveDx, kShoveDy});
    sim.run();

    const auto& frames = sim.frames();
    ASSERT_FALSE(frames.empty()) << "no frames recorded";

    const auto& last = frames.back();
    EXPECT_TRUE(last.complete) << "did not complete before the safety cap";
    EXPECT_LT(sim.duration_s(), 12.0) << "took too long: " << sim.duration_s() << "s";

    // the 1.2 m kick must register as a real tracking-error spike.
    EXPECT_GT(sim.max_tracking_error_m(), 0.5)
        << "shove never registered (max err " << sim.max_tracking_error_m() << "m)";

    // ...and the robot must re-converge and arrive on target.
    double final_dist = std::hypot(last.actual_pose.x_m - kEnd.x_m,
                                   last.actual_pose.y_m - kEnd.y_m);
    EXPECT_LT(final_dist, 0.15) << "final pose " << final_dist << "m from target";
    EXPECT_LT(last.tracking_error_m, 0.15)
        << "did not re-converge: " << last.tracking_error_m << "m";

    tempo::Tempo::reset_for_testing();
}

} // namespace
