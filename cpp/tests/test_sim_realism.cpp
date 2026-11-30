#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>
#include <limits>
#include <stdexcept>

#include "tempo/Tempo.h"
#include "tempo/sim/TempoSimulator.h"
#include "geometry.h"

// realism mode (C++ half): seeded-deterministic, and inert unless
// with_realism(...) is called. Scenario = the canonical replanner shove run,
// shared with the Java/Python realism tests.

namespace {

namespace fs = std::filesystem;

const Pose2d kStart{2.0, 5.0, 0.0};
const Translation2d kEnd{10.0, 5.0};

tempo::TempoConfig test_config() {
    tempo::detail::RobotConfig c;
    c.robot_radius_m = 0.46;
    return c;
}

void configure_tempo() {
    auto pack = tempo::GamePack::load(
        fs::path(TEMPO_REPO_ROOT) / "tests" / "fixtures" / "planning" / "fields" / "rebuilt2026Legacy.toml");
    tempo::Tempo::use_game_pack_for_testing(std::move(pack));
    tempo::Tempo::configure(test_config());
}

void assert_frames_equal(const std::vector<tempo::detail::SimFrame>& a,
                         const std::vector<tempo::detail::SimFrame>& b) {
    ASSERT_EQ(a.size(), b.size()) << "frame counts differ";
    for (size_t i = 0; i < a.size(); ++i) {
        EXPECT_EQ(a[i].time_s, b[i].time_s) << "timeS @" << i;
        EXPECT_EQ(a[i].actual_pose.x_m, b[i].actual_pose.x_m) << "x @" << i;
        EXPECT_EQ(a[i].actual_pose.y_m, b[i].actual_pose.y_m) << "y @" << i;
        EXPECT_EQ(a[i].actual_pose.heading_rad, b[i].actual_pose.heading_rad) << "h @" << i;
        EXPECT_EQ(a[i].command.vx_mps, b[i].command.vx_mps) << "vx @" << i;
        EXPECT_EQ(a[i].command.vy_mps, b[i].command.vy_mps) << "vy @" << i;
        EXPECT_EQ(a[i].command.omega_rad_ps, b[i].command.omega_rad_ps) << "omega @" << i;
        EXPECT_EQ(a[i].tracking_error_m, b[i].tracking_error_m) << "trackErr @" << i;
        EXPECT_EQ(a[i].complete, b[i].complete) << "complete @" << i;
    }
}

TEST(SimRealismTest, NoneIsBitIdenticalToDefault) {
    configure_tempo();
    tempo::detail::TempoSimulator plain(kStart, kEnd, tempo::Alliance::Blue);
    plain.run();
    tempo::detail::TempoSimulator none_sim(kStart, kEnd, tempo::Alliance::Blue);
    none_sim.with_realism(tempo::Realism::none());
    none_sim.run();
    assert_frames_equal(plain.frames(), none_sim.frames());
    tempo::Tempo::reset_for_testing();
}

TEST(SimRealismTest, TypicalSeparatesReportedFromTrue) {
    configure_tempo();
    tempo::detail::TempoSimulator sim(kStart, kEnd, tempo::Alliance::Blue);
    sim.with_realism(tempo::Realism::typical());
    sim.run();
    double gap = std::hypot(sim.true_pose().x_m - GA::final_pose(sim).x_m,
                            sim.true_pose().y_m - GA::final_pose(sim).y_m);
    EXPECT_GT(gap, 0.0) << "odometry noise produced no reported-vs-true gap";
    tempo::Tempo::reset_for_testing();
}

TEST(SimRealismTest, SameSeedIsDeterministic) {
    configure_tempo();
    tempo::detail::TempoSimulator a(kStart, kEnd, tempo::Alliance::Blue);
    a.with_realism(tempo::Realism::typical());
    a.run();
    tempo::detail::TempoSimulator b(kStart, kEnd, tempo::Alliance::Blue);
    b.with_realism(tempo::Realism::typical());
    b.run();
    assert_frames_equal(a.frames(), b.frames());
    tempo::Tempo::reset_for_testing();
}

TEST(SimRealismTest, CompletesUnderTypicalRealism) {
    configure_tempo();
    tempo::detail::TempoSimulator sim(kStart, kEnd, tempo::Alliance::Blue);
    sim.with_realism(tempo::Realism::typical());
    sim.run();
    ASSERT_FALSE(sim.frames().empty());
    EXPECT_TRUE(sim.frames().back().complete) << "did not complete under realism";
    double err = std::hypot(sim.true_pose().x_m - kEnd.x_m, sim.true_pose().y_m - kEnd.y_m);
    // the follower clamps commanded speed to the path's max_velocity, so the PID
    // catch-up cannot exceed the drivetrain max. This synthetic sim's physics
    // free-speed exceeds the configured max_velocity, so the clamp binds and end
    // error under realism is ~0.48 m.
    EXPECT_LT(err, 0.55) << "true pose ended " << err << " m from target";
    tempo::Tempo::reset_for_testing();
}

TEST(SimRealismTest, NegativeParamsThrow) {
    EXPECT_THROW(tempo::Realism::none().motor_lag_tau(-0.1), std::invalid_argument);
    EXPECT_THROW(tempo::Realism::none().accel_limit(-1.0), std::invalid_argument);
    EXPECT_THROW(tempo::Realism::none().odometry_noise(-0.01, 0.0), std::invalid_argument);
    EXPECT_THROW(tempo::Realism::none().loop_jitter(-0.001), std::invalid_argument);
}

TEST(SimRealismTest, NonFiniteParamsThrow) {
    EXPECT_THROW(tempo::Realism::none().motor_lag_tau(std::nan("")), std::invalid_argument);
    EXPECT_THROW(tempo::Realism::none().accel_limit(std::numeric_limits<double>::infinity()),
                 std::invalid_argument);
    EXPECT_THROW(tempo::Realism::none().odometry_noise(0.0, std::nan("")), std::invalid_argument);
}

} // namespace
