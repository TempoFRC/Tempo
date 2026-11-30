// holds TempoSimulator's chassis step to the core's sim physics step: the
// field-frame golden trace (sim_physics.rs,
// field_frame_golden_trace_for_binding_simulators) and a tick by tick replay
// against a native session. The same trace is pinned in the Java and Python
// suites; regenerate them together with
// `cargo run -p tempo-core --example golden_sim_trace`.
#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>
#include <limits>
#include <numbers>

#include "tempo/Mirroring.h"
#include "tempo/Tempo.h"
#include "tempo/detail/Native.h"
#include "tempo/sim/TempoSimulator.h"
#include "geometry.h"

namespace {

// true pose after steps 10, 20, 30, 40 and 50.
constexpr double kFieldFrameGolden[5][3] = {
    {1.08723199816462213, 2.09788375462757859, 0.865676437651821673},
    {1.20723337788572360, 2.40254423070842638, 1.43396419197241887},
    {1.15400615602943368, 2.78374953172832829, 2.02967240622132827},
    {0.898561263951201172, 3.07778989265365510, 2.62909157618111333},
    {0.522281691299660178, 3.17770739131921687, 3.22901296938310800},
};

constexpr double kDt = 0.02;
constexpr double kLagS = 0.10;
constexpr double kClampMps2 = 6.0;

} // namespace

TEST(SimulatorChassis, StepReplaysTheFieldFrameGolden) {
    tempo::detail::SimChassis chassis;
    double x = 1.0, y = 2.0, h = 0.5;
    for (int step = 1; step <= 50; ++step) {
        chassis.step(2.0, 0.5, 3.0, h, kDt, kLagS, kClampMps2);
        x += chassis.vx * kDt;
        y += chassis.vy * kDt;
        h += chassis.omega * kDt;
        if (step % 10 == 0) {
            const double* golden = kFieldFrameGolden[step / 10 - 1];
            EXPECT_NEAR(x, golden[0], 1e-12) << "x, step " << step;
            EXPECT_NEAR(y, golden[1], 1e-12) << "y, step " << step;
            EXPECT_NEAR(h, golden[2], 1e-12) << "heading, step " << step;
        }
    }
}

TEST(SimulatorChassis, StepMatchesTheNativeSessionTickByTick) {
    const auto& sym = tempo::native::symbols();
    void* sim = sym.sim_physics_new(1.0, 2.0, 0.5, kDt, kLagS, kClampMps2, 0.0, 0.0, 0.0, 42);
    ASSERT_NE(sim, nullptr);
    tempo::detail::SimChassis chassis;
    double x = 1.0, y = 2.0, h = 0.5;
    double out[8] = {};
    for (int tick = 0; tick < 250; ++tick) {
        const double t = tick * 0.37;
        double vx = 3.0 * std::sin(t);
        const double vy = 2.0 * std::cos(1.3 * t);
        double omega = 4.0 * std::sin(0.7 * t);
        if (tick == 100) {
            vx = std::numeric_limits<double>::quiet_NaN();
            omega = std::numeric_limits<double>::infinity();
        }
        ASSERT_EQ(sym.sim_physics_step(sim, vx, vy, omega, out), 1);
        chassis.step(vx, vy, omega, h, kDt, kLagS, kClampMps2);
        x += chassis.vx * kDt;
        y += chassis.vy * kDt;
        h += chassis.omega * kDt;
        ASSERT_NEAR(out[0], x, 1e-12) << "x, tick " << tick;
        ASSERT_NEAR(out[1], y, 1e-12) << "y, tick " << tick;
        ASSERT_NEAR(out[2], h, 1e-12) << "heading, tick " << tick;
    }
    sym.sim_physics_free(sim);
}

// the red run starts at the blue start turned half a turn about the field
// center, facing pi, so it arrives only if the chassis turns each
// robot-relative command into the field frame at the live heading. Mirrors
// Java's AllianceFlipE2ETest.mirroredEndPointIsSymmetricAboutFieldCenter.
TEST(SimulatorChassis, ARedRunFromTheFlippedStartArrivesAtTheMirroredEnd) {
    tempo::detail::RobotConfig config;
    config.robot_radius_m = 0.46;
    tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::load(
        std::filesystem::path(TEMPO_REPO_ROOT) / "tests" / "fixtures" / "planning" / "fields"
        / "rebuilt2026Legacy.toml"));
    tempo::Tempo::configure(config);
    const auto center = Translation2d(GA::field_center(tempo::Tempo::pack()));
    const Pose2d red_start = tempo::Mirroring::flip(Pose2d{1.5, 4.03, 0.0}, center);
    const Translation2d red_end = tempo::Mirroring::flip(Translation2d{3.3, 4.03}, center);
    ASSERT_NEAR(std::abs(red_start.heading_rad), std::numbers::pi, 1e-12);

    tempo::detail::TempoSimulator sim(red_start, red_end, tempo::Alliance::Red);
    sim.run();
    const auto& last = sim.frames().back();
    const double miss =
        std::hypot(last.actual_pose.x_m - red_end.x_m, last.actual_pose.y_m - red_end.y_m);
    EXPECT_LT(miss, 0.15) << "the red run ended " << miss << " m from the mirrored end";
    tempo::Tempo::reset_for_testing();
}
