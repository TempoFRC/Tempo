// Composer::preplan_ahead pre-generates upcoming planning units while the robot
// drives the current one. It is a pure latency optimization: a routine driven with
// pre-generation on must reach the same place, the same way, as with it off. These
// tests drive identical multi-segment autos both ways through the real native
// replanner and assert the driving is transparent.

#include <gtest/gtest.h>

#include <cmath>

#include "tempo/Tempo.h"
#include "internal/ComposerAccess.h"
#include "geometry.h"

namespace {

constexpr const char* kPack = R"toml(
[meta]
name = "P"
year = 2026
version = 1

[field]
lengthM = 16.0
widthM = 8.0
origin = "alwaysBlue"
symmetry = "none"
)toml";

constexpr double kVmax = 4.0;
constexpr double kAmax = 3.0;

class PreplanTest : public ::testing::Test {
protected:
    void SetUp() override {
        tempo::detail::RobotConfig config;
        config.constraints = {kVmax, kAmax, kAmax, 0.0, 0.0};
        config.robot_radius_m = 0.3;
        tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(kPack));
        tempo::Tempo::configure(config);
    }
    void TearDown() override { tempo::Tempo::reset_for_testing(); }
};

// a four-leg, STOP-bounded route so every leg is its own planning unit.
std::unique_ptr<tempo::TempoAuto> route(int preplan_ahead) {
    return tempo::Composer::start_at(Pose2d{1.0, 4.0, 0.0})
        .origin_alliance(tempo::Alliance::Blue)
        .preplan_ahead(preplan_ahead)
        
            .limits({kVmax, kAmax, kAmax, 0.0, 0.0})
            .arrival(tempo::Arrival::Stop())
        .to(Translation2d{4.0, 4.0})
        .to(Translation2d{7.0, 4.0})
        .to(Translation2d{10.0, 4.0})
        | tempo::detail::new_runtime;
}

struct DriveResult {
    double x, y, duration;
};

DriveResult drive(tempo::TempoAuto& a) {
    Pose2d pose{1.0, 4.0, 0.0};
    const double tick_s = 0.02;
    double t = 0.0;
    while (t <= 40.0 && !a.is_complete(t)) {
        auto cmd = GA::tick(a, pose, t);
        if (a.phase() == tempo::TempoAuto::Phase::PreBlocking ||
            a.phase() == tempo::TempoAuto::Phase::PostBlocking) {
            a.drain_pending_blocking_commands();
            a.notify_blocking_done(t);
            continue;
        }
        const double c = std::cos(pose.heading_rad);
        const double s = std::sin(pose.heading_rad);
        pose = Pose2d{pose.x_m + (cmd.vx_mps * c - cmd.vy_mps * s) * tick_s,
                             pose.y_m + (cmd.vx_mps * s + cmd.vy_mps * c) * tick_s,
                             pose.heading_rad + cmd.omega_rad_ps * tick_s};
        t += tick_s;
    }
    a.cancel();
    return {pose.x_m, pose.y_m, t};
}

TEST_F(PreplanTest, TransparentToDriving) {
    auto off_auto = route(0);
    DriveResult off = drive(*off_auto);
    auto on_auto = route(2);
    DriveResult on = drive(*on_auto);

    EXPECT_LT(std::hypot(off.x - 10.0, off.y - 4.0), 0.15) << "preplan-off missed target";
    EXPECT_LT(std::hypot(on.x - 10.0, on.y - 4.0), 0.15) << "preplan-on missed target";
    // pre-generation must not change where or how the robot drives.
    EXPECT_NEAR(off.x, on.x, 0.05) << "final X diverged with pre-generation on";
    EXPECT_NEAR(off.y, on.y, 0.05) << "final Y diverged with pre-generation on";
    EXPECT_NEAR(off.duration, on.duration, 0.30) << "duration diverged with pre-generation on";
}

TEST_F(PreplanTest, ExposedAndClamped) {
    EXPECT_EQ(route(0)->preplan_ahead(), 0);
    EXPECT_EQ(route(2)->preplan_ahead(), 2);
    EXPECT_EQ(route(-5)->preplan_ahead(), 0);  // negative clamps to 0
}

TEST_F(PreplanTest, SurvivesManyUnitsAhead) {
    auto a = route(10);  // deeper than the route is long, must be harmless
    DriveResult r = drive(*a);
    EXPECT_LT(std::hypot(r.x - 10.0, r.y - 4.0), 0.15) << "deep pre-generation broke the route";
}

}  // namespace
