#include <gtest/gtest.h>

#include <cmath>
#include <string>

#include "test_access.h"

#include "tempo/Tempo.h"
#include "internal/ComposerAccess.h"
#include "geometry.h"

// C++ parity: Paths, Field, SimRun/SimAssert, and the
// TempoAuto trim (wedged/expected_pose/planned_path/progress).

namespace {

constexpr const char* kPack = R"toml(
[meta]
name = "Running auto surfaces"
year = 2026
schemaVersion = 1
tempoVersion = "^1.0"
[field]
lengthM = 20.0
widthM = 16.0
origin = "alwaysBlue"

[[field.zones]]
id = "midZone"
type = "rectangle"
minM = [8.0, 6.0]
maxM = [12.0, 10.0]

[mirroring.alliance]
strategy = "centerRotate"
fieldCenterM = [10.0, 8.0]
[mirroring.naming]
allianceSwaps = []
symmetrySwaps = []
)toml";

class RunningAutoTest : public ::testing::Test {
protected:
    void SetUp() override {
        tempo::detail::RobotConfig config;
        config.robot_radius_m = 0.4;
        tempo::Tempo::configure(config);
        tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(kPack));
    }
    void TearDown() override { tempo::Tempo::reset_for_testing(); }
};

TEST_F(RunningAutoTest, FieldIsOneNounOverThePack) {
    EXPECT_DOUBLE_EQ(tempo::Field::length(), 20.0);
    EXPECT_DOUBLE_EQ(tempo::Field::width(), 16.0);
    EXPECT_DOUBLE_EQ(GA::field_center(tempo::Tempo::pack()).x_m, 10.0);
    EXPECT_TRUE(tempo::Field::contains("midZone", Translation2d{10.0, 8.0}));
    EXPECT_FALSE(tempo::Field::contains("midZone", Translation2d{1.0, 1.0}));
    Translation2d mirrored = tempo::Field::mirror(Translation2d{2.0, 8.0});
    EXPECT_NEAR(mirrored.x_m, 18.0, 1e-9);
    EXPECT_NEAR(mirrored.y_m, 8.0, 1e-9);
}

TEST_F(RunningAutoTest, SimRunDrivesTheWholeRouteAndSimAssertBounds) {
    auto route = [] {
        return tempo::Composer::start_at(2.0, 8.0, 0.0)
            .origin_alliance(tempo::Alliance::Neutral)
            .to(Translation2d{6.0, 8.0});
    };
    tempo::SimRun run = tempo::SimRun::of(route());
    run.go();
    EXPECT_GT(run.duration_s(), 0.5);
    EXPECT_LT(std::hypot(GA::final_pose(run).x_m - 6.0, GA::final_pose(run).y_m - 8.0), 0.5);
    EXPECT_LT(run.max_error_m(), 0.5) << "perfect robot should track tightly";

    EXPECT_NO_THROW(tempo::SimAssert::that(route())
                        .finishes_within(30.0)
                        .stays_within(1.0)
                        .ends_within(0.5)
                        .check());
    EXPECT_THROW(tempo::SimAssert::that(route()).finishes_within(0.1).check(),
                 std::runtime_error);
}

TEST_F(RunningAutoTest, AFailedPhysicsStepFailsTheRunInsteadOfRepeatingATick) {
    // the core reports 0 from tempo_sim_physics_step only after a panic inside
    // the step, which leaves the output buffer holding the previous tick. Java
    // and Python fail the run on the same status.
    EXPECT_NO_THROW(tempo::SimRunTestAccess::require_stepped(1));
    try {
        tempo::SimRunTestAccess::require_stepped(0);
        FAIL() << "a failed physics step was accepted as a completed tick";
    } catch (const std::runtime_error& failure) {
        EXPECT_EQ(std::string(failure.what()).rfind("tempo: sim physics step failed: ", 0), 0u)
            << failure.what();
    }
}

TEST_F(RunningAutoTest, ProgressAndPlannedPathReadTheRunningAuto) {
    auto auto_ = tempo::detail::ComposerAccess::new_runtime(
        tempo::Composer::start_at(2.0, 8.0, 0.0)
            .origin_alliance(tempo::Alliance::Neutral)
            .to(Translation2d{6.0, 8.0}));
    Pose2d pose{2.0, 8.0, 0.0};
    double t = 0.0;
    for (int i = 0; i < 50 && auto_->phase() != tempo::TempoAuto::Phase::Driving; ++i) {
        GA::tick(*auto_, pose, t);
        if (auto_->phase() == tempo::TempoAuto::Phase::PreBlocking ||
            auto_->phase() == tempo::TempoAuto::Phase::PostBlocking) {
            auto_->drain_pending_blocking_commands();
            auto_->notify_blocking_done(t);
        }
        t += 0.02;
    }
    ASSERT_EQ(auto_->phase(), tempo::TempoAuto::Phase::Driving);
    EXPECT_FALSE(auto_->wedged());
    tempo::TempoAuto::Progress progress = auto_->progress(t);
    EXPECT_EQ(progress.leg, 0);
    EXPECT_EQ(progress.of, 1);
    EXPECT_FALSE(GA::planned_path(*auto_).empty());
    EXPECT_TRUE(GA::expected_pose(*auto_, t).has_value());
}

} // namespace

namespace {

TEST_F(RunningAutoTest, ApplyGainsChangesTheLiveCorrection) {
    auto auto_ = tempo::detail::ComposerAccess::new_runtime(
        tempo::Composer::start_at(2.0, 8.0, 0.0)
            .origin_alliance(tempo::Alliance::Neutral)
            .to(Translation2d{12.0, 8.0}));
    Pose2d pose{2.0, 8.0, 0.0};
    double t = 0.0;
    for (int i = 0; i < 50 && auto_->phase() != tempo::TempoAuto::Phase::Driving; ++i) {
        GA::tick(*auto_, pose, t);
        if (auto_->phase() == tempo::TempoAuto::Phase::PreBlocking ||
            auto_->phase() == tempo::TempoAuto::Phase::PostBlocking) {
            auto_->drain_pending_blocking_commands();
            auto_->notify_blocking_done(t);
        }
        t += 0.02;
    }
    ASSERT_EQ(auto_->phase(), tempo::TempoAuto::Phase::Driving);
    // off-path pose: with PID active the command corrects toward the path.
    Pose2d off{3.0, 8.5, 0.0};
    auto with_pid = GA::tick(*auto_, off, t + 0.2);
    tempo::FollowerGains zeroed;
    zeroed.translation = {0.0, 0.0, 0.0};
    zeroed.rotation = {0.0, 0.0, 0.0};
    auto_->apply_gains(zeroed);
    auto without_pid = GA::tick(*auto_, off, t + 0.22);
    EXPECT_GT(std::abs(with_pid.vy_mps - without_pid.vy_mps), 1e-6)
        << "zeroing the PID live must change the correction";
}

TEST_F(RunningAutoTest, AShovedAutoReportsItsReplans) {
    auto auto_ = tempo::detail::ComposerAccess::new_runtime(
        tempo::Composer::start_at(2.0, 8.0, 0.0)
            .origin_alliance(tempo::Alliance::Neutral)
            .to(Translation2d{12.0, 8.0}));
    Pose2d pose{2.0, 8.0, 0.0};
    double t = 0.0;
    for (int i = 0; i < 50 && auto_->phase() != tempo::TempoAuto::Phase::Driving; ++i) {
        GA::tick(*auto_, pose, t);
        if (auto_->phase() == tempo::TempoAuto::Phase::PreBlocking ||
            auto_->phase() == tempo::TempoAuto::Phase::PostBlocking) {
            auto_->drain_pending_blocking_commands();
            auto_->notify_blocking_done(t);
        }
        t += 0.02;
    }
    ASSERT_EQ(auto_->phase(), tempo::TempoAuto::Phase::Driving);
    EXPECT_EQ(auto_->replans(), 0);
    EXPECT_FALSE(auto_->last_replan_at().has_value());

    for (int i = 0; i < 10; ++i) {
        auto cmd = GA::tick(*auto_, pose, t);
        pose = Pose2d{pose.x_m + cmd.vx_mps * 0.02,
                             pose.y_m + cmd.vy_mps * 0.02, pose.heading_rad};
        t += 0.02;
    }
    pose = Pose2d{pose.x_m, pose.y_m + 2.0, pose.heading_rad};  // the shove
    for (int i = 0; i < 30; ++i) {
        auto cmd = GA::tick(*auto_, pose, t);
        pose = Pose2d{pose.x_m + cmd.vx_mps * 0.02,
                             pose.y_m + cmd.vy_mps * 0.02, pose.heading_rad};
        t += 0.02;
    }
    EXPECT_GE(auto_->replans(), 1) << "a 2 m shove must trigger a replan";
    EXPECT_TRUE(auto_->last_replan_at().has_value());
    EXPECT_FALSE(auto_->replan_failed()) << "success must not latch the failure flag";
}

}  // namespace
