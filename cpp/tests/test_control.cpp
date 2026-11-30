#include <gtest/gtest.h>
#include "test_access.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "tempo/Tempo.h"
#include "internal/ComposerAccess.h"
#include "geometry.h"

namespace {

// empty 20x20 field, straight-line driving, no obstacles.
constexpr const char* kPack = R"toml(
[meta]
name = "FollowTest"
year = 2026
schemaVersion = 1
tempoVersion = "^1.0"

[field]
lengthM = 20.0
widthM = 20.0
origin = "alwaysBlue"

[mirroring.alliance]
strategy = "centerRotate"
fieldCenterM = [10.0, 10.0]

[mirroring.naming]
allianceSwaps = []
symmetrySwaps = []
)toml";

constexpr double kTick = 0.02;
constexpr double kSafetyMax = 30.0;
const Pose2d kStart{5.0, 10.0, 0.0};
const Translation2d kTarget{13.0, 10.0};

class ControlTest : public ::testing::Test {
protected:
    void SetUp() override {
        tempo::detail::RobotConfig config;
        config.robot_radius_m = 0.2;
        tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(kPack));
        tempo::Tempo::configure(config);
    }
    void TearDown() override { tempo::Tempo::reset_for_testing(); }

    /// Reconfigure the active Tempo as a tank robot, keeping this file's pack.
    static void configure_as_tank() {
        tempo::detail::RobotConfig config;
        config.robot_radius_m = 0.2;
        config.drivetrain_type = tempo::DrivetrainType::Differential;
        config.track_width_m = 0.6;
        tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(kPack));
        tempo::Tempo::configure(config);
    }
};





TEST_F(ControlTest, DifferentialWithoutATrackWidthNamesTheTankConfig) {
    tempo::detail::RobotConfig config;
    config.robot_radius_m = 0.2;
    config.drivetrain_type = tempo::DrivetrainType::Differential;
    config.track_width_m = 0.0;
    tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(kPack));
    tempo::Tempo::configure(config);
    try {
        tempo::detail::ComposerAccess::new_runtime(
            tempo::Composer::start_at(kStart).origin_alliance(tempo::Alliance::Neutral)
                .control(tempo::Control::standard()).to(kTarget));
        FAIL() << "freeze accepted a differential route with no resolvable track width";
    } catch (const std::logic_error& error) {
        const std::string what = error.what();
        EXPECT_NE(what.find("TempoConfig::with_tank"), std::string::npos) << what;
        EXPECT_EQ(what.find("TempoConfig::tank()"), std::string::npos) << what;
    }
}

TEST_F(ControlTest, StandardResolvesAgainstTheConfiguredDrivetrain) {
    auto standard = tempo::Control::standard();
    auto filtered = GA::then_filter(standard, [](const auto& speeds) { return speeds; });
    EXPECT_EQ(standard.resolved_base(), tempo::Control::Base::Trajectory);
    configure_as_tank();
    EXPECT_EQ(standard.resolved_base(), tempo::Control::Base::Differential);
    EXPECT_EQ(filtered.resolved_base(), tempo::Control::Base::Differential);
}

TEST_F(ControlTest, HooksRemainExemptAndNativeBrakingStepsFromTheirOutput) {
    for (bool filtered : {false, true}) {
        int calls = 0;
        auto output = [&calls](const ChassisSpeeds& suggested) {
            return calls++ == 0 ? ChassisSpeeds{2, 0, 0} : suggested;
        };
        auto control = filtered
            ? tempo::Control::standard().then_filter(output)
            : tempo::Control::custom([&](const tempo::ControlContext& ctx) {
                return output(ChassisSpeeds(GA::suggested(ctx)));
            });
        auto route = tempo::Composer::start_at(kStart).limits(1, 1, 1).to(kTarget)
            .control(control).end_when([&] { return calls > 0; });
        auto runtime = tempo::detail::ComposerAccess::new_runtime(route);
        EXPECT_NEAR(GA::tick(*runtime, kStart, 0.0).vx_mps, 2.0, 1e-9);
        EXPECT_NEAR(GA::tick(*runtime, kStart, kTick).vx_mps, 1.98, 1e-9);
        EXPECT_EQ(calls, 1);
    }
}

struct RecordingFollower {
    int initialized = 0;
    int resets = 0;
    std::vector<bool> ended;
    std::vector<tempo::ControlContext> ticks;
};

TEST_F(ControlTest, ControllerFactoryIsLazyAndIsolatedAcrossLegsAndRuns) {
    std::vector<std::shared_ptr<RecordingFollower>> created;
    auto control = tempo::Control::custom([&] {
        auto record = std::make_shared<RecordingFollower>();
        created.push_back(record);
        tempo::PathFollower follower = [record](const tempo::ControlContext& ctx) {
            record->ticks.push_back(ctx);
            return ChassisSpeeds(GA::suggested(ctx));
        };
        follower.initialize = [record](const auto&) { ++record->initialized; };
        follower.reset = [record](const auto&) { ++record->resets; };
        follower.end = [record](bool interrupted) { record->ended.push_back(interrupted); };
        return follower;
    }).then_filter([](const ChassisSpeeds& command) { return command; });
    auto route = [&] {
        return tempo::detail::ComposerAccess::new_runtime(tempo::Composer::start_at(kStart)
            .origin_alliance(tempo::Alliance::Neutral).control(control)
            .to(Translation2d{9, 10}).to(Translation2d{13, 10}));
    };
    {
        auto first = route();
        auto second = route();
        first->warm();
        second->warm();
        EXPECT_TRUE(created.empty());
        GA::tick(*first, kStart, 10);
        GA::tick(*first, kStart, 10.02);
        GA::tick(*second, kStart, 20);
        ASSERT_EQ(created.size(), 2u);
        EXPECT_EQ(created[0]->initialized, 1);
        EXPECT_EQ(created[0]->ticks[0].dt_s, 0);
        EXPECT_NEAR(created[0]->ticks[1].dt_s, .02, 1e-9);
        first->notify_segment_arrived_by_tolerance(10.02);
        EXPECT_EQ(created[0]->ended, std::vector<bool>{false});
        GA::tick(*first, Pose2d{9, 10, 0}, 10.04);
        ASSERT_EQ(created.size(), 3u);
        first->cancel();
        first->cancel();
        EXPECT_EQ(created[2]->ended, std::vector<bool>{true});
        EXPECT_TRUE(created[1]->ended.empty());
    }
    EXPECT_EQ(created[1]->ended, std::vector<bool>{true});
}

TEST_F(ControlTest, ReactiveHeadingReachesCustomController) {
    std::vector<tempo::ControlContext> contexts;
    tempo::PathFollower follower = [&](const tempo::ControlContext& ctx) {
        contexts.push_back(ctx);
        return ChassisSpeeds(GA::suggested(ctx));
    };
    auto run = tempo::detail::ComposerAccess::new_runtime(tempo::Composer::start_at(kStart)
        .origin_alliance(tempo::Alliance::Neutral).to(kTarget)
        .aim_target([]() -> std::optional<double> { return 1.2; })
        .control(tempo::Control::custom(follower)));
    // the aim turns the setpoint from the planned heading onto its own within the
    // robot's angular acceleration limit, never past it
    for (int i = 0; i < 100; ++i) GA::tick(*run, kStart, i * 0.02);
    ASSERT_FALSE(contexts.empty());
    double previous = 0.0;
    for (const auto& context : contexts) {
        const double heading = GA::setpoint_pose(context).heading_rad;
        EXPECT_GE(heading, previous - 1e-12);
        EXPECT_LE(heading, 1.2 + 1e-9);
        previous = heading;
    }
    EXPECT_NEAR(previous, 1.2, 1e-9);
    EXPECT_NEAR(contexts.back().setpoint_omega_rad_ps, 0.0, 1e-9);
}

TEST_F(ControlTest, ReplansAndRebasesReachCustomController) {
    RecordingFollower record;
    tempo::PathFollower follower = [&](const tempo::ControlContext& ctx) {
        record.ticks.push_back(ctx);
        return ChassisSpeeds(GA::suggested(ctx));
    };
    follower.initialize = [&](const auto&) { ++record.initialized; };
    follower.reset = [&](const auto&) { ++record.resets; };
    auto run = tempo::detail::ComposerAccess::new_runtime(tempo::Composer::start_at(kStart)
        .origin_alliance(tempo::Alliance::Neutral).to(kTarget)
        .aim_target([]() -> std::optional<double> { return 1.2; })
        .control(tempo::Control::custom(follower)));
    GA::tick(*run, kStart, 0);
    ASSERT_EQ(record.ticks.size(), 1u);
    GA::tick(*run, Pose2d{5, 12, 0}, .02);
    EXPECT_GT(run->replans(), 0);
    EXPECT_EQ(record.resets, 1);
    EXPECT_DOUBLE_EQ(record.ticks[1].dt_s, 0);
    GA::tick(*run, Pose2d{5, 12, 0}, 10);
    EXPECT_EQ(record.resets, 2);
}

TEST_F(ControlTest, HoldsSuppressCallbacksAndResumptionResetsBeforeCompute) {
    tempo::detail::ControlSession session;
    int calls = 0;
    int resets = 0;
    std::vector<bool> ended;
    tempo::PathFollower follower = [&](const tempo::ControlContext& ctx) {
        ++calls;
        return ChassisSpeeds(GA::suggested(ctx));
    };
    follower.reset = [&](const auto&) { ++resets; };
    follower.end = [&](bool interrupted) { ended.push_back(interrupted); };
    auto control = tempo::Control::custom(follower);
    double reference[7] = {3, 4, 1.2, 1, 2, .4, 0};
    tempo::detail::RobotSpeeds suggested{2, 3, 4};
    auto compute = [&](double now, int status) {
        return session.compute(control, 0, kStart, now, now, suggested, reference, status);
    };
    EXPECT_EQ(compute(0, 0).vx_mps, 0);
    EXPECT_EQ(calls, 0);
    compute(.02, 1);
    EXPECT_EQ(compute(.04, 0).vx_mps, 0);
    EXPECT_EQ(calls, 1);
    auto cmd = compute(.06, 2);
    EXPECT_EQ(cmd.vx_mps, 0);
    EXPECT_EQ(cmd.vy_mps, 0);
    EXPECT_EQ(cmd.omega_rad_ps, 4);
    EXPECT_EQ(resets, 2);
    session.end(true);
    session.end(true);
    EXPECT_EQ(ended, std::vector<bool>{true});
}

TEST_F(ControlTest, ACoreStopWithNoReferenceIsSentAsSuggested) {
    tempo::detail::ControlSession session;
    int calls = 0;
    int resets = 0;
    tempo::PathFollower follower = [&](const tempo::ControlContext&) {
        ++calls;
        return ChassisSpeeds(0, 0, 0);
    };
    follower.reset = [&](const auto&) { ++resets; };
    auto control = tempo::Control::custom(follower);
    double reference[7] = {3, 4, 1.2, 1, 2, .4, 0};
    tempo::detail::RobotSpeeds suggested{2, 3, 4};
    auto compute = [&](double now, int status) {
        return session.compute(control, 0, kStart, now, now, suggested, reference, status);
    };
    compute(0, 1);
    auto cmd = compute(.02, 3);
    EXPECT_EQ(cmd.vx_mps, 2);
    EXPECT_EQ(cmd.vy_mps, 3);
    EXPECT_EQ(cmd.omega_rad_ps, 4);
    EXPECT_EQ(calls, 1);
    int before = resets;
    compute(.04, 1);
    EXPECT_EQ(resets, before + 1);
    session.end(true);
}

TEST_F(ControlTest, ControllerFailuresCancelAndEndExactlyOnce) {
    for (int fault = 0; fault < 4; ++fault) {
        std::vector<bool> ended;
        tempo::PathFollower follower = [fault](const tempo::ControlContext&) -> ChassisSpeeds {
            if (fault == 1) throw std::runtime_error("compute failure");
            return {std::numeric_limits<double>::quiet_NaN(), 0, 0};
        };
        follower.initialize = [fault](const auto&) {
            if (fault == 0) throw std::runtime_error("initialize failure");
        };
        follower.end = [&](bool interrupted) {
            ended.push_back(interrupted);
            if (fault == 3) throw std::runtime_error("end failure");
        };
        {
            auto run = tempo::detail::ComposerAccess::new_runtime(tempo::Composer::start_at(kStart)
                .origin_alliance(tempo::Alliance::Neutral).to(kTarget)
                .control(tempo::Control::custom(follower)));
            EXPECT_EQ(GA::tick(*run, kStart, 0).vx_mps, 0);
            ASSERT_TRUE(run->tick_fault().has_value());
            // an end() that throws as the failure ends the controller does not
            // replace the failure as the reason.
            EXPECT_EQ(run->tick_fault()->rfind("custom controller failed", 0), 0u)
                << *run->tick_fault();
            EXPECT_TRUE(run->is_complete(.02));
            EXPECT_EQ(GA::tick(*run, kStart, .02).vx_mps, 0);
        }
        EXPECT_EQ(ended, std::vector<bool>{true});
    }
}

TEST_F(ControlTest, CustomHooksAndFiltersRejectEmptyCallables) {
    EXPECT_THROW(tempo::Control::custom(tempo::PathFollower{}), std::invalid_argument);
    EXPECT_THROW(tempo::Control::custom(std::function<tempo::PathFollower()>{}), std::invalid_argument);
    EXPECT_THROW(GA::then_filter(tempo::Control::standard(), nullptr), std::invalid_argument);
}

struct RunResult {
    Pose2d final_pose;
    double duration_s;
};

// Drive the auto with a holonomic point-mass, replicating the wrapper's
// blocking-phase advance and tolerance-based completion (so time-insensitive
// followers, which never clock-complete, can finish).
RunResult run(tempo::TempoAuto& auto_, double tolerance_m) {
    Pose2d pose = kStart;
    double t = 0.0;
    while (!auto_.is_complete(t) && t < kSafetyMax) {
        auto cmd = GA::tick(auto_, pose, t);
        auto_.drain_pending_schedule_commands();

        auto phase = auto_.phase();
        if (phase == tempo::TempoAuto::Phase::PreBlocking ||
            phase == tempo::TempoAuto::Phase::PostBlocking) {
            auto_.drain_pending_blocking_commands();
            auto_.notify_blocking_done(t);
        } else if (phase == tempo::TempoAuto::Phase::Driving) {
            const tempo::detail::SegmentSpec* spec = auto_.current_segment_spec();
            if (spec) {
                double d = std::hypot(pose.x_m - spec->target.x_m, pose.y_m - spec->target.y_m);
                if (d <= tolerance_m) auto_.notify_segment_arrived_by_tolerance(t);
            }
        }

        double cos = std::cos(pose.heading_rad), sin = std::sin(pose.heading_rad);
        double fvx = cmd.vx_mps * cos - cmd.vy_mps * sin;
        double fvy = cmd.vx_mps * sin + cmd.vy_mps * cos;
        pose = Pose2d{pose.x_m + fvx * kTick, pose.y_m + fvy * kTick,
                             pose.heading_rad + cmd.omega_rad_ps * kTick};
        t += kTick;
    }
    return {pose, t};
}

double dist_to_target(const Pose2d& p) {
    return std::hypot(p.x_m - kTarget.x_m, p.y_m - kTarget.y_m);
}

TEST_F(ControlTest, ComposerStoresPerSegmentFollowMode) {
    auto auto_ = tempo::Composer::start_at(kStart)
                     .origin_alliance(tempo::Alliance::Neutral)
                     .to(Translation2d{9.0, 10.0})
                        .control(tempo::Control::standard())
                     .to(kTarget)
                        .control(tempo::Control::custom([](const auto& ctx) { return ChassisSpeeds(GA::suggested(ctx)); }))
                     | tempo::detail::new_runtime;
    const auto& segs = auto_->segments_view();
    EXPECT_EQ(segs[0].follow_mode.base(), tempo::Control::Base::Trajectory);
    EXPECT_FALSE(segs[0].follow_mode.hook());
    EXPECT_EQ(segs[1].follow_mode.base(), tempo::Control::Base::Trajectory);
    EXPECT_TRUE(segs[1].follow_mode.hook());
}

TEST_F(ControlTest, StandardReachesTarget) {
    auto auto_ = tempo::Composer::start_at(kStart)
                     .origin_alliance(tempo::Alliance::Neutral)
                     .to(kTarget)
                        .control(tempo::Control::standard())
                     | tempo::detail::new_runtime;
    RunResult r = run(*auto_, 0.1);
    EXPECT_LT(r.duration_s, kSafetyMax);
    EXPECT_LT(dist_to_target(r.final_pose), 0.15);
}







/// Tick `auto_` into DRIVING, so the segment accessors have a current segment
/// to answer about.
static std::unique_ptr<tempo::TempoAuto> into_driving(std::unique_ptr<tempo::TempoAuto> auto_) {
    for (int i = 0; i < 20 && auto_->phase() != tempo::TempoAuto::Phase::Driving; ++i) {
        GA::tick(*auto_, kStart, i * kTick);
        auto_->drain_pending_schedule_commands();
        if (auto_->phase() == tempo::TempoAuto::Phase::PreBlocking ||
            auto_->phase() == tempo::TempoAuto::Phase::PostBlocking) {
            auto_->drain_pending_blocking_commands();
            auto_->notify_blocking_done(i * kTick);
        }
    }
    return auto_;
}

/// Build a one-leg route on `control` and tick it into DRIVING.
static std::unique_ptr<tempo::TempoAuto> driving_leg(tempo::Control control) {
    return into_driving(tempo::Composer::start_at(kStart)
                            .origin_alliance(tempo::Alliance::Neutral)
                            .to(kTarget).control(std::move(control))
                        | tempo::detail::new_runtime);
}

TEST_F(ControlTest, HeadingCoupledLawsHaveNoDeterminateEndHeading) {
    // RAMSETE puts the chassis on the path tangent and never reads the
    // segment's rotation profile, so there is no authored heading for an arrival
    // check to be "within": asking for one parks the robot short of its target
    // forever. Holonomic standard control does track the baked profile.
    for (auto coupled : {tempo::Control::Base::Differential}) {
        auto leg = driving_leg(tempo::ControlTestAccess::of_base(coupled, 2.0, 0.6));
        EXPECT_FALSE(leg->current_target_heading_rad().has_value());
    }
    for (auto tracked : {tempo::Control::Base::Trajectory}) {
        auto leg = driving_leg(tempo::ControlTestAccess::of_base(tracked, 0.5));
        ASSERT_TRUE(leg->current_target_heading_rad().has_value());
        EXPECT_NEAR(*leg->current_target_heading_rad(), 0.0, 1e-9);
    }
}

TEST_F(ControlTest, ArrivalGateIgnoresHeadingOnlyForHeadingCoupledLaws) {
    // Exercise the rule through the runtime predicate.
    const Pose2d on_target_turned{
        kTarget.x_m, kTarget.y_m, -20.0 * std::numbers::pi / 180.0};
    const double trans_tol = tempo::Tempo::config().default_translation_tolerance_m;
    const double rot_tol = tempo::Tempo::config().default_rotation_tolerance_rad;

    auto differential = driving_leg(tempo::ControlTestAccess::of_base(tempo::Control::Base::Differential, 2.0, 0.6));
    EXPECT_TRUE(differential->arrived_by_tolerance(on_target_turned, trans_tol, rot_tol));

    auto trajectory = driving_leg(tempo::Control::standard());
    EXPECT_FALSE(trajectory->arrived_by_tolerance(on_target_turned, trans_tol, rot_tol));
}

TEST_F(ControlTest, ArrivalGateRefusesANonFinitePosition) {
    // a NaN coordinate compares false against the translation tolerance
    // either way round. The gate has to ask "within?", not "outside?": a leg
    // with no heading goal has no second check to stop one bad pose from
    // ending it.
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double trans_tol = tempo::Tempo::config().default_translation_tolerance_m;
    const double rot_tol = tempo::Tempo::config().default_rotation_tolerance_rad;
    auto differential = driving_leg(
        tempo::ControlTestAccess::of_base(tempo::Control::Base::Differential, 2.0, 0.6));
    auto face_travel = into_driving(tempo::Composer::start_at(kStart)
                                        .origin_alliance(tempo::Alliance::Neutral)
                                        .to(kTarget).facing_travel()
                                    | tempo::detail::new_runtime);
    for (const auto* leg : {differential.get(), face_travel.get()}) {
        ASSERT_EQ(leg->phase(), tempo::TempoAuto::Phase::Driving);
        ASSERT_FALSE(leg->current_target_heading_rad().has_value());
        EXPECT_TRUE(GA::arrived_by_tolerance(*leg, Pose2d{kTarget.x_m, kTarget.y_m, 0.0}, trans_tol, rot_tol));
        EXPECT_FALSE(GA::arrived_by_tolerance(*leg, Pose2d{nan, kTarget.y_m, 0.0}, trans_tol, rot_tol));
        EXPECT_FALSE(GA::arrived_by_tolerance(*leg, Pose2d{kTarget.x_m, nan, 0.0}, trans_tol, rot_tol));
        EXPECT_FALSE(GA::arrived_by_tolerance(*leg, Pose2d{nan, nan, nan}, trans_tol, rot_tol));
    }
}

TEST_F(ControlTest, CustomFollowerIsInvokedAndDrives) {
    int calls = 0;
    auto follower = [&calls](const tempo::ControlContext& ctx) {
        ++calls;
        double kp = 3.0;
        double fvx = ctx.setpoint_vx_mps + kp * (GA::setpoint_pose(ctx).x_m - GA::robot_pose(ctx).x_m);
        double fvy = ctx.setpoint_vy_mps + kp * (GA::setpoint_pose(ctx).y_m - GA::robot_pose(ctx).y_m);
        double h = GA::robot_pose(ctx).heading_rad;
        double rvx = fvx * std::cos(h) + fvy * std::sin(h);
        double rvy = -fvx * std::sin(h) + fvy * std::cos(h);
        return ChassisSpeeds{rvx, rvy, 0.0};
    };

    auto auto_ = tempo::Composer::start_at(kStart)
                     .origin_alliance(tempo::Alliance::Neutral)
                     .to(kTarget)
                        .control(tempo::Control::custom(follower))
                     | tempo::detail::new_runtime;
    RunResult r = run(*auto_, 0.1);
    EXPECT_GT(calls, 0);
    EXPECT_LT(dist_to_target(r.final_pose), 0.2);
}

TEST_F(ControlTest, FilteredFollowerEditsBuiltinAndReachesTarget) {
    int calls = 0;
    auto mode = tempo::Control::standard().then_filter(
        [&calls](const ChassisSpeeds& s) {
            ++calls;
            return ChassisSpeeds{s.vx.value() * 0.8, s.vy.value() * 0.8, s.omega.value()};
        });

    auto auto_ = tempo::Composer::start_at(kStart)
                     .origin_alliance(tempo::Alliance::Neutral)
                     .to(kTarget).control(mode)
                     | tempo::detail::new_runtime;
    RunResult r = run(*auto_, 0.1);
    EXPECT_GT(calls, 0);
    EXPECT_LT(dist_to_target(r.final_pose), 0.2);
}

TEST_F(ControlTest, SlewFilteredLegStopsAtTheTarget) {
    // the filter slews each component at 3 m/s^2, below the acceleration
    // limit of the default constraints this fixture configures, so the robot
    // reaches the target too fast to stop inside the 5 cm tolerance; the leg
    // drives it back and ends where the robot can stop
    ASSERT_GT(tempo::TrajectoryConstraints::defaults().max_acceleration_mps2, 3.0);
    double vx = 0.0, vy = 0.0;
    const double step = 3.0 * kTick;
    auto slew = [step](double& held, double wanted) {
        held += std::clamp(wanted - held, -step, step);
        return held;
    };
    auto mode = tempo::Control::standard().then_filter([&](const ChassisSpeeds& s) {
        return ChassisSpeeds{slew(vx, s.vx.value()), slew(vy, s.vy.value()), s.omega.value()};
    });
    auto auto_ = tempo::Composer::start_at(kStart)
                     .origin_alliance(tempo::Alliance::Neutral)
                     .to(kTarget).control(mode)
                     | tempo::detail::new_runtime;
    RunResult r = run(*auto_, 0.05);
    EXPECT_LT(r.duration_s, kSafetyMax);
    EXPECT_LE(dist_to_target(r.final_pose), 0.05 + 1e-9);
}

TEST_F(ControlTest, CustomLegPushingInsideItsToleranceArrivesAfterASecond) {
    // the controller keeps commanding 1.5 m/s into a wall 2 cm short of the
    // target, inside the 5 cm tolerance: too fast to stop there, so the leg
    // arrives once the robot has stayed inside the tolerance for a second
    auto auto_ = tempo::Composer::start_at(kStart)
                     .origin_alliance(tempo::Alliance::Neutral)
                     .to(kTarget)
                     .control(tempo::Control::custom([](const tempo::ControlContext&) {
                         return ChassisSpeeds{1.5, 0.0, 0.0};
                     }))
                     | tempo::detail::new_runtime;
    const double wall_x = kTarget.x_m - 0.02;
    Pose2d pose = kStart;
    double t = 0.0;
    double inside_s = -1.0;
    double arrived_s = -1.0;
    while (!auto_->is_complete(t) && t < kSafetyMax) {
        auto cmd = GA::tick(*auto_, pose, t);
        auto_->drain_pending_schedule_commands();
        const auto phase = auto_->phase();
        if (phase == tempo::TempoAuto::Phase::PreBlocking ||
            phase == tempo::TempoAuto::Phase::PostBlocking) {
            if (arrived_s < 0.0) arrived_s = t;
            auto_->drain_pending_blocking_commands();
            auto_->notify_blocking_done(t);
        } else if (phase == tempo::TempoAuto::Phase::Driving && dist_to_target(pose) <= 0.05) {
            if (inside_s < 0.0) inside_s = t;
            auto_->notify_segment_arrived_by_tolerance(t);
            if (auto_->phase() != tempo::TempoAuto::Phase::Driving && arrived_s < 0.0) {
                arrived_s = t;
            }
        }
        pose = Pose2d{std::min(pose.x_m + cmd.vx_mps * kTick, wall_x), pose.y_m, pose.heading_rad};
        t += kTick;
    }
    ASSERT_GE(inside_s, 0.0);
    ASSERT_GE(arrived_s, 0.0);
    EXPECT_GE(arrived_s - inside_s, 1.0 - 1e-9);
    EXPECT_LT(arrived_s - inside_s, 1.0 + 2 * kTick);
    EXPECT_LT(t - inside_s, 1.5);
}

TEST_F(ControlTest, CustomFollowerCanReadTempoCommand) {
    // forward Tempo's own command, shows tempo_command is in the context.
    auto mode = tempo::Control::custom(
        [](const tempo::ControlContext& ctx) { return ChassisSpeeds(GA::suggested(ctx)); });

    auto auto_ = tempo::Composer::start_at(kStart)
                     .origin_alliance(tempo::Alliance::Neutral)
                     .to(kTarget).control(mode)
                     | tempo::detail::new_runtime;
    RunResult r = run(*auto_, 0.1);
    EXPECT_LT(dist_to_target(r.final_pose), 0.15);
}

TEST_F(ControlTest, DifferentialNeverStrafesAndArrives) {
    auto auto_ = tempo::Composer::start_at(kStart)
                     .origin_alliance(tempo::Alliance::Neutral)
                     .to(kTarget)
                        .control(tempo::ControlTestAccess::of_base(tempo::Control::Base::Differential, 0.0, 0.6))
                     | tempo::detail::new_runtime;

    Pose2d pose = kStart;
    double t = 0.0;
    bool arrived = false;
    while (t < kSafetyMax) {
        auto cmd = GA::tick(*auto_, pose, t);
        auto_->drain_pending_schedule_commands();
        auto phase = auto_->phase();
        if (phase == tempo::TempoAuto::Phase::PreBlocking ||
            phase == tempo::TempoAuto::Phase::PostBlocking) {
            auto_->drain_pending_blocking_commands();
            auto_->notify_blocking_done(t);
        } else if (phase == tempo::TempoAuto::Phase::Driving) {
            EXPECT_DOUBLE_EQ(cmd.vy_mps, 0.0);  // tank never strafes
            if (dist_to_target(pose) <= 0.12) auto_->notify_segment_arrived_by_tolerance(t);
        }
        // Unicycle integration: forward along heading, turn by omega.
        double h = pose.heading_rad;
        pose = Pose2d{pose.x_m + cmd.vx_mps * std::cos(h) * kTick,
                             pose.y_m + cmd.vx_mps * std::sin(h) * kTick,
                             h + cmd.omega_rad_ps * kTick};
        if (auto_->is_complete(t)) {
            arrived = true;
            break;
        }
        t += kTick;
    }
    EXPECT_TRUE(arrived);
    EXPECT_LT(dist_to_target(pose), 0.15);
}

// a tank facing +x drives a leg to a point behind it backward: it never
// turns, stays on the line, and arrives with a negative speed on the way.
TEST_F(ControlTest, DifferentialBacksToAPointBehind) {
    const Translation2d behind{kStart.x_m - 3.0, kStart.y_m};
    auto auto_ = tempo::Composer::start_at(kStart)
                     .origin_alliance(tempo::Alliance::Neutral)
                     .to(behind)
                        .control(tempo::ControlTestAccess::of_base(tempo::Control::Base::Differential, 0.0, 0.6))
                     | tempo::detail::new_runtime;

    Pose2d pose = kStart;
    double t = 0.0;
    double slowest = 0.0;
    double off_line = 0.0;
    double turned = 0.0;
    bool arrived = false;
    while (t < kSafetyMax) {
        auto cmd = GA::tick(*auto_, pose, t);
        auto_->drain_pending_schedule_commands();
        auto phase = auto_->phase();
        if (phase == tempo::TempoAuto::Phase::PreBlocking ||
            phase == tempo::TempoAuto::Phase::PostBlocking) {
            auto_->drain_pending_blocking_commands();
            auto_->notify_blocking_done(t);
        }
        slowest = std::min(slowest, cmd.vx_mps);
        double h = pose.heading_rad;
        pose = Pose2d{pose.x_m + cmd.vx_mps * std::cos(h) * kTick,
                      pose.y_m + cmd.vx_mps * std::sin(h) * kTick,
                      h + cmd.omega_rad_ps * kTick};
        off_line = std::max(off_line, std::abs(pose.y_m - kStart.y_m));
        turned = std::max(turned, std::abs(std::remainder(pose.heading_rad, 2.0 * std::numbers::pi)));
        if (auto_->is_complete(t)) {
            arrived = true;
            break;
        }
        t += kTick;
    }
    EXPECT_TRUE(arrived);
    EXPECT_LT(std::hypot(pose.x_m - behind.x_m, pose.y_m - behind.y_m), 0.15);
    EXPECT_LT(slowest, -1.0);
    EXPECT_LT(off_line, 0.02);
    EXPECT_LT(turned, 0.02);
}

TEST_F(ControlTest, MixedFollowersInOneAutoBothArrive) {
    auto auto_ = tempo::Composer::start_at(kStart)
                     .origin_alliance(tempo::Alliance::Neutral)
                     .to(Translation2d{9.0, 10.0})
                        .control(tempo::Control::standard())
                     .to(kTarget)
                        .control(tempo::Control::custom([](const auto& ctx) { return ChassisSpeeds(GA::suggested(ctx)); }))
                     | tempo::detail::new_runtime;
    RunResult r = run(*auto_, 0.1);
    EXPECT_TRUE(auto_->is_complete(r.duration_s));
    EXPECT_LT(dist_to_target(r.final_pose), 0.2);
}

TEST_F(ControlTest, StraightCurveStyleRunsAndArrives) {
    auto auto_ = tempo::Composer::start_at(kStart)
                     .origin_alliance(tempo::Alliance::Neutral)
                     .to(kTarget)
                        .curve(tempo::CurveStyle::Straight)
                     | tempo::detail::new_runtime;
    RunResult r = run(*auto_, 0.1);
    EXPECT_LT(dist_to_target(r.final_pose), 0.15);
}

TEST_F(ControlTest, UntilTriggerEndsSegmentEarly) {
    bool stop = false;
    const Translation2d kFar{18.0, 10.0};  // ~13 m from kStart
    auto auto_ = tempo::Composer::start_at(kStart)
                     .origin_alliance(tempo::Alliance::Neutral)
                     .to(kFar)
                        .end_when([&stop]() { return stop; })
                     | tempo::detail::new_runtime;

    Pose2d pose = kStart;
    double t = 0.0;
    bool completed = false;
    while (t < kSafetyMax) {
        auto cmd = GA::tick(*auto_, pose, t);
        auto_->drain_pending_schedule_commands();
        auto phase = auto_->phase();
        if (phase == tempo::TempoAuto::Phase::PreBlocking ||
            phase == tempo::TempoAuto::Phase::PostBlocking) {
            auto_->drain_pending_blocking_commands();
            auto_->notify_blocking_done(t);
        }
        if (t >= 0.4) stop = true;  // sensor "event" fires
        double cos = std::cos(pose.heading_rad), sin = std::sin(pose.heading_rad);
        double fvx = cmd.vx_mps * cos - cmd.vy_mps * sin;
        double fvy = cmd.vx_mps * sin + cmd.vy_mps * cos;
        pose = Pose2d{pose.x_m + fvx * kTick, pose.y_m + fvy * kTick,
                             pose.heading_rad + cmd.omega_rad_ps * kTick};
        if (auto_->is_complete(t)) { completed = true; break; }
        t += kTick;
    }
    EXPECT_TRUE(completed);
    EXPECT_LT(t, 2.0);
    EXPECT_GT(std::hypot(pose.x_m - kFar.x_m, pose.y_m - kFar.y_m), 5.0);
}

TEST_F(ControlTest, LifecycleCancellationCannotReturnStaleOutput) {
    for (bool in_initialize : {false, true}) {
        tempo::TempoAuto* owner = nullptr;
        std::vector<bool> ended;
        tempo::PathFollower follower{
            [&](const auto&) {
                owner->cancel();
                return ChassisSpeeds{5, 0, 0};
            },
            [&](const auto&) { if (in_initialize) owner->cancel(); },
            [&](bool interrupted) { ended.push_back(interrupted); }
        };
        auto run = tempo::Composer::start_at(kStart)
            .origin_alliance(tempo::Alliance::Neutral)
            .to(kTarget).control(tempo::Control::custom(follower))
            | tempo::detail::new_runtime;
        owner = run.get();
        const auto command = GA::tick(*run, kStart, 0);
        EXPECT_DOUBLE_EQ(command.vx_mps, 0);
        EXPECT_DOUBLE_EQ(command.vy_mps, 0);
        EXPECT_DOUBLE_EQ(command.omega_rad_ps, 0);
        EXPECT_TRUE(run->is_complete(0));
        run.reset();
        EXPECT_EQ(ended, std::vector<bool>{true});
    }
}

TEST_F(ControlTest, FactoryCancellationDisposesWithoutStartingController) {
    for (bool filtered : {false, true}) {
        for (bool end_throws : {false, true}) {
            SCOPED_TRACE(::testing::Message() << "filtered=" << filtered
                << ", end_throws=" << end_throws);
            tempo::TempoAuto* owner = nullptr;
            RecordingFollower record;
            int factory_calls = 0;
            int filter_calls = 0;
            auto control = tempo::Control::custom([&] {
                ++factory_calls;
                owner->cancel();
                tempo::PathFollower follower = [&](const tempo::ControlContext& ctx) {
                    record.ticks.push_back(ctx);
                    return ChassisSpeeds{5, 1, 2};
                };
                follower.initialize = [&](const auto&) { ++record.initialized; };
                follower.reset = [&](const auto&) { ++record.resets; };
                follower.end = [&](bool interrupted) {
                    record.ended.push_back(interrupted);
                    owner->cancel();
                    if (end_throws) throw std::runtime_error("acquired cleanup failure");
                };
                return follower;
            });
            if (filtered) {
                control = GA::then_filter(control, [&](const auto& command) {
                    ++filter_calls;
                    return command;
                });
            }
            {
                auto run = tempo::Composer::start_at(kStart)
                    .origin_alliance(tempo::Alliance::Neutral)
                    .to(kTarget).control(control)
                    | tempo::detail::new_runtime;
                owner = run.get();
                const auto command = GA::tick(*run, kStart, 0);
                EXPECT_DOUBLE_EQ(command.vx_mps, 0);
                EXPECT_DOUBLE_EQ(command.vy_mps, 0);
                EXPECT_DOUBLE_EQ(command.omega_rad_ps, 0);
                EXPECT_TRUE(run->is_complete(0));
                EXPECT_EQ(record.initialized, 0);
                EXPECT_EQ(record.resets, 0);
                EXPECT_TRUE(record.ticks.empty());
                EXPECT_EQ(record.ended, std::vector<bool>{true});
                EXPECT_EQ(filter_calls, 0);
                EXPECT_EQ(run->tick_fault().has_value(), end_throws);
                const auto next_command = GA::tick(*run, kStart, .02);
                EXPECT_DOUBLE_EQ(next_command.vx_mps, 0);
                EXPECT_DOUBLE_EQ(next_command.vy_mps, 0);
                EXPECT_DOUBLE_EQ(next_command.omega_rad_ps, 0);
                run->cancel();
            }
            EXPECT_EQ(factory_calls, 1);
            EXPECT_EQ(record.ended, std::vector<bool>{true});
        }
    }
}

TEST_F(ControlTest, SessionCanRestartAfterFactoryAcquisitionIsEnded) {
    for (bool interrupted : {false, true}) {
        std::vector<std::shared_ptr<RecordingFollower>> created;
        tempo::detail::ControlSession session;
        auto control = tempo::Control::custom([&] {
            auto record = std::make_shared<RecordingFollower>();
            created.push_back(record);
            if (created.size() == 1) session.end(interrupted);
            tempo::PathFollower follower = [record](const tempo::ControlContext& ctx) {
                record->ticks.push_back(ctx);
                return ChassisSpeeds(GA::suggested(ctx));
            };
            follower.initialize = [record](const auto&) { ++record->initialized; };
            follower.end = [record](bool ended_interrupted) {
                record->ended.push_back(ended_interrupted);
            };
            return follower;
        });
        double reference[7] = {3, 4, 1.2, 1, 2, .4, 0};
        tempo::detail::RobotSpeeds suggested{2, 3, 4};
        session.end(true);
        const auto command = session.compute(control, 0, kStart, 0, 0, suggested, reference, 1);
        EXPECT_DOUBLE_EQ(command.vx_mps, 0);
        EXPECT_DOUBLE_EQ(command.vy_mps, 0);
        EXPECT_DOUBLE_EQ(command.omega_rad_ps, 0);
        EXPECT_EQ(created[0]->initialized, 0);
        EXPECT_TRUE(created[0]->ticks.empty());
        EXPECT_EQ(created[0]->ended, std::vector<bool>{true});
        EXPECT_EQ(session.active_leg(), -1);
        const auto restarted = session.compute(control, 0, kStart, .02, .02, suggested, reference, 1);
        EXPECT_DOUBLE_EQ(restarted.vx_mps, suggested.vx_mps);
        EXPECT_DOUBLE_EQ(restarted.vy_mps, suggested.vy_mps);
        EXPECT_DOUBLE_EQ(restarted.omega_rad_ps, suggested.omega_rad_ps);
        ASSERT_EQ(created.size(), 2u);
        EXPECT_EQ(created[1]->initialized, 1);
        ASSERT_EQ(created[1]->ticks.size(), 1u);
        EXPECT_DOUBLE_EQ(created[1]->ticks[0].dt_s, 0);
        session.end(false);
        session.end(true);
        EXPECT_EQ(created[0]->ended, std::vector<bool>{true});
        EXPECT_EQ(created[1]->ended, std::vector<bool>{false});
    }
}

// a leg ended outside a tick, by an arrival, a failure notification or a
// cancel, ends its custom controller there. An end() that throws cancels the run
// and latches "custom controller cleanup failed"; nothing reaches the caller.
// Java's ControlLifecycleTest and Python's test_control_lifecycle.py run the
// same case.
TEST_F(ControlTest, ControllerEndThatThrowsOutsideATickCancelsTheRunQuietly) {
    enum class Trigger { Failure, Cancel };
    for (const auto [trigger, interrupted] :
         {std::pair{Trigger::Failure, true}, std::pair{Trigger::Cancel, true}}) {
        std::vector<bool> ended;
        int initialized = 0;
        tempo::PathFollower follower = [](const tempo::ControlContext& ctx) {
            return ChassisSpeeds(GA::suggested(ctx));
        };
        follower.initialize = [&](const tempo::ControlContext&) { ++initialized; };
        follower.end = [&](bool was_interrupted) {
            ended.push_back(was_interrupted);
            throw std::runtime_error("cleanup failed");
        };
        {
            auto run = tempo::detail::ComposerAccess::new_runtime(tempo::Composer::start_at(kStart)
                .origin_alliance(tempo::Alliance::Neutral).to(kTarget)
                .control(tempo::Control::custom(follower)));
            GA::tick(*run, kStart, 0);
            ASSERT_EQ(initialized, 1);
            switch (trigger) {
                case Trigger::Failure: EXPECT_NO_THROW(run->notify_segment_failed(.02)); break;
                case Trigger::Cancel: EXPECT_NO_THROW(run->cancel()); break;
            }
            EXPECT_EQ(ended, std::vector<bool>{interrupted});
            ASSERT_TRUE(run->tick_fault().has_value());
            EXPECT_EQ(run->tick_fault()->rfind("custom controller cleanup failed", 0), 0u)
                << *run->tick_fault();
            EXPECT_NE(run->tick_fault()->find("cleanup failed", 32), std::string::npos)
                << *run->tick_fault();
            EXPECT_TRUE(run->is_complete(.02));
            const auto command = GA::tick(*run, kStart, .04);
            EXPECT_EQ(command.vx_mps, 0);
            EXPECT_EQ(command.vy_mps, 0);
            EXPECT_EQ(command.omega_rad_ps, 0);
        }
        EXPECT_EQ(ended, std::vector<bool>{interrupted});
    }
}

// the last leg has arrived, so the run ends done with the reason latched and
// nothing thrown, wherever its controller's end() ran. Mirrors Python's
// test_a_controller_end_that_raises_after_the_last_leg_arrived_keeps_the_run.
TEST_F(ControlTest, ControllerEndThatThrowsAfterTheLastLegArrivedKeepsTheRun) {
    for (const bool on_core_tick : {false, true}) {
        SCOPED_TRACE(on_core_tick ? "on the core's own tick" : "as the wrapper reports it");
        std::vector<bool> ended;
        tempo::PathFollower follower = [](const tempo::ControlContext& ctx) {
            return ChassisSpeeds(GA::suggested(ctx));
        };
        follower.end = [&](bool was_interrupted) {
            ended.push_back(was_interrupted);
            throw std::runtime_error("cleanup failed");
        };
        auto run = tempo::detail::ComposerAccess::new_runtime(tempo::Composer::start_at(kStart)
            .origin_alliance(tempo::Alliance::Neutral).to(kTarget)
            .control(tempo::Control::custom(follower)));
        GA::tick(*run, kStart, 0);
        const Pose2d there{kTarget.x_m, kTarget.y_m, 0.0};
        if (on_core_tick) {
            tempo::detail::ComposerAccess::arrive_in_core(*run, .02);
            GA::tick(*run, there, .04);
        } else {
            EXPECT_NO_THROW(run->notify_segment_arrived_by_tolerance(.02));
        }
        EXPECT_EQ(ended, std::vector<bool>{false});
        ASSERT_TRUE(run->tick_fault().has_value());
        EXPECT_EQ(run->tick_fault()->rfind("custom controller cleanup failed", 0), 0u)
            << *run->tick_fault();
        EXPECT_FALSE(tempo::detail::ComposerAccess::drive_faulted(*run));
        GA::tick(*run, there, .06);
        EXPECT_EQ(run->phase(), tempo::TempoAuto::Phase::Done);
    }
}

// a robot that tracks the reference 15 cm to one side stops closing on the target
// on a custom-controlled leg, which the core ends as a stall: failed, so the
// controller's end() throwing stops the run.
TEST_F(ControlTest, ControllerEndThatThrowsOnALastLegThatFailedStopsTheRun) {
    Pose2d reference = kStart;
    tempo::PathFollower follower = [&reference](const tempo::ControlContext& ctx) {
        reference = Pose2d(GA::setpoint_pose(ctx));
        return ChassisSpeeds(GA::suggested(ctx));
    };
    follower.end = [](bool) { throw std::runtime_error("cleanup failed"); };
    auto run = tempo::detail::ComposerAccess::new_runtime(tempo::Composer::start_at(kStart)
        .origin_alliance(tempo::Alliance::Neutral).to(kTarget)
        .control(tempo::Control::custom(follower)));
    for (int loop = 0; loop < 3000 && !run->tick_fault(); ++loop) {
        const Pose2d beside{reference.x_m, reference.y_m + 0.15, reference.heading_rad};
        GA::tick(*run, beside, loop * .02);
    }
    ASSERT_TRUE(run->tick_fault().has_value());
    EXPECT_EQ(run->failed_segment_indices(), std::vector<int>{0});
    EXPECT_TRUE(tempo::detail::ComposerAccess::drive_faulted(*run));
    EXPECT_EQ(run->phase(), tempo::TempoAuto::Phase::Cancelled);
}

// a leg on the trajectory clock settles 20 cm from a target the robot is held
// off, so it ends missed without failing: the run goes on to done with the
// reason latched.
TEST_F(ControlTest, ControllerEndThatThrowsOnAMissedLastLegKeepsTheRun) {
    using Phase = tempo::TempoAuto::Phase;
    tempo::TempoAuto* owner = nullptr;
    tempo::PathFollower follower = [](const tempo::ControlContext& ctx) {
        return ChassisSpeeds(GA::suggested(ctx));
    };
    follower.end = [&owner](bool) {
        if (owner->phase() != Phase::Driving) throw std::runtime_error("cleanup failed");
    };
    const auto control = tempo::Control::custom(follower);
    auto run = tempo::detail::ComposerAccess::new_runtime(tempo::Composer::start_at(kStart)
        .origin_alliance(tempo::Alliance::Neutral).to(kTarget));
    owner = run.get();
    const Pose2d held{kTarget.x_m + 0.2, kTarget.y_m, kStart.heading_rad};
    GA::tick(*run, held, 0);
    for (int loop = 1; loop < 3000 && !run->tick_fault(); ++loop) {
        if (run->phase() == Phase::Driving) {
            tempo::detail::ComposerAccess::attach_controller(*run, control, held, loop * .02);
        }
        GA::tick(*run, held, loop * .02);
    }
    ASSERT_TRUE(run->tick_fault().has_value());
    EXPECT_EQ(run->tick_fault()->rfind("custom controller cleanup failed", 0), 0u)
        << *run->tick_fault();
    EXPECT_EQ(run->missed_segment_indices(), std::vector<int>{0});
    EXPECT_TRUE(run->failed_segment_indices().empty());
    EXPECT_FALSE(tempo::detail::ComposerAccess::drive_faulted(*run));
    GA::tick(*run, held, 70.0);
    EXPECT_EQ(run->phase(), Phase::Done);
}

// a pause ahead of the last leg leaves the core waiting with its index already on
// that leg, which has not driven, so the controller's end() throwing there stops
// the run.
TEST_F(ControlTest, ControllerEndThatThrowsAheadOfAPauseBeforeTheLastLegStopsTheRun) {
    using Phase = tempo::TempoAuto::Phase;
    tempo::TempoAuto* owner = nullptr;
    std::optional<Phase> ended_in;
    int ended_on = -1;
    tempo::PathFollower follower = [](const tempo::ControlContext& ctx) {
        return ChassisSpeeds(GA::suggested(ctx));
    };
    follower.end = [&](bool) {
        ended_in = owner->phase();
        ended_on = owner->current_segment();
        throw std::runtime_error("cleanup failed");
    };
    auto run = tempo::detail::ComposerAccess::new_runtime(tempo::Composer::start_at(kStart)
        .origin_alliance(tempo::Alliance::Neutral)
        .to(kTarget).control(tempo::Control::custom(follower))
        .arrival(tempo::Arrival::pause(1.0))
        .to(Translation2d{kTarget.x_m, kTarget.y_m + 2.0}));
    owner = run.get();
    GA::tick(*run, kStart, 0);
    tempo::detail::ComposerAccess::arrive_in_core(*run, .02);
    GA::tick(*run, Pose2d{kTarget.x_m, kTarget.y_m, 0.0}, .04);
    ASSERT_TRUE(run->tick_fault().has_value());
    ASSERT_TRUE(ended_in.has_value());
    EXPECT_EQ(*ended_in, Phase::Waiting);
    EXPECT_EQ(ended_on, 1);
    EXPECT_TRUE(tempo::detail::ComposerAccess::drive_faulted(*run));
    EXPECT_EQ(run->phase(), Phase::Cancelled);
}

// destroying a run is its close: it ends the driving leg's custom controller
// and frees the core. An end() that throws there cannot escape the destructor,
// and a leg already ended at its arrival is not ended again. Java's
// ControlLifecycleTest and Python's test_control_lifecycle.py close a run that
// stays readable and check the phase and reason it keeps; a destroyed C++ run
// has nothing left to read.
TEST_F(ControlTest, DestroyingARunEndsTheDrivingLegsControllerQuietly) {
    using Phase = tempo::TempoAuto::Phase;
    struct Case { bool finished; bool end_throws; Phase before; };
    for (const Case c : {Case{false, true, Phase::Driving}, Case{false, false, Phase::Driving},
                         Case{true, false, Phase::Done}, Case{true, true, Phase::Done}}) {
        std::vector<bool> ended;
        int initialized = 0;
        tempo::PathFollower follower = [](const tempo::ControlContext& ctx) {
            return ChassisSpeeds(GA::suggested(ctx));
        };
        follower.initialize = [&](const tempo::ControlContext&) { ++initialized; };
        follower.end = [&, end_throws = c.end_throws](bool was_interrupted) {
            ended.push_back(was_interrupted);
            if (end_throws) throw std::runtime_error("cleanup failed");
        };
        auto run = tempo::detail::ComposerAccess::new_runtime(tempo::Composer::start_at(kStart)
            .origin_alliance(tempo::Alliance::Neutral).to(kTarget)
            .control(tempo::Control::custom(follower)));
        GA::tick(*run, kStart, 0);
        ASSERT_EQ(initialized, 1);
        if (c.finished) {
            run->notify_segment_arrived_by_tolerance(.02);
            GA::tick(*run, Pose2d{kTarget.x_m, kTarget.y_m, 0.0}, .04);
            EXPECT_EQ(ended, std::vector<bool>{false});
            EXPECT_EQ(run->tick_fault().has_value(), c.end_throws);
        }
        EXPECT_EQ(run->phase(), c.before);
        run.reset();
        EXPECT_EQ(ended, std::vector<bool>{!c.finished});
    }
}

// the core refusing a tick ends the controller; an end() that throws there
// leaves the refusal as the run's reason, as Java's
// nativeFailureEndsTheActiveControllerImmediately and Python's
// test_native_failure_ends_active_controller_before_raising check.
TEST_F(ControlTest, NativeFailureEndsActiveControllerImmediately) {
    std::optional<std::string> refusal;
    for (const bool end_throws : {false, true}) {
        std::vector<bool> ended;
        tempo::PathFollower follower{
            [](const auto& ctx) { return ChassisSpeeds(GA::suggested(ctx)); },
            [](const auto&) {},
            [&, end_throws](bool interrupted) {
                ended.push_back(interrupted);
                if (end_throws) throw std::runtime_error("cleanup failed");
            }
        };
        auto run = tempo::Composer::start_at(kStart)
            .origin_alliance(tempo::Alliance::Neutral)
            .to(kTarget).control(tempo::Control::custom(follower))
            | tempo::detail::new_runtime;
        GA::tick(*run, kStart, 0);
        tempo::TempoAutoTestAccess::fault_next_tick(*run);
        const auto command = GA::tick(*run, kStart, .02);
        EXPECT_DOUBLE_EQ(command.vx_mps, 0);
        EXPECT_DOUBLE_EQ(command.vy_mps, 0);
        EXPECT_DOUBLE_EQ(command.omega_rad_ps, 0);
        EXPECT_TRUE(run->is_complete(.02));
        EXPECT_EQ(ended, std::vector<bool>{true});
        ASSERT_TRUE(run->tick_fault().has_value());
        EXPECT_NE(run->tick_fault()->rfind("custom controller", 0), 0u) << *run->tick_fault();
        if (end_throws) {
            EXPECT_EQ(run->tick_fault(), refusal);
        } else {
            refusal = run->tick_fault();
        }
        run.reset();
        EXPECT_EQ(ended, std::vector<bool>{true});
    }
}

// an end_when that throws in a direct tick ends the active controller,
// interrupted, before the exception reaches the caller, as Java's and Python's
// runtimes end theirs. What the end hook recorded is read inside the catch, so
// an end on a later tick or at destruction does not satisfy it.
TEST_F(ControlTest, ThrowingEndWhenEndsActiveControllerBeforeItReachesTheCaller) {
    std::vector<bool> ended;
    int computed = 0;
    tempo::PathFollower follower{
        [&](const auto& ctx) {
            ++computed;
            return ChassisSpeeds(GA::suggested(ctx));
        },
        [](const auto&) {},
        [&](bool interrupted) { ended.push_back(interrupted); }
    };
    bool throw_next = false;
    auto run = tempo::Composer::start_at(kStart)
        .origin_alliance(tempo::Alliance::Neutral)
        .to(kTarget).control(tempo::Control::custom(follower))
        .end_when([&] {
            if (throw_next) {
                throw_next = false;
                throw std::runtime_error("beam break read failed");
            }
            return false;
        })
        | tempo::detail::new_runtime;
    GA::tick(*run, kStart, 0);
    GA::tick(*run, kStart, kTick);
    ASSERT_GT(computed, 0) << "the controller must be driving before end_when throws";
    ASSERT_TRUE(ended.empty());

    throw_next = true;
    std::vector<bool> ended_at_throw;
    bool caught = false;
    try {
        GA::tick(*run, kStart, 2 * kTick);
    } catch (const std::runtime_error& error) {
        caught = true;
        ended_at_throw = ended;
        EXPECT_STREQ(error.what(), "beam break read failed");
    }
    ASSERT_TRUE(caught);
    EXPECT_EQ(ended_at_throw, std::vector<bool>{true});
    EXPECT_FALSE(run->tick_fault().has_value());
    const int computed_at_throw = computed;
    const auto command = GA::tick(*run, kStart, 3 * kTick);
    EXPECT_DOUBLE_EQ(command.vx_mps, 0);
    EXPECT_DOUBLE_EQ(command.vy_mps, 0);
    EXPECT_DOUBLE_EQ(command.omega_rad_ps, 0);
    EXPECT_EQ(computed, computed_at_throw);
    run.reset();
    EXPECT_EQ(ended, std::vector<bool>{true});
}

} // namespace
