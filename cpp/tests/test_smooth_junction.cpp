// Junction::smooth carries velocity through the waypoint (the documented
// velocity_fraction * min(maxV) semantics) instead of stopping and replanning
// from rest. End-to-end through the real native replanner.

#include <gtest/gtest.h>

#include <cmath>

#include "tempo/Tempo.h"
#include "internal/ComposerAccess.h"
#include "geometry.h"

namespace {

constexpr const char* kPack = R"toml(
[meta]
name = "J"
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

class SmoothJunctionTest : public ::testing::Test {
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

struct RunResult {
    double duration_s;
    double min_mid_speed;  // speed low-point between x=4 and x=8 (junction at x=6)
};

// drives (1,4) -> (6,4) -> (11,4), leaving the first leg by `exit_junction`.
RunResult run_two_leg_auto(const std::function<void(tempo::Composer&)>& exit_junction) {
    auto composer = tempo::Composer::start_at(Pose2d{1.0, 4.0, 0.0});
    composer.origin_alliance(tempo::Alliance::Blue)
            .limits({kVmax, kAmax, kAmax, 0.0, 0.0})
            .to(Translation2d{6.0, 4.0});
    // the junction is authored on the leg it leaves; the next to(...) carries it
    // on as that segment's entry junction.
    exit_junction(composer);
    composer.to(Translation2d{11.0, 4.0});
    auto auto_ = tempo::detail::ComposerAccess::new_runtime(composer);

    Pose2d pose{1.0, 4.0, 0.0};
    const double tick_s = 0.02;
    double min_mid_speed = 1e9;
    double t = 0.0;
    while (t <= 30.0 && !auto_->is_complete(t)) {
        auto cmd = GA::tick(*auto_, pose, t);
        if (auto_->phase() == tempo::TempoAuto::Phase::PreBlocking ||
            auto_->phase() == tempo::TempoAuto::Phase::PostBlocking) {
            auto_->drain_pending_blocking_commands();
            auto_->notify_blocking_done(t);
            continue;
        }
        if (pose.x_m >= 4.0 && pose.x_m <= 8.0) {
            min_mid_speed = std::min(min_mid_speed, std::hypot(cmd.vx_mps, cmd.vy_mps));
        }
        const double c = std::cos(pose.heading_rad);
        const double s = std::sin(pose.heading_rad);
        pose = Pose2d{pose.x_m + (cmd.vx_mps * c - cmd.vy_mps * s) * tick_s,
                             pose.y_m + (cmd.vx_mps * s + cmd.vy_mps * c) * tick_s,
                             pose.heading_rad + cmd.omega_rad_ps * tick_s};
        t += tick_s;
    }
    EXPECT_TRUE(auto_->is_complete(t)) << "auto never completed";
    EXPECT_LT(std::abs(pose.x_m - 11.0), 0.15) << "missed final target x";
    EXPECT_LT(std::abs(pose.y_m - 4.0), 0.15) << "missed final target y";
    auto_->cancel();
    return {t, min_mid_speed};
}

TEST_F(SmoothJunctionTest, SmoothCarriesVelocityThroughWaypoint) {
    RunResult r = run_two_leg_auto([](tempo::Composer& c) { c.arrival(tempo::Arrival::through(1.0)); });
    // smooth(1.0) = carry min(maxV) fully through the junction: the robot must
    // never drop anywhere near rest around x=6.
    EXPECT_GT(r.min_mid_speed, 3.0)
        << "speed dropped at the junction - Smooth is behaving like Stop";
    // 10 m with one flow-through junction: near the 3.83 s kinematic optimum,
    // far under the ~5.2 s stop-at-waypoint time.
    EXPECT_LT(r.duration_s, 4.6) << "junction stop suspected";
}

TEST_F(SmoothJunctionTest, StopStillStops) {
    RunResult r = run_two_leg_auto([](tempo::Composer& c) { c.arrival(tempo::Arrival::Stop()); });
    EXPECT_LT(r.min_mid_speed, 0.5)
        << "Stop junction should brake to rest at the waypoint";
}

// Lowest commanded speed within 1.5 m of `corner` while driving `points`
// with smooth(1.0) junctions.
double min_speed_near(const std::vector<Translation2d>& points, const Translation2d& corner) {
    auto composer = tempo::Composer::start_at(
        Pose2d{points[0].x_m, points[0].y_m, 0.0});
    composer.origin_alliance(tempo::Alliance::Blue)
            .limits({kVmax, kAmax, kAmax, 0.0, 0.0})
            .arrival(tempo::Arrival::through(1.0));
    for (std::size_t i = 1; i < points.size(); ++i) {
        composer.to(points[i]);
    }
    auto auto_ = tempo::detail::ComposerAccess::new_runtime(composer);

    Pose2d pose{points[0].x_m, points[0].y_m, 0.0};
    const double tick_s = 0.02;
    double lowest = 1e9;
    double t = 0.0;
    while (t <= 30.0 && !auto_->is_complete(t)) {
        auto cmd = GA::tick(*auto_, pose, t);
        if (auto_->phase() == tempo::TempoAuto::Phase::PreBlocking ||
            auto_->phase() == tempo::TempoAuto::Phase::PostBlocking) {
            auto_->drain_pending_blocking_commands();
            auto_->notify_blocking_done(t);
            continue;
        }
        if (std::hypot(pose.x_m - corner.x_m, pose.y_m - corner.y_m) < 1.5) {
            lowest = std::min(lowest, std::hypot(cmd.vx_mps, cmd.vy_mps));
        }
        const double c = std::cos(pose.heading_rad);
        const double s = std::sin(pose.heading_rad);
        pose = Pose2d{pose.x_m + (cmd.vx_mps * c - cmd.vy_mps * s) * tick_s,
                             pose.y_m + (cmd.vx_mps * s + cmd.vy_mps * c) * tick_s,
                             pose.heading_rad + cmd.omega_rad_ps * tick_s};
        t += tick_s;
    }
    EXPECT_TRUE(auto_->is_complete(t)) << "auto never completed";
    auto_->cancel();
    return lowest;
}

TEST_F(SmoothJunctionTest, RightAngleCornersOnAnArc) {
    // a merged group arcs through the 90-degree corner as a single spline,
    // the robot slows but does not stop. The cos-clamp applies only at
    // group boundaries (entry/exit velocity), not at interior vias.
    const Translation2d corner{8.0, 4.0};
    double lowest = min_speed_near({{2.0, 4.0}, corner, {8.0, 7.0}}, corner);
    EXPECT_GT(lowest, 0.5) << "merged spline should not stop at interior via";
    EXPECT_LT(lowest, 3.5) << "speed should still be reduced at a 90-degree bend";
}

TEST_F(SmoothJunctionTest, ShallowAngleCarriesPartialVelocity) {
    // ~26 degree bend: cos = 0.89 -> carry ~3.6 m/s.
    const Translation2d corner{8.0, 4.0};
    double lowest = min_speed_near({{2.0, 4.0}, corner, {14.0, 7.0}}, corner);
    EXPECT_GT(lowest, 2.0) << "shallow bend should flow through";
}

TEST_F(SmoothJunctionTest, SmoothRunMergesIntoOneFlowingPlan) {
    // smooth(1.0) with identical constraints/heading merges both legs into one
    // via-point build. Duration must be well under the stop-and-restart time,
    // and the mid-section speed must stay high.
    RunResult r = run_two_leg_auto([](tempo::Composer& c) { c.arrival(tempo::Arrival::through(1.0)); });
    EXPECT_LT(r.duration_s, 4.2)
        << "merged plan should finish faster than stop-and-restart (~5.2s)";
    EXPECT_GT(r.min_mid_speed, 3.5)
        << "merged flow-through should carry high speed through the junction";
}

TEST_F(SmoothJunctionTest, UnmergeableSegmentsKeepPerSegmentBehavior) {
    // a blocking run_before on the second segment prevents the merge:
    // can_merge(0,1) returns false because cur.run_before is non-empty.
    // the command handle must be surfaced via drain_pending_blocking_commands,
    // and the robot still reaches the final target.
    void* cmd = reinterpret_cast<void*>(0xDEADBEEF);

    auto auto_ = tempo::Composer::start_at(Pose2d{1.0, 4.0, 0.0})
                     .origin_alliance(tempo::Alliance::Blue)
                     
                        .limits({kVmax, kAmax, kAmax, 0.0, 0.0})
                        .arrival(tempo::Arrival::through(1.0))
                     .to(Translation2d{6.0, 4.0})
                     .to(Translation2d{11.0, 4.0})
                        .run_before(cmd)
                     | tempo::detail::new_runtime;

    Pose2d pose{1.0, 4.0, 0.0};
    const double tick_s = 0.02;
    double t = 0.0;
    bool saw_cmd = false;

    while (t <= 30.0 && !auto_->is_complete(t)) {
        GA::tick(*auto_, pose, t);
        if (auto_->phase() == tempo::TempoAuto::Phase::PreBlocking) {
            auto blocking = auto_->drain_pending_blocking_commands();
            for (auto h : blocking) {
                if (h == cmd) saw_cmd = true;
            }
            auto_->notify_blocking_done(t);
            continue;
        }
        if (auto_->phase() == tempo::TempoAuto::Phase::PostBlocking) {
            auto_->drain_pending_blocking_commands();
            auto_->notify_blocking_done(t);
            continue;
        }
        if (auto_->phase() != tempo::TempoAuto::Phase::Driving) {
            t += tick_s;
            continue;
        }
        const auto cmd_speeds = GA::tick(*auto_, pose, t);
        const double c = std::cos(pose.heading_rad);
        const double s_r = std::sin(pose.heading_rad);
        pose = Pose2d{
            pose.x_m + (cmd_speeds.vx_mps * c - cmd_speeds.vy_mps * s_r) * tick_s,
            pose.y_m + (cmd_speeds.vx_mps * s_r + cmd_speeds.vy_mps * c) * tick_s,
            pose.heading_rad + cmd_speeds.omega_rad_ps * tick_s};
        t += tick_s;
    }

    EXPECT_TRUE(saw_cmd) << "run_before command handle was not surfaced";
    EXPECT_LT(std::abs(pose.x_m - 11.0), 0.15) << "missed final target x";
    EXPECT_LT(std::abs(pose.y_m - 4.0), 0.15) << "missed final target y";
    auto_->cancel();
}

TEST_F(SmoothJunctionTest, ToleranceArrivalDoesNotTerminateMergedGroupAtInteriorVia) {
    // route (2,4)->(8,4)->(8,7): straight-then-turn, merged group.
    // the adapter fires notify_segment_arrived_by_tolerance when within 0.30 m
    // of current_segment_target(). For interior vias the robot passes through
    // the via closely but the group must not end; only the final target (8,7)
    // should trigger completion. Tracks lowest speed within 1.5 m of the corner.
    auto auto_ = tempo::Composer::start_at(Pose2d{2.0, 4.0, 0.0})
                     .origin_alliance(tempo::Alliance::Blue)
                     
                        .limits({kVmax, kAmax, kAmax, 0.0, 0.0})
                        .arrival(tempo::Arrival::through(1.0))
                     .to(Translation2d{8.0, 4.0})
                     .to(Translation2d{8.0, 7.0})
                     | tempo::detail::new_runtime;

    const Translation2d corner{8.0, 4.0};
    Pose2d pose{2.0, 4.0, 0.0};
    const double tick_s = 0.02;
    double t = 0.0;
    double lowest_near_corner = 1e9;

    while (t <= 30.0 && !auto_->is_complete(t)) {
        // tick first, then adapter actions.
        auto cmd = GA::tick(*auto_, pose, t);

        if (auto_->phase() == tempo::TempoAuto::Phase::PreBlocking ||
            auto_->phase() == tempo::TempoAuto::Phase::PostBlocking) {
            auto_->drain_pending_blocking_commands();
            auto_->notify_blocking_done(t);
            continue;
        }

        if (auto_->phase() == tempo::TempoAuto::Phase::Driving) {
            // Adapter mimic: notify by tolerance when within 0.30 m of current target.
            auto target_opt = GA::current_segment_target(*auto_);
            if (target_opt) {
                double dist = std::hypot(pose.x_m - target_opt->x_m, pose.y_m - target_opt->y_m);
                if (dist < 0.30) {
                    auto_->notify_segment_arrived_by_tolerance(t);
                }
            }

            if (std::hypot(pose.x_m - corner.x_m, pose.y_m - corner.y_m) < 1.5) {
                lowest_near_corner = std::min(lowest_near_corner,
                                              std::hypot(cmd.vx_mps, cmd.vy_mps));
            }

            const double c = std::cos(pose.heading_rad);
            const double s_r = std::sin(pose.heading_rad);
            pose = Pose2d{
                pose.x_m + (cmd.vx_mps * c - cmd.vy_mps * s_r) * tick_s,
                pose.y_m + (cmd.vx_mps * s_r + cmd.vy_mps * c) * tick_s,
                pose.heading_rad + cmd.omega_rad_ps * tick_s};
        }
        t += tick_s;
    }

    EXPECT_TRUE(auto_->is_complete(t)) << "auto never completed";
    // the group must have run to its FINAL target (8,7), not stopped at (8,4).
    EXPECT_GT(lowest_near_corner, 0.5)
        << "robot stopped at interior via: tolerance guard not working";
    EXPECT_LT(std::abs(pose.x_m - 8.0), 0.35) << "missed final target x";
    EXPECT_LT(std::abs(pose.y_m - 7.0), 0.35) << "missed final target y";
    auto_->cancel();
}

TEST_F(SmoothJunctionTest, SmoothRunDuringFiresAfterViaCrossed) {
    // run_during on the second segment of a merged group fires once that
    // segment's interior via is crossed (vias_passed advances), not at
    // group start.
    void* cmd1 = reinterpret_cast<void*>(0x1);
    void* cmd2 = reinterpret_cast<void*>(0x2);

    auto auto_ = tempo::Composer::start_at(Pose2d{1.0, 4.0, 0.0})
                     .origin_alliance(tempo::Alliance::Blue)
                     
                        .limits({kVmax, kAmax, kAmax, 0.0, 0.0})
                        .arrival(tempo::Arrival::through(1.0))
                     .to(Translation2d{6.0, 4.0})
                        .run(0, 1, cmd1)
                     .to(Translation2d{11.0, 4.0})
                        .run(0, 1, cmd2)
                     | tempo::detail::new_runtime;

    Pose2d pose{1.0, 4.0, 0.0};
    const double tick_s = 0.02;
    double t = 0.0;

    bool saw_cmd1_before_mid = false;
    bool saw_cmd2_before_mid = false;
    bool saw_cmd2_after_mid = false;

    while (t <= 30.0 && !auto_->is_complete(t)) {
        GA::tick(*auto_, pose, t);

        if (auto_->phase() == tempo::TempoAuto::Phase::PreBlocking ||
            auto_->phase() == tempo::TempoAuto::Phase::PostBlocking) {
            auto_->drain_pending_blocking_commands();
            auto_->notify_blocking_done(t);
            continue;
        }

        auto scheduled = auto_->drain_pending_schedule_commands();
        for (auto h : scheduled) {
            if (h == cmd1 && pose.x_m < 5.0) saw_cmd1_before_mid = true;
            if (h == cmd2 && pose.x_m < 5.0) saw_cmd2_before_mid = true;
            if (h == cmd2 && pose.x_m >= 5.0) saw_cmd2_after_mid = true;
        }

        if (auto_->phase() != tempo::TempoAuto::Phase::Driving) {
            t += tick_s;
            continue;
        }
        auto cmd_speeds = GA::tick(*auto_, pose, t);
        const double c = std::cos(pose.heading_rad);
        const double s_r = std::sin(pose.heading_rad);
        pose = Pose2d{
            pose.x_m + (cmd_speeds.vx_mps * c - cmd_speeds.vy_mps * s_r) * tick_s,
            pose.y_m + (cmd_speeds.vx_mps * s_r + cmd_speeds.vy_mps * c) * tick_s,
            pose.heading_rad + cmd_speeds.omega_rad_ps * tick_s};
        t += tick_s;
    }

    EXPECT_TRUE(saw_cmd1_before_mid) << "cmd1 (first segment run_during) should fire at group start";
    EXPECT_FALSE(saw_cmd2_before_mid) << "cmd2 should NOT fire before the via is crossed";
    EXPECT_TRUE(saw_cmd2_after_mid) << "cmd2 (second segment run_during) should fire after via crossed";
    auto_->cancel();
}

TEST_F(SmoothJunctionTest, StandardSegmentsMergeAndDriveFromStartOfClosedLoop) {
    // a closed-loop group must leave its start before its arrival gate can finish.
    auto auto_ = tempo::Composer::start_at(Pose2d{4.0, 4.0, 0.0})
                     .origin_alliance(tempo::Alliance::Blue)
                     
                        .limits({kVmax, kAmax, kAmax, 0.0, 0.0})
                        .arrival(tempo::Arrival::through(1.0))
                        .control(tempo::Control::standard())
                     .to(Translation2d{10.0, 4.0})
                     .to(Translation2d{10.0, 7.0})
                     .to(Translation2d{4.0, 7.0})
                     .to(Translation2d{4.0, 4.0})  // closed loop
                     | tempo::detail::new_runtime;

    Pose2d pose{4.0, 4.0, 0.0};
    const double tick_s = 0.02;
    double t = 0.0;
    double early_speed = 0.0;
    double max_dist_from_start = 0.0;
    while (t <= 30.0 && !auto_->is_complete(t)) {
        auto cmd = GA::tick(*auto_, pose, t);
        if (auto_->phase() == tempo::TempoAuto::Phase::PreBlocking ||
            auto_->phase() == tempo::TempoAuto::Phase::PostBlocking) {
            auto_->drain_pending_blocking_commands();
            auto_->notify_blocking_done(t);
            continue;
        }
        const double speed = std::hypot(cmd.vx_mps, cmd.vy_mps);
        if (t <= 0.5) early_speed = std::max(early_speed, speed);
        max_dist_from_start =
            std::max(max_dist_from_start, std::hypot(pose.x_m - 4.0, pose.y_m - 4.0));
        const double c = std::cos(pose.heading_rad);
        const double s = std::sin(pose.heading_rad);
        pose = Pose2d{pose.x_m + (cmd.vx_mps * c - cmd.vy_mps * s) * tick_s,
                             pose.y_m + (cmd.vx_mps * s + cmd.vy_mps * c) * tick_s,
                             pose.heading_rad + cmd.omega_rad_ps * tick_s};
        t += tick_s;
    }
    EXPECT_GT(early_speed, 0.5) << "closed loop did not accelerate within 0.5 s";
    EXPECT_TRUE(auto_->is_complete(t)) << "auto never completed";
    EXPECT_GT(max_dist_from_start, 3.0) << "robot never left the start region";
    EXPECT_LT(std::hypot(pose.x_m - 4.0, pose.y_m - 4.0), 0.40)
        << "did not return to the loop start";
    auto_->cancel();
}

TEST(HeadingSpecEquality, EqualWhenSameProfile) {
    // can_merge compares detail::HeadingSpec profiles by value, equal profiles may
    // merge, differing ones must not. Matches Java/Python equals semantics.
    using tempo::detail::HeadingSpec;
    EXPECT_TRUE(HeadingSpec::hold(0.0) == HeadingSpec::hold(0.0));
    EXPECT_FALSE(HeadingSpec::hold(0.0) == HeadingSpec::hold(0.5));
    EXPECT_TRUE(HeadingSpec::to_angle(0.0, 0.5) == HeadingSpec::to_angle(0.0, 0.5));
    EXPECT_FALSE(HeadingSpec::to_angle(0.0, 0.5) == HeadingSpec::to_angle(0.0, 0.6));
    EXPECT_FALSE(HeadingSpec::hold(0.0) == HeadingSpec::face_travel_at(0.0));
}

}  // namespace
