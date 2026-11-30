#include <gtest/gtest.h>

#include <array>
#include <bit>
#include <cmath>
#include <limits>
#include <numbers>
#include <optional>
#include <vector>

#include "tempo/Tempo.h"
#include "internal/PoseSampling.h"

#include "test_access.h"
#include "geometry.h"

namespace {

constexpr const char* kOpenField = R"toml(
[meta]
name = "Open"
year = 2026
schemaVersion = 1
tempoVersion = "^1.0"

[field]
lengthM = 20.0
widthM = 20.0
origin = "alwaysBlue"

[[field.zones]]
id = "midZone"
type = "rectangle"
minM = [2.0, 2.0]
maxM = [18.0, 18.0]

[mirroring.alliance]
strategy = "centerRotate"
fieldCenterM = [10.0, 10.0]

[mirroring.naming]
allianceSwaps = []
symmetrySwaps = []
)toml";

tempo::detail::RobotConfig test_config() {
    tempo::detail::RobotConfig c;
    c.robot_radius_m = 0.4;
    return c;
}

TEST(ReplannerTest, PlansAndTicksOnOpenField) {
    auto pack = tempo::GamePack::from_toml(kOpenField);
    auto replanner = tempo::detail::ReplannerTestAccess::build(
        pack, test_config(), tempo::Alliance::Neutral, tempo::detail::HeadingSpec::hold(0.0),
        {2.0, 10.0, 0.0}, {18.0, 10.0}, 0.0, tempo::GamePackTestAccess::default_avoid_mask(pack));

    EXPECT_FALSE(replanner.is_complete(0.0));
    // Ticking must not throw and must return a finite command.
    auto cmd = GA::tick(replanner, Pose2d{2.0, 10.0, 0.0}, 0.02);
    EXPECT_TRUE(std::isfinite(cmd.vx_mps));
    EXPECT_GE(GA::planned_poses(replanner, 20).size(), 2u);
}

// the planned heading, sampled every 5 ms over the first ten seconds, turns no faster than
// omega_limit and changes its rate no faster than alpha_limit
template <typename R>
void expect_plan_within(R& replanner, double omega_limit, double alpha_limit) {
    const double dt = 0.005;
    double previous_heading = GA::target_pose(replanner, 0.0)->heading_rad;
    double previous_rate = std::numeric_limits<double>::quiet_NaN();
    for (int i = 1; i <= 2000; ++i) {
        const double heading = GA::target_pose(replanner, i * dt)->heading_rad;
        const double rate = std::remainder(heading - previous_heading, 2 * std::numbers::pi) / dt;
        EXPECT_LE(std::abs(rate), omega_limit + 1e-6) << "at " << i * dt << " s";
        if (!std::isnan(previous_rate)) {
            EXPECT_LE(std::abs(rate - previous_rate), alpha_limit * dt + 1e-6)
                << "at " << i * dt << " s";
        }
        previous_heading = heading;
        previous_rate = rate;
    }
}

TEST(ReplannerTest, AngularAccelerationLimitsThePlanAndFeedbackExceedsIt) {
    auto pack = tempo::GamePack::from_toml(kOpenField);
    auto config = test_config();
    config.replan.enabled = false;
    config.max_angular_velocity_rad_s = 2.0;
    config.max_angular_acceleration_rad_s2 = 0.5;
    const Pose2d start{2.0, 5.0, 0.0};
    auto replanner = tempo::detail::ReplannerTestAccess::build(pack, config, tempo::Alliance::Neutral,
        tempo::detail::HeadingSpec::to_angle(0.0, std::numbers::pi / 2), start,
        {2.1, 5.0}, 0.0, tempo::GamePackTestAccess::default_avoid_mask(pack));
    const auto early = GA::target_pose(replanner, 1.0);
    ASSERT_TRUE(early.has_value());
    EXPECT_GT(early->heading_rad, 0.0);
    EXPECT_LE(early->heading_rad, 0.25 + 1e-6);
    ASSERT_TRUE(GA::target_pose(replanner, 1000).has_value());
    EXPECT_NEAR(GA::target_pose(replanner, 1000)->heading_rad, std::numbers::pi / 2, 1e-6);
    expect_plan_within(replanner, 2.0, 0.5);
    // a robot held at its start falls behind the plan, and the heading feedback asks for more
    // than the plan's limits, as PathPlanner's and Choreo's followers do
    double previous = GA::tick(replanner, start, 0.0).omega_rad_ps;
    double largest_step = 0.0;
    for (int i = 1; i <= 150; ++i) {
        const double omega = GA::tick(replanner, start, i * 0.02).omega_rad_ps;
        largest_step = std::max(largest_step, std::abs(omega - previous));
        previous = omega;
    }
    EXPECT_GT(largest_step, 0.5 * 0.02);
}

TEST(ReplannerTest, PathAngularLimitsIntersectRobotCaps) {
    auto pack = tempo::GamePack::from_toml(kOpenField);
    for (const auto& limits : std::array<std::array<double, 4>, 4>{{
            {0.0, 0.0, 0.1, 0.2}, {2.0, 0.5, 0.1, 0.2},
            {0.05, 0.1, 1.0, 2.0}, {0.1, 0.2, 0.0, 0.0}}}) {
        auto config = test_config();
        config.replan.enabled = false;
        config.max_angular_velocity_rad_s = limits[0];
        config.max_angular_acceleration_rad_s2 = limits[1];
        config.constraints.max_angular_velocity_rad_s = limits[2];
        config.constraints.max_angular_acceleration_rad_s2 = limits[3];
        const auto enabled = [](double value) {
            return value > 0.0 ? value : std::numeric_limits<double>::infinity();
        };
        const double omega_limit = std::min(enabled(limits[0]), enabled(limits[2]));
        const double alpha_limit = std::min(enabled(limits[1]), enabled(limits[3]));
        const Pose2d start{2.0, 5.0, 0.0};
        auto replanner = tempo::detail::ReplannerTestAccess::build(pack, config, tempo::Alliance::Neutral,
            tempo::detail::HeadingSpec::to_angle(0.0, std::numbers::pi / 2), start,
            {2.1, 5.0}, 0.0, tempo::GamePackTestAccess::default_avoid_mask(pack));
        ASSERT_TRUE(GA::target_pose(replanner, 1.0).has_value());
        EXPECT_GT(GA::target_pose(replanner, 1.0)->heading_rad, 0.0);
        EXPECT_LE(GA::target_pose(replanner, 1.0)->heading_rad, alpha_limit / 2 + 1e-6);
        ASSERT_TRUE(GA::target_pose(replanner, 1000).has_value());
        EXPECT_NEAR(GA::target_pose(replanner, 1000)->heading_rad, std::numbers::pi / 2, 1e-6);
        expect_plan_within(replanner, omega_limit, alpha_limit);
    }
}

// an aim slews in from the planned heading at the robot's angular limit
// lowered by the leg's own angular-velocity constraint, the same limit the
// planned profile uses.
TEST(ReplannerTest, AnAimSlewsInAtTheLegsAngularLimitBelowTheRobots) {
    auto pack = tempo::GamePack::from_toml(kOpenField);
    auto config = test_config();
    config.replan.enabled = false;
    config.max_angular_velocity_rad_s = 4.0;
    config.constraints.max_angular_velocity_rad_s = 1.0;
    const Pose2d start{2.0, 10.0, 0.0};
    auto replanner = tempo::detail::ReplannerTestAccess::build(pack, config, tempo::Alliance::Neutral,
        tempo::detail::HeadingSpec::hold(0.0), start, {18.0, 10.0}, 0.0,
        tempo::GamePackTestAccess::default_avoid_mask(pack), {}, {}, {}, {},
        tempo::Control::standard(), tempo::CurveStyle::Smooth, {},
        {tempo::detail::Aim::heading(1.5).from(0.0)});
    EXPECT_DOUBLE_EQ(tempo::detail::ReplannerTestAccess::heading_override(replanner, start, 0.0), 0.0)
        << "the aim starts from the planned heading";
    EXPECT_NEAR(tempo::detail::ReplannerTestAccess::heading_override(replanner, start, 0.1), 0.1, 1e-9)
        << "1 rad/s, the leg's limit, not the robot's 4 rad/s";
}

TEST(ReplannerTest, PoseSampleCountsAreBoundedBeforeBufferSizing) {
    using tempo::detail::bounded_pose_count;
    static_assert(bounded_pose_count(std::numeric_limits<int>::min(), 2) == 2);
    static_assert(bounded_pose_count(std::numeric_limits<int>::max(), 2) == 65'536);
    static_assert(bounded_pose_count(1'431'655'766, 2) * 3 == 196'608);
    static_assert(bounded_pose_count(std::numeric_limits<int>::min(), 1) == 1);
    static_assert(bounded_pose_count(std::numeric_limits<int>::max(), 1) * 3 == 196'608);
    EXPECT_EQ(bounded_pose_count(65'535, 2), 65'535);
    EXPECT_EQ(bounded_pose_count(65'536, 2), 65'536);
    EXPECT_EQ(bounded_pose_count(65'537, 2), 65'536);
}

TEST(ReplannerTest, PoseSamplesPreserveCappedValuesAndOwnTheirStorage) {
    auto pack = tempo::GamePack::from_toml(kOpenField);
    auto replanner = tempo::detail::ReplannerTestAccess::build(
        pack, test_config(), tempo::Alliance::Neutral, tempo::detail::HeadingSpec::hold(0.3),
        {2.0, 5.0, 0.3}, {10.0, 7.0}, 0.0,
        tempo::GamePackTestAccess::default_avoid_mask(pack));
    const auto first = GA::planned_poses(replanner, 50);
    const auto capped = GA::planned_poses(replanner, 65'536);
    ASSERT_EQ(first.size(), 50u);
    ASSERT_EQ(capped.size(), 65'536u);
    for (int count : {-1, 0, 1, 2, 50, 250, 65'535, 65'536, 65'537, 1'000'000}) {
        auto poses = GA::planned_poses(replanner, count);
        ASSERT_EQ(poses.size(), static_cast<size_t>(std::clamp(count, 2, 65'536)));
        if (count >= 65'536) {
            for (size_t i = 0; i < poses.size(); ++i) {
                EXPECT_EQ(std::bit_cast<uint64_t>(poses[i].x_m),
                          std::bit_cast<uint64_t>(capped[i].x_m));
                EXPECT_EQ(std::bit_cast<uint64_t>(poses[i].y_m),
                          std::bit_cast<uint64_t>(capped[i].y_m));
                EXPECT_EQ(std::bit_cast<uint64_t>(poses[i].heading_rad),
                          std::bit_cast<uint64_t>(capped[i].heading_rad));
            }
        }
        EXPECT_DOUBLE_EQ(poses.front().x_m, first.front().x_m);
        EXPECT_DOUBLE_EQ(poses.back().y_m, first.back().y_m);
        poses.front() = {-1.0, -2.0, -3.0};
        EXPECT_DOUBLE_EQ(first.front().x_m, 2.0);
        EXPECT_DOUBLE_EQ(capped.front().x_m, 2.0);
    }
    tempo::Replanner owner = std::move(replanner);
    EXPECT_THROW(GA::planned_poses(replanner, 65'537), std::logic_error);
    EXPECT_DOUBLE_EQ(first.front().x_m, 2.0);
    EXPECT_EQ(GA::planned_poses(owner, 50).size(), first.size());
}

TEST(ReplannerTest, StuckRobotLatchesStalledMovingDoesNot) {
    auto pack = tempo::GamePack::from_toml(kOpenField);
    // Wedged on the path: commanded to move but frozen -> stalls after the timeout.
    auto stuck = tempo::detail::ReplannerTestAccess::build(
        pack, test_config(), tempo::Alliance::Neutral, tempo::detail::HeadingSpec::hold(0.0),
        {2.0, 10.0, 0.0}, {18.0, 10.0}, 0.0, tempo::GamePackTestAccess::default_avoid_mask(pack));
    EXPECT_FALSE(stuck.is_stalled());
    for (double t = 0.0; t < 5.0; t += 0.02) {
        GA::tick(stuck, Pose2d{4.0, 10.0, 0.0}, t);
    }
    EXPECT_TRUE(stuck.is_stalled());

    // A robot that advances along the route is not flagged as wedged.
    auto moving = tempo::detail::ReplannerTestAccess::build(
        pack, test_config(), tempo::Alliance::Neutral, tempo::detail::HeadingSpec::hold(0.0),
        {2.0, 10.0, 0.0}, {18.0, 10.0}, 0.0, tempo::GamePackTestAccess::default_avoid_mask(pack));
    double x = 2.0;
    for (double t = 0.0; t < 5.0; t += 0.02) {
        GA::tick(moving, Pose2d{x, 10.0, 0.0}, t);
        x += 0.08;  // ~4 m/s, clears the progress epsilon every tick
    }
    EXPECT_FALSE(moving.is_stalled());
}

TEST(ReplannerTest, KeepInRegionKeepsPlannedPosesInside) {
    auto pack = tempo::GamePack::from_toml(kOpenField);
    std::array<tempo::KeepIn, 1> keepIn{
        tempo::KeepIn::rectangle(2.0, 2.0, 18.0, 18.0)};  // == midZone

    auto replanner = tempo::detail::ReplannerTestAccess::build(
        pack, test_config(), tempo::Alliance::Neutral, tempo::detail::HeadingSpec::hold(0.0),
        {5.0, 10.0, 0.0}, {15.0, 10.0}, 0.0, tempo::GamePackTestAccess::default_avoid_mask(pack),
        {}, keepIn);

    for (const auto& p : GA::planned_poses(replanner, 30)) {
        EXPECT_GE(p.x_m, 2.0 - 1e-6);
        EXPECT_LE(p.x_m, 18.0 + 1e-6);
        EXPECT_GE(p.y_m, 2.0 - 1e-6);
        EXPECT_LE(p.y_m, 18.0 + 1e-6);
    }
}

TEST(ReplannerTest, KeepInResolvedFromNamedZone) {
    auto pack = tempo::GamePack::from_toml(kOpenField);
    auto bounds = tempo::GamePackTestAccess::element_bounds(pack, "midZone");
    ASSERT_TRUE(bounds.has_value());
    std::array<tempo::KeepIn, 1> keepIn{
        tempo::KeepIn::rectangle((*bounds)[0], (*bounds)[1], (*bounds)[2], (*bounds)[3])};

    // builds a valid plan with the named-zone-derived keep-in region.
    auto replanner = tempo::detail::ReplannerTestAccess::build(
        pack, test_config(), tempo::Alliance::Neutral, tempo::detail::HeadingSpec::hold(0.0),
        {5.0, 10.0, 0.0}, {15.0, 10.0}, 0.0, tempo::GamePackTestAccess::default_avoid_mask(pack),
        {}, keepIn);
    EXPECT_FALSE(replanner.is_complete(0.0));
}

// tick_hooked guards its handle like every other legacy-path entry point.
// Unguarded, a moved-from (or force-mode) Replanner passes handle_ == nullptr
// straight into replanner_compute, which is native UB rather than a throw, and
// a missing hook returns a silent {0,0,0} where Java throws
// IllegalStateException.
TEST(ReplannerTest, TickHookedThrowsOnMovedFromReplanner) {
    auto pack = tempo::GamePack::from_toml(kOpenField);
    auto hooked = tempo::Control::custom(
        [](const tempo::ControlContext&) { return ChassisSpeeds{1.0, 0.0, 0.0}; });
    auto replanner = tempo::detail::ReplannerTestAccess::build(
        pack, test_config(), tempo::Alliance::Neutral, tempo::detail::HeadingSpec::hold(0.0),
        {2.0, 10.0, 0.0}, {18.0, 10.0}, 0.0, tempo::GamePackTestAccess::default_avoid_mask(pack),
        {}, {}, {}, {}, hooked);
    tempo::Replanner stolen = std::move(replanner);
    EXPECT_THROW(
        tempo::detail::ReplannerTestAccess::tick_hooked(replanner, {2.0, 10.0, 0.0}, 0.02, 0.02),
        std::logic_error);
    // the move target still works.
    EXPECT_EQ(tempo::detail::ReplannerTestAccess::tick_hooked(stolen, {2.0, 10.0, 0.0}, 0.02, 0.02).vx_mps,
              1.0);
}

TEST(ReplannerTest, TickHookedThrowsWithoutAHook) {
    auto pack = tempo::GamePack::from_toml(kOpenField);
    auto replanner = tempo::detail::ReplannerTestAccess::build(
        pack, test_config(), tempo::Alliance::Neutral, tempo::detail::HeadingSpec::hold(0.0),
        {2.0, 10.0, 0.0}, {18.0, 10.0}, 0.0, tempo::GamePackTestAccess::default_avoid_mask(pack));
    // Java parity: IllegalStateException there, std::logic_error here, rather
    // than a silent zero-speed tick.
    EXPECT_THROW(
        tempo::detail::ReplannerTestAccess::tick_hooked(replanner, {2.0, 10.0, 0.0}, 0.02, 0.02),
        std::logic_error);
}

TEST(ReplannerTest, ReactiveFootprintDetoursAndArrivesWithItsExtension) {
    auto pack = tempo::GamePack::from_toml(R"toml(
[meta]
name="reactive-clearance"
year=2026
version=1
[field]
lengthM=20.0
widthM=20.0
origin="alwaysBlue"
symmetry="none"
[[obstacles]]
id="wall"
shape="rectangle"
minM=[4.0,5.25]
maxM=[8.0,6.25]
[[regions]]
id="arm"
shape="rectangle"
minM=[3.1,0.0]
maxM=[20.0,20.0]
)toml");
    for (double front : {0.0, 0.25}) {
        auto cfg = test_config();
        const auto footprint = tempo::RobotFootprint::rectangle(0.2, 0.9 - 2 * front);
        cfg.footprint_vertices = outline_of(footprint);
        cfg.robot_radius_m = footprint.circumradius_m();
        cfg.constraints = {3, 3, 3, 0, 0};
        cfg.replan.enabled = false;
        for (const auto& aim : {
                tempo::detail::Aim::heading([] { return std::optional<double>(std::numbers::pi / 2); }),
                tempo::detail::Aim::toward(Translation2d{6, 100}),
                tempo::detail::Aim::heading(std::numbers::pi / 2).when(tempo::Condition::entered("arm"))}) {
            Pose2d pose{2, 5, 0};
            auto replanner = tempo::detail::ReplannerTestAccess::build(pack, cfg, tempo::Alliance::Neutral,
                tempo::detail::HeadingSpec::hold(0), pose, {10, 5}, 0, 0,
                {}, {}, {}, {}, tempo::Control::standard(), tempo::CurveStyle::Smooth,
                {}, {aim}, std::nullopt, tempo::RobotExtension::front(front));
            int interior = 0;
            for (int tick = 0; tick < 400; ++tick) {
                const auto speeds = GA::tick(replanner, pose, tick * 0.02);
                const double s = std::sin(pose.heading_rad), c = std::cos(pose.heading_rad);
                pose.x_m += 0.02 * (c * speeds.vx_mps - s * speeds.vy_mps);
                pose.y_m += 0.02 * (s * speeds.vx_mps + c * speeds.vy_mps);
                pose.heading_rad += 0.02 * speeds.omega_rad_ps;
                if (pose.x_m > 4.5 && pose.x_m < 7.5) {
                    ++interior;
                    const double top = pose.y_m + 0.45 * std::abs(std::sin(pose.heading_rad))
                        + 0.1 * std::abs(std::cos(pose.heading_rad));
                    ASSERT_LE(top, 5.25 + 1e-6) << "actual footprint overlap";
                }
            }
            EXPECT_GT(interior, 10);
            EXPECT_NEAR(pose.x_m, 10, 0.05);
            EXPECT_GT(std::abs(pose.heading_rad), 1.0);
            EXPECT_TRUE(replanner.is_complete(8.0));
        }
    }
}


// the earliest time, to 1 ms, at which a standalone plan from (4, 4) facing +x
// to `end` reports itself complete
double plan_duration(const tempo::GamePack& pack, const tempo::detail::RobotConfig& cfg,
                     Translation2d end, std::vector<tempo::detail::Aim> aims = {}) {
    auto replanner = tempo::detail::ReplannerTestAccess::build(pack, cfg, tempo::Alliance::Neutral,
        tempo::detail::HeadingSpec::hold(0), {4, 4, 0}, end, 0, 0,
        {}, {}, {}, {}, tempo::Control::standard(), tempo::CurveStyle::Smooth,
        {}, aims, std::nullopt, tempo::RobotExtension::none());
    EXPECT_TRUE(GA::target_pose(replanner, 0.0).has_value());
    double low = 0, high = 1;
    while (!replanner.is_complete(high)) {
        high *= 2;
        if (high > 1000) {
            ADD_FAILURE() << "the plan never completes";
            return high;
        }
    }
    while (high - low > 1e-3) {
        const double mid = 0.5 * (low + high);
        (replanner.is_complete(mid) ? high : low) = mid;
    }
    return high;
}

tempo::detail::RobotConfig mecanum_config(tempo::MecanumSettings settings) {
    auto cfg = test_config();
    cfg.drivetrain_type = tempo::DrivetrainType::Mecanum;
    cfg.mecanum = settings;
    return cfg;
}

TEST(ReplannerTest, MecanumStrafeTakesLongerThanTheSameSwerveMove) {
    auto pack = tempo::GamePack::from_toml(kOpenField);
    const Translation2d sideways{4, 7};
    const double swerve = plan_duration(pack, test_config(), sideways);
    const double mecanum = plan_duration(pack, mecanum_config({0.6, std::nullopt}), sideways);
    EXPECT_GT(mecanum, swerve * 1.05) << mecanum << " s vs " << swerve << " s";
    const double with_offsets = plan_duration(pack, mecanum_config({0.6,
        std::vector<std::array<double, 2>>{{0.25, 0.25}, {0.25, -0.25}, {-0.25, 0.25},
                                           {-0.25, -0.25}}}), sideways);
    EXPECT_GT(with_offsets, swerve * 1.05) << with_offsets << " s vs " << swerve << " s";
}

TEST(ReplannerTest, SwervePlanIsTheSameInEveryDirection) {
    auto pack = tempo::GamePack::from_toml(kOpenField);
    const double forward = plan_duration(pack, test_config(), {7, 4});
    EXPECT_NEAR(plan_duration(pack, test_config(), {4, 7}), forward, 2e-3);
    EXPECT_NEAR(plan_duration(pack, test_config(), {7, 4},
                              {tempo::detail::Aim::heading(std::numbers::pi / 2)}),
                forward, 2e-3);
}

TEST(ReplannerTest, PlannedAimsShareMecanumWheelCapacityWithTranslation) {
    auto pack = tempo::GamePack::from_toml(kOpenField);
    const auto cfg = mecanum_config({0.6, std::nullopt});
    const double fixed = plan_duration(pack, cfg, {7, 4});
    const double aimed = plan_duration(pack, cfg, {7, 4}, {tempo::detail::Aim::heading(std::numbers::pi / 2)});
    EXPECT_GT(aimed, fixed * 1.05) << aimed << " s vs " << fixed << " s";
}

} // namespace
