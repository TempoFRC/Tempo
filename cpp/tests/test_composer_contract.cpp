#include <gtest/gtest.h>
#include "test_access.h"

#include <cmath>
#include <limits>
#include <numbers>
#include <optional>
#include <string>
#include <type_traits>

#include <nlohmann/json.hpp>

#include "tempo/Tempo.h"
#include "internal/ComposerAccess.h"
#include "geometry.h"

// Capability and lifecycle contract for the Composer authoring surface.
//
// Speed and limits precede their target; other leg options follow it.

namespace {

constexpr const char* kPack = R"toml(
[meta]
name = "ComposerContract"
year = 2026
# Schema 2 so the pack can declare terrain: .cross() resolves its id against the
# pack at authoring time now, so the two ids the full-coverage route below crosses
# have to be real. The field geometry and the rotational mirroring about (10, 10)
# are the same as the v1 spelling this replaced.
version = 1
tempoVersion = "^1.0"

[field]
lengthM = 20.0
widthM = 20.0
origin = "alwaysBlue"
symmetry = "rotational"
fieldCenterM = [10.0, 10.0]

[[terrain]]
id = "first"
shape = "rectangle"
minM = [3.0, 1.0]
maxM = [4.0, 3.0]
alliance = "neutral"

[[terrain]]
id = "second"
shape = "rectangle"
minM = [4.5, 1.0]
maxM = [5.5, 3.0]
alliance = "neutral"
)toml";

class ComposerContractTest : public ::testing::Test {
protected:
    void SetUp() override {
        tempo::detail::RobotConfig config;
        config.robot_radius_m = 0.2;
        tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(kPack));
        tempo::Tempo::configure(config);
    }
    void TearDown() override { tempo::Tempo::reset_for_testing(); }
};

static_assert(!std::is_copy_constructible_v<tempo::Composer>);
static_assert(!std::is_copy_assignable_v<tempo::Composer>);
static_assert(std::is_move_constructible_v<tempo::Composer>);
static_assert(std::is_move_assignable_v<tempo::Composer>);

TEST_F(ComposerContractTest, ThroughIsTheDefaultAndExplicitArrivalsStaySticky) {
    for (const auto arrival : {tempo::Arrival::through(0.7), tempo::Arrival::through(0.4),
                               tempo::Arrival::Stop(), tempo::Arrival::pause(0.5)}) {
        auto composer = tempo::Composer::start_at(Pose2d{0, 5, 0});
        composer.to(2, 5).to(4, 5).arrival(arrival)
            .to(6, 5).to(8, 5).arrival(tempo::Arrival::Through()).to(10, 5);
        auto runtime = tempo::detail::ComposerAccess::new_runtime(composer);
        const auto& segments = runtime->segments_view();
        EXPECT_FALSE(segments[0].junction_from_previous.has_value());
        for (std::size_t i = 1; i < segments.size(); ++i) {
            ASSERT_TRUE(segments[i].junction_from_previous.has_value());
            const auto& actual = *segments[i].junction_from_previous;
            const auto expected = (i == 1 || i == 4)
                ? tempo::Junction::smooth(1.0) : arrival.junction();
            EXPECT_EQ(actual.kind, expected.kind);
            EXPECT_DOUBLE_EQ(actual.velocity_fraction, expected.velocity_fraction);
            EXPECT_DOUBLE_EQ(actual.wait_s, expected.wait_s);
        }
        EXPECT_DOUBLE_EQ(segments.back().constraints.end_velocity_mps, 0.0);
    }
}

TEST_F(ComposerContractTest, NamedRegionProvidesTheSameBoundsToBothPlanningVerbs) {
    const auto region = tempo::Region::zone(tempo::Zone::named("first"));
    const auto keep = region.as_keep_in();
    const auto avoid = region.as_avoid_region();
    EXPECT_DOUBLE_EQ(keep.min_x, 3.0);
    EXPECT_DOUBLE_EQ(keep.min_y, 1.0);
    EXPECT_DOUBLE_EQ(keep.max_x, 4.0);
    EXPECT_DOUBLE_EQ(keep.max_y, 3.0);
    EXPECT_EQ(avoid.kind, tempo::AvoidRegion::Kind::Rect);
    EXPECT_DOUBLE_EQ(avoid.min_x, keep.min_x);
    EXPECT_DOUBLE_EQ(avoid.min_y, keep.min_y);
    EXPECT_DOUBLE_EQ(avoid.max_x, keep.max_x);
    EXPECT_DOUBLE_EQ(avoid.max_y, keep.max_y);
    EXPECT_THROW(tempo::Region::zone(tempo::Zone::named("missing")), std::runtime_error);
}

std::function<std::optional<double>()> dynamic_angle(double angle) {
    return [angle]() -> std::optional<double> { return angle; };
}

std::vector<double> resolved_angles(const tempo::detail::SegmentSpec& spec) {
    std::vector<double> result;
    for (const auto& aim : spec.aims) {
        result.push_back(*aim.resolve_heading_rad({0, 0, 0}));
    }
    return result;
}

TEST_F(ComposerContractTest, FinalizedSpecCoversEveryFieldAndRoutineOption) {
    int before{}, during{}, after{}, at_progress{}, at_clock{}, fallback{};
    bool until = false;
    tempo::TrajectoryConstraints defaults{2.4, 2.1, 1.8, 0.1, 0.2};
    tempo::FollowerGains gains{{3.0, 0.0, 0.1}, {4.0, 0.0, 0.2}};
    tempo::ReplanSettings replanning{true, 0.4, 0.1, 0.2};
    tempo::Region keep_a = tempo::Region::rectangle(0, 0, 8, 8);
    tempo::Region keep_b = tempo::Region::circle(4, 4, 3);

    auto composer = tempo::Composer::start_at(1, 2, 0.25)
        .origin_alliance(tempo::Alliance::Red)
        .reset_odometry(true)
        .preplan_ahead(3)
        .avoid(tempo::Region::circle(9, 9, 0.5))
        // sticky route options, stated once up front; no every_leg()/done() pair.
        .limits(defaults)
            .control(tempo::Control::standard())
            .gains(gains)
            .replanning(replanning)
            .curve(tempo::CurveStyle::Straight)
            .extension(tempo::RobotExtension::front(0.25))
            ;

    composer.speed(tempo::Speed::Half).to(6.0, 2.0, std::numbers::pi)
        .control(tempo::Control::custom([](const auto& ctx) { return ChassisSpeeds(GA::suggested(ctx)); }))
        .gains(tempo::PidConstants{5, 0, 0.3}, tempo::PidConstants{6, 0, 0.4})
        .no_replanning()
        .curve(tempo::CurveStyle::Smooth)
        .extension(tempo::RobotExtension::back(0.2))
        .rotation_target(0.5, std::numbers::pi / 2)
        .rotation_target(0.5, std::numbers::pi / 4, 2.0)
        .aim_target(tempo::Condition::when([] { return false; }),
                    dynamic_angle(3.0 * std::numbers::pi / 4))
        .stay_within(keep_a)
        .stay_within(keep_b)
        .cross(tempo::Terrain::named("first").crossing_depth(0.05))
        .cross(tempo::Terrain::named("second").crossing_depth(0.0254))
        .give_up_after(4.0)
        .end_when([&until] { return until; })
        .run_on_failure(&fallback)
        .arrive_within(0.08, 0.09)
        .run_before(&before)
        .run(0, 1, &during)
        .run_after(&after)
        .run(tempo::Condition::progress(0.4), &at_progress)
        .run(tempo::Condition::match_time(3.0), &at_clock)
        .arrival(tempo::Arrival::Stop());

    // One-shot fields must not leak; the sticky leg overrides must carry on.
    composer.to(7.0, 2.0);
    auto auto_ = tempo::detail::ComposerAccess::new_runtime(composer);

    EXPECT_DOUBLE_EQ(GA::start_pose(*auto_).x_m, 1.0);
    EXPECT_EQ(auto_->alliance(), tempo::Alliance::Red);
    EXPECT_TRUE(auto_->reset_odometry());
    EXPECT_EQ(auto_->preplan_ahead(), 3);

    const auto& specs = auto_->segments_view();
    ASSERT_EQ(specs.size(), 2u);
    const tempo::detail::SegmentSpec& first = specs[0];
    EXPECT_EQ(first.constraints,
              tempo::speed_of(tempo::Speed::Half, tempo::Tempo::config().constraints));
    EXPECT_FALSE(first.junction_from_previous.has_value());
    EXPECT_EQ(first.follow_mode.base(), tempo::Control::Base::Trajectory);
    EXPECT_TRUE(first.follow_mode.hook());
    ASSERT_TRUE(first.follower_gains.has_value());
    EXPECT_DOUBLE_EQ(first.follower_gains->translation.kp, 5.0);
    ASSERT_TRUE(first.replan_settings.has_value());
    EXPECT_FALSE(first.replan_settings->enabled);
    EXPECT_EQ(first.curve_style, tempo::CurveStyle::Smooth);
    EXPECT_EQ(first.extension, tempo::RobotExtension::back(0.2));
    EXPECT_EQ(first.timeout_s, 4.0);
    EXPECT_TRUE(!first.until.empty());
    // on_failure reuses the deadline give_up_after already stated, so the
    // watchdog and the fallback cannot name two different times.
    EXPECT_EQ(first.fail_case_timeout_s, 4.0);
    EXPECT_EQ(first.fail_case_fallback, &fallback);
    EXPECT_EQ(first.translation_tolerance_m, 0.08);
    EXPECT_EQ(first.rotation_tolerance_rad, 0.09);
    EXPECT_EQ(first.run_before, std::vector<tempo::CommandHandle>{&before});
    EXPECT_EQ(first.run_after, std::vector<tempo::CommandHandle>{&after});
    ASSERT_EQ(first.timed_triggers.size(), 3u);
    EXPECT_EQ(first.timed_triggers[0].command, &during);
    EXPECT_EQ(first.timed_triggers[0].mode, tempo::TimedTrigger::Mode::PathProgress);
    EXPECT_DOUBLE_EQ(first.timed_triggers[0].value, 0.0);
    EXPECT_EQ(first.timed_triggers[0].end_fraction, std::optional<double>{1.0});
    EXPECT_EQ(first.timed_triggers[1].command, &at_progress);
    EXPECT_EQ(first.timed_triggers[1].mode, tempo::TimedTrigger::Mode::PathProgress);
    EXPECT_FALSE(first.timed_triggers[1].end_fraction.has_value());
    EXPECT_EQ(first.timed_triggers[2].command, &at_clock);
    EXPECT_EQ(first.timed_triggers[2].mode, tempo::TimedTrigger::Mode::AutoSeconds);
    EXPECT_EQ(first.keep_in.size(), 2u);
    ASSERT_EQ(first.crossings.size(), 2u);
    EXPECT_EQ(first.crossings[0].id, "first");
    EXPECT_EQ(first.crossings[1].id, "second");
    ASSERT_EQ(first.rotation.keyframes.size(), 3u);
    EXPECT_DOUBLE_EQ(first.rotation.keyframes[0].at_fraction, 0.5);
    EXPECT_NEAR(first.rotation.keyframes[0].angle_rad, std::numbers::pi / 2, 1e-12);
    EXPECT_NEAR(first.rotation.keyframes[1].angle_rad, std::numbers::pi / 4, 1e-12);
    EXPECT_DOUBLE_EQ(first.rotation.keyframes[2].at_fraction, 1.0);
    EXPECT_NEAR(first.rotation.keyframes[2].angle_rad, std::numbers::pi, 1e-12);
    ASSERT_EQ(first.aims.size(), 1u);

    // the leg overrides are STICKY: they carry to the next leg.
    const tempo::detail::SegmentSpec& second = specs[1];
    EXPECT_EQ(second.constraints,
              tempo::speed_of(tempo::Speed::Half, tempo::Tempo::config().constraints));
    // arrival(Arrival::Stop()) on the previous leg is this leg's entry junction.
    ASSERT_TRUE(second.junction_from_previous.has_value());
    EXPECT_EQ(second.junction_from_previous->kind, tempo::Junction::Kind::Stop);
    EXPECT_EQ(second.follow_mode.base(), tempo::Control::Base::Trajectory);
    EXPECT_TRUE(second.follow_mode.hook());
    ASSERT_TRUE(second.follower_gains.has_value());
    EXPECT_DOUBLE_EQ(second.follower_gains->translation.kp, 5.0);
    ASSERT_TRUE(second.replan_settings.has_value());
    EXPECT_FALSE(second.replan_settings->enabled);
    EXPECT_EQ(second.curve_style, tempo::CurveStyle::Smooth);
    EXPECT_EQ(second.extension, tempo::RobotExtension::back(0.2));
    EXPECT_FALSE(second.timeout_s.has_value());
    EXPECT_FALSE(!second.until.empty());
    EXPECT_TRUE(second.run_before.empty());
    EXPECT_TRUE(second.run_during.empty());
    EXPECT_TRUE(second.run_after.empty());
    EXPECT_TRUE(second.timed_triggers.empty());
    EXPECT_TRUE(second.keep_in.empty());
    EXPECT_TRUE(second.crossings.empty());
    EXPECT_TRUE(second.aims.empty());
    EXPECT_NEAR(second.rotation.start_heading_rad, std::numbers::pi, 1e-12);
}

TEST_F(ComposerContractTest, StickyOptionsInheritOverrideAndGlobalReset) {
    tempo::FollowerGains gains{{2, 0, 0}, {3, 0, 0}};
    tempo::ReplanSettings custom{true, 0.5, 0.1, 0.2};
    auto composer = tempo::Composer::start_at(0, 0, 0);
    composer.speed(tempo::Speed::Crawl);  // sticky: route state before the first leg
    composer.to(1.0, 0.0);
    composer.speed(tempo::Speed::Full).to(2.0, 0.0).gains(gains).no_replanning();
    composer.to(3.0, 0.0);  // inherits the sticky overrides
    composer.to(4.0, 0.0).replanning(custom).gains(std::nullopt);
    composer.to(5.0, 0.0).gains(std::nullopt).replanning(std::nullopt);
    auto auto_ = tempo::detail::ComposerAccess::new_runtime(composer);
    const auto& specs = auto_->segments_view();
    const auto& ceiling = tempo::Tempo::config().constraints;
    EXPECT_EQ(specs[0].constraints, tempo::speed_of(tempo::Speed::Crawl, ceiling));
    EXPECT_EQ(specs[1].constraints, tempo::speed_of(tempo::Speed::Full, ceiling));
    EXPECT_EQ(specs[2].constraints, tempo::speed_of(tempo::Speed::Full, ceiling));
    EXPECT_FALSE(specs[0].follower_gains.has_value());
    EXPECT_TRUE(specs[1].follower_gains.has_value());
    EXPECT_TRUE(specs[2].follower_gains.has_value());
    EXPECT_FALSE(specs[3].follower_gains.has_value());
    EXPECT_FALSE(specs[4].follower_gains.has_value());
    EXPECT_FALSE(specs[0].replan_settings.has_value());
    EXPECT_FALSE(specs[1].replan_settings->enabled);
    EXPECT_FALSE(specs[2].replan_settings->enabled);
    EXPECT_EQ(specs[3].replan_settings, custom);
    EXPECT_FALSE(specs[4].replan_settings.has_value());
    EXPECT_EQ(specs.size(), 5u);
}

TEST_F(ComposerContractTest, CompactLimitsApplyToNextLegAndPersistWithoutChangingOpenLeg) {
    auto route = tempo::Composer::start_at(0, 0, 0)
        .limits(3.5, 4.0, 6.0).to(1, 0).to(2, 0)
        .limits(1.5, 2.0, 3.0).to(3, 0).to(4, 0);
    route.limits(8, 9, 10);
    auto runtime = tempo::detail::ComposerAccess::new_runtime(route);
    const auto& segments = runtime->segments_view();
    const tempo::TrajectoryConstraints first{3.5, 4, 6};
    const tempo::TrajectoryConstraints second{1.5, 2, 3};
    ASSERT_EQ(segments.size(), 4u);
    EXPECT_EQ(segments[0].constraints, first);
    EXPECT_EQ(segments[1].constraints, first);
    EXPECT_EQ(segments[2].constraints, second);
    EXPECT_EQ(segments[3].constraints, second);
    EXPECT_THROW(route.limits(1, 2, 3), std::logic_error);
    EXPECT_THROW(route.limits(first), std::logic_error);
}

TEST_F(ComposerContractTest, FullLimitsPreserveBoundaryAndSteeringFieldsUntilReplaced) {
    const tempo::TrajectoryConstraints full{3.5, 4, 6, 0.2, 0.4, 2.5};
    auto route = tempo::Composer::start_at(0, 0, 0).to(1, 0)
        .limits(full).to(2, 0).to(3, 0).limits(1.5, 2, 3).to(4, 0);
    auto runtime = tempo::detail::ComposerAccess::new_runtime(route);
    const auto& segments = runtime->segments_view();
    EXPECT_EQ(segments[0].constraints, tempo::speed_of(tempo::Speed::Full, tempo::Tempo::config()));
    EXPECT_EQ(segments[1].constraints, full);
    EXPECT_EQ(segments[2].constraints, full);
    EXPECT_EQ(segments[3].constraints, (tempo::TrajectoryConstraints{1.5, 2, 3}));
}

TEST_F(ComposerContractTest, InvalidLimitsRejectEveryFieldWithoutChangingDefaults) {
    auto route = tempo::Composer::start_at(0, 0, 0).limits(3.5, 4, 6).to(1, 0);
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double infinity = std::numeric_limits<double>::infinity();
    const char* names[] = {"max_velocity_mps", "max_acceleration_mps2", "max_centripetal_mps2"};
    for (int field = 0; field < 3; ++field) {
        for (double value : {0.0, -1.0, nan, infinity, -infinity}) {
            double caps[] = {3.5, 4, 6};
            caps[field] = value;
            try {
                route.limits(caps[0], caps[1], caps[2]);
                FAIL() << "limits accepted " << names[field] << "=" << value;
            } catch (const std::invalid_argument& error) {
                EXPECT_NE(std::string(error.what()).find(names[field]), std::string::npos);
            }
            EXPECT_THROW(route.limits((tempo::TrajectoryConstraints{caps[0], caps[1], caps[2]})),
                         std::invalid_argument);
        }
    }
    for (int field = 0; field < 3; ++field) {
        for (double value : {-1.0, nan, infinity, -infinity}) {
            double boundary[] = {0, 0, 0};
            boundary[field] = value;
            EXPECT_THROW(route.limits((tempo::TrajectoryConstraints{
                3.5, 4, 6, boundary[0], boundary[1], boundary[2]})), std::invalid_argument);
        }
    }
    route.to(2, 0);
    auto runtime = tempo::detail::ComposerAccess::new_runtime(route);
    for (const auto& segment : runtime->segments_view()) {
        EXPECT_EQ(segment.constraints, (tempo::TrajectoryConstraints{3.5, 4, 6}));
    }
}

TEST_F(ComposerContractTest, StatefulSpeedChangesOnlyAffectFutureLegs) {
    auto route = tempo::Composer::start_at(0, 0, 0);
    route.speed(tempo::Speed::Crawl).to(1, 0);
    for (int x = 2; x <= 4; ++x) {
        route.to(x, 0);
        if (x == 2) route.speed(tempo::Speed::Full);
    }
    auto runtime = tempo::detail::ComposerAccess::new_runtime(route);
    const auto& segments = runtime->segments_view();
    const auto crawl = tempo::speed_of(tempo::Speed::Crawl, tempo::Tempo::config());
    const auto full = tempo::speed_of(tempo::Speed::Full, tempo::Tempo::config());
    EXPECT_EQ(segments[0].constraints, crawl);
    EXPECT_EQ(segments[1].constraints, crawl);
    EXPECT_EQ(segments[2].constraints, full);
    EXPECT_EQ(segments[3].constraints, full);
}

TEST_F(ComposerContractTest, EndAssignmentIsExclusiveAndKeepsLatestDeclarationOrder) {
    auto composer = tempo::Composer::start_at(0, 0, 0.25);

    // a whole-leg aim clears the waypoint heading. Repeated whole-leg aims
    // remove only the prior whole-leg aim and insert the winner at this call.
    composer.to(1.0, 0.0, 0.5)
        .aim_target(0.0, dynamic_angle(1.0))
        .aim_target(dynamic_angle(2.0))
        .aim_target(0.0, dynamic_angle(3.0))
        .aim_target(dynamic_angle(4.0))
        .aim_target(0.0, dynamic_angle(5.0));

    // a fraction-zero aim leaves the waypoint heading in place, which
    // advances the chain.
    composer.to(2.0, 0.0, 1.25)
        .aim_target(0.0, dynamic_angle(7.0));

    // a whole-leg aim leaves the baked chain unchanged for the next segment.
    composer.to(3.0, 0.0, 2.0).aim_target(dynamic_angle(8.0));
    composer.to(4.0, 0.0);

    auto auto_ = tempo::detail::ComposerAccess::new_runtime(composer);
    const auto& specs = auto_->segments_view();
    ASSERT_EQ(specs.size(), 4u);

    EXPECT_TRUE(specs[0].rotation.keyframes.empty());
    EXPECT_EQ(resolved_angles(specs[0]), (std::vector<double>{1.0, 3.0, 4.0, 5.0}));
    EXPECT_DOUBLE_EQ(specs[1].rotation.start_heading_rad, 0.25);

    ASSERT_EQ(specs[1].rotation.keyframes.size(), 1u);
    EXPECT_DOUBLE_EQ(specs[1].rotation.keyframes[0].at_fraction, 1.0);
    EXPECT_DOUBLE_EQ(specs[1].rotation.keyframes[0].angle_rad, 1.25);
    EXPECT_EQ(resolved_angles(specs[1]), (std::vector<double>{7.0}));

    EXPECT_TRUE(specs[2].rotation.keyframes.empty());
    EXPECT_EQ(resolved_angles(specs[2]), (std::vector<double>{8.0}));
    EXPECT_DOUBLE_EQ(specs[2].rotation.start_heading_rad, 1.25);
    EXPECT_DOUBLE_EQ(specs[3].rotation.start_heading_rad, 1.25);
}

TEST_F(ComposerContractTest, SuccessfulMovesTransferStateAndResetTheSource) {
    auto source = tempo::Composer::start_at(0, 0, 0.2);
    source.to(1.0, 0.0);

    tempo::Composer moved(std::move(source));
    moved.speed(tempo::Speed::Crawl);
    moved.to(2.0, 0.0);

    auto destination = tempo::Composer::start_at(9, 9, 0);
    destination.to(10.0, 9.0);

    destination = std::move(moved);
    EXPECT_THROW(tempo::detail::ComposerAccess::new_runtime(source), std::logic_error);
    EXPECT_THROW(tempo::detail::ComposerAccess::new_runtime(moved), std::logic_error);

    destination.to(3.0, 0.0);
    auto destination_auto = tempo::detail::ComposerAccess::new_runtime(destination);
    ASSERT_EQ(destination_auto->segments_view().size(), 3u);
    EXPECT_EQ(destination_auto->segments_view()[1].constraints,
              tempo::speed_of(tempo::Speed::Crawl, tempo::Tempo::config().constraints));

    source = tempo::Composer::start_at(4, 0, 0);
    source.to(5.0, 0.0);
    EXPECT_EQ(tempo::detail::ComposerAccess::new_runtime(source)->segment_count(), 1);
    moved = tempo::Composer::start_at(6, 0, 0);
    moved.to(7.0, 0.0);
    EXPECT_EQ(tempo::detail::ComposerAccess::new_runtime(moved)->segment_count(), 1);
}

TEST_F(ComposerContractTest, SelfMoveIsANoOp) {
    auto composer = tempo::Composer::start_at(0, 0, 0);
    composer.to(1.0, 0.0);
    tempo::Composer* self = &composer;
    composer = std::move(*self);
    EXPECT_EQ(tempo::detail::ComposerAccess::new_runtime(composer)->segment_count(), 1);
}

TEST_F(ComposerContractTest, InvalidInputsFailEagerly) {
    auto composer = tempo::Composer();
    EXPECT_THROW(composer.to(1.0, 0.0).give_up_after(std::nan("")), std::invalid_argument);
    EXPECT_THROW(composer.to(2.0, 0.0).give_up_after(-1.0), std::invalid_argument);

    // a rejected aim leaves its leg as it was, with no aim on it.
    auto rejected_aim = tempo::Composer::start_at(0, 0, 0);
    EXPECT_THROW(
        rejected_aim.to(1.0, 0.0).aim_target(tempo::Condition::progress(0.5),
                                             Translation2d{4.0, 4.0}),
        std::invalid_argument);
    rejected_aim.to(2.0, 0.0);
    auto rejected_runtime = tempo::detail::ComposerAccess::new_runtime(rejected_aim);
    EXPECT_EQ(rejected_runtime->segment_count(), 2);
    EXPECT_TRUE(rejected_runtime->segments_view()[0].aims.empty());
}

TEST_F(ComposerContractTest, ConditionRefusalsNameTheLeafAndTheAlternative) {
    int command = 0;
    auto trigger = tempo::Composer::start_at(0, 0, 0);
    trigger.to(1.0, 0.0);
    try {
        trigger.run(tempo::Condition::always(), &command);
        FAIL() << "always() fired a command mid-leg";
    } catch (const std::invalid_argument& error) {
        const std::string message = error.what();
        EXPECT_NE(message.find("Condition::always()"), std::string::npos) << message;
        EXPECT_NE(message.find("run(0, 1, ...)"), std::string::npos) << message;
    }

    auto aimed = tempo::Composer::start_at(0, 0, 0);
    try {
        aimed.to(1.0, 0.0).aim_target(tempo::Condition::progress(0.5),
                                      Translation2d{4.0, 4.0});
        FAIL() << "progress(...) armed an aim";
    } catch (const std::invalid_argument& error) {
        const std::string message = error.what();
        EXPECT_NE(message.find("a progress condition cannot start an aim"), std::string::npos)
            << message;
        EXPECT_NE(message.find("a fraction of the way along the leg"), std::string::npos)
            << message;
    }
}

TEST_F(ComposerContractTest, TracklessDifferentialRefusalNamesTheCppTankEntryPoint) {
    auto composer = tempo::Composer::start_at(1, 2, 0);
    composer.to(Translation2d{3, 2})
        .control(tempo::ControlTestAccess::of_base(tempo::Control::Base::Differential, 0.0, 0.0));
    try {
        (void)tempo::detail::ComposerAccess::new_runtime(composer);
        FAIL() << "freeze accepted a differential law with no resolvable track width";
    } catch (const std::logic_error& refusal) {
        // each binding names its own entry point in the same refusal.
        EXPECT_NE(std::string(refusal.what()).find("TempoConfig::with_tank(...)"),
                  std::string::npos)
            << refusal.what();
    }
}

TEST_F(ComposerContractTest, TankRouteTakesABias) {
    auto composer = tempo::Composer::start_at(1, 2, 0);
    composer.to(3.0, 2.0, tempo::Bias::Toward(-std::numbers::pi / 2, 0.6))
        .control(tempo::ControlTestAccess::of_base(tempo::Control::Base::Differential, 0.0, 0.6));
    auto runtime = tempo::detail::ComposerAccess::new_runtime(composer);
    const auto segments = nlohmann::json::parse(*tempo::TempoAutoTestAccess::route_json(*runtime))["segments"];
    ASSERT_TRUE(segments[0].contains("bias"));
    EXPECT_NEAR(segments[0]["bias"][0].get<double>(), 0.0, 1e-12);
    EXPECT_NEAR(segments[0]["bias"][1].get<double>(), -0.6, 1e-12);
}

// leg options bind to the leg they follow (mirrors Java LegOrderTest)

TEST_F(ComposerContractTest, StopAtEndStopsAtTheLegItFollows) {
    // "stop at A" is recorded on the wire as "B was entered through a stop",
    // because that is the segment whose entry speed it constrains. The authoring
    // surface must not leak that inversion.
    auto composer = tempo::Composer::start_at(0, 0, 0);
    composer.to(Translation2d{3, 0}).arrival(tempo::Arrival::Stop()).to(Translation2d{5, 0});

    auto auto_ = tempo::detail::ComposerAccess::new_runtime(composer);
    const auto& specs = auto_->segments_view();
    ASSERT_EQ(specs.size(), 2u);
    EXPECT_FALSE(specs[0].junction_from_previous.has_value());
    ASSERT_TRUE(specs[1].junction_from_previous.has_value());
    EXPECT_EQ(specs[1].junction_from_previous->kind, tempo::Junction::Kind::Stop);
}

TEST_F(ComposerContractTest, HooksAndCompletionBindToTheLegTheyFollow) {
    int before{}, during{}, arrive{}, fallback{};
    auto composer = tempo::Composer::start_at(0, 0, 0);
    composer.to(Translation2d{3, 0})
        .run_before(&before).run(0, 1, &during).run_after(&arrive)
        .give_up_after(2.5).run_on_failure(&fallback)
        .arrive_within(0.0254, 0.035)
        .to(Translation2d{5, 0});

    auto auto_ = tempo::detail::ComposerAccess::new_runtime(composer);
    const auto& specs = auto_->segments_view();
    ASSERT_EQ(specs.size(), 2u);
    EXPECT_EQ(specs[0].run_before.size(), 1u);
    EXPECT_EQ(specs[0].timed_triggers.size(), 1u);
    EXPECT_EQ(specs[0].run_after.size(), 1u);
    ASSERT_TRUE(specs[0].fail_case_timeout_s.has_value());
    EXPECT_NEAR(*specs[0].fail_case_timeout_s, 2.5, 1e-12);
    EXPECT_EQ(specs[0].fail_case_fallback, &fallback);

    EXPECT_TRUE(specs[1].run_before.empty());
    EXPECT_FALSE(specs[1].fail_case_timeout_s.has_value());
}

TEST_F(ComposerContractTest, AnOptionBeforeAnyLegSaysWhatToDoAndOnFailureArmsOnAStallAlone) {
    // sticky options are legal before the first leg (they set route state)...
    auto no_leg = tempo::Composer::start_at(0, 0, 0);
    no_leg.speed(tempo::Speed::Full);
    no_leg.arrival(tempo::Arrival::Stop());
    // ...but per-leg one-shots still need a leg to bind to, and say so.
    int command{};
    EXPECT_THROW(no_leg.give_up_after(2.0), std::logic_error);
    EXPECT_THROW(no_leg.run(0, 1, &command), std::logic_error);

    auto no_deadline = tempo::Composer::start_at(0, 0, 0);
    no_deadline.to(Translation2d{3, 0});
    int fallback{};
    no_deadline.run_on_failure(&fallback);
    auto auto_ = tempo::detail::ComposerAccess::new_runtime(no_deadline);
    const auto& spec = auto_->segments_view()[0];
    EXPECT_EQ(spec.fail_case_fallback, &fallback);
    EXPECT_FALSE(spec.fail_case_timeout_s.has_value()) << "only a stall can fire it";
}

TEST_F(ComposerContractTest, ProgressAndMatchTimeLandOnTheModesTheyName) {
    int at_progress{}, at_clock{};
    auto composer = tempo::Composer::start_at(0, 0, 0);
    composer.to(Translation2d{3, 0})
        .run(tempo::Condition::progress(0.75), &at_progress)
        .run(tempo::Condition::match_time(5.0), &at_clock);

    auto auto_ = tempo::detail::ComposerAccess::new_runtime(composer);
    const auto& triggers = auto_->segments_view()[0].timed_triggers;
    ASSERT_EQ(triggers.size(), 2u);
    EXPECT_EQ(triggers[0].mode, tempo::TimedTrigger::Mode::PathProgress);
    EXPECT_NEAR(triggers[0].value, 0.75, 1e-12);
    EXPECT_EQ(triggers[1].mode, tempo::TimedTrigger::Mode::AutoSeconds);
    EXPECT_NEAR(triggers[1].value, 5.0, 1e-12);
}

TEST_F(ComposerContractTest, RemainingIsALegTriggerCarryingItsDistance) {
    int near{};
    auto composer = tempo::Composer::start_at(0, 0, 0);
    composer.to(Translation2d{4, 0}).run(tempo::Condition::remaining(1.25), &near);

    auto auto_ = tempo::detail::ComposerAccess::new_runtime(composer);
    const auto& triggers = auto_->segments_view()[0].timed_triggers;
    ASSERT_EQ(triggers.size(), 1u);
    EXPECT_EQ(triggers[0].mode, tempo::TimedTrigger::Mode::Condition);
    EXPECT_NEAR(triggers[0].value, 1.25, 1e-12);
    ASSERT_TRUE(triggers[0].condition.has_value());
    EXPECT_EQ(triggers[0].condition->kind(), tempo::Condition::Kind::Remaining);

    for (double bad : {0.0, -1.0, std::numeric_limits<double>::quiet_NaN(),
                       std::numeric_limits<double>::infinity()}) {
        EXPECT_THROW(tempo::Condition::remaining(bad), std::invalid_argument) << bad;
    }
}



} // namespace
