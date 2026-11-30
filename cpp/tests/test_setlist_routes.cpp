// connecting drives decided on the robot: a route after the auto's first
// compares the live pose with its start as it begins, whatever ran before it,
// and drives there first when the robot misses it. Only the auto's first route
// localizes. Mirrors Java SetlistRouteTest and RouteJoinTest.

#include "internal/AllianceSource.h"
#include <gtest/gtest.h>

#include "console_capture.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <limits>
#include <numbers>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "setlist_harness.h"
#include "test_access.h"
#include "tempo/Field.h"
#include "tempo/Mirroring.h"
#include "internal/RouteJoin.h"
#include "test_time.h"
#include "geometry.h"

namespace {

using Access = tempo::detail::SetlistAccess;
using NodePtr = std::shared_ptr<const Access::Node>;
using Policy = tempo::detail::OccurrenceResetPolicy;
using setlist_test::distance;
using setlist_test::FakeCommand;
using setlist_test::Harness;

class FakeDefinition final {};

/// the frozen tree, for example `sequence(route, route)`.
std::string shape(const NodePtr& node) {
    auto shapes = [&](const char* name) {
        std::string result = std::string(name) + "(";
        const auto& children = Access::children(*node);
        for (std::size_t i = 0; i < children.size(); ++i) {
            if (i > 0) result += ", ";
            result += shape(children[i]);
        }
        return result + ")";
    };
    switch (Access::kind(*node)) {
        case Access::NodeKind::Composer: return "route";
        case Access::NodeKind::Opaque: return "command";
        case Access::NodeKind::Wait: return "wait";
        case Access::NodeKind::Nested:
        case Access::NodeKind::Sequence: return shapes("sequence");
        case Access::NodeKind::Parallel: return shapes("parallel");
        case Access::NodeKind::Race: return shapes("race");
        case Access::NodeKind::Deadline: return shapes("deadline");
        case Access::NodeKind::When: return shapes("when");
    }
    return "?";
}

std::string shape(tempo::Setlist& setlist) { return shape(Access::root(*Access::freeze(setlist))); }

/// a native step: a drive command owns the drivetrain token.
tempo::detail::OpaqueRunnable opaque_command(FakeCommand& command, bool owns_drive) {
    std::vector<const void*> requirements = command.requirements;
    if (owns_drive) requirements.push_back(Access::drive_requirement_token());
    return Access::make_opaque(std::make_shared<FakeDefinition>(), &command,
                               std::move(requirements), owns_drive);
}

tempo::Composer route(const Pose2d& start, const Pose2d& end) {
    return tempo::Composer::start_at(start).to(end);
}

class SetlistRouteTest : public ::testing::Test {
protected:
    void SetUp() override {
        configure(false);
        harness_ = std::make_unique<Harness>();
    }
    void TearDown() override {
        harness_.reset();
        tempo::Tempo::reset_for_testing();
    }

    static void configure(bool tank) {
        tempo::detail::RobotConfig config;
        config.robot_radius_m = 0.2;
        if (tank) {
            config.drivetrain_type = tempo::DrivetrainType::Differential;
            config.track_width_m = 0.6;
        }
        tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(setlist_test::kPack));
        tempo::Tempo::configure(config);
        tempo::detail::alliance_source_for_testing([] { return tempo::Alliance::Blue; });
    }

    Harness& h() { return *harness_; }

    void expect_reached(const Translation2d& target) {
        EXPECT_LE(distance(h().pose(), target),
                  tempo::Tempo::config().default_translation_tolerance_m + 1e-9)
            << "the robot ended at " << h().pose().x_m << ", " << h().pose().y_m;
    }

    /// the connecting drive before `step`'s route leaves the robot on the
    /// route's start within the arrival tolerance, and the route reaches its
    /// first target only after that.
    void expect_arrives_at_start_before_first_target(std::size_t step, const Pose2d& start,
            const Translation2d& first_target, bool check_heading = true) {
        const double translation_tol_m = tempo::Tempo::config().default_translation_tolerance_m;
        const double rotation_tol_rad = tempo::Tempo::config().default_rotation_tolerance_rad;
        const auto& ticks = h().ticks;
        const std::size_t route_start = h().route_start(step);
        ASSERT_LT(route_start, ticks.size()) << "route step " << step << " never ran";
        std::size_t connector_start = route_start;
        for (std::size_t i = 0; i < ticks.size(); ++i) {
            if (ticks[i].step == step) { connector_start = i; break; }
        }
        const auto& handoff = ticks[route_start].pose;
        // a drive that flows into its route hands over moving, within the
        // moving handover distance of the start, as a leg flowing into the
        // next one does
        const auto& speeds = ticks[route_start].speeds;
        const double within = std::hypot(speeds.vx_mps, speeds.vy_mps) > 1e-9
            ? std::max(translation_tol_m,
                       tempo::Tempo::config().replan.tracking_error_threshold_m)
            : translation_tol_m;
        EXPECT_LE(distance(handoff, {start.x_m, start.y_m}), within + 1e-9)
            << "route started " << distance(handoff, {start.x_m, start.y_m})
            << " m from its authored start";
        if (check_heading) {
            EXPECT_LE(std::abs(std::atan2(std::sin(handoff.heading_rad - start.heading_rad),
                                          std::cos(handoff.heading_rad - start.heading_rad))),
                      rotation_tol_rad + 1e-9);
        }
        for (std::size_t i = connector_start; i < route_start; ++i) {
            EXPECT_GT(distance(ticks[i].pose, first_target), translation_tol_m)
                << "robot reached the first target before the connecting drive finished";
        }
        bool reached = distance(h().pose(), first_target) <= translation_tol_m;
        for (std::size_t i = route_start; i < ticks.size(); ++i) {
            reached = reached || distance(ticks[i].pose, first_target) <= translation_tol_m;
        }
        EXPECT_TRUE(reached) << "route never reached its first target";
    }

private:
    std::unique_ptr<Harness> harness_;
};

TEST(RouteJoinTest, EverySharedCaseDecidesAsRecorded) {
    std::ifstream file(std::string(TEMPO_REPO_ROOT) + "/tests/fixtures/sequencing/routeJoins.json");
    ASSERT_TRUE(file.good());
    const auto fixture = nlohmann::json::parse(file);
    ASSERT_FALSE(fixture["cases"].empty());
    // a pose component: a number, or "inf", "-inf" or "nan", which JSON cannot spell.
    const auto component = [](const nlohmann::json& value) {
        if (value.is_string()) {
            const auto text = value.get<std::string>();
            if (text == "inf") return std::numeric_limits<double>::infinity();
            if (text == "-inf") return -std::numeric_limits<double>::infinity();
            return std::numeric_limits<double>::quiet_NaN();
        }
        return value.get<double>();
    };
    const auto pose = [&](const nlohmann::json& values) {
        return Pose2d{component(values[0]), component(values[1]), component(values[2])};
    };
    for (const auto& c : fixture["cases"]) {
        // no route before the join: the default arrival tolerance applies.
        const auto& tolerance =
            c["previous"].is_null() ? fixture["defaultTolerance"] : c["previous"];
        std::optional<std::array<double, 5>> flow;
        if (c.contains("flow")) {
            const auto& travel = c["flow"]["travel"];
            flow = std::array<double, 5>{component(travel[0]), component(travel[1]), 0.0,
                                         c["flow"]["reachM"].get<double>(), 1.0};
        }
        EXPECT_EQ(tempo::detail::needs_connector(pose(c["live"]), pose(c["start"]),
                                                 c["compareHeading"].get<bool>(),
                                                 c["differential"].get<bool>(),
                                                 tolerance[0].get<double>(),
                                                 tolerance[1].get<double>(), flow),
                  c["connect"].get<bool>())
            << c["name"].get<std::string>();
    }
}

TEST(RouteJoinTest, EverySharedHeadingCaseDecidesAsRecorded) {
    std::ifstream file(std::string(TEMPO_REPO_ROOT) + "/tests/fixtures/sequencing/routeJoins.json");
    ASSERT_TRUE(file.good());
    const auto fixture = nlohmann::json::parse(file);
    ASSERT_FALSE(fixture["headingCompared"].empty());
    for (const auto& c : fixture["headingCompared"]) {
        const auto previous = c["previousEnd"].get<std::string>();
        const auto next = c["nextStart"].get<std::string>();
        EXPECT_EQ(tempo::detail::compares_heading(previous != "dynamic", next == "free"),
                  c["compareHeading"].get<bool>())
            << previous << " -> " << next;
    }
}

TEST_F(SetlistRouteTest, TheFrozenTreeHoldsNoConnectingDrives) {
    auto first = route({0, 0, 0}, {1, 0, std::numbers::pi});
    auto far = route({3, 0, 0}, {4, 0, 0});
    auto joined = tempo::Setlist::named("far");
    joined.drive(first).drive(far);
    EXPECT_EQ(shape(joined), "sequence(route, route)");
    auto compiled = h().compile(joined);
    ASSERT_EQ(compiled.steps.size(), 2u);
    auto* first_step = Harness::connecting_step(*compiled.steps[0]);
    auto* second_step = Harness::connecting_step(*compiled.steps[1]);
    ASSERT_NE(first_step, nullptr);
    ASSERT_NE(second_step, nullptr);
    EXPECT_EQ(first_step->route().reset(), std::nullopt)
        << "the route that may be the auto's first resets by its own setting";
    EXPECT_EQ(second_step->route().reset(), std::optional<bool>(false))
        << "a route after it never resets";
    EXPECT_EQ(first_step->last_connector(), nullptr);
    EXPECT_EQ(second_step->last_connector(), nullptr) << "a connecting drive built at freeze";

    // the drive to the far route's start is decided as that route starts.
    compiled.run->mark_start(h().t);
    ASSERT_TRUE(h().run_step(compiled, 0, 20.0));
    ASSERT_TRUE(h().run_step(compiled, 1, 20.0));
    EXPECT_FALSE(first_step->connected()) << "the auto's first route never connects";
    EXPECT_TRUE(second_step->connected());
}

TEST_F(SetlistRouteTest, AJoinThatMeetsRunsTheRouteDirectly) {
    auto first = route({2, 2, 0}, {4, 2, 0}).reset_odometry(true);
    auto second = route({4, 2, 0}, {6, 2, 0});
    auto joined = tempo::Setlist::named("meets");
    joined.drive(first).drive(second);
    auto compiled = h().compile(joined);
    compiled.run->mark_start(h().t);
    ASSERT_TRUE(h().run_step(compiled, 0, 20.0));
    // the robot stands inside the join tolerance of the second route's start.
    h().place({4.006, 2.004, 0.9 * std::numbers::pi / 180.0});
    ASSERT_TRUE(h().run_step(compiled, 1, 20.0));
    EXPECT_FALSE(Harness::connected(*compiled.steps[1]));
    EXPECT_EQ(h().resets.size(), 1u) << "only the first route localizes";
    expect_reached({6, 2});
}

TEST_F(SetlistRouteTest, RoutesThatEndInsideTheirArrivalToleranceChainWithoutConnectingDrives) {
    auto a = tempo::Composer::start_at(2, 2, 0).reset_odometry(true);
    a.to(Pose2d{5, 3, 0.5});
    auto b = route({5, 3, 0.5}, {8, 2, 0});
    auto c = route({8, 2, 0}, {8, 6, 1.0});
    auto chain = tempo::Setlist::named("chain");
    chain.drive(a).drive(b).drive(c);
    auto compiled = h().compile(chain);
    compiled.run->mark_start(h().t);
    // each route stops inside the default 5 cm / 3 degree tolerance of the next one's
    // start, more than a centimeter and a degree off it, as a robot that settles short does
    constexpr double kDegree = std::numbers::pi / 180.0;
    const Pose2d settled[] = {{5.03, 2.98, 0.5 + 2 * kDegree}, {7.97, 2.03, -2 * kDegree}};
    ASSERT_TRUE(h().run_step(compiled, 0, 20.0));
    for (std::size_t step = 1; step < 3; ++step) {
        const auto& from = settled[step - 1];
        h().place(from);
        ASSERT_TRUE(h().run_step(compiled, step, 20.0));
        EXPECT_FALSE(Harness::connected(*compiled.steps[step])) << "route " << step
            << " connected from (" << from.x_m << ", " << from.y_m << ")";
    }
    expect_reached({8, 6});
}

TEST_F(SetlistRouteTest, TheEndedRoutesOwnArrivalToleranceDecidesTheJoin) {
    auto loose = tempo::Composer::start_at(2, 2, 0).reset_odometry(true);
    loose.to(Pose2d{4, 2, 0}).arrive_within(0.2, 10.0 * std::numbers::pi / 180.0);
    auto second = route({4, 2, 0}, {6, 2, 0});
    FakeCommand nudge{"nudge", {}, 0};
    auto joined = tempo::Setlist::named("loose");
    joined.drive(loose);
    Access::run(joined, opaque_command(nudge, true));
    joined.drive(second);
    auto compiled = h().compile(joined);
    compiled.run->mark_start(h().t);

    // 15 cm and 8 degrees off is inside the 20 cm / 10 degree tolerance the
    // route ended with, so the next route runs from there.
    ASSERT_TRUE(h().run_step(compiled, 0, 20.0));
    EXPECT_NEAR(compiled.run->join_translation_tolerance_m(), 0.2, 1e-12);
    h().place({4.15, 2, 8.0 * std::numbers::pi / 180.0});
    ASSERT_TRUE(h().run_step(compiled, 2, 20.0));
    EXPECT_FALSE(Harness::connected(*compiled.steps[2]));

    // after a drive command no route precedes the join, so the default applies.
    ASSERT_TRUE(h().run_step(compiled, 1, 1.0));
    EXPECT_TRUE(std::isnan(compiled.run->join_translation_tolerance_m()));
    h().place({4.15, 2, 0});
    ASSERT_TRUE(h().run_step(compiled, 2, 20.0));
    EXPECT_TRUE(Harness::connected(*compiled.steps[2]));
}

TEST_F(SetlistRouteTest, ATranslationMissDrivesToTheStartBeforeTheRouteRuns) {
    const Pose2d entry{6, 5, std::numbers::pi / 2};
    auto first = route({2, 2, 0}, {4, 2, 0}).reset_odometry(true);
    auto second = route(entry, {6, 8, std::numbers::pi / 2});
    auto gap = tempo::Setlist::named("translation gap");
    gap.drive(first).drive(second);
    auto compiled = h().run_steps(gap, 20.0);
    EXPECT_TRUE(Harness::connected(*compiled.steps[1]));
    expect_arrives_at_start_before_first_target(1, entry, {6, 8});
}

TEST_F(SetlistRouteTest, ARouteThatReadsItsTargetAsItStartsIsStillDrivenTo) {
    // an authored start whose first leg reads its target from a supplier and
    // runs a command first: the robot left off that start is driven there
    // before the route runs, as for any other route
    const Pose2d entry{6, 5, std::numbers::pi / 2};
    auto first = route({2, 2, 0}, {4, 2, 0}).reset_odometry(true);
    int ran = 0;
    auto second = tempo::Composer::start_at(entry.x_m, entry.y_m, entry.heading_rad);
    second.to([] { return std::optional<Pose2d>(Pose2d{6, 8, std::numbers::pi / 2}); })
        .run_before([&ran] { ++ran; });
    auto gap = tempo::Setlist::named("supplied target gap");
    gap.drive(first).drive(second);
    auto compiled = h().run_steps(gap, 20.0);
    EXPECT_EQ(ran, 1);
    EXPECT_TRUE(Harness::connected(*compiled.steps[1]));
    expect_arrives_at_start_before_first_target(1, entry, {6, 8});
}

TEST_F(SetlistRouteTest, AHeadingOnlyMissTurnsInPlace) {
    const Pose2d entry{4, 2, std::numbers::pi / 2};
    auto first = route({2, 2, 0}, {4, 2, 0}).reset_odometry(true);
    auto second = route(entry, {4, 5, std::numbers::pi / 2});
    auto turn = tempo::Setlist::named("heading gap");
    turn.drive(first).drive(second);
    auto compiled = h().run_steps(turn, 20.0);
    EXPECT_TRUE(Harness::connected(*compiled.steps[1]));
    double drift = 0.0;
    for (const auto& tick : h().ticks) {
        if (tick.connecting) drift = std::max(drift, distance(tick.pose, {4, 2}));
    }
    EXPECT_LT(drift, 0.1) << "the connecting drive translated " << drift << " m while turning";
    expect_arrives_at_start_before_first_target(1, entry, {4, 5});
}

// the largest gap between the robot's heading and the heading its route commands.
static double route_heading_gap(const Harness& harness, std::size_t step) {
    double gap = -1.0;
    for (const auto& tick : harness.ticks) {
        if (tick.step != step || tick.connecting || !tick.reference) continue;
        gap = std::max(gap, std::abs(std::remainder(
                                tick.reference->heading_rad - tick.pose.heading_rad, 2 * std::numbers::pi)));
    }
    EXPECT_GE(gap, 0.0) << "the route commanded no heading";
    return gap;
}

TEST_F(SetlistRouteTest, ARouteThatEndsWithNoHeadingRequiredStillJoinsTheNextStartHeading) {
    auto free = tempo::Composer::start_at(2, 2, 0).reset_odometry(true);
    free.to(4, 2);
    auto second = route({4, 2, std::numbers::pi / 2}, {6, 2, std::numbers::pi / 2});
    auto joined = tempo::Setlist::named("free end");
    joined.drive(free).drive(second);
    auto compiled = h().compile(joined);
    compiled.run->mark_start(h().t);
    ASSERT_TRUE(h().run_step(compiled, 0, 20.0));
    EXPECT_TRUE(compiled.run->compare_heading());
    h().ticks.clear();
    ASSERT_TRUE(h().run_step(compiled, 1, 20.0));
    EXPECT_TRUE(Harness::connected(*compiled.steps[1]))
        << "the robot faces 0 and the next route starts facing +y";
    const double gap = route_heading_gap(h(), 1);
    EXPECT_LT(gap, 0.1) << "the route commanded a heading " << gap << " rad from the robot's";
}

TEST_F(SetlistRouteTest, ARouteThatStartsWithNoHeadingRequiredDrivesFromTheRobotsHeading) {
    auto first = route({2, 2, 0}, {4, 2, 0}).reset_odometry(true);
    auto free = tempo::Composer::start_at(4, 2, std::numbers::pi / 2);
    free.to(6, 2);
    auto joined = tempo::Setlist::named("free start");
    joined.drive(first).drive(free);
    auto compiled = h().compile(joined);
    compiled.run->mark_start(h().t);
    ASSERT_TRUE(h().run_step(compiled, 0, 20.0));
    h().place({4, 2, 0.7});
    h().ticks.clear();
    ASSERT_TRUE(h().run_step(compiled, 1, 20.0));
    EXPECT_FALSE(Harness::connected(*compiled.steps[1]))
        << "a route that starts with no heading required is joined by position";
    const double gap = route_heading_gap(h(), 1);
    EXPECT_LT(gap, 1e-6) << "the route commanded a heading " << gap << " rad from the robot's";
}

TEST_F(SetlistRouteTest, TheDriveToAStartThatNamesNoHeadingArrivesOnItsAuthoredHeading) {
    auto first = route({2, 2, 0}, {4, 2, 0}).reset_odometry(true);
    auto free = tempo::Composer::start_at(4, 4, std::numbers::pi / 2);
    free.to(6, 4);
    auto joined = tempo::Setlist::named("free start far");
    joined.drive(first).drive(free);
    auto compiled = h().compile(joined);
    compiled.run->mark_start(h().t);
    ASSERT_TRUE(h().run_step(compiled, 0, 20.0));
    h().place({4, 2, 0.7});
    h().ticks.clear();
    ASSERT_TRUE(h().run_step(compiled, 1, 20.0));
    EXPECT_TRUE(Harness::connected(*compiled.steps[1]));
    // a holonomic connecting drive ends on the route's authored start pose, heading included
    double arrived = std::numeric_limits<double>::quiet_NaN();
    for (const auto& tick : h().ticks) {
        if (tick.connecting) arrived = tick.pose.heading_rad;
    }
    EXPECT_NEAR(arrived, std::numbers::pi / 2, 3.0 * std::numbers::pi / 180.0)
        << "the connecting drive arrived facing " << arrived << " rad";
    const double gap = route_heading_gap(h(), 1);
    EXPECT_LT(gap, 1e-6) << "the route commanded a heading " << gap << " rad from the robot's";
}

TEST_F(SetlistRouteTest, TheHeadingIsNotComparedAfterARouteThatEndsOnADynamicHeading) {
    auto aimed = tempo::Composer::start_at(2, 2, 0).reset_odometry(true);
    aimed.to(4, 2).aim_target(Translation2d{10, 10});
    auto second = route({4, 2, 0}, {6, 2, 0});
    auto joined = tempo::Setlist::named("aimed");
    joined.drive(aimed).drive(second);
    auto compiled = h().compile(joined);
    compiled.run->mark_start(h().t);
    ASSERT_TRUE(h().run_step(compiled, 0, 20.0));
    EXPECT_FALSE(compiled.run->compare_heading());
    h().place({4, 2, 0.7});
    ASSERT_TRUE(h().run_step(compiled, 1, 20.0));
    EXPECT_FALSE(Harness::connected(*compiled.steps[1]))
        << "a dynamic exit heading is compared by translation only";
}

// the core starts a holding leg after a leg a reactive aim alone steers at the
// heading the aim left, so the route's exit heading is the match's and the next
// route is joined by translation only.
TEST_F(SetlistRouteTest, TheHeadingIsNotComparedAfterHoldingLegsThatFollowAReactiveAim) {
    auto aimed = tempo::Composer::start_at(2, 2, 0).reset_odometry(true);
    aimed.to(4, 2).aim_target(Translation2d{10, 10}).to(4, 3);
    auto second = route({4, 3, 0}, {6, 3, 0});
    auto joined = tempo::Setlist::named("aimed then held");
    joined.drive(aimed).drive(second);
    auto compiled = h().compile(joined);
    compiled.run->mark_start(h().t);
    ASSERT_TRUE(h().run_step(compiled, 0, 20.0));
    EXPECT_FALSE(compiled.run->compare_heading());
    h().place({4, 3, 0.7});
    ASSERT_TRUE(h().run_step(compiled, 1, 20.0));
    EXPECT_FALSE(Harness::connected(*compiled.steps[1]))
        << "the held legs keep the aim's heading, so only translation is compared";
}

TEST_F(SetlistRouteTest, ADriveCommandBetweenRoutesIsJudgedByWhereItLeftTheRobot) {
    auto first = route({2, 2, 0}, {4, 2, 0}).reset_odometry(true);
    auto second = route({4, 2, 0}, {6, 2, 0});
    FakeCommand nudge{"nudge", {}, 0};
    auto opaque = tempo::Setlist::named("drive between");
    opaque.drive(first);
    Access::run(opaque, opaque_command(nudge, true));
    opaque.drive(second);
    auto compiled = h().compile(opaque);
    ASSERT_EQ(compiled.steps.size(), 3u);
    compiled.run->mark_start(h().t);
    ASSERT_TRUE(h().run_step(compiled, 0, 20.0));

    // a drive command that leaves the robot on the start needs no connecting drive.
    ASSERT_TRUE(h().run_step(compiled, 1, 1.0));
    EXPECT_EQ(nudge.events.front(), "initialize");
    h().place({4, 2, 0});
    ASSERT_TRUE(h().run_step(compiled, 2, 20.0));
    EXPECT_FALSE(Harness::connected(*compiled.steps[2]));

    // one that leaves it a meter away does.
    h().ticks.clear();
    ASSERT_TRUE(h().run_step(compiled, 1, 1.0));
    h().place({4, 3, 0});
    ASSERT_TRUE(h().run_step(compiled, 2, 20.0));
    EXPECT_TRUE(Harness::connected(*compiled.steps[2]));
    expect_arrives_at_start_before_first_target(2, {4, 2, 0}, {6, 2});
}

TEST_F(SetlistRouteTest, ADriveCommandMakesTheHeadingCountAgain) {
    auto aimed = tempo::Composer::start_at(2, 2, 0).reset_odometry(true);
    aimed.to(4, 2).aim_target(Translation2d{10, 10});
    auto second = route({4, 2, 0}, {6, 2, 0});
    FakeCommand nudge{"nudge", {}, 0};
    auto joined = tempo::Setlist::named("aimed then drive");
    joined.drive(aimed);
    Access::run(joined, opaque_command(nudge, true));
    joined.drive(second);
    auto compiled = h().compile(joined);
    compiled.run->mark_start(h().t);
    ASSERT_TRUE(h().run_step(compiled, 0, 20.0));
    EXPECT_FALSE(compiled.run->compare_heading());
    ASSERT_TRUE(h().run_step(compiled, 1, 1.0));
    EXPECT_TRUE(compiled.run->compare_heading());
    h().place({4, 2, 0.7});
    ASSERT_TRUE(h().run_step(compiled, 2, 20.0));
    EXPECT_TRUE(Harness::connected(*compiled.steps[2]));
}

TEST_F(SetlistRouteTest, ARouteThatEndedEarlyIsFollowedByADriveToTheNextStart) {
    auto early = tempo::Composer::start_at(2, 2, 0).reset_odometry(true);
    early.to(8, 2).end_when([this] { return h().pose().x_m > 4.0; });
    auto second = route({8, 2, 0}, {8, 5, 0});
    auto joined = tempo::Setlist::named("ended early");
    joined.drive(early).drive(second);
    auto compiled = h().run_steps(joined, 20.0);
    ASSERT_TRUE(h().last_pose(0));
    EXPECT_LT(h().last_pose(0)->x_m, 7.0) << "the first route ended short of its target";
    EXPECT_TRUE(Harness::connected(*compiled.steps[1]));
    expect_arrives_at_start_before_first_target(1, {8, 2, 0}, {8, 5});
}

TEST_F(SetlistRouteTest, ARouteInterruptedPartWayIsFollowedByADriveToTheNextStart) {
    // what a race or a deadline does to a route: end it wherever it is.
    auto first = route({2, 2, 0}, {8, 2, 0}).reset_odometry(true);
    auto second = route({8, 2, 0}, {8, 5, 0});
    auto raced = tempo::Setlist::named("raced");
    raced.drive(first).drive(second);
    auto compiled = h().compile(raced);
    compiled.run->mark_start(h().t);
    EXPECT_FALSE(h().run_step(compiled, 0, 1.0))
        << "a second of an eight-meter route does not finish it";
    EXPECT_LT(h().pose().x_m, 7.0);
    ASSERT_TRUE(h().run_step(compiled, 1, 20.0));
    EXPECT_TRUE(Harness::connected(*compiled.steps[1]));
    expect_arrives_at_start_before_first_target(1, {8, 2, 0}, {8, 5});
}

TEST_F(SetlistRouteTest, AnInterruptedConnectingDriveEndsWithoutStartingItsRoute) {
    auto first = route({2, 2, 0}, {4, 2, 0}).reset_odometry(true);
    auto second = route({12, 2, 0}, {14, 2, 0});
    auto gap = tempo::Setlist::named("interrupted connector");
    gap.drive(first).drive(second);
    auto compiled = h().compile(gap);
    compiled.run->mark_start(h().t);
    ASSERT_TRUE(h().run_step(compiled, 0, 20.0));
    EXPECT_FALSE(h().run_step(compiled, 1, 0.5));
    auto* step = Harness::connecting_step(*compiled.steps[1]);
    ASSERT_NE(step, nullptr);
    EXPECT_TRUE(step->connected());
    EXPECT_FALSE(step->route_started()) << "the route never started";
    EXPECT_TRUE(compiled.run->compare_heading()) << "a connecting drive ends on a fixed heading";
}

TEST_F(SetlistRouteTest, NestedSetlistsDecideTheirJoinsOnTheRobot) {
    auto first = route({2, 2, 0}, {4, 2, 0}).reset_odometry(true);
    auto second = route({6, 2, 0}, {8, 2, 0});
    auto third = route({8, 2, 0}, {8, 4, 0});
    auto nested = tempo::Setlist::named("nested");
    nested.drive(second).drive(third);
    auto outer = tempo::Setlist::named("outer");
    outer.drive(first).then(nested);
    EXPECT_EQ(shape(outer), "sequence(route, sequence(route, route))");

    auto compiled = h().run_steps(outer, 20.0);
    ASSERT_EQ(compiled.steps.size(), 3u);
    EXPECT_TRUE(Harness::connected(*compiled.steps[1]))
        << "the nested Setlist's first route is not the auto's first";
    expect_arrives_at_start_before_first_target(1, {6, 2, 0}, {8, 2});
    EXPECT_EQ(h().resets.size(), 1u);

    // run on its own, the nested Setlist's first route is the auto's first.
    auto alone = h().compile(nested);
    EXPECT_EQ(Harness::connecting_step(*alone.steps[0])->route().reset(), std::nullopt);
    EXPECT_EQ(Harness::connecting_step(*alone.steps[1])->route().reset(),
              std::optional<bool>(false));
}

TEST_F(SetlistRouteTest, ATankTranslationGapConnectsWithoutStrafing) {
    configure(true);
    const Pose2d entry{6, 5, std::numbers::pi / 2};
    auto first = route({2, 2, 0}, {4, 2, 0}).reset_odometry(true);
    auto second = route(entry, {6, 8, std::numbers::pi / 2});
    auto gap = tempo::Setlist::named("tank translation gap");
    gap.drive(first).drive(second);
    auto compiled = h().run_steps(gap, 20.0);
    EXPECT_TRUE(Harness::connected(*compiled.steps[1]));
    for (const auto& tick : h().ticks) {
        EXPECT_EQ(tick.speeds.vy_mps, 0.0) << "a tank never strafes; step " << tick.step
            << " at (" << tick.pose.x_m << ", " << tick.pose.y_m << ")";
    }
    // a tank's heading follows its path, so the handoff is checked on translation.
    expect_arrives_at_start_before_first_target(1, entry, {6, 8}, false);
}

TEST_F(SetlistRouteTest, ATankNeverStrafesAndLeavesAHeadingOnlyGapToItsRoute) {
    configure(true);
    auto first = route({2, 2, 0}, {4, 2, 0}).reset_odometry(true);
    auto second = route({4, 2, std::numbers::pi / 2}, {4, 5, std::numbers::pi / 2});
    auto turn = tempo::Setlist::named("tank heading gap");
    turn.drive(first).drive(second);
    auto compiled = h().run_steps(turn, 20.0);
    // a tank's connecting drive ends on arriving in position, so it cannot turn
    // the robot in place; the heading is not compared and the route turns onto
    // its own path.
    EXPECT_FALSE(Harness::connected(*compiled.steps[1]));
    expect_reached({4, 5});
    for (const auto& tick : h().ticks) {
        EXPECT_EQ(tick.speeds.vy_mps, 0.0) << "a tank never strafes; step " << tick.step
            << " at (" << tick.pose.x_m << ", " << tick.pose.y_m << ")";
    }
}

TEST_F(SetlistRouteTest, AConnectingDriveWithNoPlannableRouteIsSkippedAndFailsTheRun) {
    // the later route's own avoid region covers its start, so the drive there
    // cannot plan and is skipped; the run fails without driving its route.
    auto first = route({2, 2, 0}, {4, 2, 0}).reset_odometry(true);
    auto second = tempo::Composer::start_at(8, 2, 0)
        .avoid(tempo::Region::rectangle(7.5, 1.5, 8.5, 2.5)).to(Pose2d{10, 2, 0});
    auto gap = tempo::Setlist::named("unplannable gap");
    gap.drive(first).drive(second);
    auto compiled = h().compile(gap);
    compiled.run->mark_start(h().t);
    ASSERT_TRUE(h().run_step(compiled, 0, 20.0));
    auto* step = Harness::connecting_step(*compiled.steps[1]);
    ASSERT_NE(step, nullptr);
    bool route_ran = false;
    const std::string console = setlist_test::capture_stderr([&] {
        EXPECT_TRUE(h().run(*step, 1, 20.0, [&] {
            route_ran = route_ran || step->route().runtime() != nullptr;
        }, false));
    });
    EXPECT_TRUE(step->connected()) << "the connecting drive never ran";
    // the skip is printed as the connecting drive ends, and names it as the
    // drive to the next route's start.
    EXPECT_NE(console.find("[Tempo] the drive to the next route's start (target 8.000, 2.000)"
                           " has no plannable route; skipped"),
              std::string::npos) << console;
    EXPECT_FALSE(step->route_started());
    EXPECT_FALSE(route_ran) << "the route drove after the skip";
}

TEST_F(SetlistRouteTest, AConnectingDriveRunsAtTheRobotsOwnLimits) {
    auto first = route({2, 2, 0}, {4, 2, 0}).reset_odometry(true);
    auto limited = tempo::Composer::start_at(8, 2, 0).limits(1.5, 2.0, 3.0).to(
        Pose2d{10, 2, 0});
    auto half = tempo::Composer::start_at(12, 2, 0).speed(tempo::Speed::Half).to(
        Pose2d{14, 2, 0});
    auto gaps = tempo::Setlist::named("limited gaps");
    gaps.drive(first).drive(limited).drive(half);
    auto compiled = h().compile(gaps);
    ASSERT_EQ(compiled.steps.size(), 3u);
    compiled.run->mark_start(h().t);
    ASSERT_TRUE(h().run_step(compiled, 0, 20.0));
    for (std::size_t step = 1; step <= 2; ++step) {
        auto* route_step = Harness::connecting_step(*compiled.steps[step]);
        ASSERT_NE(route_step, nullptr);
        // the connecting drive's runtime lives only while it drives, so its legs
        // are read each loop it runs.
        std::optional<tempo::TrajectoryConstraints> seen;
        auto run = compiled.run;
        ASSERT_TRUE(h().run(*compiled.steps[step], step, 30.0, [&] {
            run->execute();
            const auto* connector = route_step->last_connector();
            if (connector != nullptr && connector->runtime() != nullptr) {
                seen = connector->runtime()->segments_view().at(0).constraints;
            }
        }, false));
        ASSERT_NE(route_step->last_connector(), nullptr) << "the connecting drive never ran";
        ASSERT_TRUE(seen.has_value());
        // the next route's first leg keeps its own limits; the drive to its
        // start is not slowed to them
        const tempo::TrajectoryConstraints limits = *seen;
        const tempo::TrajectoryConstraints expected =
            tempo::speed_of(tempo::Speed::Full, tempo::Tempo::config());
        EXPECT_EQ(limits.max_velocity_mps, expected.max_velocity_mps) << step;
        EXPECT_EQ(limits.max_acceleration_mps2, expected.max_acceleration_mps2) << step;
        EXPECT_EQ(limits.max_centripetal_mps2, expected.max_centripetal_mps2) << step;
    }
}

TEST_F(SetlistRouteTest, AConnectingDriveTurnsOnAPlannedProfileFromTheRobotsHeading) {
    const double limit = tempo::Tempo::config().max_angular_acceleration_rad_s2;
    ASSERT_FALSE(std::isfinite(limit) && limit > 0.0) << "the test robot has no angular limit";
    const Pose2d entry{4, 2, std::numbers::pi / 2};
    auto first = route({2, 2, 0}, {4, 2, 0}).reset_odometry(true);
    auto second = route(entry, {4, 5, std::numbers::pi / 2});
    auto turn = tempo::Setlist::named("planned turn");
    turn.drive(first).drive(second);

    h().run_steps(turn, 20.0);
    std::vector<Pose2d> references;
    for (const auto& tick : h().ticks) {
        if (tick.connecting && tick.reference) references.push_back(*tick.reference);
    }
    ASSERT_GT(references.size(), 2u) << "the connecting drive tracked no reference";
    // the reference begins at the robot's heading and sweeps through
    // intermediate headings to the start heading: a planned turn, not a step
    // that feedback alone would have to close.
    constexpr double kDegree = std::numbers::pi / 180.0;
    EXPECT_NEAR(references.front().heading_rad, 0.0, 2 * kDegree);
    double previous = references.front().heading_rad;
    bool intermediate = false;
    for (const auto& reference : references) {
        EXPECT_GE(reference.heading_rad, previous - 1e-9)
            << "reference heading reversed at " << reference.heading_rad;
        intermediate = intermediate ||
                       (reference.heading_rad > 5 * kDegree && reference.heading_rad < 85 * kDegree);
        previous = reference.heading_rad;
    }
    EXPECT_TRUE(intermediate) << "reference heading stepped straight to the start heading";
    EXPECT_NEAR(previous, std::numbers::pi / 2, 3 * kDegree);
    expect_arrives_at_start_before_first_target(1, entry, {4, 5});
}

TEST_F(SetlistRouteTest, AConnectingDrivePlansAroundTheNextRoutesAvoidRegion) {
    const Pose2d entry{8, 2, 0};
    auto first = route({2, 2, 0}, {4, 2, 0}).reset_odometry(true);
    auto second = tempo::Composer::start_at(entry)
        .avoid(tempo::Region::rectangle(5.5, 1.0, 6.5, 3.0)).to(Pose2d{10, 2, 0});
    auto gap = tempo::Setlist::named("avoid gap");
    gap.drive(first).drive(second);

    auto compiled = h().run_steps(gap, 20.0);
    EXPECT_TRUE(Harness::connected(*compiled.steps[1]));
    for (const auto& tick : h().ticks) {
        const auto& at = tick.pose;
        EXPECT_FALSE(tick.connecting && at.x_m > 5.5 && at.x_m < 6.5 && at.y_m > 1.0 &&
                     at.y_m < 3.0)
            << "the connecting drive entered the avoid region at (" << at.x_m << ", " << at.y_m
            << ")";
    }
    expect_arrives_at_start_before_first_target(1, entry, {10, 2});
}

TEST_F(SetlistRouteTest, AMirrorSymmetryPackMirrorsTheLivePoseIntoTheRoutesFrame) {
    constexpr const char* pack = R"toml(
[meta]
name = "Mirror routes"
year = 2026
version = 1
[field]
lengthM = 20.0
widthM = 20.0
origin = "alwaysBlue"
symmetry = "mirror"
fieldCenterM = [8.0, 6.0]
)toml";
    tempo::detail::RobotConfig config;
    config.robot_radius_m = 0.2;
    tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(pack));
    tempo::Tempo::configure(config);
    tempo::detail::alliance_source_for_testing([] { return tempo::Alliance::Blue; });
    // red-authored (13, 4, pi - 0.4) mirrors across x = 8 to (3, 4, 0.4) for a blue robot.
    const Pose2d authored_entry{13, 4, std::numbers::pi - 0.4};
    auto first = route({1, 2, 0}, {3, 2, 0.4}).reset_odometry(true);
    auto second = tempo::Composer::start_at(authored_entry)
        .origin_alliance(tempo::Alliance::Red)
        .to(Pose2d{12, 5, std::numbers::pi - 0.4});
    auto mixed = tempo::Setlist::named("mirror gap");
    mixed.drive(first).drive(second);

    auto compiled = h().run_steps(mixed, 20.0);
    EXPECT_TRUE(Harness::connected(*compiled.steps[1]));
    const auto start = tempo::Field::mirror(authored_entry);
    EXPECT_NEAR(start.x_m, 3.0, 1e-9);
    EXPECT_NEAR(start.heading_rad, 0.4, 1e-9);
    expect_arrives_at_start_before_first_target(1, start, {4, 5});
}

TEST_F(SetlistRouteTest, AMixedAllianceHeadingMismatchTurnsBeforeTheRoute) {
    // red-authored (15, 18, pi - 0.3) mirrors to (5, 2, -0.3) for a blue robot:
    // the blue route ends right there, facing 0.
    const Pose2d authored_entry{15, 18, std::numbers::pi - 0.3};
    auto first = route({3, 2, 0}, {5, 2, 0}).reset_odometry(true);
    auto second = tempo::Composer::start_at(authored_entry)
        .origin_alliance(tempo::Alliance::Red)
        .to(Pose2d{15, 15, std::numbers::pi - 0.3});
    auto mixed = tempo::Setlist::named("mixed heading");
    mixed.drive(first).drive(second);

    auto compiled = h().run_steps(mixed, 20.0);
    EXPECT_TRUE(Harness::connected(*compiled.steps[1]));
    const auto start = tempo::Field::mirror(authored_entry);
    double drift = 0.0;
    for (const auto& tick : h().ticks) {
        if (tick.connecting) drift = std::max(drift, distance(tick.pose, {start.x_m, start.y_m}));
    }
    EXPECT_LT(drift, 0.1) << "the connecting drive translated " << drift << " m while turning";
    expect_arrives_at_start_before_first_target(1, start, {5, 5});
}

TEST_F(SetlistRouteTest, AConnectingDriveEndedEarlyClosesTheRouteRuntimeBuiltForIt) {
    auto first = route({2, 2, 0}, {4, 2, 0}).reset_odometry(true);
    auto second = route({12, 2, 0}, {14, 2, 0});
    auto gap = tempo::Setlist::named("connector ended");
    gap.drive(first).drive(second);
    auto compiled = h().compile(gap);
    compiled.run->mark_start(h().t);
    ASSERT_TRUE(h().run_step(compiled, 0, 20.0));
    auto* step = Harness::connecting_step(*compiled.steps[1]);
    ASSERT_NE(step, nullptr);
    bool built = false;
    EXPECT_FALSE(h().run(*step, 1, 0.5, [&] {
        built = built || step->route().has_upcoming();
    }, false));
    EXPECT_TRUE(built) << "no route runtime was built ahead of the route";
    EXPECT_FALSE(step->route().has_upcoming()) << "the runtime built for the route was left open";
}

TEST_F(SetlistRouteTest, ARootEndedEarlyClosesTheRuntimesOfRoutesThatNeverRan) {
    auto first = route({2, 2, 0}, {8, 2, 0}).reset_odometry(true);
    auto second = route({8, 2, 0}, {8, 5, 0});
    auto list = tempo::Setlist::named("root ended");
    list.drive(first).drive(second);
    auto root = h().root(list);
    tempo::detail::RunStepCore* later = nullptr;
    bool built = false;
    EXPECT_FALSE(h().run(*root, 0, 0.5, [&] {
        if (later == nullptr) {
            // the runtime a warmup builds ahead of a route that has not started.
            later = Harness::connecting_step(*h().latest_root.steps[1]);
            ASSERT_NE(later, nullptr);
            later->route().warmup();
        }
        built = built || later->route().has_upcoming();
    }));
    ASSERT_NE(later, nullptr);
    EXPECT_TRUE(built);
    EXPECT_FALSE(later->route_started()) << "half a second of a six-meter route does not finish it";
    EXPECT_FALSE(later->route().has_upcoming()) << "the runtime built for the route was left open";
}

TEST_F(SetlistRouteTest, AConnectingDriveThatCannotBeBuiltIsReportedAndFailsTheRun) {
    auto first = route({2, 2, 0}, {4, 2, 0}).reset_odometry(true);
    auto second = route({6, 2, 0}, {8, 2, 0});
    auto gap = tempo::Setlist::named("off the field");
    gap.drive(first).drive(second);
    auto compiled = h().compile(gap);
    compiled.run->mark_start(h().t);
    ASSERT_TRUE(h().run_step(compiled, 0, 20.0));
    // odometry that reads the robot far off the field cannot start a route.
    h().place({-5, 2, 0});
    ::tempo::testing::capture_stderr();
    compiled.steps[1]->initialize();
    const std::string console = ::tempo::testing::captured_stderr();
    auto* step = Harness::connecting_step(*compiled.steps[1]);
    ASSERT_NE(step, nullptr);
    EXPECT_FALSE(step->connected());
    EXPECT_FALSE(step->route_started()) << "the route drove";
    EXPECT_TRUE(compiled.steps[1]->is_finished())
        << "the run ended as its drive to the start failed";
    EXPECT_NE(console.find("[Tempo] the drive to the next route's start could not be built"),
              std::string::npos) << console;
    EXPECT_NE(console.find("; the run fails"), std::string::npos) << console;
    compiled.steps[1]->end(false);
}

TEST_F(SetlistRouteTest, ARedRouteAfterABlueOneConnectsInItsOwnFrame) {
    // red-authored (15, 16, pi) mirrors to (5, 4, 0) for a blue robot, 2 m past
    // the blue route's exit.
    const Pose2d authored_entry{15, 16, std::numbers::pi};
    auto first = route({1, 2, 0}, {3, 2, 0}).reset_odometry(true);
    auto second = tempo::Composer::start_at(authored_entry)
        .origin_alliance(tempo::Alliance::Red).to(Pose2d{13, 16, std::numbers::pi});
    auto mixed = tempo::Setlist::named("mixed gap");
    mixed.drive(first).drive(second);
    auto compiled = h().run_steps(mixed, 20.0);
    EXPECT_TRUE(Harness::connected(*compiled.steps[1]));
    const auto mirrored = tempo::Mirroring::flip(authored_entry,
        Translation2d(GA::field_center(tempo::Tempo::pack())), tempo::Tempo::pack().symmetry_code());
    expect_arrives_at_start_before_first_target(1, mirrored, {7, 4});
}

TEST_F(SetlistRouteTest, MixedAlliancesThatMeetRunWithoutConnectingDrives) {
    const auto center = Translation2d(GA::field_center(tempo::Tempo::pack()));
    const int symmetry = tempo::Tempo::pack().symmetry_code();
    const Pose2d entry{3, 2, 0.4};
    auto first = route({1, 1, 0}, entry).reset_odometry(true);
    auto second = tempo::Composer::start_at(tempo::Mirroring::flip(entry, center, symmetry))
        .origin_alliance(tempo::Alliance::Red)
        .to(tempo::Mirroring::flip(Pose2d{4, 3, -0.2}, center, symmetry));
    auto mixed = tempo::Setlist::named("mixed");
    mixed.drive(first).drive(second);
    auto compiled = h().compile(mixed);
    compiled.run->mark_start(h().t);
    ASSERT_TRUE(h().run_step(compiled, 0, 20.0));
    h().place(entry);
    ASSERT_TRUE(h().run_step(compiled, 1, 20.0));
    EXPECT_FALSE(Harness::connected(*compiled.steps[1]));
}

TEST_F(SetlistRouteTest, MixedRuntimeFallbackKeepsLiveAllianceAndStandalonePaths) {
    using ComposerAccess = tempo::detail::ComposerAccess;
    tempo::Alliance live = tempo::Alliance::Neutral;
    tempo::detail::alliance_source_for_testing([&] { return live; });
    for (const auto origin : {tempo::Alliance::Blue, tempo::Alliance::Red}) {
        const auto opposite = origin == tempo::Alliance::Blue
            ? tempo::Alliance::Red : tempo::Alliance::Blue;
        auto first = tempo::Composer::start_at(1, 2, 0).origin_alliance(origin)
            .reset_odometry(true).to(Pose2d{3, 2, 0});
        auto second = tempo::Composer::start_at(17, 18, std::numbers::pi)
            .origin_alliance(opposite).reset_odometry(true)
            .to(Pose2d{16, 18, std::numbers::pi});
        auto mixed = tempo::Setlist::named("mixed");
        mixed.drive(first).drive(second);
        const auto frozen = Access::freeze(mixed);
        const auto& nodes = Access::children(*Access::root(*frozen));

        for (const auto runtime_alliance : {
                tempo::Alliance::Neutral, tempo::Alliance::Blue, tempo::Alliance::Red}) {
            live = runtime_alliance;
            const auto effective = live == tempo::Alliance::Neutral ? origin : live;
            for (std::size_t index = 0; index < nodes.size(); ++index) {
                auto runtime = ComposerAccess::new_runtime(Access::composer(*nodes[index]),
                    index == 0 ? Policy::Authored : Policy::ForceNoReset, origin);
                auto expected = Pose2d{index == 0 ? 1.0 : 3.0, 2, 0};
                if (effective != origin) {
                    expected = tempo::Mirroring::flip(expected, Translation2d(GA::field_center(tempo::Tempo::pack())),
                        tempo::Tempo::pack().symmetry_code());
                }
                const auto start = GA::runtime_start_pose(*runtime);
                EXPECT_NEAR(start.x_m, expected.x_m, 1e-9);
                EXPECT_NEAR(start.y_m, expected.y_m, 1e-9);
                EXPECT_NEAR(std::cos(start.heading_rad), std::cos(expected.heading_rad), 1e-9);
                EXPECT_EQ(runtime->reset_odometry(), index == 0);
            }
        }
        live = tempo::Alliance::Neutral;
        auto standalone = ComposerAccess::new_runtime(second);
        EXPECT_DOUBLE_EQ(GA::runtime_start_pose(*standalone).x_m, 17);
        EXPECT_EQ(standalone->runtime_alliance(), tempo::Alliance::Neutral);
    }
}

TEST_F(SetlistRouteTest, MirroringAndNonMirroringRoutesAreIncompatibleFrames) {
    // neutral routes stay fixed while colored routes mirror; which of them meet
    // would differ between runtime alliances.
    int calls = 0;
    tempo::detail::alliance_source_for_testing([&] {
        ++calls;
        return tempo::Alliance::Blue;
    });
    auto first = tempo::Composer::start_at(0, 0, 0)
                     .origin_alliance(tempo::Alliance::Blue).to(Pose2d{1, 0, 0});
    auto second = tempo::Composer::start_at(1, 0, 0)
                      .origin_alliance(tempo::Alliance::Blue).to(Pose2d{2, 0, 0});
    auto accepted = tempo::Setlist::named("Shared frame");
    accepted.drive(first).drive(second);
    EXPECT_NO_THROW(Access::freeze(accepted));
    EXPECT_EQ(calls, 0);

    auto never = tempo::Composer::start_at(2, 0, 0)
                     .origin_alliance(tempo::Alliance::Neutral).to(Pose2d{3, 0, 0});
    auto rejected = tempo::Setlist::named("Mirroring vs none");
    rejected.drive(second).drive(never);
    try {
        Access::freeze(rejected);
        FAIL() << "a mirroring route and one that never flips shared an auto";
    } catch (const std::invalid_argument& error) {
        // tests/fixtures/api/setlistMessages.json, freeze.mixedFrames
        EXPECT_EQ(std::string(error.what()),
                  "[Tempo] the route from (1.00, 0.00) flips with the alliance, and the route"
                  " from (2.00, 0.00) has a neutral origin alliance and never flips; give every"
                  " route of one auto a blue or red origin alliance, or make every one neutral");
    }
    EXPECT_EQ(calls, 0);
}

TEST_F(SetlistRouteTest, IncompatibleFramesAreRejectedAcrossCommandsAndNestedSetlists) {
    auto first = route({3, 0, 0}, {4, 0, 0});
    auto no_flip = tempo::Composer::start_at(9, 0, 0)
        .origin_alliance(tempo::Alliance::Neutral).to(Pose2d{10, 0, 0});
    FakeCommand drive{"drive"};
    auto list = tempo::Setlist::named("opaque then no-flip");
    list.drive(first);
    Access::run(list, opaque_command(drive, true));
    list.drive(no_flip);
    EXPECT_THROW(Access::freeze(list), std::invalid_argument);

    auto nested_first = route({3, 0, 0}, {4, 0, 0});
    auto nested_no_flip = tempo::Composer::start_at(9, 0, 0)
        .origin_alliance(tempo::Alliance::Neutral).to(Pose2d{10, 0, 0});
    auto inner = tempo::Setlist::named("inner");
    inner.drive(nested_no_flip);
    auto outer = tempo::Setlist::named("nested no-flip");
    outer.drive(nested_first).then(inner);
    EXPECT_THROW(Access::freeze(outer), std::invalid_argument);
}

TEST_F(SetlistRouteTest, LateIncompatibleFrameLeavesAllPreparedDefinitionsAuthorable) {
    auto first = route({0, 0, 0}, {1, 0, 0});
    auto second = route({1, 0, 0}, {2, 0, 0});
    auto mismatch = tempo::Composer::start_at(9, 0, 0)
        .origin_alliance(tempo::Alliance::Neutral).to(Pose2d{10, 0, 0});
    auto nested = tempo::Setlist::named("late-route-nested");
    nested.drive(first).drive(second);
    auto parent = tempo::Setlist::named("late-route-mismatch");
    parent.then(nested).drive(mismatch);

    EXPECT_THROW(Access::freeze(parent), std::invalid_argument);
    EXPECT_FALSE(first.is_frozen());
    EXPECT_FALSE(second.is_frozen());
    EXPECT_FALSE(mismatch.is_frozen());
    EXPECT_NO_THROW(first.to(Translation2d{2, 0}));
    EXPECT_NO_THROW(second.to(Translation2d{3, 0}));
    EXPECT_NO_THROW(mismatch.to(Translation2d{11, 0}));
    EXPECT_NO_THROW(nested.wait(tempo_test::Seconds{0.0}));
    EXPECT_NO_THROW(parent.wait(tempo_test::Seconds{0.0}));
}

TEST_F(SetlistRouteTest, MixedMirrorSymmetryUsesThePackCenterAndReflectsHeadings) {
    constexpr const char* pack = R"toml(
[meta]
name = "Mirror routes"
year = 2026
version = 1
[field]
lengthM = 20.0
widthM = 10.0
origin = "alwaysBlue"
symmetry = "mirror"
fieldCenterM = [8.0, 6.0]
)toml";
    tempo::detail::RobotConfig config;
    config.robot_radius_m = 0.2;
    tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(pack));
    tempo::Tempo::configure(config);
    auto first = route({1, 2, 0}, {3, 2, 0.4});
    auto second = tempo::Composer::start_at(13, 2, std::numbers::pi - 0.4)
        .origin_alliance(tempo::Alliance::Red).to(Pose2d{12, 3, std::numbers::pi + 0.2});
    auto third = route({4, 3, -0.2}, {5, 3, 0});
    auto mixed = tempo::Setlist::named("mirror");
    mixed.drive(first).drive(second).drive(third);
    EXPECT_NO_THROW(Access::freeze(mixed));
}

TEST_F(SetlistRouteTest, TheFirstRouteNeverConnectsEvenAfterADriveCommand) {
    auto first = route({5, 5, 0}, {6, 5, 0});
    FakeCommand drive{"drive"};
    drive.finish_after = 1;
    auto opaque_first = tempo::Setlist::named("opaque first");
    Access::run(opaque_first, opaque_command(drive, true));
    opaque_first.drive(first);
    EXPECT_EQ(shape(opaque_first), "sequence(command, route)");
    auto compiled = h().run_steps(opaque_first, 20.0);
    ASSERT_EQ(compiled.routes.size(), 1u);
    auto* step = Harness::connecting_step(*compiled.steps[compiled.routes.front()]);
    ASSERT_NE(step, nullptr);
    EXPECT_FALSE(step->connected());
    EXPECT_EQ(step->route().reset(), std::nullopt);
}

TEST_F(SetlistRouteTest, ReactiveFinalRotationPublishesUnknownHeading) {
    auto reactive = tempo::Composer::start_at(0, 0, 0);
    reactive.to(1, 0).aim_target(Translation2d{4, 2});
    auto reactive_definition = tempo::detail::ComposerAccess::freeze(reactive);
    EXPECT_FALSE(tempo::detail::ComposerAccess::route_section(reactive_definition)
                     .static_exit_heading_rad.has_value());
}

// the core starts the legs after a leg that a reactive aim alone steers at the
// heading the aim left, so a holding last leg that carry reaches has no fixed
// end. A keyframe, a leg facing travel or a leg on a differential base stops
// the carry. Mirrors Java ComposerDirectTest.
TEST_F(SetlistRouteTest, HoldingLegAfterReactiveAimPublishesUnknownHeading) {
    const Translation2d hub{9, 9};
    const tempo::Control tank =
        tempo::ControlTestAccess::of_base(tempo::Control::Base::Differential, 0.0, 0.6);
    auto exit_of = [](tempo::Composer& route) {
        return tempo::detail::ComposerAccess::route_section(
                   tempo::detail::ComposerAccess::freeze(route))
            .static_exit_heading_rad;
    };

    auto held = tempo::Composer::start_at(0, 0, 0.25);
    held.to(2, 0).aim_target(hub).to(3, 0).to(4, 0);
    EXPECT_FALSE(exit_of(held).has_value());

    auto turned = tempo::Composer::start_at(0, 0, 0.25);
    turned.to(2, 0).aim_target(hub).to(3, 0, 1.0).to(4, 0);
    EXPECT_EQ(exit_of(turned), std::optional<double>(1.0));

    auto travel = tempo::Composer::start_at(0, 0, 0.25);
    travel.to(2, 0).aim_target(hub).to(3, 0).facing_travel().to(4, 0);
    EXPECT_EQ(exit_of(travel), std::optional<double>(0.25));

    auto through_tank = tempo::Composer::start_at(0, 0, 0.25);
    through_tank.to(2, 0).aim_target(hub).to(3, 0).control(tank).to(4, 0).control(
        tempo::Control::standard());
    EXPECT_EQ(exit_of(through_tank), std::optional<double>(0.25));

    auto ends_on_tank = tempo::Composer::start_at(0, 0, 0.25);
    ends_on_tank.to(2, 0).aim_target(hub).to(3, 0).control(tank);
    EXPECT_EQ(exit_of(ends_on_tank), std::optional<double>(0.25));

    // a differential leg follows its path's heading, so an aim on one is
    // refused when the route freezes.
    auto aimed_tank = tempo::Composer::start_at(0, 0, 0.25);
    aimed_tank.control(tank).to(2, 0).aim_target(hub).to(3, 0).control(tempo::Control::standard());
    EXPECT_THROW(exit_of(aimed_tank), std::logic_error);
}

}  // namespace
