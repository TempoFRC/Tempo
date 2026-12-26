// arrive_with: the team's drivetrain command performs a waypoint's arrival
// inside the route command, which holds the drivetrain. While it drives the
// route sends the drivetrain nothing; its end is the arrival, after which the
// waypoint's run_after runs and the next leg starts from the live pose. The
// refusals and the route JSON read tests/fixtures/api/arriveWith.json, as the
// Java and Python suites do. Mirrors Java ArriveWithAuthoringTest and
// SetlistArriveWithTest.

#include "internal/AllianceSource.h"
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <map>
#include <memory>
#include <numbers>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "setlist_harness.h"
#include "geometry.h"

namespace {

using setlist_test::FakeCommand;
using setlist_test::Harness;
using setlist_test::Subsystem;

const nlohmann::json& table() {
    static const auto parsed = [] {
        std::ifstream file(std::string(TEMPO_REPO_ROOT) + "/tests/fixtures/api/arriveWith.json");
        EXPECT_TRUE(file.good()) << "tests/fixtures/api/arriveWith.json is missing";
        return nlohmann::json::parse(file);
    }();
    return parsed;
}

/// `value` as the table spells it: 1.5, -0.25.
std::string spelled(const nlohmann::json& value) { return value.dump(); }

class ArriveWithTest : public ::testing::Test {
protected:
    void SetUp() override {
        tempo::detail::RobotConfig config;
        config.robot_radius_m = 0.2;
        tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(setlist_test::kPack));
        tempo::Tempo::configure(config);
        tempo::detail::alliance_source_for_testing([] { return tempo::Alliance::Blue; });
        harness_ = std::make_unique<Harness>(std::vector<const Subsystem*>{&intake_, &vision_});
    }
    void TearDown() override {
        harness_.reset();
        tempo::Tempo::reset_for_testing();
    }

    Harness& h() { return *harness_; }

    static tempo::Composer start() {
        return tempo::Composer::start_at(2, 2, 0).reset_odometry(true);
    }

    FakeCommand probe(std::string name, int finish_after, std::vector<const void*> requirements) {
        FakeCommand command{std::move(name), std::move(requirements), finish_after};
        command.clock = &h().t;
        return command;
    }

    /// a team's align, which requires the drivetrain: drives the robot to
    /// `goal` with its own controller, through the velocity the harness's
    /// drivetrain runs, and never finishes until `finish_at` says where.
    FakeCommand align(Pose2d goal) {
        FakeCommand command = probe("align", -1, {tempo::detail::drive_requirement_token()});
        command.on_execute = [this, goal] { steer(goal); };
        // a team's drive command stops the drivetrain as it ends
        command.on_end = [this](bool) { h().command(tempo::detail::RobotSpeeds{}); };
        return command;
    }

    void steer(Pose2d goal) {
        const Pose2d at = h().pose();
        auto clamp = [](double v) { return std::max(-1.5, std::min(1.5, v)); };
        sent_ = tempo::detail::RobotSpeeds{clamp(3.0 * (goal.x_m - at.x_m)),
                                   clamp(3.0 * (goal.y_m - at.y_m)), -2.0 * at.heading_rad};
        h().command(sent_);
        steered_ = true;
    }

    /// keep `command` running until it stands within a centimeter of `goal`.
    void finish_at(FakeCommand& command, Pose2d goal) {
        command.finish_after = -1;
        command.on_execute = [this, goal, &command] {
            steer(goal);
            const Pose2d at = h().pose();
            if (std::hypot(goal.x_m - at.x_m, goal.y_m - at.y_m) < 0.01) {
                command.finish_after = command.executes;
            }
        };
    }

    /// run `list`'s one route step to its end, recording the first planned
    /// pose of the leg after the handover and whether the route commanded the
    /// drivetrain while the align drove.
    struct Outcome {
        std::optional<Pose2d> next_start;
        std::vector<std::string> violations;
        int missed = 0;
        bool finished = false;
    };
    Outcome run(tempo::Setlist& list, double max_s) {
        Outcome outcome;
        auto compiled = h().compile(list);
        compiled.run->mark_start(h().t);
        auto* step = Harness::connecting_step(*compiled.steps[0]);
        EXPECT_NE(step, nullptr);
        outcome.finished = h().run(*compiled.steps[0], 0, max_s, [&] {
            compiled.run->execute();
            const tempo::TempoAuto* runtime = step->route().runtime();
            if (runtime == nullptr) return;
            outcome.missed = runtime->missed_segments();
            // from the align's first loop on, what it sent stands.
            if (runtime->phase() == tempo::TempoAuto::Phase::HandedOff && steered_) {
                const auto& now = h().speeds();
                if (now.vx_mps != sent_.vx_mps || now.vy_mps != sent_.vy_mps ||
                    now.omega_rad_ps != sent_.omega_rad_ps) {
                    outcome.violations.push_back("the route commanded the drivetrain at " +
                                                 std::to_string(h().t));
                }
            }
            if (!outcome.next_start && runtime->phase() == tempo::TempoAuto::Phase::Driving &&
                runtime->current_segment() == 1) {
                outcome.next_start = GA::planned_path(*runtime).front();
            }
        }, false);
        return outcome;
    }

    Subsystem intake_{"Intake"};
    Subsystem vision_{"Vision"};
    tempo::detail::RobotSpeeds sent_{};
    bool steered_ = false;
    std::unique_ptr<Harness> harness_;
};

TEST_F(ArriveWithTest, AFinalArrivalThatLeavesMotionBrakesBeforeTheRouteEnds) {
    FakeCommand arrival = probe("arrival", 1, {tempo::detail::drive_requirement_token()});
    double ended_at = std::numeric_limits<double>::quiet_NaN();
    arrival.on_execute = [this] { h().command({2.0, 0.0, 0.0}); };
    arrival.on_end = [this, &ended_at](bool) { ended_at = h().t; };
    auto path = start().limits(3, 1, 4).to(6, 2).arrive_with(0, arrival.handle());
    auto io = h().io();
    io.measured = [this] { return std::optional{h().speeds()}; };
    tempo::detail::RouteCommandCore command(
        [&path] { return tempo::detail::ComposerAccess::new_runtime(path); }, io, h().ops());
    ASSERT_TRUE(h().run(command, 0, 5.0));
    double previous = 2.0;
    bool braked = false;
    for (const auto& write : h().writes) {
        if (write.by != "route" || !(write.t > ended_at)) continue;
        if (!braked) EXPECT_NEAR(write.speeds.vx_mps, 1.98, 1e-9);
        braked = true;
        EXPECT_LE(previous - write.speeds.vx_mps, 0.02 + 1e-9);
        previous = write.speeds.vx_mps;
    }
    EXPECT_TRUE(braked);
    EXPECT_EQ(previous, 0.0);
}

TEST_F(ArriveWithTest, EveryRefusalRaisesTheSharedText) {
    const auto fixture = table();
    const auto& messages = fixture.at("messages");
    FakeCommand none = probe("none", 1, {});
    for (const auto& refusal : fixture.at("refusals")) {
        const std::string name = refusal.at("name");
        std::string expected = messages.at(refusal.at("message").get<std::string>());
        const auto value = expected.find("{value}");
        if (value != std::string::npos) {
            expected.replace(value, 7, spelled(refusal.at("fraction")));
        }
        try {
            if (refusal.contains("twice")) {
                auto route = start().to(6, 2).arrive_with(none.handle());
                route.arrive_with(none.handle());
            } else {
                start().to(6, 2).arrive_with(refusal.at("fraction").get<double>(), none.handle());
            }
            FAIL() << name << ": no refusal";
        } catch (const std::invalid_argument& error) {
            EXPECT_EQ(refusal.at("error"), "argument") << name;
            EXPECT_EQ(std::string(error.what()), expected) << name;
        } catch (const std::logic_error& error) {
            EXPECT_EQ(refusal.at("error"), "state") << name;
            EXPECT_EQ(std::string(error.what()), expected) << name;
        }
    }
    try {
        start().to(6, 2).arrive_with(nullptr);
        FAIL() << "a null command binds";
    } catch (const std::invalid_argument& error) {
        EXPECT_EQ(std::string(error.what()), messages.at("commandMissing").get<std::string>());
    }
    EXPECT_THROW(start().arrive_with(none.handle()), std::logic_error);
}

TEST_F(ArriveWithTest, EachLegSerializesItsHandoverPoint) {
    FakeCommand command = probe("align", 1, {});
    for (const auto& entry : table().at("serialized")) {
        const std::string name = entry.at("name");
        auto route = start().to(6, 2);
        if (entry.at("call").get<bool>()) {
            if (entry.at("fraction").is_null()) {
                route.arrive_with(command.handle());
            } else {
                route.arrive_with(entry.at("fraction").get<double>(), command.handle());
            }
        }
        route.to(6, 5);
        auto runtime = tempo::detail::ComposerAccess::new_runtime(std::move(route));
        const auto segments =
            nlohmann::json::parse(*tempo::TempoAutoTestAccess::route_json(*runtime))["segments"];
        if (entry.at("arriveWith").is_null()) {
            EXPECT_FALSE(segments[0].contains("arriveWith")) << name;
            EXPECT_EQ(runtime->segments_view()[0].arrive_with, nullptr) << name;
        } else {
            EXPECT_EQ(segments[0].at("arriveWith"), entry.at("arriveWith")) << name;
            EXPECT_EQ(runtime->segments_view()[0].arrive_with, command.handle()) << name;
        }
        EXPECT_FALSE(segments[1].contains("arriveWith")) << name << ": the next leg";
    }
}

TEST_F(ArriveWithTest, TheHandoverIsAHookOfItsLegAndResolvesFromItsFiring) {
    FakeCommand command = probe("align", 1, {});
    auto route = start().to(6, 2).arrive_with(0.85, command.handle()).to(6, 5);
    const auto definition = tempo::detail::ComposerAccess::freeze(route);
    const auto hooks = tempo::detail::ComposerAccess::hooks(definition);
    ASSERT_EQ(hooks.size(), 1u);
    EXPECT_EQ(std::string(hooks[0].kind), "arrive_with");
    EXPECT_EQ(hooks[0].leg, 0);
    EXPECT_EQ(hooks[0].command, command.handle());
    auto runtime = tempo::detail::ComposerAccess::new_runtime(route);
    EXPECT_TRUE(tempo::TempoAutoTestAccess::resolve_fired(*runtime, {0, 3, 0}).empty())
        << "the arrival is taken by its kind, not with the other hooks";
    EXPECT_EQ(tempo::TempoAutoTestAccess::take_arrival(*runtime), command.handle());
    EXPECT_EQ(tempo::TempoAutoTestAccess::take_arrival(*runtime), nullptr);
}

TEST_F(ArriveWithTest, ADrivetrainCommandPassesTheFreezeAsArriveWithAlone) {
    FakeCommand drive = align({6, 2, 0});
    auto path = start().to(6, 2).arrive_with(0.5, drive.handle()).to(6, 5);
    tempo::Setlist list = tempo::Setlist::named("align");
    list.drive(path);
    EXPECT_NO_THROW(tempo::detail::SetlistAccess::freeze(list));

    FakeCommand scoot = align({6, 2, 0});
    auto before = start().to(6, 2).run_before(scoot.handle());
    tempo::Setlist refused = tempo::Setlist::named("before");
    refused.drive(before);
    EXPECT_THROW(tempo::detail::SetlistAccess::freeze(refused), std::invalid_argument);
}

TEST_F(ArriveWithTest, TheCommandArrivesThenRunAfterRunsAndTheNextLegPlansFromTheLivePose) {
    const Pose2d hand_back{6.0, 2.6, 0};
    FakeCommand drive = align(hand_back);
    finish_at(drive, hand_back);
    FakeCommand after = probe("after", 5, {});
    auto path = start().to(6, 2).arrive_with(0.5, drive.handle()).run_after(after.handle()).to(6, 5);
    tempo::Setlist list = tempo::Setlist::named("hand back");
    list.drive(path);
    const Outcome outcome = run(list, 30.0);
    ASSERT_TRUE(outcome.finished);
    EXPECT_TRUE(outcome.violations.empty()) << outcome.violations.front();
    EXPECT_EQ(drive.events, (std::vector<std::string>{"initialize", "finished"}));
    EXPECT_EQ(after.events, (std::vector<std::string>{"initialize", "finished"}));
    EXPECT_GE(after.started_at, drive.ended_at - 1e-9) << "run_after starts once the align ends";
    ASSERT_TRUE(outcome.next_start.has_value());
    EXPECT_NEAR(outcome.next_start->x_m, hand_back.x_m, 0.02) << "planned from the live pose";
    EXPECT_NEAR(outcome.next_start->y_m, hand_back.y_m, 0.02);
    for (const auto& tick : h().ticks) {
        if (tick.t > drive.ended_at) {
            EXPECT_GT(tick.pose.y_m, 2.5) << "the next leg went back toward the waypoint";
        }
    }
    EXPECT_NEAR(h().pose().x_m, 6.0, 0.1);
    EXPECT_NEAR(h().pose().y_m, 5.0, 0.1);
}

TEST_F(ArriveWithTest, HandedBackNearTheWaypointTheNextLegKeepsItsPlan) {
    const Pose2d hand_back{6.1, 2.0, 0};
    FakeCommand drive = align(hand_back);
    finish_at(drive, hand_back);
    auto path = start().to(6, 2).arrive_with(0.5, drive.handle()).to(6, 5);
    tempo::Setlist list = tempo::Setlist::named("near");
    list.drive(path);
    const Outcome outcome = run(list, 30.0);
    ASSERT_TRUE(outcome.finished);
    ASSERT_TRUE(outcome.next_start.has_value());
    EXPECT_NEAR(outcome.next_start->x_m, 6.0, 1e-9) << "the plan made from the waypoint";
    EXPECT_NEAR(outcome.next_start->y_m, 2.0, 1e-9);
}

TEST_F(ArriveWithTest, TheGiveUpTimeEndsTheCommandAndRunsTheRecovery) {
    FakeCommand drive = align({6.0, 2.4, 0});
    FakeCommand recover = probe("recover", 1, {&intake_});
    FakeCommand after = probe("after", 1, {});
    auto path = start().to(6, 2).arrive_with(drive.handle()).give_up_after(5.0)
        .run_on_failure(recover.handle()).run_after(after.handle()).to(6, 5);
    tempo::Setlist list = tempo::Setlist::named("give up");
    list.drive(path);
    const Outcome outcome = run(list, 30.0);
    ASSERT_TRUE(outcome.finished);
    EXPECT_EQ(drive.events, (std::vector<std::string>{"initialize", "interrupted"}));
    EXPECT_EQ(recover.events, (std::vector<std::string>{"initialize", "finished"}));
    // a leg that gives up skips its run_after; its run_on_failure covers that ending.
    EXPECT_TRUE(after.events.empty());
    EXPECT_EQ(outcome.missed, 1) << "the leg gave up";
    EXPECT_NEAR(h().pose().y_m, 5.0, 0.1) << "the route went on";
    // on the loop the leg gave up, the align's stop reaches the drivetrain first
    // and the route's command last, so one of the two drives that loop: the route.
    std::vector<std::string> giving_up;
    for (const auto& write : h().writes) {
        if (write.t == drive.ended_at) giving_up.push_back(write.by);
    }
    EXPECT_EQ(giving_up, (std::vector<std::string>{"command", "route"}));
}

// the give-up time ends one leg's command on the loop the next leg hands over
// at once: the first command ends, and the second starts and arrives.
TEST_F(ArriveWithTest, BackToBackHandoffsEndTheFirstCommandAndRunTheSecond) {
    FakeCommand a = align({6.0, 2.4, 0});
    FakeCommand b = align({6.0, 5.0, 0});
    finish_at(b, {6.0, 5.0, 0});
    auto path = start().to(6, 2).arrive_with(0.5, a.handle()).give_up_after(3.0)
        .to(6, 5).arrive_with(0.0, b.handle());
    tempo::Setlist list = tempo::Setlist::named("back to back");
    list.drive(path);
    const Outcome outcome = run(list, 30.0);
    ASSERT_TRUE(outcome.finished) << "the auto finished";
    EXPECT_EQ(a.events, (std::vector<std::string>{"initialize", "interrupted"}));
    EXPECT_EQ(b.events, (std::vector<std::string>{"initialize", "finished"}));
    EXPECT_NEAR(h().pose().y_m, 5.0, 0.02);
}

// on no loop do the route and the arrive_with command both drive the
// drivetrain, whichever way the leg hands over: at a fraction from the tick,
// or at the arrival gate. A stop either sends as it ends drives nothing.
TEST_F(ArriveWithTest, TheRouteAndTheCommandNeverDriveOnTheSameLoop) {
    for (const bool at_gate : {true, false}) {
        h().writes.clear();
        h().place({2, 2, 0});
        FakeCommand drive = align({6.05, 2.0, 0});
        finish_at(drive, {6.05, 2.0, 0});
        auto path = at_gate ? start().to(6, 2).arrive_with(drive.handle())
                            : start().to(6, 2).arrive_with(0.5, drive.handle());
        tempo::Setlist list = tempo::Setlist::named(at_gate ? "one writer gate" : "one writer fraction");
        list.drive(path);
        ASSERT_TRUE(run(list, 30.0).finished);
        EXPECT_EQ(drive.events, (std::vector<std::string>{"initialize", "finished"}));
        std::map<double, std::set<std::string>> by_loop;
        for (const auto& write : h().writes) {
            const auto& v = write.speeds;
            if (v.vx_mps != 0 || v.vy_mps != 0 || v.omega_rad_ps != 0) {
                by_loop[write.t].insert(write.by);
            }
        }
        for (const auto& [t, by] : by_loop) {
            EXPECT_EQ(by.size(), 1u) << (at_gate ? "gate" : "fraction") << ": both drove at " << t;
        }
    }
}

// an align that stops short of a required crossing misses the leg and runs
// run_on_failure on the loop it ends, as a driving leg that ends owing the
// crossing does; the core's suite pins the miss.
TEST_F(ArriveWithTest, AnAlignThatStopsShortOfARequiredCrossingRunsTheRecovery) {
    harness_.reset();
    tempo::Tempo::reset_for_testing();
    tempo::detail::RobotConfig config;
    config.robot_radius_m = 0.2;
    tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(R"toml(
[meta]
name = "ArriveWithBump"
year = 2026
version = 1
tempoVersion = "^1.0"
[field]
lengthM = 20.0
widthM = 20.0
origin = "alwaysBlue"
symmetry = "rotational"
fieldCenterM = [10.0, 10.0]
[[terrain]]
id = "bump"
shape = "rectangle"
minM = [3.6, 1.0]
maxM = [4.4, 3.0]
alliance = "neutral"
)toml"));
    tempo::Tempo::configure(config);
    tempo::detail::alliance_source_for_testing([] { return tempo::Alliance::Blue; });
    harness_ = std::make_unique<Harness>(std::vector<const Subsystem*>{&intake_, &vision_});
    FakeCommand drive = align({3.0, 2.0, 0});
    finish_at(drive, {3.0, 2.0, 0});
    FakeCommand recover = probe("recover", 1, {&intake_});
    auto path = start().to(6, 2).cross(tempo::Terrain::named("bump").target(4.0, 2.0))
        .arrive_with(0.0, drive.handle()).run_on_failure(recover.handle());
    tempo::Setlist list = tempo::Setlist::named("short");
    list.drive(path);
    auto compiled = h().compile(list);
    compiled.run->mark_start(h().t);
    ASSERT_TRUE(h().run(*compiled.steps[0], 0, 30.0, [&] { compiled.run->execute(); }, false));
    // the recovery outlives the route in the run, which goes on after it
    for (int i = 0; i < 5; ++i) compiled.run->execute();
    EXPECT_EQ(drive.events, (std::vector<std::string>{"initialize", "finished"}));
    EXPECT_EQ(recover.events, (std::vector<std::string>{"initialize", "finished"}));
}

int count(const std::string& text, const std::string& line) {
    int n = 0;
    for (auto at = text.find(line); at != std::string::npos; at = text.find(line, at + 1)) ++n;
    return n;
}

TEST_F(ArriveWithTest, ACommandThatCannotStartHandsTheArrivalBackToTempo) {
    FakeCommand guard = probe("guard", -1, {&intake_});
    guard.cancel_incoming = true;
    FakeCommand drive = align({6.0, 2.5, 0});
    drive.requirements.push_back(&intake_);
    auto path = start().to(6, 2).run(0, 1, guard.handle()).arrive_with(0.5, drive.handle());
    tempo::Setlist list = tempo::Setlist::named("refused");
    list.drive(path);
    Outcome outcome;
    const std::string console =
        setlist_test::capture_stderr([&] { outcome = run(list, 20.0); });
    ASSERT_TRUE(outcome.finished);
    EXPECT_TRUE(drive.events.empty()) << "the align never started";
    EXPECT_EQ(count(console, "[Tempo] command 'align' did not start: 'guard' is running and"
                             " cannot be interrupted"), 1) << console;
    EXPECT_NEAR(h().pose().x_m, 6.0, 0.06) << "Tempo drove the arrival";
    EXPECT_NEAR(h().pose().y_m, 2.0, 0.06);
    EXPECT_EQ(outcome.missed, 0);
}

TEST_F(ArriveWithTest, AHandBuiltRouteRefusesACommandNeedingMoreThanTheDrivetrain) {
    FakeCommand drive = probe("align", -1, {&h().drive, &vision_});
    drive.on_execute = [this] { steer({6.0, 2.5, 0}); };
    auto path = start().to(6, 2).arrive_with(0.5, drive.handle());
    auto definition = tempo::detail::ComposerAccess::freeze(path);
    auto command = h().hand_built([definition] {
        return tempo::detail::ComposerAccess::new_runtime(
            definition, tempo::detail::OccurrenceResetPolicy::Authored);
    });
    std::string line = table()["messages"]["outsideTheRoute"].get<std::string>();
    line.replace(line.find("{command}"), 9, "align");
    line.replace(line.find("{subsystems}"), 12, "Vision");
    const std::string console =
        setlist_test::capture_stderr([&] { EXPECT_TRUE(h().run(*command, 0, 20.0)); });
    EXPECT_TRUE(drive.events.empty());
    EXPECT_EQ(count(console, line), 1) << console;
    EXPECT_NEAR(h().pose().x_m, 6.0, 0.06) << "Tempo drove the arrival";
}

// the join after a route that ends in arrive_with reads that leg's
// arrive_within: 12 cm off is inside a 20 cm tolerance and outside the
// default 5 cm.
TEST_F(ArriveWithTest, TheJoinAfterAnArriveWithRouteReadsItsWaypointsTolerance) {
    for (const bool wide : {true, false}) {
        FakeCommand drive = align({6.12, 2.0, 0});
        finish_at(drive, {6.12, 2.0, 0});
        auto first = start().to(6, 2).arrive_with(drive.handle());
        if (wide) first.arrive_within(0.2, 10.0 * std::numbers::pi / 180.0);
        auto second = tempo::Composer::start_at(6, 2, 0).to(6, 5);
        h().place({2, 2, 0});
        tempo::Setlist list = tempo::Setlist::named(wide ? "join wide" : "join default");
        list.drive(first).drive(second);
        auto compiled = h().compile(list);
        compiled.run->mark_start(h().t);
        ASSERT_TRUE(h().run_step(compiled, 0, 30.0));
        EXPECT_EQ(drive.events, (std::vector<std::string>{"initialize", "finished"}));
        EXPECT_NEAR(compiled.run->join_translation_tolerance_m(), wide ? 0.2 : 0.05, 1e-12);
        ASSERT_TRUE(h().run_step(compiled, 1, 30.0));
        EXPECT_EQ(Harness::connected(*compiled.steps[1]), !wide)
            << (wide ? "inside the waypoint's 20 cm" : "outside the default 5 cm");
    }
}

TEST_F(ArriveWithTest, TheRouteEndingEndsACommandStillDriving) {
    FakeCommand drive = align({6, 2, 0});
    auto path = start().to(6, 2).arrive_with(drive.handle());
    tempo::Setlist list = tempo::Setlist::named("cut short");
    list.drive(path);
    const Outcome outcome = run(list, 6.0);
    EXPECT_FALSE(outcome.finished);
    EXPECT_EQ(drive.events, (std::vector<std::string>{"initialize", "interrupted"}));
}

TEST_F(ArriveWithTest, ASimulatedArriveWithLegEndsAtTheWaypoint) {
    // a simulated arrive_with command reaches its waypoint (robot-code/arrive-with.mdx):
    // SimRun places the robot at the waypoint at rest, at the leg's end heading,
    // and the next leg drives from there to the route's end. All three bindings
    // pin this.
    FakeCommand align = probe("align", 1, {tempo::detail::drive_requirement_token()});
    auto route = tempo::Composer::start_at(Pose2d{2.0, 2.0, 0.0});
    route.origin_alliance(tempo::Alliance::Blue)
        .to(Pose2d{6.0, 2.0, std::numbers::pi / 6.0})
        .arrive_with(0.75, align.handle())
        .to(Translation2d{6.0, 5.0});
    tempo::SimRun run = tempo::SimRun::of(std::move(route));
    run.go();

    const tempo::SimRun::Frame* at_waypoint = nullptr;
    for (const tempo::SimRun::Frame& frame : run.frames()) {
        const tempo::detail::Pose2d& pose = tempo::detail::GeometryAccess::pose(frame);
        if (std::hypot(pose.x_m - 6.0, pose.y_m - 2.0) < 0.05) {
            at_waypoint = &frame;
            break;
        }
    }
    ASSERT_NE(at_waypoint, nullptr) << "the robot never stood at the arrive_with waypoint";
    EXPECT_NEAR(tempo::detail::GeometryAccess::pose(*at_waypoint).heading_rad,
                std::numbers::pi / 6.0, 3.0 * std::numbers::pi / 180.0);
    const tempo::detail::Pose2d end = tempo::detail::GeometryAccess::final_pose(run);
    EXPECT_LT(std::hypot(end.x_m - 6.0, end.y_m - 5.0), 0.1);
}

TEST_F(ArriveWithTest, TheSimulatedPlacementIsNotTrackingErrorAndTimeGoesOn) {
    // placing the robot at an arrive_with waypoint moves it without the
    // follower: the frame of the placement measures its error from where the
    // robot handed over, and the run's clock goes on from the handover, whether
    // a leg follows or the route ends there. All three bindings pin this.
    for (bool last : {false, true}) {
        SCOPED_TRACE(last ? "the route ends at the waypoint" : "a leg follows the waypoint");
        FakeCommand align = probe("align", 1, {tempo::detail::drive_requirement_token()});
        auto route = tempo::Composer::start_at(Pose2d{2.0, 2.0, 0.0});
        route.origin_alliance(tempo::Alliance::Blue)
            .to(Pose2d{6.0, 2.0, std::numbers::pi / 6.0})
            .arrive_with(0.75, align.handle());
        if (!last) {
            route.to(Translation2d{6.0, 5.0});
        }
        tempo::SimRun run = tempo::SimRun::of(std::move(route));
        run.go();

        const double handover = run.first_fired_at("align");
        ASSERT_FALSE(std::isnan(handover));
        const std::vector<tempo::SimRun::Frame>& frames = run.frames();
        for (std::size_t i = 1; i < frames.size(); ++i) {
            ASSERT_GT(frames[i].time_s, frames[i - 1].time_s) << "frame " << i;
        }
        EXPECT_GT(run.duration_s(), handover);
        // the handover sits a quarter of the 4 m leg (1 m) short of the waypoint.
        EXPECT_LT(run.max_error_m(), 0.1);
    }
}

}  // namespace
