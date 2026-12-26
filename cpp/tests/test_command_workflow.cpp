// timed, gated and state-based actions on routes and Setlists, run from a
// plain robot loop with no command scheduler: hooks after one waypoint run in
// written order, a wait gives up on its timeout, a run_while starts and ends
// its command with its state, finally_do runs however a Setlist ends, a
// Setlist runs as a hook when it does not drive, and an unnamed Setlist stays
// off the registry. The decisions are tests/fixtures/api/commandWorkflow.json,
// which the Java and Python suites read too.

#include "internal/AllianceSource.h"
#include <gtest/gtest.h>

#include "console_capture.h"

#include "internal/SetlistAccess.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <functional>
#include <map>
#include <numbers>
#include <stdexcept>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "setlist_harness.h"
#include "internal/CommandOps.h"
#include "internal/DirectRuns.h"
#include "internal/TreeSlots.h"
#include "tempo/TempoAutos.h"
#include "tempo/TempoLogging.h"
#include "geometry.h"

namespace {

using setlist_test::Harness;
using namespace std::chrono_literals;

const nlohmann::json& table() {
    static const auto parsed = [] {
        std::ifstream file(std::string(TEMPO_REPO_ROOT) + "/tests/fixtures/api/commandWorkflow.json");
        EXPECT_TRUE(file.good()) << "tests/fixtures/api/commandWorkflow.json is missing";
        return nlohmann::json::parse(file);
    }();
    return parsed;
}

std::string message(const std::string& key) {
    return table().at("messages").at(key).get<std::string>();
}

std::string fill(std::string text, const std::string& field, const std::string& value) {
    const auto at = text.find(field);
    return at == std::string::npos ? text : text.replace(at, field.size(), value);
}

class CommandWorkflowTest : public ::testing::Test {
protected:
    void SetUp() override {
        tempo::detail::RobotConfig config;
        config.robot_radius_m = 0.2;
        tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(setlist_test::kPack));
        tempo::Tempo::configure(config);
        tempo::detail::alliance_source_for_testing([this] { return alliance_; });
        tempo::TempoAutos::reset_for_testing();
        h_.place({2.0, 2.0, 0.0});
        tempo::detail::reset_command_ops_for_testing();
        const tempo::detail::RouteIo io = h_.io();
        drive_with(io);
        tempo::detail::set_drive_clock_for_testing(io.clock);
    }
    void TearDown() override {
        tempo::Tempo::stop();
        tempo::TempoAutos::reset_for_testing();
        tempo::Tempo::reset_for_testing();
        tempo::detail::reset_command_ops_for_testing();
    }

    std::function<void()> note(const std::string& what) {
        return [this, what] { log_.push_back({what, loop_}); };
    }
    std::vector<std::string> names() const {
        std::vector<std::string> out;
        for (const auto& [what, at] : log_) out.push_back(what);
        return out;
    }
    int loop_of(const std::string& what) const {
        for (const auto& [name, at] : log_) {
            if (name == what) return at;
        }
        return -1;
    }
    /// start `autonomous` and run robot loops until it ends.
    void run_to_end(tempo::Auto& autonomous, int max_loops = 2000) {
        autonomous.start();
        for (loop_ = 0; loop_ < max_loops && !autonomous.is_finished(); ++loop_) {
            tempo::Tempo::update();
            h_.advance();
        }
        ASSERT_TRUE(autonomous.is_finished()) << "the auto finished";
    }

    Harness h_;
    tempo::Alliance alliance_ = tempo::Alliance::Blue;
    std::vector<std::pair<std::string, int>> log_;
    int loop_ = 0;
};

tempo::Composer from_two_two() {
    return tempo::Composer::start_at(Pose2d{2.0, 2.0, 0.0}).reset_odometry(true);
}

TEST_F(CommandWorkflowTest, HooksAfterOneWaypointRunInWrittenOrderWithACheckBetween) {
    int ready_at = -1;
    auto route = from_two_two().to(4.0, 2.0)
                     .run_after(note("shoot"))
                     .wait_until([this, &ready_at] {
                         const bool ready = loop_of("shoot") >= 0 && loop_ >= loop_of("shoot") + 10;
                         if (ready && ready_at < 0) ready_at = loop_;
                         return ready;
                     })
                     .run_after(note("idle"));
    run_to_end(route);
    EXPECT_EQ(names(), (std::vector<std::string>{"shoot", "idle"}));
    ASSERT_GE(ready_at, 0);
    EXPECT_GE(loop_of("idle"), ready_at) << "idle runs once the check is true, not before";
}

TEST_F(CommandWorkflowTest, TheDocsShootThenFeedExampleWaitsBeforeFeeding) {
    bool at_goal = false;
    auto route = from_two_two().to(4.0, 2.0)
                     .run_after(note("spinUp"))
                     .run_after([&at_goal] { return at_goal; })
                     .run_after(note("feed"));
    route.start();
    for (loop_ = 0; loop_ < 2000 && !route.is_finished(); ++loop_) {
        if (loop_of("spinUp") >= 0 && loop_ == loop_of("spinUp") + 20) at_goal = true;
        tempo::Tempo::update();
        h_.advance();
    }
    EXPECT_EQ(names(), (std::vector<std::string>{"spinUp", "feed"}));
    EXPECT_GE(loop_of("feed"), loop_of("spinUp") + 20);
}

TEST_F(CommandWorkflowTest, AWaitThatTimesOutLetsTheRouteGoOn) {
    auto route = from_two_two().to(4.0, 2.0)
                     .run_after(note("arrived"))
                     .wait_until([] { return false; }, 500ms)
                     .run_after(note("after"))
                     .to(4.0, 3.0);
    run_to_end(route);
    EXPECT_EQ(names(), (std::vector<std::string>{"arrived", "after"}));
    const int waited = loop_of("after") - loop_of("arrived");
    // 0.5 s is 25 loops; the wait starts one loop after the action before it.
    EXPECT_GE(waited, 25);
    EXPECT_LE(waited, 28);
    EXPECT_NEAR(h_.pose().y_m, 3.0, 0.1) << "the route went on to its last waypoint";
}

TEST_F(CommandWorkflowTest, ASetlistWaitUntilTimesOutAndTheNextStepRuns) {
    tempo::Setlist autonomous = tempo::Setlist::named("timeout");
    autonomous.then(note("start")).wait_until([] { return false; }, 300ms).then(note("next"));
    run_to_end(autonomous);
    EXPECT_EQ(names(), (std::vector<std::string>{"start", "next"}));
    const int waited = loop_of("next") - loop_of("start");
    EXPECT_GE(waited, 15);
    EXPECT_LE(waited, 18);
}

TEST_F(CommandWorkflowTest, ACheckWrittenAsAStepIsRefusedAtTheFreeze) {
    const std::string expected = message("checkStep");
    auto ready = [] { return true; };
    auto other = [] {};
    for (const auto& verb_json : table().at("checkSteps").at("verbs")) {
        const std::string verb = verb_json.get<std::string>();
        tempo::Setlist autonomous = tempo::Setlist::named("check " + verb);
        autonomous.then(note("start"));
        if (verb == "then") autonomous.then(ready);
        else if (verb == "sequence") autonomous.sequence(ready, other);
        else if (verb == "parallel") autonomous.parallel(ready, other);
        else if (verb == "race") autonomous.race(ready, other);
        else if (verb == "deadline") autonomous.deadline(other, ready);
        else if (verb == "when") autonomous.when([] { return true; }, ready);
        else if (verb == "otherwise") autonomous.when([] { return true; }, other).otherwise(ready);
        else FAIL() << "no verb " << verb;
        try {
            autonomous.start();
            FAIL() << "a check was taken by " << verb;
        } catch (const std::invalid_argument& error) {
            EXPECT_EQ(error.what(), expected) << verb;
        }
    }
    EXPECT_TRUE(names().empty());
}

/// the finallyDo cases of the shared table, on a Composer route and on a Setlist.
TEST_F(CommandWorkflowTest, FinallyDoRunsHoweverTheAutoEnds) {
    for (const auto& entry : table().at("finallyDo").at("cases")) {
        const std::string owner = entry.at("owner").get<std::string>();
        const std::string end = entry.at("end").get<std::string>();
        log_.clear();
        h_.place({2.0, 2.0, 0.0});
        std::unique_ptr<tempo::Auto> autonomous;
        setlist_test::FakeCommand recovery;
        recovery.finish_after = 10;
        recovery.on_end = [this](bool) { note("recoverEnd")(); };
        if (end == "recovering") {
            tempo::detail::install_command_ops(setlist_test::fake_ops());
            auto list = std::make_unique<tempo::Setlist>(tempo::Setlist::named("finally recovering"));
            list->drive(from_two_two().to(6.0, 2.0))
                .give_up_after(0.2)
                .run_on_failure(recovery.handle())
                .finally_do(note("finally"));
            autonomous = std::move(list);
        } else if (owner == "composer") {
            auto route = from_two_two().to(6.0, 2.0).run_after(note("after"))
                             .finally_do(note("finally"));
            if (end == "giveUp") route.give_up_after(0.2).run_on_failure(note("recover"));
            autonomous = std::make_unique<tempo::Composer>(std::move(route));
        } else {
            auto list = std::make_unique<tempo::Setlist>(tempo::Setlist::named("finally " + end));
            list->then(note("step")).drive(from_two_two().to(6.0, 2.0)).finally_do(note("finally"));
            autonomous = std::move(list);
        }
        autonomous->start();
        for (loop_ = 0; loop_ < 2000 && !autonomous->is_finished(); ++loop_) {
            if (end == "interrupted" && loop_ == 10) {
                autonomous->cancel();
                break;
            }
            tempo::Tempo::update();
            h_.advance();
        }
        std::vector<std::string> expected;
        for (const auto& event : entry.at("events")) expected.push_back(event.get<std::string>());
        EXPECT_EQ(names(), expected) << owner << " " << end;
    }
}

TEST_F(CommandWorkflowTest, FinallyDoRunsOnceWhenAHookThrows) {
    int ran = 0;
    auto route = from_two_two().to(4.0, 2.0)
                     .run_after([] { throw std::runtime_error("arm jammed"); })
                     .finally_do([&ran] { ++ran; });
    route.start();
    // the failure ends the auto and stays out of the robot loop.
    EXPECT_NO_THROW({
        for (loop_ = 0; loop_ < 2000 && !route.is_finished(); ++loop_) {
            tempo::Tempo::update();
            h_.advance();
        }
    });
    EXPECT_TRUE(route.is_finished());
    EXPECT_EQ(ran, table().at("finallyDo").at("hookThrows").at("finallyRuns").get<int>());
}

TEST_F(CommandWorkflowTest, FinallyDoRunsEveryActionAndSaysTheFirstError) {
    tempo::Setlist autonomous = tempo::Setlist::named("finally errors");
    autonomous.then(note("step"))
        .finally_do([] { throw std::runtime_error("first"); })
        .finally_do(note("second"));
    autonomous.start();
    ::tempo::testing::capture_stderr();
    EXPECT_NO_THROW({
        for (loop_ = 0; loop_ < 50 && !autonomous.is_finished(); ++loop_) {
            tempo::Tempo::update();
            h_.advance();
        }
    });
    const std::string console = ::tempo::testing::captured_stderr();
    EXPECT_TRUE(autonomous.is_finished());
    EXPECT_NE(console.find("[Tempo] the auto \"finally errors\" ended: it threw first."),
              std::string::npos) << console;
    EXPECT_EQ(names(), (std::vector<std::string>{"step", "second"}));
}

/// two autos alike in every hook, a timed wait_until among them, read as the
/// same content: the registry keeps the first and drops the second.
TEST_F(CommandWorkflowTest, TwoAutosWithTheSameTimedWaitMatch) {
    auto make = [] {
        auto route = from_two_two().to(4.0, 2.0).wait_until([] { return false; }, 500ms);
        tempo::Setlist list = tempo::Setlist::named("Same wait");
        list.drive(std::move(route));
        return list;
    };
    tempo::Setlist first = make();
    tempo::Setlist second = make();
    EXPECT_NO_THROW((void)tempo::TempoAutos::names());
    EXPECT_EQ(tempo::TempoAutos::names(), (std::vector<std::string>{"Same wait"}));
}

TEST_F(CommandWorkflowTest, ARouteThatReadsTooManyChecksIsRefusedAtTheFreeze) {
    auto fine = from_two_two().to(6.0, 2.0);
    const tempo::Condition shared = tempo::Condition::when([] { return false; });
    for (int i = 0; i < 60; ++i) {
        // a check object read again takes no new slot.
        fine.run(tempo::Condition::near(9.0, 9.0, 1.0).and_(shared), [] {});
    }
    EXPECT_NO_THROW(fine.start());
    tempo::Tempo::stop();
    auto many = from_two_two().to(6.0, 2.0);
    for (int i = 0; i < 40; ++i) {
        many.run_while(tempo::Condition::when([i] { return i < 0; }).or_([i] { return i > 100; }),
                       [] {});
    }
    try {
        many.start();
        FAIL() << "a route with 80 checks was taken";
    } catch (const std::invalid_argument& error) {
        EXPECT_EQ(error.what(), fill(fill(message("conditionBudget"), "{checks}", "80"),
                                     "{triggers}", "40"));
    }
}

/// the orderedHooks cases of the shared table: actions and checks after one waypoint.
TEST_F(CommandWorkflowTest, TheSharedOrderedHookCasesRunInWrittenOrder) {
    for (const auto& entry : table().at("orderedHooks").at("cases")) {
        log_.clear();
        h_.place({2.0, 2.0, 0.0});
        int ready_at = -1;
        auto route = from_two_two().to(4.0, 2.0);
        for (const auto& hook : entry.at("hooks")) {
            const std::string name = hook.get<std::string>();
            if (name.rfind("check:", 0) == 0) {
                route.wait_until([this, &ready_at] {
                    const bool ready = !log_.empty() && loop_ >= log_.front().second + 10;
                    if (ready && ready_at < 0) ready_at = loop_;
                    return ready;
                });
            } else {
                route.run_after(note(name));
            }
        }
        run_to_end(route);
        std::vector<std::string> expected;
        for (const auto& name : entry.at("order")) expected.push_back(name.get<std::string>());
        EXPECT_EQ(names(), expected) << entry.at("name").get<std::string>();
        if (entry.at("idleAfterReady").get<bool>()) {
            EXPECT_GE(loop_of(expected.back()), ready_at);
        }
    }
}

TEST_F(CommandWorkflowTest, NamedFactoryRegistersAndDefaultConstructorMakesAnUnnamedPiece) {
    tempo::Setlist piece;
    piece.then([] {});
    EXPECT_TRUE(tempo::TempoAutos::names().empty());
    auto named = tempo::Setlist::named("Named piece").then([] {});
    EXPECT_EQ(tempo::TempoAutos::names(), (std::vector<std::string>{"Named piece"}));
    EXPECT_EQ(tempo::TempoAutos::get("Named piece"), &named);
    EXPECT_EQ(tempo::detail::SetlistAccess::name(*tempo::detail::SetlistAccess::freeze(named)),
              "Named piece");
    for (const auto& refused : table().at("names").at("refused")) {
        if (refused.is_null()) continue;  // C++ has no null name
        EXPECT_THROW(tempo::Setlist::named(refused.get<std::string>()), std::invalid_argument);
    }
}

/// a run's own run_while is watched from its connecting drive and runs across into the route.
TEST_F(CommandWorkflowTest, ARunsStatesAreWatchedFromItsConnectingDrive) {
    const auto expected = table().at("connectingDrive");
    int starts = 0;
    int ends = 0;
    // how far from the route's start the robot stood as the command started.
    double started_away_m = -1.0;
    h_.place({2.0, 2.0, 0.0});
    tempo::Setlist autonomous = tempo::Setlist::named("connects");
    autonomous.then(note("first"))
        .drive(tempo::Composer::start_at(Pose2d{4.0, 3.0, 0.0}).to(6.0, 3.0))
        .run_while(tempo::Condition::when([] { return true; }),
                   [this, &starts, &started_away_m] {
                       ++starts;
                       const Pose2d at = h_.pose();
                       started_away_m = std::hypot(at.x_m - 4.0, at.y_m - 3.0);
                   },
                   [&ends] { ++ends; })
        .run(tempo::Condition::when([] { return true; }).and_([] { return true; }),
             note("state"));
    run_to_end(autonomous);
    EXPECT_EQ(starts, expected.at("starts").get<int>());
    EXPECT_EQ(ends, expected.at("ends").get<int>());
    EXPECT_EQ(names(), (std::vector<std::string>{"first", "state"}));
    // the robot stood 2.2 m from the route's start as the connecting drive began;
    // the plans land on their own threads, so how many loops that takes varies.
    EXPECT_GT(started_away_m, 1.0) << "started on the connecting drive";
}

TEST_F(CommandWorkflowTest, AWindowTakesAStartActionAlone) {
    auto route = from_two_two().to(6.0, 2.0).run(0.2, 0.6, note("deploy"), nullptr);
    run_to_end(route);
    EXPECT_EQ(names(), (std::vector<std::string>{"deploy"}));
    EXPECT_NO_THROW(tempo::Setlist::named("window").drive(from_two_two().to(6.0, 2.0))
                        .run(0.2, 0.6, [] {}, nullptr));
    EXPECT_NO_THROW(tempo::Step::drive(from_two_two().to(6.0, 2.0)).run(0.2, 0.6, [] {}, nullptr));
}

TEST_F(CommandWorkflowTest, AWaitTimeoutMustBePositive) {
    try {
        tempo::Setlist::named("bad").wait_until([] { return true; }, -1s);
        FAIL() << "a negative timeout was taken";
    } catch (const std::invalid_argument& error) {
        EXPECT_EQ(error.what(), fill(message("waitTimeout"), "{value}", "-1.0"));
    }
}

// the run_while sequences of the shared table, its state driven loop by loop.
TEST_F(CommandWorkflowTest, RunWhileStartsAndEndsItsCommandWithItsState) {
    for (const auto& entry : table().at("runWhile").at("cases")) {
        const auto holds = entry.at("holds");
        const int count = static_cast<int>(holds.size());
        std::vector<std::string> events;
        int drive_start = -1;
        auto index = [this, &drive_start] { return loop_ - drive_start; };
        auto route = from_two_two().to(12.0, 2.0)
            .run_while(tempo::Condition::when([&, count] {
                           if (drive_start < 0) drive_start = loop_;
                           const int i = index();
                           return i < count && holds.at(static_cast<std::size_t>(i)).get<bool>();
                       }),
                       [&] { events.push_back(std::to_string(index()) + " start"); },
                       // an end on or after the table's last loop is the route's own end.
                       [&] {
                           events.push_back(std::to_string(std::min(index(), count)) + " end");
                       })
            .end_when([&] { return drive_start >= 0 && index() >= count; });
        h_.place({2.0, 2.0, 0.0});
        run_to_end(route);
        std::vector<std::string> expected;
        for (const auto& event : entry.at("events")) {
            expected.push_back(std::to_string(event.at(0).get<int>()) + " " +
                               event.at(1).get<std::string>());
        }
        EXPECT_EQ(events, expected) << entry.at("name").get<std::string>();
    }
}

TEST_F(CommandWorkflowTest, ARunWhileCommandEndsWithItsRouteAndStartsAgain) {
    bool near = false;
    int starts = 0;
    int ends = 0;
    auto route = from_two_two()
                     .to(6.0, 2.0)
                     .run_while(tempo::Condition::when([&near] { return near; }),
                                [&starts] { ++starts; }, [&ends] { ++ends; })
                     .to(6.0, 4.0);
    route.start();
    for (loop_ = 0; loop_ < 2000 && !route.is_finished(); ++loop_) {
        near = (loop_ / 10) % 2 == 1;
        tempo::Tempo::update();
        h_.advance();
    }
    EXPECT_GE(starts, 2) << "it started again after its state came back";
    EXPECT_EQ(starts, ends) << "every start has its end, the last at the route's end";
}

/// a Setlist run's own run_while and near trigger ride on its route, and the
/// core decides them.
TEST_F(CommandWorkflowTest, ASetlistRunWatchesItsStatesThroughTheRoute) {
    bool flag = false;
    int starts = 0;
    int ends = 0;
    tempo::Setlist autonomous = tempo::Setlist::named("whole run");
    autonomous.drive(from_two_two().to(6.0, 2.0).to(6.0, 4.0))
        .run_while(tempo::Condition::when([&flag] { return flag; }), [&starts] { ++starts; },
                   [&ends] { ++ends; })
        .run(tempo::Condition::near(6.0, 2.0, 0.3), note("near"));
    autonomous.start();
    for (loop_ = 0; loop_ < 2000 && !autonomous.is_finished(); ++loop_) {
        flag = (loop_ / 10) % 2 == 1;
        tempo::Tempo::update();
        h_.advance();
    }
    EXPECT_TRUE(autonomous.is_finished());
    EXPECT_GE(starts, 2);
    EXPECT_EQ(starts, ends);
    EXPECT_EQ(names(), (std::vector<std::string>{"near"}));
}

TEST_F(CommandWorkflowTest, ARunWhileRefusesAMomentCondition) {
    auto route = from_two_two().to(4.0, 2.0);
    try {
        route.run_while(tempo::Condition::progress(0.5), [] {});
        FAIL() << "a progress condition was taken";
    } catch (const std::invalid_argument& error) {
        EXPECT_EQ(error.what(), fill(message("runWhileState"), "{kind}", "a progress"));
    }
}

TEST_F(CommandWorkflowTest, NearIsMirroredWithTheRouteOnRed) {
    alliance_ = tempo::Alliance::Red;
    // authored for blue toward (8, 2); on red the robot drives to (12, 18).
    h_.place({18.0, 18.0, std::numbers::pi});
    auto route = from_two_two()
                     .origin_alliance(tempo::Alliance::Blue)
                     .to(8.0, 2.0)
                     .run(tempo::Condition::near(8.0, 2.0, 1.0), note("near"))
                     .run_while(tempo::Condition::near(Translation2d{8.0, 2.0}, 1.0),
                                note("whileNear"));
    run_to_end(route);
    EXPECT_NEAR(h_.pose().x_m, 12.0, 0.1) << "the route ran mirrored";
    const auto seen = names();
    EXPECT_NE(std::find(seen.begin(), seen.end(), "near"), seen.end());
    EXPECT_NE(std::find(seen.begin(), seen.end(), "whileNear"), seen.end());
}

TEST_F(CommandWorkflowTest, FinallyDoRunsWhenTheSetlistIsInterrupted) {
    tempo::Setlist autonomous = tempo::Setlist::named("finally");
    autonomous.then(note("start")).wait(10s).finally_do(note("cleanup"));
    autonomous.start();
    for (loop_ = 0; loop_ < 20; ++loop_) {
        tempo::Tempo::update();
        h_.advance();
    }
    EXPECT_EQ(names(), (std::vector<std::string>{"start"}));
    autonomous.cancel();
    EXPECT_EQ(names(), (std::vector<std::string>{"start", "cleanup"}));
}

TEST_F(CommandWorkflowTest, ACancelledStartedAutoLogsItsStateCancelled) {
    std::vector<tempo::TempoState> states;
    tempo::TempoLogging::state([&states](const tempo::TempoState& s) { states.push_back(s); })
        .apply();
    tempo::Setlist autonomous = tempo::Setlist::named("cancelled");
    autonomous.drive(from_two_two().to(12.0, 2.0));
    autonomous.start();
    for (loop_ = 0; loop_ < 20; ++loop_) {
        tempo::Tempo::update();
        h_.advance();
    }
    ASSERT_FALSE(states.empty());
    EXPECT_EQ(states.back().phase, tempo::TempoAuto::Phase::Driving);
    autonomous.cancel();
    EXPECT_EQ(states.back(),
              (tempo::TempoState{"cancelled", 0, 0, tempo::TempoAuto::Phase::Cancelled}));
}

TEST_F(CommandWorkflowTest, ARunEndedEarlyByItsSetlistLogsItsStateDone) {
    for (const bool give_up : {false, true}) {
        std::vector<tempo::TempoState> states;
        tempo::TempoLogging::state([&states](const tempo::TempoState& s) { states.push_back(s); })
            .apply();
        h_.place({2.0, 2.0, 0.0});
        tempo::Setlist autonomous = tempo::Setlist::named(give_up ? "gave up" : "ended");
        autonomous.drive(from_two_two().to(12.0, 2.0));
        if (give_up) {
            autonomous.give_up_after(0.4);
        } else {
            autonomous.end_when([this] { return loop_ >= 20; });
        }
        autonomous.then(note("next"));
        run_to_end(autonomous);
        ASSERT_FALSE(states.empty());
        for (const auto& state : states) {
            EXPECT_NE(state.phase, tempo::TempoAuto::Phase::Cancelled) << give_up;
        }
        EXPECT_EQ(states.back().phase, tempo::TempoAuto::Phase::Done) << give_up;
    }
}

// With no command scheduler, a run whose connecting drive fails starts its
// run_on_failure, does not drive its route, skips its run_after, and the
// Setlist goes on to its next step.
TEST_F(CommandWorkflowTest, AFailedConnectingDriveFailsItsRunWithoutTheScheduler) {
    h_.place({2.0, 2.0, 0.0});
    // the second route's own avoid region covers its start, so the drive there
    // has no route
    auto second = tempo::Composer::start_at(8.0, 2.0, 0.0)
        .avoid(tempo::Region::rectangle(7.5, 1.5, 8.5, 2.5)).to(10.0, 2.0);
    tempo::Setlist autonomous = tempo::Setlist::named("failed join");
    autonomous.drive(from_two_two().to(4.0, 2.0))
        .drive(second).run_on_failure(note("recover")).run_after(note("after"))
        .then(note("next"));
    run_to_end(autonomous);
    EXPECT_EQ(names(), (std::vector<std::string>{"recover", "next"}));
    EXPECT_LT(h_.pose().x_m, 5.0) << "the route drove";
}

TEST_F(CommandWorkflowTest, ARunEndedEarlyOnItsConnectingDriveLogsItsStateDone) {
    for (const bool give_up : {false, true}) {
        std::vector<tempo::TempoState> states;
        tempo::TempoLogging::state([&states](const tempo::TempoState& s) { states.push_back(s); })
            .apply();
        h_.place({2.0, 2.0, 0.0});
        tempo::Setlist autonomous = tempo::Setlist::named(give_up ? "gave up" : "ended");
        autonomous.drive(from_two_two().to(4.0, 2.0))
            .drive(tempo::Composer::start_at(Pose2d{4.0, 6.0, 0.0}).to(6.0, 6.0));
        if (give_up) {
            autonomous.give_up_after(0.3);
        } else {
            // only the connecting drive from (4, 2) to (4, 6) crosses y = 3.
            autonomous.end_when([this] { return h_.pose().y_m > 3.0; });
        }
        run_to_end(autonomous);
        EXPECT_LT(h_.pose().y_m, 5.5) << "the run ended on its connecting drive";
        ASSERT_FALSE(states.empty());
        for (const auto& state : states) {
            EXPECT_NE(state.phase, tempo::TempoAuto::Phase::Cancelled) << give_up;
        }
        EXPECT_EQ(states.back().phase, tempo::TempoAuto::Phase::Done) << give_up;
    }
}

TEST_F(CommandWorkflowTest, FinallyDoRunsWhenTheSetlistFinishes) {
    tempo::Setlist autonomous = tempo::Setlist::named("finished");
    autonomous.then(note("a")).finally_do(note("cleanup")).finally_do(note("second"));
    run_to_end(autonomous);
    EXPECT_EQ(names(), (std::vector<std::string>{"a", "cleanup", "second"}));
}

TEST_F(CommandWorkflowTest, ASetlistRunsAsAHookAfterAWaypoint) {
    bool shooting = false;
    tempo::Setlist shot;
    shot.then([this, &shooting] {
            note("shoot")();
            shooting = true;
        })
        .wait_until([&shooting] { return shooting; })
        .wait(200ms)
        .then(note("idle"))
        .finally_do(note("finally"));
    auto route = from_two_two().to(4.0, 2.0).run_after(shot).run_after(note("leave")).to(6.0, 2.0);
    run_to_end(route);
    EXPECT_EQ(names(), (std::vector<std::string>{"shoot", "idle", "finally", "leave"}));
    EXPECT_GE(loop_of("idle") - loop_of("shoot"), 10) << "the wait inside the hook held it";
}

TEST_F(CommandWorkflowTest, ASetlistThatDrivesIsRefusedAsAHook) {
    tempo::Setlist drives;
    drives.drive(tempo::Composer::start_at(Pose2d{4.0, 2.0, 0.0}).to(5.0, 2.0));
    auto route = from_two_two().to(4.0, 2.0).run_after(drives);
    try {
        route.start();
        FAIL() << "a Setlist that drives was taken as a hook";
    } catch (const std::invalid_argument& error) {
        EXPECT_EQ(error.what(),
                  fill(fill(message("hookDrives"), "{hook}", "runAfter"), "{what}",
                       "a drive of the route from (4.00, 2.00)"));
    }
}

TEST_F(CommandWorkflowTest, AnUnnamedSetlistStaysOffTheRegistry) {
    tempo::Setlist piece;
    piece.then([] {});
    tempo::Setlist autonomous = tempo::Setlist::named("Named auto");
    autonomous.then(piece);
    EXPECT_EQ(tempo::TempoAutos::names(), (std::vector<std::string>{"Named auto"}));
    run_to_end(autonomous);
}

TEST_F(CommandWorkflowTest, CombiningAMomentIsRefused) {
    for (const auto& entry : table().at("refusals").at("combine")) {
        const std::string kind = entry.at("kind").get<std::string>();
        const tempo::Condition moment = kind == "progress" ? tempo::Condition::progress(0.5)
            : kind == "remaining" ? tempo::Condition::remaining(1.0)
            : kind == "passed" ? tempo::Condition::passed("x")
            : kind == "entered" ? tempo::Condition::entered("x")
            : kind == "exited" ? tempo::Condition::exited("x")
            : tempo::Condition::always();
        const std::string expected =
            fill(message("notAState"), "{kind}", entry.at("words").get<std::string>());
        try {
            (void)tempo::Condition::when([] { return true; }).and_(moment);
            FAIL() << kind << " was combined";
        } catch (const std::invalid_argument& error) {
            EXPECT_EQ(error.what(), expected);
        }
        EXPECT_THROW((void)!moment, std::invalid_argument);
    }
    for (const auto& entry : table().at("refusals").at("runWhile")) {
        const std::string kind = entry.at("kind").get<std::string>();
        const tempo::Condition moment = kind == "progress" ? tempo::Condition::progress(0.5)
            : kind == "passed" ? tempo::Condition::passed("x")
            : kind == "entered" ? tempo::Condition::entered("x")
            : tempo::Condition::always();
        try {
            (void)tempo::Condition::while_holds(moment);
            FAIL() << kind << " was taken by run_while";
        } catch (const std::invalid_argument& error) {
            EXPECT_EQ(error.what(), fill(message("runWhileState"), "{kind}",
                                         entry.at("words").get<std::string>()));
        }
    }
}

/// the condition a case's tree writes, its when leaves answering from
/// `predicates`; one name is one check object, read wherever the tree names it.
tempo::Condition build(const nlohmann::json& tree, const nlohmann::json& predicates,
                       std::map<std::string, tempo::Condition>& checks) {
    if (tree.contains("near")) {
        return tempo::Condition::near(tree.at("near").at(0).get<double>(),
                                      tree.at("near").at(1).get<double>(),
                                      tree.at("distanceM").get<double>());
    }
    if (tree.contains("inside")) return tempo::Condition::inside(tree.at("inside").get<std::string>());
    if (tree.contains("matchTime")) return tempo::Condition::match_time(tree.at("matchTime").get<double>());
    if (tree.contains("when")) {
        const std::string name = tree.at("when").get<std::string>();
        const bool answer = predicates.at(name).get<bool>();
        return checks.try_emplace(name, tempo::Condition::when([answer] { return answer; }))
            .first->second;
    }
    if (tree.contains("not")) return build(tree.at("not"), predicates, checks).not_();
    const bool both = tree.contains("and");
    const auto& parts = tree.at(both ? "and" : "or");
    tempo::Condition all = build(parts.at(0), predicates, checks);
    for (std::size_t i = 1; i < parts.size(); ++i) {
        const tempo::Condition next = build(parts.at(i), predicates, checks);
        all = both ? all && next : all || next;
    }
    return all;
}

/// the table's tree with its named when leaves numbered in first-appearance order.
nlohmann::json slotted(const nlohmann::json& tree, std::vector<std::string>& names) {
    if (tree.is_object()) {
        if (tree.contains("when")) {
            const std::string name = tree.at("when").get<std::string>();
            auto found = std::find(names.begin(), names.end(), name);
            if (found == names.end()) found = names.insert(names.end(), name);
            return {{"when", static_cast<int>(found - names.begin())}};
        }
        nlohmann::json copy = nlohmann::json::object();
        for (const auto& [key, value] : tree.items()) copy[key] = slotted(value, names);
        return copy;
    }
    if (tree.is_array()) {
        nlohmann::json copy = nlohmann::json::array();
        for (const auto& item : tree) copy.push_back(slotted(item, names));
        return copy;
    }
    return tree;
}

constexpr const char* kZonePack = R"toml(
[meta]
name = "WorkflowZones"
year = 2026
version = 1
tempoVersion = "^1.0"
[field]
lengthM = 20.0
widthM = 20.0
origin = "alwaysBlue"
symmetry = "none"

[[regions]]
id = "allianceZone"
shape = "rectangle"
minM = [0.0, 0.0]
maxM = [4.0, 8.0]
alliance = "neutral"
)toml";

/// every case of the shared table reaches the core as the tree the table
/// writes, its when leaves in slots in first-appearance order; the core's own
/// test decides whether each holds.
TEST_F(CommandWorkflowTest, TheSharedConditionCasesGoToTheCoreAsWritten) {
    tempo::detail::RobotConfig config;
    config.robot_radius_m = 0.2;
    tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(kZonePack));
    tempo::Tempo::configure(config);
    for (const auto& entry : table().at("conditions").at("cases")) {
        const std::string name = entry.at("name").get<std::string>();
        std::map<std::string, tempo::Condition> checks;
        const tempo::Condition condition =
            build(entry.at("condition"), entry.at("predicates"), checks);
        auto route = from_two_two().to(4.0, 2.0).run(condition, [] {});
        auto runtime = tempo::detail::ComposerAccess::new_runtime(std::move(route));
        const auto trigger = nlohmann::json::parse(
            *tempo::TempoAutoTestAccess::route_json(*runtime))["segments"][0]["triggers"][0];
        std::vector<std::string> names;
        EXPECT_EQ(trigger.at("conditionKind"), "TREE") << name;
        EXPECT_EQ(trigger.at("tree"), slotted(entry.at("condition"), names)) << name;
        EXPECT_EQ(trigger.at("routeWide"), false) << name;
        EXPECT_EQ(trigger.at("level"), false) << name;
    }
}

/// a run_while goes down as a level route-wide tree, and its when leaves take
/// slots after those of the triggers written before it.
TEST_F(CommandWorkflowTest, ARunWhileGoesToTheCoreAsALevelTree) {
    auto route = from_two_two()
                     .to(4.0, 2.0)
                     .run(tempo::Condition::near(1.0, 1.0, 1.0).and_([] { return true; }), [] {})
                     .run_while(tempo::Condition::when([] { return false; }), [] {});
    auto runtime = tempo::detail::ComposerAccess::new_runtime(std::move(route));
    const auto triggers = nlohmann::json::parse(
        *tempo::TempoAutoTestAccess::route_json(*runtime))["segments"][0]["triggers"];
    EXPECT_EQ(triggers[0]["tree"]["and"][1], (nlohmann::json{{"when", 0}}));
    EXPECT_EQ(triggers[1]["conditionKind"], "TREE");
    EXPECT_EQ(triggers[1]["tree"], (nlohmann::json{{"when", 1}}));
    EXPECT_EQ(triggers[1]["routeWide"], true);
    EXPECT_EQ(triggers[1]["level"], true);
}

TEST_F(CommandWorkflowTest, ANearDistanceMustBePositive) {
    const std::map<double, std::string> bad{{0.0, "0.0"}, {-1.0, "-1.0"}};
    for (const auto& [distance, spelled] : bad) {
        try {
            (void)tempo::Condition::near(1.0, 1.0, distance);
            FAIL() << "a distance of " << spelled << " was taken";
        } catch (const std::invalid_argument& error) {
            EXPECT_EQ(error.what(), fill(message("nearDistance"), "{value}", spelled));
        }
    }
}

}  // namespace

namespace {

/// a later leg's watch is tested with its checks read, never with answers
/// nobody asked.
TEST_F(CommandWorkflowTest, AWatchOnALaterLegIsTestedWithItsChecksRead) {
    int starts = 0;
    auto route = from_two_two()
                     .to(4.0, 2.0)
                     .to(6.0, 2.0)
                     .run_while(tempo::Condition::when([] { return true; }).not_(),
                                [&starts] { ++starts; });
    run_to_end(route);
    EXPECT_EQ(starts, 0) << "a check that is always true never lets not_() hold";
}

/// One check shared by end_when, a tree, a trigger and an aim is sampled once per tick.
TEST_F(CommandWorkflowTest, ASharedCheckIsAskedOnceALoop) {
    int asked = 0;
    int ticks = 0;
    const tempo::Condition ready = tempo::Condition::when([&asked] {
        ++asked;
        return false;
    });
    // read by the tree alone: one call for each loop that asks the checks.
    const tempo::Condition tick = tempo::Condition::when([&ticks] {
        ++ticks;
        return false;
    });
    auto route = from_two_two()
                     .to(6.0, 2.0)
                     .end_when(ready)
                     .run(ready, [] {})
                     .aim_target(ready, Translation2d{9.0, 9.0})
                     .run_while(ready.or_(tick), [] {});
    run_to_end(route);
    ASSERT_GT(ticks, 0);
    EXPECT_EQ(asked, ticks) << "the check is asked once each loop that asks";
}

/// a Setlist hook whose first step throws as it starts still ends, running its
/// finally_do.
TEST_F(CommandWorkflowTest, ASetlistHookThatThrowsAsItStartsStillRunsItsFinallyDo) {
    tempo::Setlist piece;
    piece.then([] { throw std::runtime_error("arm jammed"); }).finally_do(note("finally"));
    auto route = from_two_two().to(4.0, 2.0).run_after(piece);
    route.start();
    EXPECT_NO_THROW({
        for (loop_ = 0; loop_ < 2000 && !route.is_finished(); ++loop_) {
            tempo::Tempo::update();
            h_.advance();
        }
    });
    EXPECT_TRUE(route.is_finished());
    EXPECT_EQ(names(), (std::vector<std::string>{"finally"}));
}

/// a group whose member throws as it ends still ends its other members.
TEST_F(CommandWorkflowTest, AGroupEndsEveryMemberWhenOneThrows) {
    using namespace std::chrono_literals;
    tempo::Setlist throwing;
    throwing.wait(10s).finally_do([] { throw std::runtime_error("stuck"); });
    tempo::Setlist other;
    other.wait(10s).finally_do(note("otherEnded"));
    tempo::Setlist autonomous = tempo::Setlist::named("group end");
    autonomous.parallel(throwing, other);
    autonomous.start();
    tempo::Tempo::update();
    h_.advance();
    try {
        autonomous.cancel();
    } catch (const std::runtime_error&) {
    }
    EXPECT_EQ(names(), (std::vector<std::string>{"otherEnded"}));
}

}  // namespace

namespace {

/// a resumed run_while numbers its held check after its tree's checks, as
/// Java's Condition.resumeSlot does, and the check answers what the run's step
/// reports.
TEST_F(CommandWorkflowTest, AResumedWatchNumbersItsHeldCheckAfterItsTree) {
    bool running = true;
    const tempo::Condition state = tempo::Condition::when([] { return false; })
                                       .or_(tempo::Condition::near(1.0, 1.0, 2.0));
    const tempo::Condition resumed =
        tempo::Condition::resumed_while(state, [&running] { return running; });
    tempo::detail::TreeChecks checks;
    const nlohmann::json tree = tempo::detail::condition_tree(resumed, checks);
    ASSERT_NE(resumed.resume_check(), nullptr);
    const std::size_t held = checks.slot(*resumed.resume_check());
    EXPECT_EQ(tree.at("or").at(0), (nlohmann::json{{"when", 0}}));
    EXPECT_EQ(held, 1u);
    EXPECT_TRUE(checks.predicates[held]());
    running = false;
    EXPECT_FALSE(checks.predicates[held]());
}

}  // namespace
