// the commands one run of a path carries, written after `drive(path)` or on
// `Step::drive(path)`, and the one branch, `when(...).otherwise(...)`. A root
// runs its whole tree over the harness's stand-in groups; `run_steps` runs a
// Setlist's route and native leaves one at a time in one auto run, and
// `run_top_steps` its top-level steps, a branch as one step. Mirrors Java
// SetlistRunTest.

#include "internal/AllianceSource.h"
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <typeinfo>
#include <utility>
#include <vector>

#include <nlohmann/json.hpp>

#include "tempo/CommandEffect.h"
#include "setlist_harness.h"
#include "geometry.h"

namespace {

using Access = tempo::detail::SetlistAccess;
using setlist_test::FakeCommand;
using setlist_test::Harness;
using setlist_test::Subsystem;
using Events = std::vector<std::string>;

class FakeDefinition final {};

class SetlistRunTest : public ::testing::Test {
protected:
    void SetUp() override {
        tempo::detail::RobotConfig config;
        config.robot_radius_m = 0.2;
        tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(setlist_test::kPack));
        tempo::Tempo::configure(config);
        tempo::detail::alliance_source_for_testing([] { return tempo::Alliance::Blue; });
        harness_ = std::make_unique<Harness>(std::vector<const Subsystem*>{&intake_, &shooter_});
    }
    void TearDown() override {
        harness_.reset();
        tempo::Tempo::commands().clear();
        tempo::Tempo::extensions().clear();
        tempo::Tempo::reset_for_testing();
    }

    Harness& h() { return *harness_; }

    /// a command that records its lifecycle against the harness clock.
    FakeCommand probe(std::string name, int finish_after,
                      std::vector<const void*> requirements = {}) {
        FakeCommand command{std::move(name), std::move(requirements), finish_after};
        command.clock = &h().t;
        return command;
    }

    /// record where the robot stands each time `command` starts.
    void watch(FakeCommand& command) {
        command.on_initialize = [this, &command] { started_pose_[&command] = h().pose(); };
    }

    Pose2d started_pose(const FakeCommand& command) const {
        return started_pose_.at(&command);
    }

    /// a native step with its requirements.
    static tempo::detail::OpaqueRunnable step(FakeCommand& command) {
        auto runnable = Access::make_opaque(std::make_shared<FakeDefinition>(), &command,
                                            command.requirements, false);
        runnable.name = command.name;
        return runnable;
    }

    /// a path from `start` through `targets`, resetting odometry to its start.
    static tempo::Composer path(const Pose2d& start,
                                const std::vector<Translation2d>& targets = {}) {
        auto composer = tempo::Composer::start_at(start).reset_odometry(true);
        for (const auto& target : targets) composer.to(target);
        return composer;
    }

    static std::vector<const void*> requirements(tempo::Setlist& list) {
        return *Access::requirements(Access::metadata(*Access::freeze(list)));
    }

    static bool holds(const std::vector<const void*>& requirements, const void* token) {
        return std::find(requirements.begin(), requirements.end(), token) != requirements.end();
    }

    bool run_root(tempo::Setlist& list, double max_s) {
        auto root = h().root(list);
        return h().run(*root, 0, max_s);
    }

    Subsystem intake_{"Intake"};
    Subsystem shooter_{"Shooter"};
    std::map<const FakeCommand*, Pose2d> started_pose_;
    std::unique_ptr<Harness> harness_;
};

TEST_F(SetlistRunTest, AWholeRunRunBeforeHoldsTheDriveUntilItFinishes) {
    auto before = probe("before", 25, {&intake_});
    h().place({2, 2, 0});
    auto route = path({2, 2, 0}, {{4, 2}});
    auto list = tempo::Setlist::named("before");
    list.drive(route).run_before(before.handle());
    ASSERT_TRUE(run_root(list, 20.0));
    EXPECT_EQ(before.events, (Events{"initialize", "finished"}));
    EXPECT_NEAR(before.ended_at - before.started_at, 24 * Harness::kDt, 1e-9);
    for (const auto& tick : h().ticks) {
        if (tick.t <= before.ended_at + 1e-9) {
            EXPECT_NEAR(tick.pose.x_m, 2.0, 1e-6) << "the robot moved during run_before";
        }
    }
    EXPECT_NEAR(h().pose().x_m, 4.0, 0.1);
}

TEST_F(SetlistRunTest, AWholeRunRunBeforeComesBeforeTheConnectingDrive) {
    auto before = probe("before", 25, {&intake_});
    auto first = path({2, 2, 0}, {{4, 2}});
    auto second = path({4, 4, 0}, {{6, 4}});
    auto list = tempo::Setlist::named("connect");
    list.drive(first).drive(second).run_before(before.handle());
    auto compiled = h().run_steps(list, 20.0);
    EXPECT_TRUE(Harness::connected(*compiled.steps[compiled.routes[1]]));
    bool connected = false;
    for (const auto& tick : h().ticks) {
        if (tick.step != 1) continue;
        if (tick.connecting) {
            connected = true;
            EXPECT_GE(tick.t, before.ended_at - 1e-9)
                << "the connecting drive started during run_before";
        }
        if (tick.t <= before.ended_at + 1e-9) {
            EXPECT_NEAR(tick.pose.y_m, 2.0, 0.05) << "the robot left during run_before";
        }
    }
    EXPECT_TRUE(connected);
}

// a whole-run window measures the route's own path: it starts once the route
// drives, after the connecting drive, and ends as the route arrives.
TEST_F(SetlistRunTest, AWholeRunWindowMeasuresTheRouteNotTheConnectingDrive) {
    auto spin = probe("spin", -1, {&intake_});
    auto first = path({2, 2, 0}, {{4, 2}});
    auto second = path({4, 4, 0}, {{6, 4}, {8, 4}});
    auto list = tempo::Setlist::named("during");
    list.drive(first).drive(second).run(0, 1, spin.handle());
    h().run_steps(list, 20.0);
    EXPECT_EQ(spin.events, (Events{"initialize", "interrupted"}))
        << "one run of the window, ended as the route arrived";
    std::optional<double> last_connecting;
    for (const auto& tick : h().ticks) {
        if (tick.step == 1 && tick.connecting) last_connecting = tick.t;
    }
    ASSERT_TRUE(last_connecting.has_value());
    EXPECT_GT(spin.started_at, *last_connecting) << "the window started on the connecting drive";
    EXPECT_GT(spin.executes, 20);
}

TEST_F(SetlistRunTest, AWholeRunRunAfterRunsOnArrivalAndTheAutoWaitsForIt) {
    auto after = probe("after", 25, {&intake_});
    watch(after);
    auto route = path({2, 2, 0}, {{4, 2}});
    auto list = tempo::Setlist::named("after");
    list.drive(route).run_after(after.handle());
    ASSERT_TRUE(run_root(list, 20.0));
    EXPECT_EQ(after.events, (Events{"initialize", "finished"}));
    EXPECT_NEAR(started_pose(after).x_m, 4.0, 0.1) << "run_after started before arrival";
    EXPECT_GE(h().t, after.started_at + 25 * Harness::kDt - 1e-9);
}

TEST_F(SetlistRunTest, AWholeRunEndWhenEndsTheRunEarlyAndItsRunAfterStillRuns) {
    auto spin = probe("spin", -1, {&intake_});
    auto after = probe("after", 1, {&shooter_});
    watch(after);
    auto route = path({2, 2, 0}, {{12, 2}});
    auto list = tempo::Setlist::named("end early");
    list.drive(route)
        .run(0, 1, spin.handle())
        .end_when([this] { return h().pose().x_m > 5.0; })
        .run_after(after.handle());
    ASSERT_TRUE(run_root(list, 20.0));
    EXPECT_LT(h().pose().x_m, 7.0) << "the run went on to x = " << h().pose().x_m;
    EXPECT_EQ(spin.events, (Events{"initialize", "interrupted"}));
    EXPECT_EQ(after.events, (Events{"initialize", "finished"}));
    EXPECT_GT(started_pose(after).x_m, 5.0);
}

struct SensorUnplugged : std::runtime_error {
    SensorUnplugged() : std::runtime_error("beam break read failed") {}
};

/// a check that reads false `loops` times and then throws.
std::function<bool()> fails_after(int loops) {
    return [calls = std::make_shared<int>(0), loops] {
        if (++*calls > loops) throw SensorUnplugged();
        return false;
    };
}

/// the step's route command, or its connecting drive, stopped the chassis and
/// released its runtime, after driving on a tick from `since` on.
void expect_ended_at_rest(Harness& harness, tempo::detail::RouteCommandCore& route,
                          std::size_t since) {
    bool drove = false;
    for (std::size_t i = since; i < harness.ticks.size(); ++i) {
        drove = drove || harness.ticks[i].speeds.vx_mps != 0.0;
    }
    EXPECT_TRUE(drove) << "it never drove";
    EXPECT_EQ(harness.speeds().vx_mps, 0.0) << "the chassis still moves";
    EXPECT_EQ(harness.speeds().vy_mps, 0.0);
    EXPECT_EQ(harness.speeds().omega_rad_ps, 0.0);
    EXPECT_EQ(route.runtime(), nullptr) << "the route command did not end";
    EXPECT_EQ(route.retired_for_testing(), 0U);
}

// the run's own end_when, and a run predicate, are robot code the step
// checks each loop: when one throws, the step ends its route command, stopping
// the chassis, and the same error reaches the caller, as a leg's end_when does
// inside the route command. Mirrors the Java and Python run tests.
TEST_F(SetlistRunTest, AWholeRunCheckThatThrowsEndsTheRouteAtRestAndReachesTheCaller) {
    for (const bool end_when : {true, false}) {
        SCOPED_TRACE(end_when ? "end_when" : "run");
        auto spin = probe("spin", -1, {&intake_});
        auto at = probe("at", 1);
        auto route = path({2, 2, 0}, {{12, 2}});
        auto list = tempo::Setlist::named("throwing check");
        auto& run = list.drive(route).run(0, 1, spin.handle());
        if (end_when) {
            run.end_when(fails_after(5));
        } else {
            run.run(tempo::Condition::when(fails_after(5)), at.handle());
        }
        auto compiled = h().compile(list);
        compiled.run->mark_start(h().t);
        const std::size_t before = h().ticks.size();
        EXPECT_THROW(
            {
                try {
                    h().run_step(compiled, 0, 20.0);
                } catch (const SensorUnplugged& error) {
                    EXPECT_STREQ(error.what(), "beam break read failed");
                    throw;
                }
            },
            SensorUnplugged);
        auto* step = Harness::connecting_step(*compiled.steps[0]);
        ASSERT_NE(step, nullptr);
        expect_ended_at_rest(h(), step->route(), before);
        EXPECT_EQ(spin.events, (Events{"initialize", "interrupted"}));
        EXPECT_TRUE(compiled.steps[0]->is_finished());
    }
}

// the second route starts away from where the first ends, so its step drives
// there first; its run's end_when throwing then ends the connecting drive at
// rest and discards the route's runtime before the error reaches the caller.
TEST_F(SetlistRunTest, AWholeRunEndWhenThatThrowsOnTheConnectingDriveStopsIt) {
    auto first = path({2, 2, 0}, {{4, 2}});
    auto second = tempo::Composer::start_at(8, 2, 0);
    second.to(10, 2);
    auto list = tempo::Setlist::named("throwing connector");
    list.drive(first).drive(second).end_when(fails_after(5));
    auto compiled = h().compile(list);
    compiled.run->mark_start(h().t);
    ASSERT_TRUE(h().run_step(compiled, 0, 20.0));
    const std::size_t before = h().ticks.size();
    EXPECT_THROW(h().run_step(compiled, 1, 20.0), SensorUnplugged);
    for (std::size_t i = before; i < h().ticks.size(); ++i) {
        EXPECT_TRUE(h().ticks[i].connecting) << "the route itself started";
    }
    auto* step = Harness::connecting_step(*compiled.steps[1]);
    ASSERT_NE(step, nullptr);
    ASSERT_NE(step->last_connector(), nullptr) << "the step never connected";
    expect_ended_at_rest(h(), *step->last_connector(), before);
    EXPECT_FALSE(step->connecting());
    EXPECT_FALSE(step->route().has_upcoming());
    EXPECT_TRUE(compiled.steps[1]->is_finished());
}

TEST_F(SetlistRunTest, AWholeRunGiveUpEndsTheRunAndStartsItsRecovery) {
    auto recover = probe("recover", 5, {&intake_});
    auto slow = path({2, 2, 0});
    slow.limits(0.2, 0.5, 1.0);
    slow.to(8, 2);
    auto list = tempo::Setlist::named("give up");
    list.drive(slow).give_up_after(0.5).run_on_failure(recover.handle());
    const double start = h().t;
    ASSERT_TRUE(run_root(list, 20.0));
    EXPECT_NEAR(recover.started_at - start, 0.5, 0.1);
    EXPECT_LT(h().pose().x_m, 3.0);
    // the auto's steps are done; the recovery goes on in its own tail.
    h().run_scheduled(2.0);
    EXPECT_EQ(recover.events, (Events{"initialize", "finished"}));
}

// A run whose connecting drive fails has failed, as one whose give_up_after
// ran out has: its run_on_failure starts, its route does not drive and its
// run_after commands are skipped. The endings and what follows each are the
// connectingDriveEndings table the Java and Python bindings read too.
TEST_F(SetlistRunTest, AFailedConnectingDriveFailsItsRunAsTheSharedTableSays) {
    std::ifstream file(std::string(TEMPO_REPO_ROOT) + "/tests/fixtures/sequencing/routeJoins.json");
    ASSERT_TRUE(file.good());
    const auto table = nlohmann::json::parse(file).at("connectingDriveEndings");
    const auto numbers = [](const nlohmann::json& values) {
        return values.get<std::vector<double>>();
    };
    const auto first_start = numbers(table.at("first").at("start"));
    const auto first_target = numbers(table.at("first").at("target"));
    const auto next_start = numbers(table.at("next").at("start"));
    const auto next_target = numbers(table.at("next").at("target"));
    const auto avoid = numbers(table.at("avoid"));
    const auto off_field = numbers(table.at("offField"));
    ASSERT_EQ(table.at("cases").size(), 5u);
    for (const auto& c : table.at("cases")) {
        const std::string ending = c.at("ending").get<std::string>();
        SCOPED_TRACE(ending);
        auto recover = probe("recover", 2, {&intake_});
        auto after = probe("after", 1, {&shooter_});
        h().place({first_start[0], first_start[1], first_start[2]});
        auto first = path({first_start[0], first_start[1], first_start[2]},
                          {{first_target[0], first_target[1]}});
        auto next = tempo::Composer::start_at(next_start[0], next_start[1], next_start[2]);
        if (ending == "noRoute") {
            next.avoid(tempo::Region::rectangle(avoid[0], avoid[1], avoid[2], avoid[3]));
        }
        next.to(next_target[0], next_target[1]);
        auto list = tempo::Setlist::named("connecting drive " + ending);
        list.drive(first).drive(next).run_on_failure(recover.handle()).run_after(after.handle());
        if (ending == "gaveUp") list.give_up_after(table.at("giveUpAfterS").get<double>());
        auto compiled = h().compile(list);
        compiled.run->mark_start(h().t);
        ASSERT_TRUE(h().run_step(compiled, 0, 20.0));
        const Pose2d held = h().pose();
        if (ending == "unbuilt") h().place({off_field[0], off_field[1], off_field[2]});
        auto* step = Harness::connecting_step(*compiled.steps[1]);
        ASSERT_NE(step, nullptr);
        auto run = compiled.run;
        bool finished = false;
        const std::string console = setlist_test::capture_stderr([&] {
            finished = h().run(*compiled.steps[1], 1, 30.0, [&] {
                run->execute();
                if (ending == "stalled" && !compiled.steps[1]->is_finished()) h().place(held);
            }, false);
        });
        ASSERT_TRUE(finished);
        for (int loop = 0; loop < 10; ++loop) run->execute();
        const bool drove = step->route_started();
        EXPECT_EQ(drove, c.at("routeDrives").get<bool>()) << "route drove";
        EXPECT_EQ(!recover.events.empty(), c.at("runOnFailureStarts").get<bool>())
            << "run_on_failure";
        EXPECT_EQ(!after.events.empty(), c.at("runAfterRuns").get<bool>()) << "run_after";
        EXPECT_LE(recover.events.size(), 2u) << "the recovery ran once";
        if (!drove) {
            EXPECT_NEAR(std::hypot(h().speeds().vx_mps, h().speeds().vy_mps), 0.0, 1e-9)
                << "the run ended at rest";
        }
        if (ending == "unbuilt") {
            EXPECT_NE(console.find("[Tempo] the drive to the next route's start could not be built"),
                      std::string::npos) << console;
            EXPECT_NE(console.find("; the run fails"), std::string::npos) << console;
        }
    }
}

// a tick fault fails the drive it ends, as a failed leg does: the step skips its
// run_after commands and starts its run_on_failure once.
class SetlistTickFaultTest : public SetlistRunTest {
protected:
    static long starts(const FakeCommand& command) {
        return std::count(command.events.begin(), command.events.end(),
                          std::string("initialize"));
    }

    /// a custom controller that follows Tempo's command and whose end() throws.
    static tempo::PathFollower throws_at_end() {
        tempo::PathFollower follower = [](const tempo::ControlContext& ctx) -> ChassisSpeeds {
            return ChassisSpeeds(tempo::detail::GeometryAccess::suggested(ctx));
        };
        follower.end = [](bool) { throw std::runtime_error("cleanup failure"); };
        return follower;
    }

    /// runs step `index`, faulting the tick of `driving` the first time `due` holds.
    template <class Compiled, class Driving, class Due>
    void run_faulting(Compiled& compiled, std::size_t index, Driving driving, Due due) {
        auto run = compiled.run;
        bool faulted = false;
        const bool finished = h().run(*compiled.steps[index], index, 30.0, [&] {
            run->execute();
            if (faulted) return;
            tempo::TempoAuto* runtime = driving();
            if (runtime != nullptr && due(*runtime)) {
                faulted = true;
                tempo::TempoAutoTestAccess::fault_next_tick(*runtime);
            }
        }, false);
        EXPECT_TRUE(faulted) << "the step ended before its fault";
        EXPECT_TRUE(finished);
        for (int loop = 0; loop < 10; ++loop) run->execute();
    }

    template <class Compiled>
    void fault_route(Compiled& compiled, std::size_t index, int leg = 0) {
        auto* step = Harness::connecting_step(*compiled.steps[index]);
        ASSERT_NE(step, nullptr);
        int loops = 0;
        run_faulting(compiled, index,
                     [step]() -> tempo::TempoAuto* {
                         return step->route_started() ? step->route().runtime() : nullptr;
                     },
                     [&](const tempo::TempoAuto& runtime) {
                         return runtime.current_segment() == leg && ++loops >= 10;
                     });
    }
};

TEST_F(SetlistTickFaultTest, OnTheFirstRouteItSkipsRunAfterAndStartsTheRecoveryOnce) {
    auto recover = probe("recover", 2, {&intake_});
    auto after = probe("after", 1, {&shooter_});
    auto first = path({2, 2, 0}, {{12, 2}});
    auto list = tempo::Setlist::named("first route faults");
    list.drive(first).run_on_failure(recover.handle()).run_after(after.handle());
    auto compiled = h().compile(list);
    compiled.run->mark_start(h().t);
    setlist_test::capture_stderr([&] { fault_route(compiled, 0); });
    EXPECT_EQ(starts(recover), 1);
    EXPECT_EQ(starts(after), 0) << "run_after ran where the route stopped";
    EXPECT_LT(h().pose().x_m, 11.0);
    EXPECT_NEAR(std::hypot(h().speeds().vx_mps, h().speeds().vy_mps), 0.0, 1e-9);
}

TEST_F(SetlistTickFaultTest, OnALaterRouteOnlyThatRouteFails) {
    auto first_recover = probe("first recover", 2, {&intake_});
    auto first_after = probe("first after", 1, {&shooter_});
    auto recover = probe("recover", 2, {&intake_});
    auto after = probe("after", 1, {&shooter_});
    auto first = path({2, 2, 0}, {{4, 2}});
    auto second = tempo::Composer::start_at(4, 2, 0);
    second.to(12, 2);
    auto list = tempo::Setlist::named("later route faults");
    list.drive(first).run_on_failure(first_recover.handle()).run_after(first_after.handle());
    list.drive(second).run_on_failure(recover.handle()).run_after(after.handle());
    auto compiled = h().compile(list);
    compiled.run->mark_start(h().t);
    ASSERT_TRUE(h().run_step(compiled, 0, 20.0));
    EXPECT_EQ(starts(first_after), 1) << "the first route arrived";
    EXPECT_EQ(starts(first_recover), 0);
    setlist_test::capture_stderr([&] { fault_route(compiled, 1); });
    EXPECT_EQ(starts(recover), 1);
    EXPECT_EQ(starts(after), 0);
    EXPECT_EQ(starts(first_recover), 0);
}

TEST_F(SetlistTickFaultTest, OnALaterLegItStartsNoRecoveryAnEarlierLegAlreadyStarted) {
    auto leg = probe("leg", 2, {&intake_});
    auto whole = probe("whole", 2, {&shooter_});
    auto after = probe("after", 1);
    auto slow = path({2, 2, 0});
    slow.limits(0.2, 0.5, 1.0);
    slow.to(6, 2);
    slow.to(6, 4);
    auto list = tempo::Setlist::named("leg then fault");
    list.drive(slow).run_on_failure(whole.handle()).run_after(after.handle())
        .at(1).give_up_after(0.4).run_on_failure(leg.handle());
    auto compiled = h().compile(list);
    compiled.run->mark_start(h().t);
    setlist_test::capture_stderr([&] { fault_route(compiled, 0, 1); });
    EXPECT_EQ(starts(leg), 1) << "the fault started the leg's recovery a second time";
    EXPECT_EQ(starts(whole), 1) << "the fault started the run's recovery a second time";
    EXPECT_EQ(starts(after), 0);
}

// the last leg gave up and its recovery finished while the robot slows to rest;
// a fault on that same leg starts it no second time.
TEST_F(SetlistTickFaultTest, OnALegWhoseFailureAlreadyRanItsRecoveryItDoesNotStartItAgain) {
    auto leg = probe("leg", 2, {&intake_});
    auto after = probe("after", 1);
    auto route = path({2, 2, 0});
    route.limits(2.0, 2.0, 2.0);
    route.to(12, 2);
    auto list = tempo::Setlist::named("failed leg then fault");
    list.drive(route).run_after(after.handle())
        .at(1).give_up_after(0.8).run_on_failure(leg.handle());
    auto compiled = h().compile(list);
    compiled.run->mark_start(h().t);
    auto* step = Harness::connecting_step(*compiled.steps[0]);
    ASSERT_NE(step, nullptr);
    int loops = 0;
    setlist_test::capture_stderr([&] {
        run_faulting(compiled, 0,
                     [step]() -> tempo::TempoAuto* {
                         return step->route_started() ? step->route().runtime() : nullptr;
                     },
                     [&](const tempo::TempoAuto& runtime) {
                         return runtime.phase() == tempo::TempoAuto::Phase::Done && ++loops >= 5;
                     });
    });
    EXPECT_EQ(leg.events, (Events{"initialize", "finished"}));
    EXPECT_EQ(starts(after), 0);
}

// the give-up time ends a controller whose end() throws, so the leg's failure
// and the fault land on one tick, with the leg's recovery still undelivered.
TEST_F(SetlistTickFaultTest, AsALegFailsItStartsThatLegsRecoveryOnce) {
    auto leg = probe("leg", 2, {&intake_});
    auto whole = probe("whole", 2, {&shooter_});
    auto after = probe("after", 1);
    auto slow = path({2, 2, 0});
    slow.limits(0.2, 0.5, 1.0);
    slow.to(6, 2).control(tempo::Control::custom(throws_at_end()));
    auto list = tempo::Setlist::named("leg and fault");
    list.drive(slow).run_on_failure(whole.handle()).run_after(after.handle())
        .at(1).give_up_after(0.4).run_on_failure(leg.handle());
    auto compiled = h().compile(list);
    compiled.run->mark_start(h().t);
    const std::string printed = setlist_test::capture_stderr([&] {
        EXPECT_TRUE(h().run_step(compiled, 0, 20.0));
        for (int loop = 0; loop < 10; ++loop) compiled.run->execute();
    });
    EXPECT_EQ(starts(leg), 1);
    EXPECT_EQ(starts(whole), 1);
    EXPECT_EQ(starts(after), 0);
    const std::string line = "[Tempo] auto tick failed: custom controller failed: "
                             "cleanup failure; commanding zero and ending this route";
    const auto first = printed.find(line);
    ASSERT_NE(first, std::string::npos) << printed;
    EXPECT_EQ(printed.find(line, first + 1), std::string::npos) << "printed twice: " << printed;
}

// a failure notified outside a tick ends the controller there, and its end()
// throwing stops a run that has not arrived.
TEST_F(SetlistTickFaultTest, ACleanupFailureOutsideATickFailsTheDriveAndPrintsItsLineOnce) {
    auto recover = probe("recover", 2, {&intake_});
    auto after = probe("after", 1, {&shooter_});
    auto route = path({2, 2, 0});
    route.to(12, 2).control(tempo::Control::custom(throws_at_end()));
    auto list = tempo::Setlist::named("cleanup outside a tick");
    list.drive(route).run_on_failure(recover.handle()).run_after(after.handle());
    auto compiled = h().compile(list);
    compiled.run->mark_start(h().t);
    auto* step = Harness::connecting_step(*compiled.steps[0]);
    ASSERT_NE(step, nullptr);
    bool notified = false;
    int loops = 0;
    const std::string printed = setlist_test::capture_stderr([&] {
        EXPECT_TRUE(h().run(*compiled.steps[0], 0, 20.0, [&] {
            compiled.run->execute();
            tempo::TempoAuto* runtime = step->route_started() ? step->route().runtime() : nullptr;
            if (notified || runtime == nullptr || ++loops < 5) return;
            notified = true;
            runtime->notify_segment_failed(h().t);
        }, false));
        for (int loop = 0; loop < 10; ++loop) compiled.run->execute();
    });
    EXPECT_TRUE(notified);
    EXPECT_EQ(starts(recover), 1);
    EXPECT_EQ(starts(after), 0);
    const std::string line = "[Tempo] auto tick failed: custom controller cleanup failed: "
                             "cleanup failure; commanding zero and ending this route";
    const auto first = printed.find(line);
    ASSERT_NE(first, std::string::npos) << printed;
    EXPECT_EQ(printed.find(line, first + 1), std::string::npos) << "printed twice: " << printed;
}

TEST_F(SetlistTickFaultTest, AControllerEndThatThrowsAfterTheLastLegArrivedIsNotAFailedDrive) {
    auto recover = probe("recover", 2, {&intake_});
    auto after = probe("after", 1, {&shooter_});
    auto leg_after = probe("leg after", 1);
    auto route = path({2, 2, 0});
    route.to(4, 2).control(tempo::Control::custom(throws_at_end()));
    auto list = tempo::Setlist::named("arrived");
    list.drive(route).run_on_failure(recover.handle()).run_after(after.handle())
        .at(1).run_after(leg_after.handle());
    auto compiled = h().compile(list);
    compiled.run->mark_start(h().t);
    const std::string printed = setlist_test::capture_stderr([&] {
        EXPECT_TRUE(h().run_step(compiled, 0, 20.0));
        for (int loop = 0; loop < 10; ++loop) compiled.run->execute();
    });
    EXPECT_EQ(starts(after), 1);
    EXPECT_EQ(starts(leg_after), 1);
    EXPECT_EQ(starts(recover), 0);
    EXPECT_NEAR(h().pose().x_m, 4.0, 0.1);
    const std::string line =
        "[Tempo] custom controller cleanup failed: cleanup failure; the route's last leg had already ended";
    const auto first = printed.find(line);
    ASSERT_NE(first, std::string::npos) << printed;
    EXPECT_EQ(printed.find(line, first + 1), std::string::npos) << "printed twice: " << printed;
    EXPECT_EQ(printed.find("auto tick failed"), std::string::npos) << printed;
}

// the leg's end_when ends it inside the core's tick, so the controller ends and
// throws on that tick with the last leg already over.
TEST_F(SetlistTickFaultTest, AControllerEndThatThrowsAsTheLastLegEndsOnATickIsNotAFailedDrive) {
    auto recover = probe("recover", 2, {&intake_});
    auto after = probe("after", 1, {&shooter_});
    auto route = path({2, 2, 0});
    route.to(12, 2).control(tempo::Control::custom(throws_at_end()))
        .end_when([this] { return h().pose().x_m > 3.0; });
    auto list = tempo::Setlist::named("ended on a tick");
    list.drive(route).run_on_failure(recover.handle()).run_after(after.handle());
    auto compiled = h().compile(list);
    compiled.run->mark_start(h().t);
    const std::string printed = setlist_test::capture_stderr([&] {
        EXPECT_TRUE(h().run_step(compiled, 0, 20.0));
        for (int loop = 0; loop < 10; ++loop) compiled.run->execute();
    });
    EXPECT_EQ(starts(after), 1);
    EXPECT_EQ(starts(recover), 0);
    EXPECT_NE(printed.find("the route's last leg had already ended"), std::string::npos) << printed;
}

// a pose that reads 6 cm short of the target settles there, outside a 2 cm
// tolerance and its slack, so the last leg ends missed without failing. A kP of 1
// commands 0.06 m/s at that error, under the 0.15 m/s the stall watchdog judges. Its run_after runs and the miss starts the run's recovery,
// whether or not the controller's end() throws as the leg ends.
TEST_F(SetlistTickFaultTest, AControllerEndThatThrowsOnAMissedLastLegChangesNothing) {
    using Phase = tempo::TempoAuto::Phase;
    tempo::detail::RobotConfig config;
    config.robot_radius_m = 0.2;
    config.gains.translation = tempo::PidConstants{1.0, 0.0, 0.0};
    tempo::Tempo::configure(config);
    for (const bool throws : {false, true}) {
        SCOPED_TRACE(throws ? "end throws" : "end returns");
        auto own = probe("own", 2, {&intake_});
        auto whole = probe("whole", 2, {&shooter_});
        auto after = probe("after", 1);
        auto route = path({2, 2, 0});
        route.to(4, 2).arrive_within(0.02, 0.1);
        h().reads_x_up_to = 3.94;
        auto list = tempo::Setlist::named("missed last leg");
        list.drive(route).run_on_failure(whole.handle()).run_after(after.handle())
            .at(1).run_on_failure(own.handle());
        auto compiled = h().compile(list);
        compiled.run->mark_start(h().t);
        auto* step = Harness::connecting_step(*compiled.steps[0]);
        ASSERT_NE(step, nullptr);
        tempo::TempoAuto* runtime = nullptr;
        tempo::PathFollower follower = [](const tempo::ControlContext& ctx) -> ChassisSpeeds {
            return ChassisSpeeds(tempo::detail::GeometryAccess::suggested(ctx));
        };
        follower.end = [&runtime, throws](bool) {
            if (throws && runtime != nullptr && runtime->phase() != Phase::Driving) {
                throw std::runtime_error("cleanup failure");
            }
        };
        const auto control = tempo::Control::custom(follower);
        const std::string printed = setlist_test::capture_stderr([&] {
            EXPECT_TRUE(h().run(*compiled.steps[0], 0, 20.0, [&] {
                compiled.run->execute();
                runtime = step->route_started() ? step->route().runtime() : nullptr;
                if (runtime == nullptr) return;
                if (runtime->phase() != Phase::Driving) return;
                tempo::detail::ComposerAccess::attach_controller(*runtime, control, h().pose(),
                                                                 h().t);
            }, false));
            for (int loop = 0; loop < 10; ++loop) compiled.run->execute();
        });
        EXPECT_EQ(starts(after), 1);
        EXPECT_EQ(starts(whole), 1) << "the miss starts it, and the throw adds nothing";
        EXPECT_EQ(starts(own), 0);
        const std::string line = "[Tempo] custom controller cleanup failed: cleanup failure; "
                                 "the route's last leg had already ended";
        const auto first = printed.find(line);
        if (throws) {
            ASSERT_NE(first, std::string::npos) << printed;
            EXPECT_EQ(printed.find(line, first + 1), std::string::npos) << printed;
        } else {
            EXPECT_EQ(first, std::string::npos) << printed;
        }
        EXPECT_EQ(printed.find("auto tick failed"), std::string::npos) << printed;
    }
}

// a failure notified on the leg ahead of a pause moves the core into the wait with
// its index already on the last leg, which has not driven, so the controller's
// end() throwing there fails the drive.
TEST_F(SetlistTickFaultTest, AControllerEndThatThrowsAheadOfAPauseBeforeTheLastLegFailsTheDrive) {
    auto recover = probe("recover", 2, {&intake_});
    auto after = probe("after", 1, {&shooter_});
    tempo::TempoAuto* driving = nullptr;
    std::optional<tempo::TempoAuto::Phase> ended_in;
    int ended_on = -1;
    tempo::PathFollower follower = throws_at_end();
    follower.end = [&](bool) {
        ended_in = driving->phase();
        ended_on = driving->current_segment();
        throw std::runtime_error("cleanup failure");
    };
    auto route = path({2, 2, 0});
    route.to(4, 2).control(tempo::Control::custom(follower))
        .arrival(tempo::Arrival::pause(0.5));
    route.to(8, 2);
    auto list = tempo::Setlist::named("paused");
    list.drive(route).run_on_failure(recover.handle()).run_after(after.handle());
    auto compiled = h().compile(list);
    compiled.run->mark_start(h().t);
    auto* step = Harness::connecting_step(*compiled.steps[0]);
    ASSERT_NE(step, nullptr);
    bool notified = false;
    int loops = 0;
    const std::string printed = setlist_test::capture_stderr([&] {
        EXPECT_TRUE(h().run(*compiled.steps[0], 0, 20.0, [&] {
            compiled.run->execute();
            tempo::TempoAuto* runtime = step->route_started() ? step->route().runtime() : nullptr;
            if (runtime != nullptr) driving = runtime;
            if (notified || runtime == nullptr || ++loops < 5) return;
            notified = true;
            runtime->notify_segment_failed(h().t);
        }, false));
        for (int loop = 0; loop < 10; ++loop) compiled.run->execute();
    });
    EXPECT_TRUE(notified);
    ASSERT_TRUE(ended_in.has_value()) << printed;
    EXPECT_EQ(static_cast<int>(*ended_in), static_cast<int>(tempo::TempoAuto::Phase::Waiting))
        << printed;
    EXPECT_EQ(ended_on, 1) << printed;
    EXPECT_EQ(starts(recover), 1);
    EXPECT_EQ(starts(after), 0);
    EXPECT_LT(h().pose().x_m, 5.0) << "the last leg drove";
    EXPECT_NE(printed.find("commanding zero and ending this route"), std::string::npos) << printed;
    EXPECT_EQ(printed.find("last leg had already ended"), std::string::npos) << printed;
}

// a stall on the leg ahead of a pause starts that leg's recovery and moves the core
// into the wait with its index on the next leg, where the controller's end()
// throws. The next leg never drove, so its recovery stays unstarted.
TEST_F(SetlistTickFaultTest, AFaultInAWaitAfterAFailedLegStartsNoRecoveryOfTheNextLeg) {
    using Phase = tempo::TempoAuto::Phase;
    auto ended = probe("ended", 2, {&intake_});
    auto next = probe("next", 2);
    auto whole = probe("whole", 2, {&shooter_});
    auto after = probe("after", 1);
    tempo::TempoAuto* driving = nullptr;
    std::optional<Phase> ended_in;
    int ended_on = -1;
    tempo::PathFollower follower = throws_at_end();
    follower.end = [&](bool) {
        ended_in = driving->phase();
        ended_on = driving->current_segment();
        throw std::runtime_error("cleanup failure");
    };
    auto route = path({2, 2, 0});
    route.to(4, 2).control(tempo::Control::custom(follower)).arrival(tempo::Arrival::pause(0.5));
    route.to(8, 2);
    h().reads_x_up_to = 2.01;
    auto list = tempo::Setlist::named("stalled ahead of a pause");
    list.drive(route).run_on_failure(whole.handle()).run_after(after.handle())
        .at(1).run_on_failure(ended.handle())
        .at(2).run_on_failure(next.handle());
    auto compiled = h().compile(list);
    compiled.run->mark_start(h().t);
    auto* step = Harness::connecting_step(*compiled.steps[0]);
    ASSERT_NE(step, nullptr);
    const std::string printed = setlist_test::capture_stderr([&] {
        EXPECT_TRUE(h().run(*compiled.steps[0], 0, 20.0, [&] {
            compiled.run->execute();
            if (step->route_started() && step->route().runtime() != nullptr) {
                driving = step->route().runtime();
            }
        }, false));
        for (int loop = 0; loop < 10; ++loop) compiled.run->execute();
    });
    ASSERT_TRUE(ended_in.has_value()) << printed;
    EXPECT_EQ(static_cast<int>(*ended_in), static_cast<int>(Phase::Waiting)) << printed;
    EXPECT_EQ(ended_on, 1) << printed;
    EXPECT_EQ(starts(ended), 1) << "the failed leg's recovery started twice or not at all";
    EXPECT_EQ(starts(next), 0) << "a leg that never drove started its recovery";
    EXPECT_EQ(starts(whole), 1);
    EXPECT_EQ(starts(after), 0);
}

// the core has moved on to the next leg when the first leg's controller ends and
// throws. The first leg had arrived and the next has not driven: neither starts its
// recovery, and the run fails.
TEST_F(SetlistTickFaultTest, AControllerEndThatThrowsAsTheNextLegStartsStartsNoLegsRecovery) {
    using Phase = tempo::TempoAuto::Phase;
    auto ended = probe("ended", 2, {&intake_});
    auto next = probe("next", 2);
    auto whole = probe("whole", 2, {&shooter_});
    auto after = probe("after", 1);
    tempo::TempoAuto* driving = nullptr;
    std::optional<Phase> ended_in;
    int ended_on = -1;
    tempo::PathFollower follower = throws_at_end();
    follower.end = [&](bool) {
        ended_in = driving->phase();
        ended_on = driving->current_segment();
        throw std::runtime_error("cleanup failure");
    };
    auto route = path({2, 2, 0});
    route.to(4, 2).control(tempo::Control::custom(follower));
    route.to(10, 2);
    auto list = tempo::Setlist::named("next leg starts");
    list.drive(route).run_on_failure(whole.handle()).run_after(after.handle())
        .at(1).run_on_failure(ended.handle())
        .at(2).run_on_failure(next.handle());
    auto compiled = h().compile(list);
    compiled.run->mark_start(h().t);
    auto* step = Harness::connecting_step(*compiled.steps[0]);
    ASSERT_NE(step, nullptr);
    bool arrived = false;
    int fault_leg = -2;
    const std::string printed = setlist_test::capture_stderr([&] {
        EXPECT_TRUE(h().run(*compiled.steps[0], 0, 20.0, [&] {
            compiled.run->execute();
            if (arrived || !step->route_started() || step->route().runtime() == nullptr) return;
            driving = step->route().runtime();
            if (h().pose().x_m < 2.5) return;
            arrived = true;
            tempo::detail::ComposerAccess::arrive_in_core(*driving, h().t);
            tempo::detail::GeometryAccess::tick(*driving, h().pose(), h().t + 0.001);
            fault_leg = tempo::detail::ComposerAccess::fault_leg(*driving);
        }, false));
        for (int loop = 0; loop < 10; ++loop) compiled.run->execute();
    });
    ASSERT_TRUE(ended_in.has_value()) << printed;
    EXPECT_EQ(static_cast<int>(*ended_in), static_cast<int>(Phase::Driving)) << printed;
    EXPECT_EQ(ended_on, 1) << printed;
    EXPECT_EQ(fault_leg, -1) << printed;
    EXPECT_EQ(starts(ended), 0) << "an arrived leg started its recovery";
    EXPECT_EQ(starts(next), 0) << "a leg that never drove started its recovery";
    EXPECT_EQ(starts(whole), 1);
    EXPECT_EQ(starts(after), 0);
}

// the first leg arrived and the core waits with its index on the next leg. Neither
// leg was driving as the tick faulted, so only the run's recovery starts.
TEST_F(SetlistTickFaultTest, AFaultDuringAPauseStartsNoLegsRecovery) {
    using Phase = tempo::TempoAuto::Phase;
    auto ended = probe("ended", 2, {&intake_});
    auto next = probe("next", 2);
    auto whole = probe("whole", 2, {&shooter_});
    auto after = probe("after", 1);
    auto route = path({2, 2, 0});
    route.to(4, 2).arrival(tempo::Arrival::pause(2.0));
    route.to(8, 2);
    auto list = tempo::Setlist::named("fault in a pause");
    list.drive(route).run_on_failure(whole.handle()).run_after(after.handle())
        .at(1).run_on_failure(ended.handle())
        .at(2).run_on_failure(next.handle());
    auto compiled = h().compile(list);
    compiled.run->mark_start(h().t);
    auto* step = Harness::connecting_step(*compiled.steps[0]);
    ASSERT_NE(step, nullptr);
    int loops = 0;
    setlist_test::capture_stderr([&] {
        run_faulting(compiled, 0,
                     [step]() -> tempo::TempoAuto* {
                         return step->route_started() ? step->route().runtime() : nullptr;
                     },
                     [&](const tempo::TempoAuto& runtime) {
                         return runtime.phase() == Phase::Waiting && ++loops >= 5;
                     });
    });
    EXPECT_EQ(starts(ended), 0);
    EXPECT_EQ(starts(next), 0);
    EXPECT_EQ(starts(whole), 1);
    EXPECT_EQ(starts(after), 0);
    EXPECT_LT(h().pose().x_m, 5.0);
}

// a leg still waiting on its run_before command has not driven, and the leg before
// it has arrived: a fault there starts only the run's recovery.
TEST_F(SetlistTickFaultTest, AFaultInALegsRunBeforeStartsNoRecoveryOfThatLeg) {
    using Phase = tempo::TempoAuto::Phase;
    for (const int waiting_leg : {0, 1}) {
        SCOPED_TRACE(waiting_leg);
        auto first_recovery = probe("first", 2, {&intake_});
        auto second_recovery = probe("second", 2);
        auto whole = probe("whole", 2, {&shooter_});
        auto hold = probe("hold", 500);
        auto route = path({2, 2, 0});
        route.to(4, 2);
        route.to(8, 2);
        auto list = tempo::Setlist::named("fault in run_before");
        list.drive(route).run_on_failure(whole.handle())
            .at(1).run_on_failure(first_recovery.handle())
            .at(2).run_on_failure(second_recovery.handle())
            .at(waiting_leg + 1).run_before(hold.handle());
        auto compiled = h().compile(list);
        compiled.run->mark_start(h().t);
        auto* step = Harness::connecting_step(*compiled.steps[0]);
        ASSERT_NE(step, nullptr);
        int loops = 0;
        setlist_test::capture_stderr([&] {
            run_faulting(compiled, 0,
                         [step]() -> tempo::TempoAuto* {
                             return step->route_started() ? step->route().runtime() : nullptr;
                         },
                         [&](const tempo::TempoAuto& runtime) {
                             return runtime.phase() == Phase::PreBlocking
                                 && runtime.current_segment() == waiting_leg && ++loops >= 5;
                         });
        });
        EXPECT_EQ(starts(first_recovery), 0);
        EXPECT_EQ(starts(second_recovery), 0);
        EXPECT_EQ(starts(whole), 1);
    }
}

// the first leg arrived and holds for its run_after command: it has ended, so a
// fault there starts only the run's recovery.
TEST_F(SetlistTickFaultTest, AFaultOnAnArrivedLegHoldingForItsRunAfterStartsNoLegsRecovery) {
    using Phase = tempo::TempoAuto::Phase;
    auto ended = probe("ended", 2, {&intake_});
    auto next = probe("next", 2);
    auto whole = probe("whole", 2, {&shooter_});
    auto after = probe("after", 1);
    auto hold = probe("hold", 500);
    auto route = path({2, 2, 0});
    route.to(4, 2);
    route.to(8, 2);
    auto list = tempo::Setlist::named("arrived and holding");
    list.drive(route).run_on_failure(whole.handle()).run_after(after.handle())
        .at(1).run_on_failure(ended.handle()).run_after(hold.handle())
        .at(2).run_on_failure(next.handle());
    auto compiled = h().compile(list);
    compiled.run->mark_start(h().t);
    auto* step = Harness::connecting_step(*compiled.steps[0]);
    ASSERT_NE(step, nullptr);
    int loops = 0;
    setlist_test::capture_stderr([&] {
        run_faulting(compiled, 0,
                     [step]() -> tempo::TempoAuto* {
                         return step->route_started() ? step->route().runtime() : nullptr;
                     },
                     [&](const tempo::TempoAuto& runtime) {
                         return runtime.phase() == Phase::PostBlocking
                             && runtime.current_segment() == 0 && ++loops >= 5;
                     });
    });
    EXPECT_EQ(starts(ended), 0) << "an arrived leg started its recovery";
    EXPECT_EQ(starts(next), 0);
    EXPECT_EQ(starts(whole), 1);
    EXPECT_EQ(starts(after), 0);
}

// a leg handed to its arrive_with command is still being driven and has not ended.
TEST_F(SetlistTickFaultTest, AFaultWhileAnArriveWithCommandDrivesStartsThatLegsRecovery) {
    using Phase = tempo::TempoAuto::Phase;
    auto own = probe("own", 2, {&intake_});
    auto whole = probe("whole", 2, {&shooter_});
    auto after = probe("after", 1);
    auto align = probe("align", -1, {tempo::detail::drive_requirement_token()});
    auto route = path({2, 2, 0});
    route.to(6, 2).arrive_with(align.handle());
    auto list = tempo::Setlist::named("handed off");
    list.drive(route).run_on_failure(whole.handle()).run_after(after.handle())
        .at(1).run_on_failure(own.handle());
    auto compiled = h().compile(list);
    compiled.run->mark_start(h().t);
    auto* step = Harness::connecting_step(*compiled.steps[0]);
    ASSERT_NE(step, nullptr);
    int loops = 0;
    setlist_test::capture_stderr([&] {
        run_faulting(compiled, 0,
                     [step]() -> tempo::TempoAuto* {
                         return step->route_started() ? step->route().runtime() : nullptr;
                     },
                     [&](const tempo::TempoAuto& runtime) {
                         return runtime.phase() == Phase::HandedOff && ++loops >= 5;
                     });
    });
    EXPECT_EQ(starts(align), 1);
    EXPECT_EQ(starts(own), 1) << "the leg was still being driven";
    EXPECT_EQ(starts(whole), 1);
    EXPECT_EQ(starts(after), 0);
}

// the route's first tick is refused, before any leg has driven.
TEST_F(SetlistTickFaultTest, AFaultOnTheFirstTickStartsNoLegsRecovery) {
    auto own = probe("own", 2, {&intake_});
    auto whole = probe("whole", 2, {&shooter_});
    auto after = probe("after", 1);
    auto route = path({2, 2, 0});
    route.to(12, 2);
    auto list = tempo::Setlist::named("first tick");
    list.drive(route).run_on_failure(whole.handle()).run_after(after.handle())
        .at(1).run_on_failure(own.handle());
    auto compiled = h().compile(list);
    compiled.run->mark_start(h().t);
    auto* step = Harness::connecting_step(*compiled.steps[0]);
    ASSERT_NE(step, nullptr);
    bool armed = false;
    h().pose_lost = [&](double) {
        tempo::TempoAuto* runtime = step->route_started() ? step->route().runtime() : nullptr;
        if (!armed && runtime != nullptr) {
            armed = true;
            EXPECT_EQ(runtime->phase(), tempo::TempoAuto::Phase::NotStarted);
            tempo::TempoAutoTestAccess::fault_next_tick(*runtime);
        }
        return false;
    };
    const std::string printed = setlist_test::capture_stderr([&] {
        EXPECT_TRUE(h().run_step(compiled, 0, 20.0));
        for (int loop = 0; loop < 10; ++loop) compiled.run->execute();
    });
    h().pose_lost = [](double) { return false; };
    EXPECT_TRUE(armed);
    EXPECT_NE(printed.find("auto tick failed"), std::string::npos) << printed;
    EXPECT_EQ(starts(own), 0) << "a leg that never drove started its recovery";
    EXPECT_EQ(starts(whole), 1);
    EXPECT_EQ(starts(after), 0);
}

TEST_F(SetlistTickFaultTest, AControllerEndThatThrowsBeforeTheLastLegFailsTheDrive) {
    auto recover = probe("recover", 2, {&intake_});
    auto after = probe("after", 1, {&shooter_});
    auto route = path({2, 2, 0});
    route.to(4, 2).control(tempo::Control::custom(throws_at_end()));
    route.to(10, 2);
    auto list = tempo::Setlist::named("ended early");
    list.drive(route).run_on_failure(recover.handle()).run_after(after.handle());
    auto compiled = h().compile(list);
    compiled.run->mark_start(h().t);
    setlist_test::capture_stderr([&] {
        EXPECT_TRUE(h().run_step(compiled, 0, 20.0));
        for (int loop = 0; loop < 10; ++loop) compiled.run->execute();
    });
    EXPECT_EQ(starts(recover), 1);
    EXPECT_EQ(starts(after), 0);
    EXPECT_LT(h().pose().x_m, 9.0);
}

TEST_F(SetlistTickFaultTest, AControllerThatThrowsWhileDrivingFailsTheDrive) {
    auto own = probe("own", 2);
    auto recover = probe("recover", 2, {&intake_});
    auto after = probe("after", 1, {&shooter_});
    int ticks = 0;
    tempo::PathFollower follower = [&ticks](const tempo::ControlContext& ctx) -> ChassisSpeeds {
        if (++ticks > 5) throw std::runtime_error("compute failure");
        return ChassisSpeeds(tempo::detail::GeometryAccess::suggested(ctx));
    };
    auto route = path({2, 2, 0});
    route.to(12, 2).control(tempo::Control::custom(follower));
    auto list = tempo::Setlist::named("compute throws");
    list.drive(route).run_on_failure(recover.handle()).run_after(after.handle())
        .at(1).run_on_failure(own.handle());
    auto compiled = h().compile(list);
    compiled.run->mark_start(h().t);
    setlist_test::capture_stderr([&] {
        EXPECT_TRUE(h().run_step(compiled, 0, 20.0));
        for (int loop = 0; loop < 10; ++loop) compiled.run->execute();
    });
    EXPECT_EQ(starts(own), 1) << "the leg was driving as its controller threw";
    EXPECT_EQ(starts(recover), 1);
    EXPECT_EQ(starts(after), 0);
}

// a controller that throws on its first call has not commanded its leg, so that
// leg never drove and starts no recovery of its own.
TEST_F(SetlistTickFaultTest, AControllerThatThrowsOnItsFirstCallStartsNoLegsRecovery) {
    auto first = probe("first", 2);
    auto second = probe("second", 2);
    auto recover = probe("recover", 2, {&intake_});
    auto after = probe("after", 1, {&shooter_});
    tempo::PathFollower follower = [](const tempo::ControlContext&) -> ChassisSpeeds {
        throw std::runtime_error("compute failure");
    };
    auto route = path({2, 2, 0});
    route.to(4, 2);
    route.to(8, 2).control(tempo::Control::custom(follower));
    auto list = tempo::Setlist::named("first call throws");
    list.drive(route).run_on_failure(recover.handle()).run_after(after.handle())
        .at(1).run_on_failure(first.handle())
        .at(2).run_on_failure(second.handle());
    auto compiled = h().compile(list);
    compiled.run->mark_start(h().t);
    const std::string printed = setlist_test::capture_stderr([&] {
        EXPECT_TRUE(h().run_step(compiled, 0, 20.0));
        for (int loop = 0; loop < 10; ++loop) compiled.run->execute();
    });
    EXPECT_NE(printed.find("compute failure"), std::string::npos) << printed;
    EXPECT_EQ(starts(first), 0);
    EXPECT_EQ(starts(second), 0) << "a leg that never drove started its recovery";
    EXPECT_EQ(starts(recover), 1);
    EXPECT_EQ(starts(after), 0);
}

TEST_F(SetlistTickFaultTest, ARouteInterruptedAfterAFaultStartsNoRecovery) {
    auto own = probe("own", 2, {&intake_});
    auto whole = probe("whole", 2, {&shooter_});
    auto after = probe("after", 1);
    auto route = path({2, 2, 0});
    route.to(12, 2).run_on_failure(own.handle());
    auto list = tempo::Setlist::named("interrupted");
    list.drive(route).run_on_failure(whole.handle()).run_after(after.handle());
    auto compiled = h().compile(list);
    compiled.run->mark_start(h().t);
    auto& top = *compiled.steps[0];
    auto* step = Harness::connecting_step(top);
    ASSERT_NE(step, nullptr);
    setlist_test::capture_stderr([&] {
        top.initialize();
        bool faulted = false;
        for (int loop = 0; loop < 200 && !faulted; ++loop) {
            h().scheduler.begin_loop();
            top.execute();
            compiled.run->execute();
            tempo::TempoAuto* runtime = step->route_started() ? step->route().runtime() : nullptr;
            if (runtime != nullptr && loop >= 10) {
                tempo::TempoAutoTestAccess::fault_next_tick(*runtime);
                step->route().execute();
                faulted = runtime->tick_fault().has_value();
            }
            h().scheduler.loop();
            h().advance();
        }
        EXPECT_TRUE(faulted);
        top.end(true);
        for (int loop = 0; loop < 10; ++loop) compiled.run->execute();
    });
    EXPECT_EQ(starts(own), 0);
    EXPECT_EQ(starts(whole), 0);
    EXPECT_EQ(starts(after), 0);
}

TEST_F(SetlistTickFaultTest, ARouteCommandThatFaultsStartsItsLegsRecoveryOnce) {
    auto recover = probe("recover", 2, {&intake_});
    auto route = path({2, 2, 0});
    route.to(12, 2).run_on_failure(recover.handle());
    auto definition = tempo::detail::ComposerAccess::freeze(route);
    auto command = h().standalone([definition] {
        return tempo::detail::ComposerAccess::new_runtime(
            definition, tempo::detail::OccurrenceResetPolicy::Authored);
    });
    h().place({2, 2, 0});
    bool faulted = false;
    int loops = 0;
    setlist_test::capture_stderr([&] {
        EXPECT_TRUE(h().run(*command, 0, 30.0, [&] {
            tempo::TempoAuto* runtime = command->runtime();
            if (faulted || runtime == nullptr || ++loops < 10) return;
            faulted = true;
            tempo::TempoAutoTestAccess::fault_next_tick(*runtime);
        }));
    });
    EXPECT_TRUE(faulted);
    EXPECT_EQ(starts(recover), 1);
}

TEST_F(SetlistTickFaultTest, TheLegItEndsOnStartsItsOwnRecovery) {
    auto own = probe("own", 2, {&intake_});
    auto other = probe("other", 2, {&shooter_});
    auto route = path({2, 2, 0}, {{6, 2}, {6, 8}});
    auto list = tempo::Setlist::named("leg recovery");
    list.drive(route)
        .at(1).run_on_failure(other.handle())
        .at(2).run_on_failure(own.handle());
    auto compiled = h().compile(list);
    compiled.run->mark_start(h().t);
    setlist_test::capture_stderr([&] { fault_route(compiled, 0, 1); });
    EXPECT_EQ(starts(own), 1);
    EXPECT_EQ(starts(other), 0) << "a leg it did not end on started its recovery";
}

TEST_F(SetlistTickFaultTest, OnAConnectingDriveTheRouteDoesNotDrive) {
    auto recover = probe("recover", 2, {&intake_});
    auto after = probe("after", 1, {&shooter_});
    auto first = path({2, 2, 0}, {{4, 2}});
    auto second = tempo::Composer::start_at(12, 2, 0);
    second.to(14, 2);
    auto list = tempo::Setlist::named("connector faults");
    list.drive(first);
    list.drive(second).run_on_failure(recover.handle()).run_after(after.handle());
    auto compiled = h().compile(list);
    compiled.run->mark_start(h().t);
    ASSERT_TRUE(h().run_step(compiled, 0, 20.0));
    auto* step = Harness::connecting_step(*compiled.steps[1]);
    ASSERT_NE(step, nullptr);
    int loops = 0;
    setlist_test::capture_stderr([&] {
        run_faulting(compiled, 1,
                     [step]() -> tempo::TempoAuto* {
                         return step->connecting() && step->last_connector() != nullptr
                             ? step->last_connector()->runtime()
                             : nullptr;
                     },
                     [&](const tempo::TempoAuto&) { return ++loops >= 10; });
    });
    EXPECT_FALSE(step->route_started()) << "the route drove after its connecting drive faulted";
    EXPECT_EQ(starts(recover), 1);
    EXPECT_EQ(starts(after), 0);
}

TEST_F(SetlistRunTest, AWholeRunRecoveryStartsOnceWhenALegFails) {
    auto recover = probe("recover", 5, {&intake_});
    auto slow = path({2, 2, 0});
    slow.limits(0.2, 0.5, 1.0);
    slow.to(6, 2);
    slow.to(6, 2.5);
    auto list = tempo::Setlist::named("leg fails");
    list.drive(slow).run_on_failure(recover.handle())
        .at(1).give_up_after(0.4)
        .at(2).give_up_after(0.4);
    ASSERT_TRUE(run_root(list, 20.0));
    h().run_scheduled(2.0);
    EXPECT_EQ(recover.events, (Events{"initialize", "finished"}))
        << "the whole-run recovery starts once, however many legs fail";
}

TEST_F(SetlistRunTest, ALegsRecoveryRunsBesideThePathsOwnOrAlone) {
    auto path_recovery = probe("path recovery", 5, {&intake_});
    auto run_recovery = probe("run recovery", 5, {&shooter_});
    auto both = path({2, 2, 0});
    both.limits(0.2, 0.5, 1.0);
    both.to(6, 2).give_up_after(0.4).run_on_failure(path_recovery.handle());
    auto with_both = tempo::Setlist::named("both");
    with_both.drive(both).at(1).run_on_failure(run_recovery.handle());
    ASSERT_TRUE(run_root(with_both, 20.0));
    h().run_scheduled(2.0);
    EXPECT_EQ(path_recovery.events, (Events{"initialize", "finished"}));
    EXPECT_EQ(run_recovery.events, (Events{"initialize", "finished"}));

    auto alone = probe("alone", 5, {&shooter_});
    auto plain = path({2, 2, 0});
    plain.limits(0.2, 0.5, 1.0);
    plain.to(6, 2);
    h().place({2, 2, 0});
    auto with_alone = tempo::Setlist::named("alone");
    with_alone.drive(plain).at(1).give_up_after(0.4).run_on_failure(alone.handle());
    ASSERT_TRUE(run_root(with_alone, 20.0));
    h().run_scheduled(2.0);
    EXPECT_EQ(alone.events, (Events{"initialize", "finished"}));
}

TEST_F(SetlistRunTest, AWholeRunRunAtFiresOnTheAutoClockAndOnAPredicate) {
    auto clocked = probe("clocked", 1);
    auto predicate = probe("predicate", 1, {&intake_});
    watch(predicate);
    auto route = path({2, 2, 0}, {{8, 2}});
    auto list = tempo::Setlist::named("run at");
    list.drive(route)
        .run(tempo::Condition::match_time(0.5), clocked.handle())
        .run(tempo::Condition::when([this] { return h().pose().x_m > 3.0; }),
                predicate.handle());
    const double start = h().t;
    ASSERT_TRUE(run_root(list, 20.0));
    EXPECT_EQ(clocked.events, (Events{"initialize", "finished"}));
    EXPECT_NEAR(clocked.started_at - start, 0.5, 0.05);
    EXPECT_EQ(predicate.events, (Events{"initialize", "finished"}));
    EXPECT_NEAR(started_pose(predicate).x_m, 3.0, 0.2);
}

// the example from the Setlist reference: whole-run and leg commands on one path.
TEST_F(SetlistRunTest, LegCommandsRunOnTheirLegAndEndWhenOnALegLetsThePathGoOn) {
    auto spin = probe("spin", -1, {&intake_});
    auto deploy = probe("deploy", 10, {&shooter_});
    auto spin_up = probe("spin_up", 1);
    auto shoot = probe("shoot", 5);
    watch(deploy);
    watch(spin_up);
    watch(shoot);
    auto to_coral = path({2, 2, 0}, {{4, 2}, {8, 2}, {8, 5}});
    auto list = tempo::Setlist::named("legs");
    list.drive(to_coral)
        .run(0, 1, spin.handle())
        .at(2)
            .run_before(deploy.handle())
            .run(tempo::Condition::progress(0.25), spin_up.handle())
            .end_when([this] { return h().pose().x_m > 5.5; })
        .at(3)
            .run_after(shoot.handle());
    ASSERT_TRUE(run_root(list, 30.0));
    EXPECT_NEAR(started_pose(deploy).x_m, 4.0, 0.15) << "leg 2's run_before runs where leg 2 starts";
    EXPECT_EQ(deploy.events, (Events{"initialize", "finished"}));
    EXPECT_NEAR(started_pose(spin_up).x_m, 5.0, 0.3) << "a quarter of the way along leg 2";
    EXPECT_EQ(shoot.events, (Events{"initialize", "finished"}));
    EXPECT_NEAR(started_pose(shoot).y_m, 5.0, 0.1) << "leg 3's run_after runs on its arrival";
    for (const auto& tick : h().ticks) {
        if (tick.pose.y_m > 2.3) {
            EXPECT_LT(tick.pose.x_m, 7.5) << "leg 2 ran on after its end_when";
            break;
        }
    }
    EXPECT_EQ(spin.events, (Events{"initialize", "interrupted"}));
}

TEST_F(SetlistRunTest, ARequiredLegTriggerFiresOnItsLegsArrival) {
    auto late = probe("late", 1);
    watch(late);
    auto route = path({2, 2, 0}, {{6, 2}});
    auto list = tempo::Setlist::named("required");
    list.drive(route)
        .at(1).run(tempo::Condition::progress(0.995), late.handle())
        .give_up_after(10);
    ASSERT_TRUE(run_root(list, 20.0));
    EXPECT_EQ(late.events, (Events{"initialize", "finished"}));
    // the 5 cm arrival tolerance reaches the end of the path before 99.5% of it.
    EXPECT_GE(started_pose(late).x_m, 6 - 0.05 - 1e-6);
}

TEST_F(SetlistRunTest, ARunsCommandsStayWithThatRunAndNeverChangeThePath) {
    auto spin = probe("spin", -1, {&intake_});
    auto shared = path({2, 2, 0}, {{4, 2}});
    auto with = tempo::Setlist::named("with");
    with.drive(shared).at(1).run(0, 1, spin.handle());
    auto without = tempo::Setlist::named("without");
    without.drive(shared);

    EXPECT_TRUE(holds(requirements(with), &intake_));
    EXPECT_FALSE(holds(requirements(without), &intake_));
    EXPECT_TRUE(shared.is_frozen());
    const auto definition = tempo::detail::ComposerAccess::freeze(shared);
    EXPECT_TRUE(tempo::detail::ComposerAccess::hooks(definition).empty())
        << "the path itself gained the run's command";

    ASSERT_TRUE(run_root(without, 20.0));
    EXPECT_TRUE(spin.events.empty()) << "the other auto ran this run's command";
    h().place({2, 2, 0});
    ASSERT_TRUE(run_root(with, 20.0));
    EXPECT_EQ(spin.events, (Events{"initialize", "interrupted"}));
    h().place({2, 2, 0});
    ASSERT_TRUE(run_root(without, 20.0));
    EXPECT_EQ(spin.events.size(), 2u) << "running the other auto again ran this run's command";
}

TEST_F(SetlistRunTest, AWholeRunCommandOnTheDrivetrainFailsTheFreezeNamingIt) {
    auto nudge = probe("nudge", 1, {Access::drive_requirement_token()});
    auto route = path({2, 2, 0}, {{4, 2}});
    auto list = tempo::Setlist::named("drive hook");
    list.drive(route).run(0, 1, nudge.handle());
    try {
        Access::freeze(list);
        FAIL() << "expected the drive command to fail the freeze";
    } catch (const std::invalid_argument& error) {
        EXPECT_EQ(std::string(error.what()),
                  "[Tempo] run command 'nudge' on the whole drive of the route from"
                  " (2.00, 2.00) requires the drivetrain, which its route already drives");
    }
}

TEST_F(SetlistRunTest, ARunsCommandsCountInTheConcurrencyCheck) {
    auto spin = probe("spin", -1, {&intake_});
    auto stow = probe("stow", 1, {&intake_});
    auto list = tempo::Setlist::named("conflict");
    list.parallel(tempo::Step::drive(path({2, 2, 0}, {{4, 2}})).run(0, 1, spin.handle()),
                  step(stow));
    try {
        Access::freeze(list);
        FAIL() << "expected a requirement conflict";
    } catch (const std::invalid_argument& error) {
        EXPECT_EQ(std::string(error.what()),
                  "concurrent Setlist steps share a requirement: run command 'spin'"
                  " on the whole drive of the route from (2.00, 2.00) and the command 'stow' both"
                  " require Intake");
    }

    auto grab = probe("grab", 1, {&intake_});
    auto legs = tempo::Setlist::named("leg conflict");
    legs.deadline(tempo::Step::drive(path({2, 2, 0}, {{4, 2}})).at(1).run_after(grab.handle()),
                  step(stow));
    try {
        Access::freeze(legs);
        FAIL() << "expected a requirement conflict";
    } catch (const std::invalid_argument& error) {
        EXPECT_EQ(std::string(error.what()).rfind(
                      "concurrent Setlist steps share a requirement: run_after command 'grab'"
                      " on the way to waypoint 1 of the route from (2.00, 2.00)",
                      0),
                  0u)
            << error.what();
    }
}

TEST_F(SetlistRunTest, StepDriveCarriesItsCommandsIntoEveryKindOfGroup) {
    auto spin = probe("spin", -1, {&intake_});
    auto tap = probe("tap", 1);
    auto after = probe("after", 5, {&intake_});
    auto before = probe("before", 5, {&intake_});
    auto feed = probe("feed", 1, {&shooter_});
    auto wait = probe("wait", 400);
    auto route = path({2, 2, 0}, {{4, 2}, {6, 2}});
    auto list = tempo::Setlist::named("groups");
    list.sequence(tempo::Step::drive(route).run(0, 1, spin.handle()), step(feed))
        .parallel(tempo::Step::drive(route).at(2).run(tempo::Condition::progress(0.5),
                                                          tap.handle()),
                  step(feed))
        .race(tempo::Step::drive(route).run_after(after.handle()), step(wait))
        .deadline(tempo::Step::drive(route).at(1).run_before(before.handle()), step(feed));
    const auto held = requirements(list);
    EXPECT_TRUE(holds(held, Access::drive_requirement_token()));
    EXPECT_TRUE(holds(held, &intake_));
    EXPECT_TRUE(holds(held, &shooter_));
    const auto& groups = Access::children(*Access::root(*Access::freeze(list)));
    ASSERT_EQ(groups.size(), 4u);
    for (std::size_t i = 0; i < groups.size(); ++i) {
        const auto& occurrence = Access::composer(*Access::children(*groups[i]).front());
        const bool leg_hooks = !tempo::detail::ComposerAccess::hooks(occurrence).empty();
        EXPECT_EQ(leg_hooks, i == 1 || i == 3)
            << "leg commands belong to the route, whole-run ones to its step; group " << i;
    }

    // every group runs its path with this run's commands.
    h().place({2, 2, 0});
    ASSERT_TRUE(run_root(list, 60.0));
    EXPECT_EQ(spin.events, (Events{"initialize", "interrupted"}));
    EXPECT_EQ(tap.events, (Events{"initialize", "finished"}));
    EXPECT_EQ(after.events, (Events{"initialize", "finished"}));
    EXPECT_EQ(wait.events, (Events{"initialize", "interrupted"}))
        << "the race ends with the route step";
    EXPECT_EQ(before.events, (Events{"initialize", "finished"}));
    EXPECT_NEAR(h().pose().x_m, 6.0, 0.1);
}

TEST_F(SetlistRunTest, ANestedSetlistIsAGroupMemberLikeAnyOther) {
    auto stow = probe("stow", 1, {&shooter_});
    auto list = tempo::Setlist::named("Station Cycle");
    list.parallel(tempo::Setlist::named("Return").drive(path({2, 2, 0}, {{4, 2}})), step(stow));
    const auto held = requirements(list);
    EXPECT_TRUE(holds(held, Access::drive_requirement_token()));
    EXPECT_TRUE(holds(held, &shooter_));
    h().place({2, 2, 0});
    ASSERT_TRUE(run_root(list, 20.0));
    EXPECT_EQ(stow.events, (Events{"initialize", "finished"}));
    EXPECT_NEAR(h().pose().x_m, 4.0, 0.1);
}

TEST_F(SetlistRunTest, WhenRunsTheSideItsCheckPicks) {
    for (const bool check : {true, false}) {
        h().place({0, 0, 0});
        h().resets.clear();
        auto list = tempo::Setlist::named("pick");
        list.when([check] { return check; }, path({2, 2, 0}, {{4, 2}}))
            .otherwise(path({2, 6, 0}, {{4, 6}}));
        ASSERT_TRUE(run_root(list, 20.0));
        EXPECT_NEAR(h().pose().y_m, check ? 2.0 : 6.0, 0.1);
        ASSERT_EQ(h().resets.size(), 1u) << "the side that ran is the auto's first route";
        EXPECT_EQ(h().resets.front().y_m, check ? 2.0 : 6.0);
    }
}

TEST_F(SetlistRunTest, AFalseCheckWithoutOtherwiseRunsNothing) {
    auto probe_step = probe("probe", 1);
    auto list = tempo::Setlist::named("nothing");
    list.when([] { return false; }, step(probe_step));
    ASSERT_TRUE(run_root(list, 1.0));
    EXPECT_TRUE(probe_step.events.empty());
    EXPECT_LE(h().ticks.size(), 1u);
}

TEST_F(SetlistRunTest, TheCheckIsMadeOnceWhenTheAutoReachesIt) {
    int checks = 0;
    auto yes = probe("yes", 3);
    auto list = tempo::Setlist::named("once");
    list.when([&checks] { return ++checks > 0; }, step(yes));
    Access::freeze(list);
    EXPECT_EQ(checks, 0) << "the check ran before the auto reached it";
    ASSERT_TRUE(run_root(list, 1.0));
    EXPECT_EQ(checks, 1);
    EXPECT_EQ(yes.events, (Events{"initialize", "finished"}));
}

TEST_F(SetlistRunTest, WhenTakesAMatchTimeOrAWhenCondition) {
    auto early = probe("early", 1);
    auto late = probe("late", 1);
    auto predicate = probe("predicate", 1);
    auto at_start = tempo::Setlist::named("t0");
    at_start.when(tempo::Condition::match_time(0), step(early));
    auto much_later = tempo::Setlist::named("t100");
    much_later.when(tempo::Condition::match_time(100), step(late));
    auto when = tempo::Setlist::named("p");
    when.when(tempo::Condition::when([] { return true; }), step(predicate));
    ASSERT_TRUE(run_root(at_start, 1.0));
    ASSERT_TRUE(run_root(much_later, 1.0));
    ASSERT_TRUE(run_root(when, 1.0));
    EXPECT_EQ(early.events, (Events{"initialize", "finished"}));
    EXPECT_TRUE(late.events.empty());
    EXPECT_EQ(predicate.events, (Events{"initialize", "finished"}));
}

TEST_F(SetlistRunTest, ABranchHoldsTheRequirementsOfBothSidesAndTheFreezeChecksBoth) {
    auto intake_step = probe("intake", 1, {&intake_});
    auto shoot = probe("shoot", 1, {&shooter_});
    auto both = tempo::Setlist::named("both");
    both.when([] { return true; }, step(intake_step)).otherwise(step(shoot));
    const auto held = requirements(both);
    EXPECT_TRUE(holds(held, &intake_));
    EXPECT_TRUE(holds(held, &shooter_));
    EXPECT_EQ(Access::kind(*Access::children(*Access::root(*Access::freeze(both))).front()),
              Access::NodeKind::When);

    auto x = probe("x", 1);
    auto nudge = probe("nudge", 1, {Access::drive_requirement_token()});
    auto drive_hook = tempo::Setlist::named("drive hook");
    drive_hook.when([] { return true; }, step(x))
        .otherwise(tempo::Step::drive(path({2, 2, 0}, {{4, 2}})).run(0, 1, nudge.handle()));
    EXPECT_THROW(Access::freeze(drive_hook), std::invalid_argument);

    auto a = probe("a", 1, {&intake_});
    auto b = probe("b", 1, {&intake_});
    auto lane = tempo::Setlist::named("lane");
    lane.parallel(step(a), step(b));
    auto concurrent = tempo::Setlist::named("concurrent");
    concurrent.when([] { return true; }, step(x)).otherwise(lane);
    EXPECT_THROW(Access::freeze(concurrent), std::invalid_argument);

    auto mirrored = path({2, 2, 0}, {{4, 2}});
    auto fixed = path({2, 2, 0}, {{4, 2}});
    fixed.origin_alliance(tempo::Alliance::Neutral);
    auto frames = tempo::Setlist::named("frames");
    frames.when([] { return true; }, mirrored).otherwise(fixed);
    EXPECT_THROW(Access::freeze(frames), std::invalid_argument);
}

// the first route the auto starts resets odometry by its own setting, whichever
// route it is: here the route after a branch that ran nothing.
TEST_F(SetlistRunTest, OdometryResetsAtTheFirstRouteTheAutoStartsThroughABranch) {
    h().place({0, 0, 0});
    auto skipped = path({2, 2, 0}, {{4, 2}});
    auto after = path({6, 6, 0}, {{8, 6}});
    auto list = tempo::Setlist::named("skip");
    list.when([] { return false; }, skipped).drive(after);
    auto compiled = h().run_top_steps(list, 20.0);
    ASSERT_EQ(h().resets.size(), 1u);
    EXPECT_EQ(h().resets.front().x_m, 6.0);
    EXPECT_EQ(h().resets.front().y_m, 6.0);
    auto* step_after = Harness::connecting_step(*compiled.steps[1]);
    ASSERT_NE(step_after, nullptr);
    EXPECT_FALSE(step_after->connected()) << "the first route to start never connects";
    EXPECT_NEAR(h().pose().x_m, 8.0, 0.1);
}

TEST_F(SetlistRunTest, TheRouteAfterABranchThatDroveJoinsIt) {
    h().place({0, 0, 0});
    auto taken = path({2, 2, 0}, {{4, 2}});
    auto after = path({6, 6, 0}, {{8, 6}});
    auto list = tempo::Setlist::named("take");
    list.when([] { return true; }, taken).drive(after);
    auto compiled = h().run_top_steps(list, 20.0);
    ASSERT_EQ(h().resets.size(), 1u);
    EXPECT_EQ(h().resets.front().x_m, 2.0);
    EXPECT_TRUE(Harness::connected(*compiled.steps[1]));
    EXPECT_NEAR(h().pose().x_m, 8.0, 0.1);
}

TEST_F(SetlistRunTest, AStepDriveIsFixedOncePassedAndCanBePassedAgain) {
    auto spin = probe("spin", -1, {&intake_});
    auto feed = probe("feed", 1, {&shooter_});
    auto wait = probe("wait", 50);
    auto late = probe("late", 1);
    auto route = path({2, 2, 0}, {{4, 2}});
    auto step_drive = tempo::Step::drive(route).run(0, 1, spin.handle());
    auto first = tempo::Setlist::named("first");
    first.parallel(step_drive, step(feed));
    try {
        step_drive.run_after(late.handle());
        FAIL() << "a step already in an auto took another command";
    } catch (const std::logic_error& error) {
        EXPECT_EQ(typeid(error), typeid(std::logic_error));
        EXPECT_EQ(std::string(error.what()),
                  "[Tempo] this step is already part of an auto; start a new Step.drive");
    }
    auto second = tempo::Setlist::named("second");
    second.race(step_drive, step(wait));
    EXPECT_TRUE(holds(requirements(first), &intake_));
    EXPECT_TRUE(holds(requirements(second), &intake_));
}

// a step built in one expression and held with auto&& is a value, not a
// reference to a temporary that has gone: the verbs return it by value.
TEST_F(SetlistRunTest, AStepHeldWithAutoRefRefIsAValue) {
    auto spin = probe("spin", -1, {&intake_});
    auto feed = probe("feed", 1, {&shooter_});
    auto route = path({2, 2, 0}, {{4, 2}, {6, 2}});
    static_assert(std::is_same_v<decltype(tempo::Step::drive(route).at(1)), tempo::DriveStep>);
    auto&& held = tempo::Step::drive(route).at(2);
    held.run(0, 1, spin.handle());
    auto list = tempo::Setlist::named("held");
    list.parallel(held, step(feed));
    const auto& groups = Access::children(*Access::root(*Access::freeze(list)));
    const auto& occurrence = Access::composer(*Access::children(*groups.front()).front());
    const auto hooks = tempo::detail::ComposerAccess::hooks(occurrence);
    ASSERT_EQ(hooks.size(), 1u);
    EXPECT_EQ(hooks.front().command, spin.handle());
    EXPECT_EQ(hooks.front().leg, 1) << "the command stays on leg 2";
}

// a whole-run window on the intake gives way to leg 2's run_before on the
// intake and stays ended; the drive goes on.
TEST_F(SetlistRunTest, AWholeRunWindowALegCommandTakesOverFromStaysEnded) {
    auto spin = probe("spin", -1, {&intake_});
    auto deploy = probe("deploy", 10, {&intake_});
    auto to_coral = path({2, 2, 0}, {{4, 2}, {8, 2}, {8, 5}});
    auto list = tempo::Setlist::named("restart");
    list.drive(to_coral)
        .run(0, 1, spin.handle())
        .at(2)
            .run_before(deploy.handle());
    ASSERT_TRUE(run_root(list, 30.0));
    EXPECT_EQ(deploy.events, (Events{"initialize", "finished"}));
    EXPECT_EQ(spin.events, (Events{"initialize", "interrupted"}))
        << "the window gives way to leg 2's run_before";
    EXPECT_LE(spin.ended_at, deploy.started_at + 1e-9);
}

// a whole-run recovery started as a leg fails meets the route's own running
// hooks under the claim rule: it takes over from one that allows it and is
// refused by one that does not.
TEST_F(SetlistRunTest, AWholeRunRecoveryMeetsTheRoutesRunningHooks) {
    for (const bool cancel_incoming : {false, true}) {
        auto spin = probe("spin", -1, {&intake_});
        spin.cancel_incoming = cancel_incoming;
        auto recover = probe("recover", 5, {&intake_});
        auto slow = path({2, 2, 0});
        slow.limits(0.2, 0.5, 1.0);
        slow.to(6, 2).run(0.0, spin.handle());
        h().place({2, 2, 0});
        auto list = tempo::Setlist::named("meets hooks");
        list.drive(slow).run_on_failure(recover.handle()).at(1).give_up_after(0.4);
        const std::string console =
            setlist_test::capture_stderr([&] { ASSERT_TRUE(run_root(list, 20.0)); });
        h().run_scheduled(2.0);
        if (cancel_incoming) {
            EXPECT_TRUE(recover.events.empty()) << "the recovery started";
            EXPECT_NE(console.find("[Tempo] command 'recover' did not start: 'spin' is running"
                                   " and cannot be interrupted"),
                      std::string::npos)
                << console;
            EXPECT_EQ(spin.events, (Events{"initialize", "interrupted"}));
        } else {
            EXPECT_EQ(recover.events, (Events{"initialize", "finished"}));
            EXPECT_EQ(spin.events, (Events{"initialize", "interrupted"}));
            EXPECT_LE(spin.ended_at, recover.started_at + 1e-9)
                << "the hook ended after the recovery started";
        }
    }
}

// a failure the route finds only as it finishes: leg 1's run_after ends, leg 2
// cannot be planned, and the route is skipped past it and done on that tick.
// The whole-run recovery starting then still meets leg 1's run hook, which
// refuses it.
TEST_F(SetlistRunTest, AFailureFoundAsTheRouteFinishesStillMeetsItsHooks) {
    auto hold = probe("hold", -1, {&intake_});
    hold.cancel_incoming = true;
    auto settle = probe("settle", 3);
    auto recover = probe("recover", 5, {&intake_});
    auto route = tempo::Composer::start_at(2, 10, 0).reset_odometry(true);
    route.to(4, 10).run(0.0, hold.handle()).run_after(settle.handle())
        .to(10, 10).stay_within(tempo::Region::rectangle(1, 9, 5, 11));
    auto list = tempo::Setlist::named("finish");
    list.drive(route).run_on_failure(recover.handle());
    const std::string console =
        setlist_test::capture_stderr([&] { ASSERT_TRUE(run_root(list, 20.0)); });
    h().run_scheduled(2.0);
    EXPECT_EQ(settle.events, (Events{"initialize", "finished"}));
    EXPECT_TRUE(recover.events.empty()) << "the recovery started";
    EXPECT_NE(console.find("[Tempo] command 'recover' did not start: 'hold' is running and"
                           " cannot be interrupted"),
              std::string::npos)
        << console;
}

// a run with whole-run commands takes its connecting drive with their footprint.
TEST_F(SetlistRunTest, TheConnectingDriveCarriesTheRunsWholeRunFootprint) {
    auto spin = probe("spin", -1, {&intake_});
    tempo::Tempo::extensions().define("Front", tempo::RobotExtension::front(0.3));
    tempo::Tempo::commands().bind("spin", spin.handle(),
                                  tempo::CommandEffect::while_running("Front"));
    auto first = path({2, 2, 0}, {{4, 2}});
    auto second = path({4, 4, 0}, {{6, 4}});
    auto list = tempo::Setlist::named("footprint");
    list.drive(first).drive(second).run(0, 1, spin.handle());
    std::optional<tempo::RobotExtension> connecting;
    auto compiled = h().compile(list);
    compiled.run->mark_start(h().t);
    ASSERT_TRUE(h().run_step(compiled, 0, 20.0));
    auto* step_second = Harness::connecting_step(*compiled.steps[1]);
    ASSERT_NE(step_second, nullptr);
    auto run = compiled.run;
    ASSERT_TRUE(h().run(*compiled.steps[1], 1, 20.0, [&] {
        run->execute();
        if (!connecting && step_second->connecting()) {
            if (auto* runtime = step_second->last_connector()->runtime()) {
                connecting = runtime->segments_view().front().extension;
            }
        }
    }, false));
    ASSERT_TRUE(connecting.has_value()) << "the second route never connected";
    EXPECT_EQ(*connecting, tempo::RobotExtension::front(0.3));
}

TEST_F(SetlistRunTest, TheFirstRouteToStartUsesItsOwnResetSetting) {
    h().place({1, 1, 0});
    auto skipped = path({2, 2, 0}, {{4, 2}});
    auto no_reset = tempo::Composer::start_at(1, 1, 0);
    no_reset.to(3, 1);
    auto after = path({3, 1, 0}, {{5, 1}});
    auto list = tempo::Setlist::named("own setting");
    list.when([] { return false; }, skipped).otherwise(no_reset).drive(after);
    h().run_top_steps(list, 20.0);
    EXPECT_TRUE(h().resets.empty());
    EXPECT_NEAR(h().pose().x_m, 5.0, 0.1);
}

}  // namespace
