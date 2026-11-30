// an auto run without a command scheduler: hooks given as plain callables, a
// wait that holds the robot still, and a second route that connects as it
// would on the command path. The same auto authored with commands and run
// through the root the WPILib adapter runs commands the same speeds every loop.
// The Java and Python suites run the same auto.

#include "internal/AllianceSource.h"
#include <gtest/gtest.h>

#include "console_capture.h"
#include <fstream>
#include <nlohmann/json.hpp>

#include <cmath>
#include <functional>
#include <limits>
#include <optional>
#include <memory>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <vector>

#include "setlist_harness.h"
#include "internal/CommandOps.h"
#include "internal/DirectRuns.h"
#include "internal/NativeHooks.h"
#include "internal/SetlistAccess.h"
#include "test_time.h"
#include "geometry.h"

namespace {

using setlist_test::distance;
using setlist_test::FakeCommand;
using setlist_test::Harness;

constexpr double kGateHoldS = 0.5;

static_assert(std::is_base_of_v<tempo::Auto, tempo::Composer>);
static_assert(std::is_base_of_v<tempo::Auto, tempo::Setlist>);

/// a wait that turns true `kGateHoldS` after it was first asked.
struct Gate {
    const double* clock = nullptr;
    double first_asked = std::numeric_limits<double>::quiet_NaN();
    bool asked = false;
    bool ask() {
        if (!asked) {
            asked = true;
            first_asked = *clock;
        }
        return *clock - first_asked >= kGateHoldS - 1e-9;
    }
    bool open() const { return asked && *clock - first_asked >= kGateHoldS - 1e-9; }
};

/// one loop of the robot: what it was commanded and where it stood.
struct Loop {
    double t;
    tempo::detail::RobotSpeeds speeds;
    Pose2d pose;
    bool gate_shut;
    std::size_t hooks_done;
};

class NativeHooksTest : public ::testing::Test {
protected:
    void SetUp() override {
        tempo::detail::RobotConfig config;
        config.robot_radius_m = 0.2;
        tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(setlist_test::kPack));
        tempo::Tempo::configure(config);
        tempo::detail::alliance_source_for_testing([] { return tempo::Alliance::Blue; });
    }
    void TearDown() override {
        tempo::Tempo::reset_for_testing();
        tempo::detail::reset_command_ops_for_testing();
    }

    /// wire `h` as a robot without commands: its pose, reset and drive through
    /// `Tempo::configure`, its clock, and no command operations installed.
    static void wire_without_commands(Harness& h) {
        tempo::detail::reset_command_ops_for_testing();
        const tempo::detail::RouteIo io = h.io();
        drive_with(io);
        tempo::detail::set_drive_clock_for_testing(io.clock);
    }

    /// run `autonomous` from `start()` a loop at a time, as a TimedRobot's
    /// RobotPeriodic would, until it finishes or `max_s` passes.
    static std::vector<Loop> run_without_scheduler(Harness& h, tempo::Auto& autonomous,
                                                   const Gate& gate,
                                                   const std::vector<std::string>& log,
                                                   double max_s) {
        std::vector<Loop> loops;
        autonomous.start();
        const double until = h.t + max_s;
        while (h.t < until && !autonomous.is_finished()) {
            tempo::Tempo::update();
            loops.push_back({h.t, h.speeds(), h.pose(), gate.asked && !gate.open(), log.size()});
            h.advance();
        }
        return loops;
    }
};

Pose2d a_start() { return {2.0, 2.0, 0.0}; }
Pose2d b_start() { return {4.5, 2.5, 0.0}; }

TEST_F(NativeHooksTest, CallablesFireInOrderTheWaitHoldsTheRobotAndTheSecondRouteConnects) {
    Harness h;
    h.place(a_start());
    wire_without_commands(h);
    std::vector<std::string> log;
    Gate gate{&h.t};
    auto note = [&log](std::string name) { return [&log, name] { log.push_back(name); }; };

    auto a = tempo::Composer::start_at(a_start()).reset_odometry(true).to(4.0, 2.0)
                 .run_before(note("aBefore"))
                 .run(0, 1, note("aDuring"))
                 .run(tempo::Condition::progress(0.5), note("aHalf"))
                 .run_after([&gate] { return gate.ask(); });
    auto b = tempo::Composer::start_at(b_start()).to(6.0, 2.5)
                 .run_before(note("bBefore"))
                 .run_after(note("bAfter"));
    tempo::Setlist autonomous = tempo::Setlist::named("native");
    autonomous.drive(a).drive(b).run_after(note("runAfter"));

    const auto loops = run_without_scheduler(h, autonomous, gate, log, 30.0);
    ASSERT_TRUE(autonomous.is_finished()) << "the auto did not finish";
    EXPECT_EQ(log, (std::vector<std::string>{"aBefore", "aDuring", "aHalf", "bBefore", "bAfter",
                                            "runAfter"}));

    // while the wait is shut the robot is commanded to rest and stays put, and
    // nothing of the next route has run.
    std::size_t held = 0;
    std::optional<Pose2d> held_at;
    for (const Loop& loop : loops) {
        if (!loop.gate_shut) continue;
        ++held;
        if (!held_at) held_at = loop.pose;
        EXPECT_EQ(loop.speeds.vx_mps, 0.0) << "at t=" << loop.t;
        EXPECT_EQ(loop.speeds.vy_mps, 0.0) << "at t=" << loop.t;
        EXPECT_EQ(loop.speeds.omega_rad_ps, 0.0) << "at t=" << loop.t;
        EXPECT_LE(distance(loop.pose, {held_at->x_m, held_at->y_m}), 0.02) << "at t=" << loop.t;
        EXPECT_EQ(loop.hooks_done, 3u) << "a hook ran while the wait held, at t=" << loop.t;
    }
    EXPECT_GE(held, static_cast<std::size_t>(kGateHoldS / Harness::kDt) - 1);

    // the second route's own hook runs once its connecting drive has brought
    // the robot to its start, 0.7 m from where the first route ended.
    ASSERT_TRUE(held_at.has_value());
    EXPECT_GT(distance(*held_at, {b_start().x_m, b_start().y_m}), 0.5);
    for (const Loop& loop : loops) {
        if (loop.hooks_done == 4) {
            EXPECT_LE(distance(loop.pose, {b_start().x_m, b_start().y_m}),
                      tempo::Tempo::config().default_translation_tolerance_m + 0.02);
            break;
        }
    }
}

TEST_F(NativeHooksTest, TheSameAutoWithCommandsCommandsTheSameSpeedsEveryLoop) {
    // without the scheduler, native hooks.
    std::vector<Loop> direct;
    {
        Harness h;
        h.place(a_start());
        wire_without_commands(h);
        std::vector<std::string> log;
        Gate gate{&h.t};
        auto note = [&log](std::string name) { return [&log, name] { log.push_back(name); }; };
        auto a = tempo::Composer::start_at(a_start()).reset_odometry(true).to(4.0, 2.0)
                     .run_before(note("aBefore"))
                     .run(0, 1, note("aDuring"))
                     .run(tempo::Condition::progress(0.5), note("aHalf"))
                     .run_after([&gate] { return gate.ask(); });
        auto b = tempo::Composer::start_at(b_start()).to(6.0, 2.5)
                     .run_before(note("bBefore"))
                     .run_after(note("bAfter"));
        tempo::Setlist autonomous = tempo::Setlist::named("native");
        autonomous.drive(a).drive(b).run_after(note("runAfter"));
        direct = run_without_scheduler(h, autonomous, gate, log, 30.0);
        ASSERT_TRUE(autonomous.is_finished());
        tempo::Tempo::reset_for_testing();
        SetUp();
    }

    // the command path: the root the adapter schedules, with commands that do
    // the same.
    Harness h;
    h.place(a_start());
    std::vector<std::string> log;
    Gate gate{&h.t};
    auto once = [&log](FakeCommand& command, std::string name) {
        command.name = name;
        command.finish_after = 0;
        command.on_initialize = [&log, name] { log.push_back(name); };
    };
    FakeCommand a_before, a_during, a_half, a_gate, b_before, b_after, run_after;
    once(a_before, "aBefore");
    once(a_during, "aDuring");
    once(a_half, "aHalf");
    once(b_before, "bBefore");
    once(b_after, "bAfter");
    once(run_after, "runAfter");
    a_gate.name = "gate";
    a_gate.on_execute = [&a_gate, &gate] {
        if (gate.ask()) a_gate.finish_after = 0;
    };
    auto a = tempo::Composer::start_at(a_start()).reset_odometry(true).to(4.0, 2.0)
                 .run_before(a_before.handle())
                 .run(0, 1, a_during.handle())
                 .run(tempo::Condition::progress(0.5), a_half.handle())
                 .run_after(a_gate.handle());
    auto b = tempo::Composer::start_at(b_start()).to(6.0, 2.5)
                 .run_before(b_before.handle())
                 .run_after(b_after.handle());
    tempo::Setlist autonomous = tempo::Setlist::named("commands");
    autonomous.drive(a).drive(b).run_after(run_after.handle());
    auto root = h.root(autonomous);
    ASSERT_TRUE(h.run(*root, 0, 30.0));
    EXPECT_EQ(log, (std::vector<std::string>{"aBefore", "aDuring", "aHalf", "bBefore", "bAfter",
                                            "runAfter"}));

    ASSERT_EQ(h.ticks.size(), direct.size());
    for (std::size_t i = 0; i < direct.size(); ++i) {
        EXPECT_EQ(h.ticks[i].speeds.vx_mps, direct[i].speeds.vx_mps) << "loop " << i;
        EXPECT_EQ(h.ticks[i].speeds.vy_mps, direct[i].speeds.vy_mps) << "loop " << i;
        EXPECT_EQ(h.ticks[i].speeds.omega_rad_ps, direct[i].speeds.omega_rad_ps) << "loop " << i;
    }
}

tempo::Composer one_leg(std::vector<std::string>& log) {
    return tempo::Composer::start_at(a_start()).reset_odometry(true).to(4.0, 2.0)
        .run(0, 1, [&log] { log.push_back("during"); }, [&log] { log.push_back("ended"); });
}

TEST_F(NativeHooksTest, CancelStopAndStartingAnotherEndTheRun) {
    Harness h;
    h.place(a_start());
    wire_without_commands(h);
    std::vector<std::string> log;
    auto first = one_leg(log);
    auto second = tempo::Composer::start_at(a_start()).reset_odometry(true).to(3.0, 2.0);

    EXPECT_FALSE(first.is_finished()) << "an auto that never started has not finished";
    first.cancel();  // nothing is going; nothing happens
    first.start();
    for (int i = 0; i < 5; ++i) {
        tempo::Tempo::update();
        h.advance();
    }
    EXPECT_FALSE(first.is_finished());
    EXPECT_EQ(log, (std::vector<std::string>{"during"}));
    first.cancel();
    EXPECT_TRUE(first.is_finished());
    EXPECT_EQ(log, (std::vector<std::string>{"during", "ended"})) << "the window ends with its run";
    EXPECT_EQ(h.speeds().vx_mps, 0.0) << "a cancelled run leaves the robot at rest";

    first.start();
    EXPECT_FALSE(first.is_finished()) << "a fresh start is going again";
    tempo::Tempo::update();
    second.start();
    EXPECT_TRUE(first.is_finished()) << "starting another auto ends the one that ran";
    EXPECT_FALSE(second.is_finished());
    tempo::Tempo::stop();
    EXPECT_TRUE(second.is_finished());
    tempo::Tempo::update();  // nothing runs after a stop
}

/// the line autoFailure of the shared table gives for `why` in the auto `name`.
static std::string auto_ended(const nlohmann::json& failure, const std::string& name,
                              std::string why) {
    std::string line = failure.at("line").get<std::string>();
    line.replace(line.find("{auto}"), 6, name);
    line.replace(line.find("{why}"), 5, why);
    return line;
}

static std::size_t count_of(const std::string& text, const std::string& what) {
    std::size_t count = 0;
    for (std::size_t at = text.find(what); at != std::string::npos;
         at = text.find(what, at + what.size())) {
        ++count;
    }
    return count;
}

static nlohmann::json auto_failure_table() {
    std::ifstream file(std::string(TEMPO_REPO_ROOT) + "/tests/fixtures/api/runnableAcceptance.json");
    return nlohmann::json::parse(file).at("autoFailure");
}

// a hook that throws mid-leg ends its whole auto inside Tempo::update(): the
// loop sees no throw, the drivetrain is sent zero, the step after never runs,
// finally_do runs once and one line says which hook failed.
TEST_F(NativeHooksTest, AHookThatThrowsEndsItsAutoInsideUpdate) {
    const nlohmann::json failure = auto_failure_table();
    Harness h;
    h.place(a_start());
    wire_without_commands(h);
    std::vector<std::string> log;
    auto route = tempo::Composer::start_at(a_start()).reset_odometry(true).to(4.0, 2.0)
                     .run(0.5, [] { throw std::runtime_error("arm jammed"); });
    tempo::Setlist autonomous = tempo::Setlist::named("hookThrows");
    autonomous.drive(std::move(route))
        .then([&log] { log.push_back("after"); })
        .finally_do([&log] { log.push_back("finally"); });
    ::tempo::testing::capture_stderr();
    autonomous.start();
    EXPECT_NO_THROW({
        for (int i = 0; i < 2000 && !autonomous.is_finished(); ++i) {
            tempo::Tempo::update();
            h.advance();
        }
        tempo::Tempo::update();
    });
    const std::string console = ::tempo::testing::captured_stderr();
    EXPECT_TRUE(autonomous.is_finished());
    EXPECT_EQ(h.speeds().vx_mps, 0.0);
    EXPECT_EQ(h.speeds().vy_mps, 0.0);
    EXPECT_EQ(h.speeds().omega_rad_ps, 0.0);
    EXPECT_EQ(log, (std::vector<std::string>{"finally"})) << "the step after never ran";
    std::string why = failure.at("hookThrew").get<std::string>();
    why.replace(why.find("{hook}"), 6, "runOnce");
    why.replace(why.find("{error}"), 7, "arm jammed");
    EXPECT_EQ(count_of(console, auto_ended(failure, "hookThrows", why)), 1u) << console;
    EXPECT_EQ(count_of(console, "\" ended: "), 1u) << console;
}

// autoFailure's drivingStepThrows through Tempo::update(): a Setlist with no
// route whose only step drives the drivetrain itself and then throws. The
// root sends zero through the bound drivetrain, so the speed the step sent
// does not stay.
TEST_F(NativeHooksTest, ADrivingStepThatThrowsLeavesTheDrivetrainAtZeroInsideUpdate) {
    const nlohmann::json failure = auto_failure_table();
    Harness h;
    h.place(a_start());
    wire_without_commands(h);
    int shoved = 0;
    tempo::Setlist autonomous = tempo::Setlist::named("shoves");
    autonomous.then([&h, &shoved] {
        ++shoved;
        h.command(tempo::detail::RobotSpeeds{2.0, 0.0, 0.0});
        throw std::runtime_error("wheel slipped");
    });
    ::tempo::testing::capture_stderr();
    autonomous.start();
    EXPECT_NO_THROW({
        for (int i = 0; i < 2000 && !autonomous.is_finished(); ++i) {
            tempo::Tempo::update();
            h.advance();
        }
        tempo::Tempo::update();
    });
    const std::string console = ::tempo::testing::captured_stderr();
    EXPECT_TRUE(autonomous.is_finished());
    EXPECT_EQ(shoved, 1);
    EXPECT_EQ(h.speeds().vx_mps, 0.0) << "the speed the step sent stayed";
    EXPECT_EQ(h.speeds().vy_mps, 0.0);
    EXPECT_EQ(h.speeds().omega_rad_ps, 0.0);
    std::string why = failure.at("threw").get<std::string>();
    why.replace(why.find("{error}"), 7, "wheel slipped");
    EXPECT_EQ(count_of(console, auto_ended(failure, "shoves", why)), 1u) << console;
}

// a throw that is no std::exception is contained the same way.
TEST_F(NativeHooksTest, AHookThatThrowsSomethingElseEndsItsAutoInsideUpdate) {
    const nlohmann::json failure = auto_failure_table();
    Harness h;
    h.place(a_start());
    wire_without_commands(h);
    auto route = tempo::Composer::start_at(a_start()).reset_odometry(true).to(4.0, 2.0)
                     .run(0.5, [] { throw 7; });
    tempo::Setlist autonomous = tempo::Setlist::named("unknown");
    autonomous.drive(std::move(route));
    ::tempo::testing::capture_stderr();
    autonomous.start();
    EXPECT_NO_THROW({
        for (int i = 0; i < 2000 && !autonomous.is_finished(); ++i) {
            tempo::Tempo::update();
            h.advance();
        }
    });
    const std::string console = ::tempo::testing::captured_stderr();
    EXPECT_TRUE(autonomous.is_finished());
    std::string why = failure.at("hookThrew").get<std::string>();
    why.replace(why.find("{hook}"), 6, "runOnce");
    why.replace(why.find("{error}"), 7, failure.at("unknownError").get<std::string>());
    EXPECT_EQ(count_of(console, auto_ended(failure, "unknown", why)), 1u) << console;
}

TEST_F(NativeHooksTest, StartingWithoutADriveIsRefused) {
    auto route = tempo::Composer::start_at(a_start()).to(4.0, 2.0);
    EXPECT_THROW(route.start(), std::logic_error);
}

TEST_F(NativeHooksTest, CallableStepsAndGroupMembersRunWithoutTheScheduler) {
    Harness h;
    h.place(a_start());
    wire_without_commands(h);
    std::vector<std::string> log;
    auto route = tempo::Composer::start_at(a_start()).reset_odometry(true).to(3.0, 2.0);
    tempo::Setlist autonomous = tempo::Setlist::named("steps");
    autonomous.then([&log] { log.push_back("first"); })
        .parallel(route, [&log] { log.push_back("beside"); })
        .wait(tempo_test::Seconds{0.1})
        .when([] { return true; }, [&log] { log.push_back("yes"); })
        .otherwise([&log] { log.push_back("no"); });
    autonomous.start();
    for (int i = 0; i < 1500 && !autonomous.is_finished(); ++i) {
        tempo::Tempo::update();
        h.advance();
    }
    EXPECT_TRUE(autonomous.is_finished());
    EXPECT_EQ(log, (std::vector<std::string>{"first", "beside", "yes"}));
    EXPECT_LE(distance(h.pose(), {3.0, 2.0}),
              tempo::Tempo::config().default_translation_tolerance_m + 0.02);
}

TEST_F(NativeHooksTest, AHookThatStopsOrCancelsDuringAnUpdateEndsTheAutoAtRest) {
    for (const bool stop : {true, false}) {
        Harness h;
        h.place(a_start());
        wire_without_commands(h);
        std::vector<std::string> log;
        tempo::Auto* self = nullptr;
        auto route = tempo::Composer::start_at(a_start()).reset_odometry(true).to(4.0, 2.0)
                         .run(0, 1, [&log] { log.push_back("during"); },
                                     [&log] { log.push_back("ended"); })
                         .run(tempo::Condition::progress(0.3), [&self, stop] {
                             if (stop) {
                                 tempo::Tempo::stop();
                             } else {
                                 self->cancel();
                             }
                         });
        self = &route;
        route.start();
        for (int i = 0; i < 1500 && !route.is_finished(); ++i) {
            ASSERT_NO_THROW(tempo::Tempo::update());
            h.advance();
        }
        EXPECT_TRUE(route.is_finished()) << (stop ? "stop" : "cancel");
        EXPECT_EQ(log, (std::vector<std::string>{"during", "ended"}));
        EXPECT_EQ(h.speeds().vx_mps, 0.0);
        EXPECT_EQ(h.speeds().vy_mps, 0.0);
        EXPECT_LT(h.pose().x_m, 3.9) << "the auto ended before its leg did";
        EXPECT_NO_THROW(tempo::Tempo::update());
        tempo::Tempo::reset_for_testing();
        SetUp();
    }
}

TEST_F(NativeHooksTest, AHookThatStartsAnotherAutoStartsItOnceTheLoopIsOver) {
    Harness h;
    h.place(a_start());
    wire_without_commands(h);
    auto next = tempo::Composer::start_at(a_start()).reset_odometry(true).to(3.0, 2.0);
    auto first = tempo::Composer::start_at(a_start()).reset_odometry(true).to(4.0, 2.0)
                     .run_before([&next] { next.start(); });
    first.start();
    ASSERT_NO_THROW(tempo::Tempo::update());
    EXPECT_TRUE(first.is_finished());
    EXPECT_FALSE(next.is_finished());
    for (int i = 0; i < 1500 && !next.is_finished(); ++i) {
        tempo::Tempo::update();
        h.advance();
    }
    EXPECT_TRUE(next.is_finished());
}

TEST_F(NativeHooksTest, WithTheDrivetrainBoundToASubsystemStartSchedulesTheCommand) {
    Harness h;
    h.place(a_start());
    wire_without_commands(h);
    struct Calls {
        int made = 0, scheduled = 0, cancelled = 0, warmed = 0;
        bool running = false;
        void* command = nullptr;
    };
    auto calls = std::make_shared<Calls>();
    tempo::detail::ScheduledStarts starts;
    starts.make = [calls](auto) -> std::shared_ptr<void> {
        ++calls->made;
        auto command = std::make_shared<int>(0);
        calls->command = command.get();
        return command;
    };
    starts.schedule = [calls](void* command) {
        EXPECT_EQ(command, calls->command);
        ++calls->scheduled;
        calls->running = true;
    };
    starts.cancel = [calls](void*) {
        ++calls->cancelled;
        calls->running = false;
    };
    starts.is_scheduled = [calls](void*) { return calls->running; };
    starts.warmup = [calls](void* command) {
        EXPECT_EQ(command, calls->command);
        ++calls->warmed;
    };
    tempo::detail::install_scheduled_starts(starts);

    auto route = tempo::Composer::start_at(a_start()).reset_odometry(true).to(4.0, 2.0);
    route.warmup();
    EXPECT_EQ(calls->made, 1);
    EXPECT_EQ(calls->warmed, 1);
    route.start();
    EXPECT_EQ(calls->scheduled, 1);
    EXPECT_FALSE(route.is_finished());
    tempo::Tempo::update();  // the scheduler runs it; nothing runs here
    EXPECT_EQ(h.speeds().vx_mps, 0.0);
    calls->running = false;  // the scheduler finished it
    EXPECT_TRUE(route.is_finished());
    route.start();
    EXPECT_EQ(calls->made, 1) << "the auto keeps one command";
    EXPECT_EQ(calls->scheduled, 2);
    route.cancel();
    EXPECT_EQ(calls->cancelled, 1);
    EXPECT_TRUE(route.is_finished());
}

TEST_F(NativeHooksTest, AWarmedStartAdoptsTheRuntimeItsWarmupBuilt) {
    Harness h;
    h.place(a_start());
    wire_without_commands(h);
    auto route = tempo::Composer::start_at(a_start()).reset_odometry(true).to(4.0, 2.0);
    tempo::Setlist autonomous = tempo::Setlist::named("warmed");
    autonomous.drive(route);
    autonomous.warmup();
    auto direct = tempo::detail::SetlistAccess::direct_auto(autonomous);
    tempo::detail::RootRunCore* root = tempo::detail::direct_root_for_testing(*direct);
    ASSERT_NE(root, nullptr);
    ASSERT_TRUE(root->has_upcoming());
    const std::vector<tempo::detail::RouteCommandCore*> routes = root->upcoming_routes();
    ASSERT_EQ(routes.size(), 1u);
    routes[0]->settle_warmup();
    ASSERT_TRUE(routes[0]->has_upcoming());
    const tempo::TempoAuto* built = routes[0]->upcoming_runtime();
    autonomous.start();
    EXPECT_FALSE(root->has_upcoming()) << "the start ran the tree its warm-up compiled";
    tempo::Tempo::update();
    EXPECT_EQ(routes[0]->runtime(), built) << "the start adopted the warmed runtime";
    tempo::Tempo::stop();
}

TEST_F(NativeHooksTest, DisablingTheRobotEndsARunThatDoesNotRunWhenDisabled) {
    Harness h;
    h.place(a_start());
    wire_without_commands(h);
    bool disabled = false;
    tempo::detail::set_disabled_source([&disabled] { return disabled; });
    auto route = tempo::Composer::start_at(a_start()).reset_odometry(true).to(4.0, 2.0);
    route.start();
    for (int i = 0; i < 10; ++i) {
        tempo::Tempo::update();
        h.advance();
    }
    EXPECT_FALSE(route.is_finished());
    disabled = true;
    tempo::Tempo::update();
    EXPECT_TRUE(route.is_finished());
    EXPECT_EQ(h.speeds().vx_mps, 0.0);
}

TEST_F(NativeHooksTest, CallablesWrittenOnARouteAreFreedWithIt) {
    const std::size_t before = tempo::detail::native_hooks_alive_for_testing();
    const tempo::CommandHandle pinned = tempo::hooks::once([] {});
    {
        Harness h;
        h.place(a_start());
        wire_without_commands(h);
        auto route = tempo::Composer::start_at(a_start()).reset_odometry(true).to(3.0, 2.0)
                         .run_before([] {})
                         .run(0, 1, [] {}, [] {})
                         .run_after([] { return true; })
                         .run_after(pinned);
        tempo::Setlist autonomous = tempo::Setlist::named("freed");
        autonomous.drive(route).run_after([] {}).then([] {});
        EXPECT_EQ(tempo::detail::native_hooks_alive_for_testing(), before + 6);
        autonomous.start();
        for (int i = 0; i < 1500 && !autonomous.is_finished(); ++i) {
            tempo::Tempo::update();
            h.advance();
        }
        EXPECT_TRUE(autonomous.is_finished());
    }
    tempo::Tempo::reset_for_testing();
    EXPECT_EQ(tempo::detail::native_hooks_alive_for_testing(), before + 1)
        << "a factory handle stays; the route's own hooks go with it";
    EXPECT_TRUE(tempo::detail::is_native_hook(pinned));
}

TEST_F(NativeHooksTest, AFreedHookIsAHardErrorAndNeverReachesTheBindingsOps) {
    int reached = 0;
    tempo::detail::CommandOps inner;
    inner.initialize = [&reached](tempo::CommandHandle) { ++reached; };
    inner.execute = [&reached](tempo::CommandHandle) { ++reached; };
    inner.is_finished = [&reached](tempo::CommandHandle) { ++reached; return true; };
    inner.end = [&reached](tempo::CommandHandle, bool) { ++reached; };
    inner.name = [&reached](tempo::CommandHandle) { ++reached; return std::string("command"); };
    const tempo::detail::CommandOps ops = tempo::detail::with_native_hooks(inner);
    tempo::CommandHandle freed = nullptr;
    {
        tempo::detail::OwnedHook hook = tempo::detail::make_once([] {});
        freed = hook.handle;
        ops.initialize(freed);
    }
    for (const auto& call : std::vector<std::function<void()>>{
             [&] { ops.initialize(freed); }, [&] { ops.execute(freed); },
             [&] { (void)ops.is_finished(freed); }, [&] { ops.end(freed, true); },
             [&] { (void)ops.name(freed); }}) {
        try {
            call();
            ADD_FAILURE() << "a freed hook ran";
        } catch (const std::logic_error& error) {
            EXPECT_EQ(std::string(error.what()).rfind("[Tempo] a native hook ran after", 0), 0u)
                << error.what();
        }
    }
    EXPECT_EQ(reached, 0) << "a freed native handle must not fall through to the binding";
}

TEST_F(NativeHooksTest, AFreedHookStaysAHardErrorAfterItsRecordIsSwept) {
    int reached = 0;
    tempo::detail::CommandOps inner;
    inner.initialize = [&reached](tempo::CommandHandle) { ++reached; };
    inner.name = [&reached](tempo::CommandHandle) { ++reached; return std::string("command"); };
    const tempo::detail::CommandOps ops = tempo::detail::with_native_hooks(inner);
    tempo::CommandHandle freed = nullptr;
    {
        tempo::detail::OwnedHook hook = tempo::detail::make_once([] {});
        freed = hook.handle;
    }
    // hooks made and dropped one after another sweep the arena's freed records
    // many times over, the freed hook's among them.
    for (int i = 0; i < 4096; ++i) {
        tempo::detail::OwnedHook churn = tempo::detail::make_once([] {});
        EXPECT_NE(churn.handle, freed) << "a freed handle was handed out again";
    }
    for (const auto& call : std::vector<std::function<void()>>{
             [&] { ops.initialize(freed); }, [&] { (void)ops.name(freed); },
             [&] { (void)tempo::detail::is_native_hook(freed); }}) {
        try {
            call();
            ADD_FAILURE() << "a swept freed hook was taken for a binding's command";
        } catch (const std::logic_error& error) {
            EXPECT_EQ(std::string(error.what()).rfind("[Tempo] a native hook ran after", 0), 0u)
                << error.what();
        }
    }
    EXPECT_EQ(reached, 0) << "a swept freed handle must not fall through to the binding";
    int command = 0;
    EXPECT_FALSE(tempo::detail::is_native_hook(&command))
        << "a binding's own command is never taken for a native hook";
}

TEST_F(NativeHooksTest, ConfigureWithAnEmptyCallbackIsRefusedWithTheTempoPrefix) {
    const tempo::detail::RobotConfig config = tempo::Tempo::config();
    try {
        tempo::Tempo::configure([] { return Pose2d{}; }, std::function<void(const Pose2d&)>{},
                                &tempo_test::no_measured_speeds, [](const ChassisSpeeds&) {},
                                config);
        FAIL() << "an empty pose setter was accepted";
    } catch (const std::invalid_argument& error) {
        EXPECT_EQ(std::string(error.what()),
                  "[Tempo] Tempo::configure needs a pose getter, a pose setter and a velocity"
                  " runner; got an empty one");
    }
}

TEST_F(NativeHooksTest, ConfigureWithoutMeasuredSpeedsIsRefusedBeforeTheConfigIsInstalled) {
    tempo::detail::RobotConfig other = tempo::Tempo::config();
    other.robot_radius_m = 0.3;
    try {
        tempo::Tempo::configure([] { return Pose2d{}; }, [](const Pose2d&) {},
                                std::function<std::optional<ChassisSpeeds>()>{},
                                [](const ChassisSpeeds&) {}, other);
        FAIL() << "an empty measured-speeds function was accepted";
    } catch (const std::invalid_argument& error) {
        EXPECT_EQ(std::string(error.what()),
                  "[Tempo] Tempo::configure needs get_robot_relative_speeds, the drivetrain's"
                  " measured robot-relative speeds; got an empty function");
    }
    EXPECT_DOUBLE_EQ(tempo::Tempo::config().robot_radius_m, 0.2);
}

TEST_F(NativeHooksTest, ConfigureInstallsTheConfigItIsGiven) {
    tempo::detail::RobotConfig other = tempo::Tempo::config();
    other.robot_radius_m = 0.3;
    tempo::Tempo::configure([] { return Pose2d{}; }, [](const Pose2d&) {},
                            &tempo_test::no_measured_speeds, [](const ChassisSpeeds&) {}, other);
    EXPECT_DOUBLE_EQ(tempo::Tempo::config().robot_radius_m, 0.3);
}

TEST_F(NativeHooksTest, SharedRunWindowDecisions) {
    std::ifstream input(std::string(TEMPO_REPO_ROOT) + "/tests/fixtures/sequencing/runWindows.json");
    const auto fixture = nlohmann::json::parse(input);
    Harness h;
    wire_without_commands(h);
    for (const auto& c : fixture.at("cases")) {
        SCOPED_TRACE(c.at("name").get<std::string>());
        std::vector<std::string> log;
        h.place({2, 2, 0});
        const double started = h.t;
        const auto finish = c.at("finish").get<std::string>();
        const auto shape = c.value("shape", std::string("leg"));
        const double from = c.at("from").get<double>();
        const double to = c.at("to").get<double>();
        const double point = c.at("point").get<double>();
        auto on_start = [&] { log.push_back("start"); };
        auto on_end = [&] { log.push_back("end"); };
        // an arriveWith command that notes handoff as it starts and finishes
        // after five executes
        setlist_test::FakeCommand handoff{"handoff", {}, 5};
        handoff.on_initialize = [&] { log.push_back("handoff"); };
        std::optional<tempo::Composer> leg;
        std::optional<tempo::Setlist> list;
        tempo::Auto* route = nullptr;
        if (shape == "merged" || shape == "setlist") {
            tempo::Composer path = tempo::Composer::start_at(2, 2, 0).to(4, 2)
                .arrival(tempo::Arrival::through(1.0));
            if (shape == "merged") path.run(from, to, on_start, on_end);
            path.to(6, 2);
            if (shape == "merged") {
                path.run(point, [&] { log.push_back("point"); })
                    .run_after([&] { log.push_back("after"); });
                leg.emplace(std::move(path));
                route = &*leg;
            } else {
                list.emplace(tempo::Setlist::named("whole drive"));
                list->drive(path)
                    .run(from, to, on_start, on_end)
                    .run(point, [&] { log.push_back("point"); })
                    .run_after([&] { log.push_back("after"); });
                route = &*list;
            }
        } else {
            leg.emplace(tempo::Composer::start_at(2, 2, 0).to(6, 2)
                .run(from, to, on_start, on_end)
                .run(point, [&] { log.push_back("point"); })
                .run_after([&] { log.push_back("after"); }));
            if (shape == "arriveWith") {
                tempo::detail::install_command_ops(setlist_test::fake_ops());
                leg->arrive_with(handoff.handle());
            }
            if (finish == "giveUp") leg->give_up_after(0.2);
            if (finish == "deadline") leg->give_up_after(0.5);
            if (finish == "endWhen") leg->end_when([&] { return h.t - started >= 0.2; });
            route = &*leg;
        }
        route->start();
        for (int i = 0; i < 2000 && !route->is_finished(); ++i) {
            tempo::Tempo::update();
            h.advance();
            if (finish == "giveUp" || finish == "endWhen") h.place({2, 2, 0});
        }
        EXPECT_TRUE(route->is_finished());
        EXPECT_EQ(log, c.at("events").get<std::vector<std::string>>());
        if (shape == "arriveWith") wire_without_commands(h);
    }
}

}  // namespace
