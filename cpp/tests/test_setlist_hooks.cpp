// route hooks run as part of their route: their requirements belong to the
// auto, a conflict with a concurrent step fails the freeze, and no hook reaches
// a scheduler, so none can interrupt the auto that runs it. Recoveries outlive
// their route: the auto runs them, and when its steps finish first a root the
// scheduler runs directly hands each to a tail that holds only its subsystems.
// A route command built by hand schedules its hooks on their own, never onto a
// subsystem another command holds unless that is a default command or a hook or
// recovery such a route scheduled; a hook fired on the loop its route finishes
// starts and ends with the route.
// One auto clock: every route in a Setlist counts match_time from the auto's
// start. Mirrors Java SetlistHookTest and SetlistAutoClockTest.

#include "internal/AllianceSource.h"
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <functional>
#include <memory>
#include <numbers>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "setlist_harness.h"
#include "geometry.h"

namespace {

using Access = tempo::detail::SetlistAccess;
using setlist_test::capture_stderr;
using setlist_test::FakeCommand;
using setlist_test::Harness;
using setlist_test::Subsystem;

class FakeDefinition final {};

/// a step that finishes once `done` holds, as a WPILib wait-until command does.
class UntilStep final : public tempo::detail::RouteStep {
public:
    explicit UntilStep(std::function<bool()> done) : done_(std::move(done)) {}
    void initialize() override {}
    void execute() override {}
    bool is_finished() override { return done_(); }
    void end(bool) override {}

private:
    std::function<bool()> done_;
};

class SetlistHookTest : public ::testing::Test {
protected:
    void SetUp() override {
        tempo::detail::RobotConfig config;
        config.robot_radius_m = 0.2;
        tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(setlist_test::kPack));
        tempo::Tempo::configure(config);
        tempo::detail::alliance_source_for_testing([] { return tempo::Alliance::Blue; });
        harness_ = std::make_unique<Harness>(
            std::vector<const Subsystem*>{&intake_, &arm_, &leds_, &left_module_, &right_module_});
    }
    void TearDown() override {
        harness_.reset();
        tempo::Tempo::reset_for_testing();
    }

    Harness& h() { return *harness_; }

    /// a probe that records its lifecycle against the harness clock.
    FakeCommand probe(std::string name, int finish_after, std::vector<const void*> requirements) {
        FakeCommand command{std::move(name), std::move(requirements), finish_after};
        command.clock = &h().t;
        return command;
    }

    /// a native step with its requirements.
    static tempo::detail::OpaqueRunnable step(FakeCommand& command) {
        auto runnable = Access::make_opaque(std::make_shared<FakeDefinition>(), &command,
                                            command.requirements, false);
        runnable.name = command.name;
        return runnable;
    }

    static tempo::Composer route() {
        return tempo::Composer::start_at(2, 2, 0).reset_odometry(true);
    }

    /// a standalone route command over `path`, as Composer builds one.
    std::unique_ptr<tempo::detail::RouteCommandCore> standalone(tempo::Composer& path) {
        auto definition = tempo::detail::ComposerAccess::freeze(path);
        return h().standalone([definition] {
            return tempo::detail::ComposerAccess::new_runtime(
                definition, tempo::detail::OccurrenceResetPolicy::Authored);
        });
    }

    /// a route whose two legs both give up, starting `first` and then `second`.
    static tempo::Composer two_recoveries(FakeCommand& first, FakeCommand& second) {
        auto path = route();
        path.limits(0.15, 0.5, 1.0);
        path.to(6, 2).give_up_after(0.4).run_on_failure(first.handle());
        path.to(6, 4).give_up_after(0.4).run_on_failure(second.handle());
        return path;
    }

    /// a route command built by hand over `path`.
    std::unique_ptr<tempo::detail::RouteCommandCore> hand_built(tempo::Composer& path) {
        auto definition = tempo::detail::ComposerAccess::freeze(path);
        return h().hand_built([definition] {
            return tempo::detail::ComposerAccess::new_runtime(
                definition, tempo::detail::OccurrenceResetPolicy::Authored);
        });
    }

    Subsystem intake_{"Intake"};
    Subsystem arm_{"Arm"};
    Subsystem leds_{"Leds"};
    Subsystem left_module_{"Module"};
    Subsystem right_module_{"Module"};
    Subsystem other_drive_{"Other drive"};
    std::unique_ptr<Harness> harness_;
};

TEST_F(SetlistHookTest, HookRequirementsBelongToTheRouteAndTheAuto) {
    auto spin = probe("spin", -1, {&intake_});
    auto path = route();
    path.to(6, 2).run(0, 1, spin.handle());
    auto list = tempo::Setlist::named("owned");
    list.drive(path);
    const auto& requirements = *Access::requirements(Access::metadata(*Access::freeze(list)));
    EXPECT_NE(std::find(requirements.begin(), requirements.end(), &intake_), requirements.end());
    EXPECT_NE(std::find(requirements.begin(), requirements.end(),
                        Access::drive_requirement_token()), requirements.end());
}

TEST_F(SetlistHookTest, AHookThatSharesARequirementWithAConcurrentStepFailsTheFreezeNamingBoth) {
    auto spin = probe("spin", -1, {&intake_});
    auto stow = probe("stow", 1, {&intake_});
    auto path = route();
    path.to(6, 2);
    path.to(6, 4).run(0, 1, spin.handle());
    auto list = tempo::Setlist::named("conflict");
    list.parallel(path, step(stow));
    try {
        Access::freeze(list);
        FAIL() << "expected a requirement conflict";
    } catch (const std::invalid_argument& error) {
        EXPECT_EQ(std::string(error.what()),
                  "concurrent Setlist steps share a requirement: run command 'spin'"
                  " on the way to waypoint 2 of the route from (2.00, 2.00) and the command"
                  " 'stow' both"
                  " require Intake");
    }
    EXPECT_FALSE(path.is_frozen()) << "a failed freeze leaves the route authorable";
}

TEST_F(SetlistHookTest, AConflictOnSeveralSubsystemsNamesThemInOrder) {
    auto both = probe("both", -1, {&intake_, &arm_});
    auto other = probe("other", 1, {&arm_, &intake_});
    auto path = route();
    path.to(6, 2).run(0, 1, both.handle());
    auto list = tempo::Setlist::named("two shared");
    list.parallel(path, step(other));
    try {
        Access::freeze(list);
        FAIL() << "expected a requirement conflict";
    } catch (const std::invalid_argument& error) {
        EXPECT_EQ(std::string(error.what()),
                  "concurrent Setlist steps share a requirement: run command 'both'"
                  " on the way to waypoint 1 of the route from (2.00, 2.00) and the command"
                  " 'other' both"
                  " require Arm, Intake");
    }
}

// two subsystems that share a name are both listed, as the Java and Python
// bindings list them.
TEST_F(SetlistHookTest, AConflictOnTwoSubsystemsThatShareANameListsBoth) {
    auto both = probe("both", -1, {&left_module_, &right_module_});
    auto other = probe("other", 1, {&right_module_, &left_module_});
    auto path = route();
    path.to(6, 2).run(0, 1, both.handle());
    auto list = tempo::Setlist::named("two modules");
    list.parallel(path, step(other));
    try {
        Access::freeze(list);
        FAIL() << "expected a requirement conflict";
    } catch (const std::invalid_argument& error) {
        EXPECT_EQ(std::string(error.what()),
                  "concurrent Setlist steps share a requirement: run command 'both'"
                  " on the way to waypoint 1 of the route from (2.00, 2.00) and the command"
                  " 'other' both"
                  " require Module, Module");
    }
}

TEST_F(SetlistHookTest, ARecoveryIsCheckedAgainstConcurrentStepsToo) {
    auto recover = probe("recover", 1, {&intake_});
    auto hold = probe("hold", -1, {&intake_});
    auto path = route();
    path.to(6, 2).run_on_failure(recover.handle());
    auto list = tempo::Setlist::named("recovery conflict");
    list.deadline(path, step(hold));
    try {
        Access::freeze(list);
        FAIL() << "expected a requirement conflict";
    } catch (const std::invalid_argument& error) {
        EXPECT_NE(std::string(error.what()).find("run_on_failure command 'recover' on the"
                                                 " way to waypoint 1"),
                  std::string::npos) << error.what();
    }
}

TEST_F(SetlistHookTest, AHookThatRequiresTheDrivetrainFailsTheFreezeAndSchedule) {
    auto scoot = probe("scoot", 1, {Access::drive_requirement_token()});
    auto path = route();
    path.to(6, 2).run_before(scoot.handle());
    auto list = tempo::Setlist::named("drive hook");
    list.drive(path);
    try {
        Access::freeze(list);
        FAIL() << "expected the drive hook to fail the freeze";
    } catch (const std::invalid_argument& error) {
        EXPECT_EQ(std::string(error.what()),
                  "[Tempo] run_before command 'scoot' on the way to waypoint 1 of the route"
                  " from (2.00, 2.00)"
                  " requires the drivetrain, which its route already drives");
    }

    int schedules = 0;
    tempo::detail::install_direct_scheduler({
        [&](std::shared_ptr<const void>, tempo::detail::RunnableKind,
            tempo::detail::OccurrenceResetPolicy) { ++schedules; },
        [](const void*) {},
        [](const void*) { return false; }});
    auto direct = route();
    direct.to(6, 2).run_after(scoot.handle());
    EXPECT_THROW(direct.schedule(), std::invalid_argument);
    EXPECT_EQ(schedules, 0);
    tempo::detail::reset_direct_scheduler_for_testing();
}

// a route whose run hook needs the intake, followed by a step that needs it
// too. The auto requires the intake for both, so a hook scheduled on its own
// would take the intake from the auto and cancel it.
TEST_F(SetlistHookTest, ARouteHookAndALaterStepOnTheSameSubsystemBothRun) {
    auto spin = probe("spin", -1, {&intake_});
    auto stow = probe("stow", 3, {&intake_});
    auto path = route();
    path.to(5, 2).run(0, 1, spin.handle());
    auto list = tempo::Setlist::named("intake then stow");
    list.drive(path);
    Access::run(list, step(stow));
    ASSERT_NO_THROW(Access::freeze(list));

    auto compiled = h().run_steps(list, 20.0);
    ASSERT_EQ(compiled.steps.size(), 2u);
    EXPECT_EQ(spin.events, (std::vector<std::string>{"initialize", "interrupted"}))
        << "the run hook lasts until its route ends";
    EXPECT_GT(spin.executes, 10);
    EXPECT_EQ(stow.events, (std::vector<std::string>{"initialize", "finished"}));
    EXPECT_GT(stow.started_at, spin.started_at);
}

TEST_F(SetlistHookTest, RunBeforeAndRunAfterBlockTheRoute) {
    auto before = probe("before", 25, {&intake_});
    auto after = probe("after", 25, {});
    auto path = route();
    path.to(4, 2).run_before(before.handle()).run_after(after.handle());
    auto list = tempo::Setlist::named("blocking");
    list.drive(path);
    auto root = h().root(list);
    ASSERT_TRUE(h().run(*root, 0, 20.0));

    EXPECT_EQ(before.events, (std::vector<std::string>{"initialize", "finished"}));
    EXPECT_EQ(after.events, (std::vector<std::string>{"initialize", "finished"}));
    const double before_ends = before.started_at + 25 * Harness::kDt;
    for (const auto& tick : h().ticks) {
        if (tick.t < before_ends - 1e-9) {
            EXPECT_NEAR(tick.pose.x_m, 2.0, 1e-6) << "the robot moved during run_before";
        }
    }
    EXPECT_GE(h().t, after.started_at + 25 * Harness::kDt) << "the route finished before run_after";
}

TEST_F(SetlistHookTest, RunAtFiresOnItsTrigger) {
    auto halfway = probe("halfway", 1, {});
    auto path = route();
    path.to(6, 2).run(tempo::Condition::progress(0.5), halfway.handle());
    auto list = tempo::Setlist::named("progress");
    list.drive(path);
    auto root = h().root(list);
    double x_at_fire = std::nan("");
    ASSERT_TRUE(h().run(*root, 0, 20.0, [&] {
        if (std::isnan(x_at_fire) && !halfway.events.empty()) x_at_fire = h().pose().x_m;
    }));
    EXPECT_EQ(halfway.events, (std::vector<std::string>{"initialize", "finished"}));
    EXPECT_NEAR(x_at_fire, 4.0, 0.3);
}

class RequiredTriggerTest : public SetlistHookTest {
protected:
    struct Outcome {
        /// where the trigger fired, NaN when it never did.
        double x_at_fire;
        /// how long the route ran.
        double seconds;
    };

    Outcome run_to_the_end(bool required) {
        auto late = probe("late", 1, {});
        auto path = route();
        auto& leg = path.to(6, 2).run(tempo::Condition::progress(0.995), late.handle());
        if (required) leg;
        leg.give_up_after(10.0);
        h().place({2, 2, 0});
        auto list = tempo::Setlist::named(required ? "held" : "free");
        list.drive(path);
        auto root = h().root(list);
        const double start = h().t;
        double x_at_fire = std::nan("");
        EXPECT_TRUE(h().run(*root, 0, 20.0, [&] {
            if (std::isnan(x_at_fire) && !late.events.empty()) x_at_fire = h().pose().x_m;
        }));
        return {x_at_fire, h().t - start};
    }
};

// a trigger at 99.5% of a 4 m leg needs the robot within 2 cm, closer than the
// 5 cm arrival tolerance. An arrival within the tolerance reaches the end of
// the path, so the trigger fires on arriving, required or not.
TEST_F(RequiredTriggerTest, AProgressTriggerFiresOnAnArrivalWithinTolerance) {
    for (bool required : {false, true}) {
        const Outcome run = run_to_the_end(required);
        ASSERT_FALSE(std::isnan(run.x_at_fire))
            << "required=" << required << ": the trigger never fired";
        EXPECT_GE(run.x_at_fire, 6 - 0.05 - 1e-6)
            << "required=" << required << ": fired at x = " << run.x_at_fire;
    }
}

// the auto's steps finish while a recovery runs: the auto ends, releasing the
// drivetrain, and a tail holding only the recovery's subsystem carries it on
// without starting it again.
TEST_F(SetlistHookTest, ARecoveryOutlivesItsRouteInATailThatReleasesTheDrivetrain) {
    auto spin = probe("spin", -1, {&intake_});
    auto recover = probe("recover", 50, {&intake_});
    auto path = route();
    path.limits(0.15, 0.5, 1.0);
    path.to(6, 2).run(0, 1, spin.handle()).give_up_after(0.4)
        .run_on_failure(recover.handle());
    auto list = tempo::Setlist::named("recovering");
    list.drive(path);
    auto root = h().root(list);
    ASSERT_TRUE(h().run(*root, 0, 20.0));
    const double auto_ended = h().t;

    EXPECT_EQ(spin.events, (std::vector<std::string>{"initialize", "interrupted"}))
        << "the recovery takes the intake from the run hook";
    EXPECT_EQ(recover.events, (std::vector<std::string>{"initialize"}))
        << "the recovery is still running";
    ASSERT_EQ(h().scheduler.scheduled.size(), 1u);
    ASSERT_EQ(h().scheduler.tails.size(), 1u);
    const auto& tail = *h().scheduler.tails.front();
    EXPECT_EQ(tail.requirements(), (std::vector<const void*>{&intake_}))
        << "the tail holds the recovery's subsystem and not the drivetrain";
    EXPECT_EQ(tail.name(), "recover");

    h().run_scheduled(5.0);
    EXPECT_EQ(recover.events, (std::vector<std::string>{"initialize", "finished"}))
        << "the tail carries the recovery on without starting it again";
    EXPECT_GE(recover.executes, 50);
    EXPECT_GT(h().t, auto_ended) << "the recovery finished after the auto";
}

TEST_F(SetlistHookTest, ARecoveryThatNeverEndsLeavesTheDrivetrainFreeWhenTheStepsFinish) {
    Subsystem leds{"Leds"};
    auto blink = probe("blink", -1, {&leds});
    auto path = route();
    path.limits(0.15, 0.5, 1.0);
    path.to(6, 2).give_up_after(0.4).run_on_failure(blink.handle());
    auto list = tempo::Setlist::named("blinking");
    list.drive(path);
    auto root = h().root(list);
    ASSERT_TRUE(h().run(*root, 0, 20.0)) << "the auto finished with its steps";
    ASSERT_EQ(h().scheduler.tails.size(), 1u);
    const auto& requirements = h().scheduler.tails.front()->requirements();
    EXPECT_EQ(std::find(requirements.begin(), requirements.end(),
                        tempo::detail::drive_requirement_token()), requirements.end());
    EXPECT_EQ(std::find(requirements.begin(), requirements.end(), &h().drive),
              requirements.end());
    const void* tail = h().scheduler.tails.front().get();
    h().run_scheduled(2.0);
    EXPECT_TRUE(h().scheduler.is_scheduled(tail)) << "the recovery still runs";
    EXPECT_EQ(blink.events, (std::vector<std::string>{"initialize"}));
    h().scheduler.cancel(tail);
    EXPECT_EQ(blink.events, (std::vector<std::string>{"initialize", "interrupted"}));
}

// two recoveries still running when the steps finish go on in a tail each,
// holding only that recovery's subsystems and answering for its name, its
// interruption behavior and whether it runs disabled.
TEST_F(SetlistHookTest, EachRecoveryGoesOnInItsOwnTail) {
    auto recover = probe("recover", -1, {&intake_});
    auto blink = probe("blink", -1, {&leds_});
    blink.cancel_incoming = true;
    blink.runs_when_disabled = true;
    auto path = two_recoveries(recover, blink);
    auto list = tempo::Setlist::named("two recoveries");
    list.drive(path);
    auto root = h().root(list);
    ASSERT_TRUE(h().run(*root, 0, 20.0));

    ASSERT_EQ(h().scheduler.tails.size(), 2u);
    const auto& intake_tail = *h().scheduler.tails[0];
    const auto& leds_tail = *h().scheduler.tails[1];
    EXPECT_EQ(intake_tail.name(), "recover");
    EXPECT_EQ(intake_tail.requirements(), (std::vector<const void*>{&intake_}));
    EXPECT_FALSE(intake_tail.cancel_incoming());
    EXPECT_FALSE(intake_tail.runs_when_disabled());
    EXPECT_EQ(leds_tail.name(), "blink");
    EXPECT_EQ(leds_tail.requirements(), (std::vector<const void*>{&leds_}));
    EXPECT_TRUE(leds_tail.cancel_incoming());
    EXPECT_TRUE(leds_tail.runs_when_disabled());
    EXPECT_EQ(recover.events, (std::vector<std::string>{"initialize"}));
    EXPECT_EQ(blink.events, (std::vector<std::string>{"initialize"}));
}

// after the auto, a driver command on the intake ends the intake's recovery and
// leaves the other running; an operator command on the subsystem of a recovery
// that refuses interruption does not start.
TEST_F(SetlistHookTest, ADriverCommandEndsOnlyTheRecoveryOnItsSubsystem) {
    auto recover = probe("recover", -1, {&intake_});
    auto blink = probe("blink", -1, {&leds_});
    blink.cancel_incoming = true;
    auto path = two_recoveries(recover, blink);
    auto list = tempo::Setlist::named("two recoveries");
    list.drive(path);
    auto root = h().root(list);
    ASSERT_TRUE(h().run(*root, 0, 20.0));
    ASSERT_EQ(h().scheduler.tails.size(), 2u);
    const void* leds_tail = h().scheduler.tails[1].get();

    auto driver = probe("driver", -1, {&intake_});
    h().scheduler.port().schedule(driver.handle());
    h().scheduler.loop();
    EXPECT_EQ(recover.events, (std::vector<std::string>{"initialize", "interrupted"}));
    EXPECT_EQ(driver.events, (std::vector<std::string>{"initialize"}));
    EXPECT_EQ(blink.events, (std::vector<std::string>{"initialize"}));
    EXPECT_TRUE(h().scheduler.is_scheduled(leds_tail));

    auto operator_command = probe("operator", -1, {&leds_});
    h().scheduler.port().schedule(operator_command.handle());
    h().scheduler.loop();
    EXPECT_EQ(h().scheduler.refused, (std::vector<const void*>{operator_command.handle()}));
    EXPECT_TRUE(operator_command.events.empty());
    EXPECT_EQ(blink.events, (std::vector<std::string>{"initialize"}));
}

TEST_F(SetlistHookTest, AnAutoInsideALargerCommandRunsItsRecoveriesToTheEnd) {
    auto recover = probe("recover", 50, {&intake_});
    auto path = route();
    path.limits(0.15, 0.5, 1.0);
    path.to(6, 2).give_up_after(0.4).run_on_failure(recover.handle());
    auto list = tempo::Setlist::named("inside");
    list.drive(path);
    auto root = h().root(list);
    ASSERT_TRUE(h().run(*root, 0, 20.0, {}, false));
    EXPECT_TRUE(h().scheduler.scheduled.empty()) << "nothing was handed to the scheduler";
    EXPECT_EQ(recover.events, (std::vector<std::string>{"initialize", "finished"}));
    EXPECT_GE(h().t, recover.started_at + 50 * Harness::kDt)
        << "the auto finished before its recovery";
}

TEST_F(SetlistHookTest, AStandaloneRouteHandsItsRecoveryToATail) {
    auto recover = probe("recover", 50, {&intake_});
    auto path = route();
    path.limits(0.15, 0.5, 1.0);
    path.to(6, 2).give_up_after(0.4).run_on_failure(recover.handle());
    auto command = standalone(path);
    ASSERT_TRUE(h().run(*command, 0, 20.0));
    EXPECT_EQ(recover.events, (std::vector<std::string>{"initialize"}));
    ASSERT_EQ(h().scheduler.tails.size(), 1u);
    EXPECT_EQ(h().scheduler.tails.front()->requirements(), (std::vector<const void*>{&intake_}));
    h().run_scheduled(5.0);
    EXPECT_EQ(recover.events, (std::vector<std::string>{"initialize", "finished"}));
}

// the pose getter has no pose from `lost_from` to `lost_until` after a
// standalone route's first loop: match_time(2) fires 2 s after that loop, with
// the pose missing at the start or lost in the middle, and every loop without
// a pose slows the command toward a stop.
TEST_F(SetlistHookTest, AStandaloneRouteCountsMatchTimeThroughAPoseLoss) {
    for (const auto& [lost_from, lost_until] : {std::pair{0.0, 3.0}, std::pair{1.0, 5.0}}) {
        SCOPED_TRACE(lost_from);
        auto moment = probe("moment", 1, {});
        auto path = route();
        path.to(8, 2).run(tempo::Condition::match_time(2.0), moment.handle());
        auto command = standalone(path);
        const double start = h().t;
        const double from = lost_from;
        const double until = lost_until;
        h().pose_lost = [start, from, until](double now) {
            return now - start >= from - 1e-9 && now - start < until - 1e-9;
        };
        h().ticks.clear();
        ASSERT_TRUE(h().run(*command, 0, 20.0));
        ASSERT_FALSE(std::isnan(moment.started_at)) << "the match_time moment never fired";
        EXPECT_NEAR(moment.started_at - start, 2.0, Harness::kDt + 1e-9);
        double last_speed = 0.0;
        double last_turn = 0.0;
        for (const auto& tick : h().ticks) {
            const double speed = std::hypot(tick.speeds.vx_mps, tick.speeds.vy_mps);
            const double turn = std::abs(tick.speeds.omega_rad_ps);
            if (h().pose_lost(tick.t)) {
                EXPECT_LE(speed, last_speed + 1e-12) << "sped up without a pose at " << tick.t - start;
                EXPECT_LE(turn, last_turn + 1e-12) << "sped up without a pose at " << tick.t - start;
            }
            last_speed = speed;
            last_turn = turn;
        }
        h().pose_lost = [](double) { return false; };
    }
}

TEST_F(SetlistHookTest, AStandaloneRouteInsideALargerCommandWaitsForItsRecovery) {
    auto recover = probe("recover", 50, {&intake_});
    auto path = route();
    path.limits(0.15, 0.5, 1.0);
    path.to(6, 2).give_up_after(0.4).run_on_failure(recover.handle());
    auto command = standalone(path);
    ASSERT_TRUE(h().run(*command, 0, 20.0, {}, false));
    EXPECT_TRUE(h().scheduler.scheduled.empty());
    EXPECT_EQ(recover.events, (std::vector<std::string>{"initialize", "finished"}));
    EXPECT_GE(h().t, recover.started_at + 50 * Harness::kDt);
}

TEST_F(SetlistHookTest, ARecoveryKeepsRunningIntoTheNextRouteUntilAHookNeedsItsSubsystem) {
    auto recover = probe("recover", -1, {&intake_});
    auto grab = probe("grab", -1, {&intake_});
    auto stuck = route();
    stuck.limits(0.15, 0.5, 1.0);
    stuck.to(3, 2).give_up_after(0.4).run_on_failure(recover.handle());
    auto next = tempo::Composer::start_at(3, 2, 0);
    next.to(3, 4);
    next.to(3, 6).run(0, 1, grab.handle());
    auto list = tempo::Setlist::named("recovery then grab");
    list.drive(stuck).drive(next);

    auto compiled = h().run_steps(list, 20.0);
    EXPECT_EQ(recover.events, (std::vector<std::string>{"initialize", "interrupted"}))
        << "the second route's hook takes the intake";
    ASSERT_LT(h().route_start(1), h().ticks.size());
    EXPECT_GT(grab.started_at, h().ticks[h().route_start(1)].t)
        << "the recovery ran on into the second route";
    EXPECT_EQ(grab.events, (std::vector<std::string>{"initialize", "interrupted"}));
    EXPECT_TRUE(compiled.run->idle());
}

TEST_F(SetlistHookTest, InterruptingTheAutoEndsItsHooksAndRecoveries) {
    auto spin = probe("spin", -1, {&intake_});
    auto recover = probe("recover", -1, {&arm_});
    auto path = route();
    path.limits(0.15, 0.5, 1.0);
    path.to(3, 2).give_up_after(0.3).run_on_failure(recover.handle());
    path.to(3, 4).run(0, 1, spin.handle());
    auto list = tempo::Setlist::named("interrupted");
    list.drive(path);
    auto root = h().root(list);
    EXPECT_FALSE(h().run(*root, 0, 1.5));
    EXPECT_EQ(recover.events, (std::vector<std::string>{"initialize", "interrupted"}));
    EXPECT_EQ(spin.events, (std::vector<std::string>{"initialize", "interrupted"}));
    EXPECT_TRUE(h().scheduler.scheduled.empty()) << "an interrupted auto hands nothing on";
}

TEST_F(SetlistHookTest, ARecoveryUsedAgainAsAStepIsTakenOverNotRunTwice) {
    auto recover = probe("recover", 30, {});
    auto stuck = route();
    stuck.limits(0.15, 0.5, 1.0);
    stuck.to(3, 2).give_up_after(0.3).run_on_failure(recover.handle());
    auto list = tempo::Setlist::named("recover then again");
    list.drive(stuck);
    Access::run(list, step(recover));
    auto compiled = h().run_steps(list, 20.0);
    EXPECT_EQ(recover.events,
              (std::vector<std::string>{"initialize", "interrupted", "initialize", "finished"}));
    EXPECT_TRUE(compiled.run->idle());
}

TEST_F(SetlistHookTest, ARecoveryUsedAgainAsAHookIsTakenOverNotRunTwice) {
    auto recover = probe("recover", -1, {});
    auto stuck = route();
    stuck.limits(0.15, 0.5, 1.0);
    stuck.to(3, 2).give_up_after(0.3).run_on_failure(recover.handle());
    auto next = tempo::Composer::start_at(3, 2, 0);
    next.to(3, 4).run(0, 1, recover.handle());
    auto list = tempo::Setlist::named("recover then hook");
    list.drive(stuck).drive(next);
    h().run_steps(list, 20.0);
    EXPECT_EQ(recover.events, (std::vector<std::string>{"initialize", "interrupted",
                                                        "initialize", "interrupted"}));
}

TEST_F(SetlistHookTest, ARecoveryThatRefusesInterruptionRefusesALaterStep) {
    auto hold = probe("hold", -1, {&intake_});
    hold.cancel_incoming = true;
    auto stow = probe("stow", 1, {&intake_});
    auto stuck = route();
    stuck.limits(0.15, 0.5, 1.0);
    stuck.to(3, 2).give_up_after(0.3).run_on_failure(hold.handle());
    auto list = tempo::Setlist::named("held");
    list.drive(stuck);
    Access::run(list, step(stow));
    const std::string console = capture_stderr([&] { h().run_steps(list, 20.0); });
    EXPECT_TRUE(stow.events.empty()) << "the refused step ran";
    EXPECT_EQ(hold.events, (std::vector<std::string>{"initialize"}));
    EXPECT_NE(console.find("[Tempo] command 'stow' did not start: 'hold' is running and"
                           " cannot be interrupted"),
              std::string::npos) << console;
}

TEST_F(SetlistHookTest, AHookThatRefusesInterruptionRefusesALaterHook) {
    auto hold = probe("hold", -1, {&intake_});
    hold.cancel_incoming = true;
    auto grab = probe("grab", -1, {&intake_});
    auto path = route();
    path.to(4, 2).run(0.0, hold.handle());
    path.to(4, 4).run(0.0, grab.handle());
    auto list = tempo::Setlist::named("hooks");
    list.drive(path);
    auto root = h().root(list);
    const std::string console = capture_stderr([&] { EXPECT_TRUE(h().run(*root, 0, 20.0)); });
    EXPECT_TRUE(grab.events.empty()) << "the refused hook ran";
    EXPECT_EQ(hold.events, (std::vector<std::string>{"initialize", "interrupted"}));
    EXPECT_NE(console.find("[Tempo] command 'grab' did not start: 'hold' is running and"
                           " cannot be interrupted"),
              std::string::npos) << console;
}

// a command built by hand cannot see its hooks when it is built, so it holds
// the drivetrain alone and schedules its hooks on their own; one that needs
// the drivetrain is skipped.
TEST_F(SetlistHookTest, AHandBuiltRouteCommandSchedulesItsHooks) {
    auto spin = probe("spin", -1, {&intake_});
    auto scoot = probe("scoot", 1, {&h().drive});
    auto path = route();
    path.to(4, 2).run_before(scoot.handle()).run(0, 1, spin.handle());
    auto command = hand_built(path);
    const std::string console = capture_stderr([&] { EXPECT_TRUE(h().run(*command, 0, 20.0)); });
    EXPECT_NE(std::find(h().scheduler.scheduled.begin(), h().scheduler.scheduled.end(),
                        spin.handle()),
              h().scheduler.scheduled.end()) << "the hook was not scheduled";
    EXPECT_EQ(spin.events, (std::vector<std::string>{"initialize", "interrupted"}))
        << "a scheduled hook ends with its route";
    EXPECT_TRUE(scoot.events.empty());
    EXPECT_NE(console.find("[Tempo] hook command 'scoot' requires Drive, which its route"
                           " command holds; skipped"),
              std::string::npos) << console;
}

// a hand-built route command in an auto: a hook on a subsystem the auto holds
// would interrupt the auto, so it is skipped with a line naming the holder.
TEST_F(SetlistHookTest, AHandBuiltHookOnASubsystemAnotherCommandHoldsIsSkipped) {
    auto holder = probe("Left two piece", -1, {&intake_});
    h().scheduler.hold(holder);
    auto spin = probe("spin", -1, {&intake_});
    auto path = route();
    path.to(4, 2).run(0, 1, spin.handle());
    auto command = hand_built(path);
    const std::string console = capture_stderr([&] { EXPECT_TRUE(h().run(*command, 0, 20.0)); });
    EXPECT_TRUE(spin.events.empty()) << "the hook ran";
    EXPECT_EQ(std::find(h().scheduler.scheduled.begin(), h().scheduler.scheduled.end(),
                        spin.handle()),
              h().scheduler.scheduled.end());
    EXPECT_TRUE(h().scheduler.is_scheduled(holder.handle())) << "the holder was interrupted";
    EXPECT_NE(console.find("[Tempo] hook command 'spin' requires Intake, which"
                           " 'Left two piece' holds; skipped"),
              std::string::npos) << console;
}

TEST_F(SetlistHookTest, AHandBuiltHookMayDisplaceADefaultCommand) {
    auto idle = probe("idle", -1, {&intake_});
    h().scheduler.start_default(idle);
    auto spin = probe("spin", -1, {&intake_});
    auto path = route();
    path.to(4, 2).run(0, 1, spin.handle());
    auto command = hand_built(path);
    EXPECT_TRUE(h().run(*command, 0, 20.0));
    EXPECT_EQ(idle.events, (std::vector<std::string>{"initialize", "interrupted"}));
    EXPECT_EQ(spin.events, (std::vector<std::string>{"initialize", "interrupted"}));
}

// a leg that ends on the same loop its trigger fires ends the route on that
// loop. The hooks fired on it still start and end with the route: a one-shot
// hook's action runs, and a long hook is initialized and then interrupted.
TEST_F(SetlistHookTest, AHookFiredOnAHandBuiltRoutesLastLoopStartsAndEndsWithIt) {
    auto spin = probe("spin", -1, {&intake_});
    auto once = probe("once", 0, {});
    bool ran = false;
    once.on_initialize = [&ran] { ran = true; };
    auto path = route();
    path.to(5, 2)
        .run(tempo::Condition::when([this] { return h().ticks.size() >= 3; }), spin.handle())
        .run(tempo::Condition::when([this] { return h().ticks.size() >= 3; }), once.handle())
        .end_when([this] { return h().ticks.size() >= 3; });
    auto command = hand_built(path);
    EXPECT_TRUE(h().run(*command, 0, 20.0));
    // the leg ends on the trigger's loop; the route then slows the robot, three loops
    // into its start, to rest within its acceleration limit before it ends
    EXPECT_GE(h().ticks.size(), 4u) << "the route did not end on the trigger's loop";
    EXPECT_LE(h().ticks.size(), 6u) << "the route did not end on the trigger's loop";
    EXPECT_TRUE(ran) << "the one-shot hook's action never ran";
    EXPECT_EQ(spin.events, (std::vector<std::string>{"initialize", "interrupted"}));
    EXPECT_TRUE(h().scheduler.idle()) << "a hook outlived its route";
}

// a race that ends a hand-built route on the loop its hook fires: the hook
// starts and ends with the route, and nothing is left scheduled.
TEST_F(SetlistHookTest, ARaceEndingAHandBuiltRouteOnItsHooksLoopLeavesNothingScheduled) {
    auto spin = probe("spin", -1, {&intake_});
    auto path = route();
    path.to(5, 2).run(
        tempo::Condition::when([this] { return h().ticks.size() >= 3; }), spin.handle());
    std::shared_ptr<tempo::detail::RouteStep> command = hand_built(path);
    setlist_test::GroupStep race(
        setlist_test::GroupStep::Ends::Any,
        {command, std::make_shared<UntilStep>([this] { return h().ticks.size() >= 3; })});
    EXPECT_TRUE(h().run(race, 0, 20.0));
    EXPECT_EQ(h().ticks.size(), 4u) << "the race did not end on the hook's loop";
    EXPECT_EQ(spin.events, (std::vector<std::string>{"initialize", "interrupted"}));
    EXPECT_TRUE(h().scheduler.idle()) << "a hook outlived its route";
}

// a hand-built route's recovery takes over from its own run hook.
TEST_F(SetlistHookTest, AHandBuiltRoutesRecoveryTakesOverFromItsHook) {
    auto spin = probe("spin", -1, {&intake_});
    auto recover = probe("recover", 20, {&intake_});
    auto path = route();
    path.limits(0.15, 0.5, 1.0);
    path.to(6, 2).run(0, 1, spin.handle()).give_up_after(0.4).run_on_failure(recover.handle());
    auto command = hand_built(path);
    const std::string console = capture_stderr([&] { EXPECT_TRUE(h().run(*command, 0, 20.0)); });
    h().run_scheduled(2.0);
    EXPECT_EQ(spin.events, (std::vector<std::string>{"initialize", "interrupted"}));
    EXPECT_EQ(recover.events, (std::vector<std::string>{"initialize", "finished"}));
    EXPECT_EQ(console.find("skipped"), std::string::npos) << console;
}

// a hand-built route's run_before takes over from an earlier leg's run hook,
// and the route waits for it.
TEST_F(SetlistHookTest, AHandBuiltRoutesBlockingHookTakesOverFromItsRunHook) {
    auto spin = probe("spin", -1, {&intake_});
    auto stow = probe("stow", 25, {&intake_});
    auto path = route();
    path.to(4, 2).run(0, 1, spin.handle());
    path.to(4, 4).run_before(stow.handle());
    auto command = hand_built(path);
    std::optional<Pose2d> at_stow_start;
    bool stow_ended = false;
    bool moved_during_stow = false;
    const std::string console = capture_stderr([&] {
        EXPECT_TRUE(h().run(*command, 0, 20.0, [&] {
            if (!stow.events.empty() && !at_stow_start) at_stow_start = h().pose();
            if (!at_stow_start || stow_ended) return;
            if (stow.events.size() > 1) {
                stow_ended = true;
            } else if (std::hypot(h().pose().x_m - at_stow_start->x_m,
                                  h().pose().y_m - at_stow_start->y_m) > 0.02) {
                moved_during_stow = true;
            }
        }));
    });
    EXPECT_EQ(spin.events, (std::vector<std::string>{"initialize", "interrupted"}));
    EXPECT_EQ(stow.events, (std::vector<std::string>{"initialize", "finished"}));
    EXPECT_FALSE(moved_during_stow) << "the route drove on while its run_before ran";
    EXPECT_EQ(console.find("skipped"), std::string::npos) << console;
}

// the same command as a run and then a run_after runs once, and the route
// waits on it.
TEST_F(SetlistHookTest, AHandBuiltRoutesRunAfterWaitsOnTheSameRunningHook) {
    auto hold = probe("hold", 100, {&intake_});
    auto path = route();
    path.to(3, 2).run(0.0, hold.handle()).run_after(hold.handle());
    auto command = hand_built(path);
    const double start = h().t;
    const std::string console = capture_stderr([&] { EXPECT_TRUE(h().run(*command, 0, 20.0)); });
    EXPECT_EQ(hold.events, (std::vector<std::string>{"initialize", "finished"}));
    EXPECT_GE(h().t, start + 100 * Harness::kDt) << "the route ended before the hook it waited on";
    EXPECT_EQ(console.find("skipped"), std::string::npos) << console;
}

// a hand-built route's hook takes over from a recovery an earlier hand-built
// route left running.
TEST_F(SetlistHookTest, AHandBuiltHookTakesOverFromAnEarlierHandBuiltRoutesRecovery) {
    auto recover = probe("recover", -1, {&intake_});
    auto spin = probe("spin", -1, {&intake_});
    auto stuck = route();
    stuck.limits(0.15, 0.5, 1.0);
    stuck.to(6, 2).give_up_after(0.4).run_on_failure(recover.handle());
    auto next = route();
    next.to(4, 2).run(0, 1, spin.handle());
    auto first = hand_built(stuck);
    auto second = hand_built(next);
    const std::string console = capture_stderr([&] {
        EXPECT_TRUE(h().run(*first, 0, 20.0));
        EXPECT_EQ(recover.events, (std::vector<std::string>{"initialize"}));
        EXPECT_TRUE(h().run(*second, 1, 20.0));
    });
    EXPECT_EQ(recover.events, (std::vector<std::string>{"initialize", "interrupted"}));
    EXPECT_EQ(spin.events, (std::vector<std::string>{"initialize", "interrupted"}));
    EXPECT_EQ(console.find("skipped"), std::string::npos) << console;
}

// a hook a hand-built route scheduled gives way to later route hooks only while
// that schedule runs. Once it has ended and an operator runs the same command, a
// later hand-built route's hook does not take its subsystem.
TEST_F(SetlistHookTest, AHookRunAgainByAnOperatorIsHeldLikeAnyOtherCommand) {
    auto spin = probe("spin", 5, {&intake_});
    auto grab = probe("grab", -1, {&intake_});
    auto first = route();
    first.to(4, 2).run(0, 1, spin.handle());
    auto second = route();
    second.to(4, 2).run(0, 1, grab.handle());
    auto one = hand_built(first);
    auto two = hand_built(second);
    const std::string console = capture_stderr([&] {
        EXPECT_TRUE(h().run(*one, 0, 20.0));
        ASSERT_EQ(spin.events, (std::vector<std::string>{"initialize", "finished"}));
        spin.finish_after = -1;
        h().scheduler.hold(spin);
        EXPECT_TRUE(h().run(*two, 1, 20.0));
    });
    EXPECT_TRUE(grab.events.empty()) << "the hook took the operator's subsystem";
    EXPECT_EQ(spin.events, (std::vector<std::string>{"initialize", "finished", "initialize"}));
    EXPECT_NE(console.find("[Tempo] hook command 'grab' requires Intake, which 'spin' holds;"
                           " skipped"),
              std::string::npos) << console;
}

// a command an operator binding started before the route uses it as a
// run_before is running already: the route waits on it rather than skipping it.
TEST_F(SetlistHookTest, AHandBuiltRouteWaitsOnARunBeforeAnOperatorAlreadyStarted) {
    auto stow = probe("stow", 25, {&intake_});
    h().scheduler.hold(stow);
    auto path = route();
    path.to(4, 2).run_before(stow.handle());
    auto command = hand_built(path);
    const double start = h().t;
    bool moved_during_stow = false;
    const std::string console = capture_stderr([&] {
        EXPECT_TRUE(h().run(*command, 0, 20.0, [&] {
            if (stow.events.size() == 1 &&
                std::hypot(h().pose().x_m - 2.0, h().pose().y_m - 2.0) > 0.02) {
                moved_during_stow = true;
            }
        }));
    });
    EXPECT_EQ(stow.events, (std::vector<std::string>{"initialize", "finished"}));
    EXPECT_FALSE(moved_during_stow) << "the route drove on while its run_before ran";
    EXPECT_GE(h().t, start + 24 * Harness::kDt) << "the route ended before the run_before";
    EXPECT_EQ(console.find("skipped"), std::string::npos) << console;
}

// two hooks fired on one loop on the same subsystem, the first refusing
// interruption: the scheduler starts the first and refuses the second, so only
// the first counts as the route's, and the second, run later by an operator, is
// held like any other command.
TEST_F(SetlistHookTest, AHookTheSchedulerRefusedIsNeverTheRoutes) {
    auto hold = probe("hold", -1, {&intake_});
    hold.cancel_incoming = true;
    auto spin = probe("spin", -1, {&intake_});
    auto grab = probe("grab", -1, {&intake_});
    auto first = route();
    first.to(4, 2)
        .run(tempo::Condition::when([this] { return h().ticks.size() >= 3; }), hold.handle())
        .run(tempo::Condition::when([this] { return h().ticks.size() >= 3; }), spin.handle());
    auto second = route();
    second.to(4, 2).run(0, 1, grab.handle());
    auto one = hand_built(first);
    auto two = hand_built(second);
    bool hold_counted = false;
    bool spin_counted = false;
    const std::string console = capture_stderr([&] {
        EXPECT_TRUE(h().run(*one, 0, 20.0, [&] {
            hold_counted = hold_counted || h().scheduler.by_route(hold.handle());
            spin_counted = spin_counted || h().scheduler.by_route(spin.handle());
        }));
        h().scheduler.hold(spin);
        EXPECT_FALSE(h().scheduler.by_route(spin.handle()));
        EXPECT_TRUE(h().run(*two, 1, 20.0));
    });
    EXPECT_NE(std::find(h().scheduler.refused.begin(), h().scheduler.refused.end(),
                        spin.handle()),
              h().scheduler.refused.end());
    EXPECT_TRUE(hold_counted) << "the started hook never counted as the route's";
    EXPECT_FALSE(spin_counted) << "the refused hook counted as the route's";
    EXPECT_EQ(hold.events, (std::vector<std::string>{"initialize", "interrupted"}));
    EXPECT_EQ(spin.events, (std::vector<std::string>{"initialize"}));
    EXPECT_TRUE(grab.events.empty()) << "the hook took the operator's subsystem";
    EXPECT_NE(console.find("[Tempo] hook command 'grab' requires Intake, which 'spin' holds;"
                           " skipped"),
              std::string::npos) << console;
}

// two hand-built routes run side by side: a hook the first schedules on a loop
// still counts as a route's although the second route ticks after it on that
// loop, so the second route's hook takes over from it.
TEST_F(SetlistHookTest, AParallelHandBuiltRoutesHookCountsAsARoutes) {
    auto spin = probe("spin", -1, {&intake_});
    auto grab = probe("grab", -1, {&intake_});
    auto first = route();
    first.to(4, 2).run(0, 1, spin.handle());
    auto second = route();
    second.to(4, 2).run(tempo::Condition::when([this] { return h().ticks.size() >= 5; }),
                           grab.handle());
    std::shared_ptr<tempo::detail::RouteStep> one = hand_built(first);
    // the second route drives a drivetrain of its own, which never moves.
    auto definition = tempo::detail::ComposerAccess::freeze(second);
    tempo::detail::HookPolicy hooks;
    hooks.inline_hooks = false;
    hooks.held = {&other_drive_};
    hooks.scheduler = h().scheduler.port();
    tempo::detail::RouteIo io = h().io();
    io.pose = [] { return Pose2d{2, 2, 0}; };
    io.reset_pose = [](const Pose2d&) {};
    io.output = [](const tempo::detail::RobotSpeeds&) {};
    std::shared_ptr<tempo::detail::RouteStep> two =
        std::make_shared<tempo::detail::RouteCommandCore>(
            [definition] {
                return tempo::detail::ComposerAccess::new_runtime(
                    definition, tempo::detail::OccurrenceResetPolicy::Authored);
            },
            io, h().ops(), hooks);
    setlist_test::GroupStep beside(setlist_test::GroupStep::Ends::First, {one, two});
    const std::string console = capture_stderr([&] { EXPECT_TRUE(h().run(beside, 0, 20.0)); });
    EXPECT_EQ(spin.events, (std::vector<std::string>{"initialize", "interrupted"}));
    EXPECT_EQ(grab.events, (std::vector<std::string>{"initialize", "interrupted"}));
    EXPECT_EQ(console.find("skipped"), std::string::npos) << console;
}

// a route Tempo built runs its hooks inline and checks them against the
// drivetrain alone, named by its subsystem.
TEST_F(SetlistHookTest, ATempoBuiltRouteSkipsAHookOnTheDrivetrain) {
    auto scoot = probe("scoot", 1, {Access::drive_requirement_token()});
    auto path = route();
    path.to(4, 2).run(0, 1, scoot.handle());
    auto command = standalone(path);
    const std::string console = capture_stderr([&] { EXPECT_TRUE(h().run(*command, 0, 20.0)); });
    EXPECT_TRUE(scoot.events.empty());
    EXPECT_TRUE(h().scheduler.scheduled.empty()) << "an inline hook never reaches the scheduler";
    EXPECT_NE(console.find("[Tempo] hook command 'scoot' requires Drive, which its route"
                           " command holds; skipped"),
              std::string::npos) << console;
}

class SetlistAutoClockTest : public SetlistHookTest {
protected:
    static tempo::Composer first() {
        return tempo::Composer::start_at(2, 2, 0).reset_odometry(true).to(Translation2d{4, 2});
    }

    /// how long the first route takes, measured on its own.
    double first_route_seconds() {
        auto route = first();
        auto alone = tempo::Setlist::named("measure");
        alone.drive(route);
        auto compiled = h().compile(alone);
        const double start = h().t;
        compiled.run->mark_start(start);
        EXPECT_TRUE(h().run_step(compiled, 0, 20.0));
        const double seconds = h().t - start;
        h().ticks.clear();
        return seconds;
    }

    static tempo::Composer second(FakeCommand& passed, FakeCommand& ahead, double ahead_s) {
        auto route = tempo::Composer::start_at(4, 2, 0);
        route.to(10, 2)
            .run(tempo::Condition::match_time(0.5), passed.handle())
            .run(tempo::Condition::match_time(ahead_s), ahead.handle());
        return route;
    }

    void expect_moments_on_the_auto_clock(tempo::Setlist& list, const FakeCommand& passed,
                                          const FakeCommand& ahead, double first_s) {
        const double auto_start = h().t;
        auto compiled = h().run_steps(list, 20.0);
        EXPECT_EQ(compiled.run->start_s(), auto_start);
        ASSERT_LT(h().route_start(1), h().ticks.size());
        const double second_start = h().ticks[h().route_start(1)].t;
        // 0.5 s into the auto had passed before the second route began: it
        // fires on the route's first tick instead of half a second into it.
        ASSERT_FALSE(std::isnan(passed.started_at)) << "the passed moment never fired";
        EXPECT_LE(passed.started_at - second_start, Harness::kDt + 1e-9);
        // a second after the first route's length is a second into the auto's
        // second route.
        ASSERT_FALSE(std::isnan(ahead.started_at)) << "the moment ahead never fired";
        const double elapsed = ahead.started_at - auto_start;
        EXPECT_GE(elapsed, first_s + 1.0 - 1e-9);
        EXPECT_LE(elapsed, first_s + 1.0 + 3 * Harness::kDt);
    }
};

TEST_F(SetlistAutoClockTest, MatchTimeOnASecondRouteCountsFromTheAutoStart) {
    const double first_s = first_route_seconds();
    auto passed = probe("passed", 1, {});
    auto ahead = probe("ahead", 1, {});
    auto route_one = first();
    auto route_two = second(passed, ahead, first_s + 1.0);
    auto list = tempo::Setlist::named("two routes");
    list.drive(route_one).drive(route_two);
    expect_moments_on_the_auto_clock(list, passed, ahead, first_s);
}

TEST_F(SetlistAutoClockTest, MatchTimeInsideANestedSetlistCountsFromTheOuterAutoStart) {
    const double first_s = first_route_seconds();
    auto passed = probe("passed", 1, {});
    auto ahead = probe("ahead", 1, {});
    auto route_one = first();
    auto route_two = second(passed, ahead, first_s + 1.0);
    auto nested = tempo::Setlist::named("nested");
    nested.drive(route_two);
    auto list = tempo::Setlist::named("outer");
    list.drive(route_one).then(nested);
    expect_moments_on_the_auto_clock(list, passed, ahead, first_s);
}

TEST_F(SetlistAutoClockTest, ARouteRunOnItsOwnCountsFromItsOwnStart) {
    auto half = probe("half", 1, {});
    auto path = tempo::Composer::start_at(2, 2, 0).reset_odometry(true);
    path.to(8, 2).run(tempo::Condition::match_time(0.5), half.handle());
    auto command = standalone(path);
    const double start = h().t;
    ASSERT_TRUE(h().run(*command, 0, 20.0));
    ASSERT_FALSE(std::isnan(half.started_at));
    EXPECT_NEAR(half.started_at - start, 0.5, Harness::kDt + 1e-9);
}

TEST_F(SetlistAutoClockTest, TheRootStartsTheAutoClockOnItsFirstLoop) {
    auto half = probe("half", 1, {});
    auto path = tempo::Composer::start_at(2, 2, 0).reset_odometry(true);
    path.to(8, 2).run(tempo::Condition::match_time(0.5), half.handle());
    auto list = tempo::Setlist::named("rooted");
    list.drive(path);
    auto root = h().root(list);
    // the root compiles its first run as it is made.
    const std::shared_ptr<tempo::detail::AutoRun> run = h().latest_root.run;
    const double start = h().t;
    ASSERT_TRUE(h().run(*root, 0, 20.0));
    EXPECT_EQ(run->start_s(), start);
    ASSERT_FALSE(std::isnan(half.started_at));
    EXPECT_NEAR(half.started_at - start, 0.5, Harness::kDt + 1e-9);
}

TEST_F(SetlistAutoClockTest, AMomentThatPassedBeforeTheRouteStartedFiresOnItsFirstTick) {
    auto late = probe("late", 1, {});
    auto path = tempo::Composer::start_at(2, 2, 0).reset_odometry(true);
    path.to(8, 2).run(tempo::Condition::match_time(1.0), late.handle());
    auto list = tempo::Setlist::named("started early");
    list.drive(path);
    auto compiled = h().compile(list);
    // the auto has already run two seconds of earlier steps.
    compiled.run->mark_start(h().t - 2.0);
    const double route_start = h().t;
    ASSERT_TRUE(h().run_step(compiled, 0, 20.0));
    EXPECT_NEAR(late.started_at, route_start, 1e-9)
        << "a moment already passed fires on the first tick";
}

}  // namespace
