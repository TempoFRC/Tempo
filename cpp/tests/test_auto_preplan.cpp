// a Tempo chooser lists the registered autos with no default and no "None"
// option, and the auto picked on it while disabled is pre-planned on the loop
// that runs autos: `Tempo::update()` warms the root `start()` runs, the
// scheduler's loop the root `schedule()` schedules. The pick stays pinned, a
// new pick re-plans, and enabling unpins it without dropping what it warmed.
// The chooser is the stand-in over the registry's chooser port that
// test_auto_registry.cpp builds, and the scheduler a stand-in port; the WPILib
// adapter fills both with the season's SendableChooser and CommandScheduler.
// Mirrors Java TempoAutosChooserTest.

#include "internal/AllianceSource.h"
#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "fake_chooser.h"
#include "internal/AutoRegistry.h"
#include "internal/ComposerAccess.h"
#include "internal/DirectRuns.h"
#include "internal/DirectScheduler.h"
#include "internal/FreezeAhead.h"
#include "setlist_harness.h"
#include "test_time.h"
#include "tempo/TempoAutos.h"

namespace {

using auto_registry_test::FakeChooser;
using setlist_test::Harness;
using tempo::TempoAutos;
using tempo::detail::AutoRegistry;
using tempo::detail::RootRunCore;
using tempo::detail::SetlistAccess;
using tempo::detail::WarmSelection;

/// whether `route` has frozen, a step ahead of a pick's freeze included.
bool frozen(const tempo::Composer& route) { return tempo::detail::ComposerAccess::frozen(route); }

/// the frozen route a Setlist's last step drives.
std::shared_ptr<const void> right_definition(
        const std::shared_ptr<const tempo::detail::SetlistAccess::Definition>& definition) {
    const auto& steps = SetlistAccess::children(*SetlistAccess::root(*definition));
    return SetlistAccess::composer(*steps.back());
}

/// an auto robot code wrote itself, such as one around another library's
/// command.
class CustomAuto final : public tempo::Auto {
public:
    void schedule() override { ++scheduled; }
    void start() override { ++started; }
    bool is_finished() const override { return false; }
    void cancel() override {}
    void warmup() override { ++warmed; }
    int scheduled = 0;
    int started = 0;
    int warmed = 0;
};

class AutoPrePlanTest : public ::testing::Test {
protected:
    void SetUp() override {
        tempo::detail::RobotConfig config;
        config.robot_radius_m = 0.2;
        tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(setlist_test::kPack));
        tempo::Tempo::configure(config);
        tempo::detail::alliance_source_for_testing([] { return tempo::Alliance::Blue; });
        harness_ = std::make_unique<Harness>();
        tempo::detail::reset_command_ops_for_testing();
        const tempo::detail::RouteIo io = harness_->io();
        drive_with(io);
        tempo::detail::set_drive_clock_for_testing(io.clock);
        AutoRegistry::set_disabled_for_testing([this] { return disabled_; });
        // the helpers answer idle, as a robot's do between builds: these loops
        // come back to back, faster than a helper drains the cleanup each run
        // hands it.
        AutoRegistry::set_helpers_idle_for_testing([] { return true; });
    }
    void TearDown() override {
        tempo::detail::reset_direct_scheduler_for_testing();
        tempo::Tempo::reset_for_testing();
        harness_.reset();
        tempo::detail::reset_command_ops_for_testing();
    }

    static tempo::Composer two_legs(double y, const char* name = nullptr) {
        auto route = name ? tempo::Composer::named(name).start_at(2, y, 0)
                          : tempo::Composer::start_at(2, y, 0);
        route.reset_odometry(true);
        route.arrival(tempo::Arrival::Stop());
        route.to(6.0, y);
        route.to(6.0, y + 3.0);
        return route;
    }

    static RootRunCore* direct_root(tempo::Setlist& setlist) {
        return tempo::detail::direct_root_for_testing(*SetlistAccess::direct_auto(setlist));
    }

    /// whether pre-planning warmed and pinned the root `setlist`'s start runs.
    /// Asking for that root freezes the Setlist, and a registered Setlist's
    /// first freeze makes the root to build its routes ahead, so a root can
    /// exist with nothing warmed; only a pinned one was.
    static bool warmed(tempo::Setlist& setlist) {
        RootRunCore* root = direct_root(setlist);
        return root != nullptr && WarmSelection::pinned_for_testing(root);
    }

    /// run `Tempo::update()` until `setlist`'s started root is warm.
    static void warm_direct(tempo::Setlist& setlist) {
        for (int i = 0; i < 500; ++i) {
            tempo::Tempo::update();
            const RootRunCore* root = direct_root(setlist);
            if (root && root->warm_progress().ready) return;
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
    }

    static void build(FakeChooser& chooser, tempo::Auto* default_auto = nullptr,
                      const TempoAutos::Filter& filter = AutoRegistry::all_filter()) {
        auto_registry_test::build(chooser, default_auto, filter);
    }

    bool disabled_ = true;
    std::unique_ptr<Harness> harness_;
};

TEST_F(AutoPrePlanTest, AChooserHasNoDefaultAndNoNoneOption) {
    auto left = tempo::Setlist::named("Left").drive(two_legs(2));
    FakeChooser chooser;
    build(chooser);
    EXPECT_EQ(chooser.selected(), nullptr);
    EXPECT_EQ(TempoAutos::selected(), nullptr);
    EXPECT_EQ(AutoRegistry::options_for_testing(&chooser), std::vector<std::string>{"Left"});
    EXPECT_EQ(chooser.options.size(), 1u);
    FakeChooser with_default;
    build(with_default, &left);
    EXPECT_EQ(with_default.selected(), &left);
    EXPECT_EQ(TempoAutos::selected(), &left) << "the newest chooser is the source";
}

TEST_F(AutoPrePlanTest, RouteAutosAndInternalSetlistsNeverRegister) {
    auto route = two_legs(2);
    route.start();
    route.start();
    auto real = tempo::Setlist::named("Real").drive(two_legs(4));
    EXPECT_EQ(TempoAutos::names(), std::vector<std::string>{"Real"});
    auto named = two_legs(6, "Taxi");
    const auto definition =
        tempo::detail::auto_definition(*tempo::detail::ComposerAccess::direct_auto(named));
    EXPECT_EQ(SetlistAccess::name(*definition), "Taxi");
    EXPECT_EQ(TempoAutos::names(), (std::vector<std::string>{"Real", "Taxi"}));
    tempo::Tempo::stop();
}

TEST_F(AutoPrePlanTest, AChooserListsAutosRegisteredAfterIt) {
    FakeChooser chooser;
    build(chooser);
    auto later = tempo::Setlist::named("Later").drive(two_legs(2));
    EXPECT_EQ(AutoRegistry::options_for_testing(&chooser), std::vector<std::string>{"Later"});
    EXPECT_EQ(chooser.options.at("Later"), &later);
}

TEST_F(AutoPrePlanTest, APickWhileDisabledPrePlansTheStartedRootAndPinsIt) {
    auto left = tempo::Setlist::named("Left").drive(two_legs(2));
    auto right = tempo::Setlist::named("Right").drive(two_legs(8));
    FakeChooser chooser;
    build(chooser);
    chooser.pick("Left");
    EXPECT_EQ(TempoAutos::selected(), &left);

    warm_direct(left);
    RootRunCore* left_root = direct_root(left);
    ASSERT_NE(left_root, nullptr);
    EXPECT_TRUE(left_root->warm_progress().ready);
    EXPECT_TRUE(WarmSelection::pinned_for_testing(left_root));
    EXPECT_EQ(AutoRegistry::pinned_for_testing(), &left);

    chooser.pick("Right");
    warm_direct(right);
    RootRunCore* right_root = direct_root(right);
    ASSERT_NE(right_root, nullptr);
    EXPECT_TRUE(right_root->warm_progress().ready);
    EXPECT_TRUE(WarmSelection::pinned_for_testing(right_root));
    EXPECT_FALSE(WarmSelection::pinned_for_testing(left_root));

    disabled_ = false;
    tempo::Tempo::update();
    EXPECT_EQ(AutoRegistry::pinned_for_testing(), nullptr);
    EXPECT_FALSE(WarmSelection::pinned_for_testing(right_root));
    EXPECT_TRUE(right_root->warm_progress().ready);

    // the root the pick warmed is the root its start runs.
    right.start();
    EXPECT_EQ(direct_root(right), right_root);
    tempo::Tempo::stop();
}

TEST_F(AutoPrePlanTest, APinnedPickOutlastsTheStaleLimit) {
    auto left = tempo::Setlist::named("Left").drive(two_legs(2));
    TempoAutos::pre_plan([&left]() -> tempo::Auto* { return &left; });
    warm_direct(left);
    RootRunCore* root = direct_root(left);
    ASSERT_NE(root, nullptr);
    auto other = harness_->standalone([definition = tempo::detail::ComposerAccess::freeze(
                                           *std::make_unique<tempo::Composer>(two_legs(8)))] {
        return tempo::detail::ComposerAccess::new_runtime(
            definition, tempo::detail::OccurrenceResetPolicy::Authored);
    });
    for (std::uint64_t i = 0; i < 2 * WarmSelection::kStaleEpochs + 5; ++i) {
        other->warmup_selected();
    }
    other->settle_warmup();
    EXPECT_TRUE(root->warm_progress().ready);
}

/// a scheduler port that only records the action it runs as each loop starts.
tempo::detail::DirectSchedulerPort loop_port(std::function<void()>& loop_start) {
    return {[](std::shared_ptr<const void>, tempo::detail::RunnableKind,
               tempo::detail::OccurrenceResetPolicy) {},
            [](const void*) {}, [](const void*) { return false; },
            [&loop_start](std::function<void()> action) { loop_start = std::move(action); }};
}

// a robot whose drivetrain is bound to a subsystem starts autos by scheduling
// their command: the scheduler's loop warms that command's root, Tempo::update()
// does not, and schedule() asks for the Setlist the command was made from,
// which the WPILib adapter runs as that same command.
TEST_F(AutoPrePlanTest, TheSchedulerLoopPrePlansTheCommandAStartSchedules) {
    std::vector<const void*> made_for;
    std::vector<void*> made;
    std::vector<void*> warmed;
    std::vector<void*> started;
    tempo::detail::ScheduledStarts starts;
    starts.make = [&](std::shared_ptr<const SetlistAccess::Definition> definition) {
        auto command = std::make_shared<int>(0);
        made_for.push_back(definition.get());
        made.push_back(command.get());
        return std::shared_ptr<void>(command);
    };
    starts.schedule = [&started](void* command) { started.push_back(command); };
    starts.cancel = [](void*) {};
    starts.is_scheduled = [](void*) { return false; };
    starts.warmup = [&warmed](void* command) { warmed.push_back(command); };
    tempo::detail::install_scheduled_starts(std::move(starts));
    std::function<void()> loop_start;
    std::vector<const void*> scheduled;
    tempo::detail::install_direct_scheduler(
        {[&scheduled](std::shared_ptr<const void> definition, tempo::detail::RunnableKind kind,
                      tempo::detail::OccurrenceResetPolicy) {
             EXPECT_EQ(kind, tempo::detail::RunnableKind::Setlist);
             scheduled.push_back(definition.get());
         },
         [](const void*) {}, [](const void*) { return false; },
         [&loop_start](std::function<void()> action) { loop_start = std::move(action); }});

    auto taxi = two_legs(2, "Taxi");
    tempo::Auto* pick = &taxi;
    TempoAutos::pre_plan([&pick] { return pick; });
    ASSERT_TRUE(loop_start) << "pre-planning watches the scheduler's loop";
    tempo::Tempo::update();
    EXPECT_TRUE(warmed.empty()) << "Tempo::update() runs no root on this robot";
    loop_start();
    ASSERT_EQ(made.size(), 1u);
    EXPECT_EQ(warmed, std::vector<void*>{made.front()}) << "warmed once, on the loop that runs it";
    EXPECT_EQ(AutoRegistry::pinned_for_testing(), &taxi);

    taxi.start();
    EXPECT_EQ(started, std::vector<void*>{made.front()}) << "start() schedules the warmed command";
    taxi.schedule();
    EXPECT_EQ(scheduled, std::vector<const void*>{made_for.front()})
        << "schedule() asks for the Setlist start()'s command runs";
    EXPECT_EQ(made.size(), 1u);

    pick = nullptr;
    loop_start();
    EXPECT_EQ(AutoRegistry::pinned_for_testing(), nullptr);
    EXPECT_EQ(warmed.size(), 1u);
}

// a robot that runs autos from Tempo::update() warms the root it runs there,
// and the scheduler's loop, when there is one, warms nothing.
TEST_F(AutoPrePlanTest, TheSchedulerLoopWarmsNothingOnARobotThatUpdatesItsAutos) {
    std::function<void()> loop_start;
    tempo::detail::install_direct_scheduler(loop_port(loop_start));
    auto left = tempo::Setlist::named("Left").drive(two_legs(2));
    TempoAutos::pre_plan([&left]() -> tempo::Auto* { return &left; });
    ASSERT_TRUE(loop_start);
    loop_start();
    EXPECT_FALSE(warmed(left));
    EXPECT_EQ(AutoRegistry::pinned_for_testing(), &left);
    tempo::Tempo::update();
    ASSERT_NE(direct_root(left), nullptr);
    EXPECT_TRUE(WarmSelection::pinned_for_testing(direct_root(left)));
}

// a robot that runs the scheduler and never calls Tempo::update(): the
// scheduler's loop pre-plans the root Tempo::update() would have, and has the
// command schedule() runs made once that root is.
TEST_F(AutoPrePlanTest, ASchedulerLoopPrePlansForARobotThatNeverCallsUpdate) {
    std::function<void()> loop_start;
    std::vector<const void*> prepared;
    tempo::detail::DirectSchedulerPort port = loop_port(loop_start);
    port.prepare = [&prepared](std::shared_ptr<const void> definition) {
        prepared.push_back(definition.get());
    };
    tempo::detail::install_direct_scheduler(std::move(port));
    auto left = tempo::Setlist::named("Left").drive(two_legs(2));
    TempoAutos::pre_plan([&left]() -> tempo::Auto* { return &left; });
    ASSERT_TRUE(loop_start);
    loop_start();
    EXPECT_FALSE(warmed(left)) << "the first loop cannot tell whether Tempo::update() runs";
    loop_start();
    EXPECT_TRUE(warmed(left));
    loop_start();
    const void* definition =
        tempo::detail::auto_definition(*SetlistAccess::direct_auto(left)).get();
    EXPECT_EQ(prepared, std::vector<const void*>{definition});
    loop_start();
    EXPECT_EQ(prepared.size(), 1u) << "made once";
}

// beside Tempo::update(), the scheduler's loop leaves the pre-plan to it.
TEST_F(AutoPrePlanTest, ASchedulerLoopBesideUpdateLeavesThePrePlanToIt) {
    std::function<void()> loop_start;
    tempo::detail::install_direct_scheduler(loop_port(loop_start));
    auto left = tempo::Setlist::named("Left").drive(two_legs(2));
    TempoAutos::pre_plan([&left]() -> tempo::Auto* { return &left; });
    ASSERT_TRUE(loop_start);
    for (int i = 0; i < 4; ++i) {
        loop_start();
        EXPECT_FALSE(warmed(left));
        // an enabled loop of Tempo::update() warms nothing and still counts
        disabled_ = false;
        tempo::Tempo::update();
        disabled_ = true;
    }
}

// schedule() on a drivetrain bound without its subsystem runs a root of its
// own: it takes each route's runtime from the root pre-planning warmed.
TEST_F(AutoPrePlanTest, ARootOfAnotherKindTakesOverWhatPrePlanningWarmed) {
    auto left = tempo::Setlist::named("Left").drive(two_legs(2)).drive(two_legs(8));
    TempoAutos::pre_plan([&left]() -> tempo::Auto* { return &left; });
    warm_direct(left);
    RootRunCore* source = direct_root(left);
    ASSERT_NE(source, nullptr);
    ASSERT_TRUE(source->warm_progress().ready);
    ASSERT_EQ(source->upcoming_routes().size(), 2u);
    const tempo::TempoAuto* first = source->upcoming_routes()[0]->upcoming_runtime();
    const tempo::TempoAuto* second = source->upcoming_routes()[1]->upcoming_runtime();
    ASSERT_NE(first, nullptr);
    ASSERT_NE(second, nullptr);

    auto scheduled = harness_->root(left);
    EXPECT_TRUE(scheduled->take_route_warmups(*source));
    ASSERT_EQ(scheduled->upcoming_routes().size(), 2u);
    EXPECT_EQ(scheduled->upcoming_routes()[0]->upcoming_runtime(), first);
    EXPECT_EQ(scheduled->upcoming_routes()[1]->upcoming_runtime(), second);
    EXPECT_FALSE(source->upcoming_routes()[0]->holds_warmup());
    EXPECT_TRUE(scheduled->warm_progress().ready);
    EXPECT_FALSE(scheduled->take_route_warmups(*source)) << "nothing left to take";
    EXPECT_EQ(tempo::detail::made_direct_root(*SetlistAccess::direct_auto(left)), source);
    EXPECT_EQ(tempo::detail::direct_auto_of(
                  tempo::detail::auto_definition(*SetlistAccess::direct_auto(left)).get()),
              SetlistAccess::direct_auto(left));
}

// the same config and pack applied a second time, as from AutonomousInit,
// keeps the active pack, so what the pre-plan built on it is still adopted.
TEST_F(AutoPrePlanTest, ApplyingTheSameConfigAgainKeepsWhatPrePlanningBuilt) {
    auto left = tempo::Setlist::named("Left").drive(two_legs(2));
    TempoAutos::pre_plan([&left]() -> tempo::Auto* { return &left; });
    warm_direct(left);
    RootRunCore* root = direct_root(left);
    ASSERT_NE(root, nullptr);
    ASSERT_TRUE(root->warm_progress().ready);
    const tempo::TempoAuto* warmed = root->upcoming_routes()[0]->upcoming_runtime();
    ASSERT_NE(warmed, nullptr);
    const std::shared_ptr<tempo::GamePack> pack = tempo::detail::active_pack_owner();

    tempo::detail::RobotConfig config;
    config.robot_radius_m = 0.2;
    tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(setlist_test::kPack));
    tempo::Tempo::configure(config);
    EXPECT_EQ(tempo::detail::active_pack_owner(), pack) << "the same pack stays the active one";
    for (int i = 0; i < 10; ++i) tempo::Tempo::update();
    EXPECT_EQ(root->upcoming_routes()[0]->upcoming_runtime(), warmed);
    EXPECT_TRUE(root->warm_progress().ready);

    // another pack replaces it
    std::string other = setlist_test::kPack;
    other += "\n# another field\n";
    tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(other));
    tempo::Tempo::configure(config);
    EXPECT_NE(tempo::detail::active_pack_owner(), pack);
}

TEST_F(AutoPrePlanTest, EnablingUnpinsOnEitherLoop) {
    std::function<void()> loop_start;
    tempo::detail::install_direct_scheduler(loop_port(loop_start));
    auto left = tempo::Setlist::named("Left").drive(two_legs(2));
    TempoAutos::pre_plan([&left]() -> tempo::Auto* { return &left; });
    tempo::Tempo::update();
    RootRunCore* root = direct_root(left);
    ASSERT_NE(root, nullptr);
    EXPECT_TRUE(WarmSelection::pinned_for_testing(root));
    disabled_ = false;
    loop_start();
    EXPECT_EQ(AutoRegistry::pinned_for_testing(), nullptr);
    EXPECT_FALSE(WarmSelection::pinned_for_testing(root));
}

TEST_F(AutoPrePlanTest, ALoopStartsWatchingOnceTheSchedulerIsInstalled) {
    auto left = tempo::Setlist::named("Left").drive(two_legs(2));
    FakeChooser chooser;
    build(chooser);
    std::function<void()> loop_start;
    tempo::detail::install_direct_scheduler(loop_port(loop_start));
    EXPECT_TRUE(loop_start) << "a chooser built before the scheduler is wired";
}

TEST_F(AutoPrePlanTest, AnAutoThatCannotPlanReportsOnceAndKeepsTheLoopRunning) {
    tempo::Setlist empty = tempo::Setlist::named("Empty");
    TempoAutos::pre_plan([&empty]() -> tempo::Auto* { return &empty; });
    const std::string printed = setlist_test::capture_stderr([] {
        tempo::Tempo::update();
        tempo::Tempo::update();
    });
    const std::string notice =
        AutoRegistry::pre_plan_failed("Empty", "Setlist requires at least one step") + "\n";
    const auto first = printed.find(notice);
    ASSERT_NE(first, std::string::npos) << printed;
    EXPECT_EQ(printed.find(notice, first + 1), std::string::npos) << "reported once: " << printed;
    EXPECT_EQ(AutoRegistry::pinned_for_testing(), &empty);
}

TEST_F(AutoPrePlanTest, ADisabledLoopTakesOneStepAheadOfAPick) {
    auto left = tempo::Setlist::named("Left").drive(two_legs(2));
    auto middle = tempo::Setlist::named("Middle").drive(two_legs(5));
    tempo::Composer right = two_legs(8, "Right");
    TempoAutos::pre_plan([&left]() -> tempo::Auto* { return &left; });
    tempo::Tempo::update();
    EXPECT_TRUE(SetlistAccess::frozen(left));
    EXPECT_FALSE(SetlistAccess::frozen(middle) || frozen(right))
        << "the loop that first warms a pick takes no step ahead";
    tempo::Tempo::update();
    EXPECT_TRUE(SetlistAccess::frozen(middle));
    EXPECT_FALSE(SetlistAccess::compiled(middle)) << "a freeze alone";
    EXPECT_FALSE(frozen(right));
    tempo::Tempo::update();
    EXPECT_TRUE(SetlistAccess::compiled(middle)) << "its build on the next loop";
    EXPECT_FALSE(frozen(right));
    tempo::Tempo::update();
    EXPECT_TRUE(frozen(right));
    tempo::Tempo::update();
    const auto direct = tempo::detail::ComposerAccess::direct_auto(right);
    EXPECT_NE(tempo::detail::direct_root_for_testing(*direct), nullptr);
}

TEST_F(AutoPrePlanTest, NoStepAheadWhileAHelperHasWork) {
    auto left = tempo::Setlist::named("Left").drive(two_legs(2));
    auto middle = tempo::Setlist::named("Middle").drive(two_legs(5));
    bool idle = false;
    AutoRegistry::set_helpers_idle_for_testing([&idle] { return idle; });
    TempoAutos::pre_plan([&left]() -> tempo::Auto* { return &left; });
    for (int i = 0; i < 4; ++i) tempo::Tempo::update();
    EXPECT_FALSE(SetlistAccess::frozen(middle)) << "no step beside another's builds";
    idle = true;
    tempo::Tempo::update();
    EXPECT_TRUE(SetlistAccess::frozen(middle));
}

TEST_F(AutoPrePlanTest, ALoopThatWarmsANewPickFreezesNothingAhead) {
    auto left = tempo::Setlist::named("Left").drive(two_legs(2));
    auto middle = tempo::Setlist::named("Middle").drive(two_legs(5));
    auto right = tempo::Setlist::named("Right").drive(two_legs(8));
    tempo::Auto* current = &left;
    TempoAutos::pre_plan([&current]() -> tempo::Auto* { return current; });
    tempo::Tempo::update();
    current = &right;
    tempo::Tempo::update();
    EXPECT_TRUE(SetlistAccess::frozen(right));
    EXPECT_FALSE(SetlistAccess::frozen(middle));
    for (int i = 0; i < 2; ++i) tempo::Tempo::update();
    EXPECT_TRUE(SetlistAccess::frozen(middle));
}

TEST_F(AutoPrePlanTest, APickPickedAgainAfterNoneWarmsAsNew) {
    auto left = tempo::Setlist::named("Left").drive(two_legs(2));
    auto middle = tempo::Setlist::named("Middle").drive(two_legs(5));
    tempo::Auto* current = &left;
    TempoAutos::pre_plan([&current]() -> tempo::Auto* { return current; });
    tempo::Tempo::update();
    current = nullptr;
    tempo::Tempo::update();
    current = &left;
    tempo::Tempo::update();
    EXPECT_FALSE(SetlistAccess::frozen(middle)) << "a pick warmed again after a change warms as new";
    tempo::Tempo::update();
    EXPECT_TRUE(SetlistAccess::frozen(middle));
}

TEST_F(AutoPrePlanTest, AnAutoRegisteredAfterTheFirstPrePlanningLoopFreezesAsItIsPicked) {
    auto left = tempo::Setlist::named("Left").drive(two_legs(2));
    TempoAutos::pre_plan([&left]() -> tempo::Auto* { return &left; });
    tempo::Tempo::update();
    tempo::Setlist later = tempo::Setlist::named("Later");
    later.drive(two_legs(8));
    for (int i = 0; i < 4; ++i) tempo::Tempo::update();
    EXPECT_FALSE(SetlistAccess::frozen(later)) << "robot code may still be writing it";
    later.wait(tempo_test::Seconds{0.5});
}

TEST_F(AutoPrePlanTest, AnAutoFrozenInsideAnotherIsBuiltAheadOfItsOwnPick) {
    tempo::Composer right = two_legs(8, "Right");
    auto both = tempo::Setlist::named("Both").drive(two_legs(2)).drive(right);
    TempoAutos::pre_plan([&both]() -> tempo::Auto* { return &both; });
    tempo::Tempo::update();
    ASSERT_TRUE(frozen(right)) << "the pick's freeze froze the route it drives";
    const auto direct = tempo::detail::ComposerAccess::direct_auto(right);
    EXPECT_EQ(tempo::detail::direct_root_for_testing(*direct), nullptr);
    for (int i = 0; i < 3; ++i) tempo::Tempo::update();
    EXPECT_NE(tempo::detail::direct_root_for_testing(*direct), nullptr);
}

TEST_F(AutoPrePlanTest, OnlyTheLoopThatRunsThePickFreezesAhead) {
    std::function<void()> loop_start;
    tempo::detail::install_direct_scheduler(loop_port(loop_start));
    auto left = tempo::Setlist::named("Left").drive(two_legs(2));
    auto later = tempo::Setlist::named("Later").drive(two_legs(8));
    TempoAutos::pre_plan([&left]() -> tempo::Auto* { return &left; });
    for (int i = 0; i < 3; ++i) {
        loop_start();
        // Tempo::update() runs beside the scheduler, here on an enabled loop
        disabled_ = false;
        tempo::Tempo::update();
        disabled_ = true;
    }
    EXPECT_FALSE(SetlistAccess::frozen(left) || SetlistAccess::frozen(later))
        << "the scheduler's loop runs no root on a robot that updates its autos";
    tempo::Tempo::update();
    EXPECT_TRUE(SetlistAccess::frozen(left));
    EXPECT_FALSE(SetlistAccess::frozen(later));
    tempo::Tempo::update();
    EXPECT_TRUE(SetlistAccess::frozen(later));
}

TEST_F(AutoPrePlanTest, AnAutoThatCannotFreezeAheadIsLeftToItsPick) {
    auto left = tempo::Setlist::named("Left").drive(two_legs(2));
    tempo::Setlist empty = tempo::Setlist::named("Empty");
    tempo::Auto* current = &left;
    TempoAutos::pre_plan([&current]() -> tempo::Auto* { return current; });
    const std::string ahead = setlist_test::capture_stderr([] {
        for (int i = 0; i < 4; ++i) tempo::Tempo::update();
    });
    EXPECT_FALSE(SetlistAccess::frozen(empty));
    EXPECT_EQ(ahead, "") << "a freeze ahead of the pick reports nothing";
    current = &empty;
    const std::string printed = setlist_test::capture_stderr([] {
        tempo::Tempo::update();
        tempo::Tempo::update();
    });
    const std::string notice =
        AutoRegistry::pre_plan_failed("Empty", "Setlist requires at least one step") + "\n";
    const auto first = printed.find(notice);
    ASSERT_NE(first, std::string::npos) << printed;
    EXPECT_EQ(printed.find(notice, first + 1), std::string::npos) << "reported once: " << printed;
}

TEST_F(AutoPrePlanTest, ACustomAutoIsListedAndPickedAndWarmsNothing) {
    auto left = tempo::Setlist::named("Left").drive(two_legs(2));
    CustomAuto custom;
    TempoAutos::register_auto("Library Auto", custom);
    FakeChooser every;
    build(every);
    FakeChooser setlists;
    build(setlists, nullptr, AutoRegistry::all_filter().setlists());
    FakeChooser composers;
    build(composers, nullptr, AutoRegistry::all_filter().composers());
    EXPECT_EQ(AutoRegistry::options_for_testing(&every),
              (std::vector<std::string>{"Left", "Library Auto"}));
    EXPECT_EQ(AutoRegistry::options_for_testing(&setlists), std::vector<std::string>{"Left"});
    EXPECT_TRUE(AutoRegistry::options_for_testing(&composers).empty());

    std::function<void()> loop_start;
    tempo::detail::install_direct_scheduler(loop_port(loop_start));
    every.pick("Library Auto");
    EXPECT_EQ(TempoAutos::selected(), &custom);
    const std::string printed = setlist_test::capture_stderr([&] {
        tempo::Tempo::update();
        if (loop_start) loop_start();
    });
    EXPECT_EQ(printed.find("pre-plan"), std::string::npos) << printed;
    EXPECT_EQ(AutoRegistry::pinned_for_testing(), &custom);
    EXPECT_FALSE(warmed(left)) << "nothing else was warmed";
    EXPECT_EQ(custom.started + custom.scheduled + custom.warmed, 0);
}

// a pick destroyed while a chooser still lists it is ignored and never read.
TEST_F(AutoPrePlanTest, ADestroyedPickIsIgnored) {
    FakeChooser chooser;
    build(chooser);
    {
        auto left = tempo::Setlist::named("Left").drive(two_legs(2));
        chooser.pick("Left");
    }
    ASSERT_EQ(chooser.options.count("Left"), 1u) << "the stand-in keeps the freed address";
    EXPECT_NO_THROW(tempo::Tempo::update());
    EXPECT_EQ(AutoRegistry::pinned_for_testing(), nullptr);
}

// a robot that turns auto-registration off and builds its own chooser hands
// Tempo autos that are not registered, and those are pre-planned.
TEST_F(AutoPrePlanTest, AnUnregisteredPickIsPrePlanned) {
    TempoAutos::auto_register(false);
    auto stray = tempo::Setlist::named("Stray").drive(two_legs(4));
    TempoAutos::pre_plan([&stray]() -> tempo::Auto* { return &stray; });
    tempo::Tempo::update();
    EXPECT_TRUE(TempoAutos::names().empty());
    EXPECT_EQ(AutoRegistry::pinned_for_testing(), &stray);
    ASSERT_NE(direct_root(stray), nullptr);
    EXPECT_TRUE(WarmSelection::pinned_for_testing(direct_root(stray)));
}

// a Composer pick warms the one-route auto it keeps, built once, not one per
// disabled loop.
TEST_F(AutoPrePlanTest, AComposerPickWarmsTheOneRouteAutoItKeeps) {
    auto taxi = two_legs(2, "Taxi");
    TempoAutos::pre_plan([&taxi]() -> tempo::Auto* { return &taxi; });
    tempo::Tempo::update();
    const auto kept = tempo::detail::ComposerAccess::direct_auto(taxi);
    RootRunCore* root = tempo::detail::direct_root_for_testing(*kept);
    ASSERT_NE(root, nullptr);
    for (int i = 0; i < 20; ++i) tempo::Tempo::update();
    EXPECT_EQ(tempo::detail::ComposerAccess::direct_auto(taxi), kept);
    EXPECT_EQ(tempo::detail::direct_root_for_testing(*kept), root);
    EXPECT_TRUE(WarmSelection::pinned_for_testing(root));
}

// a moved Composer keeps the one-route auto it warmed.
TEST_F(AutoPrePlanTest, AMovedComposerKeepsItsOneRouteAuto) {
    auto taxi = two_legs(2, "Taxi");
    const auto kept = tempo::detail::ComposerAccess::direct_auto(taxi);
    tempo::Composer moved = std::move(taxi);
    EXPECT_EQ(tempo::detail::ComposerAccess::direct_auto(moved), kept);
}

// a pick whose pre-planning failed is tried again about once a second while
// the robot stays disabled, and its notice prints once.
TEST_F(AutoPrePlanTest, AFailedPickIsTriedAgainAboutOnceASecond) {
    double now = 100.0;
    AutoRegistry::set_clock_for_testing([&now] { return now; });
    tempo::Setlist late = tempo::Setlist::named("Late");
    TempoAutos::pre_plan([&late]() -> tempo::Auto* { return &late; });
    const std::string printed = setlist_test::capture_stderr([&] {
        tempo::Tempo::update();
        // the refused freeze left the Setlist authorable, so it can be finished.
        late.drive(two_legs(2));
        now += 0.5;
        tempo::Tempo::update();
        EXPECT_FALSE(warmed(late)) << "not tried again within a second";
        now += 0.6;
        tempo::Tempo::update();
    });
    EXPECT_TRUE(warmed(late)) << "tried again after a second";
    const std::string notice =
        AutoRegistry::pre_plan_failed("Late", "Setlist requires at least one step");
    const auto first = printed.find(notice);
    ASSERT_NE(first, std::string::npos) << printed;
    EXPECT_EQ(printed.find(notice, first + 1), std::string::npos) << printed;
}

// a pre-planning loop compares autos waiting on a name and throws nothing: a
// throw out of the robot loop ends the robot program. It prints the clash once
// for the name and the first auto keeps the name.
TEST_F(AutoPrePlanTest, APrePlanningLoopPrintsTwoDifferentAutosUnderOneNameAndKeepsTheFirst) {
    auto left = tempo::Setlist::named("Left").drive(two_legs(2));
    auto same = tempo::Setlist::named("Left").drive(two_legs(2));
    TempoAutos::pre_plan([&left]() -> tempo::Auto* { return &left; });
    tempo::Tempo::update();
    EXPECT_EQ(TempoAutos::names(), std::vector<std::string>{"Left"});

    auto other = tempo::Setlist::named("Left").drive(two_legs(5));
    auto third = tempo::Setlist::named("Left").drive(two_legs(8));
    const std::string printed = setlist_test::capture_stderr([] {
        EXPECT_NO_THROW(tempo::Tempo::update());
        EXPECT_NO_THROW(tempo::Tempo::update());
        EXPECT_NO_THROW(AutoRegistry::tick(false));
    });
    const std::string notice = AutoRegistry::duplicate_name_kept("Left");
    const auto first = printed.find(notice);
    ASSERT_NE(first, std::string::npos) << printed;
    EXPECT_EQ(printed.find(notice, first + 1), std::string::npos) << printed;
    EXPECT_EQ(TempoAutos::names(), std::vector<std::string>{"Left"});
    EXPECT_EQ(TempoAutos::get("Left"), &left);
    EXPECT_EQ(AutoRegistry::pinned_for_testing(), &left);
}

// an enabled loop compares nothing, and a robot that has been enabled refuses
// nothing, whoever asks.
TEST_F(AutoPrePlanTest, AnEnabledRobotNeverThrowsANameClash) {
    auto left = tempo::Setlist::named("Left").drive(two_legs(2));
    TempoAutos::pre_plan([&left]() -> tempo::Auto* { return &left; });
    auto other = tempo::Setlist::named("Left").drive(two_legs(5));
    disabled_ = false;
    EXPECT_NO_THROW(tempo::Tempo::update());
    EXPECT_FALSE(SetlistAccess::frozen(other)) << "nothing was compared";
    EXPECT_NO_THROW(TempoAutos::names());
    EXPECT_EQ(TempoAutos::get("Left"), &left);
}

// a robot with its own chooser reads the registry in `DisabledInit`: no
// pre-planning loop runs between the auto built again while enabled and the
// read.
TEST_F(AutoPrePlanTest, AReadBetweenAutonomousAndTeleopNeverThrows) {
    auto left = tempo::Setlist::named("Left").drive(two_legs(2));
    {
        auto early = tempo::Setlist::named("Left").drive(two_legs(5));
        EXPECT_THROW(TempoAutos::names(), std::logic_error)
            << "before the first enable a read refuses the clash";
    }
    disabled_ = false;
    auto again = tempo::Setlist::named("Left").drive(two_legs(8));
    disabled_ = true;
    const std::string printed = setlist_test::capture_stderr([&] {
        EXPECT_NO_THROW(EXPECT_EQ(TempoAutos::get("Left"), &left));
        auto later = tempo::Setlist::named("Left").drive(two_legs(11));
        EXPECT_NO_THROW(EXPECT_EQ(TempoAutos::names(), std::vector<std::string>{"Left"}));
        EXPECT_NO_THROW(EXPECT_EQ(TempoAutos::all(), std::vector<tempo::Auto*>{&left}));
        EXPECT_NO_THROW(TempoAutos::pre_plan([&left]() -> tempo::Auto* { return &left; }));
    });
    EXPECT_EQ(printed, AutoRegistry::duplicate_name_kept("Left") + "\n");
}

// once the robot has been enabled a read drops a waiting auto that cannot
// freeze, as a loop does.
TEST_F(AutoPrePlanTest, AReadAfterTheFirstEnableDropsAnAutoThatCannotFreeze) {
    auto left = tempo::Setlist::named("Left").drive(two_legs(2));
    disabled_ = false;
    auto empty = tempo::Setlist::named("Left");
    disabled_ = true;
    const std::string printed = setlist_test::capture_stderr([&] {
        EXPECT_NO_THROW(EXPECT_EQ(TempoAutos::get("Left"), &left));
    });
    EXPECT_TRUE(AutoRegistry::pending_for_testing().empty());
    EXPECT_EQ(printed, AutoRegistry::duplicate_name_kept("Left") + "\n");
    EXPECT_EQ(TempoAutos::names(), std::vector<std::string>{"Left"});
}

// a robot with its own chooser, no `pre_plan` and no `Tempo::update()` runs no
// pre-planning loop: the auto's start alone says the robot was enabled. The
// driver station stand-in answers disabled throughout.
TEST_F(AutoPrePlanTest, AnAutoThatRanCountsTheRobotAsEnabledOnce) {
    auto left = tempo::Setlist::named("Left").drive(two_legs(2));
    left.start();
    tempo::Tempo::stop();
    auto other = tempo::Setlist::named("Left").drive(two_legs(8));
    EXPECT_NO_THROW(EXPECT_EQ(TempoAutos::names(), std::vector<std::string>{"Left"}));
    EXPECT_EQ(TempoAutos::get("Left"), &left);
}

// the auto is built for the chooser as the robot starts and again as
// autonomous starts, and a route named for a teleop button is built again on
// every press; the disabled loops between autonomous and teleop then compare
// them.
TEST_F(AutoPrePlanTest, AnAutoBuiltAgainWhileEnabledNeverThrowsOnALaterDisabledLoop) {
    for (const bool from_update : {true, false}) {
        SCOPED_TRACE(from_update ? "Tempo::update" : "scheduler loop");
        TempoAutos::reset_for_testing();
        AutoRegistry::set_disabled_for_testing([this] { return disabled_; });
        AutoRegistry::set_helpers_idle_for_testing([] { return true; });
        disabled_ = true;
        const auto loop = [from_update] {
            if (from_update) {
                tempo::Tempo::update();
            } else {
                AutoRegistry::tick(false);
            }
        };
        auto left = tempo::Setlist::named("Left").drive(two_legs(2));
        TempoAutos::pre_plan([&left]() -> tempo::Auto* { return &left; });
        for (int i = 0; i < 5; ++i) loop();
        disabled_ = false;
        loop();
        auto again = tempo::Setlist::named("Left").drive(two_legs(5));
        SetlistAccess::freeze(again);
        std::vector<tempo::Composer> presses;
        presses.reserve(3);
        for (const double y : {3.0, 4.0, 5.0}) presses.push_back(two_legs(y, "Align"));
        loop();
        EXPECT_EQ(AutoRegistry::pending_for_testing(),
                  (std::vector<std::string>{"Left", "Align", "Align"}))
            << "an enabled loop compares nothing";
        disabled_ = true;
        const std::string gap = setlist_test::capture_stderr([&] { EXPECT_NO_THROW(loop()); });
        EXPECT_TRUE(AutoRegistry::pending_for_testing().empty())
            << "the disabled loop settled every clash";
        const std::string align = AutoRegistry::duplicate_name_kept("Align");
        const auto at = gap.find(align);
        ASSERT_NE(at, std::string::npos) << gap;
        EXPECT_EQ(gap.find(align, at + 1), std::string::npos) << gap;
        // Left's clash prints at the freeze where its holder had frozen, and
        // here otherwise: once either way.
        const std::string left_notice = AutoRegistry::duplicate_name_kept("Left");
        const auto left_at = gap.find(left_notice);
        if (left_at != std::string::npos) {
            EXPECT_EQ(gap.find(left_notice, left_at + 1), std::string::npos) << gap;
        }
        for (int i = 0; i < 4; ++i) EXPECT_NO_THROW(loop());
        EXPECT_EQ(TempoAutos::names(), (std::vector<std::string>{"Left", "Align"}));
        EXPECT_EQ(TempoAutos::get("Left"), &left);
        EXPECT_EQ(TempoAutos::get("Align"), &presses.front());
        EXPECT_EQ(AutoRegistry::pinned_for_testing(), &left);
    }
}

// a step's freeze stays the step's until robot code uses the auto; until then
// authoring it goes through as if no step had run (freeze_ahead). Mirrors Java
// TempoAutosChooserTest and Python test_tempo_autos_chooser.

TEST_F(AutoPrePlanTest, AuthoringAnAutoFrozenAheadUndoesItsFreezeAndRoot) {
    auto left = tempo::Setlist::named("Left").drive(two_legs(2));
    auto middle = tempo::Setlist::named("Middle").drive(two_legs(5));
    TempoAutos::pre_plan([&left]() -> tempo::Auto* { return &left; });
    for (int i = 0; i < 3; ++i) tempo::Tempo::update();
    ASSERT_TRUE(SetlistAccess::frozen(middle));
    ASSERT_TRUE(SetlistAccess::compiled(middle)) << "the step compiled its root";
    EXPECT_NO_THROW(middle.wait(tempo_test::Seconds{0.5}));
    EXPECT_FALSE(SetlistAccess::frozen(middle));
    EXPECT_FALSE(SetlistAccess::compiled(middle)) << "its root goes with its freeze";
    const auto definition = SetlistAccess::freeze(middle);
    EXPECT_EQ(SetlistAccess::children(*SetlistAccess::root(*definition)).size(), 2u)
        << "the freeze robot code asks for takes what it wrote since";
}

TEST_F(AutoPrePlanTest, AnAutoRobotCodeUsesAfterAStepFrozeItStaysFrozen) {
    auto left = tempo::Setlist::named("Left").drive(two_legs(2));
    auto middle = tempo::Setlist::named("Middle").drive(two_legs(5));
    auto right = tempo::Setlist::named("Right").drive(two_legs(8));
    tempo::Auto* current = &left;
    TempoAutos::pre_plan([&current]() -> tempo::Auto* { return current; });
    for (int i = 0; i < 6; ++i) tempo::Tempo::update();
    ASSERT_TRUE(SetlistAccess::frozen(middle) && SetlistAccess::frozen(right));
    current = &middle;
    tempo::Tempo::update();
    EXPECT_THROW(middle.wait(tempo_test::Seconds{0.5}), std::logic_error) << "a pick uses it";
    SetlistAccess::freeze(right);
    EXPECT_THROW(right.wait(tempo_test::Seconds{0.5}), std::logic_error) << "a freeze uses it";
}

TEST_F(AutoPrePlanTest, ARouteFrozenAheadAnswersUnfrozenAndKeepsItsOpenLeg) {
    auto left = tempo::Setlist::named("Left").drive(two_legs(2));
    const auto open = [](const char* name) {
        auto route = name ? tempo::Composer::named(name).start_at(2, 5, 0)
                          : tempo::Composer::start_at(2, 5, 0);
        route.reset_odometry(true);
        route.to(6.0, 5.0);
        route.to(6.0, 8.0);
        return route;
    };
    tempo::Composer right = open("Right");
    tempo::Composer reference = open(nullptr);
    TempoAutos::pre_plan([&left]() -> tempo::Auto* { return &left; });
    for (int i = 0; i < 2; ++i) tempo::Tempo::update();
    ASSERT_TRUE(frozen(right));
    EXPECT_FALSE(right.is_frozen()) << "no freeze of robot code's";
    // the last leg is still open, as it is on a route no step froze.
    right.speed(tempo::Speed::Half);
    reference.speed(tempo::Speed::Half);
    right.to(2.0, 8.0);
    reference.to(2.0, 8.0);
    const auto& legs = tempo::detail::ComposerAccess::segments(
        tempo::detail::ComposerAccess::freeze(right));
    const auto& expected = tempo::detail::ComposerAccess::segments(
        tempo::detail::ComposerAccess::freeze(reference));
    ASSERT_EQ(legs.size(), expected.size());
    for (std::size_t i = 0; i < legs.size(); ++i) {
        EXPECT_EQ(legs[i].constraints.max_velocity_mps, expected[i].constraints.max_velocity_mps)
            << "leg " << i;
    }
    EXPECT_TRUE(right.is_frozen());
}

TEST_F(AutoPrePlanTest, AuthoringARouteASetlistFrozeAheadUndoesBoth) {
    auto left = tempo::Setlist::named("Left").drive(two_legs(2));
    tempo::Composer right = two_legs(8);
    auto both = tempo::Setlist::named("Both").drive(two_legs(5)).drive(right);
    TempoAutos::pre_plan([&left]() -> tempo::Auto* { return &left; });
    for (int i = 0; i < 2; ++i) tempo::Tempo::update();
    ASSERT_TRUE(SetlistAccess::frozen(both) && frozen(right));
    EXPECT_NO_THROW(right.to(2.0, 11.0));
    EXPECT_FALSE(frozen(right));
    EXPECT_FALSE(SetlistAccess::frozen(both)) << "what contains an undone freeze is undone";
    const auto definition = SetlistAccess::freeze(both);
    EXPECT_EQ(tempo::detail::ComposerAccess::segments(right_definition(definition)).size(), 3u);
}

TEST_F(AutoPrePlanTest, UsingASetlistFrozenAheadMakesTheRoutesItDrivesRobotCodes) {
    auto left = tempo::Setlist::named("Left").drive(two_legs(2));
    tempo::Composer right = two_legs(8);
    auto both = tempo::Setlist::named("Both").drive(two_legs(5)).drive(right);
    TempoAutos::pre_plan([&left]() -> tempo::Auto* { return &left; });
    for (int i = 0; i < 2; ++i) tempo::Tempo::update();
    ASSERT_TRUE(frozen(right));
    EXPECT_FALSE(right.is_frozen());
    SetlistAccess::freeze(both);
    EXPECT_TRUE(right.is_frozen());
    EXPECT_THROW(right.to(2.0, 11.0), std::logic_error);
}

TEST_F(AutoPrePlanTest, ACaptureOfARouteFrozenAheadClosesItsOpenLegAsItWould) {
    auto left = tempo::Setlist::named("Left").drive(two_legs(2));
    tempo::Composer right = two_legs(8, "Right");
    tempo::Composer reference = two_legs(8);
    TempoAutos::pre_plan([&left]() -> tempo::Auto* { return &left; });
    for (int i = 0; i < 2; ++i) tempo::Tempo::update();
    ASSERT_TRUE(frozen(right));
    tempo::Setlist after_steps;
    after_steps.drive(right);
    tempo::Setlist as_written;
    as_written.drive(reference);
    EXPECT_FALSE(frozen(right)) << "the capture undid the step's freeze";
    right.speed(tempo::Speed::Half);
    reference.speed(tempo::Speed::Half);
    right.to(2.0, 11.0);
    reference.to(2.0, 11.0);
    const auto& legs = tempo::detail::ComposerAccess::segments(
        tempo::detail::ComposerAccess::freeze(right));
    const auto& expected = tempo::detail::ComposerAccess::segments(
        tempo::detail::ComposerAccess::freeze(reference));
    ASSERT_EQ(legs.size(), expected.size());
    for (std::size_t i = 0; i < legs.size(); ++i) {
        EXPECT_EQ(legs[i].constraints.max_velocity_mps, expected[i].constraints.max_velocity_mps)
            << "leg " << i;
    }
}

TEST_F(AutoPrePlanTest, ARouteFrozenAheadStartsTheRouteRobotCodeWroteSince) {
    auto left = tempo::Setlist::named("Left").drive(two_legs(2));
    tempo::Composer right = two_legs(8, "Right");
    TempoAutos::pre_plan([&left]() -> tempo::Auto* { return &left; });
    for (int i = 0; i < 3; ++i) tempo::Tempo::update();
    ASSERT_TRUE(frozen(right));
    EXPECT_EQ(tempo::detail::freeze_ahead::ahead_for_testing(), 1u)
        << "the route; the one-route Setlist its build froze is freed and hands its root to it";
    right.to(2.0, 11.0);
    EXPECT_EQ(tempo::detail::freeze_ahead::ahead_for_testing(), 0u);
    const auto direct = tempo::detail::ComposerAccess::direct_auto(right);
    const auto& definition = tempo::detail::auto_definition(*direct);
    EXPECT_EQ(tempo::detail::ComposerAccess::segments(right_definition(definition)).size(), 3u)
        << "its one-route auto is made again from the new freeze";
}

TEST_F(AutoPrePlanTest, ALineAStepsFreezePrintsWaitsForRobotCodesFirstUse) {
    auto left = tempo::Setlist::named("Left").drive(two_legs(2));
    tempo::Composer fast = tempo::Composer::start_at(2, 5, 0).limits(100, 100, 100).to(6.0, 5.0);
    auto middle = tempo::Setlist::named("Middle").drive(fast);
    TempoAutos::pre_plan([&left]() -> tempo::Auto* { return &left; });
    const std::string ahead = setlist_test::capture_stderr([] {
        for (int i = 0; i < 2; ++i) tempo::Tempo::update();
    });
    ASSERT_TRUE(SetlistAccess::frozen(middle));
    EXPECT_EQ(ahead.find("asks for more"), std::string::npos) << ahead;
    const std::string used = setlist_test::capture_stderr([&middle] {
        SetlistAccess::freeze(middle);
        SetlistAccess::freeze(middle);
    });
    const auto first = used.find("asks for more");
    ASSERT_NE(first, std::string::npos) << used;
    EXPECT_EQ(used.find("asks for more", first + 1), std::string::npos) << "once: " << used;
}

TEST_F(AutoPrePlanTest, AnUndoneFreezeDropsItsLinesAndTheNextFreezePrintsThem) {
    auto left = tempo::Setlist::named("Left").drive(two_legs(2));
    tempo::Composer fast = tempo::Composer::start_at(2, 5, 0).limits(100, 100, 100).to(6.0, 5.0);
    auto middle = tempo::Setlist::named("Middle").drive(fast);
    TempoAutos::pre_plan([&left]() -> tempo::Auto* { return &left; });
    const std::string printed = setlist_test::capture_stderr([&middle] {
        for (int i = 0; i < 2; ++i) tempo::Tempo::update();
        middle.wait(tempo_test::Seconds{0.5});
    });
    EXPECT_EQ(printed.find("asks for more"), std::string::npos) << printed;
    const std::string used =
        setlist_test::capture_stderr([&middle] { SetlistAccess::freeze(middle); });
    const auto first = used.find("asks for more");
    ASSERT_NE(first, std::string::npos) << used;
    EXPECT_EQ(used.find("asks for more", first + 1), std::string::npos) << "once: " << used;
}

TEST_F(AutoPrePlanTest, AFailedStepKeepsNothingOfWhatItReached) {
    auto left = tempo::Setlist::named("Left").drive(two_legs(2));
    tempo::Composer right = two_legs(8);
    tempo::Setlist empty;
    auto broken = tempo::Setlist::named("Broken").drive(right).then(empty);
    TempoAutos::pre_plan([&left]() -> tempo::Auto* { return &left; });
    for (int i = 0; i < 3; ++i) tempo::Tempo::update();
    EXPECT_FALSE(SetlistAccess::frozen(broken));
    EXPECT_FALSE(frozen(right));
    EXPECT_EQ(tempo::detail::freeze_ahead::edges_for_testing(), 0u);
    EXPECT_NO_THROW(right.to(2.0, 11.0)) << "the route keeps the authoring it had";
}

TEST_F(AutoPrePlanTest, NoStepAheadWhenTheConfigDoesNotWarmWhileDisabled) {
    tempo::detail::RobotConfig config;
    config.robot_radius_m = 0.2;
    config.warm_while_disabled = false;
    tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(setlist_test::kPack));
    tempo::Tempo::configure(config);
    auto left = tempo::Setlist::named("Left").drive(two_legs(2));
    auto middle = tempo::Setlist::named("Middle").drive(two_legs(5));
    TempoAutos::pre_plan([&left]() -> tempo::Auto* { return &left; });
    for (int i = 0; i < 4; ++i) tempo::Tempo::update();
    EXPECT_TRUE(SetlistAccess::frozen(left)) << "robot code's own pre-plan source still warms";
    EXPECT_FALSE(SetlistAccess::frozen(middle));
}

TEST_F(AutoPrePlanTest, AWaypointWrittenAfterAStepsFreezeKeepsTheOpenLegBeforeIt) {
    auto left = tempo::Setlist::named("Left").drive(two_legs(2));
    tempo::Composer right = two_legs(8, "Right");
    tempo::Composer reference = two_legs(8);
    TempoAutos::pre_plan([&left]() -> tempo::Auto* { return &left; });
    for (int i = 0; i < 3; ++i) tempo::Tempo::update();
    ASSERT_TRUE(frozen(right));
    right.to(2.0, 11.0);
    reference.to(2.0, 11.0);
    EXPECT_EQ(tempo::detail::ComposerAccess::segments(
                  tempo::detail::ComposerAccess::freeze(right)).size(),
              tempo::detail::ComposerAccess::segments(
                  tempo::detail::ComposerAccess::freeze(reference)).size());
}

TEST_F(AutoPrePlanTest, ALegOptionAfterAStepsCompileReachesTheOpenLeg) {
    auto left = tempo::Setlist::named("Left").drive(two_legs(2));
    tempo::Composer right = two_legs(8, "Right");
    TempoAutos::pre_plan([&left]() -> tempo::Auto* { return &left; });
    for (int i = 0; i < 3; ++i) tempo::Tempo::update();
    ASSERT_TRUE(frozen(right));
    ASSERT_TRUE(SetlistAccess::frozen(left));
    EXPECT_NO_THROW(right.give_up_after(1.0)) << "the leg its freeze closed is open again";
    const auto& legs = tempo::detail::ComposerAccess::segments(
        tempo::detail::ComposerAccess::freeze(right));
    ASSERT_FALSE(legs.empty());
    EXPECT_TRUE(legs.back().timeout_s.has_value());
}

TEST_F(AutoPrePlanTest, ConfiguringAgainUndoesAStepsFreezes) {
    auto left = tempo::Setlist::named("Left").drive(two_legs(2));
    auto middle = tempo::Setlist::named("Middle").drive(two_legs(5));
    TempoAutos::pre_plan([&left]() -> tempo::Auto* { return &left; });
    for (int i = 0; i < 2; ++i) tempo::Tempo::update();
    ASSERT_TRUE(SetlistAccess::frozen(middle));
    tempo::detail::RobotConfig config;
    config.robot_radius_m = 0.2;
    tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(setlist_test::kPack));
    tempo::Tempo::configure(config);
    EXPECT_FALSE(SetlistAccess::frozen(middle)) << "robot code's freeze reads the new config";
    EXPECT_TRUE(SetlistAccess::frozen(left));
    EXPECT_NO_THROW(middle.wait(tempo_test::Seconds{0.5}));
}

TEST_F(AutoPrePlanTest, AFailedFreezeAroundAnAutoFrozenAheadLeavesItUndoable) {
    auto left = tempo::Setlist::named("Left").drive(two_legs(2));
    auto child = tempo::Setlist::named("Child").drive(two_legs(5));
    TempoAutos::pre_plan([&left]() -> tempo::Auto* { return &left; });
    for (int i = 0; i < 2; ++i) tempo::Tempo::update();
    ASSERT_TRUE(SetlistAccess::frozen(child));
    tempo::Setlist empty;
    tempo::Setlist parent;
    parent.then(child).then(empty);
    EXPECT_THROW(SetlistAccess::freeze(parent), std::logic_error);
    EXPECT_NO_THROW(child.wait(tempo_test::Seconds{0.5})) << "a failed freeze used nothing";
}

TEST_F(AutoPrePlanTest, HeldLinesPrintInTheOrderTheUsingFreezeMeetsThem) {
    auto left = tempo::Setlist::named("Left").drive(two_legs(2));
    const auto fast = [](const char* name, double y) {
        return tempo::Composer::named(name).start_at(2, y, 0).limits(100, 100, 100).to(6.0, y);
    };
    tempo::Composer ay = fast("RouteAy", 5);
    tempo::Composer bee = fast("RouteBee", 8);
    auto both = tempo::Setlist::named("Both").drive(bee).drive(ay);
    TempoAutos::pre_plan([&left]() -> tempo::Auto* { return &left; });
    const std::string ahead = setlist_test::capture_stderr([] {
        for (int i = 0; i < 8; ++i) tempo::Tempo::update();
    });
    ASSERT_TRUE(SetlistAccess::frozen(both));
    EXPECT_EQ(ahead.find("asks for more"), std::string::npos) << ahead;
    const std::string used = setlist_test::capture_stderr([&both] { SetlistAccess::freeze(both); });
    const auto at_bee = used.find("RouteBee");
    const auto at_ay = used.find("RouteAy");
    ASSERT_NE(at_bee, std::string::npos) << used;
    ASSERT_NE(at_ay, std::string::npos) << used;
    EXPECT_LT(at_bee, at_ay) << "the Setlist drives RouteBee first: " << used;
}

TEST_F(AutoPrePlanTest, AUsedRouteLeavesNoFreezeOfItsOneRouteAutoBehind) {
    auto left = tempo::Setlist::named("Left").drive(two_legs(2));
    tempo::Composer right = two_legs(8, "Right");
    TempoAutos::pre_plan([&left]() -> tempo::Auto* { return &left; });
    for (int i = 0; i < 3; ++i) tempo::Tempo::update();
    ASSERT_GT(tempo::detail::freeze_ahead::ahead_for_testing(), 0u);
    tempo::detail::ComposerAccess::direct_auto(right);
    EXPECT_EQ(tempo::detail::freeze_ahead::ahead_for_testing(), 0u);
}

TEST_F(AutoPrePlanTest, AFailedFreezePrintsTheLinesItReachedAndUsesNothing) {
    auto left = tempo::Setlist::named("Left").drive(two_legs(2));
    tempo::Composer ay =
        tempo::Composer::named("RouteAy").start_at(2, 5, 0).limits(100, 100, 100).to(6.0, 5.0);
    TempoAutos::pre_plan([&left]() -> tempo::Auto* { return &left; });
    for (int i = 0; i < 2; ++i) tempo::Tempo::update();
    ASSERT_TRUE(frozen(ay));
    tempo::Setlist empty;
    tempo::Setlist parent;
    parent.drive(ay).then(empty);
    const std::string printed = setlist_test::capture_stderr([&parent] {
        EXPECT_THROW(SetlistAccess::freeze(parent), std::logic_error);
    });
    const auto first = printed.find("RouteAy");
    ASSERT_NE(first, std::string::npos) << "printed as the freeze met it: " << printed;
    EXPECT_EQ(printed.find("RouteAy", first + 1), std::string::npos) << printed;
    EXPECT_FALSE(ay.is_frozen());
    EXPECT_NO_THROW(ay.to(2.0, 8.0)) << "a failed freeze used nothing";
}

TEST_F(AutoPrePlanTest, ARoutesLineAFailedFreezePrintedPrintsNoMoreAfterAnUndo) {
    auto left = tempo::Setlist::named("Left").drive(two_legs(2));
    tempo::Composer ay =
        tempo::Composer::named("RouteAy").start_at(2, 5, 0).limits(100, 100, 100).to(6.0, 5.0);
    tempo::Setlist empty;
    tempo::Setlist parent;
    parent.drive(ay).then(empty);
    TempoAutos::pre_plan([&left]() -> tempo::Auto* { return &left; });
    for (int i = 0; i < 2; ++i) tempo::Tempo::update();
    ASSERT_TRUE(frozen(ay));
    const std::string failed = setlist_test::capture_stderr([&parent] {
        EXPECT_THROW(SetlistAccess::freeze(parent), std::logic_error);
    });
    ASSERT_NE(failed.find("RouteAy"), std::string::npos) << failed;
    const std::string after = setlist_test::capture_stderr([&ay] {
        ay.to(2.0, 8.0);
        tempo::detail::ComposerAccess::freeze(ay);
    });
    EXPECT_EQ(after.find("RouteAy"), std::string::npos) << "a route says it once: " << after;
}

TEST_F(AutoPrePlanTest, AHookSetlistAFailedFreezeMeetsEndsUpFrozenAsItsOwnFreezeCommits) {
    auto left = tempo::Setlist::named("Left").drive(two_legs(2));
    tempo::Setlist hook;
    hook.wait(tempo_test::Seconds{0.1});
    tempo::Composer route = tempo::Composer::start_at(2, 5, 0);
    route.reset_odometry(true);
    route.to(6.0, 5.0);
    route.run_before(hook);
    auto child = tempo::Setlist::named("Child").drive(route);
    TempoAutos::pre_plan([&left]() -> tempo::Auto* { return &left; });
    for (int i = 0; i < 4; ++i) tempo::Tempo::update();
    tempo::Setlist empty;
    tempo::Setlist parent;
    parent.then(child).then(empty);
    EXPECT_THROW(SetlistAccess::freeze(parent), std::logic_error);
    // the hook's own freeze committed as the parent's freeze prepared its route.
    EXPECT_THROW(hook.wait(tempo_test::Seconds{0.1}), std::logic_error);
    EXPECT_NO_THROW(child.wait(tempo_test::Seconds{0.1})) << "the parent's freeze published nothing";
}

TEST_F(AutoPrePlanTest, AutosFrozenAheadAndFreedUnusedLeaveNoRecords) {
    auto left = tempo::Setlist::named("Left").drive(two_legs(2));
    std::optional<tempo::Setlist> child(tempo::Setlist::named("Child"));
    child->drive(two_legs(5));
    std::optional<tempo::Setlist> parent(tempo::Setlist::named("Parent"));
    parent->then(*child);
    TempoAutos::pre_plan([&left]() -> tempo::Auto* { return &left; });
    for (int i = 0; i < 6; ++i) tempo::Tempo::update();
    ASSERT_TRUE(SetlistAccess::frozen(*child) && SetlistAccess::frozen(*parent));
    ASSERT_GT(tempo::detail::freeze_ahead::records_for_testing(), 0u);
    parent.reset();
    child.reset();
    EXPECT_EQ(tempo::detail::freeze_ahead::records_for_testing(), 0u)
        << "freed with the autos, not at exit";
    EXPECT_EQ(tempo::detail::freeze_ahead::ahead_for_testing(), 0u);
    EXPECT_EQ(tempo::detail::freeze_ahead::edges_for_testing(), 0u);
    for (int i = 0; i < 3; ++i) tempo::Tempo::update();
    EXPECT_TRUE(SetlistAccess::frozen(left));
}

TEST_F(AutoPrePlanTest, ARouteFrozenAheadAndFreedUnusedLeavesNoRecords) {
    auto left = tempo::Setlist::named("Left").drive(two_legs(2));
    std::optional<tempo::Composer> right(two_legs(8, "Right"));
    TempoAutos::pre_plan([&left]() -> tempo::Auto* { return &left; });
    for (int i = 0; i < 3; ++i) tempo::Tempo::update();
    ASSERT_TRUE(frozen(*right));
    ASSERT_GT(tempo::detail::freeze_ahead::records_for_testing(), 0u);
    right.reset();
    EXPECT_EQ(tempo::detail::freeze_ahead::records_for_testing(), 0u)
        << "the route and its one-route auto are freed with the Composer";
}

}  // namespace
