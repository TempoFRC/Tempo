// a warm-up plans every leg of a route whose start the route fixes while the
// robot is disabled, and says how far that has got (`warm_progress`). A command
// robot code stops warming drops what its warm-up built once other commands
// have been warmed on 50 more disabled loops, and builds it again when it is
// warmed again; commands warmed together keep theirs, and an auto that starts
// drops the others' warm-ups. Mirrors Java WarmProgressTest.

#include "internal/AllianceSource.h"
#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <memory>
#include <thread>

#include "setlist_harness.h"

namespace {

using Policy = tempo::detail::OccurrenceResetPolicy;
using setlist_test::Harness;
using tempo::detail::RootRunCore;
using tempo::detail::RouteCommandCore;
using tempo::detail::WarmCounts;
using tempo::detail::WarmSelection;

/// three legs, each stopping at its end, from the route's authored start:
/// three planning units, where legs driven through would share one plan.
tempo::Composer three_legs() {
    auto route = tempo::Composer::start_at(2, 2, 0).reset_odometry(true);
    route.arrival(tempo::Arrival::Stop());
    route.to(6.0, 2.0);
    route.to(6.0, 6.0);
    route.to(2.0, 6.0);
    return route;
}

class WarmProgressTest : public ::testing::Test {
protected:
    void SetUp() override {
        tempo::detail::RobotConfig config;
        config.robot_radius_m = 0.2;
        tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(setlist_test::kPack));
        tempo::Tempo::configure(config);
        tempo::detail::alliance_source_for_testing([] { return tempo::Alliance::Blue; });
        harness_ = std::make_unique<Harness>();
        WarmSelection::reset_for_testing();
    }
    void TearDown() override {
        harness_.reset();
        tempo::Tempo::reset_for_testing();
    }

    Harness& h() { return *harness_; }

    /// a route command over `route`, resetting by the route's own setting or,
    /// with `live_start`, planning its first leg from the live pose.
    std::unique_ptr<RouteCommandCore> command(tempo::Composer route, bool live_start = false) {
        auto definition = tempo::detail::ComposerAccess::freeze(route);
        auto made = h().standalone([definition] {
            return tempo::detail::ComposerAccess::new_runtime(definition, Policy::Authored);
        });
        if (live_start) made->set_reset(false);
        return made;
    }

    /// warm `command` as robot code does and let the build land.
    static void warm(RouteCommandCore& command) {
        command.warmup_selected();
        command.settle_warmup();
        command.warmup_selected();
    }

    std::unique_ptr<Harness> harness_;
};

TEST_F(WarmProgressTest, ARouteFromItsAuthoredStartPlansEveryLegWhileDisabled) {
    auto route = command(three_legs());
    EXPECT_EQ(route->warm_progress(), WarmCounts{});
    warm(*route);
    EXPECT_EQ(route->warm_progress(), (WarmCounts{3, 3, true}))
        << "the first leg and the two after it";
}

// a later leg whose plan starts where the leg before it ends is asked for once
// that plan lands: the plain warm-up a Setlist runs for its routes each disabled
// loop asks for it, so the route is ready by enable with nothing else reading its
// progress.
TEST_F(WarmProgressTest, TheWarmUpAlonePlansEveryLaterLegByEnable) {
    auto legs = three_legs();
    auto definition = tempo::detail::ComposerAccess::freeze(legs);
    // plans made by the workers, as on a robot, rather than in place
    auto route = h().standalone([definition] {
        auto runtime = tempo::detail::ComposerAccess::new_runtime(definition, Policy::Authored);
        tempo::detail::ComposerAccess::robot_planning(*runtime, 0.0015);
        return runtime;
    });
    route->warmup();
    route->settle_warmup();
    for (int loop = 0; loop < 150; ++loop) {
        route->warmup();
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    EXPECT_EQ(route->warm_progress(), (WarmCounts{3, 3, true}));
}

// the core plans that leg from the route's start pose, as for a first route
TEST_F(WarmProgressTest, ARouteARunReachesAfterAnotherPlansItsFirstLegToo) {
    auto route = command(three_legs(), true);
    warm(*route);
    EXPECT_EQ(route->warm_progress(), (WarmCounts{3, 3, true}));
}

// a Setlist's warm-up plans its first route's legs and its later route's
// legs, the first from the route's start pose; its progress sums its routes'.
TEST_F(WarmProgressTest, ASetlistSumsItsRoutesAndPlansTheLaterRoutesLegs) {
    auto first = three_legs();
    auto second = tempo::Composer::start_at(2, 6, 0);
    second.arrival(tempo::Arrival::Stop());
    second.to(2.0, 9.0);
    second.to(6.0, 9.0);
    auto list = tempo::Setlist::named("Two");
    list.drive(first).drive(second);
    auto definition = tempo::detail::SetlistAccess::freeze(list);
    auto root = std::make_unique<RootRunCore>(
        [this, definition] {
            h().next_root();
            auto assembled = tempo::detail::assemble_tree(
                *definition, h().ops(), [this] { return h().io(); }, h().tree_parts());
            RootRunCore::Compiled compiled;
            compiled.tree = std::make_unique<setlist_test::SharedStep>(std::move(assembled.tree));
            compiled.run = assembled.run;
            compiled.routes = assembled.routes;
            return compiled;
        },
        [this] { return h().t; }, h().scheduler.port());
    EXPECT_EQ(root->warm_progress(), WarmCounts{});
    root->warmup_selected();
    for (RouteCommandCore* route : root->upcoming_routes()) route->settle_warmup();
    root->warmup_selected();
    // the first route's three legs, and the later route's two
    EXPECT_EQ(root->warm_progress(), (WarmCounts{5, 5, true}));
    root.reset();
    h().forget_roots();
}

// a root robot code made for an auto, such as the command a chooser of commands
// holds, starts on the run its auto's pre-planning warmed: it takes the warmed
// root's compiled run and leaves that root its own. Mirrors Java
// TempoAutosChooserTest's command tests.
TEST_F(WarmProgressTest, ARootRobotCodeMadeStartsOnTheRunItsAutosPrePlanningWarmed) {
    auto list = tempo::Setlist::named("Picked");
    list.drive(three_legs());
    auto definition = tempo::detail::SetlistAccess::freeze(list);
    auto make_root = [this, definition] {
        return std::make_unique<RootRunCore>(
            [this, definition] {
                h().next_root();
                auto assembled = tempo::detail::assemble_tree(
                    *definition, h().ops(), [this] { return h().io(); }, h().tree_parts());
                RootRunCore::Compiled compiled;
                compiled.tree =
                    std::make_unique<setlist_test::SharedStep>(std::move(assembled.tree));
                compiled.run = assembled.run;
                compiled.routes = assembled.routes;
                return compiled;
            },
            [this] { return h().t; }, h().scheduler.port());
    };
    auto warmed = make_root();
    auto made = make_root();
    warmed->warmup_selected();
    for (RouteCommandCore* route : warmed->upcoming_routes()) route->settle_warmup();
    warmed->warmup_selected();
    ASSERT_TRUE(warmed->warm_progress().ready);
    const std::vector<RouteCommandCore*> warmed_routes = warmed->upcoming_routes();

    EXPECT_FALSE(warmed->adopt_warmed(*made)) << "a root holding a warm-up keeps it";
    EXPECT_TRUE(made->adopt_warmed(*warmed));
    EXPECT_EQ(made->upcoming_routes(), warmed_routes);
    EXPECT_TRUE(made->warm_progress().ready);
    EXPECT_FALSE(made->adopt_warmed(*warmed)) << "a root holding a warm-up keeps it";

    h().place({2, 2, 0});
    made->initialize();
    ASSERT_EQ(warmed_routes.size(), 1u);
    EXPECT_NE(warmed_routes.front()->runtime(), nullptr);
    made->end(true);
    made.reset();
    warmed.reset();
    h().forget_roots();
}

TEST_F(WarmProgressTest, AnAutoRobotCodeStopsWarmingDropsItsWarmUpAndBuildsItAgain) {
    auto selected = command(three_legs());
    auto other = command(three_legs());
    warm(*selected);
    EXPECT_TRUE(selected->warm_progress().ready);
    // warmed together on each loop, however long the loops take, both keep
    // what they built
    for (int loop = 0; loop < 200; ++loop) {
        selected->warmup_selected();
        other->warmup_selected();
        other->settle_warmup();
    }
    EXPECT_TRUE(selected->warm_progress().ready);
    EXPECT_TRUE(other->warm_progress().ready);
    // the chooser moves to the other auto: the first keeps its warm-up for 50
    // loops, and drops it as the 51st begins
    for (std::uint64_t loop = 0; loop < WarmSelection::kStaleEpochs; ++loop) {
        other->warmup_selected();
    }
    EXPECT_TRUE(selected->warm_progress().ready) << "50 loops unwarmed keep it";
    other->warmup_selected();
    EXPECT_EQ(selected->warm_progress(), WarmCounts{});
    EXPECT_FALSE(selected->has_upcoming());
    EXPECT_TRUE(other->warm_progress().ready);
    // and back: the first builds everything again
    warm(*selected);
    EXPECT_EQ(selected->warm_progress(), (WarmCounts{3, 3, true}));
    // a command destroyed while registered leaves the registry: a later
    // warm-up never drops a destroyed one
    other.reset();
    for (std::uint64_t loop = 0; loop <= 2 * WarmSelection::kStaleEpochs; ++loop) {
        selected->warmup_selected();
    }
}

TEST_F(WarmProgressTest, ACommandWarmedOnceInALoopIsDroppedOnlyAsALoopEnds) {
    auto first = command(three_legs());
    auto second = command(three_legs());
    auto third = command(three_legs());
    warm(*third);
    // a loop warms the first and the second; the third, warmed before, is
    // unwarmed since
    for (std::uint64_t loop = 0; loop <= WarmSelection::kStaleEpochs; ++loop) {
        first->warmup_selected();
        EXPECT_TRUE(third->warm_progress().ready) << "loop " << loop << " began with it kept";
        second->warmup_selected();
    }
    first->warmup_selected();
    EXPECT_EQ(third->warm_progress(), WarmCounts{}) << "dropped as a loop began";
}

TEST_F(WarmProgressTest, AnAutoStartingDropsTheWarmUpOfOneRobotCodeStoppedWarming) {
    auto starting = command(three_legs());
    auto other = command(three_legs());
    warm(*other);
    EXPECT_TRUE(other->warm_progress().ready);
    // the chooser moved to the starting auto a few loops before the start
    warm(*starting);
    for (int loop = 0; loop < 3; ++loop) starting->warmup_selected();
    EXPECT_TRUE(other->warm_progress().ready) << "not stale yet";
    h().place({2, 2, 0});
    starting->initialize();
    ASSERT_NE(starting->runtime(), nullptr);
    EXPECT_EQ(other->warm_progress(), WarmCounts{}) << "its plans ahead stop";
    starting->end(true);
}

// the route commands of a command group robot code built, each warmed on
// every loop
TEST_F(WarmProgressTest, ACommandStartingKeepsTheWarmUpsOfThoseWarmedBesideIt) {
    auto first = command(three_legs());
    auto second = command(three_legs());
    auto third = command(three_legs());
    warm(*first);
    for (int loop = 0; loop < 3; ++loop) {
        first->warmup_selected();
        second->warmup_selected();
        second->settle_warmup();
        third->warmup_selected();
        third->settle_warmup();
    }
    EXPECT_TRUE(second->warm_progress().ready);
    EXPECT_TRUE(third->warm_progress().ready);
    const tempo::TempoAuto* warmed_second = second->upcoming_runtime();
    h().place({2, 2, 0});
    first->initialize();
    ASSERT_NE(first->runtime(), nullptr);
    EXPECT_TRUE(second->warm_progress().ready) << "warmed beside the one that started";
    EXPECT_TRUE(third->warm_progress().ready);
    first->end(true);
    second->initialize();
    EXPECT_EQ(second->runtime(), warmed_second) << "the second starts on its own warm-up";
    EXPECT_TRUE(third->warm_progress().ready);
    second->end(true);
}

// a robot that builds a command per run, as for a button press, warms it once
// and runs it
TEST_F(WarmProgressTest, CommandsMadeWarmedAndRunOnceLeaveTheRegistry) {
    h().place({2, 2, 0});
    std::vector<std::unique_ptr<RouteCommandCore>> kept;
    for (int cycle = 0; cycle < 100; ++cycle) {
        auto fresh = command(three_legs());
        warm(*fresh);
        fresh->initialize();
        fresh->end(true);
        EXPECT_LE(WarmSelection::size_for_testing(), 1u) << "cycle " << cycle;
        // robot code may keep the command; the registry still lets it go
        kept.push_back(std::move(fresh));
    }
    EXPECT_EQ(WarmSelection::size_for_testing(), 0u);
    {
        auto released = command(three_legs());
        warm(*released);
        EXPECT_EQ(WarmSelection::size_for_testing(), 1u);
    }
    EXPECT_EQ(WarmSelection::size_for_testing(), 0u) << "a destroyed command leaves";
}

TEST_F(WarmProgressTest, ARunningAutoKeepsItsRuntimeWhenAnotherIsWarmed) {
    auto running = command(three_legs());
    auto other = command(three_legs());
    warm(*running);
    h().place({2, 2, 0});
    running->initialize();
    ASSERT_NE(running->runtime(), nullptr);
    for (std::uint64_t loop = 0; loop <= 2 * WarmSelection::kStaleEpochs; ++loop) {
        other->warmup_selected();
    }
    EXPECT_NE(running->runtime(), nullptr) << "a running command keeps its runtime";
    EXPECT_FALSE(running->warm_progress().ready) << "a running command reports no warm-up";
    running->end(true);
}

}  // namespace
