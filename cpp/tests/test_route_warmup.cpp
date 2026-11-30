// warm-up while the robot is disabled. A route command builds its runtime and,
// when the route drives from its authored start, its first plan, and the next
// run adopts both. A Setlist root compiles its next run early and prepares every
// route in it, planning ahead the ones that could be the first to start. The
// core adopts a warm plan only at the route's exact authored start, so a warmed
// run drives exactly as a cold one. Mirrors Java WarmupTest and
// CommandSchedulingSemanticsTest and Python test_tempo_command_lifecycle.

#include "internal/AllianceSource.h"
#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "setlist_harness.h"
#include "geometry.h"

namespace {

using Access = tempo::detail::SetlistAccess;
using Phase = tempo::TempoAuto::Phase;
using Policy = tempo::detail::OccurrenceResetPolicy;
using setlist_test::Harness;
using tempo::detail::RootRunCore;
using tempo::detail::RouteCommandCore;
using tempo::detail::RunStepCore;

/// a path from `start` through `targets` that resets odometry to its start.
tempo::Composer path(const Pose2d& start, const std::vector<Translation2d>& targets) {
    auto composer = tempo::Composer::start_at(start).reset_odometry(true);
    for (const auto& target : targets) composer.to(target);
    return composer;
}

void expect_same_poses(const std::vector<tempo::detail::Pose2d>& actual,
                       const std::vector<tempo::detail::Pose2d>& expected) {
    ASSERT_EQ(actual.size(), expected.size());
    for (std::size_t i = 0; i < actual.size(); ++i) {
        EXPECT_NEAR(actual[i].x_m, expected[i].x_m, 1e-12) << "pose " << i;
        EXPECT_NEAR(actual[i].y_m, expected[i].y_m, 1e-12) << "pose " << i;
        EXPECT_NEAR(actual[i].heading_rad, expected[i].heading_rad, 1e-12) << "pose " << i;
    }
}

void expect_same_speeds(const std::vector<tempo::detail::RobotSpeeds>& actual,
                        const std::vector<tempo::detail::RobotSpeeds>& expected) {
    ASSERT_EQ(actual.size(), expected.size());
    for (std::size_t i = 0; i < actual.size(); ++i) {
        EXPECT_NEAR(actual[i].vx_mps, expected[i].vx_mps, 1e-12) << "loop " << i;
        EXPECT_NEAR(actual[i].vy_mps, expected[i].vy_mps, 1e-12) << "loop " << i;
        EXPECT_NEAR(actual[i].omega_rad_ps, expected[i].omega_rad_ps, 1e-12) << "loop " << i;
    }
}

class RouteWarmupTest : public ::testing::Test {
protected:
    void SetUp() override {
        tempo::detail::RobotConfig config;
        config.robot_radius_m = 0.2;
        tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(setlist_test::kPack));
        tempo::Tempo::configure(config);
        tempo::detail::alliance_source_for_testing([this] { return alliance_; });
        harness_ = std::make_unique<Harness>();
    }
    void TearDown() override {
        harness_.reset();
        tempo::Tempo::reset_for_testing();
    }

    Harness& h() { return *harness_; }

    /// a route command over `factory`, as Composer builds one, that records
    /// every speed it commands in `outputs_` and hands each tick to `ticked`.
    std::unique_ptr<RouteCommandCore> route_command(
            RouteCommandCore::RuntimeFactory factory,
            std::function<void(tempo::TempoAuto&, const tempo::detail::RobotSpeeds&, double)> ticked =
                {}) {
        tempo::detail::HookPolicy hooks;
        hooks.scheduler = h().scheduler.port();
        tempo::detail::RouteIo io = h().io();
        io.output = [this, inner = io.output](const tempo::detail::RobotSpeeds& speeds) {
            outputs_.push_back(speeds);
            inner(speeds);
        };
        io.ticked = std::move(ticked);
        return std::make_unique<RouteCommandCore>(std::move(factory), std::move(io), h().ops(),
                                                  std::move(hooks));
    }

    /// up to `count` loops of a started route command, as the scheduler runs it directly.
    void loops(RouteCommandCore& command, int count) {
        h().scheduler.direct = true;
        for (int i = 0; i < count && !command.is_finished(); ++i) {
            h().scheduler.begin_loop();
            command.execute();
            h().scheduler.loop();
            h().advance();
        }
        h().scheduler.direct = false;
    }

    /// the root a Setlist hands out, over the harness's stand-in parts, counting
    /// in `compiles` how many runs it compiled. Each run's leaves are kept in
    /// `h().latest_root`, which holds them alive after the root ends.
    std::unique_ptr<RootRunCore> root(tempo::Setlist& list, int* compiles = nullptr) {
        auto definition = Access::freeze(list);
        return std::make_unique<RootRunCore>(
            [this, definition, compiles] {
                if (compiles != nullptr) ++*compiles;
                h().next_root();
                auto assembled = tempo::detail::assemble_tree(
                    *definition, h().ops(), [this] { return h().io(); }, h().tree_parts());
                h().latest_root.run = assembled.run;
                RootRunCore::Compiled compiled;
                compiled.tree = std::make_unique<setlist_test::SharedStep>(std::move(assembled.tree));
                compiled.run = assembled.run;
                compiled.routes = assembled.routes;
                return compiled;
            },
            [this] { return h().t; }, h().scheduler.port());
    }

    /// the route step of the latest compiled run's route leaf `index`.
    RunStepCore& route_step(std::size_t index) {
        auto* step = Harness::connecting_step(
            *h().latest_root.steps.at(h().latest_root.routes.at(index)));
        EXPECT_NE(step, nullptr);
        return *step;
    }

    /// what the harness recorded, cleared for a second run from the same clock.
    void restart_at(double x, double y, double heading) { restart_at(Pose2d{x, y, heading}); }
    void restart_at(const Pose2d& pose) {
        h().ticks.clear();
        h().resets.clear();
        h().t = 100.0;
        h().place(pose);
        outputs_.clear();
    }

    tempo::Alliance alliance_ = tempo::Alliance::Blue;
    std::vector<tempo::detail::RobotSpeeds> outputs_;
    std::unique_ptr<Harness> harness_;
};

// a robot runtime negotiates its route's junctions on a worker, so the warmup
// that builds it may warm nothing yet: a warmup after the negotiation lands takes
// the first plan, and a warmed runtime keeps it. Mirrors Java
// aLaterWarmupTakesTheFirstPlanOnceTheJunctionsLand and Python
// test_a_later_warmup_takes_the_first_plan_once_the_junctions_land.
TEST_F(RouteWarmupTest, ALaterWarmupTakesTheFirstPlanOnceTheJunctionsLand) {
    auto route = tempo::Composer::start_at(2, 2, 0).reset_odometry(true);
    route.to(5, 2).limits(2.0, 2.0, 3.0);
    route.to(8, 4);
    auto definition = tempo::detail::ComposerAccess::freeze(route);
    auto command = route_command([definition] {
        auto runtime = tempo::detail::ComposerAccess::new_runtime(definition, Policy::Authored);
        tempo::detail::ComposerAccess::robot_planning(*runtime, 0.0);
        return runtime;
    });
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(30);
    while (std::chrono::steady_clock::now() < deadline) {
        command->warmup();
        const tempo::TempoAuto* built = command->upcoming_runtime();
        if (built != nullptr && !GA::planned_poses(*built, 16).empty()) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    const tempo::TempoAuto* built = command->upcoming_runtime();
    ASSERT_NE(built, nullptr) << "the warmup built no runtime";
    ASSERT_FALSE(GA::planned_poses(*built, 16).empty()) << "no warmup took the first plan";
    for (int i = 0; i < 4; ++i) command->warmup();
    EXPECT_EQ(command->upcoming_runtime(), built) << "a warmup rebuilt a runtime it had";
    EXPECT_FALSE(GA::planned_poses(*built, 16).empty()) << "a warmup dropped the first plan";
}

// an alliance source robot code installs after composing its autos decides their
// frame: a route reads the source as it warms up and as its run starts, never the
// one installed when it was composed. Mirrors Java SetlistRouteTest
// anAllianceSourceInstalledAfterComposingDecidesTheFrame and Python
// test_an_alliance_source_installed_after_composing_decides_the_frame.
TEST_F(RouteWarmupTest, AnAllianceSourceInstalledAfterComposingDecidesTheFrame) {
    auto route = path({2, 2, 0}, {{5, 2}});
    auto definition = tempo::detail::ComposerAccess::freeze(route);
    auto command = route_command([definition] {
        return tempo::detail::ComposerAccess::new_runtime(definition, Policy::Authored);
    });
    tempo::detail::alliance_source_for_testing([] { return tempo::Alliance::Red; });
    command->warmup();
    const tempo::TempoAuto* warmed = command->upcoming_runtime();
    ASSERT_NE(warmed, nullptr) << "the warmup built no runtime";
    ASSERT_TRUE(warmed->runtime_alliance().has_value());
    EXPECT_EQ(*warmed->runtime_alliance(), tempo::Alliance::Red);
    EXPECT_TRUE(warmed->is_flipped()) << "a blue route on the red alliance runs mirrored";

    // the source answers blue by the time the auto starts: the run drives unmirrored.
    tempo::detail::alliance_source_for_testing([] { return tempo::Alliance::Blue; });
    restart_at(2, 2, 0);
    command->initialize();
    ASSERT_NE(command->runtime(), nullptr);
    ASSERT_TRUE(command->runtime()->runtime_alliance().has_value());
    EXPECT_EQ(*command->runtime()->runtime_alliance(), tempo::Alliance::Blue);
    EXPECT_FALSE(command->runtime()->is_flipped());
    loops(*command, 400);
    EXPECT_TRUE(command->is_finished());
    command->end(false);
}

// Python test_a_warmed_run_takes_no_first_plan_on_enable, and Java WarmupTest:
// warmup() builds the runtime and its first plan once, the run adopts both, and
// the robot is commanded exactly what a cold run commands.
TEST_F(RouteWarmupTest, AWarmedRunDrivesTheRuntimeAndFirstPlanTheWarmupBuilt) {
    auto route = path({2, 2, 0}, {{5, 2}});
    auto definition = tempo::detail::ComposerAccess::freeze(route);
    int builds = 0;
    auto factory = [definition, &builds] {
        ++builds;
        return tempo::detail::ComposerAccess::new_runtime(definition, Policy::Authored);
    };

    restart_at(0.5, 0.5, 0);
    auto cold = route_command(factory);
    cold->initialize();
    EXPECT_TRUE(GA::planned_poses(*cold->runtime(), 16).empty())
        << "a cold run takes its first plan on its first tick";
    loops(*cold, 60);
    const std::vector<tempo::detail::RobotSpeeds> cold_outputs = outputs_;
    cold->end(true);

    restart_at(0.5, 0.5, 0);
    builds = 0;
    auto warm = route_command(factory);
    warm->warmup();
    warm->settle_warmup();
    EXPECT_EQ(builds, 1);
    ASSERT_TRUE(warm->has_upcoming());
    const tempo::TempoAuto* built = warm->upcoming_runtime();
    EXPECT_EQ(built->phase(), Phase::NotStarted);
    const auto warm_plan = GA::planned_poses(*built, 16);
    ASSERT_FALSE(warm_plan.empty()) << "the first plan is taken while disabled";
    EXPECT_NEAR(warm_plan.front().x_m, 2.0, 1e-12);
    EXPECT_NEAR(warm_plan.front().y_m, 2.0, 1e-12);
    for (int i = 0; i < 3; ++i) warm->warmup();
    EXPECT_EQ(builds, 1) << "a warm runtime for the live alliance is kept";
    EXPECT_EQ(warm->upcoming_runtime(), built);
    EXPECT_TRUE(h().resets.empty()) << "warming never moves odometry";

    warm->initialize();
    EXPECT_EQ(builds, 1) << "the run built a runtime of its own";
    EXPECT_FALSE(warm->has_upcoming());
    EXPECT_EQ(warm->runtime(), built);
    ASSERT_EQ(h().resets.size(), 1u);
    EXPECT_NEAR(h().resets.front().x_m, 2.0, 1e-12);
    // before its first tick the run already holds the plan taken while disabled.
    EXPECT_EQ(warm->runtime()->phase(), Phase::NotStarted);
    expect_same_poses(GA::planned_poses(*warm->runtime(), 16), warm_plan);
    loops(*warm, 1);
    EXPECT_EQ(warm->runtime()->phase(), Phase::Driving);
    expect_same_poses(GA::planned_poses(*warm->runtime(), 16), warm_plan);
    loops(*warm, 59);
    expect_same_speeds(outputs_, cold_outputs);
    warm->end(true);
}

// the core adopts a warm first plan only at the route's authored start. A route
// warmed as its auto's first that starts where another left the robot plans
// from there instead, and drives as a cold run from there does.
TEST_F(RouteWarmupTest, ARouteStartedAwayFromItsAuthoredStartPlansFromWhereTheRobotIs) {
    auto route = path({2, 2, 0}, {{5, 2}});
    auto definition = tempo::detail::ComposerAccess::freeze(route);
    auto factory = [definition] {
        return tempo::detail::ComposerAccess::new_runtime(definition, Policy::Authored);
    };
    const Pose2d away{2.3, 2.4, 0.1};

    restart_at(away);
    auto cold = route_command(factory);
    cold->set_reset(false);
    cold->initialize();
    loops(*cold, 40);
    const std::vector<tempo::detail::RobotSpeeds> cold_outputs = outputs_;
    cold->end(true);

    restart_at(away);
    auto warm = route_command(factory);
    warm->warmup();
    ASSERT_TRUE(warm->has_upcoming());
    const auto warm_plan = GA::planned_poses(*warm->upcoming_runtime(), 16);
    ASSERT_FALSE(warm_plan.empty());
    // as a Setlist route learns, when its drive starts, that it is not the first.
    warm->set_reset(false);
    warm->initialize();
    EXPECT_TRUE(h().resets.empty());
    loops(*warm, 1);
    const auto plan = GA::planned_poses(*warm->runtime(), 16);
    ASSERT_FALSE(plan.empty());
    EXPECT_NEAR(plan.front().x_m, away.x_m, 1e-12) << "the warm plan from the authored start ran";
    EXPECT_NEAR(plan.front().y_m, away.y_m, 1e-12) << "the warm plan from the authored start ran";
    loops(*warm, 39);
    expect_same_speeds(outputs_, cold_outputs);
    warm->end(true);
}

// Python test_a_warm_runtime_for_a_stale_alliance_is_discarded: a runtime warmed
// for the other alliance is rebuilt by the next warmup, and never driven.
TEST_F(RouteWarmupTest, ARuntimeWarmedForAnAllianceThatChangedIsRebuiltNotDriven) {
    auto route = path({2, 2, 0}, {{5, 2}});
    auto definition = tempo::detail::ComposerAccess::freeze(route);
    int builds = 0;
    auto command = route_command([definition, &builds] {
        ++builds;
        return tempo::detail::ComposerAccess::new_runtime(definition, Policy::Authored);
    });
    command->warmup();
    command->settle_warmup();
    ASSERT_EQ(builds, 1);
    alliance_ = tempo::Alliance::Red;
    EXPECT_FALSE(command->upcoming_runtime()->warm_consistent());

    const std::string console = setlist_test::capture_stderr([&] {
        command->warmup();
        command->settle_warmup();
    });
    EXPECT_EQ(builds, 2);
    EXPECT_NE(console.find("[Tempo] warm runtime discarded: resolved alliance changed"),
              std::string::npos) << console;
    EXPECT_TRUE(command->upcoming_runtime()->warm_consistent());
    EXPECT_TRUE(command->upcoming_runtime()->is_flipped());

    alliance_ = tempo::Alliance::Blue;
    command->initialize();
    EXPECT_EQ(builds, 3) << "the runtime warmed for red was driven on blue";
    EXPECT_EQ(command->runtime()->runtime_alliance(), tempo::Alliance::Blue);
    ASSERT_EQ(h().resets.size(), 1u);
    EXPECT_NEAR(h().resets.front().x_m, 2.0, 1e-12);
    command->end(true);
}

// a route command that runs inside a larger command is not scheduled itself,
// and a warmup then leaves its run alone: the route driving now builds no
// second runtime behind it. Once the run has ended, a warmup builds the next.
TEST_F(RouteWarmupTest, ARouteCommandRunningInsideALargerCommandIgnoresAWarmup) {
    auto route = path({2, 2, 0}, {{8, 2}});
    auto definition = tempo::detail::ComposerAccess::freeze(route);
    int builds = 0;
    auto command = route_command([definition, &builds] {
        ++builds;
        return tempo::detail::ComposerAccess::new_runtime(definition, Policy::Authored);
    });
    restart_at(0.5, 0.5, 0);
    bool built = false;
    EXPECT_FALSE(h().run(*command, 0, 0.5, [&] {
        command->warmup();
        built = built || command->has_upcoming();
    }, false));
    EXPECT_FALSE(built) << "a warmup built a runtime behind the route driving now";
    EXPECT_EQ(builds, 1);
    command->warmup();
    EXPECT_TRUE(command->has_upcoming()) << "a warmup after the run ended built nothing";
    EXPECT_EQ(builds, 2);
}

// a nested Setlist's routes are the auto's routes: a warmup builds each one's
// runtime, plans ahead the one that may start first, and the run adopts both.
TEST_F(RouteWarmupTest, AWarmupReachesTheRoutesOfANestedSetlist) {
    auto first = path({2, 2, 0}, {{5, 2}});
    auto second = path({5, 2, 0}, {{5, 5}});
    auto inner = tempo::Setlist::named("inner");
    inner.drive(first).drive(second);
    auto outer = tempo::Setlist::named("outer");
    outer.then(inner);
    auto auto_root = root(outer);
    auto_root->warmup();
    const std::vector<RouteCommandCore*> routes = auto_root->upcoming_routes();
    ASSERT_EQ(routes.size(), 2u);
    ASSERT_TRUE(routes[0]->has_upcoming());
    ASSERT_TRUE(routes[1]->has_upcoming());
    const tempo::TempoAuto* first_built = routes[0]->upcoming_runtime();
    const tempo::TempoAuto* second_built = routes[1]->upcoming_runtime();
    EXPECT_FALSE(GA::planned_poses(*first_built, 16).empty());
    EXPECT_FALSE(GA::planned_poses(*second_built, 16).empty());

    restart_at(0.5, 0.5, 0);
    RunStepCore& opening = route_step(0);
    RunStepCore& later = route_step(1);
    std::optional<bool> first_adopted;
    std::optional<bool> second_adopted;
    ASSERT_TRUE(h().run(*auto_root, 0, 30.0, [&] {
        if (!first_adopted && opening.route_started()) {
            first_adopted = opening.route().runtime() == first_built;
        }
        if (!second_adopted && later.route_started()) {
            second_adopted = later.route().runtime() == second_built;
        }
    }));
    EXPECT_EQ(first_adopted, std::optional<bool>(true));
    EXPECT_EQ(second_adopted, std::optional<bool>(true));
    EXPECT_NEAR(h().pose().y_m, 5.0, 0.1);
}

// a warmup compiles the next run once and builds each route's runtime once; the
// next initialize runs that tree, and the run after it compiles fresh.
TEST_F(RouteWarmupTest, ARootWarmsOnceAndItsNextRunIsTheTreeItCompiled) {
    auto first = path({2, 2, 0}, {{5, 2}});
    auto second = path({5, 2, 0}, {{5, 5}});
    auto list = tempo::Setlist::named("warm once");
    list.drive(first).drive(second);
    int compiles = 0;
    auto auto_root = root(list, &compiles);

    auto_root->warmup();
    EXPECT_EQ(compiles, 1);
    ASSERT_TRUE(auto_root->has_upcoming());
    const std::vector<RouteCommandCore*> routes = auto_root->upcoming_routes();
    ASSERT_EQ(routes.size(), 2u);
    ASSERT_TRUE(routes[0]->has_upcoming());
    ASSERT_TRUE(routes[1]->has_upcoming());
    const tempo::TempoAuto* first_built = routes[0]->upcoming_runtime();
    const tempo::TempoAuto* second_built = routes[1]->upcoming_runtime();
    const auto warm_plan = GA::planned_poses(*first_built, 16);
    EXPECT_FALSE(warm_plan.empty()) << "the auto's first route plans ahead";
    EXPECT_FALSE(GA::planned_poses(*second_built, 16).empty())
        << "a later route with a start pose plans its first leg ahead too";

    const std::string console = setlist_test::capture_stderr([&] {
        for (int i = 0; i < 5; ++i) auto_root->warmup();
    });
    EXPECT_EQ(console, "");
    EXPECT_EQ(compiles, 1);
    EXPECT_EQ(auto_root->upcoming_routes(), routes);
    EXPECT_EQ(routes[0]->upcoming_runtime(), first_built);
    EXPECT_EQ(routes[1]->upcoming_runtime(), second_built);

    h().place({0.5, 0.5, 0});
    h().scheduler.direct = true;
    auto_root->initialize();
    EXPECT_EQ(compiles, 1) << "the run compiled a tree of its own";
    EXPECT_FALSE(auto_root->has_upcoming());
    ASSERT_TRUE(route_step(0).route_started());
    EXPECT_EQ(route_step(0).route().runtime(), first_built);
    EXPECT_EQ(route_step(0).route().runtime()->phase(), Phase::NotStarted);
    expect_same_poses(GA::planned_poses(*route_step(0).route().runtime(), 16), warm_plan);
    // a warmup while the run is live leaves the run alone and compiles nothing.
    auto_root->warmup();
    EXPECT_EQ(compiles, 1);
    EXPECT_FALSE(auto_root->has_upcoming());
    auto_root->end(true);
    h().scheduler.direct = false;

    EXPECT_EQ(compiles, 2) << "a run's end compiles the next run ahead";
    EXPECT_TRUE(auto_root->has_upcoming());

    ASSERT_TRUE(h().run(*auto_root, 0, 20.0));
    EXPECT_EQ(compiles, 3) << "the run adopted the tree compiled ahead, and its end compiled the next";
}

// the when/otherwise before any route could start either side first, so both
// plan ahead. The side the check passes over is closed when the auto ends, and
// the route after the branch starts from the runtime the warmup built for it.
TEST_F(RouteWarmupTest, AWarmBranchFirstStepPlansBothSidesAndClosesTheOneNotTaken) {
    for (const bool pick : {true, false}) {
        auto yes = path({2, 2, 0}, {{4, 2}});
        auto no = path({2, 6, 0}, {{4, 6}});
        auto after = path({4, 4, 0}, {{6, 4}});
        auto list = tempo::Setlist::named("branch first");
        list.when([pick] { return pick; }, yes).otherwise(no).drive(after);
        auto auto_root = root(list);
        auto_root->warmup();
        const std::vector<RouteCommandCore*> routes = auto_root->upcoming_routes();
        ASSERT_EQ(routes.size(), 3u);
        EXPECT_FALSE(GA::planned_poses(*routes[0]->upcoming_runtime(), 16).empty()) << pick;
        EXPECT_FALSE(GA::planned_poses(*routes[1]->upcoming_runtime(), 16).empty()) << pick;
        ASSERT_TRUE(routes[2]->has_upcoming());
        EXPECT_FALSE(GA::planned_poses(*routes[2]->upcoming_runtime(), 16).empty()) << pick;
        const tempo::TempoAuto* after_built = routes[2]->upcoming_runtime();

        restart_at(0.5, 0.5, 0);
        RunStepCore& taken = route_step(pick ? 0 : 1);
        RunStepCore& passed_over = route_step(pick ? 1 : 0);
        RunStepCore& later = route_step(2);
        bool after_kept = true;
        std::optional<bool> after_adopted;
        ASSERT_TRUE(h().run(*auto_root, 0, 30.0, [&] {
            if (!later.route_started()) {
                after_kept = after_kept && later.route().upcoming_runtime() == after_built;
            } else if (!after_adopted) {
                after_adopted = later.route().runtime() == after_built;
            }
        }));
        EXPECT_TRUE(after_kept) << "the route after the branch built a second runtime";
        EXPECT_EQ(after_adopted, std::optional<bool>(true));
        EXPECT_TRUE(taken.route_started());
        EXPECT_FALSE(passed_over.route_started());
        EXPECT_FALSE(passed_over.route().has_upcoming())
            << "the runtime warmed for the side not taken was left open";
        EXPECT_TRUE(later.route_started());
        ASSERT_EQ(h().resets.size(), 1u) << "only the auto's first route localizes";
        EXPECT_NEAR(h().resets.front().y_m, pick ? 2.0 : 6.0, 1e-12);
        EXPECT_NEAR(h().pose().x_m, 6.0, 0.1);
        EXPECT_NEAR(h().pose().y_m, 4.0, 0.1);
    }
}

// a route that could have been first but starts second, where the route before
// it left the robot, drops the plan it warmed and plans from there; the whole
// auto drives exactly as the same auto run cold.
TEST_F(RouteWarmupTest, AWarmedRootDrivesExactlyAsAColdOne) {
    auto run_auto = [this](bool warm) {
        // the drive to `second`'s start turns back on `first`, and `second`
        // back on that drive: reversals, so the robot stops at each
        auto first = path({4, 4, 0}, {{4, 2}});
        auto second = path({4, 2.5, 0}, {{4, 0.5}});
        auto list = tempo::Setlist::named("warm or cold");
        // with no otherwise, the check that picks nothing leaves `second` first.
        list.when([] { return true; }, first).drive(second);
        auto auto_root = root(list);
        std::vector<tempo::detail::Pose2d> second_warm_plan;
        if (warm) {
            auto_root->warmup();
            second_warm_plan = GA::planned_poses(
                *auto_root->upcoming_routes().at(1)->upcoming_runtime(), 16);
            EXPECT_FALSE(second_warm_plan.empty()) << "the second route could be first";
        }
        restart_at(0.5, 0.5, 0);
        // compiled by the warmup, or by the run's initialize.
        RunStepCore* later = warm ? &route_step(1) : nullptr;
        // the pose the route's first tick read, and the plan that tick drove.
        std::optional<Pose2d> ticked_at;
        std::vector<tempo::detail::Pose2d> first_plan;
        EXPECT_TRUE(h().run(*auto_root, 0, 30.0, [&] {
            if (later == nullptr) later = &route_step(1);
            const tempo::TempoAuto* runtime = later->route().runtime();
            if (!later->route_started() || runtime == nullptr || ticked_at) return;
            if (runtime->phase() == Phase::NotStarted) return;
            ticked_at = h().pose();
            first_plan = GA::planned_poses(*runtime, 16);
        }));
        EXPECT_TRUE(later != nullptr && later->connected())
            << "the route did not start away from its start";
        EXPECT_TRUE(ticked_at.has_value());
        EXPECT_FALSE(first_plan.empty());
        if (warm && ticked_at && !first_plan.empty()) {
            EXPECT_TRUE(ticked_at->x_m != 4.0 || ticked_at->y_m != 2.5)
                << "the robot stood exactly on the authored start";
            EXPECT_NEAR(first_plan.front().x_m, ticked_at->x_m, 1e-9)
                << "the plan warmed from the authored start drove";
            EXPECT_NEAR(first_plan.front().y_m, ticked_at->y_m, 1e-9)
                << "the plan warmed from the authored start drove";
        }
        return h().ticks;
    };
    const std::vector<Harness::Tick> cold = run_auto(false);
    const std::vector<Harness::Tick> warm = run_auto(true);
    ASSERT_EQ(warm.size(), cold.size());
    for (std::size_t i = 0; i < warm.size(); ++i) {
        EXPECT_EQ(warm[i].step, cold[i].step);
        EXPECT_EQ(warm[i].connecting, cold[i].connecting) << "loop " << i;
        EXPECT_NEAR(warm[i].speeds.vx_mps, cold[i].speeds.vx_mps, 1e-12) << "loop " << i;
        EXPECT_NEAR(warm[i].speeds.vy_mps, cold[i].speeds.vy_mps, 1e-12) << "loop " << i;
        EXPECT_NEAR(warm[i].speeds.omega_rad_ps, cold[i].speeds.omega_rad_ps, 1e-12)
            << "loop " << i;
    }
}

// Java anInterruptedAutoClosesTheRuntimesWarmedForRoutesThatNeverRan.
TEST_F(RouteWarmupTest, AnInterruptedWarmedAutoClosesTheRuntimesOfRoutesThatNeverRan) {
    auto first = path({2, 2, 0}, {{8, 2}});
    auto second = path({8, 2, 0}, {{8, 5}});
    auto list = tempo::Setlist::named("interrupted");
    list.drive(first).drive(second);
    auto auto_root = root(list);
    auto_root->warmup();
    ASSERT_TRUE(auto_root->upcoming_routes().at(1)->has_upcoming());
    restart_at(0.5, 0.5, 0);
    RunStepCore& later = route_step(1);
    EXPECT_FALSE(h().run(*auto_root, 0, 0.5));
    EXPECT_FALSE(later.route_started()) << "half a second of a six-meter route does not finish it";
    EXPECT_FALSE(later.route().has_upcoming()) << "the runtime warmed for the route was left open";
}

// a root warmed and destroyed without running frees what it built, and one
// whose Setlist and paths are gone runs the tree it compiled. The asan. run of
// this suite fails on a leak or a read of freed memory.
TEST_F(RouteWarmupTest, AWarmedRootOutlivesItsSetlistAndFreesWhatItBuiltUnused) {
    {
        auto first = path({2, 2, 0}, {{5, 2}});
        auto list = tempo::Setlist::named("never run");
        list.drive(first).drive(path({5, 2, 0}, {{5, 5}}));
        auto auto_root = root(list);
        auto_root->warmup();
        ASSERT_TRUE(auto_root->has_upcoming());
    }
    h().forget_roots();

    std::unique_ptr<RootRunCore> auto_root;
    {
        auto first = path({2, 2, 0}, {{5, 2}});
        auto list = tempo::Setlist::named("authoring gone");
        list.drive(first);
        auto_root = root(list);
        auto_root->warmup();
    }
    restart_at(0.5, 0.5, 0);
    ASSERT_TRUE(h().run(*auto_root, 0, 20.0));
    EXPECT_NEAR(h().pose().x_m, 5.0, 0.1);
    auto_root.reset();
    h().forget_roots();
}


/// the route command's lifecycle under a tick that throws, over the same
/// harness. Mirrors Python test_tempo_command_lifecycle and Java
/// TempoCommand.execute.
class RouteCommandTest : public RouteWarmupTest {};

struct SensorUnplugged : std::runtime_error {
    using std::runtime_error::runtime_error;
};

// an end_when predicate is robot code outside the tick fault set: when it
// throws, execute() ends the command, stopping the chassis, and throws the same
// error, as Java's TempoCommand rethrows it and Python's execute() raises it.
TEST_F(RouteCommandTest, AThrowingEndWhenEndsTheCommandAtRestAndReachesTheCaller) {
    bool broken = false;
    auto route = path({2, 2, 0}, {{8, 2}});
    route.end_when([&broken] {
        if (broken) throw SensorUnplugged("beam break read failed");
        return false;
    });
    auto definition = tempo::detail::ComposerAccess::freeze(route);
    auto command = route_command([definition] {
        return tempo::detail::ComposerAccess::new_runtime(definition, Policy::Authored);
    });
    restart_at(2, 2, 0);
    command->initialize();
    loops(*command, 5);
    ASSERT_FALSE(outputs_.empty());
    EXPECT_NE(outputs_.back().vx_mps, 0.0) << "the leg must be driving";
    ASSERT_FALSE(command->is_finished());

    broken = true;
    EXPECT_THROW(
        {
            try {
                command->execute();
            } catch (const SensorUnplugged& error) {
                EXPECT_STREQ(error.what(), "beam break read failed");
                throw;
            }
        },
        SensorUnplugged);
    const tempo::detail::RobotSpeeds stopped = outputs_.back();
    EXPECT_EQ(stopped.vx_mps, 0.0);
    EXPECT_EQ(stopped.vy_mps, 0.0);
    EXPECT_EQ(stopped.omega_rad_ps, 0.0);
    EXPECT_TRUE(command->is_finished()) << "the command ended its route";
    EXPECT_EQ(command->runtime(), nullptr) << "the ended route released its runtime";
}

// a custom controller that throws is a tick fault: the run ends at rest with
// the reason kept on the auto, and execute() returns normally.
TEST_F(RouteCommandTest, AThrowingControllerEndsTheRunAsATickFault) {
    tempo::PathFollower follower = [](const tempo::ControlContext&) -> ChassisSpeeds {
        throw std::runtime_error("compute failure");
    };
    auto route = path({2, 2, 0}, {{8, 2}});
    route.control(tempo::Control::custom(follower));
    auto definition = tempo::detail::ComposerAccess::freeze(route);
    std::optional<std::string> fault;
    auto command = route_command(
        [definition] {
            return tempo::detail::ComposerAccess::new_runtime(definition, Policy::Authored);
        },
        [&fault](tempo::TempoAuto& route, const tempo::detail::RobotSpeeds&, double) {
            fault = route.tick_fault();
        });
    restart_at(2, 2, 0);
    command->initialize();
    h().scheduler.direct = true;
    EXPECT_NO_THROW(command->execute());
    h().scheduler.direct = false;
    ASSERT_TRUE(fault.has_value()) << "the tick latched no fault";
    EXPECT_NE(fault->find("compute failure"), std::string::npos) << *fault;
    ASSERT_FALSE(outputs_.empty());
    EXPECT_EQ(outputs_.back().vx_mps, 0.0);
    EXPECT_EQ(outputs_.back().vy_mps, 0.0);
    EXPECT_EQ(outputs_.back().omega_rad_ps, 0.0);
    EXPECT_TRUE(command->is_finished());
    command->end(false);
}

}  // namespace
