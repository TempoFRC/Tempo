// a route command's start, as tests/fixtures/api/routeStart.json words it for
// every binding: registered autos build their routes' runtimes ahead of their
// runs, once, and a start adopts one only on the same pack and the same route
// (on a route with no start pose, the same route inputs); a start whose build
// fails twice fails the drive at rest with the fixture's line and the first
// leg's run_on_failure; a start that holds past startHeldAfterS says so once;
// and on a roboRIO a robot loop that is not at real-time priority hears of it
// once after Tempo is configured. Mirrors Java RouteStartTest and Python
// test_route_start.

#include "internal/AllianceSource.h"
#include <gtest/gtest.h>

#include "console_capture.h"

#include <algorithm>
#include <cmath>
#include <chrono>
#include <condition_variable>
#include <fstream>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include <nlohmann/json.hpp>

#include "internal/AutoRegistry.h"
#include "internal/Background.h"
#include "internal/DirectRuns.h"
#include "internal/DirectScheduler.h"
#include "internal/LoopPriority.h"
#include "internal/PlanningMode.h"
#include "internal/RouteSteps.h"
#include "internal/SetlistAccess.h"
#include "setlist_harness.h"
#include "tempo/TempoAutos.h"
#include "geometry.h"

namespace {

using json = nlohmann::json;
using setlist_test::Harness;
using tempo::detail::ComposerAccess;
using tempo::detail::RootRunCore;
using tempo::detail::RouteCommandCore;
using tempo::detail::SetlistAccess;
using Policy = tempo::detail::OccurrenceResetPolicy;
using Clock = std::chrono::steady_clock;

json fixture() {
    std::ifstream file(std::string(TEMPO_REPO_ROOT) + "/tests/fixtures/api/routeStart.json");
    EXPECT_TRUE(file.good()) << "tests/fixtures/api/routeStart.json is missing";
    return json::parse(file);
}

std::size_t count(const std::string& text, const std::string& line) {
    std::size_t found = 0;
    for (std::size_t at = text.find(line); at != std::string::npos;
         at = text.find(line, at + line.size())) {
        ++found;
    }
    return found;
}

/// a latch a build waits at until a test opens it.
class Gate {
public:
    void open() {
        {
            std::lock_guard lock(mutex_);
            open_ = true;
        }
        changed_.notify_all();
    }
    void pass() {
        std::unique_lock lock(mutex_);
        changed_.wait_for(lock, std::chrono::seconds(10), [this] { return open_; });
    }

private:
    std::mutex mutex_;
    std::condition_variable changed_;
    bool open_ = false;
};

template <typename Condition>
void await(Condition condition) {
    const auto deadline = Clock::now() + std::chrono::seconds(10);
    while (!condition() && Clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    ASSERT_TRUE(condition());
}

class RouteStartTest : public ::testing::Test {
protected:
    void SetUp() override {
        table_ = fixture();
        // a robot's loop never waits for builds, so its autos build ahead
        tempo::detail::set_on_real_robot(true);
        config_.robot_radius_m = 0.2;
        tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(setlist_test::kPack));
        tempo::Tempo::configure(config_);
        tempo::detail::alliance_source_for_testing([] { return tempo::Alliance::Blue; });
        harness_ = std::make_unique<Harness>();
        tempo::detail::reset_command_ops_for_testing();
        const tempo::detail::RouteIo io = harness_->io();
        drive_with(io);
        tempo::detail::set_drive_clock_for_testing(io.clock);
    }
    void TearDown() override {
        gate_->open();
        tempo::detail::reset_direct_scheduler_for_testing();
        tempo::Tempo::reset_for_testing();
        harness_.reset();
        tempo::detail::reset_command_ops_for_testing();
        tempo::detail::set_on_real_robot(false);
        tempo::detail::reset_loop_priority_for_testing();
        tempo::detail::install_loop_priority_check(nullptr);
        tempo::detail::fail_builds_for_testing(nullptr);
    }

    Harness& h() { return *harness_; }

    static tempo::Composer one_leg(double y, const char* name = nullptr) {
        auto route = name ? tempo::Composer::named(name).start_at(2, y, 0)
                          : tempo::Composer::start_at(2, y, 0);
        route.reset_odometry(true);
        route.to(6.0, y);
        return route;
    }

    static RootRunCore* direct_root(tempo::Setlist& setlist) {
        return tempo::detail::direct_root_for_testing(*SetlistAccess::direct_auto(setlist));
    }

    std::string text(const std::string& key) const {
        return table_["messages"][key].get<std::string>();
    }

    json table_;
    tempo::detail::RobotConfig config_;
    std::shared_ptr<Gate> gate_ = std::make_shared<Gate>();
    std::unique_ptr<Harness> harness_;
};

TEST_F(RouteStartTest, AJoinHeldForTheNextRuntimeBrakesFromTheMotionLeft) {
    const auto io = h().io();
    tempo::Tempo::configure(
        [read = io.pose] { return tempo_test::Pose2d(read()); },
        [reset = io.reset_pose](const tempo_test::Pose2d& at) { reset(at); },
        &tempo_test::no_measured_speeds,
        [out = io.output](const tempo_test::ChassisSpeeds& speeds) { out(speeds); },
        config_);
    tempo::detail::set_drive_clock_for_testing(io.clock);
    auto held = tempo::Setlist::named("held from a flow").drive(
        tempo::Composer::start_at(2, 2, 0).limits(5, 1, 1).to(6, 2));
    SetlistAccess::freeze(held);
    auto* route = direct_root(held)->upcoming_routes().front();
    // nothing measured and nothing sent: the route before left 1 m/s
    route->hold_for_join(std::array<double, 5>{1.0, 0.0, 0.0, 0.25, 1.0});
    EXPECT_NEAR(h().speeds().vx_mps, 0.98, 1e-9);
    route->discard_upcoming();
}

TEST_F(RouteStartTest, ABuildWaitKeepsTheZeroSentByTheCompletedRoute) {
    const auto io = h().io();
    tempo::Tempo::configure(
        [read = io.pose] { return tempo_test::Pose2d(read()); },
        [reset = io.reset_pose](const tempo_test::Pose2d& at) { reset(at); },
        [] { return tempo_test::ChassisSpeeds{0.3, 0, 0}; },
        [out = io.output](const tempo_test::ChassisSpeeds& speeds) { out(speeds); },
        config_);
    tempo::detail::set_drive_clock_for_testing(io.clock);
    auto first = tempo::Setlist::named("completed").drive(
        tempo::Composer::start_at(2, 2, 0).limits(5, 1, 1).to(6, 2));
    SetlistAccess::freeze(first);
    auto* a = direct_root(first)->upcoming_routes().front();
    a->hold_for_join();
    EXPECT_NEAR(h().speeds().vx_mps, 0.28, 1e-9);
    a->end(false);
    EXPECT_EQ(h().speeds().vx_mps, 0.0);
    auto second = tempo::Setlist::named("held after zero").drive(
        tempo::Composer::start_at(2, 2, 0).limits(5, 1, 1).to(6, 2));
    SetlistAccess::freeze(second);
    auto* b = direct_root(second)->upcoming_routes().front();
    b->hold_for_join();
    EXPECT_EQ(h().speeds().vx_mps, 0.0);
    a->discard_upcoming();
    b->discard_upcoming();
}


TEST_F(RouteStartTest, HeldRoutesBrakeMeasuredMotionAndShareTheLastOutput) {
    const auto io = h().io();
    std::optional<tempo_test::ChassisSpeeds> measured{tempo_test::ChassisSpeeds{2, 0, 0}};
    tempo::Tempo::configure(
        [read = io.pose] { return tempo_test::Pose2d(read()); },
        [reset = io.reset_pose](const tempo_test::Pose2d& at) { reset(at); },
        [&measured] { return measured; },
        [out = io.output](const tempo_test::ChassisSpeeds& speeds) { out(speeds); },
        config_);
    tempo::detail::set_drive_clock_for_testing(io.clock);
    auto first = tempo::Setlist::named("first held").drive(
        tempo::Composer::start_at(2, 2, 0).limits(0.5, 1, 1).to(6, 2));
    SetlistAccess::freeze(first);
    auto* a = direct_root(first)->upcoming_routes().front();
    a->hold_for_join();
    EXPECT_NEAR(h().speeds().vx_mps, 1.98, 1e-9);
    measured.reset();
    auto second = tempo::Setlist::named("second held").drive(
        tempo::Composer::start_at(2, 2, 0).limits(0.5, 0.5, 1).to(6, 2));
    SetlistAccess::freeze(second);
    auto* b = direct_root(second)->upcoming_routes().front();
    b->hold_for_join();
    EXPECT_NEAR(h().speeds().vx_mps, 1.97, 1e-9);
    b->hold_for_join();
    EXPECT_NEAR(h().speeds().vx_mps, 1.97, 1e-9);
    for (int tick = 0; tick < 200; ++tick) {
        const double previous = h().speeds().vx_mps;
        h().t += 0.02;
        b->hold_for_join();
        const double next = h().speeds().vx_mps;
        EXPECT_LE(previous - next, 0.01 + 1e-9);
        EXPECT_GE(next, 0);
    }
    EXPECT_EQ(h().speeds().vx_mps, 0);
    a->discard_upcoming();
    b->discard_upcoming();
}

TEST_F(RouteStartTest, ARegisteredAutoBuildsEachRouteOnceAheadAndItsStartAdoptsIt) {
    auto left = tempo::Setlist::named("Left").drive(one_leg(2));
    auto taxi = one_leg(6, "Taxi");
    const std::size_t unplanned = tempo::detail::unplanned_builds_for_testing();
    SetlistAccess::freeze(left);
    ComposerAccess::freeze(taxi);
    // a freeze already done, and configure again, build nothing more
    SetlistAccess::freeze(left);
    tempo::Tempo::configure(config_);
    EXPECT_EQ(tempo::detail::unplanned_builds_for_testing() - unplanned, 2u)
        << "one build with no plans per registered route";
    RootRunCore* root = direct_root(left);
    ASSERT_NE(root, nullptr);
    ASSERT_EQ(root->upcoming_routes().size(), 1u);
    RouteCommandCore* route = root->upcoming_routes().front();
    route->settle_warmup();
    const tempo::TempoAuto* prebuilt = route->upcoming_runtime();
    ASSERT_NE(prebuilt, nullptr) << "the prebuilt runtime landed";
    EXPECT_EQ(direct_root(left), root) << "one root per auto";

    // the configure above replaced the config, not the route: still the same
    const std::size_t urgent = tempo::detail::urgent_builds_for_testing();
    left.start();
    tempo::Tempo::update();
    EXPECT_EQ(tempo::detail::urgent_builds_for_testing(), urgent) << "no urgent build";
    EXPECT_FALSE(route->start_pending()) << "the start does not hold";
    EXPECT_EQ(route->runtime(), prebuilt) << "the start adopts the prebuilt runtime";
    tempo::Tempo::stop();
}

// the first pick of a registered auto freezes it, and the freeze starts the
// route's build with no plans. The pick's warm-up has that build ask for the
// plans as well, so with a helper that finishes between loops the pick is
// ready on the loop after it, and the route is built once.
TEST_F(RouteStartTest, AFirstPickTakesItsPlansWithTheBuildItsFreezeStarted) {
    auto picked = tempo::Setlist::named("First pick").drive(one_leg(2));
    // the background helper is held through the first loop, so the build the
    // freeze queued is still waiting when the pick warms it
    auto busy = std::make_shared<Gate>();
    auto gate = gate_;
    tempo::detail::submit_background([busy, gate] {
        busy->open();
        gate->pass();
    });
    busy->pass();
    const std::size_t unplanned = tempo::detail::unplanned_builds_for_testing();
    // the pick asks for the auto its start runs, which freezes it the first time
    const std::shared_ptr<tempo::detail::DirectAuto> runs = SetlistAccess::direct_auto(picked);
    EXPECT_EQ(tempo::detail::unplanned_builds_for_testing() - unplanned, 1u)
        << "the freeze built the route ahead once";
    RootRunCore* root = tempo::detail::direct_root_for_testing(*runs);
    ASSERT_NE(root, nullptr) << "the auto the pick runs is not the one the freeze built";
    ASSERT_EQ(root->upcoming_routes().size(), 1u);
    RouteCommandCore* route = root->upcoming_routes().front();
    const tempo::detail::RouteBuild* queued = route->build_for_testing();
    ASSERT_NE(queued, nullptr) << "the freeze built nothing ahead";
    tempo::detail::pre_plan_auto(runs);
    EXPECT_EQ(route->build_for_testing(), queued) << "the warm-up started a second build";
    EXPECT_FALSE(route->warm_progress().ready);
    gate_->open();
    ASSERT_TRUE(queued->wait_landed_for(std::chrono::seconds(10)));
    tempo::detail::pre_plan_auto(SetlistAccess::direct_auto(picked));
    EXPECT_TRUE(route->warm_progress().ready) << "the first pick was not ready on the next loop";
    EXPECT_EQ(SetlistAccess::direct_auto(picked), runs) << "one auto per Setlist";
}

// a start that comes before the warm-up has asked for a later route's plans:
// the route is built with none, and asks for them while the route before it
// drives, so its join finds them made.
TEST_F(RouteStartTest, ALaterRouteAsksForItsPlansWhileTheRouteBeforeItDrives) {
    // each leg stops, so each has a plan of its own, and a later leg is asked
    // for only once the plan of the leg before it has landed
    auto second = tempo::Composer::start_at(6, 2, 0);
    second.arrival(tempo::Arrival::Stop());
    second.to(6.0, 6.0);
    second.to(10.0, 6.0);
    second.to(10.0, 10.0);
    second.to(14.0, 10.0);
    auto both = tempo::Setlist::named("Enabled early").drive(one_leg(2)).drive(second);
    SetlistAccess::freeze(both);
    RootRunCore* root = direct_root(both);
    ASSERT_NE(root, nullptr);
    ASSERT_EQ(root->upcoming_routes().size(), 2u);
    RouteCommandCore* later = root->upcoming_routes()[1];
    // the freeze built both routes ahead with no plans, and nothing warmed them
    ASSERT_TRUE(later->plans_due_ahead());
    both.start();
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(60);
    // only the root's loops read the progress here, as on a robot
    while (later->plans_due_ahead() && std::chrono::steady_clock::now() < deadline) {
        tempo::Tempo::update();
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    EXPECT_FALSE(later->plans_due_ahead());
    const tempo::detail::WarmCounts progress = later->warm_progress();
    EXPECT_TRUE(progress.ready) << "the later route's plans were not all made";
    EXPECT_EQ(progress.plans_landed, progress.plans_asked);
    EXPECT_GE(progress.plans_asked, 4) << "every leg's plan is asked for";
    tempo::Tempo::stop();
}

TEST_F(RouteStartTest, ARuntimeBuiltOnAnotherPackIsNotAdopted) {
    auto left = tempo::Setlist::named("Left").drive(one_leg(2));
    SetlistAccess::freeze(left);
    RouteCommandCore* route = direct_root(left)->upcoming_routes().front();
    route->settle_warmup();
    const tempo::TempoAuto* prebuilt = route->upcoming_runtime();
    ASSERT_NE(prebuilt, nullptr);
    // another pack: the same TOML applied again would keep the active one
    tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(
        std::string(setlist_test::kPack) + "\n# another field\n"));
    tempo::Tempo::configure(config_);
    const std::size_t urgent = tempo::detail::urgent_builds_for_testing();
    setlist_test::UrgentHelperHeld held;
    left.start();
    tempo::Tempo::update();
    EXPECT_EQ(tempo::detail::urgent_builds_for_testing() - urgent, 1u)
        << "the start builds its runtime again on the urgent helper";
    EXPECT_TRUE(route->start_pending()) << "the start holds while it builds";
    EXPECT_EQ(route->runtime(), nullptr) << "the prebuilt runtime is not taken";
    const tempo::detail::RouteBuild* build = route->build_for_testing();
    ASSERT_NE(build, nullptr);
    EXPECT_FALSE(build->landed());
    const auto ran_on = build->ran_on_probe_for_testing();
    held.release();
    ASSERT_TRUE(build->wait_landed_for(std::chrono::seconds(10)));
    tempo::Tempo::update();
    EXPECT_FALSE(route->start_pending());
    EXPECT_NE(route->runtime(), nullptr);
    EXPECT_NE(route->runtime(), prebuilt) << "the run is on a runtime built on the new pack";
    ASSERT_TRUE(ran_on().has_value());
    EXPECT_EQ(*ran_on(), held.thread()) << "the urgent helper built it";
    tempo::Tempo::stop();
}

TEST_F(RouteStartTest, ARouteWithNoStartPoseIsNotAdoptedAcrossAFootprintOrGainsChange) {
    for (const bool footprint : {true, false}) {
        SCOPED_TRACE(footprint ? "footprint" : "gains");
        tempo::Tempo::configure(config_);
        tempo::Composer route = tempo::Tempo::to(6.0, 3.0, 0.0);
        route.to(6.0, 7.0);
        auto definition = ComposerAccess::freeze(route);
        h().place({3.0, 3.0, 0.0});
        tempo::detail::HookPolicy hooks;
        hooks.scheduler = h().scheduler.port();
        RouteCommandCore command(
            [definition] { return ComposerAccess::new_runtime(definition, Policy::Authored); },
            h().io(), h().ops(), std::move(hooks));
        command.set_starts_at_live_pose(true);
        command.waits_for_builds_for_testing(false);
        command.warmup();
        command.settle_warmup();
        const tempo::TempoAuto* warmed = command.upcoming_runtime();
        ASSERT_NE(warmed, nullptr);
        tempo::detail::RobotConfig changed = config_;
        if (footprint) {
            changed.robot_radius_m = 0.3;
        } else {
            changed.gains.translation.kp += 1.0;
        }
        tempo::Tempo::configure(changed);
        command.initialize();
        EXPECT_NE(command.runtime(), warmed) << "the start does not adopt the warmed runtime";
        command.end(true);
    }
}

TEST_F(RouteStartTest, TheSameRouteUnderARebuiltConfigIsComparedOnce) {
    auto route = one_leg(2);
    auto definition = ComposerAccess::freeze(route);
    auto calls = std::make_shared<std::atomic<int>>(0);
    tempo::detail::HookPolicy hooks;
    hooks.scheduler = h().scheduler.port();
    RouteCommandCore command(
        [definition, calls] {
            ++*calls;
            return ComposerAccess::new_runtime(definition, Policy::Authored);
        },
        h().io(), h().ops(), std::move(hooks));
    command.waits_for_builds_for_testing(false);
    command.warmup();
    command.settle_warmup();
    ASSERT_NE(command.upcoming_runtime(), nullptr);
    for (int i = 0; i < 5 && !command.warm_progress().ready; ++i) {
        command.warmup();
        command.settle_warmup();
    }
    tempo::Tempo::configure(config_);
    const int before = calls->load();
    command.warmup();
    // the urgent helper makes the comparison
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (calls->load() == before && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    for (int i = 0; i < 50; ++i) {
        command.warmup();
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    EXPECT_EQ(calls->load() - before, 1)
        << "one fresh runtime to compare the route, then the generation alone";
    EXPECT_NE(command.upcoming_runtime(), nullptr) << "the same route stays warm";
}

// a team callback that throws as a route starts fails the drive, and the line
// names the callback and what it said.
TEST_F(RouteStartTest, ACallbackThatThrowsAtTheStartIsNamedWithWhatItSaid) {
    const auto boom = [](const char* said) { throw std::runtime_error(said); };
    struct Case {
        const char* name;
        std::function<void(tempo::detail::RouteIo&)> breaks;
        bool warmed;
        const char* line;
    };
    const Case cases[] = {
        {"reset", [&](auto& io) {
             io.reset_pose = [&](const Pose2d&) { boom("the gyro is gone"); };
         }, true,
         "[Tempo] the route's start failed: the pose reset callback threw (the gyro is gone);"
         " the drive fails"},
        {"pose as it resets", [&](auto& io) {
             io.pose = [&]() -> Pose2d { boom("no odometry"); return {}; };
         }, true,
         "[Tempo] the route's start failed: the pose callback threw (no odometry);"
         " the drive fails"},
        {"pose while the start is held", [&](auto& io) {
             io.pose = [&]() -> Pose2d { boom("no odometry"); return {}; };
         }, false,
         "[Tempo] the route's start failed: the pose callback threw (no odometry);"
         " the drive fails"},
        {"output while the start is held", [&](auto& io) {
             io.output = [&](const tempo::detail::RobotSpeeds&) { boom("CAN bus off"); };
         }, false,
         "[Tempo] the route's start failed: the drive output callback threw (CAN bus off);"
         " the drive fails"},
    };
    for (const Case& c : cases) {
        auto route = one_leg(2);
        auto definition = ComposerAccess::freeze(route);
        const auto factory = [definition] {
            return ComposerAccess::new_runtime(definition, Policy::Authored);
        };
        tempo::detail::HookPolicy hooks;
        hooks.scheduler = h().scheduler.port();
        // warmed on working callbacks, so the start itself is what calls the broken one
        RouteCommandCore warming(factory, h().io(), h().ops(), hooks);
        warming.waits_for_builds_for_testing(false);
        tempo::detail::RouteIo io = h().io();
        c.breaks(io);
        RouteCommandCore command(factory, io, h().ops(), hooks);
        command.waits_for_builds_for_testing(false);
        if (c.warmed) {
            for (int i = 0; i < 20 && !warming.warm_progress().ready; ++i) {
                warming.warmup();
                warming.settle_warmup();
            }
            command.take_warmup(warming);
            ASSERT_NE(command.upcoming_runtime(), nullptr) << c.name;
        }
        ::tempo::testing::capture_stderr();
        ASSERT_NO_THROW(command.initialize()) << c.name;
        for (int i = 0; i < 5 && !command.is_finished(); ++i) {
            ASSERT_NO_THROW(command.execute()) << c.name;
            h().advance();
        }
        const std::string printed = ::tempo::testing::captured_stderr();
        EXPECT_TRUE(command.is_finished()) << c.name;
        EXPECT_EQ(count(printed, c.line), 1u) << c.name << ":\n" << printed;
        EXPECT_EQ(count(printed, "could not be built"), 0u) << c.name << ":\n" << printed;
        ASSERT_NO_THROW(command.end(false)) << c.name;
    }
}

TEST_F(RouteStartTest, ACallbackThatThrowsSomethingElseIsStillNamed) {
    auto route = one_leg(2);
    auto definition = ComposerAccess::freeze(route);
    const auto factory = [definition] {
        return ComposerAccess::new_runtime(definition, Policy::Authored);
    };
    tempo::detail::HookPolicy hooks;
    hooks.scheduler = h().scheduler.port();
    tempo::detail::RouteIo io = h().io();
    io.reset_pose = [](const Pose2d&) { throw 7; };
    RouteCommandCore command(factory, io, h().ops(), hooks);
    command.waits_for_builds_for_testing(true);
    ::tempo::testing::capture_stderr();
    ASSERT_NO_THROW(command.initialize());
    const std::string printed = ::tempo::testing::captured_stderr();
    EXPECT_TRUE(command.is_finished());
    EXPECT_EQ(count(printed, "the pose reset callback threw (unknown failure)"), 1u) << printed;
    command.end(false);
}

TEST_F(RouteStartTest, APoseCallbackThatThrowsAtALiveStartIsNamed) {
    tempo::Composer route = tempo::Tempo::to(6.0, 3.0, 0.0);
    auto definition = ComposerAccess::freeze(route);
    tempo::detail::HookPolicy hooks;
    hooks.scheduler = h().scheduler.port();
    tempo::detail::RouteIo io = h().io();
    io.pose = []() -> Pose2d { throw std::runtime_error("no odometry"); };
    RouteCommandCore command(
        [definition] { return ComposerAccess::new_runtime(definition, Policy::Authored); }, io,
        h().ops(), std::move(hooks));
    command.waits_for_builds_for_testing(false);
    command.set_starts_at_live_pose(true);
    ::tempo::testing::capture_stderr();
    ASSERT_NO_THROW(command.initialize());
    const std::string printed = ::tempo::testing::captured_stderr();
    EXPECT_TRUE(command.is_finished());
    EXPECT_EQ(count(printed, "the pose callback threw (no odometry)"), 1u) << printed;
    EXPECT_EQ(count(printed, "could not be built"), 0u) << printed;
    command.end(false);
}

TEST_F(RouteStartTest, AnAllianceCallbackThatThrowsAtTheStartIsNamed) {
    auto route = one_leg(2);
    auto definition = ComposerAccess::freeze(route);
    tempo::detail::HookPolicy hooks;
    hooks.scheduler = h().scheduler.port();
    RouteCommandCore command(
        [definition] { return ComposerAccess::new_runtime(definition, Policy::Authored); },
        h().io(), h().ops(), std::move(hooks));
    command.waits_for_builds_for_testing(false);
    tempo::detail::alliance_source_for_testing(
        []() -> tempo::Alliance { throw std::runtime_error("no driver station"); });
    ::tempo::testing::capture_stderr();
    EXPECT_NO_THROW(command.initialize());
    const std::string printed = ::tempo::testing::captured_stderr();
    tempo::detail::alliance_source_for_testing([] { return tempo::Alliance::Blue; });
    EXPECT_TRUE(command.is_finished());
    EXPECT_EQ(count(printed, "the alliance callback threw (no driver station)"), 1u) << printed;
    EXPECT_EQ(count(printed, "could not be built"), 0u) << printed;
    command.end(false);
}

TEST_F(RouteStartTest, AStartWhoseBuildFailsTwiceFailsTheDriveAtRest) {
    // a route with no start pose, given to a command that never names the
    // robot's pose, fails its build every time
    setlist_test::FakeCommand recovery{"recovery"};
    recovery.finish_after = 1;
    tempo::Composer route = tempo::Tempo::to(6.0, 3.0, 0.0);
    route.run_on_failure(recovery.handle());
    auto definition = ComposerAccess::freeze(route);
    h().place({3.0, 3.0, 0.0});
    h().command({1.0, 0.0, 0.0});
    tempo::detail::HookPolicy hooks;
    hooks.scheduler = h().scheduler.port();
    RouteCommandCore command(
        [definition] { return ComposerAccess::new_runtime(definition, Policy::Authored); },
        h().io(), h().ops(), std::move(hooks));
    command.waits_for_builds_for_testing(false);
    int failures = 0;
    command.on_leg_failure([&failures] { ++failures; });
    ::tempo::testing::capture_stderr();
    EXPECT_NO_THROW({
        command.initialize();
        for (int i = 0; i < 2000 && !command.is_finished(); ++i) {
            command.execute();
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    });
    const std::string printed = ::tempo::testing::captured_stderr();
    EXPECT_TRUE(command.is_finished()) << "the command finishes";
    const std::string pattern = text("buildFailed");
    const std::string head = pattern.substr(0, pattern.find("{error}"));
    const std::string tail = pattern.substr(pattern.find("{error}") + 7);
    EXPECT_EQ(count(printed, head), 1u) << printed;
    EXPECT_NE(printed.find(tail), std::string::npos) << printed;
    EXPECT_EQ(failures, 1) << "the leg-failure listener hears of it";
    EXPECT_EQ(std::count(recovery.events.begin(), recovery.events.end(),
                         std::string("initialize")), 1)
        << "the first leg's run_on_failure runs";
    EXPECT_EQ(h().speeds().vx_mps, 0.0) << "the drive ends at rest";
    command.end(false);
}

TEST_F(RouteStartTest, ASetlistJoinWhoseBuildFailsTwiceFailsTheDriveAtRest) {
    setlist_test::FakeCommand recovery{"recovery"};
    recovery.finish_after = 1;
    auto first = tempo::Composer::start_at(2, 2, 0).reset_odometry(true);
    first.to(4.0, 2.0);
    auto second = tempo::Composer::start_at(4, 2, 0);
    second.to(4.0, 6.0).run_on_failure(recovery.handle());
    tempo::Setlist auto_ = tempo::Setlist::named("join");
    auto_.drive(first).drive(second);
    // every build of the second route fails, ahead of the join and at it
    tempo::detail::fail_builds_for_testing([](const tempo::TempoAuto& runtime) {
        return std::abs(runtime.segments_view().back().target.y_m - 6.0) < 1e-9;
    });
    h().place({2, 2, 0});
    auto root = h().root(auto_);
    ::tempo::testing::capture_stderr();
    bool finished = false;
    EXPECT_NO_THROW(finished = h().run(*root, 0, 6.0, [] {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }));
    const std::string printed = ::tempo::testing::captured_stderr();
    EXPECT_TRUE(finished) << "the auto finishes";
    const std::string pattern = text("buildFailed");
    EXPECT_EQ(count(printed, pattern.substr(0, pattern.find("{error}"))), 1u) << printed;
    EXPECT_EQ(std::count(recovery.events.begin(), recovery.events.end(),
                         std::string("initialize")), 1)
        << "the failed route's run_on_failure runs";
    EXPECT_LT(h().pose().y_m, 2.5) << "the failed route never drives";
    EXPECT_EQ(h().speeds().vx_mps, 0.0);
    EXPECT_EQ(h().speeds().vy_mps, 0.0);
}

// the commands a one-route Setlist step runs around its drive, and what ran.
struct StepCommands {
    setlist_test::FakeCommand after{"after"};
    setlist_test::FakeCommand leg_after{"leg after"};
    setlist_test::FakeCommand recover{"recover"};

    StepCommands() {
        after.finish_after = 1;
        leg_after.finish_after = 1;
        recover.finish_after = 1;
    }

    tempo::Setlist list(tempo::Composer& route) {
        tempo::Setlist out = tempo::Setlist::named("one step");
        out.drive(route)
            .run_on_failure(recover.handle())
            .run_after(after.handle())
            .at(1)
            .run_after(leg_after.handle());
        return out;
    }

    static long started(const setlist_test::FakeCommand& command) {
        return std::count(command.events.begin(), command.events.end(),
                          std::string("initialize"));
    }

    // a route that never drove: its recovery ran, and nothing meant for the end
    // of its path did.
    void expect_never_drove(const Harness& harness, const std::string& printed) const {
        EXPECT_EQ(started(after), 0) << "the step's run_after ran:\n" << printed;
        EXPECT_EQ(started(leg_after), 0) << "the leg's run_after ran:\n" << printed;
        EXPECT_EQ(started(recover), 1) << "the run_on_failure did not run:\n" << printed;
        EXPECT_LT(harness.pose().x_m, 2.5) << "the failed route drove";
    }
};

TEST_F(RouteStartTest, ARouteWhoseStartFailsNeverRunsItsRunAfter) {
    StepCommands commands;
    auto route = tempo::Composer::start_at(2, 2, 0).reset_odometry(true);
    route.to(4.0, 2.0);
    auto list = commands.list(route);
    h().place({2, 2, 0});
    h().reset_throws = true;
    auto root = h().root(list);
    ::tempo::testing::capture_stderr();
    bool finished = false;
    EXPECT_NO_THROW(finished = h().run(*root, 0, 6.0, [] {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }));
    const std::string printed = ::tempo::testing::captured_stderr();
    h().reset_throws = false;
    EXPECT_TRUE(finished);
    EXPECT_EQ(count(printed, "the pose reset callback threw (the reset failed)"), 1u) << printed;
    commands.expect_never_drove(h(), printed);
}

TEST_F(RouteStartTest, ARouteWhoseBuildFailsNeverRunsItsRunAfter) {
    StepCommands commands;
    auto route = tempo::Composer::start_at(2, 2, 0).reset_odometry(true);
    route.to(4.0, 2.0);
    auto list = commands.list(route);
    tempo::detail::fail_builds_for_testing([](const tempo::TempoAuto&) { return true; });
    h().place({2, 2, 0});
    auto root = h().root(list);
    ::tempo::testing::capture_stderr();
    bool finished = false;
    EXPECT_NO_THROW(finished = h().run(*root, 0, 6.0, [] {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }));
    const std::string printed = ::tempo::testing::captured_stderr();
    tempo::detail::fail_builds_for_testing(nullptr);
    EXPECT_TRUE(finished);
    const std::string pattern = text("buildFailed");
    EXPECT_EQ(count(printed, pattern.substr(0, pattern.find("{error}"))), 1u) << printed;
    commands.expect_never_drove(h(), printed);
}

// the same where the loop builds what it needs: this top speed gives Speed::Full
// and no Speed::Careful, so the route's build is refused on the loop.
TEST_F(RouteStartTest, ARouteThatCannotBuildOnTheLoopNeverRunsItsRunAfter) {
    const auto robot = [](double top_speed) {
        return tempo::TempoConfig{}
            .with_module(tempo::ModuleConfigs{}
                             .wheel_radius(0.0508)
                             .top_speed(top_speed)
                             .cof(1.1)
                             .motor(tempo::DcMotor::kraken_x60_foc())
                             .ratio(6.75)
                             .stator_current_limit(40.0))
            .with_mass(55.0)
            .with_module_offsets({{0.3, 0.3}, {0.3, -0.3}, {-0.3, 0.3}, {-0.3, -0.3}})
            .with_footprint(tempo::RobotFootprint::circle(0.2))
            .with_planning(tempo::PlanningConfigs{}.in_background(false));
    };
    tempo::Tempo::configure(robot(4.5));
    StepCommands commands;
    auto route = tempo::Composer::start_at(2, 2, 0).reset_odometry(true);
    route.speed(tempo::Speed::Careful).to(4.0, 2.0);
    auto list = commands.list(route);
    (void)ComposerAccess::freeze(route);
    ::tempo::testing::capture_stderr();
    tempo::Tempo::configure(robot(4.25));
    h().place({2, 2, 0});
    auto root = h().root(list);
    bool finished = false;
    EXPECT_NO_THROW(finished = h().run(*root, 0, 6.0));
    const std::string printed = ::tempo::testing::captured_stderr();
    EXPECT_TRUE(finished);
    const std::string pattern = text("buildFailed");
    EXPECT_EQ(count(printed, pattern.substr(0, pattern.find("{error}"))), 1u) << printed;
    commands.expect_never_drove(h(), printed);
}

TEST_F(RouteStartTest, ARouteThatDroveStillRunsItsRunAfter) {
    StepCommands commands;
    auto route = tempo::Composer::start_at(2, 2, 0).reset_odometry(true);
    route.to(4.0, 2.0);
    auto list = commands.list(route);
    h().place({2, 2, 0});
    auto root = h().root(list);
    bool finished = false;
    EXPECT_NO_THROW(finished = h().run(*root, 0, 12.0, [] {
        std::this_thread::sleep_for(std::chrono::microseconds(200));
    }));
    EXPECT_TRUE(finished);
    EXPECT_EQ(StepCommands::started(commands.after), 1);
    EXPECT_EQ(StepCommands::started(commands.leg_after), 1);
    EXPECT_EQ(StepCommands::started(commands.recover), 0);
    EXPECT_NEAR(h().pose().x_m, 4.0, 0.1);
}

// a route that reads its target as it starts is serialized from what it read,
// so the runtime its start built is compared by the route's inputs: a config
// rebuilt while it builds never sends it back to be built again.
TEST_F(RouteStartTest, ARouteThatReadsItsTargetAtTheStartStartsOnItsStartBuild) {
    auto route = tempo::Composer::start_at(3, 2, 0);
    route.to(std::function<std::optional<Translation2d>()>(
        [] { return std::optional<Translation2d>(Translation2d{6.0, 2.0}); }));
    auto definition = ComposerAccess::freeze(route);
    tempo::detail::HookPolicy hooks;
    hooks.scheduler = h().scheduler.port();
    RouteCommandCore command(
        [definition] { return ComposerAccess::new_runtime(definition, Policy::Authored); },
        h().io(), h().ops(), std::move(hooks));
    command.set_reads_targets_at_start(true);
    command.waits_for_builds_for_testing(false);
    h().place({3.0, 2.0, 0.0});
    // the urgent helper is busy until the config has been rebuilt
    auto busy = std::make_shared<Gate>();
    auto running = std::make_shared<Gate>();
    tempo::detail::submit_urgent([busy, running] {
        running->open();
        busy->pass();
    });
    running->pass();
    const std::size_t urgent = tempo::detail::urgent_builds_for_testing();
    command.initialize();
    EXPECT_TRUE(command.start_pending());
    tempo::Tempo::configure(config_);
    busy->open();
    await([&] {
        command.execute();
        return !command.start_pending();
    });
    EXPECT_NE(command.runtime(), nullptr) << "the route starts";
    EXPECT_EQ(tempo::detail::urgent_builds_for_testing() - urgent, 1u)
        << "the start's build is adopted, not built again";
    command.end(true);
}

// a Setlist route that reads its target as it starts, whose start build
// lands after the config was rebuilt with another footprint: the start reads
// the target again and builds on the config as it stands, and the route
// drives, never sent back to a build that cannot be adopted.
TEST_F(RouteStartTest, ATargetReadingRouteRejectedAtItsStartReadsItsTargetAgainAndDrives) {
    tempo::Composer route = tempo::Tempo::to(std::function<std::optional<Translation2d>()>(
        [] { return std::optional<Translation2d>(Translation2d{6.0, 2.0}); }));
    tempo::Setlist auto_ = tempo::Setlist::named("supplied");
    auto_.drive(route);
    h().place({3.0, 2.0, 0.0});
    auto root = h().root(auto_);
    auto held = std::make_unique<setlist_test::UrgentHelperHeld>();
    bool rebuilt = false;
    ::tempo::testing::capture_stderr();
    bool finished = false;
    EXPECT_NO_THROW(finished = h().run(*root, 0, 8.0, [&] {
        if (!rebuilt) {
            // the start's build waits behind the busy helper while the config
            // changes, so the runtime it lands was built on the old one
            rebuilt = true;
            tempo::detail::RobotConfig wider = config_;
            wider.robot_radius_m = 0.3;
            tempo::Tempo::configure(wider);
            held->release();
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }));
    const std::string printed = ::tempo::testing::captured_stderr();
    EXPECT_TRUE(finished) << "the route never finished:\n" << printed;
    EXPECT_LE(count(printed, "limits changed since the auto was prepared"), 1u) << printed;
    EXPECT_EQ(count(printed, "could not be built"), 0u) << printed;
    EXPECT_GT(h().pose().x_m, 5.5) << "the route did not drive to its target";
}

// a start whose every build is rejected at adoption fails the drive on the
// second: one buildFailed line naming the rejection, at rest, no throw.
TEST_F(RouteStartTest, AStartWhoseBuildsAreRejectedTwiceFailsTheDriveAtRest) {
    tempo::Composer route = tempo::Tempo::to(std::function<std::optional<Translation2d>()>(
        [] { return std::optional<Translation2d>(Translation2d{6.0, 2.0}); }));
    tempo::Setlist auto_ = tempo::Setlist::named("rejected");
    auto_.drive(route);
    h().place({3.0, 2.0, 0.0});
    auto root = h().root(auto_);
    int loop = 0;
    // a build waits behind the busy helper until the config has moved on, and
    // the helper is busy again only once that build has landed
    auto held = std::make_unique<setlist_test::UrgentHelperHeld>();
    ::tempo::testing::capture_stderr();
    bool finished = false;
    EXPECT_NO_THROW(finished = h().run(*root, 0, 4.0, [&] {
        // a config rebuilt with a footprint no earlier loop had: each build
        // lands on a config the start no longer has
        tempo::detail::RobotConfig changed = config_;
        changed.robot_radius_m = 0.2 + 0.0005 * ++loop;
        tempo::Tempo::configure(changed);
        held->release();
        held = std::make_unique<setlist_test::UrgentHelperHeld>();
    }));
    const std::string printed = ::tempo::testing::captured_stderr();
    EXPECT_TRUE(finished) << "the start never ended:\n" << printed;
    const std::string pattern = text("buildFailed");
    const std::string line = pattern.substr(0, pattern.find("{error}")) + text("rejected") +
        pattern.substr(pattern.find("{error}") + 7);
    EXPECT_EQ(count(printed, line), 1u) << printed;
    EXPECT_LT(h().pose().x_m, 3.5) << "a rejected start drove";
    EXPECT_EQ(h().speeds().vx_mps, 0.0) << "the drive ends at rest";
}

// a Setlist route with a start pose and a supplied target starts and drives.
TEST_F(RouteStartTest, ASetlistRouteWithAStartPoseAndASuppliedTargetDrives) {
    auto route = tempo::Composer::start_at(3, 2, 0).reset_odometry(true);
    route.to(std::function<std::optional<Translation2d>()>(
        [] { return std::optional<Translation2d>(Translation2d{6.0, 2.0}); }));
    tempo::Setlist auto_ = tempo::Setlist::named("posed");
    auto_.drive(route);
    h().place({3.0, 2.0, 0.0});
    auto root = h().root(auto_);
    ::tempo::testing::capture_stderr();
    bool finished = false;
    EXPECT_NO_THROW(finished = h().run(*root, 0, 8.0, [] {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }));
    const std::string printed = ::tempo::testing::captured_stderr();
    EXPECT_TRUE(finished) << printed;
    EXPECT_EQ(count(printed, "serialized before then"), 0u) << printed;
    EXPECT_GT(h().pose().x_m, 5.5) << "the route did not drive to its target";
}

// a Setlist join holding at rest for its route's runtime says so once after
// startHeldAfterS, as a pending start does, and keeps holding.
TEST_F(RouteStartTest, AJoinHeldPastTheThresholdSaysSoOnce) {
    auto route = one_leg(2);
    auto definition = ComposerAccess::freeze(route);
    tempo::detail::HookPolicy hooks;
    hooks.scheduler = h().scheduler.port();
    RouteCommandCore command(
        [definition] { return ComposerAccess::new_runtime(definition, Policy::Authored); },
        h().io(), h().ops(), std::move(hooks));
    h().command({1.0, 0.0, 0.0});
    const double threshold = table_["startHeldAfterS"].get<double>();
    ::tempo::testing::capture_stderr();
    const auto began = Clock::now();
    while (std::chrono::duration<double>(Clock::now() - began).count() < threshold + 0.3) {
        command.hold_for_join();
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    const std::string printed = ::tempo::testing::captured_stderr();
    EXPECT_EQ(count(printed, text("startHeld")), 1u) << printed;
    EXPECT_EQ(h().speeds().vx_mps, 0.0) << "the join leaves the chassis moving";
}

TEST_F(RouteStartTest, AStartHeldPastTheThresholdSaysSoOnce) {
    auto route = one_leg(2);
    auto definition = ComposerAccess::freeze(route);
    tempo::detail::HookPolicy hooks;
    hooks.scheduler = h().scheduler.port();
    RouteCommandCore command(
        [definition, gate = gate_] {
            gate->pass();
            return ComposerAccess::new_runtime(definition, Policy::Authored);
        },
        h().io(), h().ops(), std::move(hooks));
    command.waits_for_builds_for_testing(false);
    h().place({2, 2, 0});
    const double threshold = table_["startHeldAfterS"].get<double>();
    ::tempo::testing::capture_stderr();
    const auto began = Clock::now();
    command.initialize();
    while (std::chrono::duration<double>(Clock::now() - began).count() < threshold + 0.3) {
        command.execute();
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    const std::string printed = ::tempo::testing::captured_stderr();
    EXPECT_TRUE(command.start_pending()) << "it keeps holding";
    EXPECT_EQ(count(printed, text("startHeld")), 1u) << printed;
    gate_->open();
    await([&] {
        command.execute();
        return !command.start_pending();
    });
    command.end(true);
}

TEST_F(RouteStartTest, ANormalPriorityLoopOnARoboRioHearsOfItOnceAfterConfigure) {
    const std::string line = text("loopNotRealTime") + table_["raiseCalls"]["cpp"].get<std::string>();
    EXPECT_EQ(std::string(tempo::detail::kLoopNotRealTime), line);
    struct Case {
        bool on_roborio;
        bool real_time;
        bool armed;
        std::size_t lines;
    };
    for (const Case c : {Case{true, false, false, 0}, Case{true, false, true, 1},
                         Case{true, true, true, 0}, Case{false, false, true, 0}}) {
        SCOPED_TRACE(std::to_string(c.on_roborio) + std::to_string(c.real_time) +
                     std::to_string(c.armed));
        tempo::detail::reset_loop_priority_for_testing();
        tempo::detail::install_loop_priority_check([c] {
            tempo::detail::report_loop_priority(c.on_roborio, c.real_time);
        });
        if (c.armed) tempo::detail::arm_loop_priority_check();
        ::tempo::testing::capture_stderr();
        tempo::detail::check_loop_priority_once();
        tempo::detail::check_loop_priority_once();
        EXPECT_EQ(count(::tempo::testing::captured_stderr(), line), c.lines);
    }
}

}  // namespace
