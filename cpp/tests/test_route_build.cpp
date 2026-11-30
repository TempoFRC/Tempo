// a route's runtime built off the loop: starting or cancelling a run never
// waits on the helper that builds it. A run that starts while its warm-up's
// build is in flight starts on the first loop after the build lands, and the
// build moves to the urgent helper; a cancel drops a queued build without
// running it and leaves a running one to free what it made. A start with
// nothing built has the urgent helper build it. A build never calls the alliance
// source: the loop reads it as it hands the build over, so a source replaced on
// the loop while builds run is never invoked off it. Mirrors Java
// RouteBuildTest and Python test_route_build.

#include "internal/AllianceSource.h"
#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <numbers>
#include <optional>
#include <thread>
#include <vector>

#include <nlohmann/json.hpp>

#include "internal/Background.h"
#include "internal/FieldPrebake.h"
#include "setlist_harness.h"
#include "geometry.h"

namespace {

using Policy = tempo::detail::OccurrenceResetPolicy;
using setlist_test::Harness;
using tempo::detail::RootRunCore;
using tempo::detail::RouteCommandCore;
using Clock = std::chrono::steady_clock;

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

/// the threads builds ran on, recorded as they start.
class Threads {
public:
    void add() {
        std::lock_guard lock(mutex_);
        ids_.push_back(std::this_thread::get_id());
    }
    std::vector<std::thread::id> ids() {
        std::lock_guard lock(mutex_);
        return ids_;
    }

private:
    std::mutex mutex_;
    std::vector<std::thread::id> ids_;
};

/// holds the background helper, or with `urgent` the urgent one, busy until released.
class BusyHelper {
public:
    explicit BusyHelper(bool urgent = false) : urgent_(urgent) {
        submit([gate = gate_, busy = busy_] {
            busy->open();
            gate->pass();
        });
        busy_->pass();
    }
    ~BusyHelper() { drain(); }
    /// release the helper and return once it has passed everything queued.
    void drain() {
        gate_->open();
        auto after = submit([] {});
        await([&] { return after->done(); });
    }
    static void await(const std::function<bool()>& condition) {
        const auto deadline = Clock::now() + std::chrono::seconds(10);
        while (!condition() && Clock::now() < deadline) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        ASSERT_TRUE(condition());
    }

private:
    std::shared_ptr<tempo::detail::BackgroundTask> submit(std::function<void()> work) const {
        return urgent_ ? tempo::detail::submit_urgent(std::move(work))
                       : tempo::detail::submit_background(std::move(work));
    }

    bool urgent_;
    std::shared_ptr<Gate> gate_ = std::make_shared<Gate>();
    std::shared_ptr<Gate> busy_ = std::make_shared<Gate>();
};

/// both helpers have finished everything queued on them so far.
void settle_helpers() {
    for (int round = 0; round < 2; ++round) {
        auto urgent = tempo::detail::submit_urgent([] {});
        auto below = tempo::detail::submit_background([] {});
        BusyHelper::await([&] { return urgent->done() && below->done(); });
    }
}

class RouteBuildTest : public ::testing::Test {
protected:
    void SetUp() override {
        tempo::detail::RobotConfig config;
        config.robot_radius_m = 0.2;
        tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(setlist_test::kPack));
        tempo::Tempo::configure(config);
        tempo::detail::alliance_source_for_testing([] { return tempo::Alliance::Blue; });
        harness_ = std::make_unique<Harness>();
    }
    void TearDown() override {
        gate_->open();
        settle_helpers();
        harness_.reset();
        settle_helpers();
        tempo::Tempo::reset_for_testing();
    }

    Harness& h() { return *harness_; }

    /// a route command whose runtime build records its thread and waits at the gate.
    std::unique_ptr<RouteCommandCore> gated(bool waits_for_builds) {
        auto route = tempo::Composer::start_at(2, 2, 0).reset_odometry(true);
        route.to(6, 2);
        auto definition = tempo::detail::ComposerAccess::freeze(route);
        tempo::detail::HookPolicy hooks;
        hooks.scheduler = h().scheduler.port();
        auto command = std::make_unique<RouteCommandCore>(
            [definition, gate = gate_, threads = threads_] {
                threads->add();
                gate->pass();
                return tempo::detail::ComposerAccess::new_runtime(definition, Policy::Authored);
            },
            h().io(), h().ops(), std::move(hooks));
        command->waits_for_builds_for_testing(waits_for_builds);
        return command;
    }

    std::shared_ptr<Gate> gate_ = std::make_shared<Gate>();
    std::shared_ptr<Threads> threads_ = std::make_shared<Threads>();
    std::unique_ptr<Harness> harness_;
};

double millis_since(Clock::time_point start) {
    return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
}

TEST_F(RouteBuildTest, InitializeDuringARunningBuildIsBoundedAndTheRunStartsWhenItLands) {
    auto command = gated(false);
    h().place({2, 2, 0});
    command->warmup();
    BusyHelper::await([&] { return threads_->ids().size() == 1; });
    auto start = Clock::now();
    command->initialize();
    EXPECT_LT(millis_since(start), 200.0) << "initialize waited for the build";
    EXPECT_TRUE(command->start_pending());
    EXPECT_EQ(command->runtime(), nullptr) << "a run started before its runtime landed";
    start = Clock::now();
    command->execute();
    EXPECT_LT(millis_since(start), 200.0) << "an execute waited for the build";
    EXPECT_EQ(h().speeds().vx_mps, 0.0) << "a waiting run left the chassis moving";
    EXPECT_FALSE(command->is_finished());
    gate_->open();
    BusyHelper::await([&] {
        command->execute();
        return !command->start_pending();
    });
    EXPECT_NE(command->runtime(), nullptr);
    for (std::thread::id id : threads_->ids()) {
        EXPECT_NE(id, std::this_thread::get_id()) << "a runtime was built on the loop";
    }
    command->end(true);
}

TEST_F(RouteBuildTest, InitializeMovesAQueuedBuildToTheUrgentHelper) {
    gate_->open();
    BusyHelper busy;
    auto command = gated(false);
    h().place({2, 2, 0});
    command->warmup();
    command->initialize();
    EXPECT_TRUE(command->start_pending());
    BusyHelper::await([&] {
        command->execute();
        return !command->start_pending();
    });
    ASSERT_EQ(threads_->ids().size(), 1u) << "the build ran more than once";
    EXPECT_NE(threads_->ids()[0], std::this_thread::get_id());
    command->end(true);
}

TEST_F(RouteBuildTest, CancellingRightAfterAWarmupBuildsNothing) {
    gate_->open();
    BusyHelper busy;
    auto command = gated(false);
    command->warmup();
    ASSERT_NE(command->build_for_testing(), nullptr);
    auto start = Clock::now();
    command->discard_upcoming();
    EXPECT_LT(millis_since(start), 200.0) << "the cancel waited";
    EXPECT_TRUE(threads_->ids().empty()) << "a cancel built the route it dropped";
    // a command destroyed with a build queued drops it too.
    auto destroyed = gated(false);
    destroyed->warmup();
    start = Clock::now();
    destroyed.reset();
    EXPECT_LT(millis_since(start), 200.0) << "destroying the command waited";
    busy.drain();
    EXPECT_TRUE(threads_->ids().empty()) << "a dropped build ran after the cancel";
}

TEST_F(RouteBuildTest, DestroyingACommandDuringItsBuildNeverWaitsForIt) {
    auto command = gated(false);
    command->warmup();
    BusyHelper::await([&] { return threads_->ids().size() == 1; });
    const auto start = Clock::now();
    command.reset();
    EXPECT_LT(millis_since(start), 200.0) << "destroying the command waited for its build";
    // the build lands after its command is gone and frees what it made, which
    // the AddressSanitizer target checks.
    gate_->open();
    settle_helpers();
}

// a start with nothing built never builds on the loop: the urgent helper
// builds the runtime, the chassis rests from initialize on, the loop never
// blocks on the build, and the run starts on the first loop after it lands.
TEST_F(RouteBuildTest, AStartBuildInFlightHoldsAndStartsOnALaterLoop) {
    auto command = gated(false);
    h().place({2, 2, 0});
    h().command({1.0, 0.0, 0.0});
    auto start = Clock::now();
    command->initialize();
    EXPECT_LT(millis_since(start), 50.0) << "initialize blocked on a build gated for seconds";
    EXPECT_TRUE(command->start_pending());
    EXPECT_EQ(command->runtime(), nullptr) << "a run started before its runtime landed";
    EXPECT_EQ(h().speeds().vx_mps, 0.0) << "initialize left the chassis moving";
    start = Clock::now();
    command->execute();
    EXPECT_LT(millis_since(start), 50.0) << "a held loop blocked on the build";
    EXPECT_TRUE(command->start_pending());
    const tempo::detail::RouteBuild* build = command->build_for_testing();
    ASSERT_NE(build, nullptr);
    EXPECT_FALSE(build->landed());
    gate_->open();
    ASSERT_TRUE(build->wait_landed_for(std::chrono::seconds(10)));
    command->execute();
    EXPECT_FALSE(command->start_pending()) << "the run starts on the loop after the build lands";
    EXPECT_NE(command->runtime(), nullptr);
    ASSERT_EQ(threads_->ids().size(), 1u);
    EXPECT_NE(threads_->ids()[0], std::this_thread::get_id()) << "a runtime was built on the loop";
    command->end(true);
}

// a replay start with nothing built builds on the loop, as a replay tick
// waits for each plan it needs.
TEST_F(RouteBuildTest, AReplayStartWithNothingBuiltBuildsOnTheCallingThread) {
    gate_->open();
    auto command = gated(true);
    h().place({2, 2, 0});
    command->initialize();
    EXPECT_FALSE(command->start_pending());
    EXPECT_NE(command->runtime(), nullptr);
    ASSERT_EQ(threads_->ids().size(), 1u);
    EXPECT_EQ(threads_->ids()[0], std::this_thread::get_id());
    command->end(true);
}

TEST_F(RouteBuildTest, AReplayStartWaitsForTheBuildAndAdoptsIt) {
    auto command = gated(true);
    h().place({2, 2, 0});
    command->warmup();
    BusyHelper::await([&] { return threads_->ids().size() == 1; });
    std::thread opener([gate = gate_] {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        gate->open();
    });
    command->initialize();
    opener.join();
    EXPECT_FALSE(command->start_pending());
    EXPECT_NE(command->runtime(), nullptr);
    EXPECT_EQ(threads_->ids().size(), 1u) << "the start built a runtime of its own";
    command->end(true);
}

// a Setlist root cancelled right after its warm-up drops its route builds still
// queued: none runs.
TEST_F(RouteBuildTest, CancellingASetlistRightAfterItsWarmupBuildsNoRoute) {
    // a loop that does not wait for builds, whose warm-up only queues them
    tempo::detail::RobotConfig config;
    config.robot_radius_m = 0.2;
    config.background_planning = true;
    tempo::Tempo::configure(config);
    BusyHelper busy;
    auto first = tempo::Composer::start_at(2, 2, 0).reset_odometry(true);
    first.to(6, 2);
    auto second = tempo::Composer::start_at(6, 2, 0);
    second.to(6, 6);
    auto list = tempo::Setlist::named("cancelled");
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
    root->warmup();
    std::vector<std::function<std::optional<std::thread::id>()>> ran_on;
    for (RouteCommandCore* route : root->upcoming_routes()) {
        ASSERT_NE(route->build_for_testing(), nullptr) << "the warm-up started no build";
        ran_on.push_back(route->build_for_testing()->ran_on_probe_for_testing());
    }
    ASSERT_EQ(ran_on.size(), 2u);
    const auto start = Clock::now();
    // a root that never ran frees the routes it compiled as it goes; the
    // harness lets go of the steps it kept for its own reads.
    root.reset();
    h().forget_roots();
    EXPECT_LT(millis_since(start), 200.0) << "the cancel waited";
    busy.drain();
    settle_helpers();
    for (const auto& probe : ran_on) {
        EXPECT_FALSE(probe().has_value()) << "a cancelled auto built one of its routes";
    }
}

// a build reads the alliance the loop read as it handed the build over, so the
// source is only ever called on the loop, even while the loop replaces it as
// builds run on the helpers.
TEST_F(RouteBuildTest, ABuildNeverCallsTheAllianceSource) {
    gate_->open();
    const std::thread::id loop = std::this_thread::get_id();
    auto off_loop = std::make_shared<std::atomic<int>>(0);
    auto source = [off_loop, loop] {
        if (std::this_thread::get_id() != loop) off_loop->fetch_add(1);
        return tempo::Alliance::Red;
    };
    tempo::detail::alliance_source_for_testing(source);
    std::vector<std::unique_ptr<RouteCommandCore>> commands;
    for (int i = 0; i < 8; ++i) commands.push_back(gated(false));
    for (auto& command : commands) command->warmup();
    // replace the source on the loop while the builds run: each replacement
    // destroys the callable the one before held.
    const auto until = Clock::now() + std::chrono::milliseconds(200);
    while (Clock::now() < until) {
        tempo::detail::alliance_source_for_testing(source);
        for (auto& command : commands) command->warmup();
    }
    for (auto& command : commands) {
        command->settle_warmup();
        const tempo::TempoAuto* warmed = command->upcoming_runtime();
        ASSERT_NE(warmed, nullptr);
        ASSERT_TRUE(warmed->runtime_alliance().has_value());
        EXPECT_EQ(*warmed->runtime_alliance(), tempo::Alliance::Red);
        EXPECT_TRUE(warmed->is_flipped());
    }
    EXPECT_EQ(off_loop->load(), 0) << "a helper thread called the alliance source";
}

// a Setlist step whose route is not the first of its run holds the chassis at
// rest while the route's build is in flight, whatever a drivetrain command
// before it left standing, and a cancel of the waiting step stops the chassis
// too.
TEST_F(RouteBuildTest, AJoinWaitingForItsBuildHoldsTheChassisAtRest) {
    using Access = tempo::detail::SetlistAccess;
    h().place({2, 2, 0});
    auto first = tempo::Composer::start_at(2, 2, 0).reset_odometry(true);
    first.to(6, 2);
    auto onward = tempo::Composer::start_at(6, 2, 0);
    onward.to(6, 6);
    setlist_test::FakeCommand nudge{"nudge", {}, 0};
    nudge.on_initialize = [this] { h().io().output(tempo::detail::RobotSpeeds{1.0, 0.0, 0.0}); };
    auto list = tempo::Setlist::named("held");
    list.drive(first);
    Access::run(list, Access::make_opaque(std::make_shared<int>(0), &nudge,
                                          std::vector<const void*>{Access::drive_requirement_token()},
                                          true));
    list.drive(onward);
    auto compiled = h().compile(list);
    compiled.run->mark_start(h().t);
    ASSERT_TRUE(h().run_step(compiled, 0, 20.0)) << "the first route never finished";
    ASSERT_TRUE(h().run_step(compiled, 1, 1.0)) << "the drive command never finished";
    ASSERT_EQ(h().speeds().vx_mps, 1.0) << "the drive command left no command standing";

    tempo::detail::RouteStep& join = *compiled.steps[2];
    tempo::detail::RouteCommandCore& route = Harness::connecting_step(join)->route();
    // on a robot, which never waits for a build, with both helpers busy so the
    // build stays in flight.
    route.waits_for_builds_for_testing(false);
    gate_->open();
    BusyHelper background;
    BusyHelper urgent(true);
    route.warmup();
    join.initialize();
    EXPECT_EQ(h().speeds().vx_mps, 0.0)
        << "the step left the drive command's speed standing while its build ran";
    for (int loop = 0; loop < 3; ++loop) {
        h().io().output(tempo::detail::RobotSpeeds{1.0, 0.0, 0.0});
        join.execute();
        EXPECT_EQ(h().speeds().vx_mps, 0.0) << "a loop waiting for the build left the chassis moving";
        EXPECT_FALSE(Harness::connected(join)) << "the join was decided before the build";
        EXPECT_EQ(route.runtime(), nullptr) << "the route started before its build landed";
    }
    h().io().output(tempo::detail::RobotSpeeds{1.0, 0.0, 0.0});
    join.end(true);
    EXPECT_EQ(h().speeds().vx_mps, 0.0) << "a cancel while waiting for the build left the chassis moving";
    urgent.drain();
    background.drain();
}

TEST_F(RouteBuildTest, EndingAMovingBuildWaitWritesZero) {
    for (const std::string ending : {"cancel", "end_when", "timeout"}) {
        SCOPED_TRACE(ending);
        h().place({2, 2, 0});
        bool end = false;
        auto listing = tempo::Setlist::named("moving wait").drive(
            tempo::Composer::start_at(2, 2, 0).limits(5, 1, 1).to(6, 2));
        if (ending == "end_when") listing.end_when([&] { return end; });
        if (ending == "timeout") listing.give_up_after(0.03);
        auto compiled = h().compile(listing);
        compiled.run->mark_start(h().t);
        ASSERT_TRUE(compiled.run->starts_first_route());
        auto io = h().io();
        io.measured = [] { return tempo::detail::RobotSpeeds{3, 0, 0}; };
        tempo::detail::RouteCompiler compiler(compiled.run, h().ops(), [io] { return io; });
        const auto definition = tempo::detail::SetlistAccess::freeze(listing);
        const auto node = tempo::detail::SetlistAccess::children(
            *tempo::detail::SetlistAccess::root(*definition)).front();
        auto join = compiler.compile(tempo::detail::SetlistAccess::composer(*node),
            tempo::detail::SetlistAccess::run(*node).whole(), false);
        auto& route = Harness::connecting_step(*join)->route();
        route.waits_for_builds_for_testing(false);
        BusyHelper background;
        BusyHelper urgent(true);
        route.warmup();
        join->initialize();
        EXPECT_NEAR(h().speeds().vx_mps, 2.98, 1e-9);
        h().t += 0.02;
        join->execute();
        EXPECT_NEAR(h().speeds().vx_mps, 2.96, 1e-9);
        EXPECT_EQ(route.runtime(), nullptr);
        h().t += 0.02;
        end = true;
        if (ending == "cancel") join->end(true);
        else {
            join->execute();
            EXPECT_TRUE(join->is_finished());
            EXPECT_EQ(h().speeds().vx_mps, 0.0);
            join->end(false);
        }
        EXPECT_EQ(h().speeds().vx_mps, 0.0);
    }
}


// a mixed blue and red Setlist whose alliance source answers neutral resolves
// its first route's origin, and a build presets that alliance: the runtime a
// warm-up builds stays consistent, a later warm-up keeps it, and a start adopts
// it rather than building again.
TEST_F(RouteBuildTest, AMixedSetlistOnANeutralSourceKeepsAndAdoptsWhatItWarms) {
    tempo::detail::alliance_source_for_testing([] { return tempo::Alliance::Neutral; });
    auto first = tempo::Composer::start_at(1, 2, 0).reset_odometry(true);
    first.to(3, 2);
    auto second = tempo::Composer::start_at(17, 18, std::numbers::pi)
                      .origin_alliance(tempo::Alliance::Red);
    second.to(16, 18);
    auto list = tempo::Setlist::named("mixed neutral");
    list.drive(first).drive(second);
    auto compiled = h().compile(list);
    std::vector<RouteCommandCore*> routes;
    for (std::size_t index : compiled.routes) {
        routes.push_back(&Harness::connecting_step(*compiled.steps[index])->route());
    }
    ASSERT_EQ(routes.size(), 2u);
    for (RouteCommandCore* route : routes) {
        // on a robot, which never waits for a build.
        route->waits_for_builds_for_testing(false);
        route->warmup();
        const tempo::TempoAuto* warmed = route->upcoming_runtime();
        ASSERT_NE(warmed, nullptr) << "the warm-up built no runtime";
        ASSERT_TRUE(warmed->runtime_alliance().has_value());
        EXPECT_EQ(*warmed->runtime_alliance(), tempo::Alliance::Blue);
        EXPECT_TRUE(warmed->warm_consistent()) << "a build resolved an alliance its runtime rejects";
        for (int i = 0; i < 3; ++i) route->warmup();
        EXPECT_EQ(route->upcoming_runtime(), warmed) << "a warm-up rebuilt a consistent runtime";
    }
    const tempo::TempoAuto* warmed = routes[0]->upcoming_runtime();
    h().place({1, 2, 0});
    routes[0]->initialize();
    EXPECT_FALSE(routes[0]->start_pending()) << "the start built its runtime again";
    EXPECT_EQ(routes[0]->runtime(), warmed) << "the start did not adopt the warmed runtime";
    routes[0]->end(true);
    routes[1]->discard_upcoming();
}

/// a 16 m by 8 m field that rotates about (8, 4): a route flipped on it lands
/// somewhere other than on the 20 m square `setlist_test::kPack` field.
constexpr const char* kSmallPack = R"toml(
[meta]
name = "Small"
year = 2026
schemaVersion = 1
tempoVersion = "^1.0"
[field]
lengthM = 16.0
widthM = 8.0
origin = "alwaysBlue"
[mirroring.alliance]
strategy = "centerRotate"
fieldCenterM = [8.0, 4.0]
[mirroring.naming]
allianceSwaps = []
symmetrySwaps = []
)toml";

// a configure on the loop while a build runs changes nothing the build reads:
// the build resolves its frame against the pack, and serializes the config, the
// loop had as it started the build, and that pack lives until the build is
// done although configure replaced it.
TEST_F(RouteBuildTest, AConfigureDuringABuildLeavesTheBuildOnWhatItStartedWith) {
    // a red route on the blue alliance runs flipped about the pack's center.
    auto route = tempo::Composer::start_at(2, 2, 0).origin_alliance(tempo::Alliance::Red);
    route.to(4, 2);
    auto definition = tempo::detail::ComposerAccess::freeze(route);
    auto command = h().standalone([definition, gate = gate_, threads = threads_] {
        threads->add();
        gate->pass();
        return tempo::detail::ComposerAccess::new_runtime(definition, Policy::Authored);
    });
    command->warmup();
    BusyHelper::await([&] { return threads_->ids().size() == 1; });
    tempo::detail::RobotConfig wider;
    wider.robot_radius_m = 0.45;
    tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(kSmallPack));
    tempo::Tempo::configure(wider);
    gate_->open();
    ASSERT_TRUE(command->has_upcoming()) << "the build failed";
    auto* built = const_cast<tempo::TempoAuto*>(command->upcoming_runtime());
    EXPECT_TRUE(built->is_flipped());
    // about (10, 10), the center of the pack the build started with; about the
    // replacing pack's (8, 4) it would be (14, 6).
    const auto built_start = GA::runtime_start_pose(*built);
    EXPECT_NEAR(built_start.x_m, 18.0, 1e-9);
    EXPECT_NEAR(built_start.y_m, 18.0, 1e-9);
    // a start adopts no runtime built on a pack Tempo has since replaced: the
    // replay loop builds one on the active pack, a robot's urgent helper does.
    const std::optional<Pose2d> start = command->upcoming_start();
    if (start) {
        EXPECT_NEAR(start->x_m, 14.0, 1e-9);
        EXPECT_NEAR(start->y_m, 6.0, 1e-9);
    }
    command->discard_upcoming();
}

// configure replaces the config and the pack again and again on the loop while
// builds run on both helpers; under AddressSanitizer a build that read the
// storage configure replaces, or a pack configure freed, fails the run.
TEST_F(RouteBuildTest, ConfigureRacingBuildsInFlightReadsNothingItReplaces) {
    gate_->open();
    tempo::detail::set_prebake_field_for_testing(
        [](void*, uint8_t, double, const double*, uint32_t, uint8_t, uint64_t) { return 0; });
    std::vector<std::unique_ptr<RouteCommandCore>> commands;
    for (int i = 0; i < 6; ++i) commands.push_back(gated(false));
    tempo::detail::RobotConfig circle;
    circle.robot_radius_m = 0.2;
    tempo::detail::RobotConfig polygon;
    polygon.robot_radius_m = 0.3;
    for (int i = 0; i < 96; ++i) {
        const double angle = 2.0 * std::numbers::pi * i / 96.0;
        polygon.footprint_vertices.push_back({0.3 * std::cos(angle), 0.3 * std::sin(angle)});
    }
    const auto until = Clock::now() + std::chrono::milliseconds(300);
    int configures = 0;
    while (Clock::now() < until) {
        // every command keeps a build in flight, half of them on the urgent
        // helper, each started on what Tempo has now.
        for (std::size_t i = 0; i < commands.size(); ++i) {
            RouteCommandCore& command = *commands[i];
            const tempo::detail::RouteBuild* build = command.build_for_testing();
            if (build == nullptr || build->landed()) {
                command.discard_upcoming();
                command.warmup();
                if (i % 2 == 1) command.hurry_build();
            }
        }
        const bool odd = (configures++ % 2) == 1;
        tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(
            odd ? kSmallPack : setlist_test::kPack));
        tempo::Tempo::configure(odd ? polygon : circle);
    }
    for (auto& command : commands) command->settle_warmup();
    settle_helpers();
    tempo::detail::set_prebake_field_for_testing({});
    EXPECT_GT(configures, 10) << "configure ran too few times to race the builds";
}

/// the control base the first leg of a runtime of `definition` built now runs.
std::string built_base(const std::shared_ptr<const void>& definition) {
    auto runtime = tempo::detail::ComposerAccess::new_runtime(definition, Policy::Authored);
    runtime->warm();
    return nlohmann::json::parse(tempo::detail::ComposerAccess::built_route_json(*runtime))
        ["segments"][0]["followBase"].get<std::string>();
}

// a leg with the standard control runs the base the drivetrain configured at
// each build resolves it to, however many runtimes of its route were built
// under another drivetrain before.
TEST_F(RouteBuildTest, AFrozenRouteRunsTheDrivetrainConfiguredAtEachBuild) {
    auto route = tempo::Composer::start_at(2, 2, 0);
    route.to(6, 2);
    const auto definition = tempo::detail::ComposerAccess::freeze(route);
    EXPECT_EQ(built_base(definition), "TRAJECTORY");
    tempo::detail::RobotConfig tank;
    tank.robot_radius_m = 0.2;
    tank.drivetrain_type = tempo::DrivetrainType::Differential;
    tank.track_width_m = 0.6;
    tempo::Tempo::configure(tank);
    EXPECT_EQ(built_base(definition), "DIFFERENTIAL");
    tempo::detail::RobotConfig swerve;
    swerve.robot_radius_m = 0.2;
    tempo::Tempo::configure(swerve);
    EXPECT_EQ(built_base(definition), "TRAJECTORY");
}

// a start compares a runtime built ahead of it with what it would build now:
// a config every build refuses is refused there too, and a config change the
// route never reads leaves the runtime adoptable.
TEST_F(RouteBuildTest, AdoptionRefusesWhatABuildRefusesAndIgnoresWhatTheRouteNeverReads) {
    auto route = tempo::Composer::start_at(2, 2, 0);
    route.to(6, 2);
    const auto definition = tempo::detail::ComposerAccess::freeze(route);
    auto warmed = tempo::detail::ComposerAccess::new_runtime(definition, Policy::Authored);
    warmed->warm();
    tempo::detail::RobotConfig capped;
    capped.robot_radius_m = 0.2;
    capped.terrain = capped.terrain.cap("a terrain this route never crosses", 1.0);
    tempo::Tempo::configure(capped);
    auto fresh = tempo::detail::ComposerAccess::new_runtime(definition, Policy::Authored);
    EXPECT_TRUE(tempo::detail::ComposerAccess::builds_as(*fresh, *warmed));
    tempo::detail::RobotConfig refused;
    refused.robot_radius_m = 0.2;
    refused.max_angular_acceleration_rad_s2 = std::numeric_limits<double>::quiet_NaN();
    tempo::Tempo::configure(refused);
    fresh = tempo::detail::ComposerAccess::new_runtime(definition, Policy::Authored);
    EXPECT_THROW((void)tempo::detail::ComposerAccess::builds_as(*fresh, *warmed),
                 std::invalid_argument);
}

// a Speed whose limits are not finite numbers is refused as reading the
// authoring query's answer refused it.
TEST_F(RouteBuildTest, ASpeedWithALimitThatIsNotANumberIsRefusedAsItIsRead) {
    tempo::detail::RobotConfig config;
    config.constraints.max_velocity_mps = std::numeric_limits<double>::quiet_NaN();
    EXPECT_THROW((void)tempo::speed_of(tempo::Speed::Full, config), nlohmann::json::type_error);
}

} // namespace
