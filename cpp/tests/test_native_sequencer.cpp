// the core auto sequencer drives every route. There is no second one to fall
// back to, so what is pinned here is that it engages and that the host-side
// seams that survive it (a custom follower hook, arrive_within) still work
// through it. The C++ twin of Java's CoreSequencerEngagementTest.

#include <gtest/gtest.h>

#include <cmath>
#include <fstream>
#include <limits>
#include <memory>
#include <numbers>
#include <stdexcept>
#include <vector>

#include <nlohmann/json.hpp>

#include "tempo/Tempo.h"
#include "tempo/detail/Native.h"
#include "internal/CommandOps.h"
#include "internal/ComposerAccess.h"
#include "geometry.h"

namespace {

constexpr const char* kPack = R"toml(
[meta]
name = "NS"
year = 2026
version = 1

[field]
lengthM = 16.0
widthM = 8.0
origin = "alwaysBlue"
symmetry = "none"
)toml";

class NativeSequencerTest : public ::testing::Test {
protected:
    void SetUp() override {
        tempo::detail::RobotConfig config;
        config.constraints = {4.0, 3.0, 3.0, 0.0, 0.0};
        config.robot_radius_m = 0.3;
        tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(kPack));
        tempo::Tempo::configure(config);
    }
    void TearDown() override {
        tempo::Tempo::reset_for_testing();
    }
};

int g_tick_count = 0;
int g_marker = 0;

std::unique_ptr<tempo::TempoAuto> make_route() {
    auto composer = tempo::Composer::start_at(Pose2d{1.0, 4.0, 0.0});
    composer.origin_alliance(tempo::Alliance::Blue)
        .to(Translation2d{5.0, 4.0})
        .run(tempo::Condition::progress(0.5), &g_marker);
    composer.to(Translation2d{5.0, 2.0})
        .end_when([] { return g_tick_count >= 400; });
    composer.to(Translation2d{2.0, 2.0});
    return tempo::detail::ComposerAccess::new_runtime(composer);
}

// the commands of a route the robot follows exactly, heading integrated from each command: with
// nothing for feedback to correct, they are the plan's own turn
std::vector<double> followed_omegas(tempo::TempoAuto& runtime, Pose2d start, int ticks) {
    std::vector<double> omegas;
    double heading = start.heading_rad;
    for (int i = 0; i <= ticks; ++i) {
        const double omega =
            GA::tick(runtime, Pose2d{start.x_m, start.y_m, heading}, i * 0.02).omega_rad_ps;
        omegas.push_back(omega);
        heading += omega * 0.02;
    }
    return omegas;
}

} // namespace

TEST_F(NativeSequencerTest, ControllerAndEndWhenReplayTheFrozenTraces) {
    const auto& sym = tempo::native::symbols();
    for (const auto& [name, filtered] :
         std::vector<std::pair<std::string, bool>>{{"hooked", false}, {"hooked", true}, {"endWhen", false}}) {
        SCOPED_TRACE(name + (filtered ? " filter" : ""));
        tempo::detail::RobotConfig config;
        config.constraints = {5.0, 6.0, 8.1, 0.0, 0.0};
        config.gains = {3.0, 0.0, 0.1, 4.0, 0.0, 0.1};
        config.robot_radius_m = 0.46;
        config.obstacle_margin_m = 0.0;
        tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::load(
            std::string(TEMPO_REPO_ROOT) + "/tests/fixtures/planning/fields/rebuilt2026Legacy.toml"));
        tempo::Tempo::configure(config);
        std::ifstream input(std::string(TEMPO_REPO_ROOT) + "/tests/fixtures/sequencing/" + name + ".trace.json");
        const auto expected = nlohmann::json::parse(input);
        auto route = tempo::Composer::start_at(Pose2d{1.5, 6.5, 0.0});
        route.origin_alliance(tempo::Alliance::Blue);
        int count = 0;
        if (name == "hooked") {
            auto scale = [](const ChassisSpeeds& s) {
                return ChassisSpeeds{0.85 * s.vx.value(), 0.85 * s.vy.value(), 0.85 * s.omega.value()};
            };
            auto control = filtered
                ? tempo::Control::standard().then_filter(scale)
                : tempo::Control::custom([scale](const tempo::ControlContext& ctx) {
                    return scale(ChassisSpeeds(GA::suggested(ctx)));
                });
            route.to(Translation2d{2.5, 4.0}).control(control);
        } else {
            route.to(Translation2d{2.5, 1.5}).end_when([&] { return count >= 30; })
                .to(Translation2d{2.5, 6.0});
        }
        auto runtime = tempo::detail::ComposerAccess::new_runtime(route);
        // the traces were recorded on the stock curves
        auto document =
            nlohmann::json::parse(*tempo::TempoAutoTestAccess::route_json(*runtime));
        document["config"]["planningMode"] = "replay";
        document["config"]["fastestCurves"] = false;
        const std::string text = document.dump();
        void* on_stock_curves =
            sym.auto_new(tempo::Tempo::pack().handle(),
                         reinterpret_cast<const uint8_t*>(text.data()),
                         static_cast<uint32_t>(text.size()), 0);
        ASSERT_NE(on_stock_curves, nullptr) << sym.last_error();
        sym.auto_free(
            tempo::TempoAutoTestAccess::exchange_native(*runtime, on_stock_curves));
        auto free_sim = [&sym](void* sim) { sym.sim_physics_free(sim); };
        std::unique_ptr<void, decltype(free_sim)> sim(
            sym.sim_physics_new(1.5, 6.5, 0.0, 0.02, 0, 0, 0, 0, 0, 42), free_sim);
        ASSERT_NE(sim, nullptr);
        Pose2d pose{1.5, 6.5, 0.0};
        double now = 0.0;
        nlohmann::json phases = nlohmann::json::array();
        nlohmann::json legs = nlohmann::json::array();
        for (size_t i = 0; i < expected["ticks"]["t"].size(); ++i) {
            SCOPED_TRACE(i);
            ASSERT_FALSE(runtime->is_complete(now));
            const auto cmd = GA::tick(*runtime, pose, now);
            ++count;
            const auto phase = runtime->phase();
            if (phase == tempo::TempoAuto::Phase::Driving) {
                const auto target = GA::current_segment_target(*runtime);
                if (target && std::hypot(pose.x_m - target->x_m, pose.y_m - target->y_m) <= 0.05) {
                    runtime->notify_segment_arrived_by_tolerance(now);
                }
            }
            const std::string phase_name = phase == tempo::TempoAuto::Phase::Driving ? "DRIVING" : "DONE";
            if (phases.empty() || phases.back()[1] != phase_name) phases.push_back({now, phase_name});
            const int leg = runtime->current_segment();
            if (legs.empty() || legs.back()[1] != leg) legs.push_back({now, leg});
            EXPECT_TRUE(runtime->drain_pending_schedule_commands().empty());
            EXPECT_NEAR(now, expected["ticks"]["t"][i].get<double>(), 1e-9);
            EXPECT_NEAR(cmd.vx_mps, expected["ticks"]["vx"][i].get<double>(), 1e-9);
            EXPECT_NEAR(cmd.vy_mps, expected["ticks"]["vy"][i].get<double>(), 1e-9);
            EXPECT_NEAR(cmd.omega_rad_ps, expected["ticks"]["omega"][i].get<double>(), 1e-9);
            double step[8]{};
            ASSERT_EQ(sym.sim_physics_step(sim.get(), cmd.vx_mps, cmd.vy_mps, cmd.omega_rad_ps, step), 1);
            pose = Pose2d{step[3], step[4], step[5]};
            now = step[6];
        }
        EXPECT_TRUE(runtime->is_complete(now));
        EXPECT_NEAR(now, expected["durationS"].get<double>(), 1e-9);
        EXPECT_NEAR(pose.x_m, expected["finalPose"][0].get<double>(), 1e-9);
        EXPECT_NEAR(pose.y_m, expected["finalPose"][1].get<double>(), 1e-9);
        EXPECT_NEAR(pose.heading_rad, expected["finalPose"][2].get<double>(), 1e-9);
        EXPECT_EQ(phases, expected["phaseChanges"]);
        EXPECT_EQ(legs, expected["legChanges"]);
    }
}

TEST_F(NativeSequencerTest, EveryRouteRunsOnTheCoreSequencer) {
    auto auto_ = make_route();
    GA::tick(*auto_, Pose2d{1.0, 4.0, 0.0}, 0.0);
    EXPECT_TRUE(tempo::TempoAutoTestAccess::native_engaged(*auto_));
}

TEST_F(NativeSequencerTest, ComposerForwardsAngularAcceleration) {
    auto config = tempo::Tempo::config();
    config.replan.enabled = false;
    config.max_angular_velocity_rad_s = 2.0;
    config.max_angular_acceleration_rad_s2 = 0.5;
    tempo::Tempo::configure(config);
    const Pose2d start{2.0, 5.0, 0.0};
    auto composer = tempo::Composer::start_at(start);
    composer.origin_alliance(tempo::Alliance::Neutral).to(2.1, 5.0, std::numbers::pi / 2);
    auto runtime = tempo::detail::ComposerAccess::new_runtime(composer);
    const auto omegas = followed_omegas(*runtime, start, 100);
    for (std::size_t i = 1; i < omegas.size(); ++i) {
        EXPECT_LE(std::abs(omegas[i] - omegas[i - 1]), 0.5 * 0.02 + 1e-6) << "tick " << i;
    }
    EXPECT_GT(omegas.back(), 0.1);
}

TEST_F(NativeSequencerTest, InvalidInputsSlowTheRobotWithoutCallbacks) {
    auto config = tempo::Tempo::config();
    config.replan.enabled = false;
    config.max_angular_velocity_rad_s = 2.0;
    config.max_angular_acceleration_rad_s2 = 0.5;
    tempo::Tempo::configure(config);
    const Pose2d start{2.0, 5.0, 0.0};
    for (const bool invalid_time : {false, true}) {
        SCOPED_TRACE(invalid_time);
        int calls = 0;
        auto composer = tempo::Composer::start_at(start);
        composer.origin_alliance(tempo::Alliance::Neutral)
            .to(2.1, 5.0, std::numbers::pi / 2)
            .end_when([&calls] { ++calls; return false; });
        auto runtime = tempo::detail::ComposerAccess::new_runtime(composer);
        double omega = 0.0;
        for (int i = 0; i <= 100; ++i) {
            omega = GA::tick(*runtime, start, i * 0.02).omega_rad_ps;
        }
        ASSERT_GT(omega, 0.1);
        const int before = calls;
        const auto pose = invalid_time ? start : Pose2d{std::nan(""), 5.0, 0.0};
        const auto rejected = GA::tick(*runtime, pose, invalid_time ? std::nan("") : 2.02);
        if (invalid_time) {
            // no clock to slow the command over
            EXPECT_EQ(rejected.vx_mps, 0.0);
            EXPECT_EQ(rejected.vy_mps, 0.0);
            EXPECT_EQ(rejected.omega_rad_ps, 0.0);
        } else {
            // a loop without a pose slows the turn at the angular acceleration limit
            EXPECT_LT(rejected.omega_rad_ps, omega);
            EXPECT_GE(rejected.omega_rad_ps, omega - 0.5 * 0.02 - 1e-9);
        }
        EXPECT_EQ(calls, before);
        EXPECT_GT(GA::tick(*runtime, start, 2.04).omega_rad_ps, 0.0);
    }
}

TEST_F(NativeSequencerTest, LegAngularLimitsReachTheRuntime) {
    for (double robot_alpha : {0.0, 0.5}) {
        auto config = tempo::Tempo::config();
        config.replan.enabled = false;
        config.max_angular_velocity_rad_s = 2.0;
        config.max_angular_acceleration_rad_s2 = robot_alpha;
        tempo::Tempo::configure(config);
        const Pose2d start{2.0, 5.0, 0.0};
        auto composer = tempo::Composer::start_at(start);
        composer.origin_alliance(tempo::Alliance::Neutral).limits(4, 3, 4, 0.1, 0.2)
            .to(2.1, 5.0, std::numbers::pi / 2);
        auto runtime = tempo::detail::ComposerAccess::new_runtime(composer);
        const auto omegas = followed_omegas(*runtime, start, 100);
        for (std::size_t i = 1; i < omegas.size(); ++i) {
            EXPECT_LE(std::abs(omegas[i]), 0.1 + 1e-6);
            EXPECT_LE(std::abs(omegas[i] - omegas[i - 1]), 0.2 * 0.02 + 1e-6);
        }
        EXPECT_GT(omegas.back(), 0.01);
    }
}

TEST_F(NativeSequencerTest, DrainedFiredTriplesStayInsideTheRouteTheyName) {
    int during = 0;
    auto composer = tempo::Composer::start_at(Pose2d{1.0, 4.0, 0.0});
    composer.origin_alliance(tempo::Alliance::Blue)
        .to(Translation2d{5.0, 4.0})
        .run(tempo::Condition::progress(0.5), &g_marker);
    tempo::detail::ComposerAccess::plant_run_during(composer, &during);
    auto auto_ = tempo::detail::ComposerAccess::new_runtime(composer);

    // the leg declares one run_during command (kind 0) and one timed trigger
    // (kind 1), so index 0 of each is what the core can name for it.
    EXPECT_EQ(tempo::TempoAutoTestAccess::resolve_fired(*auto_, {0, 0, 0, 0, 1, 0}),
              (std::vector<tempo::CommandHandle>{&during, &g_marker}));

    // a triple the route cannot answer is refused rather than read past the end.
    EXPECT_THROW(tempo::TempoAutoTestAccess::resolve_fired(*auto_, {9, 0, 0}),
                 std::out_of_range);
    EXPECT_THROW(tempo::TempoAutoTestAccess::resolve_fired(*auto_, {0, 0, 7}),
                 std::out_of_range);
    EXPECT_THROW(tempo::TempoAutoTestAccess::resolve_fired(*auto_, {0, 1, 7}),
                 std::out_of_range);
}

TEST_F(NativeSequencerTest, HookedControlRunsHostSideOnTheCoreSuggestion) {
    tempo::detail::RobotSpeeds suggestion;
    int calls = 0;
    auto composer = tempo::Composer::start_at(Pose2d{1.0, 4.0, 0.0});
    composer.origin_alliance(tempo::Alliance::Blue)
        .to(Translation2d{5.0, 4.0})
        .control(tempo::Control::custom([&](const tempo::ControlContext& ctx) {
            ++calls;
            suggestion = GA::suggested(ctx);
            return ChassisSpeeds{
                0.5 * suggestion.vx_mps, 0.5 * suggestion.vy_mps,
                0.5 * suggestion.omega_rad_ps};
        }));
    auto hooked = tempo::detail::ComposerAccess::new_runtime(composer);
    bool moved = false;
    for (int i = 0; i < 25; ++i) {
        const Pose2d pose{1.0, 4.0, 0.0};
        const double t = i * 0.02;
        auto h = GA::tick(*hooked, pose, t);
        EXPECT_EQ(calls, i + 1);
        const auto p = suggestion;
        EXPECT_NEAR(h.vx_mps, 0.5 * p.vx_mps, 1e-12);
        EXPECT_NEAR(h.vy_mps, 0.5 * p.vy_mps, 1e-12);
        EXPECT_NEAR(h.omega_rad_ps, 0.5 * p.omega_rad_ps, 1e-12);
        moved = moved || std::hypot(p.vx_mps, p.vy_mps) > 0.1;
    }
    EXPECT_TRUE(tempo::TempoAutoTestAccess::native_engaged(*hooked));
    EXPECT_TRUE(moved) << "the probe must actually command motion";
}

TEST_F(NativeSequencerTest, ArriveWithinReachesTheSimulation) {
    // the SimRun harness must honor a segment's arrive_within override rather
    // than the config default, so the loose-tolerance run never ends later than
    // the tight one: a leg that ends at rest arrives once its reference has
    // slowed to rest, wherever the tolerance lets the robot stand. Pinned in all
    // three bindings.
    auto duration = [](double tol_m) {
        auto composer = tempo::Composer::start_at(Pose2d{1.0, 4.0, 0.0});
        composer.origin_alliance(tempo::Alliance::Blue)
            .to(Translation2d{5.0, 4.0})
            .arrive_within(tol_m, 10.0 * std::numbers::pi / 180.0);
        return tempo::SimRun::of(std::move(composer)).go().duration_s();
    };
    EXPECT_LE(duration(0.6), duration(0.03)) << "loose tolerance arrived later";
}

TEST_F(NativeSequencerTest, SimRunRecordsWhichHooksFiredAndInWhatOrder) {
    // SimRun records the hooks a route schedules (run_before, run_during, run on
    // a progress and a match_time condition, and run_after), each with the phase
    // it fired in and in the order they fired, and SimAssert checks them by
    // name. Mirrors Java SimRunTest and Python test_native_sequencer.py.
    struct Named { std::string name; };
    tempo::detail::CommandOps ops;
    ops.requirements = [](tempo::CommandHandle) { return std::vector<const void*>{}; };
    ops.name = [](tempo::CommandHandle handle) { return static_cast<Named*>(handle)->name; };
    tempo::detail::install_command_ops(ops);
    Named deploy{"deploy"}, intake{"intake"}, aim{"aim"}, spin_up{"spinUp"}, shoot{"shoot"};
    auto route = [&] {
        auto composer = tempo::Composer::start_at(Pose2d{1.0, 4.0, 0.0});
        composer.origin_alliance(tempo::Alliance::Blue)
            .to(Translation2d{5.0, 4.0})
            .run_before(tempo::CommandHandle{&deploy})
            .run(0.0, 1.0, tempo::CommandHandle{&intake})
            .run(tempo::Condition::progress(0.75), tempo::CommandHandle{&aim})
            .run(tempo::Condition::match_time(0.5), tempo::CommandHandle{&spin_up})
            .run_after(tempo::CommandHandle{&shoot});
        return composer;
    };

    auto run = tempo::SimRun::of(route());
    run.go();
    for (const char* name : {"deploy", "intake", "aim", "spinUp", "shoot"}) {
        EXPECT_TRUE(run.fired_any(name)) << name;
    }
    EXPECT_FALSE(run.fired_any("neverAuthored"));
    EXPECT_TRUE(std::isnan(run.first_fired_at("neverAuthored")));
    for (const auto& fired : run.fired()) {
        EXPECT_EQ(fired.segment_index, 0) << fired.name;
        if (fired.name == "deploy") EXPECT_EQ(fired.phase, tempo::TempoAuto::Phase::PreBlocking);
        if (fired.name == "shoot") EXPECT_EQ(fired.phase, tempo::TempoAuto::Phase::PostBlocking);
    }
    EXPECT_EQ(run.fired().front().command, static_cast<tempo::CommandHandle>(&deploy));

    EXPECT_NO_THROW(tempo::SimAssert::that(route())
                        .fires_in_order({"deploy", "intake", "aim", "shoot"})
                        .never_fires("neverAuthored")
                        .check());
    // the message the first broken bound throws, once `configure` sets it
    auto message = [&](auto configure) {
        tempo::SimAssert check = tempo::SimAssert::that(route());
        configure(check);
        try {
            check.check();
        } catch (const std::runtime_error& error) {
            return std::string(error.what());
        }
        return std::string();
    };
    EXPECT_NE(message([](tempo::SimAssert& a) { a.fires("neverAuthored"); }).find("never fired"),
              std::string::npos);
    EXPECT_NE(message([](tempo::SimAssert& a) { a.fires_in_order({"shoot", "deploy"}); })
                  .find("out of order"),
              std::string::npos);
    EXPECT_NE(message([](tempo::SimAssert& a) { a.never_fires("deploy"); })
                  .find("hook \"deploy\" fired at"),
              std::string::npos);
    tempo::detail::reset_command_ops_for_testing();
}

TEST_F(NativeSequencerTest, NativeFaultStopsAndLatchesWithOrWithoutCustomControl) {
    for (bool custom : {false, true}) {
        SCOPED_TRACE(custom);
        int hook_calls = 0;
        int predicate_calls = 0;
        auto composer = tempo::Composer::start_at(Pose2d{1.0, 4.0, 0.0});
        composer.origin_alliance(tempo::Alliance::Neutral);
        if (custom) {
            composer.control(tempo::Control::custom([&](const tempo::ControlContext&) {
                ++hook_calls;
                return ChassisSpeeds{1.0, 0.0, 0.0};
            }));
        }
        composer.to(Translation2d{5.0, 4.0}).end_when([&] {
            ++predicate_calls;
            return false;
        });
        auto runtime = tempo::detail::ComposerAccess::new_runtime(composer);
        const Pose2d start{1.0, 4.0, 0.0};
        GA::tick(*runtime, start, 0.0);
        ASSERT_EQ(runtime->phase(), tempo::TempoAuto::Phase::Driving);
        const int before_hooks = hook_calls;
        tempo::TempoAutoTestAccess::fault_next_tick(*runtime);
        const auto command = GA::tick(*runtime, start, 0.02);
        EXPECT_DOUBLE_EQ(command.vx_mps, 0.0);
        EXPECT_DOUBLE_EQ(command.vy_mps, 0.0);
        EXPECT_DOUBLE_EQ(command.omega_rad_ps, 0.0);
        EXPECT_EQ(hook_calls, before_hooks);
        EXPECT_EQ(runtime->phase(), tempo::TempoAuto::Phase::Cancelled);
        EXPECT_TRUE(runtime->is_complete(0.02));
        ASSERT_TRUE(runtime->tick_fault().has_value());
        EXPECT_NE(runtime->tick_fault()->find("auto handle is null"), std::string::npos);
        const auto reason = runtime->tick_fault();
        const int fault_predicates = predicate_calls;
        for (int i = 2; i < 6; ++i) {
            EXPECT_DOUBLE_EQ(GA::tick(*runtime, start, i * 0.02).vx_mps, 0.0);
        }
        EXPECT_EQ(predicate_calls, fault_predicates);
        EXPECT_EQ(hook_calls, before_hooks);
        EXPECT_EQ(runtime->tick_fault(), reason);
    }
}

TEST_F(NativeSequencerTest, NativeFaultDiscardsCommandsQueuedBeforeTheFailedTick) {
    int before = 0;
    int during = 0;
    auto composer = tempo::Composer::start_at(Pose2d{1.0, 4.0, 0.0});
    composer.origin_alliance(tempo::Alliance::Neutral)
        .to(Translation2d{5.0, 4.0}).run_before(&before).run(0, 1, &during);
    auto runtime = tempo::detail::ComposerAccess::new_runtime(composer);
    GA::tick(*runtime, Pose2d{1.0, 4.0, 0.0}, 0.0);
    ASSERT_EQ(runtime->phase(), tempo::TempoAuto::Phase::PreBlocking);
    runtime->notify_blocking_done(0.01);
    tempo::TempoAutoTestAccess::fault_next_tick(*runtime);
    EXPECT_DOUBLE_EQ(GA::tick(*runtime, Pose2d{1.0, 4.0, 0.0}, 0.02).vx_mps, 0.0);
    ASSERT_EQ(runtime->phase(), tempo::TempoAuto::Phase::Cancelled);
    EXPECT_TRUE(runtime->drain_pending_schedule_commands().empty());
    EXPECT_TRUE(runtime->drain_pending_schedule_commands().empty());
    EXPECT_TRUE(runtime->drain_pending_blocking_commands().empty());
}

// a tick writes at most 64 firings and a drain at most 64. A full drain may
// leave more queued, so the drain after a tick or a notification goes on until
// a pass comes back short, and all 70 hooks start on the loop they fire.
TEST_F(NativeSequencerTest, SeventyHooksAllDrainOnTheLoopTheyFire) {
    for (const bool blocked : {false, true}) {
        std::vector<int> hooks(70);
        auto composer = tempo::Composer::start_at(Pose2d{1.0, 4.0, 0.0});
        composer.origin_alliance(tempo::Alliance::Neutral).to(Translation2d{15.0, 4.0});
        int before = 0;
        if (blocked) {
            composer.run_before(&before);
        }
        std::vector<tempo::CommandHandle> expected;
        // more than the 64 triggers a leg may carry, on the leg-entry list.
        for (int& hook : hooks) {
            tempo::detail::ComposerAccess::plant_run_during(composer, &hook);
            expected.push_back(&hook);
        }
        auto runtime = tempo::detail::ComposerAccess::new_runtime(composer);
        GA::tick(*runtime, Pose2d{1.0, 4.0, 0.0}, 0.0);
        if (blocked) {
            ASSERT_EQ(runtime->phase(), tempo::TempoAuto::Phase::PreBlocking);
            EXPECT_TRUE(runtime->drain_pending_schedule_commands().empty());
            runtime->notify_blocking_done(0.02);
        }
        EXPECT_EQ(runtime->drain_pending_schedule_commands(), expected) << "blocked=" << blocked;
        EXPECT_TRUE(runtime->drain_pending_schedule_commands().empty());
    }
}

// an end_when predicate that throws while the auto is ticked directly cancels
// the core run before the exception reaches the caller, as Java's and
// Python's TempoAuto.tick do. It is not a tick fault. The run reads Cancelled
// and complete, and the next tick commands zero.
TEST_F(NativeSequencerTest, ThrowingEndWhenCancelsTheCoreRunBeforeItReachesTheCaller) {
    bool throw_next = false;
    auto composer = tempo::Composer::start_at(Pose2d{1.0, 4.0, 0.0});
    composer.origin_alliance(tempo::Alliance::Neutral).to(Translation2d{5.0, 4.0}).end_when([&] {
        if (throw_next) {
            throw_next = false;
            throw std::runtime_error("beam break read failed");
        }
        return false;
    });
    auto runtime = tempo::detail::ComposerAccess::new_runtime(composer);
    const Pose2d start{1.0, 4.0, 0.0};
    bool moving = false;
    double t = 0.0;
    for (int i = 0; i < 25 && !moving; ++i, t += 0.02) {
        const auto command = GA::tick(*runtime, start, t);
        moving = command.vx_mps != 0.0 || command.vy_mps != 0.0;
    }
    ASSERT_TRUE(moving) << "the route must be driving before the predicate throws";

    throw_next = true;
    EXPECT_THROW(
        {
            try {
                GA::tick(*runtime, start, t);
            } catch (const std::runtime_error& error) {
                EXPECT_STREQ(error.what(), "beam break read failed");
                throw;
            }
        },
        std::runtime_error);
    t += 0.02;

    EXPECT_EQ(runtime->phase(), tempo::TempoAuto::Phase::Cancelled)
        << "the core run is cancelled before the exception leaves the tick";
    EXPECT_TRUE(runtime->is_complete(t));
    EXPECT_FALSE(runtime->tick_fault().has_value()) << "a robot-code exception is not a tick fault";
    const auto after = GA::tick(*runtime, start, t);
    EXPECT_DOUBLE_EQ(after.vx_mps, 0.0);
    EXPECT_DOUBLE_EQ(after.vy_mps, 0.0);
    EXPECT_DOUBLE_EQ(after.omega_rad_ps, 0.0);
    EXPECT_EQ(runtime->phase(), tempo::TempoAuto::Phase::Cancelled);
}

namespace {

struct PoseLossRun {
    std::vector<double> fired;
    double moving = std::numeric_limits<double>::quiet_NaN();
};

// the second of each tick on which a match_time(2) hook came out and of the
// first tick that commanded motion, the pose non-finite from `lost_from` to
// `lost_until`; every tick without a pose slows the command toward a stop.
PoseLossRun match_time_and_drive_across(double lost_from, double lost_until) {
    int hook = 0;
    auto composer = tempo::Composer::start_at(Pose2d{1.0, 4.0, 0.0});
    composer.origin_alliance(tempo::Alliance::Neutral)
        .to(Translation2d{15.0, 4.0})
        .run(tempo::Condition::match_time(2.0), &hook);
    auto runtime = tempo::detail::ComposerAccess::new_runtime(composer);
    const Pose2d start{1.0, 4.0, 0.0};
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const Pose2d lost{nan, nan, nan};
    PoseLossRun run;
    double last_speed = 0.0;
    for (int i = 0; i < 400; ++i) {
        const double now = i * 0.02;
        const bool without_pose = now >= lost_from - 1e-9 && now < lost_until - 1e-9;
        const auto speeds = GA::tick(*runtime, without_pose ? lost : start, now);
        for (tempo::CommandHandle command : runtime->drain_pending_schedule_commands()) {
            if (command == &hook) run.fired.push_back(now);
        }
        const double speed = std::hypot(speeds.vx_mps, speeds.vy_mps);
        if (without_pose) {
            EXPECT_LE(speed, last_speed + 1e-12) << "a tick without a pose slows, at " << now;
        } else if (std::isnan(run.moving) && speeds.vx_mps != 0.0) {
            run.moving = now;
        }
        last_speed = speed;
    }
    return run;
}

} // namespace

// match_time counts from the auto's start, the first tick, with a pose or
// without one: missing for the first 3 s, match_time(2) fires at 2 s, and the
// leg drives only once a pose arrives.
TEST_F(NativeSequencerTest, MatchTimeCountsFromTheFirstTickWhenThePoseIsMissingAtTheStart) {
    const PoseLossRun run = match_time_and_drive_across(0.0, 3.0);
    ASSERT_EQ(run.fired.size(), 1u);
    EXPECT_NEAR(run.fired[0], 2.0, 1e-9);
    EXPECT_GE(run.moving, 3.0 - 1e-9);
}

// a loss from 1 s to 5 s: match_time(2) fires at 2 s, during the loss.
TEST_F(NativeSequencerTest, MatchTimeFiresOnTimeWhileThePoseIsLost) {
    const PoseLossRun run = match_time_and_drive_across(1.0, 5.0);
    ASSERT_EQ(run.fired.size(), 1u);
    EXPECT_NEAR(run.fired[0], 2.0, 1e-9);
    EXPECT_LT(run.moving, 1.0);
}
