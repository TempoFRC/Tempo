// a route command whose runtime plans in the core's robot mode, where no tick
// plans: a leg start whose plan a worker has not made holds, reading Waiting,
// while a robot that was moving slows within the leg's acceleration limit, and
// a leg whose plan cannot be taken at blocking-done holds in its blocking phase
// until a worker plans it from where the robot stands. The suite replays
// (TEMPO_PLANNING_MODE=replay), so the command's runtime asks for the robot
// mode itself, with no wait on a worker, so every plan not made before its tick
// holds for at least that tick. Mirrors Java TempoCommandRobotPlanningTest and
// Python test_robot_planning.

#include <gtest/gtest.h>

#include <cmath>
#include <memory>
#include <optional>
#include <utility>
#include <vector>

#include "internal/ComposerAccess.h"
#include "internal/PlanningMode.h"
#include "setlist_harness.h"
#include "tempo/detail/Native.h"
#include "geometry.h"

namespace {

// a test binary prints no planning-mode notice: its suite replays on purpose
[[maybe_unused]] const bool kNoticesOff = (tempo::detail::set_planning_notices(false), true);

using Phase = tempo::TempoAuto::Phase;
using Policy = tempo::detail::OccurrenceResetPolicy;
using setlist_test::FakeCommand;
using setlist_test::Harness;
using tempo::detail::RouteCommandCore;

// The core's test-only hold on the planning jobs this thread submits: while
// closed, a job waits in the gate, holding no worker, so a leg start holds for
// as many ticks as the test lets it. release() returns once every held plan
// has landed on its ticket, so the next tick takes it.
class PlanGate {
public:
    ~PlanGate() { call(kDrop); }
    void close() { call(kClose); }
    [[nodiscard]] bool holding() const { return call(kHeld) > 0; }
    [[nodiscard]] bool release() { return call(kRelease) == 0; }

private:
    static constexpr uint32_t kClose = 0, kHeld = 1, kRelease = 2, kDrop = 3;
    static uint32_t call(uint32_t op) { return tempo::native::symbols().test_plan_gate_v1(op); }
};

struct Seen {
    double t;
    Phase phase;
    int segment;
    tempo::detail::RobotSpeeds speeds;
    double heading_rad;
};

class RobotPlanningTest : public ::testing::Test {
protected:
    void SetUp() override {
        tempo::detail::RobotConfig config;
        config.robot_radius_m = 0.2;
        tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(setlist_test::kPack));
        tempo::Tempo::configure(config);
        harness_ = std::make_unique<Harness>();
    }
    void TearDown() override {
        harness_.reset();
        tempo::Tempo::reset_for_testing();
    }

    Harness& h() { return *harness_; }

    std::unique_ptr<Harness> harness_;
};

TEST_F(RobotPlanningTest, ARobotRuntimeHoldsAtBlockingDoneAndCoastsIntoAHeldLeg) {
    // the first leg's runBefore ends on its first execute; no look-ahead plans,
    // so each leg start asks a worker for its plan, and a stop at the first
    // target, which a robot that trails its commands reaches within tolerance
    // still slowing
    FakeCommand before{"before"};
    before.finish_after = 1;
    before.clock = &h().t;
    auto route = tempo::Composer::start_at(2, 2, 0)
                     .origin_alliance(tempo::Alliance::Neutral)
                     .preplan_ahead(0);
    route.to(8, 2).run_before(before.handle()).arrival(tempo::Arrival::Stop());
    route.to(14, 2);
    auto definition = tempo::detail::ComposerAccess::freeze(route);
    // A plan is held until the tick the test is waiting for has been recorded:
    // the first leg's plan from where the robot stands once its runBefore has
    // ended, and the second leg's while the robot is still moving. Every
    // other plan the first leg asks for is released as it is held. A release
    // returns once the plan has landed on its ticket, so the next tick takes
    // it before simulated time moves on.
    PlanGate gate;
    gate.close();
    bool held_in_blocking = false;
    bool held_while_moving = false;
    std::vector<Seen> seen;
    std::size_t skipped = 0;
    tempo::detail::HookPolicy hooks;
    hooks.scheduler = h().scheduler.port();
    tempo::detail::RouteIo io = h().io();
    // the drivetrain delivers 85% of each command
    io.output = [output = io.output](const tempo::detail::RobotSpeeds& speeds) {
        output({0.85 * speeds.vx_mps, 0.85 * speeds.vy_mps, speeds.omega_rad_ps});
    };
    io.ticked = [&seen, &skipped, this](tempo::TempoAuto& runtime,
                                        const tempo::detail::RobotSpeeds& speeds, double) {
        skipped = runtime.skipped_segment_indices().size();
        seen.push_back(
            {h().t, runtime.phase(), runtime.current_segment(), speeds, h().pose().heading_rad});
    };
    auto command = std::make_unique<RouteCommandCore>(
        [definition] {
            auto runtime = tempo::detail::ComposerAccess::new_runtime(definition, Policy::Authored);
            tempo::detail::ComposerAccess::robot_planning(*runtime, 0.0);
            return runtime;
        },
        std::move(io), h().ops(), std::move(hooks));
    // 0.5 m off the authored start, so blocking-done cannot take the plan made
    // from that start
    h().place({2, 2.5, 0});
    command->set_reset(false);
    command->initialize();
    h().scheduler.direct = true;
    for (int i = 0; i < 6000 && !command->is_finished(); ++i) {
        h().scheduler.begin_loop();
        command->execute();
        h().scheduler.loop();
        if (!held_while_moving && !seen.empty() && gate.holding()) {
            const Seen& last = seen.back();
            const bool after_hook = last.segment == 0 && last.phase == Phase::PreBlocking &&
                                    last.t > before.ended_at;
            const bool moving = last.segment == 1 && last.phase == Phase::Waiting &&
                                std::hypot(last.speeds.vx_mps, last.speeds.vy_mps) > 0.0;
            if (after_hook || moving || last.segment == 0) {
                ASSERT_TRUE(gate.release()) << "a held plan did not land";
                held_in_blocking = held_in_blocking || after_hook;
                held_while_moving = moving;
                if (!held_while_moving) gate.close();
            }
        }
        h().advance();
    }
    h().scheduler.direct = false;
    ASSERT_TRUE(held_in_blocking) << "the first leg's plan was held past its runBefore";
    ASSERT_TRUE(held_while_moving) << "the second leg's plan was held while the robot moved";
    ASSERT_TRUE(command->is_finished()) << "the route ends";
    EXPECT_EQ(skipped, 0u) << "a leg was skipped";

    // ticks of the first leg in its blocking phase after its runBefore ended:
    // the tick that notices the end signals blocking-done, and with no wait
    // on a worker the plan from where the robot stands cannot drive the leg
    // on that tick, so the leg holds through it, and through every later
    // tick its plan has not landed by
    int blocking_after_hook = 0;
    int coasting = 0;
    double worst = 0.0;
    const double limit = tempo::Tempo::config().constraints.max_acceleration_mps2;
    std::optional<std::pair<double, double>> previous;
    for (const Seen& tick : seen) {
        if (tick.segment == 0 && tick.phase == Phase::PreBlocking && tick.t > before.ended_at) {
            ++blocking_after_hook;
            EXPECT_EQ(std::hypot(tick.speeds.vx_mps, tick.speeds.vy_mps), 0.0)
                << "a robot at rest holds at rest";
        }
        const double c = std::cos(tick.heading_rad);
        const double s = std::sin(tick.heading_rad);
        const std::pair<double, double> field{tick.speeds.vx_mps * c - tick.speeds.vy_mps * s,
                                              tick.speeds.vx_mps * s + tick.speeds.vy_mps * c};
        if (tick.segment == 1 && tick.phase == Phase::Waiting) {
            if (std::hypot(field.first, field.second) > 0.0) ++coasting;
            if (previous) {
                worst = std::max(worst, std::hypot(field.first - previous->first,
                                                   field.second - previous->second) /
                                            Harness::kDt);
            }
        }
        previous = field;
    }
    EXPECT_GE(blocking_after_hook, 1) << "the first leg held in its blocking phase";
    EXPECT_GT(coasting, 0) << "the robot coasted into the second leg's hold";
    EXPECT_LE(worst, limit + 1e-6) << "a held tick changed the command at " << worst << " m/s²";
    EXPECT_LT(std::hypot(h().pose().x_m - 14.0, h().pose().y_m - 2.0), 0.1);
}

} // namespace
