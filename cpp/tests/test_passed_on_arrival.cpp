// run(Condition::passed(id)) on a leg whose element lies at or past the
// leg's end fires when the leg arrives, and the core names the trigger once
// when the route's runtime is built. Mirrors Java PassedOnArrivalTest.
//
// The scene is shared with the Java and Python suites, which pin the same
// console line: the leg from (1.5, 6.5) to (2.5, 5.0) heads toward the blue
// hub, whose center projects to 2.10 along it.
#include "internal/AllianceSource.h"
#include <gtest/gtest.h>

#include "console_capture.h"

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include "internal/ComposerAccess.h"
#include "internal/RoutesSaid.h"
#include "setlist_harness.h"
#include "tempo/Tempo.h"
#include "tempo/detail/Native.h"
#include "geometry.h"

namespace {

const Pose2d kStart{1.5, 6.5, 0.0};
constexpr const char* kLine =
    "[Tempo] passed(hubBlue) on the way to waypoint 1 fires on arrival: hubBlue projects to"
    " 2.10 of the way there, which ends at 1.00";
constexpr double kTickS = 0.02;

class PassedOnArrival : public ::testing::Test {
protected:
    void SetUp() override {
        tempo::detail::RobotConfig config;
        config.robot_radius_m = 0.46;
        tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::load(
            std::string(TEMPO_REPO_ROOT) + "/tests/fixtures/planning/fields/rebuilt2026Legacy.toml"));
        tempo::Tempo::configure(config);
    }
    void TearDown() override { tempo::Tempo::reset_for_testing(); }
};

tempo::Composer route(tempo::CommandHandle at_hub, tempo::CommandHandle next_leg) {
    return tempo::Composer::start_at(kStart)
        .origin_alliance(tempo::Alliance::Blue)
        .to(2.5, 5.0).run(tempo::Condition::passed("hubBlue"), at_hub)
        .to(2.5, 2.5).run(0, 1, next_leg);
}

std::size_t count_lines(const std::string& console, const std::string& line) {
    std::size_t matches = 0;
    std::size_t start = 0;
    while (start <= console.size()) {
        const std::size_t end = std::min(console.find('\n', start), console.size());
        if (console.substr(start, end - start) == line) {
            ++matches;
        }
        start = end + 1;
    }
    return matches;
}

} // namespace

TEST_F(PassedOnArrival, BuildingTheRuntimePrintsTheCoreLineOnceOnEitherAlliance) {
    for (const tempo::Alliance alliance : {tempo::Alliance::Blue, tempo::Alliance::Red}) {
        tempo::detail::alliance_source_for_testing([alliance] { return alliance; });
        // the same route says its line the first time it is built, not again.
        tempo::detail::forget_said_routes();
        int at_hub = 0;
        int next_leg = 0;
        auto composer = route(&at_hub, &next_leg);
        auto runtime = tempo::detail::ComposerAccess::new_runtime(composer);
        ::tempo::testing::capture_stderr();
        (void)GA::tick(*runtime, GA::runtime_start_pose(*runtime), 0.0);
        const std::string console = ::tempo::testing::captured_stderr();

        EXPECT_EQ(count_lines(console, kLine), 1u) << console;
    }
}

TEST_F(PassedOnArrival, AnElementAlongTheLegPrintsNothing) {
    int command = 0;
    const Pose2d start{2.0, 7.5, 0.0};
    auto composer = tempo::Composer::start_at(start)
        .origin_alliance(tempo::Alliance::Blue)
        .to(12.0, 7.5).run(tempo::Condition::passed("hubBlue"), &command);
    auto runtime = tempo::detail::ComposerAccess::new_runtime(composer);
    ::tempo::testing::capture_stderr();
    (void)GA::tick(*runtime, start, 0.0);
    const std::string console = ::tempo::testing::captured_stderr();

    EXPECT_EQ(console.find("[Tempo] passed("), std::string::npos) << console;
}

TEST_F(PassedOnArrival, TheTriggerFiresOnceAsTheLegArrives) {
    int at_hub = 0;
    int next_leg = 0;
    auto composer = route(&at_hub, &next_leg);
    auto runtime = tempo::detail::ComposerAccess::new_runtime(composer);
    const double tolerance_m = tempo::Tempo::config().default_translation_tolerance_m;
    // the core's integrator the Java and Python suites drive, without noise.
    const auto& symbols = tempo::native::symbols();
    auto pose = GA::runtime_start_pose(*runtime);
    void* sim = symbols.sim_physics_new(
        pose.x_m, pose.y_m, pose.heading_rad, kTickS, 0.0, 0.0, 0.0, 0.0, 0.0, 42);
    ASSERT_NE(sim, nullptr);
    double step[8] = {};
    std::vector<double> hub;
    std::vector<double> next;
    std::vector<tempo::CommandHandle> order;
    ::tempo::testing::capture_stderr();
    for (double t = 0.0; t <= 20.0 && !runtime->is_complete(t); t = step[6]) {
        const auto command = GA::tick(*runtime, pose, t);
        const tempo::TempoAuto::Phase phase = runtime->phase();
        if (phase == tempo::TempoAuto::Phase::PreBlocking
            || phase == tempo::TempoAuto::Phase::PostBlocking) {
            (void)runtime->drain_pending_blocking_commands();
            runtime->notify_blocking_done(t);
        } else if (phase == tempo::TempoAuto::Phase::Driving) {
            const auto target = GA::current_segment_target(*runtime);
            if (target && std::hypot(pose.x_m - target->x_m, pose.y_m - target->y_m)
                              <= tolerance_m) {
                runtime->notify_segment_arrived_by_tolerance(t);
            }
        }
        for (tempo::CommandHandle fired : runtime->drain_pending_schedule_commands()) {
            if (fired == &at_hub) hub.push_back(t);
            if (fired == &next_leg) next.push_back(t);
            if (fired == &at_hub || fired == &next_leg) order.push_back(fired);
        }
        (void)symbols.sim_physics_step(
            sim, command.vx_mps, command.vy_mps, command.omega_rad_ps, step);
        pose = Pose2d{step[3], step[4], step[5]};
    }
    symbols.sim_physics_free(sim);
    (void)::tempo::testing::captured_stderr();

    ASSERT_EQ(hub.size(), 1u);
    ASSERT_EQ(next.size(), 1u);
    // the two legs flow through waypoint 1 on one plan: passing it is leg 0's
    // arrival, which fires the hub trigger before leg 1's window starts, on the
    // same tick.
    EXPECT_NEAR(hub[0], next[0], 1e-9);
    EXPECT_EQ(order, (std::vector<tempo::CommandHandle>{&at_hub, &next_leg}));
}

// A route command starts the hook on the loop the leg arrives, the loop the
// recorded traces and SimRun fire it on, and one loop before the leg's
// run_after. Mirrors the Python route case and the Java sim scenario: the
// region centered at (8, 2) projects to 3.00 along the leg from (2, 2) to
// (4, 2).
constexpr const char* kBeyond = R"toml(
[[field.zones]]
id = "beyond"
type = "rectangle"
minM = [7.5, 1.5]
maxM = [8.5, 2.5]
)toml";

class PassedOnArrivalRoute : public ::testing::Test {
protected:
    void SetUp() override {
        tempo::detail::RobotConfig config;
        config.robot_radius_m = 0.2;
        tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(
            std::string(setlist_test::kPack) + kBeyond));
        tempo::Tempo::configure(config);
        tempo::detail::alliance_source_for_testing([] { return tempo::Alliance::Blue; });
        harness_ = std::make_unique<setlist_test::Harness>(
            std::vector<const setlist_test::Subsystem*>{&intake_});
    }
    void TearDown() override {
        harness_.reset();
        tempo::Tempo::reset_for_testing();
    }

    setlist_test::Subsystem intake_{"Intake"};
    std::unique_ptr<setlist_test::Harness> harness_;
};

TEST_F(PassedOnArrivalRoute, TheHookStartsOnTheLoopTheLegArrives) {
    setlist_test::Harness& h = *harness_;
    setlist_test::FakeCommand at_hub{"at hub", {}, 1};
    at_hub.clock = &h.t;
    setlist_test::FakeCommand after{"after", {}, 1};
    after.clock = &h.t;
    auto path = tempo::Composer::start_at(2, 2, 0).reset_odometry(true);
    path.to(4, 2)
        .run(tempo::Condition::passed("beyond"), at_hub.handle())
        .run_after(after.handle());
    auto list = tempo::Setlist::named("passed");
    list.drive(path);
    auto root = h.root(list);
    ASSERT_TRUE(h.run(*root, 0, 20.0));

    EXPECT_EQ(at_hub.events, (std::vector<std::string>{"initialize", "finished"}));
    EXPECT_EQ(after.events, (std::vector<std::string>{"initialize", "finished"}));
    EXPECT_NEAR(at_hub.started_at, after.started_at - setlist_test::Harness::kDt, 1e-9);
}

// The path's own hook and the run's leg hook on the same element start together
// on the arrival loop, a loop before the run's leg run_after, beside a whole-run
// run_during. Mirrors the Java and Python run cases.
TEST_F(PassedOnArrivalRoute, TheHooksStartOnTheLoopTheLegArrivesInARunWithItsOwnCommands) {
    setlist_test::Harness& h = *harness_;
    setlist_test::FakeCommand spin{"spin", {&intake_}, -1};
    spin.clock = &h.t;
    setlist_test::FakeCommand path_hook{"path hook", {}, 1};
    path_hook.clock = &h.t;
    setlist_test::FakeCommand run_hook{"run hook", {}, 1};
    run_hook.clock = &h.t;
    setlist_test::FakeCommand after{"after", {}, 1};
    after.clock = &h.t;
    auto path = tempo::Composer::start_at(2, 2, 0).reset_odometry(true);
    path.to(4, 2).run(tempo::Condition::passed("beyond"), path_hook.handle());
    auto list = tempo::Setlist::named("passed");
    list.drive(path)
        .run(0, 1, spin.handle())
        .at(1)
            .run(tempo::Condition::passed("beyond"), run_hook.handle())
            .run_after(after.handle());
    auto root = h.root(list);
    ASSERT_TRUE(h.run(*root, 0, 20.0));

    const std::vector<std::string> once{"initialize", "finished"};
    EXPECT_EQ(path_hook.events, once);
    EXPECT_EQ(run_hook.events, once);
    EXPECT_EQ(after.events, once);
    const double arrival = after.started_at - setlist_test::Harness::kDt;
    EXPECT_NEAR(path_hook.started_at, arrival, 1e-9);
    EXPECT_NEAR(run_hook.started_at, arrival, 1e-9);
    EXPECT_LT(spin.started_at, arrival);
    EXPECT_EQ(spin.events, (std::vector<std::string>{"initialize", "interrupted"}));
}
