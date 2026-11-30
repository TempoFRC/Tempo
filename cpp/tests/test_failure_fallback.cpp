// the .run_on_failure(...) fallback must fire when a leg hits its
// .give_up_after(...) deadline.
//
// the wpi driver ticks the auto BEFORE its DRIVING-phase failure watchdog runs,
// and fail_case_timeout_s is by construction the same deadline as the segment
// timeout. On the first tick past the deadline, tick_driving has therefore
// already transitioned to PostBlocking, and a watchdog that owned the
// scheduling would never evaluate, skipping recovery commands on every
// non-stall timeout. tick_driving queues the fallback into
// pending_schedule_commands on the timeout transition itself.

#include <gtest/gtest.h>

#include <algorithm>
#include <string>
#include <vector>

#include "tempo/Tempo.h"
#include "internal/ComposerAccess.h"
#include "internal/AutoRun.h"
#include "internal/RouteExecution.h"
#include "geometry.h"

namespace {

constexpr const char* kPack = R"toml(
[meta]
name = "FailureFallback"
year = 2026
version = 1

[field]
lengthM = 20.0
widthM = 20.0
origin = "alwaysBlue"
symmetry = "none"
)toml";

class FailureFallbackTest : public ::testing::Test {
protected:
    void SetUp() override {
        tempo::detail::RobotConfig config;
        config.constraints = {4.0, 3.0, 3.0, 0.0, 0.0};
        config.robot_radius_m = 0.3;
        tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(kPack));
        tempo::Tempo::configure(config);
    }
    void TearDown() override { tempo::Tempo::reset_for_testing(); }
};

// run the auto headless (wrapper-style drain loop) with the pose held at the
// start, collecting every fire-and-forget command it queues. Holding the pose
// means the leg can only end by clock.
std::vector<tempo::CommandHandle> run_collecting_scheduled(tempo::TempoAuto& auto_,
                                                           double max_s,
                                                           const Pose2d* arrive_at = nullptr) {
    std::vector<tempo::CommandHandle> scheduled;
    Pose2d pose{5.0, 10.0, 0.0};
    double t = 0.0;
    while (!auto_.is_complete(t) && t < max_s) {
        // completion is arrival-gated (2026-08-14): NORMAL requires reaching the target.
        GA::tick(auto_, (arrive_at != nullptr && t >= 0.1) ? *arrive_at : pose, t);
        auto drained = auto_.drain_pending_schedule_commands();
        scheduled.insert(scheduled.end(), drained.begin(), drained.end());
        if (auto_.phase() == tempo::TempoAuto::Phase::PreBlocking ||
            auto_.phase() == tempo::TempoAuto::Phase::PostBlocking) {
            auto_.drain_pending_blocking_commands();
            auto_.notify_blocking_done(t);
        }
        t += 0.02;
    }
    EXPECT_TRUE(auto_.is_complete(t)) << "auto should complete within the safety cap";
    return scheduled;
}

TEST_F(FailureFallbackTest, GiveUpTimeoutQueuesOnFailureFallbackExactlyOnce) {
    int fallback_storage = 0;
    tempo::CommandHandle fallback = &fallback_storage;

    // 10m leg with a 0.5s deadline: the trajectory cannot finish, so the leg
    // ends via the give-up timeout, the path on which the fallback has to be
    // queued by the timeout transition itself.
    auto composer = tempo::Composer::start_at(Pose2d{5.0, 10.0, 0.0});
    composer.origin_alliance(tempo::Alliance::Neutral)
        .to(15.0, 10.0)
        .give_up_after(0.5)
        .run_on_failure(fallback);
    auto auto_ = tempo::detail::ComposerAccess::new_runtime(composer);

    auto scheduled = run_collecting_scheduled(*auto_, 5.0);
    EXPECT_EQ(std::count(scheduled.begin(), scheduled.end(), fallback), 1)
        << "on_failure fallback must be queued exactly once on the give-up timeout";
}

TEST_F(FailureFallbackTest, NormalCompletionDoesNotQueueFallback) {
    int fallback_storage = 0;
    tempo::CommandHandle fallback = &fallback_storage;

    // short leg, generous deadline: trajectory completes on its own clock well
    // before the give-up timeout; the fallback must stay unfired.
    auto composer = tempo::Composer::start_at(Pose2d{5.0, 10.0, 0.0});
    composer.origin_alliance(tempo::Alliance::Neutral)
        .to(5.5, 10.0)
        .give_up_after(20.0)
        .run_on_failure(fallback);
    auto auto_ = tempo::detail::ComposerAccess::new_runtime(composer);

    Pose2d at_target{5.5, 10.0, 0.0};
    auto scheduled = run_collecting_scheduled(*auto_, 25.0, &at_target);
    EXPECT_EQ(std::count(scheduled.begin(), scheduled.end(), fallback), 0)
        << "fallback must not fire when the leg completes before the deadline";
}

// no give_up_after: a robot pinned at the start pose is what ends the leg. The
// core latches wedged() once 0.75 s pass without headway, and RouteExecution's
// watchdog starts the fallback in the run and moves the route on.
TEST_F(FailureFallbackTest, AStallWithoutADeadlineSchedulesTheFallbackAndMovesOn) {
    int fallback_storage = 0;
    tempo::CommandHandle fallback = &fallback_storage;

    const Pose2d start{5.0, 10.0, 0.0};
    auto composer = tempo::Composer::start_at(start);
    composer.origin_alliance(tempo::Alliance::Neutral)
        .to(15.0, 10.0)
        .run_on_failure(fallback)
        .to(5.0, 12.0);
    auto auto_ = tempo::detail::ComposerAccess::new_runtime(composer);
    ASSERT_FALSE(auto_->segments_view()[0].fail_case_timeout_s.has_value());

    std::vector<std::pair<tempo::CommandHandle, double>> scheduled;
    double t = 0.0;
    tempo::detail::CommandOps ops;
    ops.initialize = [&](tempo::CommandHandle h) { scheduled.emplace_back(h, t); };
    ops.execute = [](tempo::CommandHandle) {};
    ops.is_finished = [](tempo::CommandHandle) { return false; };
    ops.end = [](tempo::CommandHandle, bool) {};
    ops.requirements = [](tempo::CommandHandle) { return std::vector<const void*>{}; };
    ops.name = [](tempo::CommandHandle) { return std::string("recover"); };
    tempo::detail::AutoRun run(ops);
    tempo::detail::RouteExecution execution(ops, run, false, 0.0);
    while (t <= 3.0 && auto_->current_segment() < 1) {
        GA::tick(execution, *auto_, start, t, [](const tempo::detail::RobotSpeeds&) {});
        t += 0.02;
    }

    ASSERT_EQ(std::count_if(scheduled.begin(), scheduled.end(),
                            [&](const auto& s) { return s.first == fallback; }),
              1);
    const double at = std::find_if(scheduled.begin(), scheduled.end(),
                                   [&](const auto& s) { return s.first == fallback; })
                          ->second;
    EXPECT_GE(at, 0.75) << "a stall latches after 0.75 s without headway";
    EXPECT_LE(at, 1.5);
    EXPECT_GE(auto_->current_segment(), 1) << "the route moves past the stalled leg";
}

}  // namespace
