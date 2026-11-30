// a Setlist's routes flow through their joins: a route followed by another
// ends moving into it, and the next route starts from that motion on the loop
// the first ends, with no loop commanding zero between them. The join stops
// where something is authored to happen at rest there. Mirrors the Python
// test_setlist_flow.py and Java SetlistFlowTest.

#include "internal/AllianceSource.h"
#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <memory>
#include <optional>
#include <vector>
#include <atomic>
#include <chrono>
#include <future>
#include <stdexcept>
#include <thread>
#include <fstream>
#include <string>
#include <variant>

#include <nlohmann/json.hpp>

#include "setlist_harness.h"
#include "test_access.h"
#include "test_time.h"
#include "geometry.h"
#include "internal/Background.h"
#include "internal/RouteSteps.h"

namespace {

using setlist_test::Harness;

tempo::Composer route(const Pose2d& start, const Pose2d& end) {
    return tempo::Composer::start_at(start).to(end);
}

double speed(const tempo::detail::RobotSpeeds& speeds) {
    return std::hypot(speeds.vx_mps, speeds.vy_mps);
}

class SetlistFlowTest : public ::testing::Test {
protected:
    void SetUp() override {
        tempo::detail::RobotConfig config;
        config.robot_radius_m = 0.2;
        config.constraints = tempo::TrajectoryConstraints{5.0, 6.0, 7.0, 0.0, 0.0};
        tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(setlist_test::kPack));
        tempo::Tempo::configure(config);
        tempo::detail::alliance_source_for_testing([] { return tempo::Alliance::Blue; });
        harness_ = std::make_unique<Harness>();
    }
    void TearDown() override {
        harness_.reset();
        tempo::Tempo::reset_for_testing();
    }

    Harness& h() { return *harness_; }

    /// run `setlist` as its root command runs it, from where its first route
    /// starts.
    void run(tempo::Setlist& setlist, const Pose2d& from) {
        h().place(from);
        auto root = h().root(setlist);
        ASSERT_TRUE(h().run(*root, 0, 20.0)) << "the auto finishes";
    }

    /// the speeds commanded on the loops the robot stood with x between
    /// `from` and `to`.
    std::vector<double> speeds_along(double from, double to) const {
        std::vector<double> out;
        for (const auto& tick : harness_->ticks) {
            if (tick.pose.x_m > from && tick.pose.x_m < to) out.push_back(speed(tick.speeds));
        }
        return out;
    }

private:
    std::unique_ptr<Harness> harness_;
};

TEST_F(SetlistFlowTest, ARouteEndingOnTheNextRoutesStartFlowsThroughTheJoin) {
    auto first = route({2, 2, 0}, {5, 2, 0}).reset_odometry(true);
    auto second = route({5, 2, 0}, {8, 2.8, 0});
    auto flowing = tempo::Setlist::named("flowing");
    flowing.drive(first).drive(second);
    run(flowing, {2, 2, 0});
    const auto around = speeds_along(4.85, 5.15);
    ASSERT_FALSE(around.empty()) << "the robot never reached the join";
    for (double value : around) {
        EXPECT_GT(value, 0.5) << "the robot slowed to " << value << " m/s at the join";
    }
    ASSERT_FALSE(h().writes.empty());
    EXPECT_EQ(speed(h().writes.back().speeds), 0.0) << "the auto's last route ends at rest";
}

TEST_F(SetlistFlowTest, OneCommandReachesTheDrivetrainOnEachLoopOfTheJoin) {
    auto first = route({2, 2, 0}, {5, 2, 0}).reset_odometry(true);
    auto second = route({5, 2, 0}, {8, 2.8, 0});
    auto auto_ = tempo::Setlist::named("one writer");
    auto_.drive(first).drive(second);
    run(auto_, {2, 2, 0});
    std::map<long long, int> per_loop;
    for (const auto& write : h().writes) {
        if (write.by == "route") ++per_loop[std::llround(write.t * 1e6)];
    }
    ASSERT_FALSE(per_loop.empty());
    const long long last = per_loop.rbegin()->first;
    // the route that ends hands its loop to the next, which sends that loop's
    // command; only the auto's last loop writes twice, its command and then its
    // stop
    for (const auto& [loop, count] : per_loop) {
        if (loop != last) EXPECT_EQ(count, 1) << "loop " << loop;
    }
}

TEST_F(SetlistFlowTest, ADriveToTheNextStartFlowsInAndOut) {
    auto first = route({2, 2, 0}, {5, 2, 0}).reset_odometry(true);
    // the next route starts 0.8 m on: a drive to its start comes between
    auto second = route({5.8, 2, 0}, {9, 2.8, 0});
    auto connected = tempo::Setlist::named("connected");
    connected.drive(first).drive(second);
    run(connected, {2, 2, 0});
    const auto moving = speeds_along(4.7, 6.1);
    ASSERT_FALSE(moving.empty());
    for (double value : moving) {
        EXPECT_GT(value, 0.5) << "the robot slowed to " << value << " m/s on the way";
    }
}

TEST_F(SetlistFlowTest, ARouteAuthoredToStopAtItsEndStillStops) {
    auto first = route({2, 2, 0}, {5, 2, 0}).arrival(tempo::Arrival::Stop()).reset_odometry(true);
    auto second = route({5, 2, 0}, {8, 2.8, 0});
    auto stopped = tempo::Setlist::named("stopped");
    stopped.drive(first).drive(second);
    run(stopped, {2, 2, 0});
    const auto near = speeds_along(4.9, 5.1);
    ASSERT_FALSE(near.empty());
    EXPECT_LT(*std::min_element(near.begin(), near.end()), 0.05)
        << "the robot passed the stop moving";
}

TEST_F(SetlistFlowTest, AStepBetweenTwoRoutesStopsTheRobotForIt) {
    auto first = route({2, 2, 0}, {5, 2, 0}).reset_odometry(true);
    auto second = route({5, 2, 0}, {8, 2.8, 0});
    auto stand = tempo::Setlist::named("stand");
    stand.drive(first).wait(tempo_test::Seconds{0.04}).drive(second);
    run(stand, {2, 2, 0});
    const auto zero = std::count_if(h().writes.begin(), h().writes.end(), [](const auto& write) {
        return write.by == "route" && speed(write.speeds) == 0.0;
    });
    EXPECT_GE(zero, 2) << "the first route stops before the step, and the last at the end";
}

TEST_F(SetlistFlowTest, TheNextRoutePlansItsFirstLegBeforeTheJoin) {
    auto first = route({2, 2, 0}, {5, 2, 0}).reset_odometry(true);
    auto second = route({5, 2, 0}, {8, 2.8, 0});
    auto ahead = tempo::Setlist::named("ahead");
    ahead.drive(first).drive(second);
    h().place({2, 2, 0});
    auto root = h().root(ahead);
    // the run the warm-up compiles is the one the next start runs
    root->warmup();
    const std::vector<tempo::detail::RouteCommandCore*> routes = root->upcoming_routes();
    ASSERT_EQ(routes.size(), 2u);
    ASSERT_TRUE(h().run(*root, 0, 20.0));
    const auto asked = routes[1]->expected_entry_for_testing();
    ASSERT_TRUE(asked.has_value()) << "the next route was never asked to plan ahead";
    // the handoff the first route planned: its end, moving along +x
    EXPECT_NEAR((*asked)[0], 5.0, 1e-9);
    EXPECT_NEAR((*asked)[1], 2.0, 1e-9);
    EXPECT_GT((*asked)[3], 0.5);
    EXPECT_NEAR((*asked)[4], 0.0, 1e-6);
}

TEST_F(SetlistFlowTest, AHeadingTheNextRouteStartsOffFromStopsTheJoin) {
    auto first = route({2, 2, 0}, {5, 2, 0}).reset_odometry(true);
    auto second = route({5, 2, 1.0}, {8, 2.8, 1.0});
    auto turned = tempo::Setlist::named("turned");
    turned.drive(first).drive(second);
    run(turned, {2, 2, 0});
    const auto near = speeds_along(4.9, 5.1);
    ASSERT_FALSE(near.empty());
    EXPECT_LT(*std::min_element(near.begin(), near.end()), 0.05)
        << "the robot passed the join moving";
    // the first route stops at its end: nothing runs past x = 5 before the stop
    double furthest = 0.0;
    for (const auto& tick : h().ticks) {
        furthest = std::max(furthest, tick.pose.x_m);
        if (std::abs(tick.pose.x_m - 5.0) < 0.1 && speed(tick.speeds) < 0.05) break;
    }
    EXPECT_LE(furthest, 5.05) << "the first route ran on to x = " << furthest;
}

TEST_F(SetlistFlowTest, AHandoverBesideTheNextStartAtSpeedFlowsWithNoDriveToIt) {
    auto first = route({2, 2, 0}, {5, 2, 0}).reset_odometry(true);
    // 8 cm across the travel
    auto second = route({5, 2.08, 0}, {8, 2.8, 0});
    auto beside = tempo::Setlist::named("beside");
    beside.drive(first).drive(second);
    run(beside, {2, 2, 0});
    const auto around = speeds_along(4.85, 5.15);
    ASSERT_FALSE(around.empty());
    for (double value : around) {
        EXPECT_GT(value, 0.5) << "the robot slowed to " << value << " m/s at the join";
    }
}

TEST_F(SetlistFlowTest, ARouteShortOfASlowerNextStartEntersItNoFasterThanItsLimit) {
    auto first = route({2, 2, 0}, {4.8, 2, 0}).reset_odometry(true);
    auto second = tempo::Composer::start_at(Pose2d{5, 2, 0}).limits(1.0, 6.0, 7.0).to(Pose2d{8, 2, 0});
    auto shortfall = tempo::Setlist::named("short");
    shortfall.drive(first).drive(second);
    run(shortfall, {2, 2, 0});
    const auto joining = speeds_along(4.7, 4.85);
    ASSERT_FALSE(joining.empty());
    EXPECT_GT(*std::min_element(joining.begin(), joining.end()), 0.5) << "the join flows";
    const auto after = speeds_along(4.85, 9.0);
    ASSERT_FALSE(after.empty());
    EXPECT_LE(*std::max_element(after.begin(), after.end()), 1.0 + 1e-6)
        << "the next route ran above its 1 m/s";
}

TEST_F(SetlistFlowTest, ARoutesFinallyDoRunsBeforeTheNextRoutesFirstCommand) {
    auto first = route({2, 2, 0}, {5, 2, 0}).reset_odometry(true);
    first.finally_do([this] { h().command({0.0, 0.0, 0.0}); });
    auto second = route({5, 2, 0}, {8, 2.8, 0});
    auto ordered = tempo::Setlist::named("finally");
    ordered.drive(first).drive(second);
    run(ordered, {2, 2, 0});
    std::optional<std::size_t> at;
    for (std::size_t i = 0; i < h().writes.size(); ++i) {
        if (h().writes[i].by == "command") at = i;
    }
    ASSERT_TRUE(at.has_value()) << "the first route's finally_do ran";
    ASSERT_LT(*at + 1, h().writes.size());
    const auto& after = h().writes[*at + 1];
    EXPECT_EQ(after.by, "route") << "the next route writes after it";
    EXPECT_NEAR(after.t, h().writes[*at].t, 1e-9) << "on the same loop";
    EXPECT_GT(speed(after.speeds), 0.5) << "moving on";
}

TEST_F(SetlistFlowTest, ADriveTheCorePlannedForRunsWhereverTheRobotReads) {
    auto first = route({2, 2, 0}, {5, 2, 0}).reset_odometry(true);
    auto second = route({5.4, 2, 0}, {8, 2, 0});
    auto planned = tempo::Setlist::named("planned connector");
    planned.drive(first).wait(tempo_test::Seconds{0.02}).drive(second);
    h().place({2, 2, 0});
    auto compiled = h().compile_top(planned);
    compiled.run->mark_start(h().t);
    ASSERT_TRUE(h().run_step(compiled, 0, 20.0));
    ASSERT_TRUE(h().run_step(compiled, 1, 20.0));
    // the route before ended moving into a drive to this start, as the core
    // chose (flowed_out's fifth value 0), and the robot reads itself 2 cm short
    // of the start, inside the handover distance
    compiled.run->route_ended(true, 0.05, 0.05235987755982989,
                              std::array<double, 5>{2.0, 0.0, 0.0, 0.25, 0.0});
    h().place({5.38, 2, 0});
    ASSERT_TRUE(h().run_step(compiled, 2, 20.0));
    auto* step = Harness::connecting_step(*compiled.steps[2]);
    ASSERT_NE(step, nullptr);
    EXPECT_NE(step->last_connector(), nullptr) << "the drive the core planned the exit for ran";
}

TEST_F(SetlistFlowTest, AJoinHeldForTheNextRuntimeKeepsTheRobotsMotion) {
    auto first = route({2, 2, 0}, {5, 2, 0}).reset_odometry(true);
    auto second = route({5, 2, 0}, {8, 2.8, 0});
    auto held_auto = tempo::Setlist::named("held");
    held_auto.drive(first).drive(second);
    h().place({2, 2, 0});
    auto compiled = h().compile_top(held_auto);
    compiled.run->mark_start(h().t);
    auto* next_step = Harness::connecting_step(*compiled.steps[1]);
    ASSERT_NE(next_step, nullptr);
    auto& next = next_step->route();
    std::promise<void> released;
    std::shared_future<void> release = released.get_future().share();
    bool released_yet = false;
    int held = -1;
    const auto waiting = [&] { return next.join_holding_for_testing() || next.start_pending(); };
    const auto gate = [&] {
        if (held < 0 && h().pose().x_m > 4.8) {
            // the next route's runtime is built again while both helpers stay
            // busy until the join has waited two loops for it
            auto busy = std::make_shared<std::atomic<int>>(0);
            const auto occupy = [busy, release] {
                ++*busy;
                release.wait_for(std::chrono::seconds(10));
            };
            tempo::detail::submit_urgent(occupy);
            tempo::detail::submit_background(occupy);
            const auto until = std::chrono::steady_clock::now() + std::chrono::seconds(10);
            while (busy->load() < 2 && std::chrono::steady_clock::now() < until) {
                std::this_thread::yield();
            }
            next.waits_for_builds_for_testing(false);
            next.discard_upcoming();
            next.prebuild();
            held = 0;
        } else if (held >= 0 && waiting() && ++held == 2) {
            // released, the build lands on the next loop, the loop waiting
            released.set_value();
            released_yet = true;
            next.waits_for_builds_for_testing(true);
        }
    };
    for (std::size_t i = 0; i < compiled.steps.size(); ++i) {
        ASSERT_TRUE(h().run(*compiled.steps[i], i, 20.0, [&] {
            compiled.run->execute();
            gate();
        }, false));
    }
    if (!released_yet) released.set_value();
    EXPECT_GE(held, 2) << "the join never waited";
    EXPECT_EQ(next_step->last_connector(), nullptr) << "a drive to the start ran";
    const auto around = speeds_along(4.9, 5.6);
    ASSERT_FALSE(around.empty());
    for (double value : around) EXPECT_GT(value, 0.5) << "the robot slowed to " << value;
}

TEST_F(SetlistFlowTest, ACancelAfterAStepThatEndsAtOnceReachesTheStepAfterIt) {
    int cleaned = 0;
    auto first = route({2, 2, 0}, {5, 2, 0}).reset_odometry(true);
    auto brief = route({5, 2, 0}, {8, 2, 0});
    auto last = route({5, 2, 0}, {8, 2.8, 0});
    last.finally_do([&cleaned] { ++cleaned; });
    auto three = tempo::Setlist::named("three");
    three.drive(first).drive(brief).end_when([] { return true; }).drive(last);
    h().place({2, 2, 0});
    auto root = h().root(three);
    root->warmup();
    const std::vector<tempo::detail::RouteCommandCore*> routes = root->upcoming_routes();
    ASSERT_EQ(routes.size(), 3u);
    struct Stop {};
    try {
        h().run(*root, 0, 20.0, [&] {
            if (routes[2]->runtime() != nullptr) throw Stop{};
        });
        FAIL() << "the last step never started";
    } catch (const Stop&) {
        // the last step has run its first loop: the auto is cancelled here
    }
    root->end(true);
    EXPECT_EQ(cleaned, 1) << "the cancel ended the last step";
}

TEST_F(SetlistFlowTest, ARouteFlowsIntoTheFirstRouteOfANestedSetlist) {
    auto first = route({2, 2, 0}, {5, 2, 0}).reset_odometry(true);
    tempo::Setlist nested;
    nested.drive(route({5, 2, 0}, {8, 2, 0})).drive(route({8, 2, 0}, {11, 2.8, 0}));
    auto into = tempo::Setlist::named("into nested");
    into.drive(first).then(nested);
    run(into, {2, 2, 0});
    for (double x : {5.0, 8.0}) {
        const auto around = speeds_along(x - 0.15, x + 0.15);
        ASSERT_FALSE(around.empty()) << "the robot never reached x = " << x;
        for (double value : around) {
            EXPECT_GT(value, 0.5) << "the robot slowed to " << value << " m/s at x = " << x;
        }
    }
}

TEST_F(SetlistFlowTest, TheLastRouteOfANestedSetlistFlowsIntoTheRouteAfterIt) {
    tempo::Setlist nested;
    nested.drive(route({2, 2, 0}, {5, 2, 0}).reset_odometry(true))
        .drive(route({5, 2, 0}, {8, 2, 0}));
    auto out = tempo::Setlist::named("out of nested");
    out.then(nested).drive(route({8, 2, 0}, {11, 2.8, 0}));
    run(out, {2, 2, 0});
    for (double x : {5.0, 8.0}) {
        const auto around = speeds_along(x - 0.15, x + 0.15);
        ASSERT_FALSE(around.empty()) << "the robot never reached x = " << x;
        for (double value : around) {
            EXPECT_GT(value, 0.5) << "the robot slowed to " << value << " m/s at x = " << x;
        }
    }
}

TEST_F(SetlistFlowTest, ARouteFlowsIntoASequenceThatStartsOnARoute) {
    auto first = route({2, 2, 0}, {5, 2, 0}).reset_odometry(true);
    auto into = tempo::Setlist::named("into sequence");
    into.drive(first).sequence(route({5, 2, 0}, {8, 2, 0}), route({8, 2, 0}, {11, 2.8, 0}));
    run(into, {2, 2, 0});
    const auto around = speeds_along(4.85, 5.15);
    ASSERT_FALSE(around.empty()) << "the robot never reached the join";
    for (double value : around) {
        EXPECT_GT(value, 0.5) << "the robot slowed to " << value << " m/s at the join";
    }
}

TEST_F(SetlistFlowTest, ANestedSetlistWhoseFinallyDoRunsAsItEndsStopsBeforeTheRouteAfterIt) {
    tempo::Setlist nested;
    nested.drive(route({2, 2, 0}, {5, 2, 0}).reset_odometry(true)).finally_do([] {});
    auto out = tempo::Setlist::named("finally nested");
    out.then(nested).drive(route({5, 2, 0}, {8, 2.8, 0}));
    run(out, {2, 2, 0});
    const auto near = speeds_along(4.9, 5.1);
    ASSERT_FALSE(near.empty());
    EXPECT_LT(*std::min_element(near.begin(), near.end()), 0.05)
        << "the robot passed the join moving";
}

TEST_F(SetlistFlowTest, ACancelReachesARouteANestedSetlistStartedEarly) {
    int cleaned = 0;
    auto first = route({2, 2, 0}, {5, 2, 0}).reset_odometry(true);
    auto brief = route({5, 2, 0}, {8, 2, 0});
    auto last = route({5, 2, 0}, {8, 2.8, 0});
    last.finally_do([&cleaned] { ++cleaned; });
    tempo::Setlist nested;
    nested.drive(brief).end_when([] { return true; }).drive(last);
    auto three = tempo::Setlist::named("nested three");
    three.drive(first).then(nested);
    h().place({2, 2, 0});
    auto root = h().root(three);
    root->warmup();
    const std::vector<tempo::detail::RouteCommandCore*> routes = root->upcoming_routes();
    ASSERT_EQ(routes.size(), 3u);
    struct Stop {};
    try {
        h().run(*root, 0, 20.0, [&] {
            if (routes[2]->runtime() != nullptr) throw Stop{};
        });
        FAIL() << "the last step never started";
    } catch (const Stop&) {
        // the last step has run its first loop: the auto is cancelled here
    }
    root->end(true);
    EXPECT_EQ(cleaned, 1) << "the cancel ended the last step";
}

TEST_F(SetlistFlowTest, ANestedSetlistsFinallyDoRunsWhenItsFirstRouteFailsAsTheRouteBeforeStartsIt) {
    int cleaned = 0;
    auto first = route({2, 2, 0}, {5, 2, 0}).reset_odometry(true);
    tempo::Setlist nested;
    nested.drive(route({5, 2, 0}, {8, 2.8, 0}))
        .end_when([]() -> bool { throw std::runtime_error("end_when failed"); })
        .finally_do([&cleaned] { ++cleaned; });
    auto auto_ = tempo::Setlist::named("throws nested");
    auto_.drive(first).then(nested);
    h().run_finally = true;
    h().place({2, 2, 0});
    auto root = h().root(auto_);
    // the failure ends the auto inside its root.
    EXPECT_NO_THROW(h().run(*root, 0, 20.0));
    root->end(true);
    EXPECT_EQ(cleaned, 1) << "the nested Setlist's finally_do ran once";
}

TEST_F(SetlistFlowTest, ACancelReachesTheFirstRouteOfANestedSetlistTheRouteBeforeStarted) {
    int cleaned = 0;
    auto first = route({2, 2, 0}, {5, 2, 0}).reset_odometry(true);
    auto brief = route({5, 2, 0}, {8, 2.8, 0});
    brief.finally_do([&cleaned] { ++cleaned; });
    tempo::Setlist nested;
    nested.drive(brief).drive(route({8, 2.8, 0}, {10, 2.8, 0}));
    auto auto_ = tempo::Setlist::named("nested first");
    auto_.drive(first).then(nested);
    h().place({2, 2, 0});
    auto root = h().root(auto_);
    root->warmup();
    const std::vector<tempo::detail::RouteCommandCore*> routes = root->upcoming_routes();
    ASSERT_EQ(routes.size(), 3u);
    struct Stop {};
    try {
        h().run(*root, 0, 20.0, [&] {
            if (routes[1]->runtime() != nullptr) throw Stop{};
        });
        FAIL() << "the nested Setlist's first route never started";
    } catch (const Stop&) {
        // the route the link started across the nested boundary has run its first loop
    }
    root->end(true);
    EXPECT_EQ(cleaned, 1) << "the cancel ended the nested Setlist's first route";
}

TEST_F(SetlistFlowTest, AFinallyDoTwoNestedSetlistsShareRunsOnceWhenTheFirstRouteFails) {
    std::vector<std::string> cleaned;
    auto first = route({2, 2, 0}, {5, 2, 0}).reset_odometry(true);
    tempo::Setlist inner;
    inner.drive(route({5, 2, 0}, {8, 2.8, 0}))
        .end_when([]() -> bool { throw std::runtime_error("end_when failed"); })
        .finally_do([&cleaned] { cleaned.push_back("inner"); });
    tempo::Setlist outer;
    outer.then(inner);
    auto auto_ = tempo::Setlist::named("shared scope");
    auto_.drive(first).then(outer);
    h().run_finally = true;
    h().place({2, 2, 0});
    auto root = h().root(auto_);
    EXPECT_NO_THROW(h().run(*root, 0, 20.0));
    root->end(true);
    EXPECT_EQ(cleaned, std::vector<std::string>{"inner"}) << "the inner finally_do ran once";
}

TEST_F(SetlistFlowTest, ARouteThatFailsAsItStartsRunsItsOwnFinallyDoBeforeItsNestedSetlists) {
    std::vector<std::string> cleaned;
    int started_hook = 0;
    auto first = route({2, 2, 0}, {5, 2, 0}).reset_odometry(true);
    auto started = route({5, 2, 0}, {8, 2.8, 0});
    started.finally_do([&cleaned] { cleaned.push_back("route"); });
    tempo::Setlist nested;
    nested.drive(started)
        .run_before([&started_hook] {
            ++started_hook;
            throw std::runtime_error("run_before failed");
        })
        .finally_do([&cleaned] { cleaned.push_back("nested"); });
    auto auto_ = tempo::Setlist::named("fails starting");
    auto_.drive(first).then(nested);
    h().run_finally = true;
    h().place({2, 2, 0});
    auto root = h().root(auto_);
    // a hook that throws as it starts is reported and ends the run's hooks
    // rather than leaving the step, so the step ends as its group ends it
    try {
        h().run(*root, 0, 20.0);
    } catch (const std::runtime_error&) {
    }
    root->end(true);
    EXPECT_EQ(started_hook, 1);
    EXPECT_EQ(cleaned, (std::vector<std::string>{"route", "nested"}));
}

TEST_F(SetlistFlowTest, TheHarnessRunsALambdaHookAsANativeHook) {
    EXPECT_TRUE(h().ops().native_hooks);
    const auto hook = tempo::detail::native_once_or_wait([] {});
    EXPECT_NO_THROW(h().ops().initialize(hook.handle));
    EXPECT_THROW(setlist_test::fake_ops().initialize(hook.handle), std::logic_error)
        << "the fake operations refuse a handle that is not a fake";
}

TEST_F(SetlistFlowTest, AFinallyDoThatThrowsAtAMovingJoinStillStopsTheRobot) {
    auto first = route({2, 2, 0}, {5, 2, 0}).reset_odometry(true);
    first.finally_do([] { throw std::runtime_error("finally failed"); });
    auto second = route({5, 2, 0}, {8, 2.8, 0});
    auto throws = tempo::Setlist::named("throws");
    throws.drive(first).drive(second);
    h().place({2, 2, 0});
    auto compiled = h().compile_top(throws);
    compiled.run->mark_start(h().t);
    EXPECT_THROW(h().run_step(compiled, 0, 20.0), std::runtime_error);
    EXPECT_EQ(speed(h().speeds()), 0.0) << "the chassis was told to stop";
}

/// a Setlist built from a `tests/fixtures/api/setlistLinks.json` shape, each
/// drive a route of its own, a command an action.
class Shapes {
public:
    using Member = std::variant<tempo::Composer, tempo::Setlist, std::function<void()>>;

    tempo::Composer path() {
        const double y = 2.0 + drives_++;
        return route({2, y, 0}, {4, y, 0});
    }

    Member member(const nlohmann::json& shape) {
        if (shape == "path") return path();
        if (shape == "cmd") return std::function<void()>([] {});
        if (shape.contains("nested")) return nested(shape);
        tempo::Setlist piece;
        add(piece, shape);
        return piece;
    }

    tempo::Setlist nested(const nlohmann::json& shape) {
        tempo::Setlist piece;
        for (const auto& step : shape["nested"]) add(piece, step);
        if (shape["finally"].get<bool>()) piece.finally_do([] {});
        return piece;
    }

    void add(tempo::Setlist& setlist, const nlohmann::json& shape) {
        if (shape == "path") {
            setlist.drive(path());
        } else if (shape == "cmd") {
            setlist.then([] {});
        } else if (shape == "wait") {
            setlist.wait(tempo_test::Seconds{0.1});
        } else if (shape.contains("nested")) {
            setlist.then(nested(shape));
        } else if (shape.contains("when")) {
            std::visit([&setlist](auto&& yes, auto&& no) {
                setlist.when([] { return true; }, std::move(yes)).otherwise(std::move(no));
            }, member(shape["when"][0]), member(shape["when"][1]));
        } else {
            // the group's one key and its value, read through an iterator into
            // `shape`; dereferencing an `items()` iterator yields a reference to
            // that temporary iterator, which dies with the full expression
            const auto group = shape.begin();
            const std::string kind = group.key();
            const auto& members = group.value();
            ASSERT_EQ(members.size(), 2u) << "a group of two in the table";
            std::visit([&setlist, &kind](auto&& a, auto&& b) {
                if (kind == "sequence") setlist.sequence(std::move(a), std::move(b));
                if (kind == "parallel") setlist.parallel(std::move(a), std::move(b));
                if (kind == "race") setlist.race(std::move(a), std::move(b));
                if (kind == "deadline") setlist.deadline(std::move(a), std::move(b));
            }, member(members[0]), member(members[1]));
        }
    }

private:
    int drives_ = 0;
};

TEST_F(SetlistFlowTest, EveryShapeLinksTheDrivesTheTableSays) {
    std::ifstream input(std::string(TEMPO_REPO_ROOT) + "/tests/fixtures/api/setlistLinks.json");
    const auto cases = nlohmann::json::parse(input)["cases"];
    ASSERT_GE(cases.size(), 20u);
    for (const auto& entry : cases) {
        const std::string name = entry["name"];
        Shapes shapes;
        auto setlist = tempo::Setlist::named(name);
        for (const auto& step : entry["shape"]) shapes.add(setlist, step);
        auto root = h().root(setlist);
        root->warmup();
        std::vector<tempo::detail::RunStepCore*> routes;
        for (std::size_t index : h().latest_root.routes) {
            routes.push_back(
                dynamic_cast<tempo::detail::RunStepCore*>(h().latest_root.steps[index].get()));
        }
        std::vector<std::pair<int, int>> actual;
        for (std::size_t i = 0; i < routes.size(); ++i) {
            ASSERT_NE(routes[i], nullptr) << name;
            if (auto* next = routes[i]->linked_next(); next != nullptr) {
                const auto at = std::find(routes.begin(), routes.end(), next) - routes.begin();
                actual.emplace_back(static_cast<int>(i), static_cast<int>(at));
            }
        }
        std::vector<std::pair<int, int>> expected;
        for (const auto& link : entry["links"]) expected.emplace_back(link[0], link[1]);
        EXPECT_EQ(actual, expected) << name;
    }
}

TEST_F(SetlistFlowTest, ARouteEndsAtRestBeforeAFirstLegThatStopsForACrossingHeading) {
    std::ifstream input(std::string(TEMPO_REPO_ROOT) + "/tests/fixtures/sequencing/routeJoins.json");
    const auto stops = nlohmann::json::parse(input)["exitStops"];
    const auto& terrain = stops["terrain"];
    const std::string id = terrain["id"];
    const std::string pack =
        "[meta]\nname = \"SetlistLinks\"\nyear = 2026\nversion = 1\ntempoVersion = \"^1.0\"\n"
        "[field]\nlengthM = 20.0\nwidthM = 20.0\norigin = \"alwaysBlue\"\nsymmetry = \"none\"\n"
        "[[terrain]]\nid = \"" + id + "\"\nshape = \"rectangle\"\nminM = " +
        terrain["minM"].dump() + "\nmaxM = " + terrain["maxM"].dump() + "\n";
    tempo::detail::RobotConfig config;
    config.robot_radius_m = 0.2;
    config.constraints = tempo::TrajectoryConstraints{5.0, 6.0, 7.0, 0.0, 0.0};
    tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(pack));
    tempo::Tempo::configure(config);
    const auto pose = [](const nlohmann::json& p) {
        return Pose2d{p[0].get<double>(), p[1].get<double>(), p[2].get<double>()};
    };
    const auto& first_start = stops["first"]["start"];
    const auto& first_target = stops["first"]["target"];
    const auto& next_start = stops["next"]["start"];
    const auto& next_target = stops["next"]["target"];
    for (const auto& entry : stops["cases"]) {
        const std::string name = entry["name"];
        h().ticks.clear();
        auto first = tempo::Composer::start_at(pose(first_start))
                         .to(first_target[0].get<double>(), first_target[1].get<double>())
                         .reset_odometry(true);
        auto next = tempo::Composer::start_at(pose(next_start));
        if (entry["legHeading"].is_null()) {
            next.to(next_target[0].get<double>(), next_target[1].get<double>());
        } else {
            next.to(next_target[0].get<double>(), next_target[1].get<double>(),
                    entry["legHeading"].get<double>());
        }
        const auto& crossing = entry["crossing"];
        if (!crossing.is_null()) {
            auto named = tempo::Terrain::named(id);
            if (!crossing["target"].is_null()) {
                const double x = crossing["target"][0];
                const double y = crossing["target"][1];
                named = crossing["heading"].is_null()
                            ? named.target(x, y)
                            : named.target(x, y, crossing["heading"].get<double>());
            }
            next.cross(named);
        }
        auto auto_ = tempo::Setlist::named(name);
        auto_.drive(first).drive(next);
        run(auto_, pose(first_start));
        const double join = next_start[0];
        const auto near = speeds_along(join - 0.1, join + 0.1);
        ASSERT_FALSE(near.empty()) << name << ": the robot never reached the join";
        const double slowest = *std::min_element(near.begin(), near.end());
        if (entry["flows"].get<bool>()) {
            EXPECT_GT(slowest, 0.5) << name;
        } else {
            EXPECT_LT(slowest, 0.05) << name;
        }
    }
}

}  // namespace
