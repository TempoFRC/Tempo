// point-to-point: Tempo::to(...) starts a Composer with no start pose, which
// starts wherever the robot is,
// in a Setlist and from a teleop binding. Fixed targets are authored blue and
// mirror once on red; a target a supplier answers is read once as the run
// starts, in the field frame, and never mirrors. The cases, the field and the
// messages are tests/fixtures/api/pointToPoint.json, which the Java and Python
// suites read too. Mirrors Java PointToPointTest.

#include "internal/AllianceSource.h"
#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <fstream>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>

#include <nlohmann/json.hpp>

#include "setlist_harness.h"
#include "tempo/sim/SimRun.h"
#include "internal/AutoFingerprint.h"
#include "geometry.h"

namespace {

using setlist_test::distance;
using setlist_test::Harness;
using json = nlohmann::json;

constexpr double kTolerance = 0.06;

json fixture() {
    std::ifstream file(std::string(TEMPO_REPO_ROOT) + "/tests/fixtures/api/pointToPoint.json");
    EXPECT_TRUE(file.good()) << "tests/fixtures/api/pointToPoint.json is missing";
    return json::parse(file);
}

std::string message(const json& table, const std::string& key) {
    return table["messages"][key]["message"].get<std::string>();
}

std::string message(const json& table, const std::string& key, int waypoint) {
    std::string text = message(table, key);
    const std::string slot = "{waypoint}";
    text.replace(text.find(slot), slot.size(), std::to_string(waypoint));
    return text;
}

class PointToPointTest : public ::testing::Test {
protected:
    void SetUp() override {
        table_ = fixture();
        use_pack("rotational");
        tempo::detail::alliance_source_for_testing([this] { return alliance_; });
    }
    /// configure Tempo on the fixture's pack `name`, with a fresh harness.
    void use_pack(const std::string& name) {
        harness_.reset();
        std::string pack;
        for (const auto& line : table_["packs"][name]) pack += line.get<std::string>() + "\n";
        tempo::detail::RobotConfig config;
        config.robot_radius_m = 0.2;
        tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(pack));
        tempo::Tempo::configure(config);
        harness_ = std::make_unique<Harness>();
    }
    void TearDown() override {
        harness_.reset();
        tempo::Tempo::reset_for_testing();
    }

    Harness& h() { return *harness_; }

    /// the first reference pose the run drove, the start of its first plan.
    std::optional<Pose2d> first_reference() const {
        for (const auto& tick : harness_->ticks) {
            if (tick.reference) return tick.reference;
        }
        return std::nullopt;
    }

    json table_;
    tempo::Alliance alliance_ = tempo::Alliance::Blue;
    std::unique_ptr<Harness> harness_;
};

TEST_F(PointToPointTest, EveryStartCaseDrivesFromTheLivePoseToItsTarget) {
    for (const auto& start : table_["starts"]) {
        const std::string name = start["name"].get<std::string>();
        SCOPED_TRACE(name);
        use_pack(start["pack"].get<std::string>());
        alliance_ = start["alliance"] == "RED" ? tempo::Alliance::Red : tempo::Alliance::Blue;
        const auto& live_values = start["livePose"];
        const Pose2d live{live_values[0].get<double>(), live_values[1].get<double>(),
                                 live_values[2].get<double>()};
        h().place(live);
        const Translation2d expected{start["expected"][0].get<double>(),
                                      start["expected"][1].get<double>()};
        int reads = 0;
        std::optional<tempo::Composer> path;
        if (start.contains("fixedTarget")) {
            path = tempo::Tempo::to(start["fixedTarget"][0].get<double>(),
                                    start["fixedTarget"][1].get<double>());
        } else {
            const Pose2d supplied{start["suppliedTarget"][0].get<double>(),
                                         start["suppliedTarget"][1].get<double>(),
                                         start["suppliedTarget"][2].get<double>()};
            path = tempo::Tempo::to([&reads, supplied] {
                ++reads;
                return std::optional<Pose2d>(supplied);
            });
        }
        tempo::Setlist auto_ = tempo::Setlist::named(name);
        auto_.drive(std::move(*path));
        h().run_steps(auto_, 20.0);
        EXPECT_EQ(start["start"], "livePose");
        const auto first = first_reference();
        ASSERT_TRUE(first.has_value());
        EXPECT_LT(distance(*first, {live.x_m, live.y_m}), 0.05) << "the first plan begins at the robot";
        EXPECT_TRUE(h().resets.empty()) << "nothing resets odometry";
        EXPECT_LE(distance(h().pose(), expected), kTolerance);
        if (start.contains("expectedHeading")) {
            EXPECT_EQ(reads, start["reads"].get<int>()) << "the supplier is read once";
            const double error = h().pose().heading_rad - start["expectedHeading"].get<double>();
            EXPECT_NEAR(std::atan2(std::sin(error), std::cos(error)), 0.0, 0.05);
        }
    }
}

TEST_F(PointToPointTest, ResettingOdometryWithNoStartFailsTheFreeze) {
    EXPECT_EQ(table_["messages"]["resetWithoutStart"]["error"], "state");
    tempo::Setlist auto_ = tempo::Setlist::named("reset");
    auto_.drive(tempo::Tempo::to(6.0, 3.0).reset_odometry(true));
    try {
        (void)tempo::detail::SetlistAccess::freeze(auto_);
        FAIL() << "the freeze accepted a reset with no start pose";
    } catch (const std::logic_error& error) {
        EXPECT_EQ(std::string(error.what()), message(table_, "resetWithoutStart"));
    }
}

TEST_F(PointToPointTest, ASuppliedTargetNeedsASupplier) {
    EXPECT_EQ(table_["messages"]["supplierMissing"]["error"], "missing");
    try {
        tempo::Tempo::to(std::function<std::optional<Pose2d>()>());
        FAIL() << "an empty supplier was accepted";
    } catch (const std::invalid_argument& error) {
        EXPECT_EQ(std::string(error.what()), message(table_, "supplierMissing"));
    }
}

TEST_F(PointToPointTest, ASupplierWithNoTargetOrThatThrowsFailsTheDriveWithoutThrowing) {
    for (const auto& failure : table_["failures"]) {
        const std::string name = failure["name"].get<std::string>();
        SCOPED_TRACE(name);
        h().place({3.0, 3.0, 0.0});
        h().ticks.clear();
        const bool throws = failure["answer"] == "throws";
        setlist_test::FakeCommand recovery{"recovery"};
        recovery.finish_after = 1;
        tempo::Setlist binding = tempo::Setlist::named("failing");
        binding.drive(tempo::Tempo::to([throws]() -> std::optional<Pose2d> {
                          if (throws) throw std::runtime_error("no tag in view");
                          return std::nullopt;
                      }).run_on_failure(recovery.handle()));
        auto root = h().root(binding);
        bool finished = false;
        EXPECT_NO_THROW(finished = h().run(*root, 0, 1.0));
        EXPECT_TRUE(finished) << "the command finishes";
        const auto starts = std::count(recovery.events.begin(), recovery.events.end(),
                                       std::string("initialize"));
        EXPECT_EQ(starts, failure["recovers"].get<bool>() ? 1 : 0) << "runs run_on_failure";
        bool drove = false;
        for (const auto& tick : h().ticks) {
            drove = drove || tick.speeds.vx_mps != 0.0 || tick.speeds.vy_mps != 0.0;
        }
        EXPECT_EQ(drove, failure["drives"].get<bool>());
        EXPECT_NEAR(h().pose().x_m, 3.0, 1e-9) << "the robot stays put";
    }
}

TEST_F(PointToPointTest, ASupplierFailureSaysWhyInTheFixturesWords) {
    double out[3];
    tempo::detail::TargetSupplier empty;
    empty.pose = [] { return std::optional<Pose2d>(); };
    EXPECT_EQ(empty.read(out, 1), message(table_, "supplierEmpty", 1));
    tempo::detail::TargetSupplier throwing;
    throwing.point = []() -> std::optional<Translation2d> {
        throw std::runtime_error("no tag in view");
    };
    const std::optional<std::string> threw = throwing.read(out, 1);
    ASSERT_TRUE(threw.has_value());
    const std::string pattern = message(table_, "supplierThrew", 1);
    const std::size_t slot = pattern.find("{error}");
    EXPECT_EQ(threw->substr(0, slot), pattern.substr(0, slot));
    const std::string tail = pattern.substr(slot + 7);
    EXPECT_EQ(threw->substr(threw->size() - tail.size()), tail);
    EXPECT_NE(threw->find("no tag in view"), std::string::npos) << *threw;
}

TEST_F(PointToPointTest, AWarmedRouteIsTakenWithinTheArrivalToleranceAndBuiltOffTheLoopOtherwise) {
    tempo::Composer route = tempo::Tempo::to(6.0, 3.0, 0.0);
    route.to(6.0, 7.0);
    auto definition = tempo::detail::ComposerAccess::freeze(route);
    for (const double moved : {0.001, 0.5}) {
        SCOPED_TRACE(moved);
        h().place({3.0, 3.0, 0.0});
        tempo::detail::HookPolicy hooks;
        hooks.scheduler = h().scheduler.port();
        tempo::detail::RouteCommandCore command(
            [definition] {
                return tempo::detail::ComposerAccess::new_runtime(
                    definition, tempo::detail::OccurrenceResetPolicy::Authored);
            },
            h().io(), h().ops(), std::move(hooks));
        command.set_starts_at_live_pose(true);
        command.waits_for_builds_for_testing(false);
        command.warmup();
        const tempo::TempoAuto* warmed = command.upcoming_runtime();
        ASSERT_NE(warmed, nullptr) << "the warm-up built a runtime";
        h().place({3.0 + moved, 3.0, 0.0});
        if (moved < 0.01) {
            command.initialize();
            EXPECT_FALSE(command.start_pending()) << "a warmed start within tolerance runs";
            EXPECT_EQ(command.runtime(), warmed) << "the warmed runtime is taken";
        } else {
            // the urgent helper is busy across the start, so its build cannot
            // land before the start checks for it
            setlist_test::UrgentHelperHeld held;
            command.initialize();
            EXPECT_TRUE(command.start_pending())
                << "a robot that moved holds while its runtime builds off the loop";
            EXPECT_EQ(command.runtime(), nullptr) << "the warmed runtime is not taken";
            const tempo::detail::RouteBuild* build = command.build_for_testing();
            ASSERT_NE(build, nullptr);
            EXPECT_FALSE(build->landed());
            const auto ran_on = build->ran_on_probe_for_testing();
            setlist_test::start_after_release(held, command);
            EXPECT_NE(command.runtime(), nullptr);
            EXPECT_NE(command.runtime(), warmed) << "a robot that moved starts a fresh runtime";
            ASSERT_TRUE(ran_on().has_value()) << "the build has not run";
            EXPECT_EQ(*ran_on(), held.thread()) << "the start's runtime is built on the urgent helper";
        }
        command.end(true);
    }
}

TEST_F(PointToPointTest, ATeleopBindingRunsWhileHeldAndStartsAgainFromWhereTheRobotIs) {
    // whileTrue: the command starts as the button is pressed and is cancelled
    // as it is released; a press again starts a fresh run from the robot's pose
    h().place({3.0, 3.0, 0.0});
    int reads = 0;
    tempo::Setlist binding = tempo::Setlist::named("assist");
    binding.drive(tempo::Tempo::to([&reads] {
        ++reads;
        return std::optional<Translation2d>(Translation2d{9.0, 3.0});
    }));
    auto root = h().root(binding);
    EXPECT_FALSE(h().run(*root, 0, 0.8)) << "released before the target";
    const Pose2d released = h().pose();
    EXPECT_GT(released.x_m, 3.2);
    EXPECT_LT(released.x_m, 8.5);
    for (int i = 0; i < 25; ++i) h().advance();
    const Pose2d pressed_again = h().pose();
    h().ticks.clear();
    EXPECT_TRUE(h().run(*root, 0, 20.0));
    EXPECT_LT(distance(h().ticks.front().pose, {pressed_again.x_m, pressed_again.y_m}), 1e-9);
    EXPECT_TRUE(h().resets.empty());
    EXPECT_LE(distance(h().pose(), {9.0, 3.0}), kTolerance);
    EXPECT_EQ(reads, 2) << "once a run";
}

TEST_F(PointToPointTest, ASetlistNeverDrivesToAStartlessRoute) {
    for (const auto& join : table_["joins"]) {
        SCOPED_TRACE(join["name"].get<std::string>());
        const double gap = join["gapM"].get<double>();
        h().ticks.clear();
        tempo::Setlist auto_ = tempo::Setlist::named("join");
        auto_.drive(tempo::Composer::start_at(2.0, 2.0, 0.0).reset_odometry(true).to(5.0, 2.0));
        auto_.drive(tempo::Tempo::to(5.0 + gap, 6.0));
        h().run_steps(auto_, 20.0);
        bool connected = false;
        for (const auto& tick : h().ticks) connected = connected || tick.connecting;
        EXPECT_EQ(connected, join["connects"].get<bool>());
        EXPECT_LE(distance(h().pose(), {5.0 + gap, 6.0}), kTolerance);
    }
}

TEST_F(PointToPointTest, AStartlessRouteIsNamedByWhereTheRobotIsInSetlistMessages) {
    tempo::Setlist auto_ = tempo::Setlist::named("at");
    auto_.drive(tempo::Tempo::to(5.0, 2.0)).at(2).run_after([] {});
    try {
        (void)tempo::detail::SetlistAccess::freeze(auto_);
        FAIL() << "a waypoint past the route's end was accepted";
    } catch (const std::invalid_argument& error) {
        EXPECT_NE(std::string(error.what()).find(table_["routeName"].get<std::string>()),
                  std::string::npos)
            << error.what();
    }
}

TEST_F(PointToPointTest, ASimulationStartsAStartlessRouteWhereItIsTold) {
    tempo::SimRun run = tempo::SimRun::of(tempo::Tempo::to(6.0, 3.0));
    run.starting_at(Pose2d{3.0, 4.0, 0.0}).go();
    EXPECT_LE(distance(GA::final_pose(run), {6.0, 3.0}), kTolerance);
    tempo::SimRun untold = tempo::SimRun::of(tempo::Tempo::to(6.0, 3.0));
    EXPECT_THROW(untold.go(), std::logic_error);
    tempo::SimRun own_start =
        tempo::SimRun::of(tempo::Composer::start_at(3.0, 4.0, 0.0).to(6.0, 3.0));
    EXPECT_THROW(own_start.starting_at(Pose2d{3.0, 4.0, 0.0}).go(), std::logic_error)
        << "a route with a start pose of its own is not placed";
    tempo::SimRun failing = tempo::SimRun::of(
        tempo::Tempo::to([] { return std::optional<Translation2d>(); }));
    try {
        failing.starting_at(Pose2d{3.0, 4.0, 0.0}).go();
        FAIL() << "a simulation ran with no target";
    } catch (const std::logic_error& error) {
        EXPECT_EQ(std::string(error.what()), message(table_, "supplierEmpty", 1));
    }
}

TEST_F(PointToPointTest, ARouteIsComparedByContentWithoutReadingItsSupplier) {
    int reads = 0;
    auto supplier = [&reads] {
        ++reads;
        return std::optional<Translation2d>(Translation2d{5.0, 2.0});
    };
    tempo::Composer one = tempo::Tempo::to(supplier);
    tempo::Composer other = tempo::Tempo::to(supplier);
    const auto first = tempo::detail::auto_fingerprint(one);
    ASSERT_TRUE(first.has_value());
    EXPECT_EQ(first, tempo::detail::auto_fingerprint(one));
    EXPECT_NE(first, tempo::detail::auto_fingerprint(other)) << "another supplier is another route";
    EXPECT_EQ(reads, 0) << "comparing reads no supplier";
}

}  // namespace
