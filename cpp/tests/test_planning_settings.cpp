// the robot-wide planning settings (PlanningConfigs), as
// tests/fixtures/api/planningSettings.json decides them for every binding: the
// planning mode a route's runtime is built with and whether a robot loop waits
// for its plans and builds, for each stated background setting, environment and
// hardware; whether configuring builds the registered autos ahead and a disabled
// loop warms the pick; and the look-ahead depth a route is serialized with.
// Mirrors Java PlanningSettingsTest and Python test_planning_settings. The
// suite runs with TEMPO_PLANNING_MODE=replay.

#include "internal/AllianceSource.h"
#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <fstream>
#include <future>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include <nlohmann/json.hpp>

#include "fake_chooser.h"
#include "internal/AutoRegistry.h"
#include "internal/Background.h"
#include "internal/ComposerAccess.h"
#include "internal/DirectRuns.h"
#include "internal/DirectScheduler.h"
#include "internal/PlanningMode.h"
#include "internal/RouteSteps.h"
#include "internal/SetlistAccess.h"
#include "setlist_harness.h"
#include "tempo/TempoAutos.h"
#include "tempo/TempoConfig.h"
#include "geometry.h"

namespace {

using json = nlohmann::json;
using setlist_test::Harness;
using tempo::detail::AutoRegistry;
using tempo::detail::ComposerAccess;
using tempo::detail::RootRunCore;
using tempo::detail::RouteCommandCore;
using tempo::detail::SetlistAccess;
using tempo::detail::WarmSelection;
using Policy = tempo::detail::OccurrenceResetPolicy;

json fixture() {
    std::ifstream file(std::string(TEMPO_REPO_ROOT) + "/tests/fixtures/api/planningSettings.json");
    EXPECT_TRUE(file.good()) << "tests/fixtures/api/planningSettings.json is missing";
    return json::parse(file);
}

std::optional<bool> optional_bool(const json& value) {
    if (value.is_null()) return std::nullopt;
    return value.get<bool>();
}

/// a whole robot but for its planning settings.
tempo::TempoConfig robot() {
    return tempo::TempoConfig{}
        .with_module(tempo::ModuleConfigs{}.wheel_radius(0.0508).top_speed(5.5).cof(1.1)
                         .motor(tempo::DcMotor::kraken_x60_foc()).ratio(6.75)
                         .stator_current_limit(60.0))
        .with_mass(55.0)
        .with_module_offsets({{{0.3, 0.3}}, {{0.3, -0.3}}, {{-0.3, 0.3}}, {{-0.3, -0.3}}})
        .with_footprint(tempo::RobotFootprint::circle(0.45));
}

/// the serialized route `runtime` is built from, parsed.
json route_of(const tempo::TempoAuto& runtime) {
    const std::optional<std::string> text = ComposerAccess::route_json(runtime);
    EXPECT_TRUE(text.has_value());
    return text ? json::parse(*text) : json::object();
}

class PlanningSettingsTest : public ::testing::Test {
protected:
    void SetUp() override {
        table_ = fixture();
        config_.robot_radius_m = 0.2;
        tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(setlist_test::kPack));
        tempo::Tempo::configure(config_);
        tempo::detail::alliance_source_for_testing([] { return tempo::Alliance::Blue; });
        harness_ = std::make_unique<Harness>();
        tempo::detail::reset_command_ops_for_testing();
        const tempo::detail::RouteIo io = harness_->io();
        drive_with(io);
        tempo::detail::set_drive_clock_for_testing(io.clock);
        AutoRegistry::set_disabled_for_testing([] { return true; });
    }
    void TearDown() override {
        tempo::detail::reset_direct_scheduler_for_testing();
        tempo::Tempo::reset_for_testing();
        harness_.reset();
        tempo::detail::reset_command_ops_for_testing();
        tempo::detail::set_on_real_robot(false);
    }

    void configure(std::optional<bool> background, bool warm = true) {
        tempo::detail::RobotConfig config = config_;
        config.background_planning = background;
        config.warm_while_disabled = warm;
        tempo::Tempo::configure(config);
    }

    static tempo::Composer one_leg(double y) {
        auto route = tempo::Composer::start_at(2, y, 0).reset_odometry(true);
        route.to(6.0, y);
        return route;
    }

    static tempo::Composer two_legs(double y) {
        auto route = tempo::Composer::start_at(2, y, 0).reset_odometry(true);
        route.arrival(tempo::Arrival::Stop());
        route.to(6.0, y);
        route.to(6.0, y + 3.0);
        return route;
    }

    static RootRunCore* direct_root(tempo::Setlist& setlist) {
        return tempo::detail::direct_root_for_testing(*SetlistAccess::direct_auto(setlist));
    }

    /// a route command over `route`'s runtime, built through the route steps.
    std::unique_ptr<RouteCommandCore> command(tempo::Composer& route) {
        auto definition = ComposerAccess::freeze(route);
        tempo::detail::HookPolicy hooks;
        hooks.scheduler = harness_->scheduler.port();
        return std::make_unique<RouteCommandCore>(
            [definition] { return ComposerAccess::new_runtime(definition, Policy::Authored); },
            harness_->io(), harness_->ops(), std::move(hooks));
    }

    json table_;
    tempo::detail::RobotConfig config_;
    std::unique_ptr<Harness> harness_;
};

TEST_F(PlanningSettingsTest, EveryFixtureRowDecidesTheStampTheWaitAndTheLine) {
    const json& messages = table_["messages"];
    EXPECT_EQ(messages["backgroundOff"].get<std::string>(), tempo::detail::kBackgroundOffLine);
    EXPECT_EQ(messages["replayActive"].get<std::string>(), tempo::detail::kReplayActiveLine);
    EXPECT_EQ(messages["environmentIgnored"].get<std::string>(),
              tempo::detail::kEnvironmentIgnoredLine);
    ASSERT_EQ(table_["planningMode"].size(), 12u);
    for (const json& row : table_["planningMode"]) {
        SCOPED_TRACE(row.dump());
        const tempo::detail::PlanningDecision decision = tempo::detail::decide_planning(
            optional_bool(row["inBackground"]), row["environmentReplays"].get<bool>(),
            row["realRobot"].get<bool>());
        if (row["stamp"].is_null()) {
            EXPECT_EQ(decision.stamp, nullptr);
        } else {
            ASSERT_NE(decision.stamp, nullptr);
            EXPECT_EQ(row["stamp"].get<std::string>(), decision.stamp);
        }
        EXPECT_EQ(row["loopWaits"].get<bool>(), decision.loop_waits);
        if (row["message"].is_null()) {
            EXPECT_EQ(decision.message, nullptr);
        } else {
            ASSERT_NE(decision.message, nullptr);
            EXPECT_EQ(messages[row["message"].get<std::string>()].get<std::string>(),
                      decision.message);
        }
    }
}

TEST_F(PlanningSettingsTest, AConfigWithoutThePartPlansAsTheStandardPartDoes) {
    const json& defaults = table_["defaults"];
    const tempo::detail::RobotConfig omitted = tempo::detail::resolve(robot());
    const tempo::detail::RobotConfig standard =
        tempo::detail::resolve(robot().with_planning(tempo::PlanningConfigs{}));
    for (const tempo::detail::RobotConfig* config : {&omitted, &standard}) {
        EXPECT_FALSE(config->background_planning.has_value())
            << "an unstated setting leaves the environment its say";
        EXPECT_EQ(config->warm_while_disabled, defaults["warmWhileDisabled"].get<bool>());
        EXPECT_EQ(config->preplan_ahead, defaults["preplanAhead"].get<int>());
    }
    EXPECT_TRUE(defaults["inBackground"].get<bool>());
    EXPECT_FALSE(tempo::detail::decide_planning(omitted.background_planning, false, false)
                     .loop_waits)
        << "the default plans on the helper threads";
    tempo::detail::RobotConfig plain;
    EXPECT_FALSE(plain.background_planning.has_value());
    EXPECT_TRUE(plain.warm_while_disabled);
    EXPECT_EQ(plain.preplan_ahead, 2);
}

TEST_F(PlanningSettingsTest, ThePartCarriesEachStatedSetting) {
    const tempo::detail::RobotConfig built = tempo::detail::resolve(robot().with_planning(
        tempo::PlanningConfigs{}.in_background(false).warm_while_disabled(false).preplan_ahead(5)));
    EXPECT_EQ(built.background_planning, std::optional<bool>(false));
    EXPECT_FALSE(built.warm_while_disabled);
    EXPECT_EQ(built.preplan_ahead, 5);
    std::string expected = table_["messages"]["negativePreplanAhead"].get<std::string>();
    expected.replace(expected.find("{units}"), 7, "-1");
    try {
        (void)tempo::PlanningConfigs{}.preplan_ahead(-1);
        ADD_FAILURE() << "a negative count was taken";
    } catch (const std::invalid_argument& error) {
        EXPECT_EQ(expected, error.what());
    }
}

TEST_F(PlanningSettingsTest, BackgroundOffStampsReplayAndTheLoopWaitsOnARealRobotToo) {
    tempo::detail::set_on_real_robot(true);
    configure(false);
    EXPECT_TRUE(tempo::detail::loop_waits_for_builds());
    auto runtime = one_leg(2) | tempo::detail::new_runtime;
    EXPECT_EQ(route_of(*runtime)["config"]["planningMode"], "replay");

    configure(true);
    EXPECT_FALSE(tempo::detail::loop_waits_for_builds());
    auto robot = one_leg(2) | tempo::detail::new_runtime;
    EXPECT_EQ(route_of(*robot)["config"]["planningMode"], "robot");
}

TEST_F(PlanningSettingsTest, AnExplicitSettingWinsOverTheEnvironment) {
    // TEMPO_PLANNING_MODE=replay, off a robot
    ASSERT_TRUE(tempo::detail::environment_replays());
    configure(std::nullopt);
    EXPECT_TRUE(tempo::detail::loop_waits_for_builds()) << "unstated, the environment replays";
    auto unstated = one_leg(2) | tempo::detail::new_runtime;
    EXPECT_FALSE(route_of(*unstated)["config"].contains("planningMode"))
        << "unstated, the core reads the variable";

    configure(true);
    EXPECT_FALSE(tempo::detail::loop_waits_for_builds()) << "stated true wins over the variable";
    auto stated = one_leg(2) | tempo::detail::new_runtime;
    EXPECT_EQ(route_of(*stated)["config"]["planningMode"], "robot");
}

TEST_F(PlanningSettingsTest, WithBackgroundOffAStartBuildsOnTheLoopThatStartsIt) {
    tempo::detail::set_on_real_robot(true);
    configure(false);
    auto route = one_leg(2);
    auto off = command(route);
    harness_->place({2.0, 2.0, 0.0});
    const std::size_t urgent = tempo::detail::urgent_builds_for_testing();
    off->initialize();
    EXPECT_EQ(tempo::detail::urgent_builds_for_testing(), urgent) << "no helper built it";
    EXPECT_FALSE(off->start_pending()) << "the loop waited for the build";
    EXPECT_NE(off->runtime(), nullptr);
    off->end(true);

    configure(true);
    auto on = command(route);
    setlist_test::UrgentHelperHeld held;
    on->initialize();
    EXPECT_EQ(tempo::detail::urgent_builds_for_testing() - urgent, 1u)
        << "the urgent helper builds it";
    EXPECT_TRUE(on->start_pending()) << "the loop did not wait for the build";
    EXPECT_EQ(on->runtime(), nullptr);
    held.release();
    const tempo::detail::RouteBuild* build = on->build_for_testing();
    ASSERT_NE(build, nullptr);
    ASSERT_TRUE(build->wait_landed_for(std::chrono::seconds(10)));
    on->end(true);
}

TEST_F(PlanningSettingsTest, ARuntimeBuiltUnderAnotherBackgroundSettingIsNotAdopted) {
    tempo::detail::set_on_real_robot(true);
    configure(true);
    auto left = tempo::Setlist::named("Left").drive(one_leg(2));
    SetlistAccess::freeze(left);
    RouteCommandCore* route = direct_root(left)->upcoming_routes().front();
    route->settle_warmup();
    const tempo::TempoAuto* prebuilt = route->upcoming_runtime();
    ASSERT_NE(prebuilt, nullptr) << "the build ahead landed";
    EXPECT_EQ(json::parse(ComposerAccess::built_route_json(*prebuilt))["config"]["planningMode"],
              "robot");

    configure(false);
    harness_->place({2.0, 2.0, 0.0});
    left.start();
    tempo::Tempo::update();
    ASSERT_NE(route->runtime(), nullptr) << "the start built its runtime on the loop";
    EXPECT_NE(route->runtime(), prebuilt) << "a robot-mode runtime was adopted";
    EXPECT_EQ(json::parse(ComposerAccess::built_route_json(*route->runtime()))["config"]
                  ["planningMode"],
              "replay");
    tempo::Tempo::stop();
}

TEST_F(PlanningSettingsTest, AConnectingDrivePlansInTheModeDecidedAsItWasMade) {
    // the drive to a route's start plans in the mode the configuration decided
    // when the join made it, as an authored route's build decides it, and a
    // later configuration leaves that drive as it was made
    for (const std::optional<bool> background :
         {std::optional<bool>(false), std::optional<bool>(true), std::optional<bool>()}) {
        for (const bool real_robot : {false, true}) {
            SCOPED_TRACE(std::string("background ")
                         + (background ? (*background ? "true" : "false") : "unstated")
                         + (real_robot ? ", real robot" : ", desktop"));
            tempo::detail::set_on_real_robot(real_robot);
            configure(background);
            auto next = one_leg(2);
            auto connector = ComposerAccess::connector(ComposerAccess::freeze(next),
                                                       tempo::detail::Pose2d{1.0, 1.0, 0.0});
            const tempo::detail::PlanningDecision decided = tempo::detail::decide_planning(
                background, tempo::detail::environment_replays(), real_robot);
            const json expected = decided.stamp != nullptr ? json(decided.stamp) : json();
            configure(!background.value_or(false));
            auto runtime = ComposerAccess::new_runtime(connector.definition, Policy::ForceNoReset);
            EXPECT_EQ(route_of(*runtime)["config"].value("planningMode", json()), expected);
            (void)ComposerAccess::warm_step(*runtime);
            EXPECT_EQ(json::parse(ComposerAccess::built_route_json(*runtime))["config"]
                          .value("planningMode", json()),
                      expected);
        }
    }
}

TEST_F(PlanningSettingsTest, AConnectingDriveFromAPoseWithNoFiniteHeadingRefusesAsTheQueryDid) {
    auto next = one_leg(2);
    const auto definition = ComposerAccess::freeze(next);
    try {
        (void)ComposerAccess::connector(
            definition, tempo::detail::Pose2d{1.0, 1.0, std::numeric_limits<double>::quiet_NaN()});
        ADD_FAILURE() << "a drive from a heading that is not a number was made";
    } catch (const std::runtime_error& refused) {
        EXPECT_STREQ(refused.what(), "connector poses must contain three finite numbers");
    }
}

TEST_F(PlanningSettingsTest, AConnectingDriveReadsSpeedFullBeforeTheRouteSettings) {
    // a drive too weak for Speed::Full under a negative angular acceleration
    // cap: the drive's limits refuse first
    auto next = one_leg(2);
    const auto definition = ComposerAccess::freeze(next);
    const auto weak = tempo::detail::ModuleModel::from_gearing(
        0.05, 4.0, 1.2, tempo::DcMotor::neo(), 6.0, 10.0);
    tempo::detail::RobotConfig config = tempo::detail::resolve(robot());
    config.module_config = weak;
    config.robot_mass_kg = 200.0;
    config.max_angular_acceleration_rad_s2 = -1.0;
    tempo::Tempo::configure(config);
    try {
        (void)ComposerAccess::connector(definition, tempo::detail::Pose2d{1.0, 1.0, 0.0});
        ADD_FAILURE() << "a drive under a Speed::Full the drive model cannot give was made";
    } catch (const std::invalid_argument& refused) {
        EXPECT_STREQ(refused.what(),
                     "Drive current budget cannot overcome calibrated drivetrain losses at 12 V");
    }
}

TEST_F(PlanningSettingsTest, EveryAdoptionRowComparesTheStatedValues) {
    ASSERT_EQ(table_["adoption"].size(), 8u);
    for (const json& row : table_["adoption"]) {
        SCOPED_TRACE(row.dump());
        EXPECT_EQ(tempo::detail::adopts_planning(optional_bool(row["builtUnder"]),
                                                 optional_bool(row["startsUnder"])),
                  row["adopts"].get<bool>());
    }
}

TEST_F(PlanningSettingsTest, ARobotModeRuntimeBuiltUnstatedIsNotAdoptedUnderAStatedTrue) {
    tempo::detail::set_on_real_robot(true);
    configure(std::nullopt);
    auto left = tempo::Setlist::named("Left").drive(one_leg(2));
    SetlistAccess::freeze(left);
    RouteCommandCore* route = direct_root(left)->upcoming_routes().front();
    route->settle_warmup();
    const tempo::TempoAuto* prebuilt = route->upcoming_runtime();
    ASSERT_NE(prebuilt, nullptr) << "the build ahead landed";

    configure(true);
    harness_->place({2.0, 2.0, 0.0});
    left.start();
    tempo::Tempo::update();
    if (const tempo::detail::RouteBuild* build = route->build_for_testing()) {
        ASSERT_TRUE(build->wait_landed_for(std::chrono::seconds(10)));
        tempo::Tempo::update();
    }
    ASSERT_NE(route->runtime(), nullptr);
    EXPECT_NE(route->runtime(), prebuilt)
        << "a runtime built under an unstated config was adopted under a stated one";
    EXPECT_EQ(json::parse(ComposerAccess::built_route_json(*route->runtime()))["config"]
                  ["planningMode"],
              "robot");
    tempo::Tempo::stop();
}

/// a task holding the background helper until released.
class BackgroundHelperHeld {
public:
    BackgroundHelperHeld() {
        auto started = std::make_shared<std::promise<void>>();
        std::shared_future<void> released = release_.get_future().share();
        task_ = tempo::detail::submit_background([started, released] {
            started->set_value();
            released.wait_for(std::chrono::seconds(10));
        });
        started->get_future().wait_for(std::chrono::seconds(10));
    }
    ~BackgroundHelperHeld() { release(); }
    void release() {
        if (!released_) {
            released_ = true;
            release_.set_value();
        }
    }

private:
    std::promise<void> release_;
    bool released_ = false;
    std::shared_ptr<tempo::detail::BackgroundTask> task_;
};

TEST_F(PlanningSettingsTest, WithBackgroundOffOneWarmUpCompletesOnTheLoopThatAsks) {
    configure(false);
    auto route = one_leg(2);
    auto off = command(route);
    off->warmup();
    EXPECT_EQ(off->build_for_testing(), nullptr) << "a build is left in flight";
    EXPECT_TRUE(off->warm_progress().ready) << "the warm-up did not finish on the loop";
    EXPECT_GT(off->warm_progress().plans_asked, 0);

    configure(true);
    auto on = command(route);
    BackgroundHelperHeld held;
    on->warmup();
    EXPECT_NE(on->build_for_testing(), nullptr) << "the warm-up ran on the loop";
    EXPECT_FALSE(on->warm_progress().ready);
    held.release();
    on->settle_warmup();
}

/// the commanded speeds of `runtime` while it drives, ticked with a robot that
/// follows exactly, after its warm-up has landed.
std::vector<tempo::detail::RobotSpeeds> driven(tempo::TempoAuto& runtime) {
    runtime.warm();
    uint32_t progress[2] = {0, 0};
    for (int i = 0; i < 2000; ++i) {
        ComposerAccess::warm_step(runtime);
        if (ComposerAccess::warm_progress(runtime, progress) && progress[1] > 0
            && progress[0] == progress[1]) {
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    std::vector<tempo::detail::RobotSpeeds> speeds;
    Pose2d pose{2.0, 2.0, 0.0};
    const double dt = 0.02;
    double t = 0.0;
    while (t <= 20.0 && !runtime.is_complete(t)) {
        const auto cmd = GA::tick(runtime, pose, t);
        if (runtime.phase() == tempo::TempoAuto::Phase::PreBlocking
            || runtime.phase() == tempo::TempoAuto::Phase::PostBlocking) {
            runtime.drain_pending_blocking_commands();
            runtime.notify_blocking_done(t);
            continue;
        }
        if (runtime.phase() == tempo::TempoAuto::Phase::Driving) speeds.push_back(cmd);
        const double c = std::cos(pose.heading_rad);
        const double s = std::sin(pose.heading_rad);
        pose = Pose2d{pose.x_m + (cmd.vx_mps * c - cmd.vy_mps * s) * dt,
                             pose.y_m + (cmd.vx_mps * s + cmd.vy_mps * c) * dt,
                             pose.heading_rad + cmd.omega_rad_ps * dt};
        t += dt;
    }
    runtime.cancel();
    return speeds;
}

TEST_F(PlanningSettingsTest, BackgroundOffPlansTheSameRoute) {
    config_.replan.enabled = false;
    std::vector<std::vector<tempo::detail::RobotSpeeds>> runs;
    for (const bool background : {true, false}) {
        configure(background);
        auto runtime = one_leg(2) | tempo::detail::new_runtime;
        runs.push_back(driven(*runtime));
    }
    ASSERT_GT(runs[0].size(), 10u);
    ASSERT_EQ(runs[0].size(), runs[1].size());
    for (std::size_t i = 0; i < runs[0].size(); ++i) {
        EXPECT_EQ(runs[0][i].vx_mps, runs[1][i].vx_mps) << "tick " << i;
        EXPECT_EQ(runs[0][i].vy_mps, runs[1][i].vy_mps) << "tick " << i;
        EXPECT_EQ(runs[0][i].omega_rad_ps, runs[1][i].omega_rad_ps) << "tick " << i;
    }
}

TEST_F(PlanningSettingsTest, WarmWhileDisabledDecidesTheConfigureBuildsAndThePickWarm) {
    // SetUp below replaces the table, so the rows are copied first
    const json rows = table_["warmWhileDisabled"];
    for (const json& row : rows) {
        SCOPED_TRACE(row.dump());
        const bool warm = row["warmWhileDisabled"].get<bool>();
        // a loop that does not wait, so registered autos may build ahead
        configure(true, warm);
        auto left = tempo::Setlist::named("Left").drive(two_legs(2));
        const std::size_t unplanned = tempo::detail::unplanned_builds_for_testing();
        SetlistAccess::freeze(left);
        configure(true, warm);
        EXPECT_EQ(tempo::detail::unplanned_builds_for_testing() > unplanned,
                  row["configureBuilds"].get<bool>());

        auto_registry_test::FakeChooser chooser;
        auto_registry_test::build(chooser, nullptr, AutoRegistry::all_filter());
        chooser.pick("Left");
        for (int i = 0; i < 300; ++i) {
            tempo::Tempo::update();
            const RootRunCore* root = direct_root(left);
            if (root && root->warm_progress().ready) break;
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
        RootRunCore* root = direct_root(left);
        const bool warmed = root != nullptr && root->warm_progress().plans_asked > 0;
        EXPECT_EQ(warmed, row["disabledLoopWarms"].get<bool>());
        EXPECT_EQ(AutoRegistry::pinned_for_testing() == &left,
                  row["disabledLoopWarms"].get<bool>());

        // the pick of a pre_plan supplier robot code names
        auto right = tempo::Setlist::named("Right").drive(two_legs(8));
        tempo::TempoAutos::pre_plan([&right] { return &right; });
        for (int i = 0; i < 300; ++i) {
            tempo::Tempo::update();
            const RootRunCore* now = direct_root(right);
            if (now && now->warm_progress().ready) break;
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
        const RootRunCore* right_root = direct_root(right);
        EXPECT_EQ(right_root != nullptr && right_root->warm_progress().plans_asked > 0,
                  row["prePlanWarms"].get<bool>());
        EXPECT_EQ(AutoRegistry::pinned_for_testing() == &right, row["prePlanWarms"].get<bool>());

        // a chooser built later is the source again, and its pick warms as the
        // setting says
        auto_registry_test::FakeChooser later;
        auto_registry_test::build(later, nullptr, AutoRegistry::all_filter());
        later.pick("Left");
        tempo::Tempo::update();
        EXPECT_EQ(AutoRegistry::pinned_for_testing() == &left,
                  row["disabledLoopWarms"].get<bool>());

        // a warm-up robot code asks for still warms
        left.warmup();
        for (int i = 0; i < 500; ++i) {
            const RootRunCore* now = direct_root(left);
            if (now && now->warm_progress().ready) break;
            left.warmup();
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
        ASSERT_NE(direct_root(left), nullptr);
        EXPECT_TRUE(direct_root(left)->warm_progress().ready);
        EXPECT_GT(direct_root(left)->warm_progress().plans_asked, 0);
        tempo::detail::reset_direct_scheduler_for_testing();
        tempo::Tempo::reset_for_testing();
        SetUp();
    }
}

TEST_F(PlanningSettingsTest, PreplanAheadReachesTheRouteAndItsLookAhead) {
    for (const json& row : table_["preplanAhead"]) {
        SCOPED_TRACE(row.dump());
        tempo::PlanningConfigs part;
        if (!row["stated"].is_null()) part.preplan_ahead(row["stated"].get<int>());
        const tempo::detail::RobotConfig built =
            tempo::detail::resolve(robot().with_planning(part));
        configure(std::nullopt);
        tempo::detail::RobotConfig config = config_;
        config.preplan_ahead = built.preplan_ahead;
        tempo::Tempo::configure(config);
        auto route = one_leg(2);
        if (!row["composer"].is_null()) route.preplan_ahead(row["composer"].get<int>());
        auto runtime = route | tempo::detail::new_runtime;
        EXPECT_EQ(route_of(*runtime)["config"]["preplanAhead"].get<int>(),
                  row["routePreplanAhead"].get<int>());
    }

    // 0 warms nothing past the first leg; 2 warms the next units too
    std::vector<uint32_t> asked;
    for (const int units : {0, 2}) {
        tempo::detail::RobotConfig config = config_;
        config.preplan_ahead = units;
        tempo::Tempo::configure(config);
        auto route = tempo::Composer::start_at(1.0, 4.0, 0.0).reset_odometry(true);
        route.arrival(tempo::Arrival::Stop());
        route.to(4.0, 4.0);
        route.to(7.0, 4.0);
        route.to(10.0, 4.0);
        auto runtime = route | tempo::detail::new_runtime;
        runtime->warm();
        uint32_t progress[2] = {0, 0};
        for (int i = 0; i < 2000; ++i) {
            ComposerAccess::warm_step(*runtime);
            if (ComposerAccess::warm_progress(*runtime, progress) && progress[1] > 0
                && progress[0] == progress[1]) {
                break;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        asked.push_back(progress[1]);
        runtime->cancel();
    }
    EXPECT_LT(asked[0], asked[1]) << "a deeper look-ahead asks for more plans";
}

}  // namespace
