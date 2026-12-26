// a config section given a std::function in place of a number reads it when
// the config is built, and the live poller installs a rebuilt config when one
// answers something new, at most every 200 ms. A route command keeps its
// running route on the configured gains within 200 ms; a new limit waits for
// the next route built, and a route warmed while disabled is built again from
// it. Mirrors Java LiveConfigTest, LiveLimitsTest and LiveTuningTest.

#include "internal/AllianceSource.h"
#include <gtest/gtest.h>

#include "console_capture.h"

#include <atomic>
#include <chrono>
#include <cmath>
#include <functional>
#include <future>
#include <limits>
#include <memory>
#include <set>
#include <stdexcept>
#include <string>
#include <thread>
#include <type_traits>
#include <vector>

#include "internal/Background.h"
#include "internal/BuildInputs.h"
#include "internal/ComposerAccess.h"
#include "internal/LiveConfig.h"
#include "internal/RouteConfig.h"
#include "setlist_harness.h"
#include <nlohmann/json.hpp>
#include "tempo/TempoConfig.h"
#include "geometry.h"

namespace {

using Policy = tempo::detail::OccurrenceResetPolicy;
using setlist_test::Harness;
using tempo::detail::ComposerAccess;
using tempo::detail::RouteCommandCore;

/// a mecanum robot with its outline, the limits left to the caller.
tempo::TempoConfig unlimited() {
    return tempo::TempoConfig{}
        .with_mecanum(tempo::MecanumConfigs{})
        .with_footprint(tempo::RobotFootprint::circle(0.2));
}

tempo::TempoConfig mecanum() {
    return unlimited().with_limits(tempo::LimitsConfigs::of(tempo::TrajectoryConstraints::defaults()));
}

/// a swerve robot with a stated top speed and a round outline.
tempo::TempoConfig swerve() {
    return tempo::TempoConfig{}
        .with_module(tempo::ModuleConfigs{}.wheel_radius(0.0508).top_speed(4.5).cof(1.1)
                         .motor(tempo::DcMotor::kraken_x60_foc()).ratio(6.75)
                         .stator_current_limit(60.0))
        .with_mass(55.0)
        .with_module_offsets({{0.3, 0.3}, {0.3, -0.3}, {-0.3, 0.3}, {-0.3, -0.3}})
        .with_footprint(tempo::RobotFootprint::circle(0.46));
}

class LiveConfigTest : public ::testing::Test {
protected:
    void TearDown() override { tempo::Tempo::reset_for_testing(); }

    static void install(const tempo::TempoConfig& config) {
        tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(setlist_test::kPack));
        tempo::Tempo::configure(config);
    }
};

TEST_F(LiveConfigTest, AConfigOfPlainNumbersIsNotLive) {
    const auto config = tempo::detail::resolve(mecanum().with_pid(5.0, 4.0));
    EXPECT_EQ(config.live, nullptr);
}

TEST_F(LiveConfigTest, SuppliersAreReadWhenTheConfigIsBuilt) {
    double kp = 5.0;
    double speed = 3.0;
    const auto config = tempo::detail::resolve(
        unlimited()
            .with_limits(tempo::LimitsConfigs{}.max_velocity([&] { return speed; })
                             .max_acceleration(4.0))
            .with_tunable_pid([&] { return tempo::PidConstants{kp, 0.0, 0.2}; },
                              [] { return tempo::PidConstants{3.0, 0.0, 0.0}; })
            .with_tolerance([] { return 0.08; }, [] { return 0.1; })
            .with_obstacle_margin([] { return 0.2; }));
    ASSERT_NE(config.live, nullptr);
    EXPECT_EQ(config.gains.translation.kp, 5.0);
    EXPECT_EQ(config.gains.translation.kd, 0.2);
    EXPECT_EQ(config.gains.rotation.kp, 3.0);
    EXPECT_EQ(config.constraints.max_velocity_mps, 3.0);
    EXPECT_EQ(config.default_translation_tolerance_m, 0.08);
    EXPECT_EQ(config.default_rotation_tolerance_rad, 0.1);
    EXPECT_EQ(config.obstacle_margin_m, 0.2);
}

TEST_F(LiveConfigTest, AChangedSupplierInstallsARebuiltConfig) {
    double kp = 5.0;
    double speed = 3.0;
    double margin = 0.1;
    install(unlimited()
                .with_limits(tempo::LimitsConfigs{}.max_velocity([&] { return speed; })
                                 .max_acceleration(4.0))
                .with_pid([&] { return kp; }, [] { return 3.0; })
                .with_obstacle_margin([&] { return margin; }));
    const tempo::detail::RobotConfig before = tempo::Tempo::config();
    EXPECT_FALSE(tempo::detail::poll_live_config_now()) << "nothing changed";

    kp = 7.0;
    speed = 2.5;
    margin = 0.0;
    EXPECT_TRUE(tempo::detail::poll_live_config_now());
    const tempo::detail::RobotConfig& after = tempo::Tempo::config();
    EXPECT_EQ(after.gains.translation.kp, 7.0);
    EXPECT_EQ(after.constraints.max_velocity_mps, 2.5);
    EXPECT_EQ(after.obstacle_margin_m, 0.0);
    EXPECT_NE(after.live, nullptr) << "a rebuilt config stays live";
    EXPECT_FALSE(tempo::detail::same_planning(before, after));
}

TEST_F(LiveConfigTest, AGainChangeAloneLeavesPlanningAsItWas) {
    double kp = 5.0;
    install(mecanum().with_pid([&] { return kp; }, [] { return 3.0; }));
    const tempo::detail::RobotConfig before = tempo::Tempo::config();
    kp = 9.0;
    EXPECT_TRUE(tempo::detail::poll_live_config_now());
    EXPECT_TRUE(tempo::detail::same_planning(before, tempo::Tempo::config()));
    EXPECT_FALSE(tempo::detail::same_gains(before.gains, tempo::Tempo::config().gains));
}

TEST_F(LiveConfigTest, SampleAtMostEvery200Milliseconds) {
    double now = 0.0;
    int reads = 0;
    install(mecanum().with_pid(
        [&] {
            ++reads;
            return 5.0;
        },
        [] { return 3.0; }));
    const int at_build = reads;
    for (int tick = 0; tick < 50; ++tick, now += 0.02) tempo::detail::poll_live_config(now);
    // one second of 20 ms polls samples at 0, 200, 400, 600 and 800 ms.
    EXPECT_EQ(reads - at_build, 5);
}

TEST_F(LiveConfigTest, AnInvalidLiveValueKeepsTheActiveConfig) {
    double tolerance = 0.05;
    install(mecanum().with_tolerance([&] { return tolerance; }, [] { return 0.05; }));
    tolerance = -1.0;
    EXPECT_FALSE(tempo::detail::poll_live_config_now());
    EXPECT_EQ(tempo::Tempo::config().default_translation_tolerance_m, 0.05);
    tolerance = 0.1;
    EXPECT_TRUE(tempo::detail::poll_live_config_now());
    EXPECT_EQ(tempo::Tempo::config().default_translation_tolerance_m, 0.1);
}

TEST_F(LiveConfigTest, ANonFiniteLiveGainKeepsTheActiveConfig) {
    double kp = 5.0;
    install(mecanum().with_pid([&] { return kp; }, [] { return 3.0; }));
    kp = std::nan("");
    EXPECT_FALSE(tempo::detail::poll_live_config_now());
    EXPECT_EQ(tempo::Tempo::config().gains.translation.kp, 5.0);
    kp = 6.0;
    EXPECT_TRUE(tempo::detail::poll_live_config_now());
    EXPECT_EQ(tempo::Tempo::config().gains.translation.kp, 6.0);
}

TEST_F(LiveConfigTest, ANonFiniteGainAtBuildThrows) {
    EXPECT_THROW((void)tempo::detail::resolve(
                     mecanum().with_pid([] { return std::nan(""); }, [] { return 3.0; })),
                 std::invalid_argument);
}

TEST_F(LiveConfigTest, APlainNumberGivenAfterASupplierIsNotLive) {
    const auto config = tempo::detail::resolve(mecanum()
                                                   .with_tolerance([] { return 0.08; }, [] { return 0.1; })
                                                   .with_tolerance(0.05, 0.05));
    EXPECT_EQ(config.live, nullptr);
}

TEST_F(LiveConfigTest, AnInvalidSupplierValueAtBuildThrows) {
    EXPECT_THROW((void)tempo::detail::resolve(
                     mecanum().with_tolerance([] { return std::nan(""); }, [] { return 0.05; })),
                 std::invalid_argument);
}

TEST_F(LiveConfigTest, RotationLimitsAreLiveOnEachDrivetrainsChannel) {
    double velocity = 3.0;
    double acceleration = 12.0;
    int reads = 0;
    install(swerve().with_limits(tempo::LimitsConfigs{}
                                     .max_angular_velocity([&] {
                                         ++reads;
                                         return velocity;
                                     })
                                     .max_angular_acceleration([&] { return acceleration; })));
    const int before = reads;
    EXPECT_FALSE(tempo::detail::poll_live_config_now());
    EXPECT_GT(reads, before) << "the supplier was not sampled";
    velocity = 1.5;
    EXPECT_TRUE(tempo::detail::poll_live_config_now());
    EXPECT_EQ(tempo::Tempo::config().max_angular_velocity_rad_s, 1.5);
    EXPECT_EQ(tempo::Tempo::config().constraints.max_angular_velocity_rad_s, 0.0);
    acceleration = 9.0;
    EXPECT_TRUE(tempo::detail::poll_live_config_now());
    EXPECT_EQ(tempo::Tempo::config().max_angular_acceleration_rad_s2, 9.0);
    EXPECT_EQ(tempo::Tempo::config().constraints.max_angular_acceleration_rad_s2, 0.0);

    tempo::Tempo::reset_for_testing();
    double mecanum_rate = 2.0;
    install(unlimited().with_limits(
        tempo::LimitsConfigs::of(tempo::TrajectoryConstraints::defaults())
            .max_angular_velocity([&] { return mecanum_rate; })));
    EXPECT_FALSE(tempo::detail::poll_live_config_now());
    mecanum_rate = 1.0;
    EXPECT_TRUE(tempo::detail::poll_live_config_now());
    EXPECT_EQ(tempo::Tempo::config().constraints.max_angular_velocity_rad_s, 1.0);
    EXPECT_EQ(tempo::Tempo::config().max_angular_velocity_rad_s, 0.0);
}

TEST_F(LiveConfigTest, AThrowingSupplierIsSaidOnceUntilASampleSucceeds) {
    bool fails = false;
    install(mecanum()
                .with_tolerance(
                    [&] {
                        if (fails) throw std::runtime_error("sensor down");
                        return 0.05;
                    },
                    [] { return 0.05; }));
    const auto said = [](const std::string& out) {
        int count = 0;
        for (size_t at = out.find("live config value ignored"); at != std::string::npos;
             at = out.find("live config value ignored", at + 1)) {
            ++count;
        }
        return count;
    };
    double now = 0.0;
    fails = true;
    ::tempo::testing::capture_stderr();
    for (int poll = 0; poll < 5; ++poll, now += 0.2) tempo::detail::poll_live_config(now);
    EXPECT_EQ(said(::tempo::testing::captured_stderr()), 1);

    fails = false;
    tempo::detail::poll_live_config(now);
    now += 0.2;
    fails = true;
    ::tempo::testing::capture_stderr();
    for (int poll = 0; poll < 3; ++poll, now += 0.2) tempo::detail::poll_live_config(now);
    EXPECT_EQ(said(::tempo::testing::captured_stderr()), 1)
        << "a failure after a successful sample is said again, once";
}

TEST_F(LiveConfigTest, ASwerveRotationLimitIsLive) {
    double rad_per_s = 3.0;
    const auto config = swerve().with_limits(
        tempo::LimitsConfigs{}.max_angular_velocity([&] { return rad_per_s; }));
    install(config);
    rad_per_s = 1.5;
    EXPECT_TRUE(tempo::detail::poll_live_config_now());
    EXPECT_EQ(tempo::Tempo::config().max_angular_velocity_rad_s, 1.5);
}

TEST_F(LiveConfigTest, ALegAtASpeedTakesTheLiveLimitAndExplicitLimitsStay) {
    double speed = 3.0;
    install(unlimited().with_limits(
        tempo::LimitsConfigs{}.max_velocity([&] { return speed; }).max_acceleration(4.0)));
    auto route = tempo::Composer::start_at(2.0, 2.0, 0.0);
    route.origin_alliance(tempo::Alliance::Blue);
    route.to(4.0, 2.0);
    route.speed(tempo::Speed::Careful).to(6.0, 2.0);
    route.limits(1.0, 1.0, 1.0, 0.0, 0.0).to(8.0, 2.0);
    auto definition = ComposerAccess::freeze(route);
    auto built = [&] {
        auto runtime = ComposerAccess::new_runtime(definition, Policy::Authored);
        GA::tick(*runtime, Pose2d{2.0, 2.0, 0.0}, 0.0);
        return runtime;
    };
    auto first = built();
    EXPECT_DOUBLE_EQ(first->segments_view()[0].constraints.max_velocity_mps, 3.0);
    speed = 2.0;
    ASSERT_TRUE(tempo::detail::poll_live_config_now());
    auto second = built();
    const auto& legs = second->segments_view();
    EXPECT_DOUBLE_EQ(legs[0].constraints.max_velocity_mps, 2.0);
    EXPECT_EQ(legs[1].constraints, tempo::speed_of(tempo::Speed::Careful, tempo::Tempo::config()));
    EXPECT_DOUBLE_EQ(legs[2].constraints.max_velocity_mps, 1.0);
}

/// a tank route started off its path, retuned at tick 40 when `retuned` is given.
std::vector<tempo::detail::RobotSpeeds> tank_run(const tempo::FollowerGains* retuned) {
    tempo::Tempo::reset_for_testing();
    const auto side = tempo::TankSideConfigs{}.motor(tempo::DcMotor::kraken_x60_foc()).ratio(8.45)
                          .motor_count(2).wheel_radius(0.0762).stator_current_limit(60.0);
    tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(setlist_test::kPack));
    tempo::Tempo::configure(
        tempo::TempoConfig{}
            .with_tank(tempo::TankConfigs{}.left(side).right(side).top_speed(5.5).track_width(0.6))
            .with_mass(55.0)
            .with_footprint(tempo::RobotFootprint::circle(0.3))
            .with_limits(tempo::LimitsConfigs::of(tempo::TrajectoryConstraints::defaults()))
            .with_pid(8.0, 6.0));
    auto route = tempo::Composer::start_at(2.0, 2.0, 0.0);
    route.origin_alliance(tempo::Alliance::Blue);
    route.to(7.0, 2.0);
    auto runtime = ComposerAccess::new_runtime(route);
    Pose2d pose{2.0, 2.15, 0.1};
    std::vector<tempo::detail::RobotSpeeds> out;
    double t = 0.0;
    for (int i = 0; i < 90; ++i) {
        if (i == 40 && retuned != nullptr) runtime->apply_gains(*retuned);
        const auto cmd = GA::tick(*runtime, pose, t);
        out.push_back(cmd);
        // a plant that answers 80% of the command, so feedback has error to correct.
        const double v = 0.8 * cmd.vx_mps;
        const double w = 0.8 * cmd.omega_rad_ps;
        pose = Pose2d{pose.x_m + v * std::cos(pose.heading_rad) * 0.02,
                             pose.y_m + v * std::sin(pose.heading_rad) * 0.02,
                             pose.heading_rad + w * 0.02};
        t += 0.02;
    }
    return out;
}

TEST_F(LiveConfigTest, LiveGainsRetuneARunningTankRoute) {
    const auto untouched = tank_run(nullptr);
    tempo::FollowerGains retuned;
    retuned.translation = {2.0, 0.0, 0.0};
    retuned.rotation = {1.5, 0.0, 0.0};
    const auto changed = tank_run(&retuned);
    for (int i = 0; i < 40; ++i) {
        EXPECT_EQ(untouched[i].vx_mps, changed[i].vx_mps) << "tick " << i;
        EXPECT_EQ(untouched[i].omega_rad_ps, changed[i].omega_rad_ps) << "tick " << i;
    }
    bool diverged = false;
    for (std::size_t i = 40; i < untouched.size() && !diverged; ++i) {
        diverged = std::abs(untouched[i].vx_mps - changed[i].vx_mps) > 1e-6
            || std::abs(untouched[i].omega_rad_ps - changed[i].omega_rad_ps) > 1e-6;
    }
    EXPECT_TRUE(diverged) << "retuned gains must change the tank commands";
}

class LiveTuningTest : public ::testing::Test {
protected:
    void SetUp() override {
        harness_ = std::make_unique<Harness>();
        tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(setlist_test::kPack));
        tempo::Tempo::configure(
            unlimited()
                .with_limits(tempo::LimitsConfigs{}.max_velocity([this] { return speed_; })
                                 .max_acceleration(3.0))
                .with_tunable_pid(
                    [this] {
                        ++reads_;
                        return tempo::PidConstants{kp_, 0.0, 0.0};
                    },
                    [] { return tempo::PidConstants{4.0, 0.0, 0.0}; }));
        tempo::detail::alliance_source_for_testing([] { return tempo::Alliance::Blue; });
        tempo::detail::WarmSelection::reset_for_testing();
    }
    void TearDown() override {
        harness_.reset();
        tempo::Tempo::reset_for_testing();
    }

    Harness& h() { return *harness_; }

    std::unique_ptr<RouteCommandCore> command() {
        auto route = tempo::Composer::start_at(2.0, 10.0, 0.0);
        route.origin_alliance(tempo::Alliance::Neutral).reset_odometry(true);
        route.to(18.0, 10.0);
        auto definition = ComposerAccess::freeze(route);
        auto made = h().standalone([definition] {
            return ComposerAccess::new_runtime(definition, Policy::Authored);
        });
        // the run starts in initialize, so every tick counted below drives.
        made->waits_for_builds_for_testing(true);
        return made;
    }

    void tick(RouteCommandCore& route) {
        route.execute();
        h().advance();
    }

    static void warm(RouteCommandCore& route) {
        route.warmup_selected();
        route.settle_warmup();
        route.warmup_selected();
    }

    // one disabled loop per live poll: the clock moves 200 ms between warm-ups.
    void warm_over_polls(RouteCommandCore& route, int polls) {
        for (int i = 0; i < polls; ++i) {
            h().t += 0.2;
            route.warmup_selected();
        }
        route.settle_warmup();
        route.warmup_selected();
    }

    double kp_ = 5.0;
    double speed_ = 3.0;
    int reads_ = 0;
    std::unique_ptr<Harness> harness_;
};

TEST_F(LiveTuningTest, AGainChangeReachesTheRunningRouteWithin200Milliseconds) {
    auto route = command();
    route->initialize();
    for (int i = 0; i < 23; ++i) tick(*route);
    kp_ = 9.0;
    const double changed_at = h().t;
    double applied_at = std::nan("");
    for (int i = 0; i < 30 && std::isnan(applied_at); ++i) {
        const double now = h().t;
        tick(*route);
        const auto applied = ComposerAccess::applied_gains(*route->runtime());
        if (applied && applied->translation.kp == 9.0) applied_at = now;
    }
    EXPECT_LE(applied_at - changed_at, 0.2 + 1e-9) << "the new gain took " << applied_at - changed_at;
    route->end(true);
}

TEST_F(LiveTuningTest, SuppliersAreNotReadOnEveryTick) {
    auto route = command();
    route->initialize();
    const int before = reads_;
    for (int i = 0; i < 100; ++i) tick(*route);
    const int sampled = reads_ - before;
    // two seconds of 20 ms ticks: ten samples at 5 Hz.
    EXPECT_LE(sampled, 11) << "100 ticks read the supplier " << sampled << " times";
    EXPECT_GE(sampled, 9) << "100 ticks read the supplier only " << sampled << " times";
    route->end(true);
}

TEST_F(LiveTuningTest, ALimitChangeWhileDisabledBuildsTheWarmedRouteAgain) {
    auto route = command();
    warm(*route);
    const tempo::TempoAuto* warmed = route->upcoming_runtime();
    ASSERT_NE(warmed, nullptr);
    ASSERT_NE(ComposerAccess::built_config(*warmed), nullptr);
    EXPECT_EQ(ComposerAccess::built_config(*warmed)->constraints.max_velocity_mps, 3.0);

    speed_ = 2.0;
    // the new limit holds for two polls before the warmed route is built again.
    ::tempo::testing::capture_stderr();
    warm_over_polls(*route, 3);
    const std::string printed = ::tempo::testing::captured_stderr();
    const tempo::TempoAuto* rebuilt = route->upcoming_runtime();
    ASSERT_NE(rebuilt, nullptr);
    ASSERT_NE(ComposerAccess::built_config(*rebuilt), nullptr);
    EXPECT_EQ(ComposerAccess::built_config(*rebuilt)->constraints.max_velocity_mps, 2.0);
    EXPECT_NE(printed.find("[Tempo] limits changed while disabled; preparing the auto again"),
              std::string::npos)
        << printed;
    route->drop_warmup();
}

TEST_F(LiveTuningTest, ALimitThatKeepsMovingLeavesTheWarmedRouteUntilItSettles) {
    auto route = command();
    warm(*route);
    const tempo::TempoAuto* warmed = route->upcoming_runtime();
    ASSERT_NE(warmed, nullptr);
    for (int poll = 0; poll < 10; ++poll) {
        speed_ = 2.0 + 0.05 * (poll % 2 == 0 ? poll : -poll);
        h().t += 0.2;
        route->warmup_selected();
        EXPECT_EQ(route->upcoming_runtime(), warmed) << "rebuilt while the limit moved, poll " << poll;
    }
    speed_ = 2.5;
    warm_over_polls(*route, 3);
    const tempo::TempoAuto* rebuilt = route->upcoming_runtime();
    ASSERT_NE(rebuilt, nullptr);
    ASSERT_NE(ComposerAccess::built_config(*rebuilt), nullptr);
    EXPECT_EQ(ComposerAccess::built_config(*rebuilt)->constraints.max_velocity_mps, 2.5);
    route->drop_warmup();
}

TEST_F(LiveTuningTest, ALimitChangedJustBeforeEnableReachesThatRun) {
    auto route = command();
    warm(*route);
    const tempo::TempoAuto* warmed = route->upcoming_runtime();
    ASSERT_NE(warmed, nullptr);
    speed_ = 2.0;
    // one poll sees the new limit; the warm-up's debounce has not run out before enable.
    h().t += 0.25;
    route->warmup_selected();
    EXPECT_EQ(route->upcoming_runtime(), warmed);
    route->initialize();
    tick(*route);
    ASSERT_NE(route->runtime(), nullptr);
    ASSERT_NE(ComposerAccess::built_config(*route->runtime()), nullptr);
    EXPECT_EQ(ComposerAccess::built_config(*route->runtime())->constraints.max_velocity_mps, 2.0);
    route->end(true);
}

TEST_F(LiveTuningTest, AGainChangeWhileDisabledKeepsTheWarmedRoute) {
    auto route = command();
    warm(*route);
    const tempo::TempoAuto* warmed = route->upcoming_runtime();
    ASSERT_NE(warmed, nullptr);
    kp_ = 7.0;
    h().t += 0.25;
    route->warmup_selected();
    EXPECT_EQ(route->upcoming_runtime(), warmed);
    route->drop_warmup();
}

TEST_F(LiveTuningTest, ALimitChangeWhileEnabledWaitsForTheNextRoute) {
    auto running = command();
    running->initialize();
    const tempo::TempoAuto* runtime = running->runtime();
    tick(*running);
    speed_ = 2.0;
    for (int i = 0; i < 20; ++i) tick(*running);
    EXPECT_EQ(tempo::Tempo::config().constraints.max_velocity_mps, 2.0)
        << "the running route sampled the change";
    EXPECT_EQ(running->runtime(), runtime);
    ASSERT_NE(ComposerAccess::built_config(*runtime), nullptr);
    EXPECT_EQ(ComposerAccess::built_config(*runtime)->constraints.max_velocity_mps, 3.0)
        << "the running route keeps the limits it was planned with";
    running->end(true);

    auto next = command();
    next->initialize();
    tick(*next);
    ASSERT_NE(ComposerAccess::built_config(*next->runtime()), nullptr);
    EXPECT_EQ(ComposerAccess::built_config(*next->runtime())->constraints.max_velocity_mps, 2.0);
    next->end(true);
}

// every tunable setting, in each form a team can write its supplier.

/// a callable object, the third form a supplier takes beside a lambda and a
/// `std::function`.
struct Answering {
    const double* value;
    double operator()() const { return *value; }
};

/// `value` in the form of `source`: a plain number beside a plain number, a
/// supplier beside a supplier, for the settings that take two values.
template <class S>
auto same_kind(const S&, double value) {
    if constexpr (std::is_arithmetic_v<S>) {
        return value;
    } else {
        return std::function<double()>([value] { return value; });
    }
}

tempo::ModuleConfigs tuned_module() {
    return tempo::ModuleConfigs{}.wheel_radius(0.0508).top_speed(4.5).cof(1.1)
        .motor(tempo::DcMotor::kraken_x60_foc()).ratio(6.75).stator_current_limit(60.0);
}

tempo::TempoConfig tuned_robot(const tempo::ModuleConfigs& module = tuned_module()) {
    return tempo::TempoConfig{}
        .with_module(module)
        .with_mass(55.0)
        .with_module_offsets({{0.3, 0.3}, {0.3, -0.3}, {-0.3, 0.3}, {-0.3, -0.3}})
        .with_footprint(tempo::RobotFootprint::circle(0.46));
}

/// calls `visit(name, value, next, refused, build)` for every tunable number:
/// two values it accepts, an answer it refuses, and a builder that gives the
/// setting each of its arguments in order.
template <class Visit>
void for_each_tunable(Visit&& visit) {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    visit("cof", 0.6, 0.5, -1.0, [](auto... s) {
        auto m = tuned_module();
        (m.cof(s), ...);
        return tuned_robot(m);
    });
    visit("top_speed", 4.45, 4.4, 0.0, [](auto... s) {
        auto m = tuned_module();
        (m.top_speed(s), ...);
        return tuned_robot(m);
    });
    visit("stator_current_limit", 40.0, 30.0, -1.0, [](auto... s) {
        auto m = tuned_module();
        (m.stator_current_limit(s), ...);
        return tuned_robot(m);
    });
    visit("supply_current_limit", 40.0, 25.0, 0.0, [](auto... s) {
        auto m = tuned_module();
        (m.supply_current_limit(s), ...);
        return tuned_robot(m);
    });
    visit("max_velocity", 3.0, 2.5, 0.0, [](auto... s) {
        tempo::LimitsConfigs l;
        (l.max_velocity(s), ...);
        return tuned_robot().with_limits(l);
    });
    visit("max_acceleration", 6.0, 5.0, 0.0, [](auto... s) {
        tempo::LimitsConfigs l;
        (l.max_acceleration(s), ...);
        return tuned_robot().with_limits(l);
    });
    visit("max_centripetal", 6.0, 5.0, -1.0, [](auto... s) {
        tempo::LimitsConfigs l;
        (l.max_centripetal(s), ...);
        return tuned_robot().with_limits(l);
    });
    visit("max_angular_velocity", 6.0, 5.0, -1.0, [](auto... s) {
        tempo::LimitsConfigs l;
        (l.max_angular_velocity(s), ...);
        return tuned_robot().with_limits(l);
    });
    visit("max_angular_acceleration", 20.0, 15.0, -1.0, [](auto... s) {
        tempo::LimitsConfigs l;
        (l.max_angular_acceleration(s), ...);
        return tuned_robot().with_limits(l);
    });
    visit("drift", 0.4, 0.3, 0.0, [](auto... s) {
        tempo::ReplanningConfigs r;
        (r.drift(s), ...);
        return tuned_robot().with_replanning(r);
    });
    visit("rate", 8.0, 5.0, 0.0, [](auto... s) {
        tempo::ReplanningConfigs r;
        (r.rate(s), ...);
        return tuned_robot().with_replanning(r);
    });
    visit("blend", 0.3, 0.2, -1.0, [](auto... s) {
        tempo::ReplanningConfigs r;
        (r.blend(s), ...);
        return tuned_robot().with_replanning(r);
    });
    visit("default_cap", 2.0, 1.5, nan, [](auto... s) {
        tempo::TerrainConfigs t;
        (t.default_cap(s), ...);
        return tuned_robot().with_terrain(t);
    });
    visit("cap", 2.5, 2.0, nan, [](auto... s) {
        tempo::TerrainConfigs t;
        (t.cap("block", s), ...);
        return tuned_robot().with_terrain(t);
    });
    visit("with_lag", 0.03, 0.02, -1.0, [](auto... s) {
        auto c = tuned_robot();
        (c.with_lag(s), ...);
        return c;
    });
    visit("with_obstacle_margin", 0.06, 0.04, -1.0, [](auto... s) {
        auto c = tuned_robot();
        (c.with_obstacle_margin(s), ...);
        return c;
    });
    visit("with_tolerance distance", 0.04, 0.03, 0.0, [](auto... s) {
        auto c = tuned_robot();
        (c.with_tolerance(s, same_kind(s, 0.05)), ...);
        return c;
    });
    visit("with_tolerance angle", 0.04, 0.03, 0.0, [](auto... s) {
        auto c = tuned_robot();
        (c.with_tolerance(same_kind(s, 0.05), s), ...);
        return c;
    });
    visit("with_pid translation", 7.0, 6.0, nan, [](auto... s) {
        auto c = tuned_robot();
        (c.with_pid(s, same_kind(s, 3.0)), ...);
        return c;
    });
    visit("with_pid rotation", 7.0, 6.0, nan, [](auto... s) {
        auto c = tuned_robot();
        (c.with_pid(same_kind(s, 3.0), s), ...);
        return c;
    });
}

/// what the core receives for `config`.
std::string core_blob(const tempo::detail::RobotConfig& config) {
    return tempo::detail::route_config_blob(config);
}

std::string core_blob(const tempo::TempoConfig& config) {
    return core_blob(tempo::detail::resolve(config));
}

int times_said(const std::string& out) {
    int count = 0;
    for (size_t at = out.find("live config value ignored"); at != std::string::npos;
         at = out.find("live config value ignored", at + 1)) {
        ++count;
    }
    return count;
}

class TunableSettingTest : public LiveConfigTest {};

TEST_F(TunableSettingTest, EveryFormResolvesAsThePlainNumber) {
    for_each_tunable([](const char* name, double value, double, double, auto build) {
        const std::string plain = core_blob(build(value));
        double answer = value;
        EXPECT_EQ(core_blob(build([&answer] { return answer; })), plain) << name << ", lambda";
        const std::function<double()> function = [&answer] { return answer; };
        EXPECT_EQ(core_blob(build(function)), plain) << name << ", std::function";
        EXPECT_EQ(core_blob(build(Answering{&answer})), plain) << name << ", callable object";
    });
}

TEST_F(TunableSettingTest, EveryFormIsLive) {
    for_each_tunable([](const char* name, double value, double, double, auto build) {
        double answer = value;
        EXPECT_NE(tempo::detail::resolve(build([&answer] { return answer; })).live, nullptr)
            << name << ", lambda";
        const std::function<double()> function = [&answer] { return answer; };
        EXPECT_NE(tempo::detail::resolve(build(function)).live, nullptr)
            << name << ", std::function";
        EXPECT_NE(tempo::detail::resolve(build(Answering{&answer})).live, nullptr)
            << name << ", callable object";
        EXPECT_EQ(tempo::detail::resolve(build(value)).live, nullptr) << name << ", plain";
    });
}

TEST_F(TunableSettingTest, TunablePidTakesEveryForm) {
    double kp = 7.0;
    const auto plain = core_blob(tuned_robot().with_pid(tempo::PidConstants{7.0, 0.1, 0.2},
                                                        tempo::PidConstants{3.0, 0.0, 0.0}));
    const auto rotation = [] { return tempo::PidConstants{3.0, 0.0, 0.0}; };
    const auto lambda = [&kp] { return tempo::PidConstants{kp, 0.1, 0.2}; };
    EXPECT_EQ(core_blob(tuned_robot().with_tunable_pid(lambda, rotation)), plain);
    const std::function<tempo::PidConstants()> function = lambda;
    EXPECT_EQ(core_blob(tuned_robot().with_tunable_pid(function, rotation)), plain);
    struct Gains {
        const double* kp;
        tempo::PidConstants operator()() const { return {*kp, 0.1, 0.2}; }
    };
    EXPECT_EQ(core_blob(tuned_robot().with_tunable_pid(Gains{&kp}, rotation)), plain);
}

TEST_F(TunableSettingTest, AChangedAnswerResolvesAsTheNewPlainNumber) {
    for_each_tunable([](const char* name, double value, double next, double, auto build) {
        double answer = value;
        install(build([&answer] { return answer; }));
        EXPECT_FALSE(tempo::detail::poll_live_config_now()) << name;
        answer = next;
        ASSERT_TRUE(tempo::detail::poll_live_config_now()) << name;
        const tempo::detail::RobotConfig expected = tempo::detail::resolve(build(next));
        EXPECT_EQ(core_blob(tempo::Tempo::config()), core_blob(expected)) << name;
        EXPECT_EQ(tempo::Tempo::config().constraints, expected.constraints) << name;
        tempo::Tempo::reset_for_testing();
    });
}

TEST_F(TunableSettingTest, GripSpeedAndCurrentRederiveTheLimits) {
    double cof = 1.1;
    double speed = 4.5;
    double stator = 60.0;
    double supply = 80.0;
    install(tuned_robot(tuned_module()
                            .cof([&] { return cof; })
                            .top_speed([&] { return speed; })
                            .stator_current_limit([&] { return stator; })
                            .supply_current_limit([&] { return supply; })));
    const auto derived = [&] {
        return tempo::detail::resolve(tuned_robot(tuned_module().cof(cof).top_speed(speed)
                                                      .stator_current_limit(stator)
                                                      .supply_current_limit(supply)));
    };
    EXPECT_EQ(tempo::Tempo::config().constraints, derived().constraints);

    const double full_acceleration = tempo::Tempo::config().constraints.max_acceleration_mps2;
    cof = 0.5;
    ASSERT_TRUE(tempo::detail::poll_live_config_now());
    EXPECT_DOUBLE_EQ(tempo::Tempo::config().constraints.max_centripetal_mps2, 0.5 * 9.81);
    EXPECT_LT(tempo::Tempo::config().constraints.max_acceleration_mps2, full_acceleration);
    EXPECT_EQ(core_blob(tempo::Tempo::config()), core_blob(derived()));

    speed = 4.4;
    ASSERT_TRUE(tempo::detail::poll_live_config_now());
    EXPECT_DOUBLE_EQ(tempo::Tempo::config().constraints.max_velocity_mps, 4.4);
    EXPECT_EQ(core_blob(tempo::Tempo::config()), core_blob(derived()));

    cof = 1.5;
    stator = 30.0;
    ASSERT_TRUE(tempo::detail::poll_live_config_now());
    EXPECT_LT(tempo::Tempo::config().constraints.max_acceleration_mps2, 1.5 * 9.81);
    EXPECT_EQ(core_blob(tempo::Tempo::config()), core_blob(derived()));

    supply = 15.0;
    ASSERT_TRUE(tempo::detail::poll_live_config_now());
    ASSERT_TRUE(tempo::Tempo::config().module_config->supply_current_limit_a());
    EXPECT_EQ(*tempo::Tempo::config().module_config->supply_current_limit_a(), 15.0);
    EXPECT_EQ(core_blob(tempo::Tempo::config()), core_blob(derived()));
}

TEST_F(TunableSettingTest, AnInvalidOrThrowingAnswerKeepsTheConfigAndSaysOneLine) {
    for_each_tunable([](const char* name, double value, double, double refused, auto build) {
        double answer = value;
        bool throws = false;
        install(build([&] {
            if (throws) throw std::runtime_error("sensor down");
            return answer;
        }));
        const std::string active = core_blob(tempo::Tempo::config());
        double now = 0.0;
        const auto poll_five = [&] {
            for (int poll = 0; poll < 5; ++poll, now += 0.2) {
                EXPECT_FALSE(tempo::detail::poll_live_config(now)) << name;
                // a refused value that keeps moving is still the one failure
                if (answer != value) answer -= 1.0;
            }
        };

        answer = refused;
        ::tempo::testing::capture_stderr();
        poll_five();
        EXPECT_EQ(times_said(::tempo::testing::captured_stderr()), 1) << name << ", refused";
        EXPECT_EQ(core_blob(tempo::Tempo::config()), active) << name;

        answer = value;
        tempo::detail::poll_live_config(now);
        now += 0.2;
        EXPECT_EQ(core_blob(tempo::Tempo::config()), active) << name;

        throws = true;
        ::tempo::testing::capture_stderr();
        poll_five();
        EXPECT_EQ(times_said(::tempo::testing::captured_stderr()), 1) << name << ", threw";
        EXPECT_EQ(core_blob(tempo::Tempo::config()), active) << name;
        throws = false;
        tempo::Tempo::reset_for_testing();
    });
}

TEST_F(TunableSettingTest, ALaterPlainNumberDropsTheSupplier) {
    for_each_tunable([](const char* name, double value, double next, double, auto build) {
        int reads = 0;
        const std::function<double()> supplier = [&] {
            ++reads;
            return value;
        };
        const auto config = build(supplier, next);
        const tempo::detail::RobotConfig resolved = tempo::detail::resolve(config);
        EXPECT_EQ(resolved.live, nullptr) << name;
        EXPECT_EQ(reads, 0) << name;
        EXPECT_EQ(core_blob(resolved), core_blob(build(next))) << name;
    });
}

TEST_F(TunableSettingTest, ASensitivityDropsADriftSupplier) {
    int reads = 0;
    const auto replanning = tempo::ReplanningConfigs{}
                                .drift([&] {
                                    ++reads;
                                    return 0.4;
                                })
                                .drift(tempo::Sensitivity::High);
    const auto resolved = tempo::detail::resolve(tuned_robot().with_replanning(replanning));
    EXPECT_EQ(resolved.live, nullptr);
    EXPECT_EQ(reads, 0);
    EXPECT_EQ(core_blob(resolved),
              core_blob(tuned_robot().with_replanning(
                  tempo::ReplanningConfigs{}.drift(tempo::Sensitivity::High))));
}

TEST_F(TunableSettingTest, EverySettingIsSampledAtFiveHertz) {
    for_each_tunable([](const char* name, double value, double, double, auto build) {
        int reads = 0;
        install(build([&] {
            ++reads;
            return value;
        }));
        const int at_build = reads;
        double now = 0.0;
        for (int tick = 0; tick < 50; ++tick, now += 0.02) tempo::detail::poll_live_config(now);
        // one second of 20 ms polls samples at 0, 200, 400, 600 and 800 ms.
        EXPECT_EQ(reads - at_build, 5) << name;
        tempo::Tempo::reset_for_testing();
    });
}

TEST_F(TunableSettingTest, ALegsSupplierIsReadWhenTheRouteIsBuiltAndKept) {
    install(tuned_robot().with_replanning(tempo::ReplanningConfigs{}.blend(0.4)));
    int reads = 0;
    double drift = 0.5;
    double rate = 4.0;
    auto route = tempo::Composer::start_at(2.0, 2.0, 0.0);
    route.origin_alliance(tempo::Alliance::Blue);
    route.replanning(tempo::ReplanningConfigs{}
                         .drift([&] {
                             ++reads;
                             return drift;
                         })
                         .rate([&] {
                             ++reads;
                             return rate;
                         }));
    route.to(6.0, 2.0);
    EXPECT_EQ(reads, 0) << "authoring a leg reads no supplier";

    auto definition = ComposerAccess::freeze(route);
    EXPECT_GT(reads, 0);
    const int at_build = reads;
    drift = 0.9;
    rate = 2.0;
    const auto runtime = ComposerAccess::new_runtime(definition, Policy::Authored);
    const auto& settings = runtime->segments_view()[0].replan_settings;
    ASSERT_TRUE(settings.has_value());
    EXPECT_EQ(settings->tracking_error_threshold_m, 0.5);
    EXPECT_EQ(settings->min_interval_s, 0.25);
    EXPECT_EQ(settings->blend_duration_s, 0.4) << "a setting the leg leaves out is the robot's";
    (void)ComposerAccess::route_json(*runtime);
    EXPECT_EQ(reads, at_build) << "the built route keeps the value it read";
}

/// the replanning block of `runtime`'s first leg, as the core receives it.
nlohmann::json first_leg_replan(const tempo::TempoAuto& runtime) {
    const auto text = ComposerAccess::route_json(runtime);
    EXPECT_TRUE(text.has_value());
    return nlohmann::json::parse(*text).at("segments").at(0).at("replan");
}

TEST_F(TunableSettingTest, ALegFollowsTheRobotForWhatItDoesNotState) {
    double robot_drift = 0.4;
    double robot_rate = 10.0;
    double robot_blend = 0.3;
    install(tuned_robot().with_replanning(tempo::ReplanningConfigs{}
                                              .drift([&] { return robot_drift; })
                                              .rate([&] { return robot_rate; })
                                              .blend([&] { return robot_blend; })));
    int leg_reads = 0;
    double leg_blend = 0.15;
    auto route = tempo::Composer::start_at(2.0, 2.0, 0.0);
    route.origin_alliance(tempo::Alliance::Blue);
    route.replanning(tempo::ReplanningConfigs{}.rate(4.0).blend([&] {
        ++leg_reads;
        return leg_blend;
    }));
    route.to(6.0, 2.0);
    const auto definition = ComposerAccess::freeze(route);
    const int at_freeze = leg_reads;

    const auto first = ComposerAccess::new_runtime(definition, Policy::Authored);
    EXPECT_EQ(first_leg_replan(*first).at("trackingErrorThresholdM").get<double>(), 0.4);

    robot_drift = 0.7;
    robot_rate = 2.0;
    robot_blend = 0.5;
    leg_blend = 0.9;
    ASSERT_TRUE(tempo::detail::poll_live_config_now());
    const auto again = ComposerAccess::new_runtime(definition, Policy::Authored);
    const auto replan = first_leg_replan(*again);
    EXPECT_EQ(replan.at("trackingErrorThresholdM").get<double>(), 0.7)
        << "a setting the leg leaves out follows the robot";
    EXPECT_EQ(replan.at("minIntervalS").get<double>(), 0.25) << "a stated number stays";
    EXPECT_EQ(replan.at("blendDurationS").get<double>(), 0.15)
        << "a stated supplier keeps the value the route read";
    EXPECT_EQ(leg_reads, at_freeze);
}

TEST_F(TunableSettingTest, ALegSensitivityScalesTheRobotsCurrentDrift) {
    double robot_drift = 0.4;
    install(tuned_robot().with_replanning(
        tempo::ReplanningConfigs{}.drift([&] { return robot_drift; })));
    auto route = tempo::Composer::start_at(2.0, 2.0, 0.0);
    route.origin_alliance(tempo::Alliance::Blue);
    route.replanning(tempo::ReplanningConfigs{}.drift(tempo::Sensitivity::High));
    route.to(6.0, 2.0);
    const auto definition = ComposerAccess::freeze(route);
    robot_drift = 0.8;
    ASSERT_TRUE(tempo::detail::poll_live_config_now());
    const auto runtime = ComposerAccess::new_runtime(definition, Policy::Authored);
    EXPECT_DOUBLE_EQ(first_leg_replan(*runtime).at("trackingErrorThresholdM").get<double>(), 0.4);
}

TEST_F(TunableSettingTest, LinearLimitsRefuseWhatIsNotFiniteAndPositive) {
    const double inf = std::numeric_limits<double>::infinity();
    const double nan = std::numeric_limits<double>::quiet_NaN();
    using Set = void (*)(tempo::LimitsConfigs&, double);
    using Supply = void (*)(tempo::LimitsConfigs&, std::function<double()>);
    const struct {
        const char* name;
        Set set;
        Supply supply;
    } limits[] = {
        {"max_velocity", [](auto& l, double v) { l.max_velocity(v); },
         [](auto& l, std::function<double()> f) { l.max_velocity(std::move(f)); }},
        {"max_acceleration", [](auto& l, double v) { l.max_acceleration(v); },
         [](auto& l, std::function<double()> f) { l.max_acceleration(std::move(f)); }},
        {"max_centripetal", [](auto& l, double v) { l.max_centripetal(v); },
         [](auto& l, std::function<double()> f) { l.max_centripetal(std::move(f)); }},
    };
    for (const auto& limit : limits) {
        for (const double bad : {0.0, -1.0, nan, inf, -inf}) {
            tempo::LimitsConfigs plain;
            EXPECT_THROW(limit.set(plain, bad), std::invalid_argument) << limit.name << " " << bad;

            tempo::LimitsConfigs supplied;
            limit.supply(supplied, [bad] { return bad; });
            EXPECT_THROW((void)tempo::detail::resolve(tuned_robot().with_limits(supplied)),
                         std::invalid_argument)
                << limit.name << " " << bad;

            double answer = 3.0;
            tempo::LimitsConfigs live;
            limit.supply(live, [&answer] { return answer; });
            install(tuned_robot().with_limits(live));
            const std::string active = core_blob(tempo::Tempo::config());
            answer = bad;
            ::tempo::testing::capture_stderr();
            double now = 0.0;
            for (int poll = 0; poll < 4; ++poll, now += 0.2) {
                EXPECT_FALSE(tempo::detail::poll_live_config(now));
            }
            EXPECT_EQ(times_said(::tempo::testing::captured_stderr()), 1)
                << limit.name << " " << bad;
            EXPECT_EQ(core_blob(tempo::Tempo::config()), active) << limit.name << " " << bad;
            tempo::Tempo::reset_for_testing();
        }
    }
}

TEST_F(TunableSettingTest, ANanFromATerrainSupplierNeverLiftsItsCap) {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    for (const bool by_id : {false, true}) {
        double answer = 2.0;
        tempo::TerrainConfigs terrain;
        if (by_id) {
            terrain.cap("block", [&answer] { return answer; });
        } else {
            terrain.default_cap([&answer] { return answer; });
        }
        const auto active_cap = [] { return tempo::Tempo::config().terrain.cap_for("block"); };

        answer = nan;
        EXPECT_THROW((void)tempo::detail::resolve(tuned_robot().with_terrain(terrain)),
                     std::invalid_argument);
        EXPECT_THROW((void)terrain.cap_for("block"), std::invalid_argument);

        answer = 2.0;
        install(tuned_robot().with_terrain(terrain));
        const std::string active = core_blob(tempo::Tempo::config());
        answer = nan;
        ::tempo::testing::capture_stderr();
        double now = 0.0;
        for (int poll = 0; poll < 5; ++poll, now += 0.2) {
            EXPECT_FALSE(tempo::detail::poll_live_config(now));
        }
        const std::string printed = ::tempo::testing::captured_stderr();
        EXPECT_EQ(times_said(printed), 1) << printed;
        EXPECT_NE(printed.find(std::string("terrain cap ") + (by_id ? "block" : "default")
                               + " must be a number; got NaN"),
                  std::string::npos)
            << printed;
        ASSERT_TRUE(active_cap().has_value());
        EXPECT_EQ(*active_cap(), 2.0);
        EXPECT_EQ(core_blob(tempo::Tempo::config()), active);

        answer = 1.5;
        EXPECT_TRUE(tempo::detail::poll_live_config(now));
        ASSERT_TRUE(active_cap().has_value());
        EXPECT_EQ(*active_cap(), 1.5);
        tempo::Tempo::reset_for_testing();
    }
}

TEST_F(TunableSettingTest, ATerrainSupplierAnswersNoCapAsThePlainNumberDoes) {
    const double inf = std::numeric_limits<double>::infinity();
    for (const double no_cap : {0.0, -1.0, inf, -inf}) {
        EXPECT_EQ(core_blob(tuned_robot().with_terrain(
                      tempo::TerrainConfigs{}.default_cap([no_cap] { return no_cap; }))),
                  core_blob(tuned_robot().with_terrain(tempo::TerrainConfigs{}.default_cap(no_cap))))
            << no_cap;
        EXPECT_EQ(core_blob(tuned_robot().with_terrain(
                      tempo::TerrainConfigs{}.default_cap(1.0).cap("block", [no_cap] { return no_cap; }))),
                  core_blob(tuned_robot().with_terrain(
                      tempo::TerrainConfigs{}.default_cap(1.0).cap("block", no_cap))))
            << no_cap;
    }
}

TEST_F(TunableSettingTest, AngularLimitsAllowInfinityAndRefuseNegativeOrNaN) {
    const double inf = std::numeric_limits<double>::infinity();
    const double nan = std::numeric_limits<double>::quiet_NaN();
    EXPECT_NO_THROW(tempo::LimitsConfigs{}.max_angular_velocity(inf));
    EXPECT_NO_THROW(tempo::LimitsConfigs{}.max_angular_acceleration(inf));
    for (const double bad : {-1.0, nan}) {
        EXPECT_THROW(tempo::LimitsConfigs{}.max_angular_velocity(bad), std::invalid_argument);
        EXPECT_THROW(tempo::LimitsConfigs{}.max_angular_acceleration(bad), std::invalid_argument);
    }
    const auto infinite = tempo::detail::resolve(tuned_robot().with_limits(
        tempo::LimitsConfigs{}.max_angular_velocity([inf] { return inf; })
            .max_angular_acceleration([inf] { return inf; })));
    EXPECT_EQ(core_blob(infinite),
              core_blob(tuned_robot().with_limits(
                  tempo::LimitsConfigs{}.max_angular_velocity(inf).max_angular_acceleration(inf))));
    for (const double bad : {-1.0, nan}) {
        EXPECT_THROW((void)tempo::detail::resolve(tuned_robot().with_limits(
                         tempo::LimitsConfigs{}.max_angular_velocity([bad] { return bad; }))),
                     std::invalid_argument);
        EXPECT_THROW((void)tempo::detail::resolve(tuned_robot().with_limits(
                         tempo::LimitsConfigs{}.max_angular_acceleration([bad] { return bad; }))),
                     std::invalid_argument);
    }
}

TEST_F(TunableSettingTest, AFailedLegSupplierLeavesItsSettingToTheRobotAndSaysOneLine) {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    const auto boom = []() -> double { throw std::runtime_error("sensor down"); };
    const struct {
        const char* name;
        std::function<void(tempo::ReplanningConfigs&)> state;
        const char* key;
        double robot;
    } cases[] = {
        {"drift NaN", [&](auto& r) { r.drift([nan] { return nan; }); }, "trackingErrorThresholdM", 0.6},
        {"drift infinity", [&](auto& r) { r.drift([inf] { return inf; }); }, "trackingErrorThresholdM", 0.6},
        {"drift below zero", [](auto& r) { r.drift([] { return -1.0; }); }, "trackingErrorThresholdM", 0.6},
        {"drift throws", [&](auto& r) { r.drift(boom); }, "trackingErrorThresholdM", 0.6},
        {"rate NaN", [&](auto& r) { r.rate([nan] { return nan; }); }, "minIntervalS", 0.2},
        {"rate infinity", [&](auto& r) { r.rate([inf] { return inf; }); }, "minIntervalS", 0.2},
        {"rate zero", [](auto& r) { r.rate([] { return 0.0; }); }, "minIntervalS", 0.2},
        {"rate throws", [&](auto& r) { r.rate(boom); }, "minIntervalS", 0.2},
        {"blend NaN", [&](auto& r) { r.blend([nan] { return nan; }); }, "blendDurationS", 0.4},
        {"blend infinity", [&](auto& r) { r.blend([inf] { return inf; }); }, "blendDurationS", 0.4},
        {"blend below zero", [](auto& r) { r.blend([] { return -1.0; }); }, "blendDurationS", 0.4},
        {"blend throws", [&](auto& r) { r.blend(boom); }, "blendDurationS", 0.4},
    };
    for (const auto& c : cases) {
        install(tuned_robot().with_replanning(
            tempo::ReplanningConfigs{}.drift(0.6).rate(5.0).blend(0.4)));
        tempo::ReplanningConfigs leg;
        c.state(leg);
        auto route = tempo::Composer::start_at(2.0, 2.0, 0.0);
        route.origin_alliance(tempo::Alliance::Blue);
        route.replanning(leg);
        route.to(4.0, 2.0);
        route.to(6.0, 2.0);
        ::tempo::testing::capture_stderr();
        const auto definition = ComposerAccess::freeze(route);
        const auto runtime = ComposerAccess::new_runtime(definition, Policy::Authored);
        const auto replan = first_leg_replan(*runtime);
        const auto again = ComposerAccess::new_runtime(definition, Policy::Authored);
        (void)first_leg_replan(*again);
        EXPECT_EQ(times_said(::tempo::testing::captured_stderr()), 1) << c.name;
        EXPECT_DOUBLE_EQ(replan.at(c.key).get<double>(), c.robot) << c.name;
        tempo::Tempo::reset_for_testing();
    }
}

TEST_F(TunableSettingTest, AFailedLegSupplierFollowsTheRobotAfterwards) {
    double robot_drift = 0.4;
    install(tuned_robot().with_replanning(
        tempo::ReplanningConfigs{}.drift([&] { return robot_drift; })));
    auto route = tempo::Composer::start_at(2.0, 2.0, 0.0);
    route.origin_alliance(tempo::Alliance::Blue);
    route.replanning(tempo::ReplanningConfigs{}.drift(
        []() -> double { throw std::runtime_error("sensor down"); }));
    route.to(6.0, 2.0);
    ::tempo::testing::capture_stderr();
    const auto definition = ComposerAccess::freeze(route);
    (void)::tempo::testing::captured_stderr();
    robot_drift = 0.7;
    ASSERT_TRUE(tempo::detail::poll_live_config_now());
    const auto runtime = ComposerAccess::new_runtime(definition, Policy::Authored);
    EXPECT_EQ(first_leg_replan(*runtime).at("trackingErrorThresholdM").get<double>(), 0.7);
}

TEST_F(TunableSettingTest, LegsOfOneCallReadTheirSupplierOnceAcrossBuildsAndFreezes) {
    install(tuned_robot());
    int reads = 0;
    auto route = tempo::Composer::start_at(2.0, 2.0, 0.0);
    route.origin_alliance(tempo::Alliance::Blue);
    route.replanning(tempo::ReplanningConfigs{}.drift([&] {
        ++reads;
        return 0.3 + 0.1 * reads;
    }));
    route.to(4.0, 2.0);
    route.to(6.0, 2.0);
    route.to(8.0, 2.0);
    const auto definition = ComposerAccess::freeze(route);
    EXPECT_EQ(reads, 1);
    EXPECT_EQ(ComposerAccess::freeze(route), definition);
    const auto runtime = ComposerAccess::new_runtime(definition, Policy::Authored);
    const auto text = ComposerAccess::route_json(*runtime);
    ASSERT_TRUE(text.has_value());
    const auto parsed = nlohmann::json::parse(*text);
    for (const auto& leg : parsed.at("segments")) {
        EXPECT_DOUBLE_EQ(leg.at("replan").at("trackingErrorThresholdM").get<double>(), 0.4);
    }
    EXPECT_EQ(reads, 1);
}

TEST_F(TunableSettingTest, ARouteKeepsItsAuthoredFormThroughAChangeItsLegsDoNotRead) {
    double robot_blend = 0.3;
    double robot_rate = 10.0;
    install(tuned_robot().with_replanning(tempo::ReplanningConfigs{}
                                              .blend([&] { return robot_blend; })
                                              .rate([&] { return robot_rate; })));
    auto route = tempo::Composer::start_at(2.0, 2.0, 0.0);
    route.origin_alliance(tempo::Alliance::Blue);
    route.replanning(tempo::ReplanningConfigs{}.drift(0.5).blend(0.2));
    route.to(6.0, 2.0);
    const auto definition = ComposerAccess::freeze(route);
    const auto first = ComposerAccess::definition_route(*definition);

    robot_blend = 0.6;
    ASSERT_TRUE(tempo::detail::poll_live_config_now());
    EXPECT_EQ(ComposerAccess::definition_route(*definition), first)
        << "the leg states its blend, so the robot's does not reach its route";

    robot_rate = 4.0;
    ASSERT_TRUE(tempo::detail::poll_live_config_now());
    EXPECT_NE(ComposerAccess::definition_route(*definition), first)
        << "the leg inherits the rate";
}

TEST_F(TunableSettingTest, ReplanningHasOneRuleForNumbersAndSuppliers) {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    using Replanning = tempo::ReplanningConfigs;
    using Number = std::function<void(Replanning&, double)>;
    using Supplied = std::function<void(Replanning&, std::function<double()>)>;
    const struct {
        const char* name;
        Number number;
        Supplied supplied;
        std::vector<double> refused;
    } settings[] = {
        {"drift", [](Replanning& r, double v) { r.drift(v); },
         [](Replanning& r, std::function<double()> f) { r.drift(std::move(f)); },
         {0.0, -1.0, nan, inf, -inf}},
        {"rate", [](Replanning& r, double v) { r.rate(v); },
         [](Replanning& r, std::function<double()> f) { r.rate(std::move(f)); },
         {0.0, -1.0, nan, inf, -inf}},
        {"blend", [](Replanning& r, double v) { r.blend(v); },
         [](Replanning& r, std::function<double()> f) { r.blend(std::move(f)); },
         {-1.0, nan, inf, -inf}},
    };
    for (const auto& setting : settings) {
        for (const double bad : setting.refused) {
            Replanning plain;
            EXPECT_THROW(setting.number(plain, bad), std::invalid_argument)
                << setting.name << " " << bad;

            Replanning answering;
            setting.supplied(answering, [bad] { return bad; });
            EXPECT_THROW((void)tempo::detail::resolve(tuned_robot().with_replanning(answering)),
                         std::invalid_argument)
                << setting.name << " " << bad;

            double answer = 0.5;
            Replanning live;
            setting.supplied(live, [&answer] { return answer; });
            install(tuned_robot().with_replanning(live));
            const std::string active = core_blob(tempo::Tempo::config());
            answer = bad;
            ::tempo::testing::capture_stderr();
            double now = 0.0;
            for (int poll = 0; poll < 4; ++poll, now += 0.2) {
                EXPECT_FALSE(tempo::detail::poll_live_config(now));
            }
            EXPECT_EQ(times_said(::tempo::testing::captured_stderr()), 1)
                << setting.name << " " << bad;
            EXPECT_EQ(core_blob(tempo::Tempo::config()), active) << setting.name << " " << bad;
            tempo::Tempo::reset_for_testing();
        }
    }
}

TEST_F(TunableSettingTest, ABlendOfZeroMeansNoBlendInEveryForm) {
    const auto plain = tempo::detail::resolve(
        tuned_robot().with_replanning(tempo::ReplanningConfigs{}.blend(0.0)));
    EXPECT_EQ(plain.replan.blend_duration_s, 0.0);
    EXPECT_EQ(core_blob(tuned_robot().with_replanning(
                  tempo::ReplanningConfigs{}.blend([] { return 0.0; }))),
              core_blob(plain));
}

TEST_F(TunableSettingTest, AFailedReadIsTriedAgainOnTheNextPoll) {
    double answer = 3.0;
    int reads = 0;
    int fail_on = -1;
    install(tuned_robot().with_limits(tempo::LimitsConfigs{}.max_velocity([&] {
        if (++reads == fail_on) throw std::runtime_error("a read failed once");
        return answer;
    })));
    answer = 2.5;
    fail_on = reads + 1;
    ::tempo::testing::capture_stderr();
    EXPECT_FALSE(tempo::detail::poll_live_config_now());
    EXPECT_EQ(times_said(::tempo::testing::captured_stderr()), 1);
    EXPECT_EQ(tempo::Tempo::config().constraints.max_velocity_mps, 3.0);

    EXPECT_TRUE(tempo::detail::poll_live_config_now()) << "the next poll reads it again";
    EXPECT_EQ(tempo::Tempo::config().constraints.max_velocity_mps, 2.5);
}

TEST_F(TunableSettingTest, ABadValueLeavesEveryOtherChangeToApply) {
    double velocity = 3.0;
    double acceleration = 4.0;
    double margin = 0.1;
    install(tuned_robot()
                .with_limits(tempo::LimitsConfigs{}
                                 .max_velocity([&] { return velocity; })
                                 .max_acceleration([&] { return acceleration; }))
                .with_obstacle_margin([&] { return margin; }));
    velocity = std::nan("");
    acceleration = 3.5;
    margin = 0.2;
    ::tempo::testing::capture_stderr();
    EXPECT_TRUE(tempo::detail::poll_live_config_now());
    EXPECT_FALSE(tempo::detail::poll_live_config_now());
    const std::string printed = ::tempo::testing::captured_stderr();
    EXPECT_EQ(times_said(printed), 1) << printed;
    EXPECT_NE(printed.find("limits.max_velocity: max velocity must be finite and positive"),
              std::string::npos)
        << printed;
    const auto& active = tempo::Tempo::config();
    EXPECT_EQ(active.constraints.max_velocity_mps, 3.0) << "the bad setting keeps its last good value";
    EXPECT_EQ(active.constraints.max_acceleration_mps2, 3.5);
    EXPECT_EQ(active.obstacle_margin_m, 0.2);

    velocity = 2.5;
    EXPECT_TRUE(tempo::detail::poll_live_config_now());
    EXPECT_EQ(tempo::Tempo::config().constraints.max_velocity_mps, 2.5);
    EXPECT_EQ(tempo::Tempo::config().constraints.max_acceleration_mps2, 3.5);
}

TEST_F(TunableSettingTest, EachFailureSaysItsOwnLine) {
    double velocity = 3.0;
    double margin = 0.1;
    bool throws = false;
    install(tuned_robot()
                .with_limits(tempo::LimitsConfigs{}.max_velocity([&] {
                    if (throws) throw std::runtime_error("sensor down");
                    return velocity;
                }))
                .with_obstacle_margin([&] { return margin; }));
    ::tempo::testing::capture_stderr();
    velocity = -1.0;
    (void)tempo::detail::poll_live_config_now();
    velocity = -2.0;
    (void)tempo::detail::poll_live_config_now();
    margin = -1.0;
    (void)tempo::detail::poll_live_config_now();
    throws = true;
    (void)tempo::detail::poll_live_config_now();
    (void)tempo::detail::poll_live_config_now();
    const std::string printed = ::tempo::testing::captured_stderr();
    EXPECT_EQ(times_said(printed), 3) << printed;
    EXPECT_NE(printed.find("limits.max_velocity: max velocity must be finite"), std::string::npos);
    EXPECT_NE(printed.find("obstacle_margin: "), std::string::npos);
    EXPECT_NE(printed.find("limits.max_velocity: sensor down"), std::string::npos);
    EXPECT_EQ(tempo::Tempo::config().constraints.max_velocity_mps, 3.0);
    EXPECT_EQ(tempo::Tempo::config().obstacle_margin_m, 0.1);
}

TEST_F(TunableSettingTest, AnswersRefusedTogetherKeepTheConfigAndSayWhy) {
    double speed = 4.5;
    double margin = 0.1;
    install(tuned_robot(tuned_module().top_speed([&] { return speed; }))
                .with_obstacle_margin([&] { return margin; }));
    const std::string active = core_blob(tempo::Tempo::config());
    // each is a good number; this top speed leaves the current limit nothing to accelerate with
    speed = 3.0;
    margin = 0.2;
    ::tempo::testing::capture_stderr();
    EXPECT_FALSE(tempo::detail::poll_live_config_now());
    EXPECT_FALSE(tempo::detail::poll_live_config_now());
    EXPECT_FALSE(tempo::detail::poll_live_config_now());
    const std::string printed = ::tempo::testing::captured_stderr();
    EXPECT_EQ(times_said(printed), 1) << printed;
    EXPECT_NE(printed.find("Drive current budget"), std::string::npos) << printed;
    EXPECT_EQ(core_blob(tempo::Tempo::config()), active);

    speed = 4.4;
    EXPECT_TRUE(tempo::detail::poll_live_config_now());
    EXPECT_EQ(tempo::Tempo::config().module_config->max_drive_speed_mps(), 4.4);
    EXPECT_EQ(tempo::Tempo::config().obstacle_margin_m, 0.2);
}

// the rebuild on the helper thread, as it runs on a robot.
class LiveRebuildTest : public LiveTuningTest {
protected:
    void SetUp() override {
        LiveTuningTest::SetUp();
        tempo::detail::rebuild_live_config_on_helper_for_testing(true);
    }

    void TearDown() override {
        release_helper();
        settle();
        LiveTuningTest::TearDown();
    }

    /// polls as a loop would until no rebuild is in flight.
    static void settle() {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
        while (tempo::detail::live_rebuild_in_flight()
               && std::chrono::steady_clock::now() < deadline) {
            std::this_thread::sleep_for(std::chrono::microseconds(200));
        }
        ASSERT_FALSE(tempo::detail::live_rebuild_in_flight());
    }

    /// keeps the urgent helper busy until `release_helper`.
    void hold_helper() {
        gate_ = std::make_shared<std::promise<void>>();
        auto opened = gate_->get_future().share();
        auto started = std::make_shared<std::promise<void>>();
        auto running = started->get_future();
        tempo::detail::submit_urgent([opened, started] {
            started->set_value();
            opened.wait();
        });
        running.wait();
    }

    void release_helper() {
        if (gate_) gate_->set_value();
        gate_.reset();
    }

    std::shared_ptr<std::promise<void>> gate_;
};

TEST_F(LiveRebuildTest, TheHelperBuildsTheConfigAndNoSupplierRunsOffTheLoop) {
    const std::thread::id loop = std::this_thread::get_id();
    std::atomic<int> off_loop{0};
    double speed = 3.0;
    double cof = 1.1;
    const auto on_loop = [&, loop](const double& value) {
        if (std::this_thread::get_id() != loop) off_loop.fetch_add(1);
        return value;
    };
    tempo::Tempo::configure(
        tuned_robot(tuned_module().cof([&] { return on_loop(cof); }))
            .with_limits(tempo::LimitsConfigs{}.max_velocity([&] { return on_loop(speed); }))
            .with_terrain(tempo::TerrainConfigs{}.default_cap([&] { return on_loop(speed); }))
            .with_replanning(tempo::ReplanningConfigs{}.drift([&] { return on_loop(speed); })));
    speed = 2.5;
    cof = 0.9;
    EXPECT_FALSE(tempo::detail::poll_live_config_now()) << "a rebuild waits for the helper";
    EXPECT_EQ(tempo::Tempo::config().constraints.max_velocity_mps, 3.0);
    settle();
    const auto& active = tempo::Tempo::config();
    EXPECT_EQ(active.constraints.max_velocity_mps, 2.5);
    EXPECT_EQ(active.module_config->wheel_cof(), 0.9);
    EXPECT_EQ(*active.terrain.default_cap(), 2.5);
    EXPECT_EQ(active.replan.tracking_error_threshold_m, 2.5);
    EXPECT_EQ(off_loop.load(), 0) << "team code ran on a helper";
    EXPECT_EQ(core_blob(active),
              core_blob(tuned_robot(tuned_module().cof(0.9))
                            .with_limits(tempo::LimitsConfigs{}.max_velocity(2.5))
                            .with_terrain(tempo::TerrainConfigs{}.default_cap(2.5))
                            .with_replanning(tempo::ReplanningConfigs{}.drift(2.5))));
}

TEST_F(LiveRebuildTest, TheInstalledConfigsReadingIsAlreadyCached) {
    double speed = 3.0;
    tempo::Tempo::configure(tuned_robot().with_limits(
        tempo::LimitsConfigs{}.max_velocity([&] { return speed; })));
    speed = 2.5;
    (void)tempo::detail::poll_live_config_now();
    settle();
    const auto first = tempo::detail::resolved_config(tempo::Tempo::config());
    EXPECT_EQ(first, tempo::detail::resolved_config(tempo::Tempo::config()));
    EXPECT_EQ(first->blob, core_blob(tempo::Tempo::config()));
}

TEST_F(LiveRebuildTest, GainsReachARunningRouteWithoutTheHelper) {
    tempo::Tempo::configure(tuned_robot().with_pid([this] { return kp_; }, [] { return 4.0; }));
    auto route = command();
    route->initialize();
    for (int i = 0; i < 12; ++i) tick(*route);
    settle();
    hold_helper();
    kp_ = 9.0;
    double applied = 0.0;
    for (int i = 0; i < 12 && applied != 9.0; ++i) {
        tick(*route);
        applied = ComposerAccess::applied_gains(*route->runtime())->translation.kp;
    }
    EXPECT_EQ(applied, 9.0) << "the gain waited for a rebuild";
    EXPECT_EQ(tempo::detail::live_follower_gains().translation.kp, 9.0);
    EXPECT_EQ(tempo::Tempo::config().gains.translation.kp, 5.0)
        << "the active config changes only by a whole swap";
    release_helper();
    settle();
    EXPECT_EQ(tempo::Tempo::config().gains.translation.kp, 9.0);
    route->end(true);
}

TEST_F(LiveRebuildTest, OneRebuildIsInFlightAndTheNewestAnswersWin) {
    double speed = 3.0;
    tempo::Tempo::configure(tuned_robot().with_limits(
        tempo::LimitsConfigs{}.max_velocity([&] { return speed; })));
    hold_helper();
    for (const double value : {2.9, 2.8, 2.7, 2.6}) {
        speed = value;
        EXPECT_FALSE(tempo::detail::poll_live_config_now());
        EXPECT_TRUE(tempo::detail::live_rebuild_in_flight());
        EXPECT_EQ(tempo::Tempo::config().constraints.max_velocity_mps, 3.0);
    }
    release_helper();
    settle();
    (void)tempo::detail::poll_live_config_now();
    settle();
    EXPECT_EQ(tempo::Tempo::config().constraints.max_velocity_mps, 2.6);
}

TEST_F(LiveRebuildTest, ARefusedCombinationKeepsTheConfigAndSaysWhy) {
    double speed = 4.5;
    tempo::Tempo::configure(tuned_robot(tuned_module().top_speed([&] { return speed; })));
    const std::string active = core_blob(tempo::Tempo::config());
    speed = 3.0;
    ::tempo::testing::capture_stderr();
    (void)tempo::detail::poll_live_config_now();
    settle();
    for (int poll = 0; poll < 3; ++poll) {
        (void)tempo::detail::poll_live_config_now();
        settle();
    }
    const std::string printed = ::tempo::testing::captured_stderr();
    EXPECT_EQ(times_said(printed), 1) << printed;
    EXPECT_EQ(core_blob(tempo::Tempo::config()), active);
}

TEST_F(LiveRebuildTest, AConfigureDropsARebuildOfTheConfigBeforeIt) {
    double speed = 3.0;
    tempo::Tempo::configure(tuned_robot().with_limits(
        tempo::LimitsConfigs{}.max_velocity([&] { return speed; })));
    hold_helper();
    speed = 2.0;
    (void)tempo::detail::poll_live_config_now();
    tempo::Tempo::configure(tuned_robot().with_limits(tempo::LimitsConfigs{}.max_velocity(1.5)));
    release_helper();
    settle();
    EXPECT_EQ(tempo::Tempo::config().constraints.max_velocity_mps, 1.5);
}

TEST_F(LiveRebuildTest, ARouteStartDoesNotWaitForARebuild) {
    tempo::Tempo::configure(tuned_robot().with_limits(
        tempo::LimitsConfigs{}.max_velocity([this] { return speed_; })));
    auto route = command();
    warm(*route);
    const tempo::TempoAuto* warmed = route->upcoming_runtime();
    ASSERT_NE(warmed, nullptr);

    // the rebuild cannot finish while the helper is held, so a start that
    // waited for it would not have a runtime on this tick
    hold_helper();
    speed_ = 2.0;
    (void)tempo::detail::poll_live_config_now();
    ASSERT_TRUE(tempo::detail::live_rebuild_in_flight());
    route->initialize();
    ASSERT_EQ(route->runtime(), warmed) << "the start waited for the rebuild";
    tick(*route);
    EXPECT_TRUE(tempo::detail::live_rebuild_in_flight());
    EXPECT_EQ(ComposerAccess::built_config(*route->runtime())->constraints.max_velocity_mps, 3.0);

    release_helper();
    settle();
    EXPECT_EQ(tempo::Tempo::config().constraints.max_velocity_mps, 2.0);
    tick(*route);
    EXPECT_EQ(route->runtime(), warmed) << "the running route keeps the config it started on";
    EXPECT_EQ(ComposerAccess::built_config(*route->runtime())->constraints.max_velocity_mps, 3.0);
    route->end(true);

    auto next = command();
    next->initialize();
    tick(*next);
    ASSERT_NE(next->runtime(), nullptr);
    EXPECT_EQ(ComposerAccess::built_config(*next->runtime())->constraints.max_velocity_mps, 2.0)
        << "the finished config reaches the next route built";
    next->end(true);
}

TEST_F(LiveRebuildTest, TheNewestGainWinsOverARebuildStillToLand) {
    double kp = 5.0;
    tempo::Tempo::configure(tuned_robot().with_pid([&] { return kp; }, [] { return 3.0; }));
    hold_helper();
    kp = 7.0;
    (void)tempo::detail::poll_live_config_now();
    ASSERT_EQ(tempo::detail::live_follower_gains().translation.kp, 7.0);
    kp = 5.0;
    (void)tempo::detail::poll_live_config_now();
    ASSERT_EQ(tempo::detail::live_follower_gains().translation.kp, 5.0);
    release_helper();
    // read after every landing: a rebuild for 7 must never show through
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    bool in_flight = true;
    while (in_flight && std::chrono::steady_clock::now() < deadline) {
        in_flight = tempo::detail::live_rebuild_in_flight();
        ASSERT_EQ(tempo::detail::live_follower_gains().translation.kp, 5.0)
            << "the rebuild for 7 came back after the loop had moved on";
    }
    EXPECT_FALSE(in_flight);
    EXPECT_EQ(tempo::Tempo::config().gains.translation.kp, 5.0);
}

TEST_F(LiveRebuildTest, TheNewestGainWinsWhenTheNewestAnswersAreRefused) {
    double kp = 5.0;
    double speed = 4.5;
    double margin = 0.1;
    tempo::Tempo::configure(tuned_robot(tuned_module().top_speed([&] { return speed; }))
                                .with_obstacle_margin([&] { return margin; })
                                .with_pid([&] { return kp; }, [] { return 3.0; }));
    hold_helper();
    kp = 7.0;
    (void)tempo::detail::poll_live_config_now();
    kp = 5.0;
    speed = 3.0;
    margin = 0.2;
    (void)tempo::detail::poll_live_config_now();
    release_helper();
    settle();
    for (int poll = 0; poll < 10; ++poll) {
        (void)tempo::detail::poll_live_config_now();
        settle();
    }
    EXPECT_EQ(tempo::detail::live_follower_gains().translation.kp, 5.0);
    EXPECT_EQ(tempo::Tempo::config().gains.translation.kp, 5.0);
    EXPECT_EQ(tempo::Tempo::config().module_config->max_drive_speed_mps(), 4.5);
}

TEST_F(LiveRebuildTest, AnOvertakenRebuildIsNotInstalled) {
    double speed = 4.5;
    tempo::Tempo::configure(tuned_robot(tuned_module().top_speed([&] { return speed; })));
    hold_helper();
    speed = 4.45;
    (void)tempo::detail::poll_live_config_now();
    // good on its own, and refused once the drive model is derived from it
    speed = 3.0;
    (void)tempo::detail::poll_live_config_now();
    ::tempo::testing::capture_stderr();
    release_helper();
    settle();
    for (int poll = 0; poll < 3; ++poll) {
        (void)tempo::detail::poll_live_config_now();
        settle();
    }
    const std::string printed = ::tempo::testing::captured_stderr();
    EXPECT_EQ(tempo::Tempo::config().module_config->max_drive_speed_mps(), 4.5)
        << "the rebuild of the answer before the refused one was installed";
    EXPECT_EQ(times_said(printed), 1) << printed;
}

/// a module on a 40 A limit, and the top speed at which `Speed::Full` still resolves
/// and `Speed::Careful`, with 85% of the current, cannot overcome the drivetrain's
/// losses.
tempo::ModuleConfigs current_limited_module() {
    return tuned_module().stator_current_limit(40.0);
}
constexpr double kCarefulRefusedSpeed = 4.25;

TEST_F(LiveRebuildTest, AValueThatLosesASpeedLevelKeepsTheActiveConfig) {
    const auto at = [](double top) {
        return tuned_robot(current_limited_module().top_speed(top));
    };
    ASSERT_NO_THROW((void)tempo::speed_of(tempo::Speed::Full, at(kCarefulRefusedSpeed)));
    ASSERT_THROW((void)tempo::speed_of(tempo::Speed::Careful, at(kCarefulRefusedSpeed)),
                 std::invalid_argument);
    for (const bool on_helper : {true, false}) {
        tempo::detail::rebuild_live_config_on_helper_for_testing(on_helper);
        double speed = 4.5;
        double margin = 0.1;
        tempo::Tempo::configure(
            tuned_robot(current_limited_module().top_speed([&] { return speed; }))
                .with_obstacle_margin([&] { return margin; }));
        const std::string active = core_blob(tempo::Tempo::config());
        speed = kCarefulRefusedSpeed;
        margin = 0.2;
        ::tempo::testing::capture_stderr();
        for (int poll = 0; poll < 3; ++poll) {
            (void)tempo::detail::poll_live_config_now();
            settle();
        }
        const std::string printed = ::tempo::testing::captured_stderr();
        EXPECT_EQ(times_said(printed), 1) << printed;
        EXPECT_EQ(core_blob(tempo::Tempo::config()), active) << "on helper: " << on_helper;
        EXPECT_NO_THROW(
            (void)tempo::speed_of(tempo::Speed::Careful, tempo::detail::RobotConfig(
                                                             tempo::Tempo::config())));
    }
}

TEST_F(LiveRebuildTest, ALevelTheActiveConfigCouldNotGiveDoesNotBlockTuning) {
    double margin = 0.1;
    tempo::Tempo::configure(tuned_robot(current_limited_module().top_speed(kCarefulRefusedSpeed))
                                .with_obstacle_margin([&] { return margin; }));
    margin = 0.2;
    (void)tempo::detail::poll_live_config_now();
    settle();
    EXPECT_EQ(tempo::Tempo::config().obstacle_margin_m, 0.2);
}

TEST_F(LiveRebuildTest, AStartThatCannotBuildFailsItsDriveAndThrowsNothing) {
    for (const bool waits : {true, false}) {
        tempo::Tempo::configure(tuned_robot(current_limited_module().top_speed(4.5)));
        auto authored = tempo::Composer::start_at(2.0, 10.0, 0.0);
        authored.origin_alliance(tempo::Alliance::Neutral).reset_odometry(true);
        authored.speed(tempo::Speed::Careful).to(6.0, 10.0);
        auto definition = ComposerAccess::freeze(authored);
        tempo::Tempo::configure(
            tuned_robot(current_limited_module().top_speed(kCarefulRefusedSpeed)));
        auto route = h().standalone([definition] {
            return ComposerAccess::new_runtime(definition, Policy::Authored);
        });
        route->waits_for_builds_for_testing(waits);
        ::tempo::testing::capture_stderr();
        ASSERT_NO_THROW(route->initialize()) << "waits: " << waits;
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
        while (!route->is_finished() && std::chrono::steady_clock::now() < deadline) {
            ASSERT_NO_THROW(tick(*route)) << "waits: " << waits;
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        const std::string printed = ::tempo::testing::captured_stderr();
        EXPECT_TRUE(route->is_finished()) << "waits: " << waits;
        EXPECT_NE(printed.find("could not be built"), std::string::npos) << printed;
        ASSERT_NO_THROW(route->end(false));
    }
}

TEST_F(LiveRebuildTest, ARunningRouteArrivesByTheToleranceItWasBuiltWith) {
    double tolerance = 0.05;
    tempo::Tempo::configure(tuned_robot().with_tolerance([&] { return tolerance; },
                                                         [] { return 0.05; }));
    auto authored = tempo::Composer::start_at(2.0, 10.0, 0.0);
    authored.origin_alliance(tempo::Alliance::Neutral).reset_odometry(true);
    authored.to(3.0, 10.0);
    auto definition = ComposerAccess::freeze(authored);
    auto route = h().standalone([definition] {
        return ComposerAccess::new_runtime(definition, Policy::Authored);
    });
    route->waits_for_builds_for_testing(true);
    int failed = 0;
    route->on_leg_failure([&failed] { ++failed; });
    route->initialize();
    // held at the start, a metre short of the leg's end
    const auto blocked_tick = [&] {
        h().place({2.0, 10.0, 0.0});
        route->execute();
        h().t += 0.02;
    };
    for (int i = 0; i < 20; ++i) blocked_tick();
    tolerance = 1.5;
    (void)tempo::detail::poll_live_config_now();
    settle();
    ASSERT_EQ(tempo::Tempo::config().default_translation_tolerance_m, 1.5);
    // 60 s of loops: the stall watchdog ends a leg the robot cannot finish
    for (int i = 0; i < 3000 && !route->is_finished(); ++i) blocked_tick();
    EXPECT_TRUE(route->is_finished()) << "the leg counted a tolerance its core does not hold";
    EXPECT_GE(failed, 1) << "a blocked leg fails; it does not arrive";
    route->end(false);
}

TEST_F(LiveRebuildTest, ARouteBuiltAtItsStartTakesTheGainTheLoopFollows) {
    // the loop builds what it needs, and the rest of the answers are refused
    tempo::detail::rebuild_live_config_on_helper_for_testing(false);
    double speed = 4.5;
    tempo::Tempo::configure(tuned_robot(tuned_module().top_speed([&] { return speed; }))
                                .with_pid([this] { return kp_; }, [] { return 4.0; }));
    kp_ = 9.0;
    speed = 3.0;
    (void)tempo::detail::poll_live_config_now();
    ASSERT_EQ(tempo::Tempo::config().gains.translation.kp, 5.0);
    ASSERT_EQ(tempo::detail::live_follower_gains().translation.kp, 9.0);
    auto route = command();
    route->initialize();
    tick(*route);
    ASSERT_NE(route->runtime(), nullptr);
    EXPECT_EQ(ComposerAccess::applied_gains(*route->runtime())->translation.kp, 9.0);
    route->end(true);
}

TEST_F(LiveRebuildTest, ARefusedAnswerNeverBecomesLastGood) {
    tempo::detail::rebuild_live_config_on_helper_for_testing(false);
    double speed = 4.5;
    double margin = 0.1;
    bool throws = false;
    tempo::Tempo::configure(tuned_robot(tuned_module().top_speed([&] {
                                if (throws) throw std::runtime_error("sensor down");
                                return speed;
                            })).with_obstacle_margin([&] { return margin; }));
    ::tempo::testing::capture_stderr();
    speed = 3.0;
    EXPECT_FALSE(tempo::detail::poll_live_config_now()) << "refused as a combination";
    throws = true;
    margin = 0.2;
    EXPECT_TRUE(tempo::detail::poll_live_config_now())
        << "the throwing setting keeps the installed 4.5, not the refused 3.0";
    const std::string printed = ::tempo::testing::captured_stderr();
    EXPECT_EQ(times_said(printed), 2) << printed;
    EXPECT_NE(printed.find("module.top_speed: sensor down"), std::string::npos) << printed;
    EXPECT_EQ(tempo::Tempo::config().module_config->max_drive_speed_mps(), 4.5);
    EXPECT_EQ(tempo::Tempo::config().obstacle_margin_m, 0.2);
}

// a warmed route as a robot's loop holds it, which never waits for a build.
class LiveStartTest : public LiveRebuildTest {
protected:
    std::unique_ptr<RouteCommandCore> robot_command() {
        auto route = tempo::Composer::start_at(2.0, 10.0, 0.0);
        route.origin_alliance(tempo::Alliance::Neutral).reset_odometry(true);
        route.to(18.0, 10.0);
        auto definition = ComposerAccess::freeze(route);
        const std::thread::id loop = std::this_thread::get_id();
        auto made = h().standalone([definition, loop, calls = built_on_loop_] {
            if (std::this_thread::get_id() == loop) calls->fetch_add(1);
            return ComposerAccess::new_runtime(definition, Policy::Authored);
        });
        made->waits_for_builds_for_testing(false);
        for (int i = 0; i < 40 && !made->warm_progress().ready; ++i) {
            made->warmup_selected();
            made->settle_warmup();
        }
        return made;
    }

    void change_speed(double value) {
        speed_ = value;
        (void)tempo::detail::poll_live_config_now();
        settle();
    }

    void configure_speed() {
        tempo::Tempo::configure(tuned_robot().with_limits(
            tempo::LimitsConfigs{}.max_velocity([this] { return speed_; })));
    }

    std::shared_ptr<std::atomic<int>> built_on_loop_ = std::make_shared<std::atomic<int>>(0);
};

TEST_F(LiveStartTest, AWarmedRouteNotYetComparedStartsAsBuilt) {
    configure_speed();
    auto route = robot_command();
    const tempo::TempoAuto* warmed = route->upcoming_runtime();
    ASSERT_NE(warmed, nullptr);
    change_speed(2.0);
    built_on_loop_->store(0);
    route->initialize();
    EXPECT_EQ(route->runtime(), warmed) << "the start held for a comparison";
    EXPECT_EQ(ComposerAccess::built_config(*route->runtime())->constraints.max_velocity_mps, 3.0);
    EXPECT_EQ(built_on_loop_->load(), 0) << "the start built a route to compare on the loop";
    route->end(true);
}

TEST_F(LiveStartTest, ARouteComparedAndFoundDifferentIsBuiltAgainBeforeItRuns) {
    configure_speed();
    auto route = robot_command();
    ASSERT_NE(route->upcoming_runtime(), nullptr);
    change_speed(2.0);
    // the clock stands still, so the helper answers and the warm-up's debounce
    // has not run out
    for (int i = 0; i < 100; ++i) {
        route->warmup_selected();
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    route->initialize();
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (route->runtime() == nullptr && std::chrono::steady_clock::now() < deadline) {
        tick(*route);
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    ASSERT_NE(route->runtime(), nullptr);
    EXPECT_EQ(ComposerAccess::built_config(*route->runtime())->constraints.max_velocity_mps, 2.0);
    route->end(true);
}

TEST_F(LiveStartTest, ADisabledLoopBuildsNoRouteToCompare) {
    configure_speed();
    auto route = robot_command();
    const tempo::TempoAuto* warmed = route->upcoming_runtime();
    ASSERT_NE(warmed, nullptr);
    change_speed(2.0);
    built_on_loop_->store(0);
    for (int i = 0; i < 40; ++i) {
        h().t += 0.02;
        route->warmup_selected();
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    EXPECT_EQ(built_on_loop_->load(), 0);
    route->settle_warmup();
    const tempo::TempoAuto* rebuilt = route->upcoming_runtime();
    ASSERT_NE(rebuilt, nullptr);
    route->drop_warmup();
}

TEST_F(LiveStartTest, AValueThatChangesNothingThisRouteReadsKeepsItWarm) {
    double cap = 2.0;
    tempo::Tempo::configure(
        tuned_robot().with_terrain(tempo::TerrainConfigs{}.cap("elsewhere", [&] { return cap; })));
    auto route = robot_command();
    const tempo::TempoAuto* warmed = route->upcoming_runtime();
    ASSERT_NE(warmed, nullptr);
    cap = 1.5;
    (void)tempo::detail::poll_live_config_now();
    settle();
    for (int i = 0; i < 60; ++i) {
        h().t += 0.05;
        route->warmup_selected();
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    EXPECT_EQ(route->upcoming_runtime(), warmed);
    route->drop_warmup();
}

TEST_F(LiveRebuildTest, ARouteBuildSeesOneConfigOrTheOther) {
    // two settings that move together, read from the config and from what a build captures
    double velocity = 2.0;
    double acceleration = 3.0;
    tempo::Tempo::configure(tuned_robot().with_limits(tempo::LimitsConfigs{}
                                                          .max_velocity([&] { return velocity; })
                                                          .max_acceleration([&] { return acceleration; })));
    const auto together = [](const tempo::TrajectoryConstraints& c) {
        return c.max_acceleration_mps2 == c.max_velocity_mps + 1.0;
    };
    for (int step = 0; step < 400; ++step) {
        velocity = 2.0 + 0.001 * step;
        acceleration = velocity + 1.0;
        for (int tick_now = 0; tick_now < 3; ++tick_now) {
            (void)tempo::detail::poll_live_config_now();
            ASSERT_TRUE(together(tempo::Tempo::config().constraints)) << "step " << step;
            const auto inputs = tempo::detail::capture_build_inputs();
            ASSERT_TRUE(together(inputs->config->constraints)) << "step " << step;
            ASSERT_NE(tempo::detail::resolved_config(tempo::Tempo::config()), nullptr);
        }
    }
    settle();
    (void)tempo::detail::poll_live_config_now();
    settle();
    EXPECT_EQ(tempo::Tempo::config().constraints.max_velocity_mps, velocity);
}

TEST_F(LiveRebuildTest, AWarmedRouteIsBuiltAgainOnceAValueHolds) {
    tempo::Tempo::configure(tuned_robot().with_limits(
        tempo::LimitsConfigs{}.max_velocity([this] { return speed_; })));
    auto route = command();
    warm(*route);
    const tempo::TempoAuto* warmed = route->upcoming_runtime();
    ASSERT_NE(warmed, nullptr);
    speed_ = 2.0;
    for (int poll = 0; poll < 6; ++poll) {
        h().t += 0.2;
        route->warmup_selected();
        settle();
    }
    route->settle_warmup();
    route->warmup_selected();
    const tempo::TempoAuto* rebuilt = route->upcoming_runtime();
    ASSERT_NE(rebuilt, nullptr);
    EXPECT_EQ(ComposerAccess::built_config(*rebuilt)->constraints.max_velocity_mps, 2.0);
    route->drop_warmup();
}

TEST_F(TunableSettingTest, AnOlderReadBackInstalledAgainFollowsItsSuppliers) {
    double speed = 3.0;
    install(tuned_robot().with_limits(tempo::LimitsConfigs{}.max_velocity([&] { return speed; })));
    const tempo::TempoConfig saved = tempo::Tempo::config();

    speed = 2.0;
    ASSERT_TRUE(tempo::detail::poll_live_config_now());
    ASSERT_EQ(tempo::Tempo::config().constraints.max_velocity_mps, 2.0);

    tempo::Tempo::configure(saved);
    EXPECT_EQ(tempo::Tempo::config().constraints.max_velocity_mps, 3.0);
    EXPECT_TRUE(tempo::detail::poll_live_config_now()) << "the supplier answers 2, not 3";
    EXPECT_EQ(tempo::Tempo::config().constraints.max_velocity_mps, 2.0);
    EXPECT_FALSE(tempo::detail::poll_live_config_now());

    speed = 2.5;
    EXPECT_TRUE(tempo::detail::poll_live_config_now());
    EXPECT_EQ(tempo::Tempo::config().constraints.max_velocity_mps, 2.5);
}

TEST_F(TunableSettingTest, AReadBackInstalledAtTheCurrentAnswerStays) {
    double speed = 3.0;
    install(tuned_robot().with_limits(tempo::LimitsConfigs{}.max_velocity([&] { return speed; })));
    const tempo::TempoConfig saved = tempo::Tempo::config();
    speed = 2.0;
    ASSERT_TRUE(tempo::detail::poll_live_config_now());
    speed = 3.0;
    tempo::Tempo::configure(saved);
    EXPECT_FALSE(tempo::detail::poll_live_config_now());
    EXPECT_EQ(tempo::Tempo::config().constraints.max_velocity_mps, 3.0);
}

TEST_F(TunableSettingTest, AReadBackWhoseRebuildFailsKeepsItsValuesAndTriesAgain) {
    double speed = 3.0;
    install(tuned_robot().with_limits(tempo::LimitsConfigs{}.max_velocity([&] { return speed; })));
    const tempo::TempoConfig saved = tempo::Tempo::config();
    speed = 2.0;
    ASSERT_TRUE(tempo::detail::poll_live_config_now());

    speed = -1.0;
    tempo::Tempo::configure(saved);
    ::tempo::testing::capture_stderr();
    EXPECT_FALSE(tempo::detail::poll_live_config_now());
    EXPECT_FALSE(tempo::detail::poll_live_config_now());
    EXPECT_EQ(times_said(::tempo::testing::captured_stderr()), 1);
    EXPECT_EQ(tempo::Tempo::config().constraints.max_velocity_mps, 3.0);

    speed = 2.5;
    EXPECT_TRUE(tempo::detail::poll_live_config_now());
    EXPECT_EQ(tempo::Tempo::config().constraints.max_velocity_mps, 2.5);
}

TEST_F(TunableSettingTest, ALiveConfigPrintsEachCalibrationWarningOnce) {
    const char* const warning = "is at or above the motor model's free speed";
    const auto count = [warning](const std::string& out) {
        int found = 0;
        for (size_t at = out.find(warning); at != std::string::npos; at = out.find(warning, at + 1)) {
            ++found;
        }
        return found;
    };
    double speed = 4.5;
    install(tuned_robot(tuned_module().top_speed([&] { return speed; })));
    ::tempo::testing::capture_stderr();
    for (int round = 0; round < 3; ++round) {
        speed = 4.8;
        ASSERT_TRUE(tempo::detail::poll_live_config_now());
        speed = 4.5;
        ASSERT_TRUE(tempo::detail::poll_live_config_now());
    }
    EXPECT_EQ(count(::tempo::testing::captured_stderr()), 1);

    std::set<std::string> said;
    {
        tempo::detail::LiveWarningScope scope(said);
        (void)tuned_module().top_speed(4.8).derive_constraints(55.0);
    }
    EXPECT_EQ(said.size(), 1u) << "a live config's warning goes through the console thread";
}

TEST_F(TunableSettingTest, TheRobotsTunableReplanningReachesTheNextRoute) {
    double drift = 0.4;
    install(tuned_robot().with_replanning(tempo::ReplanningConfigs{}.drift([&] { return drift; })));
    drift = 0.7;
    ASSERT_TRUE(tempo::detail::poll_live_config_now());
    EXPECT_EQ(tempo::Tempo::config().replan.tracking_error_threshold_m, 0.7);
    auto route = tempo::Composer::start_at(2.0, 2.0, 0.0);
    route.origin_alliance(tempo::Alliance::Blue);
    route.replanning(tempo::ReplanningConfigs{}.rate(4.0));
    route.to(6.0, 2.0);
    const auto runtime = ComposerAccess::new_runtime(ComposerAccess::freeze(route), Policy::Authored);
    EXPECT_EQ(runtime->segments_view()[0].replan_settings->tracking_error_threshold_m, 0.7)
        << "a leg takes what it does not name from the robot's current config";
}

class TunableRouteTest : public LiveTuningTest {
protected:
    void reinstall(const tempo::TempoConfig& config) { tempo::Tempo::configure(config); }

    /// a route straight through the "block" terrain of `kTerrainPack`.
    std::unique_ptr<RouteCommandCore> crossing_command() {
        auto route = tempo::Composer::start_at(2.0, 10.0, 0.0);
        route.origin_alliance(tempo::Alliance::Neutral).reset_odometry(true);
        route.to(18.0, 10.0).cross(tempo::Terrain::named("block"));
        auto definition = ComposerAccess::freeze(route);
        auto made = h().standalone([definition] {
            return ComposerAccess::new_runtime(definition, Policy::Authored);
        });
        made->waits_for_builds_for_testing(true);
        return made;
    }
};

TEST_F(TunableRouteTest, AKpSupplierReachesARunningRoute) {
    reinstall(tuned_robot().with_pid([this] { return kp_; }, [] { return 4.0; }));
    auto route = command();
    route->initialize();
    for (int i = 0; i < 23; ++i) tick(*route);
    kp_ = 9.0;
    const double changed_at = h().t;
    double applied_at = std::nan("");
    for (int i = 0; i < 30 && std::isnan(applied_at); ++i) {
        const double now = h().t;
        tick(*route);
        const auto applied = ComposerAccess::applied_gains(*route->runtime());
        if (applied && applied->translation.kp == 9.0) applied_at = now;
    }
    EXPECT_LE(applied_at - changed_at, 0.2 + 1e-9) << "the new gain took " << applied_at - changed_at;
    route->end(true);
}

TEST_F(TunableRouteTest, AChangedValueReachesTheNextRouteAndTheRunningOneKeepsItsOwn) {
    for_each_tunable([this](const char* name, double value, double next, double, auto build) {
        if (std::string(name).rfind("with_pid", 0) == 0) return;
        double answer = value;
        reinstall(build([&answer] { return answer; }));
        auto running = command();
        running->initialize();
        tick(*running);
        const std::string first = core_blob(*ComposerAccess::built_config(*running->runtime()));
        EXPECT_EQ(first, core_blob(build(value))) << name;

        answer = next;
        for (int i = 0; i < 15; ++i) tick(*running);
        EXPECT_EQ(core_blob(*ComposerAccess::built_config(*running->runtime())), first)
            << name << ": the running route keeps the config it was built with";
        running->end(true);

        auto following = command();
        following->initialize();
        tick(*following);
        EXPECT_EQ(core_blob(*ComposerAccess::built_config(*following->runtime())),
                  core_blob(build(next)))
            << name;
        following->end(true);
    });
}

TEST_F(TunableRouteTest, AWarmedRouteIsBuiltAgainOnceAValueHolds) {
    for_each_tunable([this](const char* name, double value, double next, double, auto build) {
        // PID gains reach a route live, and a cap on a terrain this route does
        // not cross changes nothing it plans.
        const std::string setting(name);
        if (setting.rfind("with_pid", 0) == 0 || setting == "default_cap" || setting == "cap") {
            return;
        }
        double answer = value;
        reinstall(build([&answer] { return answer; }));
        auto route = command();
        warm(*route);
        const tempo::TempoAuto* warmed = route->upcoming_runtime();
        ASSERT_NE(warmed, nullptr) << name;

        answer = next;
        h().t += 0.2;
        route->warmup_selected();
        EXPECT_EQ(route->upcoming_runtime(), warmed) << name << ": rebuilt before the value held";

        ::tempo::testing::capture_stderr();
        warm_over_polls(*route, 3);
        const std::string printed = ::tempo::testing::captured_stderr();
        const tempo::TempoAuto* rebuilt = route->upcoming_runtime();
        ASSERT_NE(rebuilt, nullptr) << name;
        ASSERT_NE(ComposerAccess::built_config(*rebuilt), nullptr) << name;
        EXPECT_EQ(core_blob(*ComposerAccess::built_config(*rebuilt)), core_blob(build(next)))
            << name;
        EXPECT_NE(printed.find("[Tempo] limits changed while disabled; preparing the auto again"),
                  std::string::npos)
            << name << ": " << printed;
        route->drop_warmup();
    });
}

constexpr const char* kTerrainPack = R"toml(
[meta]
name = "TunableTerrain"
year = 2026
version = 1

[field]
lengthM = 20.0
widthM = 20.0
origin = "alwaysBlue"
symmetry = "none"

[[terrain]]
id = "block"
shape = "rectangle"
minM = [8.0, 8.0]
maxM = [10.0, 12.0]
alliance = "neutral"
)toml";

TEST_F(TunableRouteTest, AWarmedRouteIsBuiltAgainForARobotValueItsLegInherits) {
    double robot_drift = 0.4;
    reinstall(tuned_robot().with_replanning(
        tempo::ReplanningConfigs{}.drift([&] { return robot_drift; })));
    auto authored = tempo::Composer::start_at(2.0, 10.0, 0.0);
    authored.origin_alliance(tempo::Alliance::Neutral).reset_odometry(true);
    authored.replanning(tempo::ReplanningConfigs{}.rate(4.0));
    authored.to(18.0, 10.0);
    const auto definition = ComposerAccess::freeze(authored);
    auto route = h().standalone([definition] {
        return ComposerAccess::new_runtime(definition, Policy::Authored);
    });
    route->waits_for_builds_for_testing(true);
    warm(*route);
    const tempo::TempoAuto* warmed = route->upcoming_runtime();
    ASSERT_NE(warmed, nullptr);

    robot_drift = 0.7;
    warm_over_polls(*route, 3);
    const tempo::TempoAuto* rebuilt = route->upcoming_runtime();
    ASSERT_NE(rebuilt, nullptr);
    const auto replan = first_leg_replan(*rebuilt);
    EXPECT_EQ(replan.at("trackingErrorThresholdM").get<double>(), 0.7);
    EXPECT_EQ(replan.at("minIntervalS").get<double>(), 0.25);
    route->drop_warmup();
}

TEST_F(TunableRouteTest, AWarmedRouteOverATerrainIsBuiltAgainForItsCap) {
    tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(kTerrainPack));
    for (const bool by_id : {false, true}) {
        double answer = 2.0;
        tempo::TerrainConfigs terrain;
        if (by_id) {
            terrain.cap("block", [&answer] { return answer; });
        } else {
            terrain.default_cap([&answer] { return answer; });
        }
        reinstall(tuned_robot().with_terrain(terrain));
        auto route = crossing_command();
        warm(*route);
        const tempo::TempoAuto* warmed = route->upcoming_runtime();
        ASSERT_NE(warmed, nullptr);

        answer = 1.2;
        warm_over_polls(*route, 3);
        const tempo::TempoAuto* rebuilt = route->upcoming_runtime();
        ASSERT_NE(rebuilt, nullptr);
        const auto cap = by_id ? ComposerAccess::built_config(*rebuilt)->terrain.cap_for("block")
                               : ComposerAccess::built_config(*rebuilt)->terrain.default_cap();
        ASSERT_TRUE(cap.has_value());
        EXPECT_EQ(*cap, 1.2);
        route->drop_warmup();
    }
}

// each of these moves a value the speed limits do not show: the warm-up has to
// see the drive model, the lag or the cap itself to know it has not settled.
TEST_F(TunableRouteTest, AValueThatKeepsMovingLeavesTheWarmedRouteUntilItSettles) {
    double answer = 0.0;
    const auto settles = [&](std::unique_ptr<RouteCommandCore> route, double first, double step,
                             const char* name) {
        warm(*route);
        const tempo::TempoAuto* warmed = route->upcoming_runtime();
        ASSERT_NE(warmed, nullptr) << name;
        for (int poll = 0; poll < 10; ++poll) {
            answer = first + step * poll;
            h().t += 0.2;
            route->warmup_selected();
            EXPECT_EQ(route->upcoming_runtime(), warmed) << name << " rebuilt at poll " << poll;
        }
        warm_over_polls(*route, 3);
        ASSERT_NE(route->upcoming_runtime(), nullptr) << name;
        EXPECT_NE(route->upcoming_runtime(), warmed) << name << " was not built again";
        route->drop_warmup();
    };

    answer = 1.0;
    reinstall(tuned_robot(tuned_module().cof([&] { return answer; })));
    settles(command(), 0.6, 0.01, "grip");

    answer = 50.0;
    reinstall(tuned_robot(tuned_module().supply_current_limit([&] { return answer; })));
    settles(command(), 30.0, 1.0, "supply current");

    answer = 0.02;
    reinstall(tuned_robot().with_lag([&] { return answer; }));
    settles(command(), 0.03, 0.001, "lag");

    tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(kTerrainPack));
    answer = 2.0;
    reinstall(tuned_robot().with_terrain(tempo::TerrainConfigs{}.cap("block", [&] { return answer; })));
    settles(crossing_command(), 1.0, 0.05, "terrain cap");
}

}  // namespace
