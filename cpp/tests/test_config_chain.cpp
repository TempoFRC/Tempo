// The TempoConfig chain: every call changes the object and returns it, a chain
// on a temporary holds no reference into it, the order of the calls never
// matters, a group is copied when given, and configure keeps its own copy.

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <numeric>
#include <optional>
#include <random>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

#include <nlohmann/json.hpp>

#include "config_refusal.h"
#include "geometry.h"
#include "internal/ComposerAccess.h"
#include "internal/LiveConfig.h"
#include "internal/RouteConfig.h"
#include "setlist_harness.h"
#include "tempo/Tempo.h"
#include "tempo/TempoConfig.h"

namespace {

using tempo::BumperConfigs;
using tempo::Corner;
using tempo::DcMotor;
using tempo::LimitsConfigs;
using tempo::MeasuredConfigs;
using tempo::MecanumConfigs;
using tempo::ModuleConfigs;
using tempo::PidConstants;
using tempo::PlanningConfigs;
using tempo::ReplanMode;
using tempo::ReplanningConfigs;
using tempo::RobotFootprint;
using tempo::Sensitivity;
using tempo::SwerveModules;
using tempo::TankConfigs;
using tempo::TankSideConfigs;
using tempo::TempoConfig;
using tempo::TerrainConfigs;
using tempo::detail::resolve;

const std::vector<std::array<double, 2>> kOffsets{
    {0.279, 0.279}, {0.279, -0.279}, {-0.279, 0.279}, {-0.279, -0.279}};

ModuleConfigs mk4i() {
    return SwerveModules::SDS::MK4i(SwerveModules::SdsMk4iGear::L3, DcMotor::kraken_x60_foc(), 60.0);
}

TempoConfig minimal() {
    return TempoConfig{}.with_module(mk4i()).with_module_offsets(kOffsets).with_mass(54.0);
}

TankSideConfigs tank_side() {
    return TankSideConfigs{}.motor(DcMotor::kraken_x60()).ratio(8.45).motor_count(2)
        .wheel_radius(0.0762).stator_current_limit(60.0);
}

TankConfigs tank() {
    return TankConfigs{}.left(tank_side()).right(tank_side()).top_speed(5.2).track_width(0.6);
}

/// everything the core receives for `config`.
std::string sent(const TempoConfig& config) {
    return tempo::detail::route_config_blob(resolve(config));
}

class ConfigChain : public ::testing::Test {
protected:
    void TearDown() override { tempo::Tempo::reset_for_testing(); }
    static void use_test_pack() {
        tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(setlist_test::kPack));
    }
};

// a setter on a temporary returns the object itself, by value
template <class T, class Call>
constexpr bool returns_value(Call) {
    return std::is_same_v<std::invoke_result_t<Call, T&&>, T>;
}
static_assert(returns_value<TempoConfig>([](TempoConfig&& c) { return std::move(c).with_mass(1.0); }));
static_assert(std::is_same_v<decltype(TempoConfig{}.with_mass(1.0)), TempoConfig>);
static_assert(std::is_same_v<decltype(TempoConfig{}.with_mass(1.0).with_frame(1.0, 1.0)), TempoConfig>);
static_assert(std::is_same_v<decltype(BumperConfigs{}.thickness(0.1).round_corners(0.1)), BumperConfigs>);
static_assert(std::is_same_v<decltype(LimitsConfigs{}.max_velocity(1.0)), LimitsConfigs>);
static_assert(std::is_same_v<decltype(MeasuredConfigs{}.lag(0.1)), MeasuredConfigs>);
template <class Supplier>
concept TakenByWithPid = requires(TempoConfig config, Supplier supplier) {
    config.with_pid(supplier, supplier);
};
template <class Supplier>
concept TakenByWithTunablePid = requires(TempoConfig config, Supplier supplier) {
    config.with_tunable_pid(supplier, supplier);
};
using NumberLambda = decltype([] { return 8.0; });
using GainsLambda = decltype([] { return PidConstants{8, 0, 0}; });
static_assert(TakenByWithPid<NumberLambda> && TakenByWithPid<std::function<double()>>);
static_assert(!TakenByWithPid<GainsLambda> && !TakenByWithPid<std::function<PidConstants()>>);
static_assert(TakenByWithTunablePid<GainsLambda>
              && TakenByWithTunablePid<std::function<PidConstants()>>);
static_assert(!TakenByWithTunablePid<NumberLambda>);

static_assert(std::is_same_v<decltype(ModuleConfigs{}.cof(1.0).ratio(6.0)), ModuleConfigs>);
static_assert(std::is_same_v<decltype(TankSideConfigs{}.ratio(6.0)), TankSideConfigs>);
static_assert(std::is_same_v<decltype(TankConfigs{}.cof(1.0)), TankConfigs>);
static_assert(std::is_same_v<decltype(MecanumConfigs{}.margin(0.1)), MecanumConfigs>);
static_assert(std::is_same_v<decltype(PlanningConfigs{}.preplan_ahead(1)), PlanningConfigs>);
static_assert(std::is_same_v<decltype(ReplanningConfigs{}.rate(5.0)), ReplanningConfigs>);
static_assert(std::is_same_v<decltype(TerrainConfigs{}.cap("a", 1.0)), TerrainConfigs>);

// a setter on a named object returns that object
static_assert(std::is_same_v<decltype(std::declval<TempoConfig&>().with_mass(1.0)), TempoConfig&>);
static_assert(std::is_same_v<decltype(std::declval<BumperConfigs&>().thickness(0.1)), BumperConfigs&>);
static_assert(std::is_same_v<decltype(std::declval<LimitsConfigs&>().max_velocity(1.0)), LimitsConfigs&>);
static_assert(std::is_same_v<decltype(std::declval<MeasuredConfigs&>().lag(0.1)), MeasuredConfigs&>);
static_assert(std::is_same_v<decltype(std::declval<ModuleConfigs&>().cof(1.0)), ModuleConfigs&>);

// the config and its groups are copyable and movable, a loaded pack included
static_assert(std::is_copy_constructible_v<TempoConfig> && std::is_copy_assignable_v<TempoConfig>);
static_assert(std::is_nothrow_move_constructible_v<BumperConfigs>);
static_assert(std::is_copy_constructible_v<ModuleConfigs>);
static_assert(std::is_copy_constructible_v<TankConfigs>);
static_assert(std::is_copy_constructible_v<MecanumConfigs>);
static_assert(std::is_copy_constructible_v<LimitsConfigs>);
static_assert(std::is_copy_constructible_v<MeasuredConfigs>);
static_assert(std::is_copy_constructible_v<PlanningConfigs>);
static_assert(std::is_copy_constructible_v<ReplanningConfigs>);
static_assert(std::is_copy_constructible_v<TerrainConfigs>);

// the measured wheel radius is read from saved files, and set on the module
template <class T>
concept SetsWheelRadius = requires(T& value) { value.wheel_radius(0.05); };
static_assert(!SetsWheelRadius<MeasuredConfigs>);
static_assert(SetsWheelRadius<ModuleConfigs>);

TEST_F(ConfigChain, AChainOnATemporaryKeepsEveryValue) {
    auto config = TempoConfig{}
                      .with_module(mk4i())
                      .with_module_offsets(kOffsets)
                      .with_mass(54)
                      .with_frame(0.66, 0.66)
                      .with_bumpers(BumperConfigs{}.thickness(0.083));
    const auto resolved = resolve(config);
    EXPECT_DOUBLE_EQ(54.0, resolved.robot_mass_kg);
    EXPECT_EQ(kOffsets, resolved.module_offsets_m);
    ASSERT_TRUE(resolved.frame_and_bumpers_m.has_value());
    EXPECT_DOUBLE_EQ(0.083, (*resolved.frame_and_bumpers_m)[2]);
}

TEST_F(ConfigChain, AReferenceBoundToAChainOnATemporaryStaysAlive) {
    const BumperConfigs& bumpers = BumperConfigs{}.thickness(0.1).front_thickness(0.2);
    EXPECT_DOUBLE_EQ(0.2, bumpers.front_m());
    EXPECT_DOUBLE_EQ(0.1, bumpers.back_m());

    auto&& terrain = TerrainConfigs{}.default_cap(2.0).cap("bump", 1.0);
    EXPECT_EQ(std::optional<double>(1.0), terrain.cap_for("bump"));

    const TempoConfig& config = minimal().with_frame(0.6, 0.7).with_lag(0.02);
    EXPECT_DOUBLE_EQ(0.02, resolve(config).follower_latency_s);

    const MeasuredConfigs& measured = MeasuredConfigs{}.acceleration_at(1.0, 5.0).acceleration_at(2.0, 4.0);
    EXPECT_EQ(2u, measured.acceleration().size());

    auto limits = LimitsConfigs{}.max_velocity(3.0).max_acceleration(4.0).max_centripetal(5.0);
    const auto constraints =
        resolve(minimal().with_frame(0.6, 0.7).with_limits(limits)).constraints;
    EXPECT_DOUBLE_EQ(3.0, constraints.max_velocity_mps);
}

TEST_F(ConfigChain, ANamedGroupGivenToAChainStaysUsable) {
    auto bumpers = BumperConfigs{}.thickness(0.09);
    auto first = minimal().with_frame(0.6, 0.6).with_bumpers(bumpers);
    auto second = minimal().with_frame(0.6, 0.6).with_bumpers(bumpers);
    EXPECT_EQ(sent(first), sent(second));
    EXPECT_DOUBLE_EQ(0.09, bumpers.front_m());
}

TEST_F(ConfigChain, ACallOnItsOwnLineChangesTheConfig) {
    TempoConfig config;
    config.with_module(mk4i());
    config.with_module_offsets(kOffsets);
    config.with_mass(54.0);
    config.with_frame(0.66, 0.66);
    BumperConfigs bumpers;
    bumpers.thickness(0.083);
    config.with_bumpers(bumpers);
    EXPECT_EQ(sent(minimal().with_frame(0.66, 0.66).with_bumpers(BumperConfigs{}.thickness(0.083))),
              sent(config));
}

TEST_F(ConfigChain, EachCallReturnsTheObjectItChanged) {
    TempoConfig config;
    EXPECT_EQ(&config, &config.with_mass(54.0));
    EXPECT_EQ(&config, &config.with_frame(0.6, 0.6));
    EXPECT_EQ(&config, &config.with_lag(0.02));
    EXPECT_EQ(&config, &config.with_pid(1.0, 2.0));
    EXPECT_EQ(&config, &config.with_tolerance(0.1, 0.1));
    EXPECT_EQ(&config, &config.with_obstacle_margin(0.1));
    EXPECT_EQ(&config, &config.with_module(mk4i()));
    EXPECT_EQ(&config, &config.with_module_offsets(kOffsets));
    EXPECT_EQ(&config, &config.with_bumpers(BumperConfigs{}));
    EXPECT_EQ(&config, &config.with_limits(LimitsConfigs{}));
    EXPECT_EQ(&config, &config.with_measured(MeasuredConfigs{}));
    EXPECT_EQ(&config, &config.with_planning(PlanningConfigs{}));
    EXPECT_EQ(&config, &config.with_replanning(ReplanningConfigs{}));
    EXPECT_EQ(&config, &config.with_terrain(TerrainConfigs{}));
    EXPECT_EQ(&config, &config.with_game_pack(tempo::GamePacks::kRebuilt2026));
}

TEST_F(ConfigChain, TheOrderOfTheCallsNeverMatters) {
    using Step = std::function<void(TempoConfig&)>;
    std::vector<Step> steps{
        [](TempoConfig& c) { c.with_module(SwerveModules::SDS::MK5n(SwerveModules::SdsMk5Gear::R2,
                                                                    DcMotor::kraken_x60_foc(), 80.0, 60.0)
                                               .wheel_radius(0.0495).cof(1.45).top_speed(4.62)); },
        [](TempoConfig& c) { c.with_module_offsets(kOffsets); },
        [](TempoConfig& c) { c.with_mass(56.7); },
        [](TempoConfig& c) { c.with_frame(0.711, 0.711); },
        [](TempoConfig& c) { c.with_bumpers(BumperConfigs{}.thickness(0.083).front_thickness(0.089).round_corners(0.025)); },
        [](TempoConfig& c) { c.with_limits(LimitsConfigs{}.max_velocity(4.5).max_acceleration(8.5).max_centripetal(7.0)); },
        [](TempoConfig& c) { c.with_measured(MeasuredConfigs{}.max_velocity(4.6).max_deceleration(10.0).lag(0.04)); },
        [](TempoConfig& c) { c.with_pid(PidConstants{9.0, 0.0, 0.1}, PidConstants{7.0, 0.0, 0.05}); },
        [](TempoConfig& c) { c.with_tolerance(0.03, 0.035); },
        [](TempoConfig& c) { c.with_obstacle_margin(0.06); },
        [](TempoConfig& c) { c.with_replanning(ReplanningConfigs{}.drift(0.25).rate(20.0).blend(0.2)); },
        [](TempoConfig& c) { c.with_terrain(TerrainConfigs{}.default_cap(2.5).cap("bumpLeft", 2.0)); },
        [](TempoConfig& c) { c.with_planning(PlanningConfigs{}.preplan_ahead(3)); },
    };
    std::vector<std::size_t> order(steps.size());
    std::iota(order.begin(), order.end(), 0);
    TempoConfig written;
    for (const std::size_t index : order) steps[index](written);
    const std::string expected = sent(written);
    std::mt19937 shuffle(0x7e7651c);
    for (int round = 0; round < 40; ++round) {
        std::shuffle(order.begin(), order.end(), shuffle);
        TempoConfig config;
        for (const std::size_t index : order) steps[index](config);
        EXPECT_EQ(expected, sent(config)) << "round " << round;
    }
}

TEST_F(ConfigChain, AModulesSettingsDoNotDependOnTheirOrder) {
    const auto expected = ModuleConfigs{}.wheel_radius(0.05).motor(DcMotor::neo()).ratio(6.75)
                              .stator_current_limit(50.0).supply_current_limit(30.0)
                              .motor_count(2).cof(1.2);
    const auto reversed = ModuleConfigs{}.cof(1.2).motor_count(2).supply_current_limit(30.0)
                              .stator_current_limit(50.0).ratio(6.75).motor(DcMotor::neo())
                              .wheel_radius(0.05);
    EXPECT_DOUBLE_EQ(expected.max_drive_speed_mps(), reversed.max_drive_speed_mps());
    EXPECT_EQ(sent(minimal().with_module(expected).with_frame(0.6, 0.6)),
              sent(minimal().with_module(reversed).with_frame(0.6, 0.6)));
}

TEST_F(ConfigChain, TheSameSetterTwiceKeepsTheLastValue) {
    const auto once = minimal().with_mass(50.0).with_frame(0.6, 0.7).with_lag(0.02)
                          .with_tolerance(0.04, 0.05).with_obstacle_margin(0.2).with_pid(3.0, 4.0);
    const auto twice = minimal().with_mass(99.0).with_mass(50.0).with_frame(1.0, 1.0)
                           .with_frame(0.6, 0.7).with_lag(0.09).with_lag(0.02)
                           .with_tolerance(0.2, 0.2).with_tolerance(0.04, 0.05)
                           .with_obstacle_margin(0.5).with_obstacle_margin(0.2)
                           .with_pid(9.0, 9.0).with_pid(3.0, 4.0);
    EXPECT_EQ(sent(once), sent(twice));
    EXPECT_EQ(sent(minimal().with_frame(0.6, 0.6).with_module(mk4i().cof(1.3))),
              sent(minimal().with_frame(0.6, 0.6).with_module(mk4i().cof(2.0).cof(1.3))));
}

TEST_F(ConfigChain, CurvePointsAndTerrainCapsAddUp) {
    const auto measured = MeasuredConfigs{}.acceleration_at(1.0, 8.0).acceleration_at(2.0, 6.0)
                              .turning_at(0.5, 9.0, 30.0).turning_at(1.5, 6.0, 20.0);
    EXPECT_EQ(2u, measured.acceleration().size());
    EXPECT_EQ(2u, measured.turning().size());
    const auto terrain = TerrainConfigs{}.cap("a", 1.0).cap("b", 2.0).cap("a", 3.0);
    EXPECT_EQ(std::optional<double>(3.0), terrain.cap_for("a"));
    EXPECT_EQ(std::optional<double>(2.0), terrain.cap_for("b"));
}

TEST_F(ConfigChain, ALaterDriftReplacesAnEarlierOne) {
    const auto sensitive = ReplanningConfigs{}.drift(0.4).drift(Sensitivity::High);
    const auto exact = ReplanningConfigs{}.drift(Sensitivity::High).drift(0.4);
    tempo::ReplanSettings robot;
    robot.tracking_error_threshold_m = 0.5;
    EXPECT_DOUBLE_EQ(0.25, sensitive.resolve_against(robot).tracking_error_threshold_m);
    EXPECT_DOUBLE_EQ(0.4, exact.resolve_against(robot).tracking_error_threshold_m);
}

TEST_F(ConfigChain, AStatedDriftIsExactEvenAtTheDefaultValue) {
    // a robot whose derived threshold, 0.4 x its radius, is not the 0.25 m default
    const auto robot = minimal().with_footprint(RobotFootprint::circle(0.9));
    const double derived = resolve(robot).replan.tracking_error_threshold_m;
    ASSERT_NEAR(0.36, derived, 1e-12);
    EXPECT_DOUBLE_EQ(derived, resolve(TempoConfig(robot).with_replanning(ReplanningConfigs{}))
                                  .replan.tracking_error_threshold_m);
    EXPECT_DOUBLE_EQ(0.25, resolve(TempoConfig(robot).with_replanning(ReplanningConfigs{}.drift(0.25)))
                               .replan.tracking_error_threshold_m);
    EXPECT_DOUBLE_EQ(derived * 0.5,
                     resolve(TempoConfig(robot).with_replanning(
                                 ReplanningConfigs{}.drift(0.25).drift(Sensitivity::High)))
                         .replan.tracking_error_threshold_m);

    use_test_pack();
    tempo::Tempo::configure(robot);
    auto route = tempo::Composer::start_at(Pose2d{2, 10, 0});
    route.to(8, 10).to(16, 10).replanning(ReplanningConfigs{}.drift(0.25));
    const auto runtime = tempo::detail::ComposerAccess::new_runtime(std::move(route));
    const auto text = tempo::TempoAutoTestAccess::route_json(*runtime);
    ASSERT_TRUE(text.has_value());
    const auto serialized = nlohmann::json::parse(*text);
    EXPECT_DOUBLE_EQ(derived,
                     serialized["config"]["replan"]["trackingErrorThresholdM"].get<double>());
    EXPECT_FALSE(serialized["segments"][0].contains("replan")) << "the first leg takes the robot's";
    EXPECT_DOUBLE_EQ(0.25, serialized["segments"][1]["replan"]["trackingErrorThresholdM"].get<double>());
}

TEST_F(ConfigChain, ModeAndOpeningFirstReadBack) {
    const auto replanning = ReplanningConfigs{}.mode(ReplanMode::NewPath).opening_first(true);
    EXPECT_EQ(ReplanMode::NewPath, replanning.mode());
    EXPECT_TRUE(replanning.opening_first());
    EXPECT_EQ(ReplanMode::RejoinPath, ReplanningConfigs{}.mode());
    EXPECT_FALSE(ReplanningConfigs{}.opening_first());
}

TEST_F(ConfigChain, EachGroupsDefaultsMatchAConfigThatLeavesItOut) {
    const auto base = minimal().with_frame(0.66, 0.66);
    EXPECT_EQ(sent(base), sent(TempoConfig(base).with_replanning(ReplanningConfigs{})));
    EXPECT_EQ(sent(base), sent(TempoConfig(base).with_planning(PlanningConfigs{})));
    EXPECT_EQ(sent(base), sent(TempoConfig(base).with_terrain(TerrainConfigs{})));
    EXPECT_EQ(sent(base), sent(TempoConfig(base).with_measured(MeasuredConfigs{})));
    EXPECT_EQ(sent(base), sent(TempoConfig(base).with_limits(LimitsConfigs{})));
    EXPECT_EQ(sent(base), sent(TempoConfig(base).with_bumpers(BumperConfigs{})));
    const auto planning = resolve(TempoConfig(base).with_planning(PlanningConfigs{}));
    EXPECT_FALSE(planning.background_planning.has_value());
    EXPECT_TRUE(planning.warm_while_disabled);
    EXPECT_EQ(2, planning.preplan_ahead);
}

TEST_F(ConfigChain, GivingAGroupCopiesIt) {
    const auto base = minimal().with_frame(0.66, 0.66);

    auto module = mk4i();
    auto with_module = TempoConfig(base).with_module(module);
    const std::string module_before = sent(with_module);
    module.cof(1.9);
    EXPECT_EQ(module_before, sent(with_module));

    auto limits = LimitsConfigs{}.max_velocity(3.0);
    auto with_limits = TempoConfig(base).with_limits(limits);
    const std::string limits_before = sent(with_limits);
    limits.max_velocity(1.0);
    EXPECT_EQ(limits_before, sent(with_limits));

    auto measured = MeasuredConfigs{}.max_velocity(4.0);
    auto with_measured = TempoConfig(base).with_measured(measured);
    const std::string measured_before = sent(with_measured);
    measured.max_velocity(2.0).acceleration_at(1.0, 3.0);
    EXPECT_EQ(measured_before, sent(with_measured));

    auto terrain = TerrainConfigs{}.default_cap(2.0);
    auto with_terrain = TempoConfig(base).with_terrain(terrain);
    const std::string terrain_before = sent(with_terrain);
    terrain.cap("bump", 1.0);
    EXPECT_EQ(terrain_before, sent(with_terrain));

    auto replanning = ReplanningConfigs{}.drift(0.4);
    auto with_replanning = TempoConfig(base).with_replanning(replanning);
    const std::string replanning_before = sent(with_replanning);
    replanning.drift(0.9);
    EXPECT_EQ(replanning_before, sent(with_replanning));

    auto planning = PlanningConfigs{}.preplan_ahead(4);
    auto with_planning = TempoConfig(base).with_planning(planning);
    planning.preplan_ahead(1);
    EXPECT_EQ(4, resolve(with_planning).preplan_ahead);

    auto mecanum = MecanumConfigs{}.strafe_efficiency(0.7);
    auto with_mecanum = TempoConfig{}.with_mecanum(mecanum).with_frame(0.6, 0.6)
                            .with_limits(LimitsConfigs::of(tempo::TrajectoryConstraints{}));
    const std::string mecanum_before = sent(with_mecanum);
    mecanum.strafe_efficiency(0.5);
    EXPECT_EQ(mecanum_before, sent(with_mecanum));

    auto side = tank_side();
    auto drive = TankConfigs{}.left(side).right(side).top_speed(5.2).track_width(0.6);
    side.wheel_radius(0.05);
    auto with_tank = TempoConfig{}.with_tank(drive).with_mass(50.0).with_frame(0.7, 0.8);
    const std::string tank_before = sent(with_tank);
    drive.track_width(0.9);
    EXPECT_EQ(tank_before, sent(with_tank));
    EXPECT_DOUBLE_EQ(0.0762, resolve(with_tank).differential_config->left().wheel_radius_m);
}

TEST_F(ConfigChain, ACopyOfAConfigIsItsOwn) {
    const auto original = minimal().with_frame(0.66, 0.66);
    const std::string before = sent(original);
    auto copy = original;
    copy.with_mass(99.0).with_lag(0.03);
    EXPECT_EQ(before, sent(original));
    EXPECT_NE(before, sent(copy));
}

TEST_F(ConfigChain, ConfigureKeepsItsOwnCopy) {
    use_test_pack();
    auto config = minimal().with_frame(0.66, 0.66);
    tempo::Tempo::configure(config);
    const double radius = tempo::Tempo::config().robot_radius_m;
    const double mass = tempo::Tempo::config().robot_mass_kg;
    config.with_mass(99.0).with_frame(1.0, 1.0);
    EXPECT_DOUBLE_EQ(radius, tempo::Tempo::config().robot_radius_m);
    EXPECT_DOUBLE_EQ(mass, tempo::Tempo::config().robot_mass_kg);
    tempo::Tempo::configure(config);
    EXPECT_DOUBLE_EQ(99.0, tempo::Tempo::config().robot_mass_kg);
}

TEST_F(ConfigChain, AConstantConfigWorksTwice) {
    use_test_pack();
    static const TempoConfig kConstant = TempoConfig{}
        .with_module(mk4i())
        .with_module_offsets(kOffsets)
        .with_mass(54)
        .with_frame(0.66, 0.66)
        .with_bumpers(BumperConfigs{}.thickness(0.083));
    tempo::Tempo::configure(kConstant);
    const std::string first = tempo::detail::route_config_blob(tempo::Tempo::config());
    tempo::Tempo::configure(kConstant);
    EXPECT_EQ(first, tempo::detail::route_config_blob(tempo::Tempo::config()));
    tempo::Tempo::reset_for_testing();
    use_test_pack();
    tempo::Tempo::configure(kConstant);
    EXPECT_EQ(first, tempo::detail::route_config_blob(tempo::Tempo::config()));
}

TEST_F(ConfigChain, AConstantConfigWithALoadedPackWorksTwiceAndCopiesShareThePack) {
    static const TempoConfig kConstant =
        minimal().with_frame(0.66, 0.66).with_game_pack(tempo::GamePack::from_toml(setlist_test::kPack));
    const TempoConfig copy = kConstant;
    tempo::Tempo::configure(kConstant);
    const tempo::GamePack* const active = &tempo::Tempo::pack();
    EXPECT_DOUBLE_EQ(20.0, active->field_length_m());
    tempo::Tempo::configure(copy);
    EXPECT_EQ(active, &tempo::Tempo::pack());
    tempo::Tempo::reset_for_testing();
    tempo::Tempo::configure(kConstant);
    EXPECT_EQ(active, &tempo::Tempo::pack()) << "the constant still owns the pack";
    EXPECT_DOUBLE_EQ(20.0, tempo::Tempo::pack().field_length_m());
}

TEST_F(ConfigChain, ALoadedPackMovesInAndAMovedFromPackIsRefused) {
    auto pack = tempo::GamePack::from_toml(setlist_test::kPack);
    auto config = minimal().with_frame(0.66, 0.66);
    config.with_game_pack(std::move(pack));
    EXPECT_NE(resolve(config).selected_game_pack, nullptr);
    try {
        config.with_game_pack(std::move(pack));
        ADD_FAILURE() << "a moved-from pack was taken";
    } catch (const std::invalid_argument& error) {
        EXPECT_EQ(tempo_test::config_refusal("emptyPack"), error.what());
    }
    EXPECT_NE(resolve(config).selected_game_pack, nullptr) << "the refused call changed nothing";
}

TEST_F(ConfigChain, ARefusedConfigureLeavesTheActiveConfig) {
    use_test_pack();
    tempo::Tempo::configure(minimal().with_frame(0.66, 0.66));
    const std::string active = tempo::detail::route_config_blob(tempo::Tempo::config());
    EXPECT_THROW(tempo::Tempo::configure(TempoConfig{}), std::invalid_argument);
    EXPECT_THROW(tempo::Tempo::configure(TempoConfig{}.with_mecanum(MecanumConfigs{})), std::logic_error);
    EXPECT_THROW(tempo::Tempo::configure(minimal().with_tank(tank())), std::invalid_argument);
    EXPECT_EQ(active, tempo::detail::route_config_blob(tempo::Tempo::config()));
}

TEST_F(ConfigChain, TheInstalledConfigTakesNoFurtherSettings) {
    use_test_pack();
    tempo::Tempo::configure(minimal().with_frame(0.66, 0.66));
    TempoConfig read_back = tempo::Tempo::config();
    EXPECT_NO_THROW(tempo::Tempo::configure(read_back));
    read_back.with_mass(99.0);
    EXPECT_THROW(tempo::Tempo::configure(read_back), std::logic_error);
    EXPECT_DOUBLE_EQ(54.0, tempo::Tempo::config().robot_mass_kg);
}

TEST_F(ConfigChain, NothingIsResolvedUntilTheConfigIsRead) {
    TempoConfig config;
    config.with_mass(54.0);
    config.with_limits(LimitsConfigs{}.max_velocity(3.0));
    EXPECT_THROW((void)resolve(config), std::invalid_argument) << "no drivetrain yet";
    config.with_module(mk4i());
    EXPECT_THROW((void)resolve(config), std::logic_error) << "no outline yet";
    config.with_frame(0.66, 0.66);
    EXPECT_THROW((void)resolve(config), std::logic_error) << "no drive model to accelerate from";
    config.with_module_offsets({{0.3, 0.3}, {0.3, -0.3}, {-0.3, 0.3}, {-0.3, -0.3}});
    EXPECT_NO_THROW((void)resolve(config));
}

TEST_F(ConfigChain, ABadSingleValueThrowsOnItsOwnCallAndChangesNothing) {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    auto config = minimal().with_frame(0.66, 0.66);
    const std::string before = sent(config);
    EXPECT_THROW(config.with_mass(0.0), std::invalid_argument);
    EXPECT_THROW(config.with_mass(-1.0), std::invalid_argument);
    EXPECT_THROW(config.with_mass(nan), std::invalid_argument);
    EXPECT_THROW(config.with_frame(0.0, 0.5), std::invalid_argument);
    EXPECT_THROW(config.with_lag(-1.0), std::invalid_argument);
    EXPECT_THROW(config.with_tolerance(0.0, 0.1), std::invalid_argument);
    EXPECT_THROW(config.with_obstacle_margin(-1.0), std::invalid_argument);
    EXPECT_THROW(config.with_pid(nan, 1.0), std::invalid_argument);
    EXPECT_THROW(config.with_module_offsets(std::vector<std::array<double, 2>>{}), std::invalid_argument);
    EXPECT_EQ(before, sent(config));

    LimitsConfigs limits;
    EXPECT_THROW(limits.max_velocity(0.0), std::invalid_argument);
    ReplanningConfigs replanning;
    EXPECT_THROW(replanning.drift(0.0), std::invalid_argument);
    EXPECT_THROW(replanning.rate(0.0), std::invalid_argument);
    EXPECT_THROW(replanning.blend(-1.0), std::invalid_argument);
    PlanningConfigs planning;
    EXPECT_THROW(planning.preplan_ahead(-1), std::invalid_argument);
}

TEST_F(ConfigChain, EveryPresetTakesTheSupplyLimitAsItsFourthArgument) {
    using M = SwerveModules;
    const auto motor = DcMotor::kraken_x60_foc();
#define EXPECT_FOURTH_ARGUMENT(call, gear)                                                \
    {                                                                                     \
        const auto fourth = call(gear, motor, 80.0, 60.0);                                \
        const auto setter = call(gear, motor, 80.0).supply_current_limit(60.0);           \
        EXPECT_EQ(fourth.supply_current_limit_a(), std::optional<double>(60.0));          \
        EXPECT_EQ(sent(minimal().with_module(fourth).with_frame(0.6, 0.6)),               \
                  sent(minimal().with_module(setter).with_frame(0.6, 0.6)));              \
        EXPECT_FALSE(call(gear, motor, 80).supply_current_limit_a().has_value());         \
    }
    EXPECT_FOURTH_ARGUMENT(M::SDS::MK4, M::SdsMk4Gear::L2)
    EXPECT_FOURTH_ARGUMENT(M::SDS::MK4i, M::SdsMk4iGear::L2)
    EXPECT_FOURTH_ARGUMENT(M::SDS::MK4c, M::SdsMk4cGear::L2_Plus)
    EXPECT_FOURTH_ARGUMENT(M::SDS::MK4n, M::SdsMk4nGear::L2_Plus)
    EXPECT_FOURTH_ARGUMENT(M::SDS::MK5i, M::SdsMk5Gear::R2)
    EXPECT_FOURTH_ARGUMENT(M::SDS::MK5n, M::SdsMk5Gear::R2)
    EXPECT_FOURTH_ARGUMENT(M::WCP::SwerveX, M::WcpSwerveXGear::X2_11T)
    EXPECT_FOURTH_ARGUMENT(M::WCP::SwerveXFlipped, M::WcpSwerveXFlippedGear::X2_11T)
    EXPECT_FOURTH_ARGUMENT(M::WCP::SwerveXFlippedBelt, M::WcpSwerveXFlippedBeltGear::Ratio_6_55)
    EXPECT_FOURTH_ARGUMENT(M::WCP::SwerveX2, M::WcpSwerveX2Gear::X2_11T)
    EXPECT_FOURTH_ARGUMENT(M::WCP::SwerveX2s, M::WcpSwerveX2sGear::X1_16T)
    EXPECT_FOURTH_ARGUMENT(M::WCP::SwerveXs, M::WcpSwerveXsGear::X1_13T)
    EXPECT_FOURTH_ARGUMENT(M::REV::MaxSwerve, M::RevMaxSwerveGear::Mid)
    EXPECT_FOURTH_ARGUMENT(M::TTB::ThriftySwerve, M::ThriftySwerveGear::T13_18)
#undef EXPECT_FOURTH_ARGUMENT
}

TEST_F(ConfigChain, ModuleOffsetsTakeEachForm) {
    const std::string expected = sent(minimal().with_frame(0.6, 0.6));
    const auto with = [](auto&& apply) {
        TempoConfig config = TempoConfig{}.with_module(mk4i()).with_mass(54.0).with_frame(0.6, 0.6);
        apply(config);
        return sent(config);
    };
    EXPECT_EQ(expected, with([](TempoConfig& c) {
        c.with_module_offsets({{0.279, 0.279}, {0.279, -0.279}, {-0.279, 0.279}, {-0.279, -0.279}});
    }));
    EXPECT_EQ(expected, with([](TempoConfig& c) {
        c.with_module_offsets({0.279, 0.279}, {0.279, -0.279}, {-0.279, 0.279}, {-0.279, -0.279});
    }));
    const Translation2d fl{0.279, 0.279}, fr{0.279, -0.279}, bl{-0.279, 0.279}, br{-0.279, -0.279};
    EXPECT_EQ(expected, with([&](TempoConfig& c) { c.with_module_offsets(fl, fr, bl, br); }));
    EXPECT_EQ(expected, with([&](TempoConfig& c) {
        c.with_module_offsets(std::array<Translation2d, 4>{fl, fr, bl, br});
    }));
    EXPECT_EQ(expected, with([&](TempoConfig& c) {
        c.with_module_offsets(std::vector<Translation2d>{fl, fr, bl, br});
    }));
    EXPECT_EQ(expected, with([](TempoConfig& c) { c.with_module_offsets(kOffsets); }));
}

TEST_F(ConfigChain, MecanumWheelOffsetsTakeEachForm) {
    const std::vector<std::array<double, 2>> wheels{{0.3, 0.3}, {0.3, -0.3}, {-0.3, 0.3}, {-0.3, -0.3}};
    const Translation2d fl{0.3, 0.3}, fr{0.3, -0.3}, bl{-0.3, 0.3}, br{-0.3, -0.3};
    const auto read = [](const MecanumConfigs& mecanum) {
        return *resolve(TempoConfig{}.with_mecanum(mecanum).with_frame(0.7, 0.7)
                            .with_limits(LimitsConfigs::of(tempo::TrajectoryConstraints{})))
                    .mecanum->wheel_offsets_m;
    };
    EXPECT_EQ(wheels, read(MecanumConfigs{}.wheel_offsets(wheels)));
    EXPECT_EQ(wheels, read(MecanumConfigs{}.wheel_offsets({{0.3, 0.3}, {0.3, -0.3}, {-0.3, 0.3}, {-0.3, -0.3}})));
    EXPECT_EQ(wheels, read(MecanumConfigs{}.wheel_offsets({0.3, 0.3}, {0.3, -0.3}, {-0.3, 0.3}, {-0.3, -0.3})));
    EXPECT_EQ(wheels, read(MecanumConfigs{}.wheel_offsets(fl, fr, bl, br)));
    EXPECT_EQ(wheels, read(MecanumConfigs{}.wheel_offsets(std::array<Translation2d, 4>{fl, fr, bl, br})));
    EXPECT_EQ(wheels, read(MecanumConfigs{}.wheel_offsets(std::vector<Translation2d>{fl, fr, bl, br})));
    MecanumConfigs named;
    EXPECT_EQ(&named, &named.wheel_offsets(fl, fr, bl, br));
    EXPECT_EQ(wheels, read(named));
    EXPECT_EQ(&named, &named.wheel_offsets(std::array<Translation2d, 4>{fl, fr, bl, br}));
    EXPECT_EQ(wheels, read(named));
    EXPECT_THROW(named.wheel_offsets(std::vector<Translation2d>{fl, fr, bl}), std::invalid_argument);
    const Translation2d invalid{std::numeric_limits<double>::quiet_NaN(), 0.3};
    EXPECT_THROW(named.wheel_offsets(invalid, fr, bl, br), std::invalid_argument);
    EXPECT_EQ(wheels, read(named));
}

// a plain number picks the number overload, and a lambda or std::function the
// supplier overload, with no cast.
TEST_F(ConfigChain, NumbersAndSuppliersEachPickTheirOverload) {
    const auto base = minimal().with_frame(0.66, 0.66);
    const auto live = [&base](auto&& apply) {
        TempoConfig config = base;
        apply(config);
        return resolve(config).live != nullptr;
    };
    EXPECT_FALSE(live([](TempoConfig& c) { c.with_obstacle_margin(0); }));
    EXPECT_FALSE(live([](TempoConfig& c) { c.with_obstacle_margin(0.1); }));
    EXPECT_FALSE(live([](TempoConfig& c) { c.with_tolerance(1, 1); }));
    EXPECT_FALSE(live([](TempoConfig& c) { c.with_tolerance(0.1, 0.2); }));
    EXPECT_FALSE(live([](TempoConfig& c) { c.with_pid(8, 6); }));
    EXPECT_FALSE(live([](TempoConfig& c) { c.with_pid(PidConstants{8, 0, 0}, PidConstants{6, 0, 0}); }));
    EXPECT_FALSE(live([](TempoConfig& c) { c.with_pid({8, 0, 0.1}, {6, 0, 0.05}); }));
    EXPECT_FALSE(live([](TempoConfig& c) { c.with_limits(LimitsConfigs{}.max_velocity(3)); }));

    EXPECT_TRUE(live([](TempoConfig& c) { c.with_obstacle_margin([] { return 0.1; }); }));
    EXPECT_TRUE(live([](TempoConfig& c) { c.with_tolerance([] { return 0.1; }, [] { return 0.2; }); }));
    EXPECT_TRUE(live([](TempoConfig& c) { c.with_pid([] { return 8.0; }, [] { return 6.0; }); }));
    EXPECT_TRUE(live([](TempoConfig& c) {
        c.with_tunable_pid([] { return PidConstants{8, 0, 0}; },
                           [] { return PidConstants{6, 0, 0}; });
    }));
    const std::function<double()> number = [] { return 0.1; };
    const std::function<PidConstants()> gains = [] { return PidConstants{8, 0, 0}; };
    EXPECT_TRUE(live([&](TempoConfig& c) { c.with_obstacle_margin(number); }));
    EXPECT_TRUE(live([&](TempoConfig& c) { c.with_tolerance(number, number); }));
    EXPECT_TRUE(live([&](TempoConfig& c) { c.with_pid(number, number); }));
    EXPECT_TRUE(live([&](TempoConfig& c) { c.with_tunable_pid(gains, gains); }));
    EXPECT_TRUE(live([&](TempoConfig& c) { c.with_limits(LimitsConfigs{}.max_velocity(number)); }));
    EXPECT_TRUE(live([&](TempoConfig& c) { c.with_limits(LimitsConfigs{}.max_acceleration(number)); }));
    EXPECT_TRUE(live([&](TempoConfig& c) { c.with_limits(LimitsConfigs{}.max_centripetal(number)); }));
    EXPECT_TRUE(live([&](TempoConfig& c) { c.with_limits(LimitsConfigs{}.max_angular_velocity(number)); }));
    EXPECT_TRUE(live([&](TempoConfig& c) { c.with_limits(LimitsConfigs{}.max_angular_acceleration(number)); }));
    double stored = 2.0;
    EXPECT_TRUE(live([&](TempoConfig& c) { c.with_limits(LimitsConfigs{}.max_velocity([&] { return stored; })); }));
}

TEST_F(ConfigChain, AnEmptySupplierIsRefusedOnItsOwnCall) {
    const std::function<double()> empty;
    const std::function<PidConstants()> no_gains;
    TempoConfig config;
    EXPECT_THROW(config.with_obstacle_margin(empty), std::invalid_argument);
    EXPECT_THROW(config.with_tolerance(empty, empty), std::invalid_argument);
    EXPECT_THROW(config.with_pid(empty, empty), std::invalid_argument);
    EXPECT_THROW(config.with_tunable_pid(no_gains, no_gains), std::invalid_argument);
    LimitsConfigs limits;
    EXPECT_THROW(limits.max_velocity(empty), std::invalid_argument);
    EXPECT_THROW(limits.max_acceleration(empty), std::invalid_argument);
    EXPECT_THROW(limits.max_centripetal(empty), std::invalid_argument);
    EXPECT_THROW(limits.max_angular_velocity(empty), std::invalid_argument);
    EXPECT_THROW(limits.max_angular_acceleration(empty), std::invalid_argument);
}

TEST_F(ConfigChain, ANumberGivenAfterASupplierEndsTheLiveValue) {
    const auto base = minimal().with_frame(0.66, 0.66);
    EXPECT_EQ(nullptr, resolve(TempoConfig(base).with_obstacle_margin([] { return 0.1; })
                                   .with_obstacle_margin(0.2)).live);
    EXPECT_EQ(nullptr, resolve(TempoConfig(base).with_pid([] { return 8.0; }, [] { return 6.0; })
                                   .with_pid(8.0, 6.0)).live);
    EXPECT_EQ(nullptr, resolve(TempoConfig(base).with_limits(
                                   LimitsConfigs{}.max_velocity([] { return 3.0; }).max_velocity(2.0))).live);
}

// with no module offsets a swerve drive has no drive model to take limits from.
class SwerveWithoutOffsets : public ::testing::Test {
protected:
    void TearDown() override { tempo::Tempo::reset_for_testing(); }

    static TempoConfig robot() {
        return TempoConfig{}
            .with_module(tempo::SwerveModules::SDS::MK4i(tempo::SwerveModules::SdsMk4iGear::L3,
                                                         DcMotor::kraken_x60_foc(), 60.0))
            .with_mass(54.0)
            .with_frame(0.66, 0.66);
    }

    static std::string refusal(const TempoConfig& config) {
        try {
            (void)tempo::detail::resolve(config);
        } catch (const std::logic_error& refused) {
            return refused.what();
        }
        return "accepted";
    }
};

TEST_F(SwerveWithoutOffsets, NoLinearLimitIsTheSharedRefusal) {
    const std::string no_limits = tempo_test::config_refusal("noLimits");
    EXPECT_EQ(refusal(robot()), no_limits);
    EXPECT_EQ(refusal(robot().with_limits(LimitsConfigs{}.max_angular_velocity(6.0))), no_limits);
    EXPECT_EQ(refusal(robot().with_limits(LimitsConfigs{}.max_angular_acceleration(20.0))),
              no_limits);
    EXPECT_EQ(refusal(robot().with_measured(
                  MeasuredConfigs{}.max_velocity(4.0).max_acceleration(6.0))),
              no_limits);
    EXPECT_THROW(tempo::Tempo::configure(robot()), std::logic_error);
    EXPECT_FALSE(tempo::Tempo::is_ready()) << "a refused config installs nothing";
}

TEST_F(SwerveWithoutOffsets, PartialLimitsNameWhatIsMissing) {
    const std::string needs_acceleration =
        "LimitsConfigs needs .max_acceleration(...) beside .max_velocity(...), "
        "or a drivetrain to take the acceleration from";
    const std::string needs_velocity =
        "LimitsConfigs needs .max_velocity(...) beside .max_acceleration(...), "
        "or a drivetrain to take the velocity from";
    EXPECT_EQ(refusal(robot().with_limits(LimitsConfigs{}.max_velocity(3.0))), needs_acceleration);
    EXPECT_EQ(refusal(robot().with_limits(LimitsConfigs{}.max_acceleration(5.0))), needs_velocity);
    EXPECT_EQ(refusal(robot().with_limits(LimitsConfigs{}.max_centripetal(5.0))), needs_velocity);
}

TEST_F(SwerveWithoutOffsets, CompleteLimitsStandWithNoDriveModel) {
    for (const auto& limits : {LimitsConfigs{}.max_velocity(3.0).max_acceleration(5.0),
                               LimitsConfigs{}
                                   .max_velocity([] { return 3.0; })
                                   .max_acceleration([] { return 5.0; })}) {
        const auto resolved = tempo::detail::resolve(robot().with_limits(limits));
        EXPECT_EQ(resolved.constraints.max_velocity_mps, 3.0);
        EXPECT_EQ(resolved.constraints.max_acceleration_mps2, 5.0);
        EXPECT_EQ(resolved.constraints.max_centripetal_mps2, 5.0);
        EXPECT_FALSE(resolved.module_config.has_value());
        EXPECT_EQ(resolved.robot_mass_kg, 0.0);
        EXPECT_EQ(resolved.follower_latency_s, 0.0) << "no drive model seeds a lag";
    }
    const auto whole = tempo::TrajectoryConstraints::defaults();
    EXPECT_EQ(tempo::detail::resolve(robot().with_limits(LimitsConfigs::of(whole))).constraints,
              whole);
}

TEST_F(ConfigChain, ACopyOfALiveConfigReadsTheSameSuppliers) {
    use_test_pack();
    double margin = 0.1;
    const auto config = minimal().with_frame(0.66, 0.66).with_obstacle_margin([&] { return margin; });
    const TempoConfig copy = config;
    tempo::Tempo::configure(copy);
    margin = 0.3;
    EXPECT_TRUE(tempo::detail::poll_live_config_now());
    EXPECT_DOUBLE_EQ(0.3, tempo::Tempo::config().obstacle_margin_m);
}

}  // namespace
