// Every setting with a unit, compiled against one season's real WPILib headers:
// a unit of any scale of the right dimension converts to SI, a plain number stays
// SI, a lambda stays a supplier, and no call is ambiguous. Built once per season
// by CMake, with TEMPO_WPILIB_YEAR naming it.

#include <array>
#include <cmath>
#include <cstdio>
#include <functional>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <type_traits>
#include <utility>
#include <vector>

#include <tempo/Tempo.h>
#include <tempo/TempoConfig.h>

#if TEMPO_WPILIB_YEAR >= 2027
#include <wpi/math/geometry/Translation2d.hpp>
#include <wpi/units/acceleration.hpp>
#include <wpi/units/angle.hpp>
#include <wpi/units/angular_acceleration.hpp>
#include <wpi/units/angular_velocity.hpp>
#include <wpi/units/current.hpp>
#include <wpi/units/frequency.hpp>
#include <wpi/units/length.hpp>
#include <wpi/units/mass.hpp>
#include <wpi/units/time.hpp>
#include <wpi/units/velocity.hpp>
namespace season_units = wpi::units;
using namespace wpi::units::literals;
using SeasonTranslation = wpi::math::Translation2d;
static_assert(TEMPO_CONFIG_UNITS_SEASON == 2027);
#else
#include <frc/geometry/Translation2d.h>
#include <units/acceleration.h>
#include <units/angle.h>
#include <units/angular_acceleration.h>
#include <units/angular_velocity.h>
#include <units/current.h>
#include <units/frequency.h>
#include <units/length.h>
#include <units/mass.h>
#include <units/time.h>
#include <units/velocity.h>
namespace season_units = units;
using namespace units::literals;
using SeasonTranslation = frc::Translation2d;
static_assert(TEMPO_CONFIG_UNITS_SEASON == 2026);
#endif

namespace {

using namespace tempo;

int failures = 0;

void near(const char* what, double expected, double actual) {
    if (std::abs(expected - actual) > 1e-9 * std::max(1.0, std::abs(expected))) {
        std::fprintf(stderr, "%s: expected %.12g, got %.12g\n", what, expected, actual);
        ++failures;
    }
}

void yes(const char* what, bool value) {
    if (!value) {
        std::fprintf(stderr, "%s\n", what);
        ++failures;
    }
}

constexpr double kInch = 0.0254;
constexpr double kPound = 0.45359237;
constexpr double kFoot = 0.3048;
constexpr double kDegree = std::numbers::pi / 180.0;

// a call with one value of the wrong dimension does not compile
template <class T, class V>
concept TakesWheelRadius = requires(T& t, V v) { t.wheel_radius(v); };
static_assert(TakesWheelRadius<ModuleConfigs, double>);
static_assert(TakesWheelRadius<ModuleConfigs, int>);
static_assert(TakesWheelRadius<ModuleConfigs, season_units::inch_t>);
static_assert(TakesWheelRadius<ModuleConfigs, season_units::meter_t>);
static_assert(!TakesWheelRadius<ModuleConfigs, season_units::second_t>);
static_assert(!TakesWheelRadius<ModuleConfigs, season_units::ampere_t>);
static_assert(!TakesWheelRadius<ModuleConfigs, season_units::radian_t>);

template <class V>
concept MassValue = requires(TempoConfig& c, V v) { c.with_mass(v); };
static_assert(MassValue<double> && MassValue<int> && MassValue<season_units::pound_t>);
static_assert(!MassValue<season_units::meter_t>);

template <class A, class B>
concept FrameValues = requires(TempoConfig& c, A a, B b) { c.with_frame(a, b); };
static_assert(FrameValues<double, double> && FrameValues<int, int>);
static_assert(FrameValues<season_units::inch_t, season_units::foot_t>);
static_assert(!FrameValues<double, season_units::meter_t>);
static_assert(!FrameValues<season_units::meter_t, double>);

// a tunable setting takes a number, its unit or a callable returning a number. A
// callable returning a unit, or a unit of another dimension, does not compile.
using ReturnsNumber = decltype([] { return 1.0; });
using ReturnsSpeed = decltype([] { return season_units::meters_per_second_t{1.0}; });

template <class V>
concept CofValue = requires(ModuleConfigs& m, V v) { m.cof(v); };
static_assert(CofValue<double> && CofValue<int> && CofValue<ReturnsNumber>);
static_assert(CofValue<std::function<double()>>);
static_assert(!CofValue<ReturnsSpeed> && !CofValue<season_units::meter_t>);

template <class V>
concept TopSpeedValue = requires(ModuleConfigs& m, V v) { m.top_speed(v); };
static_assert(TopSpeedValue<double> && TopSpeedValue<ReturnsNumber>);
static_assert(TopSpeedValue<season_units::meters_per_second_t>);
static_assert(TopSpeedValue<season_units::feet_per_second_t>);
static_assert(!TopSpeedValue<ReturnsSpeed> && !TopSpeedValue<season_units::ampere_t>);

template <class V>
concept StatorValue = requires(ModuleConfigs& m, V v) { m.stator_current_limit(v); };
template <class V>
concept SupplyValue = requires(ModuleConfigs& m, V v) { m.supply_current_limit(v); };
static_assert(StatorValue<double> && StatorValue<ReturnsNumber> && StatorValue<season_units::ampere_t>);
static_assert(SupplyValue<double> && SupplyValue<ReturnsNumber> && SupplyValue<season_units::ampere_t>);
static_assert(!StatorValue<season_units::meter_t> && !SupplyValue<season_units::meter_t>);

template <class V>
concept DriftValue = requires(ReplanningConfigs& r, V v) { r.drift(v); };
template <class V>
concept RateValue = requires(ReplanningConfigs& r, V v) { r.rate(v); };
template <class V>
concept BlendValue = requires(ReplanningConfigs& r, V v) { r.blend(v); };
static_assert(DriftValue<double> && DriftValue<ReturnsNumber> && DriftValue<Sensitivity>);
static_assert(DriftValue<season_units::inch_t> && !DriftValue<season_units::second_t>);
static_assert(RateValue<double> && RateValue<ReturnsNumber> && RateValue<season_units::hertz_t>);
static_assert(!RateValue<season_units::second_t>);
static_assert(BlendValue<double> && BlendValue<ReturnsNumber>);
static_assert(BlendValue<season_units::millisecond_t> && !BlendValue<season_units::meter_t>);

template <class V>
concept DefaultCapValue = requires(TerrainConfigs& t, V v) { t.default_cap(v); };
template <class V>
concept CapValue = requires(TerrainConfigs& t, V v) { t.cap("bump", v); };
static_assert(DefaultCapValue<double> && DefaultCapValue<ReturnsNumber>);
static_assert(DefaultCapValue<season_units::feet_per_second_t>);
static_assert(!DefaultCapValue<ReturnsSpeed> && !DefaultCapValue<season_units::meter_t>);
static_assert(CapValue<double> && CapValue<ReturnsNumber>);
static_assert(CapValue<season_units::feet_per_second_t>);
static_assert(!CapValue<ReturnsSpeed> && !CapValue<season_units::meter_t>);

template <class V>
concept LagValue = requires(TempoConfig& c, V v) { c.with_lag(v); };
static_assert(LagValue<double> && LagValue<ReturnsNumber> && LagValue<season_units::millisecond_t>);
static_assert(!LagValue<season_units::meter_t>);

template <class A, class B>
concept ToleranceValues = requires(TempoConfig& c, A a, B b) { c.with_tolerance(a, b); };
static_assert(ToleranceValues<double, double>);
static_assert(ToleranceValues<season_units::meter_t, season_units::degree_t>);
static_assert(ToleranceValues<season_units::inch_t, season_units::radian_t>);
static_assert(ToleranceValues<double, season_units::degree_t>);
static_assert(ToleranceValues<std::function<double()>, std::function<double()>>);
static_assert(!ToleranceValues<season_units::meter_t, double>);
static_assert(!ToleranceValues<season_units::degree_t, season_units::meter_t>);

template <class A, class B>
concept CurvePoint = requires(MeasuredConfigs& m, A a, B b) { m.acceleration_at(a, b); };
static_assert(CurvePoint<double, double>);
static_assert(CurvePoint<season_units::meters_per_second_t, season_units::meters_per_second_squared_t>);
static_assert(CurvePoint<season_units::feet_per_second_t, season_units::feet_per_second_squared_t>);
static_assert(!CurvePoint<double, season_units::meters_per_second_squared_t>);
static_assert(!CurvePoint<season_units::meters_per_second_t, double>);

template <class S, class... Supply>
concept PresetLimits = requires(S stator, Supply... supply) {
    SwerveModules::SDS::MK4i(SwerveModules::SdsMk4iGear::L2, DcMotor{}, stator, supply...);
};
static_assert(PresetLimits<double> && PresetLimits<int> && PresetLimits<season_units::ampere_t>);
static_assert(PresetLimits<double, double> && PresetLimits<int, int>);
static_assert(PresetLimits<season_units::ampere_t, season_units::ampere_t>);
static_assert(PresetLimits<season_units::milliampere_t, season_units::ampere_t>);
static_assert(!PresetLimits<double, season_units::ampere_t>);
static_assert(!PresetLimits<season_units::ampere_t, double>);
static_assert(!PresetLimits<season_units::meter_t>);

// chains on temporaries return the object by value in the unit forms too
static_assert(std::is_same_v<decltype(BumperConfigs{}.thickness(season_units::inch_t{3})), BumperConfigs>);
static_assert(std::is_same_v<decltype(TempoConfig{}.with_mass(season_units::pound_t{125})), TempoConfig>);
static_assert(std::is_same_v<decltype(std::declval<BumperConfigs&>().thickness(season_units::inch_t{3})),
                             BumperConfigs&>);

const DcMotor kMotor{12.0, 7.09, 366.0, 2.0, 628.0};

void module_units() {
    const auto module = ModuleConfigs{}
                            .wheel_radius(2_in)
                            .motor(kMotor)
                            .ratio(6.75)
                            .stator_current_limit(80_A)
                            .supply_current_limit(60_A)
                            .top_speed(15_fps);
    near("wheel radius", 2 * kInch, module.wheel_radius_m());
    near("stator", 80.0, module.drive_current_limit_a());
    near("supply", 60.0, *module.supply_current_limit_a());
    near("top speed", 15 * kFoot, module.max_drive_speed_mps());

    const auto preset = SwerveModules::SDS::MK5n(SwerveModules::SdsMk5Gear::R2, kMotor, 80_A, 60_A);
    near("preset stator", 80.0, preset.drive_current_limit_a());
    near("preset supply", 60.0, *preset.supply_current_limit_a());
    const auto no_supply = SwerveModules::SDS::MK4i(SwerveModules::SdsMk4iGear::L2, kMotor, 60_A);
    near("preset without supply", 60.0, no_supply.drive_current_limit_a());
    yes("no supply limit", !no_supply.supply_current_limit_a().has_value());
    const auto plain = SwerveModules::REV::MaxSwerve(SwerveModules::RevMaxSwerveGear::Mid, kMotor, 40, 30);
    near("plain preset stator", 40.0, plain.drive_current_limit_a());
    near("plain preset supply", 30.0, *plain.supply_current_limit_a());
}

void bumper_units() {
    const auto bumpers = BumperConfigs{}
                             .thickness(3.25_in)
                             .front_thickness(9_cm)
                             .back_thickness(0.07_m)
                             .left_thickness(4_in)
                             .round_corners(1_in)
                             .chamfer_corner(Corner::BackLeft, 2_cm)
                             .round_corner(Corner::FrontLeft, 3_cm);
    near("front", 0.09, bumpers.front_m());
    near("back", 0.07, bumpers.back_m());
    near("left", 4 * kInch, bumpers.left_m());
    near("right falls back to all sides", 3.25 * kInch, bumpers.right_m());
    const auto chamfers = BumperConfigs{}.chamfer_corners(1_in).right_thickness(2_in);
    near("right", 2 * kInch, chamfers.right_m());
}

void footprint_units() {
    near("square", RobotFootprint::square(0.8128).circumradius_m(),
         RobotFootprint::square(32_in).circumradius_m());
    near("rectangle", RobotFootprint::rectangle(0.8, 0.9).circumradius_m(),
         RobotFootprint::rectangle(80_cm, 0.9_m).circumradius_m());
    near("circle", 12 * kInch, RobotFootprint::circle(1_ft).circumradius_m());
    near("hexagon", RobotFootprint::hexagon(0.3048).circumradius_m(),
         RobotFootprint::hexagon(1_ft).circumradius_m());
}

void measured_units() {
    const auto measured = MeasuredConfigs{}
                              .max_velocity(15_fps)
                              .max_acceleration(8.5_mps_sq)
                              .max_deceleration(30_fps_sq)
                              .max_angular_velocity(180_deg_per_s)
                              .max_angular_acceleration(30_rad_per_s_sq)
                              .lag(40_ms)
                              .steering_lag(0.03_s)
                              .acceleration_at(1_mps, 8.1_mps_sq)
                              .turning_at(0.6_mps, 9.1_rad_per_s, 34_rad_per_s_sq);
    near("measured velocity", 15 * kFoot, measured.max_velocity_mps());
    near("measured acceleration", 8.5, measured.max_acceleration_mps2());
    near("measured deceleration", 30 * kFoot, measured.max_deceleration_mps2());
    near("measured turn rate", std::numbers::pi, measured.max_angular_velocity_rad_s());
    near("measured turn acceleration", 30.0, measured.max_angular_acceleration_rad_s2());
    near("measured lag", 0.04, measured.lag_s());
    near("measured steering lag", 0.03, measured.steering_lag_s());
    near("curve speed", 1.0, measured.acceleration()[0][0]);
    near("curve acceleration", 8.1, measured.acceleration()[0][1]);
    near("turn speed", 0.6, measured.turning()[0][0]);
    near("turn rate", 9.1, measured.turning()[0][1]);
    near("turn acceleration", 34.0, measured.turning()[0][2]);
}

void group_units() {
    const auto terrain = TerrainConfigs{}.default_cap(2.5_mps).cap("bump", 6_fps);
    near("default cap", 2.5, *terrain.default_cap());
    near("terrain cap", 6 * kFoot, *terrain.cap_for("bump"));

    const auto replanning = ReplanningConfigs{}.drift(10_in).rate(20_Hz).blend(200_ms);
    near("drift", 10 * kInch, replanning.settings().tracking_error_threshold_m);
    near("rate", 0.05, replanning.settings().min_interval_s);
    near("blend", 0.2, replanning.settings().blend_duration_s);
}

void config_units() {
    const std::vector<std::array<double, 2>> offsets{{0.3, 0.3}, {0.3, -0.3}, {-0.3, 0.3}, {-0.3, -0.3}};
    const auto base = TempoConfig{}
                          .with_module(SwerveModules::SDS::MK4i(SwerveModules::SdsMk4iGear::L2, kMotor, 60_A))
                          .with_module_offsets(offsets)
                          .with_mass(125_lb)
                          .with_frame(26_in, 28_in)
                          .with_bumpers(BumperConfigs{}.thickness(3_in))
                          .with_lag(40_ms)
                          .with_obstacle_margin(3_cm)
                          .with_tolerance(2_in, 2_deg)
                          .with_limits(LimitsConfigs{}
                                           .max_velocity(4.5_mps)
                                           .max_acceleration(8.5_mps_sq)
                                           .max_centripetal(21_fps_sq)
                                           .max_angular_velocity(360_deg_per_s)
                                           .max_angular_acceleration(30_rad_per_s_sq));
    const auto resolved = detail::resolve(base);
    near("mass", 125 * kPound, resolved.robot_mass_kg);
    near("frame length", 28 * kInch, (*resolved.frame_and_bumpers_m)[0]);
    near("frame width", 26 * kInch, (*resolved.frame_and_bumpers_m)[1]);
    near("bumper", 3 * kInch, (*resolved.frame_and_bumpers_m)[2]);
    near("lag", 0.04, resolved.follower_latency_s);
    near("margin", 0.03, resolved.obstacle_margin_m);
    near("tolerance distance", 2 * kInch, resolved.default_translation_tolerance_m);
    near("tolerance angle", 2 * kDegree, resolved.default_rotation_tolerance_rad);
    near("max velocity", 4.5, resolved.constraints.max_velocity_mps);
    near("max acceleration", 8.5, resolved.constraints.max_acceleration_mps2);
    near("max centripetal", 21 * kFoot, resolved.constraints.max_centripetal_mps2);
    near("turn rate cap", 2 * std::numbers::pi, resolved.max_angular_velocity_rad_s);
    near("turn acceleration cap", 30.0, resolved.max_angular_acceleration_rad_s2);

    auto plain_distance = base;
    plain_distance.with_tolerance(0.05, 3_deg);
    const auto mixed = detail::resolve(plain_distance);
    near("plain distance", 0.05, mixed.default_translation_tolerance_m);
    near("unit angle", 3 * kDegree, mixed.default_rotation_tolerance_rad);

    // plain numbers stay SI and suppliers stay live beside the unit forms
    auto numbers = base;
    numbers.with_mass(54).with_frame(0.66, 0.66).with_lag(0.02).with_obstacle_margin(0)
        .with_tolerance(1, 1);
    const auto plain = detail::resolve(numbers);
    near("plain mass", 54.0, plain.robot_mass_kg);
    near("plain lag", 0.02, plain.follower_latency_s);
    near("plain margin", 0.0, plain.obstacle_margin_m);
    yes("plain numbers are not live", plain.live == nullptr);

    auto lambdas = base;
    lambdas.with_obstacle_margin([] { return 0.2; })
        .with_tolerance([] { return 0.04; }, [] { return 0.05; })
        .with_pid([] { return 8.0; }, [] { return 6.0; });
    yes("lambdas are live", detail::resolve(lambdas).live != nullptr);

    auto functions = base;
    const std::function<double()> supplier = [] { return 0.2; };
    functions.with_obstacle_margin(supplier).with_tolerance(supplier, supplier).with_pid(supplier, supplier);
    yes("std::function is live", detail::resolve(functions).live != nullptr);

    const auto supplied_limits = detail::resolve(TempoConfig(base).with_limits(
        LimitsConfigs{}.max_velocity([] { return 3.0; }).max_acceleration(supplier)));
    near("supplied velocity", 3.0, supplied_limits.constraints.max_velocity_mps);
    near("supplied acceleration", 0.2, supplied_limits.constraints.max_acceleration_mps2);
    yes("supplied limits are live", supplied_limits.live != nullptr);
}

// a unit goes through the rule its plain number does.
template <class Set>
void refused(const char* what, Set&& set) {
    try {
        set();
        yes(what, false);
    } catch (const std::invalid_argument&) {
    }
}

void replanning_unit_refusals() {
    const double inf = std::numeric_limits<double>::infinity();
    const double nan = std::numeric_limits<double>::quiet_NaN();
    for (const double bad : {0.0, -1.0, nan, inf, -inf}) {
        refused("a drift unit", [bad] { ReplanningConfigs{}.drift(season_units::meter_t{bad}); });
        refused("a rate unit", [bad] { ReplanningConfigs{}.rate(season_units::hertz_t{bad}); });
    }
    for (const double bad : {-1.0, nan, inf, -inf}) {
        refused("a blend unit", [bad] { ReplanningConfigs{}.blend(season_units::second_t{bad}); });
    }
    near("a blend of zero", 0.0, ReplanningConfigs{}.blend(0_ms).settings().blend_duration_s);
}

// a unit stays a plain value, and a callable beside it makes the setting live.
void tunable_units() {
    const auto unit_module = SwerveModules::SDS::MK4i(SwerveModules::SdsMk4iGear::L2, kMotor, 60_A)
                                 .top_speed(14_fps)
                                 .stator_current_limit(55_A)
                                 .supply_current_limit(40_A);
    const auto robot = [](const ModuleConfigs& module) {
        return TempoConfig{}
            .with_module(module)
            .with_module_offsets({{0.3, 0.3}, {0.3, -0.3}, {-0.3, 0.3}, {-0.3, -0.3}})
            .with_mass(54)
            .with_frame(0.66, 0.66);
    };
    const auto unit_config = detail::resolve(
        robot(unit_module)
            .with_lag(30_ms)
            .with_replanning(ReplanningConfigs{}.drift(10_in).rate(20_Hz).blend(200_ms))
            .with_terrain(TerrainConfigs{}.default_cap(6_fps).cap("bump", 2_mps)));
    yes("units are not live", unit_config.live == nullptr);
    near("unit top speed", 14 * kFoot, unit_config.module_config->max_drive_speed_mps());
    near("unit stator limit", 55.0, unit_config.module_config->drive_current_limit_a());
    near("unit supply limit", 40.0, *unit_config.module_config->supply_current_limit_a());
    near("unit lag", 0.03, unit_config.follower_latency_s);
    near("unit drift", 10 * kInch, unit_config.replan.tracking_error_threshold_m);
    near("unit rate", 0.05, unit_config.replan.min_interval_s);
    near("unit blend", 0.2, unit_config.replan.blend_duration_s);
    near("unit default cap", 6 * kFoot, *unit_config.terrain.default_cap());
    near("unit terrain cap", 2.0, *unit_config.terrain.cap_for("bump"));

    const std::function<double()> speed = [] { return 14 * kFoot; };
    const auto supplied = detail::resolve(
        robot(SwerveModules::SDS::MK4i(SwerveModules::SdsMk4iGear::L2, kMotor, 60_A)
                  .top_speed(speed)
                  .cof([] { return 1.2; })
                  .stator_current_limit([] { return 55.0; })
                  .supply_current_limit([] { return 40.0; }))
            .with_lag([] { return 0.03; })
            .with_replanning(ReplanningConfigs{}
                                 .drift([] { return 10 * kInch; })
                                 .rate([] { return 20.0; })
                                 .blend([] { return 0.2; }))
            .with_terrain(TerrainConfigs{}
                              .default_cap([] { return 6 * kFoot; })
                              .cap("bump", [] { return 2.0; })));
    yes("callables are live", supplied.live != nullptr);
    near("supplied top speed", 14 * kFoot, supplied.module_config->max_drive_speed_mps());
    near("supplied grip", 1.2, supplied.module_config->wheel_cof());
    near("supplied stator limit", 55.0, supplied.module_config->drive_current_limit_a());
    near("supplied supply limit", 40.0, *supplied.module_config->supply_current_limit_a());
    near("supplied lag", 0.03, supplied.follower_latency_s);
    near("supplied drift", 10 * kInch, supplied.replan.tracking_error_threshold_m);
    near("supplied rate", 0.05, supplied.replan.min_interval_s);
    near("supplied blend", 0.2, supplied.replan.blend_duration_s);
    near("supplied default cap", 6 * kFoot, *supplied.terrain.default_cap());
    near("supplied terrain cap", 2.0, *supplied.terrain.cap_for("bump"));
}

void translation_offsets() {
    const SeasonTranslation fl{0.3_m, 0.25_m}, fr{0.3_m, -0.25_m}, bl{-0.3_m, 0.25_m}, br{-0.3_m, -0.25_m};
    const std::vector<std::array<double, 2>> expected{{0.3, 0.25}, {0.3, -0.25}, {-0.3, 0.25}, {-0.3, -0.25}};
    const auto base = TempoConfig{}
                          .with_module(SwerveModules::SDS::MK4i(SwerveModules::SdsMk4iGear::L2, kMotor, 60.0))
                          .with_mass(54)
                          .with_frame(0.66, 0.66);
    const auto four = detail::resolve(TempoConfig(base).with_module_offsets(fl, fr, bl, br));
    yes("four Translation2d", four.module_offsets_m == expected);
    const auto array = detail::resolve(
        TempoConfig(base).with_module_offsets(std::array<SeasonTranslation, 4>{fl, fr, bl, br}));
    yes("an array of Translation2d", array.module_offsets_m == expected);
    const auto vector = detail::resolve(
        TempoConfig(base).with_module_offsets(std::vector<SeasonTranslation>{fl, fr, bl, br}));
    yes("a vector of Translation2d", vector.module_offsets_m == expected);

    const auto mecanum = detail::resolve(TempoConfig{}
        .with_mecanum(MecanumConfigs{}.wheel_offsets(fl, fr, bl, br))
        .with_frame(0.66, 0.66)
        .with_limits(LimitsConfigs::of(TrajectoryConstraints{})));
    yes("mecanum Translation2d", *mecanum.mecanum->wheel_offsets_m == expected);
}

}  // namespace

int main() {
    module_units();
    bumper_units();
    footprint_units();
    measured_units();
    group_units();
    config_units();
    tunable_units();
    replanning_unit_refusals();
    translation_offsets();
    if (failures != 0) {
        std::fprintf(stderr, "%d checks failed\n", failures);
        return 1;
    }
    return 0;
}
