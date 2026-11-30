#include <gtest/gtest.h>

#include "config_refusal.h"
#include "console_capture.h"

#include <bit>
#include <fstream>
#include <nlohmann/json.hpp>
#include <cmath>
#include <cstdint>
#include <iterator>
#include <limits>
#include <map>
#include <algorithm>
#include <string>
#include <utility>

#include "test_access.h"

#include "tempo/TankConfigs.h"
#include "tempo/TempoConfig.h"
#include "tempo/ModuleConfigs.h"
#include "tempo/SwerveModules.h"
#include "tempo/WheelTread.h"

namespace {

/// a copy to change, so the named module stays as it was.
template <class T>
T copy_of(const T& value) {
    return value;
}

/// a module with a stated top speed, from an un-reduced motor.
tempo::ModuleConfigs geared(double radius, double speed, double cof, tempo::DcMotor motor,
                            double ratio, double amps, int count = 1) {
    return tempo::ModuleConfigs{}.wheel_radius(radius).top_speed(speed).cof(cof).motor(motor)
        .ratio(ratio).stator_current_limit(amps).motor_count(count);
}

/// a module whose motor already includes its reduction.
tempo::ModuleConfigs pre_geared(double radius, double speed, double cof, tempo::DcMotor motor,
                                double amps, int count = 1) {
    return geared(radius, speed, cof, motor, 1.0, amps, count);
}

/// a tank side whose motor already includes its reduction.
tempo::TankSideConfigs side_of(tempo::DcMotor motor, int count, double radius, double amps) {
    return tempo::TankSideConfigs{}.motor(motor).ratio(1.0).motor_count(count).wheel_radius(radius)
        .stator_current_limit(amps);
}

tempo::TankConfigs tank_of(const tempo::TankSideConfigs& left, const tempo::TankSideConfigs& right,
                           double speed, double track, double cof = 1.1) {
    return tempo::TankConfigs{}.left(left).right(right).top_speed(speed).track_width(track).cof(cof);
}

/// a swerve robot with no outline yet.
tempo::TempoConfig on_modules(const tempo::ModuleConfigs& module, double mass) {
    return tempo::TempoConfig{}.with_module(module).with_mass(mass);
}

/// a swerve drive with the four module offsets its drive model derives limits from.
tempo::TempoConfig on_four_modules(const tempo::ModuleConfigs& module, double mass) {
    return on_modules(module, mass)
        .with_module_offsets({{0.3, 0.3}, {0.3, -0.3}, {-0.3, 0.3}, {-0.3, -0.3}});
}

const auto kCircle = [](double radius) { return tempo::RobotFootprint::circle(radius); };

TEST(DriveModel, SharedFixture) {
    std::ifstream file(std::string(TEMPO_REPO_ROOT) + "/tests/fixtures/api/driveModel.json");
    ASSERT_TRUE(file.good());
    const auto fixture = nlohmann::json::parse(file);
    const auto& m = fixture["motor"];
    const tempo::DcMotor motor{m["nominalVoltage"], m["stallTorque"], m["stallCurrent"],
        m["freeCurrent"], m["freeSpeed"]};
    for (const auto& c : fixture["cases"]) {
        SCOPED_TRACE(c.dump());
        EXPECT_NEAR(tempo::detail::net_drive_wheel_torque_nm(motor, c["current"], c["count"],
            c["speed"], c["radius"], c["fraction"]), c["netTorque"].get<double>(), 1e-12);
        const auto warning = tempo::detail::drive_calibration_warning("drive", motor,
            c["current"], c["speed"], c["radius"]);
        const int code = warning.empty() ? 0 : warning.find("at or above") != std::string::npos ? 1 : 2;
        EXPECT_EQ(code, c["warningCode"]);
    }
}

tempo::ModuleConfigs override_preset() {
    return tempo::SwerveModules::SDS::MK4i(tempo::SwerveModules::SdsMk4iGear::L2,
                                          tempo::DcMotor::kraken_x60_foc(), 60.0);
}

TEST(TempoConfigChain, ObstacleMarginDefaultsOverridesAndKeepsItsSetting) {
    const auto config = on_modules(override_preset(), 55.0)
        .with_module_offsets({{0.3, 0.3}, {0.3, -0.3}, {-0.3, 0.3}, {-0.3, -0.3}})
        .with_frame(0.7, 0.7)
        .with_limits(tempo::LimitsConfigs::of(tempo::TrajectoryConstraints::defaults()));
    EXPECT_DOUBLE_EQ(tempo::detail::resolve(config).obstacle_margin_m, 0.10);
    for (double margin : {0.0, 0.12}) {
        auto changed = config;
        changed.with_obstacle_margin(margin);
        EXPECT_DOUBLE_EQ(tempo::detail::resolve(changed).obstacle_margin_m, margin);
    }
    auto refused = config;
    for (double margin : {-0.1, std::numeric_limits<double>::quiet_NaN(),
                           std::numeric_limits<double>::infinity()}) {
        EXPECT_THROW(refused.with_obstacle_margin(margin), std::invalid_argument);
    }
    // the value is spelled as Java and Python spell it
    try {
        refused.with_obstacle_margin(-0.1);
    } catch (const std::invalid_argument& error) {
        EXPECT_STREQ("[Tempo] obstacle margin must be finite and non-negative; got -0.1",
                     error.what());
    }
}

TEST(TempoConfigChain, AngularAccelerationValidationAndResolution) {
    const auto base = on_modules(override_preset(), 55.0)
        .with_module_offsets({{0.3, 0.3}, {0.3, -0.3}, {-0.3, 0.3}, {-0.3, -0.3}})
        .with_frame(0.7, 0.7)
        .with_bumpers(tempo::BumperConfigs{}.thickness(0.09));
    EXPECT_DOUBLE_EQ(tempo::detail::resolve(base).max_angular_acceleration_rad_s2, 0.0);
    tempo::LimitsConfigs limits;
    for (double value : {-1.0, -std::numeric_limits<double>::infinity(),
                         std::numeric_limits<double>::quiet_NaN()}) {
        EXPECT_THROW(limits.max_angular_acceleration(value), std::invalid_argument);
    }
    for (double value : {0.0, 3.25, std::numeric_limits<double>::infinity()}) {
        auto configured = base;
        configured.with_limits(tempo::LimitsConfigs{}.max_angular_acceleration(value));
        EXPECT_DOUBLE_EQ(tempo::detail::resolve(configured).max_angular_acceleration_rad_s2, value);
    }
}

TEST(ModuleOverrides, Mk5DefaultsToSpikeGripAndKeepsHardwareOverrides) {
    const auto base = tempo::DcMotor::kraken_x60_foc();
    for (auto gear : {tempo::SwerveModules::SdsMk5Gear::R1, tempo::SwerveModules::SdsMk5Gear::R2,
                      tempo::SwerveModules::SdsMk5Gear::R3}) {
        const std::array modules = {
            tempo::SwerveModules::SDS::MK5i(gear, base, 60),
            tempo::SwerveModules::SDS::MK5n(gear, base, 60),
        };
        for (const auto& module : modules) {
            EXPECT_DOUBLE_EQ(module.wheel_cof(), tempo::wheel_tread_cof(tempo::WheelTread::SpikeGrip));
            EXPECT_DOUBLE_EQ(module.wheel_cof(), 1.6);
            EXPECT_DOUBLE_EQ(module.derive_constraints(55).max_centripetal_mps2, 1.6 * 9.81);
            EXPECT_DOUBLE_EQ(module.wheel_radius_m(), .0508);
            EXPECT_DOUBLE_EQ(module.max_drive_speed_mps(), module.drive_motor().free_speed_rad_per_s * .0508);
            EXPECT_DOUBLE_EQ(copy_of(module).ratio(5).drive_motor().stall_torque_nm, base.stall_torque_nm * 5);
            EXPECT_DOUBLE_EQ(copy_of(module).cof(1.5).wheel_cof(), 1.5);
            EXPECT_DOUBLE_EQ(copy_of(module).tread(tempo::WheelTread::VexGripV2).wheel_cof(), 1.916);
            EXPECT_DOUBLE_EQ(module.wheel_cof(), 1.6);
        }
    }
}

TEST(ModuleOverrides, Mk4FamilyDefaultsToTheColsonGrip) {
    const auto motor = tempo::DcMotor::kraken_x60_foc();
    using M = tempo::SwerveModules;
    for (const auto& module : {M::SDS::MK4(M::SdsMk4Gear::L2, motor, 60), M::SDS::MK4i(M::SdsMk4iGear::L2, motor, 60),
                               M::SDS::MK4c(M::SdsMk4cGear::L2_Plus, motor, 60),
                               M::SDS::MK4n(M::SdsMk4nGear::L2_Plus, motor, 60)}) {
        EXPECT_DOUBLE_EQ(module.wheel_cof(), tempo::wheel_tread_cof(tempo::WheelTread::Colson));
        EXPECT_DOUBLE_EQ(module.wheel_cof(), 0.899);
    }
}

// Every preset factory with every gear, against the table Java and Python check too.
TEST(SwerveModulePresets, MatchTheSharedTable) {
    std::ifstream input(std::string(TEMPO_REPO_ROOT) + "/tests/fixtures/api/swerveModules.json");
    ASSERT_TRUE(input.good()) << "tests/fixtures/api/swerveModules.json is missing";
    const auto table = nlohmann::json::parse(input);
    using M = tempo::SwerveModules;
    const auto motor = tempo::DcMotor::kraken_x60_foc();
    const std::map<std::string, std::map<std::string, tempo::ModuleConfigs>> built = {
        {"SDS.MK4", {
            {"L1", M::SDS::MK4(M::SdsMk4Gear::L1, motor, 60.0)},
            {"L2", M::SDS::MK4(M::SdsMk4Gear::L2, motor, 60.0)},
            {"L3", M::SDS::MK4(M::SdsMk4Gear::L3, motor, 60.0)},
            {"L4", M::SDS::MK4(M::SdsMk4Gear::L4, motor, 60.0)},
        }},
        {"SDS.MK4i", {
            {"L1", M::SDS::MK4i(M::SdsMk4iGear::L1, motor, 60.0)},
            {"L2", M::SDS::MK4i(M::SdsMk4iGear::L2, motor, 60.0)},
            {"L3", M::SDS::MK4i(M::SdsMk4iGear::L3, motor, 60.0)},
            {"L1_Plus", M::SDS::MK4i(M::SdsMk4iGear::L1_Plus, motor, 60.0)},
            {"L2_Plus", M::SDS::MK4i(M::SdsMk4iGear::L2_Plus, motor, 60.0)},
            {"L3_Plus", M::SDS::MK4i(M::SdsMk4iGear::L3_Plus, motor, 60.0)},
        }},
        {"SDS.MK4c", {
            {"L1_Plus", M::SDS::MK4c(M::SdsMk4cGear::L1_Plus, motor, 60.0)},
            {"L2_Plus", M::SDS::MK4c(M::SdsMk4cGear::L2_Plus, motor, 60.0)},
            {"L3_Plus", M::SDS::MK4c(M::SdsMk4cGear::L3_Plus, motor, 60.0)},
        }},
        {"SDS.MK4n", {
            {"L1_Plus", M::SDS::MK4n(M::SdsMk4nGear::L1_Plus, motor, 60.0)},
            {"L2_Plus", M::SDS::MK4n(M::SdsMk4nGear::L2_Plus, motor, 60.0)},
            {"L3_Plus", M::SDS::MK4n(M::SdsMk4nGear::L3_Plus, motor, 60.0)},
        }},
        {"SDS.MK5i", {
            {"R1", M::SDS::MK5i(M::SdsMk5Gear::R1, motor, 60.0)},
            {"R2", M::SDS::MK5i(M::SdsMk5Gear::R2, motor, 60.0)},
            {"R3", M::SDS::MK5i(M::SdsMk5Gear::R3, motor, 60.0)},
        }},
        {"SDS.MK5n", {
            {"R1", M::SDS::MK5n(M::SdsMk5Gear::R1, motor, 60.0)},
            {"R2", M::SDS::MK5n(M::SdsMk5Gear::R2, motor, 60.0)},
            {"R3", M::SDS::MK5n(M::SdsMk5Gear::R3, motor, 60.0)},
        }},
        {"WCP.SwerveX", {
            {"X1_10T", M::WCP::SwerveX(M::WcpSwerveXGear::X1_10T, motor, 60.0)},
            {"X1_11T", M::WCP::SwerveX(M::WcpSwerveXGear::X1_11T, motor, 60.0)},
            {"X1_12T", M::WCP::SwerveX(M::WcpSwerveXGear::X1_12T, motor, 60.0)},
            {"X2_10T", M::WCP::SwerveX(M::WcpSwerveXGear::X2_10T, motor, 60.0)},
            {"X2_11T", M::WCP::SwerveX(M::WcpSwerveXGear::X2_11T, motor, 60.0)},
            {"X2_12T", M::WCP::SwerveX(M::WcpSwerveXGear::X2_12T, motor, 60.0)},
            {"X3_12T", M::WCP::SwerveX(M::WcpSwerveXGear::X3_12T, motor, 60.0)},
            {"X3_13T", M::WCP::SwerveX(M::WcpSwerveXGear::X3_13T, motor, 60.0)},
            {"X3_14T", M::WCP::SwerveX(M::WcpSwerveXGear::X3_14T, motor, 60.0)},
        }},
        {"WCP.SwerveXFlipped", {
            {"X1_10T", M::WCP::SwerveXFlipped(M::WcpSwerveXFlippedGear::X1_10T, motor, 60.0)},
            {"X1_11T", M::WCP::SwerveXFlipped(M::WcpSwerveXFlippedGear::X1_11T, motor, 60.0)},
            {"X1_12T", M::WCP::SwerveXFlipped(M::WcpSwerveXFlippedGear::X1_12T, motor, 60.0)},
            {"X2_10T", M::WCP::SwerveXFlipped(M::WcpSwerveXFlippedGear::X2_10T, motor, 60.0)},
            {"X2_11T", M::WCP::SwerveXFlipped(M::WcpSwerveXFlippedGear::X2_11T, motor, 60.0)},
            {"X2_12T", M::WCP::SwerveXFlipped(M::WcpSwerveXFlippedGear::X2_12T, motor, 60.0)},
            {"X3_10T", M::WCP::SwerveXFlipped(M::WcpSwerveXFlippedGear::X3_10T, motor, 60.0)},
            {"X3_11T", M::WCP::SwerveXFlipped(M::WcpSwerveXFlippedGear::X3_11T, motor, 60.0)},
            {"X3_12T", M::WCP::SwerveXFlipped(M::WcpSwerveXFlippedGear::X3_12T, motor, 60.0)},
        }},
        {"WCP.SwerveXFlippedBelt", {
            {"Ratio_7_80", M::WCP::SwerveXFlippedBelt(M::WcpSwerveXFlippedBeltGear::Ratio_7_80, motor, 60.0)},
            {"Ratio_6_55", M::WCP::SwerveXFlippedBelt(M::WcpSwerveXFlippedBeltGear::Ratio_6_55, motor, 60.0)},
            {"Ratio_5_50", M::WCP::SwerveXFlippedBelt(M::WcpSwerveXFlippedBeltGear::Ratio_5_50, motor, 60.0)},
        }},
        {"WCP.SwerveX2", {
            {"X1_10T", M::WCP::SwerveX2(M::WcpSwerveX2Gear::X1_10T, motor, 60.0)},
            {"X1_11T", M::WCP::SwerveX2(M::WcpSwerveX2Gear::X1_11T, motor, 60.0)},
            {"X1_12T", M::WCP::SwerveX2(M::WcpSwerveX2Gear::X1_12T, motor, 60.0)},
            {"X2_10T", M::WCP::SwerveX2(M::WcpSwerveX2Gear::X2_10T, motor, 60.0)},
            {"X2_11T", M::WCP::SwerveX2(M::WcpSwerveX2Gear::X2_11T, motor, 60.0)},
            {"X2_12T", M::WCP::SwerveX2(M::WcpSwerveX2Gear::X2_12T, motor, 60.0)},
            {"X3_10T", M::WCP::SwerveX2(M::WcpSwerveX2Gear::X3_10T, motor, 60.0)},
            {"X3_11T", M::WCP::SwerveX2(M::WcpSwerveX2Gear::X3_11T, motor, 60.0)},
            {"X3_12T", M::WCP::SwerveX2(M::WcpSwerveX2Gear::X3_12T, motor, 60.0)},
            {"X4_10T", M::WCP::SwerveX2(M::WcpSwerveX2Gear::X4_10T, motor, 60.0)},
            {"X4_11T", M::WCP::SwerveX2(M::WcpSwerveX2Gear::X4_11T, motor, 60.0)},
            {"X4_12T", M::WCP::SwerveX2(M::WcpSwerveX2Gear::X4_12T, motor, 60.0)},
        }},
        {"WCP.SwerveX2s", {
            {"X1_15T", M::WCP::SwerveX2s(M::WcpSwerveX2sGear::X1_15T, motor, 60.0)},
            {"X1_16T", M::WCP::SwerveX2s(M::WcpSwerveX2sGear::X1_16T, motor, 60.0)},
            {"X1_17T", M::WCP::SwerveX2s(M::WcpSwerveX2sGear::X1_17T, motor, 60.0)},
            {"X2_17T", M::WCP::SwerveX2s(M::WcpSwerveX2sGear::X2_17T, motor, 60.0)},
            {"X2_18T", M::WCP::SwerveX2s(M::WcpSwerveX2sGear::X2_18T, motor, 60.0)},
            {"X2_19T", M::WCP::SwerveX2s(M::WcpSwerveX2sGear::X2_19T, motor, 60.0)},
            {"X3_19T", M::WCP::SwerveX2s(M::WcpSwerveX2sGear::X3_19T, motor, 60.0)},
            {"X3_20T", M::WCP::SwerveX2s(M::WcpSwerveX2sGear::X3_20T, motor, 60.0)},
            {"X3_21T", M::WCP::SwerveX2s(M::WcpSwerveX2sGear::X3_21T, motor, 60.0)},
        }},
        {"WCP.SwerveXs", {
            {"X1_12T", M::WCP::SwerveXs(M::WcpSwerveXsGear::X1_12T, motor, 60.0)},
            {"X1_13T", M::WCP::SwerveXs(M::WcpSwerveXsGear::X1_13T, motor, 60.0)},
            {"X1_14T", M::WCP::SwerveXs(M::WcpSwerveXsGear::X1_14T, motor, 60.0)},
            {"X2_14T", M::WCP::SwerveXs(M::WcpSwerveXsGear::X2_14T, motor, 60.0)},
            {"X2_15T", M::WCP::SwerveXs(M::WcpSwerveXsGear::X2_15T, motor, 60.0)},
            {"X2_16T", M::WCP::SwerveXs(M::WcpSwerveXsGear::X2_16T, motor, 60.0)},
        }},
        {"REV.MaxSwerve", {
            {"Low", M::REV::MaxSwerve(M::RevMaxSwerveGear::Low, motor, 60.0)},
            {"Mid", M::REV::MaxSwerve(M::RevMaxSwerveGear::Mid, motor, 60.0)},
            {"High", M::REV::MaxSwerve(M::RevMaxSwerveGear::High, motor, 60.0)},
            {"ExtraHigh1", M::REV::MaxSwerve(M::RevMaxSwerveGear::ExtraHigh1, motor, 60.0)},
            {"ExtraHigh2", M::REV::MaxSwerve(M::RevMaxSwerveGear::ExtraHigh2, motor, 60.0)},
            {"ExtraHigh3", M::REV::MaxSwerve(M::RevMaxSwerveGear::ExtraHigh3, motor, 60.0)},
            {"ExtraHigh4", M::REV::MaxSwerve(M::RevMaxSwerveGear::ExtraHigh4, motor, 60.0)},
            {"ExtraHigh5", M::REV::MaxSwerve(M::RevMaxSwerveGear::ExtraHigh5, motor, 60.0)},
        }},
        {"TTB.ThriftySwerve", {
            {"T12_18", M::TTB::ThriftySwerve(M::ThriftySwerveGear::T12_18, motor, 60.0)},
            {"T13_18", M::TTB::ThriftySwerve(M::ThriftySwerveGear::T13_18, motor, 60.0)},
            {"T14_18", M::TTB::ThriftySwerve(M::ThriftySwerveGear::T14_18, motor, 60.0)},
            {"T12_16", M::TTB::ThriftySwerve(M::ThriftySwerveGear::T12_16, motor, 60.0)},
            {"T13_16", M::TTB::ThriftySwerve(M::ThriftySwerveGear::T13_16, motor, 60.0)},
            {"T14_16", M::TTB::ThriftySwerve(M::ThriftySwerveGear::T14_16, motor, 60.0)},
        }},
    };
    ASSERT_EQ(table["modules"].size(), built.size());
    for (const auto& module : table["modules"]) {
        const std::string name = module["vendor"].get<std::string>() + "." + module["factory"].get<std::string>();
        SCOPED_TRACE(name);
        ASSERT_TRUE(built.count(name));
        const auto& gears = built.at(name);
        ASSERT_EQ(module["gears"].size(), gears.size());
        for (const auto& gear : module["gears"]) {
            SCOPED_TRACE(gear["cpp"].get<std::string>());
            ASSERT_TRUE(gears.count(gear["cpp"]));
            const auto& config = gears.at(gear["cpp"]);
            EXPECT_DOUBLE_EQ(config.wheel_radius_m(), module["wheelRadiusM"].get<double>());
            EXPECT_DOUBLE_EQ(config.wheel_cof(), module["defaultCof"].get<double>());
            EXPECT_DOUBLE_EQ(config.max_drive_speed_mps(),
                             motor.free_speed_rad_per_s / gear["ratio"].get<double>()
                                 * module["wheelRadiusM"].get<double>());
        }
    }

    const std::map<std::string, tempo::WheelTread> treads = {
        {"SpikeGrip", tempo::WheelTread::SpikeGrip},
        {"VexGripV2", tempo::WheelTread::VexGripV2},
        {"BlackNitrile", tempo::WheelTread::BlackNitrile},
        {"SlickNeoprene", tempo::WheelTread::SlickNeoprene},
        {"Colson", tempo::WheelTread::Colson},
    };
    ASSERT_EQ(table["treads"].size(), treads.size());
    for (const auto& tread : table["treads"]) {
        ASSERT_TRUE(treads.count(tread["cpp"]));
        EXPECT_DOUBLE_EQ(tempo::wheel_tread_cof(treads.at(tread["cpp"])), tread["cof"].get<double>());
    }
    for (const auto& module : table["modules"]) {
        if (module["defaultTread"].is_null()) {
            EXPECT_DOUBLE_EQ(module["defaultCof"].get<double>(), 1.0);
            continue;
        }
        const auto tread = std::find_if(table["treads"].begin(), table["treads"].end(),
            [&](const auto& entry) { return entry["java"] == module["defaultTread"]; });
        ASSERT_NE(tread, table["treads"].end());
        EXPECT_DOUBLE_EQ(module["defaultCof"].get<double>(), (*tread)["cof"].get<double>());
    }
}

TEST(ModuleOverrides, TreadCoefficientsAndLastAssignmentWin) {
    constexpr auto spike_cof = tempo::wheel_tread_cof(tempo::WheelTread::SpikeGrip);
    static_assert(spike_cof == 1.6);
    const std::array treads = {tempo::WheelTread::SpikeGrip, tempo::WheelTread::VexGripV2,
                              tempo::WheelTread::BlackNitrile, tempo::WheelTread::SlickNeoprene,
                              tempo::WheelTread::Colson};
    const std::array values = {1.6, 1.916, 1.542, 0.978, 0.899};
    auto original = override_preset();
    for (size_t i = 0; i < treads.size(); ++i) {
        EXPECT_DOUBLE_EQ(tempo::wheel_tread_cof(treads[i]), values[i]);
        EXPECT_DOUBLE_EQ(copy_of(original).tread(treads[i]).wheel_cof(), values[i]);
        EXPECT_DOUBLE_EQ(copy_of(original).tread(treads[i]).cof(1.8).wheel_cof(), 1.8);
        EXPECT_DOUBLE_EQ(copy_of(original).cof(1.8).tread(treads[i]).wheel_cof(), values[i]);
    }
    EXPECT_DOUBLE_EQ(original.wheel_cof(), 0.899);
}

TEST(ModuleOverrides, CopiesRetainUnrelatedFieldsAndOriginalState) {
    const auto original = override_preset();
    auto changed = copy_of(original).tread(tempo::WheelTread::SpikeGrip).wheel_radius(.047).stator_current_limit(80).motor_count(2);
    EXPECT_DOUBLE_EQ(changed.wheel_radius_m(), .047);
    EXPECT_DOUBLE_EQ(changed.drive_current_limit_a(), 80);
    EXPECT_EQ(changed.drive_motor_count(), 2);
    EXPECT_DOUBLE_EQ(changed.drive_motor().stall_torque_nm, original.drive_motor().stall_torque_nm);
    EXPECT_DOUBLE_EQ(changed.max_drive_speed_mps(), original.drive_motor().free_speed_rad_per_s * .047);
    EXPECT_DOUBLE_EQ(original.wheel_radius_m(), .0508);
    EXPECT_DOUBLE_EQ(original.drive_current_limit_a(), 60);
    EXPECT_EQ(original.drive_motor_count(), 1);
}

TEST(ModuleOverrides, RepeatedRatioReplacesAbsoluteReduction) {
    const auto original = override_preset();
    auto changed = copy_of(original).ratio(8).ratio(5);
    auto base = tempo::DcMotor::kraken_x60_foc();
    EXPECT_DOUBLE_EQ(changed.drive_motor().stall_torque_nm, base.stall_torque_nm * 5);
    EXPECT_DOUBLE_EQ(changed.drive_motor().free_speed_rad_per_s, base.free_speed_rad_per_s / 5);
    EXPECT_DOUBLE_EQ(changed.max_drive_speed_mps(), base.free_speed_rad_per_s / 5 * .0508);
    EXPECT_DOUBLE_EQ(original.drive_motor().stall_torque_nm, base.stall_torque_nm * 6.75);
}

TEST(ModuleOverrides, AllHardwareOverrideOrdersRecomputeTheSameEstimate) {
    auto base = tempo::DcMotor::neo();
    auto preset = override_preset();
    const std::array results = {
        copy_of(preset).ratio(5).wheel_radius(.047).motor(base),
        copy_of(preset).ratio(5).motor(base).wheel_radius(.047),
        copy_of(preset).wheel_radius(.047).ratio(5).motor(base),
        copy_of(preset).wheel_radius(.047).motor(base).ratio(5),
        copy_of(preset).motor(base).ratio(5).wheel_radius(.047),
        copy_of(preset).motor(base).wheel_radius(.047).ratio(5),
    };
    for (const auto& result : results) {
        EXPECT_DOUBLE_EQ(result.max_drive_speed_mps(), base.free_speed_rad_per_s / 5 * .047);
        EXPECT_DOUBLE_EQ(result.drive_motor().stall_torque_nm, base.stall_torque_nm * 5);
        EXPECT_DOUBLE_EQ(copy_of(result).ratio(4).drive_motor().stall_torque_nm, base.stall_torque_nm * 4);
    }
}

TEST(ModuleOverrides, ExplicitSpeedsStayIndependentOfHardwareOverrides) {
    auto preset = override_preset();
    auto base = tempo::DcMotor::neo();
    const std::array results = {
        copy_of(preset).top_speed(4.2).ratio(5).wheel_radius(.045).motor(base).stator_current_limit(90).motor_count(2),
        copy_of(preset).ratio(5).wheel_radius(.045).motor(base).stator_current_limit(90).motor_count(2).top_speed(4.2),
        geared(.05, 4.2, 1.1, base, 6, 60, 2)
            .ratio(7).ratio(5).wheel_radius(.045).motor(base),
    };
    for (const auto& result : results) {
        EXPECT_DOUBLE_EQ(result.max_drive_speed_mps(), 4.2);
        EXPECT_DOUBLE_EQ(copy_of(result).ratio(4).wheel_radius(.04).motor(tempo::DcMotor::cim()).max_drive_speed_mps(), 4.2);
        EXPECT_DOUBLE_EQ(result.drive_motor().stall_torque_nm, base.stall_torque_nm * 5);
        EXPECT_EQ(result.drive_motor_count(), 2);
    }
}

TEST(ModuleOverrides, AModuleFromNothingNeedsItsFourSettingsWhenRead) {
    const auto motor = tempo::DcMotor::neo();
    const auto refused = [](const tempo::ModuleConfigs& module, const std::string& missing) {
        try {
            (void)module.max_drive_speed_mps();
            ADD_FAILURE() << "a module missing " << missing << " resolved";
        } catch (const std::invalid_argument& error) {
            EXPECT_EQ(tempo_test::config_refusal("moduleIncomplete", {{"missing", missing}}),
                      error.what());
        }
    };
    refused(tempo::ModuleConfigs{}.motor(motor).ratio(6).stator_current_limit(60), "wheel_radius");
    refused(tempo::ModuleConfigs{}.wheel_radius(.05).ratio(6).stator_current_limit(60), "motor");
    refused(tempo::ModuleConfigs{}.wheel_radius(.05).motor(motor).stator_current_limit(60), "ratio");
    refused(tempo::ModuleConfigs{}.wheel_radius(.05).motor(motor).ratio(6), "stator_current_limit");
    refused(tempo::ModuleConfigs{}.wheel_radius(.05).motor(motor), "ratio, stator_current_limit");
    refused(tempo::ModuleConfigs{}, "wheel_radius, motor, ratio, stator_current_limit");
    // a bad value is refused on its own call, before anything is read
    EXPECT_THROW(tempo::ModuleConfigs{}.ratio(0), std::invalid_argument);

    // the rest have defaults: the speed is estimated, the grip is the unmeasured
    // default and there is one motor
    const auto module = tempo::ModuleConfigs{}.wheel_radius(.05).motor(motor).ratio(6)
                            .stator_current_limit(60);
    EXPECT_DOUBLE_EQ(module.max_drive_speed_mps(), motor.free_speed_rad_per_s / 6 * .05);
    EXPECT_DOUBLE_EQ(module.wheel_cof(), 1.0);
    EXPECT_EQ(module.drive_motor_count(), 1);
    EXPECT_EQ(module.supply_current_limit_a(), std::nullopt);
}

TEST(ModuleOverrides, RejectsInvalidValuesAndFactoryRatios) {
    auto preset = override_preset();
    for (double value : {0.0, -1.0, std::numeric_limits<double>::quiet_NaN(),
                         std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity()}) {
        EXPECT_THROW(copy_of(preset).cof(value), std::invalid_argument);
        EXPECT_THROW(copy_of(preset).wheel_radius(value), std::invalid_argument);
        EXPECT_THROW(copy_of(preset).ratio(value), std::invalid_argument);
        EXPECT_THROW(copy_of(preset).top_speed(value), std::invalid_argument);
        EXPECT_THROW(copy_of(preset).stator_current_limit(value), std::invalid_argument);
        EXPECT_THROW(geared(.05, 4.3, 1.1,
                     tempo::DcMotor::neo(), value, 60), std::invalid_argument);
    }
    EXPECT_THROW(copy_of(preset).motor_count(0), std::invalid_argument);
    EXPECT_THROW(copy_of(preset).motor_count(-1), std::invalid_argument);
    EXPECT_THROW(copy_of(preset).tread(static_cast<tempo::WheelTread>(-1)), std::invalid_argument);
    EXPECT_THROW(tempo::wheel_tread_cof(static_cast<tempo::WheelTread>(-1)), std::invalid_argument);
}

TEST(ModuleOverrides, FinalOverridesReachDerivedLimitsAndBuiltConfig) {
    auto module = override_preset().tread(tempo::WheelTread::SpikeGrip).stator_current_limit(150).motor_count(2);
    auto limits = module.derive_constraints(55);
    EXPECT_DOUBLE_EQ(limits.max_acceleration_mps2, 1.6 * 9.81);
    EXPECT_DOUBLE_EQ(limits.max_centripetal_mps2, 1.6 * 9.81);
    auto torque_limited = copy_of(module).stator_current_limit(10).derive_constraints(55);
    EXPECT_LT(torque_limited.max_acceleration_mps2, limits.max_acceleration_mps2);
    EXPECT_DOUBLE_EQ(torque_limited.max_centripetal_mps2, limits.max_centripetal_mps2);
    auto cfg = tempo::detail::resolve(on_modules(module, 55)
        .with_module_offsets({{.3, .3}, {.3, -.3}, {-.3, .3}, {-.3, -.3}})
        .with_footprint(tempo::RobotFootprint::square(.8)));
    ASSERT_TRUE(cfg.module_config.has_value());
    EXPECT_DOUBLE_EQ(cfg.module_config->wheel_cof(), 1.6);
    EXPECT_EQ(cfg.constraints, limits);
}

// 2.76 N m of loss at 5.45 m/s, of which a launch from rest pays the static 15%
constexpr double kFullAcceleration = (11.955367213114753 - 0.15 * 2.760371914875326) * 4 / 0.048 / 100;

TEST(DrivetrainLossCalibration, MeasuredTopSpeedDeterminesNetAcceleration) {
    auto motor = tempo::DcMotor::kraken_x60().with_reduction(5.143);
    auto module = pre_geared(0.048, 5.45, 1.2, motor, 120);
    auto limits = module.derive_constraints(100, 4);
    EXPECT_NEAR(module.drive_wheel_torque_nm(), 11.955367213114753, 1e-12);
    EXPECT_NEAR(limits.max_acceleration_mps2, kFullAcceleration, 1e-7);
    EXPECT_NEAR(limits.max_centripetal_mps2, 11.772, 1e-12);
    auto slower = pre_geared(0.048, 5.0, 1.2, motor, 120);
    EXPECT_LT(slower.derive_constraints(100, 4).max_acceleration_mps2, limits.max_acceleration_mps2);
    auto two = pre_geared(0.048, 5.45, 1.2, motor, 120, 2);
    EXPECT_EQ(two.derive_constraints(100, 2), limits);
    auto side = tempo::detail::DifferentialSideModel{motor, 2, 0.048, 120};
    auto tank = tempo::detail::DifferentialModel(side, side, 5.45, 0.6, 1.2);
    EXPECT_EQ(tank.derive_constraints(100), limits);
}

TEST(DrivetrainLossCalibration, PresetsKeepPhysicalLossAndSeparatePathCaps) {
    auto motor = tempo::DcMotor::kraken_x60().with_reduction(5.143);
    tempo::detail::RobotConfig swerve;
    swerve.module_config = tempo::detail::module_model(pre_geared(0.048, 5.45, 1.2, motor, 120));
    swerve.module_offsets_m = {{0.3, 0.3}, {0.3, -0.3}, {-0.3, 0.3}, {-0.3, -0.3}};
    swerve.robot_mass_kg = 100;
    swerve.constraints = swerve.module_config->derive_constraints(100, 4);
    tempo::detail::RobotConfig tank;
    auto side = tempo::detail::DifferentialSideModel{motor, 2, 0.048, 120};
    tank.differential_config = tempo::detail::DifferentialModel(side, side, 5.45, 0.6, 1.2);
    tank.robot_mass_kg = 100;
    tank.constraints = tank.differential_config->derive_constraints(100);
    // Full and Careful budget current; Half and Crawl take shares of Full.
    const std::array levels = {tempo::Speed::Full, tempo::Speed::Careful, tempo::Speed::Half, tempo::Speed::Crawl};
    const std::array fractions = {1.0, 0.85, 1.0, 1.0};
    const std::array shares = {1.0, 1.0, 0.50, 0.25};
    for (size_t i = 0; i < levels.size(); ++i) {
        const double net_torque = 11.955367213114753 * fractions[i] - 0.15 * 2.760371914875326;
        auto expected = net_torque * 4 / 0.048 / 100 * shares[i];
        auto limits = tempo::speed_of(levels[i], swerve);
        EXPECT_NEAR(limits.max_acceleration_mps2, expected, 1e-7);
        EXPECT_EQ(tempo::speed_of(levels[i], tank), limits);
    }
    swerve.constraints.max_velocity_mps = 3;
    EXPECT_NEAR(tempo::speed_of(tempo::Speed::Full, swerve).max_acceleration_mps2, kFullAcceleration, 1e-7);
    EXPECT_EQ(tempo::speed_of(tempo::Speed::Full, swerve).max_velocity_mps, 3);
    swerve.module_config = tempo::detail::module_model(pre_geared(0.048, 5.45, 1.2, motor, 40));
    swerve.constraints = swerve.module_config->derive_constraints(100, 4);
    EXPECT_GT(tempo::speed_of(tempo::Speed::Crawl, swerve).max_acceleration_mps2, 0);
    EXPECT_EQ(tempo::detail::net_drive_wheel_torque_nm(motor, 40, 1, 5.45, 0.048, 0.5), 0);
    // 27.71 A of inferred loss: Careful's 85% of a 32 A limit does not clear it.
    swerve.module_config = tempo::detail::module_model(pre_geared(0.048, 5.45, 1.2, motor, 32));
    swerve.constraints = swerve.module_config->derive_constraints(100, 4);
    EXPECT_GT(tempo::speed_of(tempo::Speed::Crawl, swerve).max_acceleration_mps2, 0);
    EXPECT_THROW(tempo::speed_of(tempo::Speed::Careful, swerve), std::invalid_argument);
    auto invalid = pre_geared(0.048, 5.45, 1.2, motor, 10);
    EXPECT_THROW(invalid.derive_constraints(100, 4), std::invalid_argument);
}

TEST(DrivetrainLossCalibration, MotorFamiliesUseElectricalLossAtMeasuredSpeed) {
    const std::array motors = {tempo::DcMotor::kraken_x60(), tempo::DcMotor::kraken_x60_foc(),
        tempo::DcMotor::falcon500(), tempo::DcMotor::falcon500_foc(), tempo::DcMotor::neo(),
        tempo::DcMotor::neo_vortex(), tempo::DcMotor::cim(), tempo::DcMotor::mini_cim()};
    for (const auto& base : motors) {
        const auto motor = base.with_reduction(5.143);
        const double speed = motor.free_speed_rad_per_s * 0.048;
        const double current = motor.stall_current_a * 0.4;
        EXPECT_NEAR(tempo::detail::net_drive_wheel_torque_nm(motor, current, 1, speed, 0.048, 1),
            motor.torque(current - 0.15 * motor.free_current_a), 1e-10);
        EXPECT_NEAR(tempo::detail::net_drive_wheel_torque_nm(motor, current, 1, speed * 1.1, 0.048, 1),
            motor.torque(current), 1e-10);
    }
}

TEST(DrivetrainLossCalibration, CustomNominalVoltageUsesTwelveVoltCurrentBudget) {
    const auto motor = tempo::DcMotor{24, 2, 100, 1, 600};
    const double no_load_speed_at_12v = 600.0 / (24.0 - 0.24) * 12 * 0.05;
    EXPECT_NEAR(tempo::detail::drive_wheel_torque_nm(motor, 80, 1), 1.6, 1e-12);
    EXPECT_NEAR(tempo::detail::net_drive_wheel_torque_nm(motor, 80, 1,
        no_load_speed_at_12v, 0.05, 1), 1.0, 1e-12);
    EXPECT_NEAR(tempo::detail::net_drive_wheel_torque_nm(motor, 80, 1,
        no_load_speed_at_12v, 0.05, 0.5), 0.8, 1e-12);
}

TEST(DrivetrainLimitMath, EqualPeaksAreGripLimited) {
    auto full = geared(
        0.0508, 5.86, 1.2, tempo::DcMotor::kraken_x60_foc(), 5.27, 120);
    auto low = geared(
        0.0508, 5.86, 1.2, tempo::DcMotor::kraken_x60_foc(), 5.27, 20);
    auto limits = full.derive_constraints(61.23496995, 4);
    auto low_limits = low.derive_constraints(61.23496995, 4);
    EXPECT_NEAR(limits.max_acceleration_mps2, 11.772, 1e-10);
    EXPECT_NEAR(limits.max_centripetal_mps2, 11.772, 1e-10);
    EXPECT_NEAR(low_limits.max_acceleration_mps2,
        4 * (9.37 / 483) * (20 - 0.15 * 1.5701837723119518) * 5.27 / 0.0508 / 61.23496995, 1e-10);
    EXPECT_EQ(low_limits.max_centripetal_mps2, limits.max_centripetal_mps2);
}

TEST(DrivetrainLimitMath, AvailableTorqueCannotExceedNominalStallTorque) {
    auto motor = tempo::DcMotor::neo().with_reduction(6);
    auto module = pre_geared(0.05, 4, 1.2, motor, 200, 2);
    auto side = tempo::detail::DifferentialSideModel{motor, 2, 0.05, 200};
    EXPECT_NEAR(module.drive_wheel_torque_nm(), 2 * 2.6 * 6, 1e-10);
    EXPECT_NEAR(side.tractive_force_n(), 2 * 2.6 * 6 / 0.05, 1e-10);
}

TEST(DrivetrainLimitMath, EveryPresetBudgetsCurrentBeforeStallCap) {
    // Full and Careful budget current and grip; Half and Crawl take shares of Full.
    const std::array speeds = {tempo::Speed::Full, tempo::Speed::Careful, tempo::Speed::Half, tempo::Speed::Crawl};
    const std::array motor_budgets = {1.0, 0.85, 1.0, 1.0};
    const std::array grip_budgets = {1.0, 0.90, 1.0, 1.0};
    const std::array shares = {1.0, 1.0, 0.50, 0.25};
    for (double current : {10, 80, 105, 120, 200, 400}) {
        auto motor = tempo::DcMotor::neo().with_reduction(6);
        const double rated_speed = motor.free_speed_rad_per_s * 0.05;
        auto module = pre_geared(0.05, rated_speed, 1.2, motor, current);
        tempo::detail::RobotConfig swerve;
        swerve.module_config = tempo::detail::module_model(module);
        swerve.module_offsets_m = {{0.3, 0.3}, {0.3, -0.3}, {-0.3, 0.3}, {-0.3, -0.3}};
        swerve.robot_mass_kg = 200;
        swerve.constraints = module.derive_constraints(200, 4);
        auto side = tempo::detail::DifferentialSideModel{motor, 2, 0.05, current};
        tempo::detail::RobotConfig tank;
        tank.differential_config = tempo::detail::DifferentialModel(side, side, rated_speed, 0.6, 1.2);
        tank.robot_mass_kg = 200;
        tank.constraints = tank.differential_config->derive_constraints(200);
        for (size_t i = 0; i < speeds.size(); ++i) {
            const double force = 4 * (2.6 / 105) * (std::min(current * motor_budgets[i], 105.0) - 0.15 * 1.8) * 6 / 0.05;
            const double lateral = 1.2 * 9.81 * grip_budgets[i];
            for (const auto& config : {swerve, tank}) {
                auto limits = tempo::speed_of(speeds[i], config);
                EXPECT_NEAR(limits.max_acceleration_mps2, std::min(force / 200, lateral) * shares[i], 1e-10);
                EXPECT_NEAR(limits.max_centripetal_mps2, lateral * shares[i], 1e-10);
            }
        }
    }
}

TEST(DrivetrainLimitMath, InvalidHardwareAndDerivationInputsAreRejected) {
    auto motor = tempo::DcMotor::neo().with_reduction(6);
    auto module = pre_geared(0.05, 4, 1.2, motor, 40);
    for (double invalid : {0.0, -1.0, std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()}) {
        EXPECT_THROW(pre_geared(invalid, 4, 1.2, motor, 40), std::invalid_argument);
        EXPECT_THROW(pre_geared(0.05, invalid, 1.2, motor, 40), std::invalid_argument);
        EXPECT_THROW(pre_geared(0.05, 4, invalid, motor, 40), std::invalid_argument);
        EXPECT_THROW(pre_geared(0.05, 4, 1.2, motor, invalid), std::invalid_argument);
        EXPECT_THROW(module.derive_constraints(invalid, 4), std::invalid_argument);
    }
    EXPECT_THROW(module.derive_constraints(55, 0), std::invalid_argument);
    EXPECT_THROW(module.derive_constraints(55, -1), std::invalid_argument);
}

TEST(HardwareSpeed, DerivesCurrentAndGripBudgets) {
    auto config = [](double mass, double current) {
        auto module = geared(
            0.0508, 5.5, 1.1, tempo::DcMotor::kraken_x60_foc(), 6.75, current);
        tempo::detail::RobotConfig cfg;
        cfg.module_config = tempo::detail::module_model(module);
        cfg.module_offsets_m = {{0.3, 0.3}, {0.3, -0.3}, {-0.3, 0.3}, {-0.3, -0.3}};
        cfg.robot_mass_kg = mass;
        cfg.constraints = module.derive_constraints(mass, 4);
        return cfg;
    };
    auto robot = config(55, 80);
    const auto full = tempo::speed_of(tempo::Speed::Full, robot);
    EXPECT_EQ(full, robot.constraints);
    auto careful = tempo::speed_of(tempo::Speed::Careful, robot);
    EXPECT_NEAR(careful.max_velocity_mps, 5.225, 1e-9);
    EXPECT_NEAR(careful.max_acceleration_mps2, 9.7119, 1e-9);
    EXPECT_NEAR(careful.max_centripetal_mps2, 9.7119, 1e-9);
    for (auto [level, share] : {std::pair{tempo::Speed::Half, 0.50}, std::pair{tempo::Speed::Crawl, 0.25}}) {
        const auto resolved = tempo::speed_of(level, robot);
        EXPECT_NEAR(resolved.max_velocity_mps, full.max_velocity_mps * share, 1e-12);
        EXPECT_NEAR(resolved.max_acceleration_mps2, full.max_acceleration_mps2 * share, 1e-12);
        EXPECT_NEAR(resolved.max_centripetal_mps2, full.max_centripetal_mps2 * share, 1e-12);
    }
    auto weak = config(55, 10);
    auto careful_weak = tempo::speed_of(tempo::Speed::Careful, weak);
    EXPECT_NEAR(careful_weak.max_acceleration_mps2, weak.constraints.max_acceleration_mps2 * 0.85, 1e-9);
    EXPECT_NEAR(tempo::speed_of(tempo::Speed::Careful, config(110, 10)).max_acceleration_mps2,
                careful_weak.max_acceleration_mps2 / 2, 1e-9);
    robot.constraints = {2, 3, 4, 0.4, 0.5, 7};
    EXPECT_EQ(tempo::speed_of(tempo::Speed::Careful, robot), robot.constraints);
}

// canonical example shared with the Java/Python parity tests: Kraken X60 FOC,
// SDS MK4i L2 (6.75:1), 2-inch wheel, 5.5 m/s, Colson COF 1.1, 60 A limit, 55 kg.
// expected values produced by the Python wrapper (which uses WPILib's DCMotor),
// so this proves the C++ port matches bit-for-bit.

TEST(ModuleConfigs, MatchesJavaPythonDerivedConstraints) {
    auto module = geared(
        0.0508, 5.5, 1.1, tempo::DcMotor::kraken_x60_foc(), 6.75, 60.0, 1);

    EXPECT_NEAR(module.drive_wheel_torque_nm(), 7.856832298136646, 1e-9);

    auto c = module.derive_constraints(55.0, 4);
    EXPECT_NEAR(c.max_velocity_mps, 5.5, 1e-9);
    EXPECT_NEAR(c.max_acceleration_mps2, 10.791, 1e-9);
    EXPECT_NEAR(c.max_centripetal_mps2, 10.791, 1e-9);
}

TEST(ModuleConfigs, TorqueScalesWithReduction) {
    auto base = tempo::DcMotor::kraken_x60_foc();
    EXPECT_NEAR(base.with_reduction(6.75).torque(60.0), base.torque(60.0) * 6.75, 1e-9);
}

TEST(ModuleConfigs, FrictionLimitGovernsWhenTorqueIsHigh) {
    // a huge current limit makes torque-accel exceed friction-accel, so the
    // friction limit (COF * g) governs max acceleration.
    auto module = geared(
        0.0508, 5.5, 1.1, tempo::DcMotor::kraken_x60_foc(), 6.75, 1000.0, 1);
    auto c = module.derive_constraints(55.0, 4);
    EXPECT_NEAR(c.max_acceleration_mps2, 1.1 * 9.81, 1e-9);
}

TEST(ModuleConfigs, DerivesConservativePositiveFeedforwardLead) {
    // A Kraken swerve gets a small physics-seeded lead, never above the 50 ms cap.
    auto module = geared(
        0.0508, 5.5, 1.1, tempo::DcMotor::kraken_x60_foc(), 6.75, 60.0, 1);
    double lead = module.derive_feedforward_latency(55.0, 4);
    EXPECT_GT(lead, 0.0);
    EXPECT_LE(lead, 0.05);
}

TEST(ModuleConfigs, HeavierRobotGetsMoreLead) {
    auto module = geared(
        0.0508, 5.5, 1.1, tempo::DcMotor::kraken_x60_foc(), 6.75, 60.0, 1);
    EXPECT_GE(module.derive_feedforward_latency(70.0, 4),
              module.derive_feedforward_latency(40.0, 4));
}

TEST(ModuleConfigs, RejectsBadInputs) {
    EXPECT_THROW(pre_geared(0.0, 5.5, 1.1, tempo::DcMotor::neo(), 60.0, 1),
                 std::invalid_argument);
    EXPECT_THROW(pre_geared(0.0508, 5.5, 1.1, tempo::DcMotor::neo(), 60.0, 0),
                 std::invalid_argument);
}

TEST(TempoConfigChain, DerivesConstraintsFromModule) {
    auto cfg = tempo::detail::resolve(
        on_four_modules(geared(0.0508, 5.5, 1.1, tempo::DcMotor::kraken_x60_foc(), 6.75, 60.0), 55.0)
            .with_footprint(kCircle(0.4)));
    EXPECT_NEAR(cfg.constraints.max_velocity_mps, 5.5, 1e-9);
    EXPECT_NEAR(cfg.constraints.max_acceleration_mps2, 10.791, 1e-9);
    EXPECT_NEAR(cfg.constraints.max_centripetal_mps2, 10.791, 1e-9);
    EXPECT_DOUBLE_EQ(cfg.robot_radius_m, 0.4);
    // Untouched fields keep the defaults.
    EXPECT_DOUBLE_EQ(cfg.default_translation_tolerance_m, 0.05);
}

TEST(TempoConfigChain, ModuleSeedsFollowerLatencyAndAStatedLagOverrides) {
    auto module = geared(
        0.0508, 5.5, 1.1, tempo::DcMotor::kraken_x60_foc(), 6.75, 60.0, 1);
    const auto base = on_four_modules(module, 55.0).with_footprint(kCircle(0.4));

    // no stated lag -> seeded from the module's physics.
    const auto derived = tempo::detail::resolve(base);
    EXPECT_NEAR(derived.follower_latency_s, module.derive_feedforward_latency(55.0, 4), 1e-12);
    EXPECT_GT(derived.follower_latency_s, 0.0);

    // a stated value wins.
    auto stated = base;
    const auto explicit_cfg = tempo::detail::resolve(stated.with_lag(0.012));
    EXPECT_DOUBLE_EQ(explicit_cfg.follower_latency_s, 0.012);

    // only the derived latency is an estimate a route replaces with the lag it measures:
    // a stated one and a calibrated lag are kept
    auto lagged = base;
    const auto calibrated = tempo::detail::resolve(lagged.with_measured(tempo::MeasuredConfigs{}.lag(0.045)));
    auto timed = base;
    const auto no_lag = tempo::detail::resolve(timed.with_measured(tempo::MeasuredConfigs{}.max_velocity(4.0)));
    EXPECT_DOUBLE_EQ(calibrated.follower_latency_s, 0.045);
    EXPECT_TRUE(derived.follower_latency_estimated);
    EXPECT_TRUE(no_lag.follower_latency_estimated);
    EXPECT_FALSE(explicit_cfg.follower_latency_estimated);
    EXPECT_FALSE(calibrated.follower_latency_estimated);

    // only a latency taken from the measured lag is calibrated, which is what leads a swerve's
    // direction by the measured steering lag. A stated latency is not, even one equal to the
    // calibrated lag
    EXPECT_TRUE(calibrated.follower_latency_calibrated);
    EXPECT_FALSE(derived.follower_latency_calibrated);
    EXPECT_FALSE(explicit_cfg.follower_latency_calibrated);
    EXPECT_FALSE(no_lag.follower_latency_calibrated);
    const auto two_lags = tempo::MeasuredConfigs{}.lag(0.045).steering_lag(0.030);
    auto alike = base;
    const auto stated_alike = tempo::detail::resolve(alike.with_lag(0.045).with_measured(two_lags));
    auto measured = base;
    const auto calibrated_two = tempo::detail::resolve(measured.with_measured(two_lags));
    EXPECT_DOUBLE_EQ(stated_alike.follower_latency_s, calibrated_two.follower_latency_s);
    EXPECT_FALSE(stated_alike.follower_latency_calibrated);
    EXPECT_TRUE(calibrated_two.follower_latency_calibrated);
}

TEST(TempoConfigChain, ExplicitConstraintsAndOverrides) {
    const auto cfg = tempo::detail::resolve(
        tempo::TempoConfig{}
            .with_mecanum(tempo::MecanumConfigs{})
            .with_limits(tempo::LimitsConfigs::of(tempo::TrajectoryConstraints{4.0, 3.0, 5.0, 0.0, 0.0}))
            .with_footprint(kCircle(0.46))
            .with_tolerance(0.1, 0.2));
    EXPECT_DOUBLE_EQ(cfg.constraints.max_velocity_mps, 4.0);
    EXPECT_DOUBLE_EQ(cfg.default_translation_tolerance_m, 0.1);
    EXPECT_DOUBLE_EQ(cfg.default_rotation_tolerance_rad, 0.2);
}

TEST(TempoConfigChain, MecanumAngularOverridesPreserveOtherLimits) {
    const tempo::TrajectoryConstraints original{4.0, 3.0, 5.0, 0.2, 0.3, 6.0, 1.2, 2.4};
    auto limits = tempo::LimitsConfigs::of(original);
    const auto constraints_of = [](const tempo::LimitsConfigs& given) {
        return tempo::detail::resolve(tempo::TempoConfig{}
                                          .with_mecanum(tempo::MecanumConfigs{})
                                          .with_limits(given)
                                          .with_footprint(kCircle(0.46)))
            .constraints;
    };
    limits.max_angular_acceleration(0.7);
    auto expected = original;
    expected.max_angular_acceleration_rad_s2 = 0.7;
    EXPECT_EQ(constraints_of(limits), expected);
    limits.max_angular_velocity(0.0);
    expected.max_angular_velocity_rad_s = 0.0;
    EXPECT_EQ(constraints_of(limits), expected);
    EXPECT_DOUBLE_EQ(original.max_angular_velocity_rad_s, 1.2);
    EXPECT_DOUBLE_EQ(original.max_angular_acceleration_rad_s2, 2.4);
    const auto resolved = constraints_of(tempo::LimitsConfigs{}.max_velocity(4.0)
                                             .max_acceleration(3.0).max_centripetal(5.0)
                                             .max_angular_velocity(1.2).max_angular_acceleration(2.4));
    EXPECT_DOUBLE_EQ(resolved.max_velocity_mps, 4.0);
    EXPECT_DOUBLE_EQ(resolved.max_angular_velocity_rad_s, 1.2);
    EXPECT_DOUBLE_EQ(resolved.max_angular_acceleration_rad_s2, 2.4);
    for (double invalid : {-1.0, std::nan("")}) {
        EXPECT_THROW(limits.max_angular_velocity(invalid), std::invalid_argument);
        EXPECT_THROW(limits.max_angular_acceleration(invalid), std::invalid_argument);
    }
    // an infinite cap has no channel to land in on mecanum, so resolving refuses it
    const double inf = std::numeric_limits<double>::infinity();
    EXPECT_THROW((void)constraints_of(tempo::LimitsConfigs::of(original).max_angular_velocity(inf)),
                 std::invalid_argument);
    EXPECT_THROW((void)constraints_of(tempo::LimitsConfigs::of(original).max_angular_acceleration(inf)),
                 std::invalid_argument);
}

class TempoConfigApplyTest : public ::testing::Test {
protected:
    void SetUp() override { tempo::Tempo::reset_for_testing(); }
    void TearDown() override { tempo::Tempo::reset_for_testing(); }
};

TEST_F(TempoConfigApplyTest, ConstConfigRegistersOnlyOnApplyAndRetainsValues) {
    const auto module = override_preset().cof(1.8).stator_current_limit(80);
    const std::vector<std::array<double, 2>> offsets = {
        {0.3, 0.25}, {0.3, -0.25}, {-0.3, 0.25}, {-0.3, -0.25}};
    const auto config = on_modules(module, 55)
        .with_module_offsets(offsets)
        .with_frame(0.6, 0.7)
        .with_bumpers(tempo::BumperConfigs{}.thickness(0.08))
        .with_limits(tempo::LimitsConfigs::of(tempo::TrajectoryConstraints{4.2, 7.1, 9.3, 0, 0}))
        .with_planning(tempo::PlanningConfigs{}.preplan_ahead(3))
        .with_tolerance(0.03, 0.04);

    EXPECT_FALSE(tempo::Tempo::is_ready());
    const auto built = tempo::detail::resolve(config);
    EXPECT_FALSE(tempo::Tempo::is_ready());
    EXPECT_THROW(tempo::Tempo::config(), std::logic_error);

    tempo::Tempo::configure(config);

    ASSERT_TRUE(tempo::Tempo::is_ready());
    const auto& applied = tempo::Tempo::config();
    EXPECT_DOUBLE_EQ(applied.constraints.max_velocity_mps, 4.2);
    EXPECT_DOUBLE_EQ(applied.constraints.max_acceleration_mps2, 7.1);
    EXPECT_DOUBLE_EQ(applied.constraints.max_centripetal_mps2, 9.3);
    EXPECT_DOUBLE_EQ(applied.default_translation_tolerance_m, 0.03);
    EXPECT_DOUBLE_EQ(applied.default_rotation_tolerance_rad, 0.04);
    EXPECT_EQ(applied.preplan_ahead, 3);
    EXPECT_DOUBLE_EQ(applied.robot_radius_m, built.robot_radius_m);
    EXPECT_EQ(applied.footprint_vertices.size(), built.footprint_vertices.size());
    EXPECT_DOUBLE_EQ(applied.robot_mass_kg, 55);
    EXPECT_EQ(applied.module_offsets_m, offsets);
    ASSERT_TRUE(applied.module_config.has_value());
    EXPECT_DOUBLE_EQ(applied.module_config->wheel_cof(), 1.8);
    EXPECT_DOUBLE_EQ(applied.module_config->drive_current_limit_a(), 80);

    tempo::Tempo::reset_for_testing();
    tempo::Tempo::configure(config);
    EXPECT_DOUBLE_EQ(tempo::Tempo::config().constraints.max_velocity_mps, 4.2);
    EXPECT_EQ(tempo::Tempo::config().module_offsets_m, offsets);
    EXPECT_EQ(tempo::detail::resolve(config).preplan_ahead, 3);
}

struct DriveWithStaticConfig {
    inline static const tempo::TempoConfig config =
        tempo::TempoConfig{}
            .with_mecanum(tempo::MecanumConfigs{})
            .with_limits(tempo::LimitsConfigs::of(tempo::TrajectoryConstraints{4.1, 6.2, 8.3, 0, 0}))
            .with_footprint(tempo::RobotFootprint::circle(0.46));

    DriveWithStaticConfig() { tempo::Tempo::configure(config); }
};

TEST_F(TempoConfigApplyTest, StaticConfigRegistersWhenConstructorAppliesIt) {
    EXPECT_FALSE(tempo::Tempo::is_ready());
    EXPECT_DOUBLE_EQ(tempo::detail::resolve(DriveWithStaticConfig::config).constraints.max_velocity_mps, 4.1);
    EXPECT_FALSE(tempo::Tempo::is_ready());

    const DriveWithStaticConfig drive;

    EXPECT_TRUE(tempo::Tempo::is_ready());
    EXPECT_DOUBLE_EQ(tempo::Tempo::config().constraints.max_velocity_mps, 4.1);
}

TEST(TempoConfigChain, ThrowsWithoutConstraintsOrModule) {
    // Mecanum has no modules to derive limits from; without limits resolving throws.
    EXPECT_THROW((void)tempo::detail::resolve(tempo::TempoConfig{}
                                                  .with_mecanum(tempo::MecanumConfigs{})
                                                  .with_footprint(kCircle(0.4))),
                 std::logic_error);
}

tempo::detail::DifferentialSideModel tank_side(int motor_count = 2) {
    return tempo::detail::DifferentialSideModel{
        tempo::DcMotor::kraken_x60_foc().with_reduction(8.0),
        motor_count,
        0.0762,
        60.0,
    };
}

/// the tank `tank_side` describes, written with the public settings.
tempo::TankConfigs tank_configs() {
    const auto side = side_of(tempo::DcMotor::kraken_x60_foc().with_reduction(8.0), 2, 0.0762, 60.0);
    return tempo::TankConfigs{}.left(side).right(side).top_speed(5.5).track_width(0.62);
}

TEST(TankConfigs, SetsTypeTrackAndConstraints) {
    auto tank = tempo::detail::DifferentialModel(tank_side(), tank_side(), 5.5, 0.62);
    auto cfg = tempo::detail::resolve(tempo::TempoConfig{}
                                          .with_tank(tank_configs())
                                          .with_mass(54.0)
                                          .with_footprint(kCircle(0.4)));

    EXPECT_TRUE(cfg.is_differential());
    EXPECT_NEAR(cfg.track_width_m, 0.62, 1e-9);
    EXPECT_NEAR(cfg.constraints.max_velocity_mps, 5.5, 1e-9);
    // differential physics also seeds the follower feedforward lead.
    EXPECT_NEAR(cfg.follower_latency_s, tank.derive_feedforward_latency(54.0), 1e-12);
    EXPECT_GT(cfg.follower_latency_s, 0.0);
}

TEST(TankConfigs, EachSettingRejectsABadValueOnItsOwnCall) {
    tempo::TankSideConfigs side;
    for (const double bad : {0.0, -1.0, std::nan(""), std::numeric_limits<double>::infinity()}) {
        EXPECT_THROW(side.wheel_radius(bad), std::invalid_argument);
        EXPECT_THROW(side.stator_current_limit(bad), std::invalid_argument);
        EXPECT_THROW(side.ratio(bad), std::invalid_argument);
        tempo::TankConfigs tank;
        EXPECT_THROW(tank.top_speed(bad), std::invalid_argument);
        EXPECT_THROW(tank.track_width(bad), std::invalid_argument);
        EXPECT_THROW(tank.cof(bad), std::invalid_argument);
    }
    EXPECT_THROW(side.motor_count(0), std::invalid_argument);
}

TEST(TankConfigs, AMissingSettingIsReportedWhenResolved) {
    const auto whole_side = side_of(tempo::DcMotor::kraken_x60_foc(), 2, 0.0762, 60.0);
    const auto thrown_by = [](const tempo::TankConfigs& tank) -> std::string {
        try {
            (void)tempo::detail::resolve(tempo::TempoConfig{}
                                             .with_tank(tank)
                                             .with_mass(54.0)
                                             .with_footprint(kCircle(0.4)));
            ADD_FAILURE() << "an incomplete tank resolved";
        } catch (const std::invalid_argument& error) {
            return error.what();
        }
        return {};
    };
    const auto refused = [&](const tempo::TankConfigs& tank, const std::string& missing) {
        EXPECT_EQ(tempo_test::config_refusal("tankIncomplete", {{"missing", missing}}),
                  thrown_by(tank));
    };
    refused(tempo::TankConfigs{}.right(whole_side).top_speed(5.0).track_width(0.6), "left");
    refused(tempo::TankConfigs{}.left(whole_side).top_speed(5.0).track_width(0.6), "right");
    refused(tempo::TankConfigs{}.left(whole_side).right(whole_side).track_width(0.6), "top_speed");
    refused(tempo::TankConfigs{}.left(whole_side).right(whole_side).top_speed(5.0), "track_width");
    refused(tempo::TankConfigs{}.top_speed(5.0), "left, right, track_width");
    EXPECT_EQ(tempo_test::config_refusal("tankSideIncomplete",
                                         {{"side", "the left side"}, {"missing", "motor"}}),
              thrown_by(tempo::TankConfigs{}
                            .left(tempo::TankSideConfigs{}.ratio(8.0).wheel_radius(0.07)
                                      .stator_current_limit(60.0))
                            .right(whole_side).top_speed(5.0).track_width(0.6)));
    EXPECT_EQ(tempo_test::config_refusal(
                  "tankSideIncomplete",
                  {{"side", "the right side"},
                   {"missing", "motor, ratio, wheel_radius, stator_current_limit"}}),
              thrown_by(tempo::TankConfigs{}
                            .left(whole_side).right(tempo::TankSideConfigs{})
                            .top_speed(5.0).track_width(0.6)));
}

TEST(TankConfigs, ATankNeedsItsMass) {
    const auto whole_side = side_of(tempo::DcMotor::kraken_x60_foc(), 2, 0.0762, 60.0);
    try {
        (void)tempo::detail::resolve(
            tempo::TempoConfig{}
                .with_tank(tempo::TankConfigs{}.left(whole_side).right(whole_side).top_speed(5.0)
                               .track_width(0.6))
                .with_footprint(kCircle(0.4)));
        ADD_FAILURE() << "a tank with no mass resolved";
    } catch (const std::invalid_argument& error) {
        EXPECT_EQ(tempo_test::config_refusal("tankNoMass"), error.what());
    }
}

TEST(TankConfigs, TheGripDefaultsAndMoreThanFourMotorsIsRefused) {
    const auto two = side_of(tempo::DcMotor::kraken_x60_foc().with_reduction(8.0), 2, 0.0762, 60.0);
    const auto three = side_of(tempo::DcMotor::kraken_x60_foc().with_reduction(8.0), 3, 0.0762, 60.0);
    const auto read = [](const tempo::TankConfigs& tank) {
        return tempo::detail::resolve(tempo::TempoConfig{}.with_tank(tank).with_mass(54.0)
                                          .with_footprint(kCircle(0.4)));
    };
    EXPECT_DOUBLE_EQ(1.1, read(tempo::TankConfigs{}.left(two).right(two).top_speed(5.5)
                               .track_width(0.6)).differential_config->wheel_cof());
    EXPECT_THROW((void)read(tempo::TankConfigs{}.left(two).right(three).top_speed(5.5).track_width(0.6)),
                 std::invalid_argument);
}

TEST(DifferentialModel, RejectsNonfiniteScalars) {
    auto side = tank_side();
    auto nan_radius = tempo::detail::DifferentialSideModel{
        tempo::DcMotor::kraken_x60_foc(), 1, std::nan(""), 60.0};
    auto inf_current = tempo::detail::DifferentialSideModel{
        tempo::DcMotor::kraken_x60_foc(), 1, 0.0762,
        std::numeric_limits<double>::infinity()};
    EXPECT_THROW(nan_radius.validate("side"), std::invalid_argument);
    EXPECT_THROW(inf_current.validate("side"), std::invalid_argument);
    EXPECT_THROW(tempo::detail::DifferentialModel(side, side, std::nan(""), 0.62),
                 std::invalid_argument);
    EXPECT_THROW(tempo::detail::DifferentialModel(
                     side, side, 4.3, std::numeric_limits<double>::infinity()),
                 std::invalid_argument);
    EXPECT_THROW(tempo::detail::DifferentialModel(side, side, 4.3, 0.62).derive_constraints(0.0),
                 std::invalid_argument);
}

} // namespace

// drivetrain entry points and derived replan threshold

TEST(TempoConfigChain, DrivetrainEntryPointsSeedTheType) {
    auto module = geared(
        0.0508, 5.5, 1.1, tempo::DcMotor::kraken_x60_foc(), 6.75, 60.0);
    const auto radius = kCircle(0.9);
    auto limits = tempo::LimitsConfigs::of(tempo::TrajectoryConstraints{});
    const auto sw = tempo::detail::resolve(on_four_modules(module, 55.0).with_footprint(radius));
    const auto me = tempo::detail::resolve(tempo::TempoConfig{}.with_mecanum(tempo::MecanumConfigs{})
                                               .with_limits(limits).with_footprint(radius));
    const auto tk = tempo::detail::resolve(tempo::TempoConfig{}.with_tank(tank_configs())
                                               .with_mass(54.0).with_footprint(radius));

    EXPECT_EQ(tempo::DrivetrainType::Swerve, sw.drivetrain_type);
    EXPECT_EQ(tempo::DrivetrainType::Mecanum, me.drivetrain_type);
    EXPECT_EQ(tempo::DrivetrainType::Differential, tk.drivetrain_type);

    // mecanum heading is free and there is no track width; strafing runs at the default efficiency.
    EXPECT_TRUE(tempo::is_holonomic(me.drivetrain_type));
    EXPECT_FALSE(tempo::is_holonomic(tk.drivetrain_type));
    EXPECT_DOUBLE_EQ(0.0, me.track_width_m);
    ASSERT_TRUE(me.mecanum.has_value());
    EXPECT_EQ(tempo::MecanumConfigs::kDefaultStrafeEfficiency, me.mecanum->strafe_efficiency);
    EXPECT_FALSE(me.mecanum->wheel_offsets_m.has_value());
    EXPECT_FALSE(sw.mecanum.has_value());
    EXPECT_FALSE(tk.mecanum.has_value());
}

TEST(TempoConfigChain, DerivedValuesFollowASettingChangedOnACopy) {
    const auto base = tempo::TempoConfig{}
        .with_mecanum(tempo::MecanumConfigs{})
        .with_limits(tempo::LimitsConfigs::of(tempo::TrajectoryConstraints{}))
        .with_footprint(kCircle(0.1));
    const auto original = tempo::detail::resolve(base);
    // the derived replan threshold, max(3 x tolerance, 0.4 x radius), follows a new tolerance.
    EXPECT_NEAR(0.15, original.replan.tracking_error_threshold_m, 1e-12);
    auto changed = base;
    changed.with_tolerance(0.2, 0.1);
    const auto looser = tempo::detail::resolve(changed);
    EXPECT_DOUBLE_EQ(0.2, looser.default_translation_tolerance_m);
    EXPECT_DOUBLE_EQ(0.1, looser.default_rotation_tolerance_rad);
    EXPECT_NEAR(0.6, looser.replan.tracking_error_threshold_m, 1e-12);
    EXPECT_DOUBLE_EQ(0.05, tempo::detail::resolve(base).default_translation_tolerance_m)
        << "the original is unchanged";

    auto further = changed;
    further.with_obstacle_margin(0.2);
    const auto chained = tempo::detail::resolve(further);
    EXPECT_DOUBLE_EQ(0.2, chained.default_translation_tolerance_m);
    EXPECT_DOUBLE_EQ(0.2, chained.obstacle_margin_m);
    EXPECT_DOUBLE_EQ(0.10, tempo::detail::resolve(changed).obstacle_margin_m);
    auto refused = base;
    EXPECT_THROW(refused.with_tolerance(0.0, 0.1), std::invalid_argument);

    double margin = 0.3;
    auto supplied = base;
    supplied.with_obstacle_margin([&] { return margin; });
    const auto live = tempo::detail::resolve(supplied);
    ASSERT_NE(live.live, nullptr);
    EXPECT_DOUBLE_EQ(0.3, live.obstacle_margin_m);
    margin = 0.4;
    EXPECT_DOUBLE_EQ(0.4, live.live->build(live.live->settings->sample()).obstacle_margin_m);
}

TEST(TempoConfigChain, ReplanThresholdIsDerivedAndSensitivityScalesIt) {
    // how far off is "far enough" depends on how precisely this robot must arrive and how big it
    // is, not on a constant. Mirrors the Java and Python assertions exactly.
    auto at = [](double r, const tempo::ReplanningConfigs& replanning) {
        return tempo::detail::resolve(tempo::TempoConfig{}
                                          .with_mecanum(tempo::MecanumConfigs{})
                                          .with_limits(tempo::LimitsConfigs::of(tempo::TrajectoryConstraints{}))
                                          .with_footprint(kCircle(r))
                                          .with_replanning(replanning));
    };
    const tempo::ReplanningConfigs standard;
    double big = at(0.90, standard).replan.tracking_error_threshold_m;
    double small = at(0.30, standard).replan.tracking_error_threshold_m;

    EXPECT_GT(big, small);
    EXPECT_NEAR(std::max(3.0 * 0.05, 0.4 * 0.90), big, 1e-9);

    EXPECT_NEAR(big * 0.5,
                at(0.90, copy_of(standard).drift(tempo::Sensitivity::High))
                    .replan.tracking_error_threshold_m, 1e-9);
    EXPECT_NEAR(big * 2.0,
                at(0.90, copy_of(standard).drift(tempo::Sensitivity::Low))
                    .replan.tracking_error_threshold_m, 1e-9);
    EXPECT_NEAR(0.254, at(0.90, copy_of(standard).drift(0.254)).replan.tracking_error_threshold_m, 1e-9);
    EXPECT_NEAR(0.125, at(0.90, copy_of(standard).rate(8.0)).replan.min_interval_s, 1e-9);
    EXPECT_NEAR(0.3, at(0.90, copy_of(standard).blend(0.3)).replan.blend_duration_s, 1e-9);
    EXPECT_TRUE(at(0.90, copy_of(standard).opening_first(true)).replan.async_replan);
    const auto fresh = at(0.90, copy_of(standard).mode(tempo::ReplanMode::NewPath)).replan;
    EXPECT_EQ(tempo::ReplanMode::NewPath, fresh.mode);
    EXPECT_NEAR(big, fresh.tracking_error_threshold_m, 1e-12);
    EXPECT_EQ(tempo::ReplanMode::RejoinPath, at(0.90, standard).replan.mode);
    EXPECT_FALSE(at(0.90, tempo::ReplanningConfigs::off()).replan.enabled);
}

// whole-config rules, read when a config resolves

TEST(TempoConfigChain, MissingDrivetrainAndTwoDrivetrainsThrowWithTheFix) {
    const auto outline = kCircle(0.4);
    try {
        (void)tempo::detail::resolve(tempo::TempoConfig{}.with_footprint(outline));
        ADD_FAILURE() << "a config with no drivetrain resolved";
    } catch (const std::invalid_argument& e) {
        EXPECT_NE(std::string(e.what()).find("drivetrain"), std::string::npos);
    }
    auto module = geared(0.0508, 5.5, 1.1, tempo::DcMotor::kraken_x60_foc(), 6.75, 60.0);
    try {
        (void)tempo::detail::resolve(on_modules(module, 55.0).with_tank(tank_configs())
                                         .with_footprint(outline));
        ADD_FAILURE() << "a config with two drivetrains resolved";
    } catch (const std::invalid_argument& e) {
        EXPECT_NE(std::string(e.what()).find("with_module and with_tank"), std::string::npos);
    }
}

TEST(TempoConfigChain, TankNeedsMass) {
    EXPECT_THROW((void)tempo::detail::resolve(tempo::TempoConfig{}.with_tank(tank_configs())
                                                  .with_footprint(kCircle(0.4))),
                 std::invalid_argument);
}

TEST(TempoConfigChain, LimitsOfKeepTheFullConstraintSet) {
    auto module = geared(0.0508, 5.5, 1.1, tempo::DcMotor::kraken_x60_foc(), 6.75, 60.0);
    tempo::TrajectoryConstraints authored{4.0, 3.0, 5.0, 1.0, 0.5, 6.0};
    const auto cfg = tempo::detail::resolve(on_modules(module, 55.0)
                                                .with_footprint(kCircle(0.4))
                                                .with_limits(tempo::LimitsConfigs::of(authored)));
    EXPECT_DOUBLE_EQ(1.0, cfg.constraints.start_velocity_mps);
    EXPECT_DOUBLE_EQ(0.5, cfg.constraints.end_velocity_mps);
    EXPECT_DOUBLE_EQ(6.0, cfg.constraints.max_steer_rate_radps);
    EXPECT_DOUBLE_EQ(4.0, cfg.constraints.max_velocity_mps);
}

TEST(TempoConfigChain, ASetterOnLimitsOfChangesOnlyItsOwnValue) {
    const tempo::TrajectoryConstraints authored{4.0, 3.0, 5.0, 1.0, 0.5, 6.0, 1.2, 2.4};
    const auto constraints = [](const tempo::LimitsConfigs& limits) {
        return tempo::detail::resolve(tempo::TempoConfig{}
                                          .with_mecanum(tempo::MecanumConfigs{})
                                          .with_footprint(kCircle(0.4))
                                          .with_limits(limits))
            .constraints;
    };
    EXPECT_EQ(constraints(tempo::LimitsConfigs::of(authored)), authored);
    auto expected = authored;
    expected.max_velocity_mps = 2.0;
    EXPECT_EQ(constraints(tempo::LimitsConfigs::of(authored).max_velocity(2.0)), expected);
    expected = authored;
    expected.max_acceleration_mps2 = 2.5;
    EXPECT_EQ(constraints(tempo::LimitsConfigs::of(authored).max_acceleration(2.5)), expected);
    expected = authored;
    expected.max_centripetal_mps2 = 3.5;
    EXPECT_EQ(constraints(tempo::LimitsConfigs::of(authored).max_centripetal(3.5)), expected);
}

TEST(TempoConfigChain, AngularLimitsWriteEachDrivetrainsOwnChannel) {
    const tempo::TrajectoryConstraints authored{4.0, 3.0, 5.0, 0.0, 0.0, 0.0, 1.2, 2.4};
    auto module = geared(0.0508, 5.5, 1.1, tempo::DcMotor::kraken_x60_foc(), 6.75, 60.0);
    const auto swerve = on_four_modules(module, 55.0).with_footprint(kCircle(0.4));

    // on swerve the setters write the robot-wide cap
    const auto stated = tempo::detail::resolve(
        tempo::TempoConfig(swerve).with_limits(tempo::LimitsConfigs{}.max_velocity(3.0)
                                                   .max_angular_velocity(8.0)
                                                   .max_angular_acceleration(20.0)));
    EXPECT_DOUBLE_EQ(8.0, stated.max_angular_velocity_rad_s);
    EXPECT_DOUBLE_EQ(20.0, stated.max_angular_acceleration_rad_s2);
    EXPECT_DOUBLE_EQ(0.0, stated.constraints.max_angular_velocity_rad_s);
    EXPECT_DOUBLE_EQ(0.0, stated.constraints.max_angular_acceleration_rad_s2);

    // angular values inside a whole constraint set stay there
    const auto whole = tempo::detail::resolve(
        tempo::TempoConfig(swerve).with_limits(tempo::LimitsConfigs::of(authored)));
    EXPECT_DOUBLE_EQ(1.2, whole.constraints.max_angular_velocity_rad_s);
    EXPECT_DOUBLE_EQ(2.4, whole.constraints.max_angular_acceleration_rad_s2);
    EXPECT_DOUBLE_EQ(0.0, whole.max_angular_velocity_rad_s);
    EXPECT_DOUBLE_EQ(0.0, whole.max_angular_acceleration_rad_s2);

    // until a setter names that limit, which then writes the robot-wide cap
    const auto named = tempo::detail::resolve(
        tempo::TempoConfig(swerve).with_limits(tempo::LimitsConfigs::of(authored).max_angular_velocity(8.0)));
    EXPECT_DOUBLE_EQ(8.0, named.max_angular_velocity_rad_s);
    EXPECT_DOUBLE_EQ(0.0, named.constraints.max_angular_velocity_rad_s);
    EXPECT_DOUBLE_EQ(2.4, named.constraints.max_angular_acceleration_rad_s2);

    // tank writes the constraints
    const auto tank = tempo::detail::resolve(tempo::TempoConfig{}
                                                 .with_tank(tank_configs())
                                                 .with_mass(54.0)
                                                 .with_footprint(kCircle(0.4))
                                                 .with_limits(tempo::LimitsConfigs{}.max_velocity(3.0)
                                                                  .max_angular_velocity(5.0)
                                                                  .max_angular_acceleration(9.0)));
    EXPECT_DOUBLE_EQ(5.0, tank.constraints.max_angular_velocity_rad_s);
    EXPECT_DOUBLE_EQ(9.0, tank.constraints.max_angular_acceleration_rad_s2);
    EXPECT_DOUBLE_EQ(0.0, tank.max_angular_velocity_rad_s);
    EXPECT_DOUBLE_EQ(0.0, tank.max_angular_acceleration_rad_s2);
}

TEST(TempoConfigChain, VelocityOnlyLimitsInheritTheDrivetrainLimits) {
    auto module = geared(0.0508, 5.5, 1.1, tempo::DcMotor::kraken_x60_foc(), 6.75, 60.0);
    const auto hardware = module.derive_constraints(55.0, 4);
    const auto base = on_four_modules(module, 55.0).with_footprint(kCircle(0.4));

    // a speed ceiling alone: acceleration and cornering stay the drivetrain's.
    const auto capped = tempo::detail::resolve(
        tempo::TempoConfig(base).with_limits(tempo::LimitsConfigs{}.max_velocity(2.0)));
    EXPECT_DOUBLE_EQ(2.0, capped.constraints.max_velocity_mps);
    EXPECT_DOUBLE_EQ(hardware.max_acceleration_mps2, capped.constraints.max_acceleration_mps2);
    EXPECT_DOUBLE_EQ(hardware.max_centripetal_mps2, capped.constraints.max_centripetal_mps2);
    EXPECT_GT(capped.constraints.max_acceleration_mps2, 0.0);

    // a named acceleration still wins over the drivetrain's, and centripetal
    // falls back to it rather than to the hardware figure.
    const auto explicit_set = tempo::detail::resolve(tempo::TempoConfig(base).with_limits(
        tempo::LimitsConfigs{}.max_velocity(4.5).max_acceleration(3.0)));
    EXPECT_DOUBLE_EQ(4.5, explicit_set.constraints.max_velocity_mps);
    EXPECT_DOUBLE_EQ(3.0, explicit_set.constraints.max_acceleration_mps2);
    EXPECT_DOUBLE_EQ(3.0, explicit_set.constraints.max_centripetal_mps2);

    // an acceleration alone keeps the drivetrain's speed.
    const auto acceleration_only = tempo::detail::resolve(
        tempo::TempoConfig(base).with_limits(tempo::LimitsConfigs{}.max_acceleration(3.0)));
    EXPECT_DOUBLE_EQ(hardware.max_velocity_mps, acceleration_only.constraints.max_velocity_mps);
    EXPECT_DOUBLE_EQ(3.0, acceleration_only.constraints.max_acceleration_mps2);
}

TEST(TempoConfigChain, VelocityOnlyLimitsInheritTankLimitsAndBoundaryVelocities) {
    const tempo::detail::DifferentialModel differential(tank_side(), tank_side(), 5.5, 0.62);
    const auto hardware = differential.derive_constraints(54.0);
    const auto tank = tempo::detail::resolve(tempo::TempoConfig{}
                                                 .with_tank(tank_configs())
                                                 .with_mass(54.0)
                                                 .with_footprint(kCircle(0.4))
                                                 .with_limits(tempo::LimitsConfigs{}.max_velocity(1.5)));
    EXPECT_DOUBLE_EQ(1.5, tank.constraints.max_velocity_mps);
    EXPECT_DOUBLE_EQ(hardware.max_acceleration_mps2, tank.constraints.max_acceleration_mps2);
    EXPECT_DOUBLE_EQ(hardware.max_centripetal_mps2, tank.constraints.max_centripetal_mps2);

    // boundary velocities and the steer-rate cap describe the same hardware, so a
    // speed ceiling keeps them. No drivetrain model derives them, so they are given here.
    const tempo::TrajectoryConstraints rolling{4.0, 3.0, 5.0, 1.0, 0.5, 6.0, 1.2, 2.4};
    const auto inherited = tempo::LimitsConfigsTestAccess::resolve_against(
        tempo::LimitsConfigs{}.max_velocity(2.0), rolling);
    EXPECT_EQ((tempo::TrajectoryConstraints{2.0, 3.0, 5.0, 1.0, 0.5, 6.0, 1.2, 2.4}), inherited);

    // the angular setters still override what the drivetrain carries.
    auto zeroed = tempo::LimitsConfigs{}.max_velocity(2.0);
    zeroed.max_angular_velocity(0.0);
    const auto overridden = tempo::LimitsConfigsTestAccess::resolve_against(zeroed, rolling);
    EXPECT_DOUBLE_EQ(0.0, overridden.max_angular_velocity_rad_s);
    EXPECT_DOUBLE_EQ(2.4, overridden.max_angular_acceleration_rad_s2);
}

TEST(TempoConfigChain, VelocityOnlyLimitsWithoutADrivetrainModelThrow) {
    const auto assemble = [] {
        return tempo::detail::resolve(tempo::TempoConfig{}
                                          .with_mecanum(tempo::MecanumConfigs{})
                                          .with_footprint(kCircle(0.45))
                                          .with_limits(tempo::LimitsConfigs{}.max_velocity(4.5)));
    };
    EXPECT_THROW((void)assemble(), std::logic_error);
    try {
        (void)assemble();
        FAIL() << "limits with nothing to inherit from must throw";
    } catch (const std::logic_error& e) {
        EXPECT_STREQ("LimitsConfigs needs .max_acceleration(...) beside .max_velocity(...), "
                     "or a drivetrain to take the acceleration from",
                     e.what());
    }
}

TEST(TempoConfigChain, AngularVelocityCapAndOffsetsReachTheConfig) {
    auto module = geared(0.0508, 5.5, 1.1, tempo::DcMotor::kraken_x60_foc(), 6.75, 60.0);
    const auto cfg = tempo::detail::resolve(
        on_modules(module, 55.0)
            .with_module_offsets({{{0.3, 0.3}}, {{0.3, -0.3}}, {{-0.3, 0.3}}, {{-0.3, -0.3}}})
            .with_limits(tempo::LimitsConfigs{}.max_angular_velocity(8.0))
            .with_footprint(kCircle(0.45))
            .with_planning(tempo::PlanningConfigs{}.preplan_ahead(3)));
    EXPECT_DOUBLE_EQ(8.0, cfg.max_angular_velocity_rad_s);
    EXPECT_TRUE(cfg.has_module_physics());
    EXPECT_EQ(3, cfg.preplan_ahead);
}

TEST(TempoConfigChain, SettersRejectValuesThatCannotBeAToleranceRateOrLatency) {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    tempo::TempoConfig config;
    for (auto [translation, rotation] : {std::pair{nan, 0.05}, {-0.05, 0.05}, {0.0, 0.05},
                                         {0.05, nan}, {0.05, -0.05}, {0.05, 0.0},
                                         {inf, 0.05}, {0.05, inf}}) {
        EXPECT_THROW(config.with_tolerance(translation, rotation), std::invalid_argument);
    }

    tempo::LimitsConfigs limits;
    EXPECT_THROW(limits.max_angular_velocity(nan), std::invalid_argument);
    EXPECT_THROW(limits.max_angular_velocity(-1.0), std::invalid_argument);
    // 0 leaves the cap unset and an infinite rate is the core's no-cap sentinel.
    EXPECT_NO_THROW(limits.max_angular_velocity(0.0));
    EXPECT_NO_THROW(limits.max_angular_velocity(inf));

    EXPECT_THROW(config.with_lag(nan), std::invalid_argument);
    EXPECT_THROW(config.with_lag(inf), std::invalid_argument);
    EXPECT_THROW(config.with_lag(-0.01), std::invalid_argument);
    EXPECT_NO_THROW(config.with_lag(0.0));
}

namespace {

// Kraken X60 behind the SDS MK4i L2 reduction on a 2.25-inch wheel: a 5.31976 m/s
// model free speed, so 4.5 m/s is a 15.4% deficit no gearbox efficiency explains.
// The expected sentences are the ones Java, Python and the editor produce for the
// same hardware, so a divergence in any of the four shows up here.
constexpr double kMk4iRadiusM = 0.05715;

tempo::DcMotor mk4i_l2() { return tempo::DcMotor::kraken_x60().with_reduction(6.75); }

const std::string kCeilingWarning =
    "[Tempo] WARNING: drive module: the supplied 12 V drive speed 4.500 m/s infers 58.09 A of"
    " drivetrain loss from the 80.00 A drive current budget, 72.6% of it, and leaves 21.91 A to"
    " accelerate with near that speed. A measured 12 V speed leaves the loss below 70% of the"
    " budget; a larger"
    " share is an operating speed cap supplied where a measurement belongs. Measure the wheel"
    " surface speed at 12 V, and cap path speed with the trajectory velocity limit instead.";

const std::string kFreeSpeedWarning =
    "[Tempo] WARNING: drive module: the supplied 12 V drive speed 5.500 m/s is at or above the"
    " motor model's free speed 5.320 m/s, so the calibrated drivetrain loss falls to 0.00 A and"
    " the derived acceleration is optimistic. Check the motor type, gearing and wheel radius.";

std::string group_named(std::string message, const std::string& group) {
    return message.replace(message.find("drive module"), std::string("drive module").size(), group);
}

TEST(DriveCalibration, OperatingCeilingSuppliedAsAMeasurementNamesSpeedBudgetAndLoss) {
    EXPECT_EQ(kCeilingWarning,
              tempo::detail::drive_calibration_warning("drive module", mk4i_l2(), 80, 4.5, kMk4iRadiusM));
    auto module = pre_geared(kMk4iRadiusM, 4.5, 1.1, mk4i_l2(), 80, 1);
    ::tempo::testing::capture_stderr();
    // warning severity: the arithmetic is unchanged and the constraints still derive.
    EXPECT_GT(module.derive_constraints(56.7, 4).max_acceleration_mps2, 0.0);
    EXPECT_NE(::tempo::testing::captured_stderr().find(kCeilingWarning), std::string::npos);
}

TEST(DriveCalibration, MeasuredSpeedLeavesTheLossUnderSeventyPercentOfTheBudget) {
    const auto motor = tempo::DcMotor::kraken_x60().with_reduction(5.143);
    // 5.45 m/s is 7.1% under this gearbox's 5.86414 m/s free speed: 27.71 A of loss,
    // 69.3% of a 40 A budget and 23.1% of a 120 A budget.
    EXPECT_EQ("", tempo::detail::drive_calibration_warning("drive module", motor, 40, 5.45, 0.048));
    EXPECT_EQ("", tempo::detail::drive_calibration_warning("drive module", motor, 120, 5.45, 0.048));
    ::tempo::testing::capture_stderr();
    pre_geared(0.048, 5.45, 1.2, motor, 120, 1).derive_constraints(75, 4);
    EXPECT_EQ("", ::tempo::testing::captured_stderr());
}

TEST(LimitsInheritance, ACorneringCapBesideTheCeilingIsStillTheAuthorsChoice) {
    tempo::TrajectoryConstraints hardware{};
    hardware.max_velocity_mps = 5.0;
    hardware.max_acceleration_mps2 = 4.0;
    hardware.max_centripetal_mps2 = 6.0;
    const auto resolved = tempo::LimitsConfigsTestAccess::resolve_against(
        tempo::LimitsConfigs{}.max_velocity(2.0).max_centripetal(3.0), hardware);
    EXPECT_DOUBLE_EQ(2.0, resolved.max_velocity_mps);
    EXPECT_DOUBLE_EQ(3.0, resolved.max_centripetal_mps2);
    EXPECT_DOUBLE_EQ(4.0, resolved.max_acceleration_mps2);
}

TEST(DriveCalibration, ASpeedAboveTheModelFreeSpeedWarnsWithoutThrowing) {
    EXPECT_EQ(kFreeSpeedWarning,
              tempo::detail::drive_calibration_warning("drive module", mk4i_l2(), 80, 5.5, kMk4iRadiusM));
    // Generated source rounds the model's free-speed estimate. The warning allows
    // that rounding error but reports a supplied speed that exceeds the model's limit.
    const double free_speed_mps = mk4i_l2().free_speed_rad_per_s * kMk4iRadiusM;
    EXPECT_EQ("", tempo::detail::drive_calibration_warning(
                      "drive module", mk4i_l2(), 80, free_speed_mps, kMk4iRadiusM));
    EXPECT_NE("", tempo::detail::drive_calibration_warning(
                      "drive module", mk4i_l2(), 80, free_speed_mps * 1.001, kMk4iRadiusM));
    auto module = pre_geared(kMk4iRadiusM, 5.5, 1.1, mk4i_l2(), 80, 1);
    EXPECT_DOUBLE_EQ(5.5, module.derive_constraints(56.7, 4).max_velocity_mps);
}

TEST(DriveCalibration, PresetSpeedEstimateCarriesNoSuppliedClaimToReport) {
    const auto preset = tempo::SwerveModules::SDS::MK4i(
        tempo::SwerveModules::SdsMk4iGear::L2, tempo::DcMotor::kraken_x60(), 80.0);
    EXPECT_DOUBLE_EQ(preset.drive_motor().free_speed_rad_per_s * preset.wheel_radius_m(),
                     preset.max_drive_speed_mps());
    ::tempo::testing::capture_stderr();
    preset.derive_constraints(56.7, 4);
    EXPECT_EQ("", ::tempo::testing::captured_stderr());
    EXPECT_EQ("", tempo::detail::drive_calibration_warning(
                      "drive module", preset.drive_motor(), preset.drive_current_limit_a(),
                      preset.max_drive_speed_mps(), preset.wheel_radius_m()));
}

TEST(DriveCalibration, LossTakingTheWholeBudgetWarnsAndStillThrows) {
    const auto motor = tempo::DcMotor::kraken_x60().with_reduction(5.143);
    EXPECT_NE("", tempo::detail::drive_calibration_warning("drive module", motor, 10, 5.45, 0.048));
    ::tempo::testing::capture_stderr();
    EXPECT_THROW(pre_geared(0.048, 5.45, 1.2, motor, 10, 1).derive_constraints(75, 4),
                 std::invalid_argument);
    ::tempo::testing::captured_stderr();
}

TEST(DriveCalibration, EachDifferentialGearboxReportsUnderItsOwnName) {
    const tempo::detail::DifferentialSideModel side{mk4i_l2(), 1, kMk4iRadiusM, 80.0};
    ::tempo::testing::capture_stderr();
    tempo::detail::DifferentialModel(side, side, 4.5, 0.6, 1.1).derive_constraints(56.7);
    const std::string reported = ::tempo::testing::captured_stderr();
    EXPECT_NE(reported.find(group_named(kCeilingWarning, "left gearbox")), std::string::npos);
    EXPECT_NE(reported.find(group_named(kCeilingWarning, "right gearbox")), std::string::npos);
}

// The core preserves WPILib's current-at-speed operation order and unfused products.
// Fusing the motor model's multiply-adds can admit a zero-acceleration configuration
// on aarch64; robot compiler flags cannot change the core's calculation.
TEST(DriveModelRounding, DerivedAccelerationRoundsEveryProductBeforeTheSum) {
    const auto module = geared(
        0.0508, 5.0, 1.1, tempo::DcMotor::kraken_x60_foc(), 5.9, 40.0);
    EXPECT_EQ(std::bit_cast<uint64_t>(module.derive_constraints(50.0, 4).max_acceleration_mps2),
              0x401a56ed0d99ca9bULL);
}

TEST(DriveModelRounding, ALossThatTakesTheWholeBudgetStillThrows) {
    const auto module = geared(
        0.0508, 4.0, 1.1, tempo::DcMotor::kraken_x60_foc(), 5.9, 40.0);
    ::tempo::testing::capture_stderr();
    EXPECT_THROW(module.derive_constraints(50.0, 4), std::invalid_argument);
    ::tempo::testing::captured_stderr();
}

// Without a footprint or an explicit radius, the planning radius is the farthest module plus
// 0.08 m, from the core's correctly rounded hypot: the same bits Java and Python derive.
TEST(SwerveConfig, ModuleOffsetsDeriveTheRadiusAsJavaAndPythonDo) {
    const auto cfg = tempo::detail::resolve(on_modules(override_preset(), 55.0)
        .with_module_offsets({{0.4, 0.4}, {0.4, -0.4}, {-0.4, 0.4}, {-0.4, -0.4}}));
    EXPECT_EQ(std::bit_cast<uint64_t>(cfg.robot_radius_m), 0x3fe4a9747af52599ULL);
}

}  // namespace

TEST(SpeedShares, HalfAndCrawlScaleTheInheritedRobotAngularCaps) {
    auto module = geared(
        0.0508, 4.5, 1.1, tempo::DcMotor::kraken_x60_foc(), 6.75, 80);
    tempo::detail::RobotConfig config;
    config.module_config = tempo::detail::module_model(module);
    config.module_offsets_m = {{0.3, 0.3}, {0.3, -0.3}, {-0.3, 0.3}, {-0.3, -0.3}};
    config.robot_mass_kg = 55;
    config.constraints = module.derive_constraints(55, 4);
    config.max_angular_velocity_rad_s = 6;
    config.max_angular_acceleration_rad_s2 = 20;
    EXPECT_EQ(tempo::speed_of(tempo::Speed::Full, config).max_angular_velocity_rad_s, 0.0);
    EXPECT_NEAR(tempo::speed_of(tempo::Speed::Half, config).max_angular_velocity_rad_s, 3.0, 1e-12);
    EXPECT_NEAR(tempo::speed_of(tempo::Speed::Half, config).max_angular_acceleration_rad_s2, 10.0, 1e-12);
    EXPECT_NEAR(tempo::speed_of(tempo::Speed::Crawl, config).max_angular_velocity_rad_s, 1.5, 1e-12);
    EXPECT_NEAR(tempo::speed_of(tempo::Speed::Crawl, config).max_angular_acceleration_rad_s2, 5.0, 1e-12);
    config.constraints.max_angular_velocity_rad_s = 2.0;
    config.constraints.max_angular_acceleration_rad_s2 = 8.0;
    EXPECT_NEAR(tempo::speed_of(tempo::Speed::Half, config).max_angular_velocity_rad_s, 1.0, 1e-12);
    EXPECT_NEAR(tempo::speed_of(tempo::Speed::Half, config).max_angular_acceleration_rad_s2, 4.0, 1e-12);

    tempo::TrajectoryConstraints limits{4, 3, 2, 0, 0, 0, 1.2, 2.4};
    EXPECT_EQ(tempo::speed_of(tempo::Speed::Careful, limits).max_angular_velocity_rad_s, 1.2);
    EXPECT_NEAR(tempo::speed_of(tempo::Speed::Half, limits).max_angular_velocity_rad_s, 0.6, 1e-12);
    EXPECT_NEAR(tempo::speed_of(tempo::Speed::Crawl, limits).max_angular_acceleration_rad_s2, 0.6, 1e-12);
}

// Without WPILib on the include path the presets are WPILib 2026's DCMotor models, the
// "2026" line of the table Java and Python check their own DCMotor against.
TEST(DcMotorPresets, MatchTheTableForTheirWpilibLine) {
    std::ifstream input(std::string(TEMPO_REPO_ROOT) + "/tests/fixtures/api/motorPresets.json");
    ASSERT_TRUE(input.good()) << "tests/fixtures/api/motorPresets.json is missing";
    const auto line = nlohmann::json::parse(input)["lines"]["2026"];
    const std::pair<const char*, tempo::DcMotor> presets[] = {
        {"kraken_x60", tempo::DcMotor::kraken_x60()},
        {"kraken_x60_foc", tempo::DcMotor::kraken_x60_foc()},
        {"falcon500", tempo::DcMotor::falcon500()},
        {"falcon500_foc", tempo::DcMotor::falcon500_foc()},
        {"neo", tempo::DcMotor::neo()},
        {"neo_vortex", tempo::DcMotor::neo_vortex()},
        {"cim", tempo::DcMotor::cim()},
        {"mini_cim", tempo::DcMotor::mini_cim()},
    };
    ASSERT_EQ(line.size(), std::size(presets));
    for (const auto& [name, motor] : presets) {
        SCOPED_TRACE(name);
        const auto& expected = line.at(name);
        const double got[] = {motor.nominal_voltage_v, motor.stall_torque_nm, motor.stall_current_a,
                              motor.free_current_a, motor.free_speed_rad_per_s};
        for (std::size_t i = 0; i < std::size(got); ++i) {
            EXPECT_NEAR(got[i], expected.at(i).get<double>(), 1e-12 * std::abs(got[i]));
        }
    }
}
