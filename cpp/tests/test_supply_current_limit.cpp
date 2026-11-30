// A supply current limit reaches the core's drive model and moves no limit
// from rest, against tests/fixtures/api/supplyCurrentLimit.json, which Java,
// Python and the core replay too.

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <fstream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "internal/RouteConfig.h"
#include "tempo/Tempo.h"
#include "tempo/TempoConfig.h"

namespace {

using json = nlohmann::json;

json fixture() {
    std::ifstream file(std::string(TEMPO_REPO_ROOT) + "/tests/fixtures/api/supplyCurrentLimit.json");
    return json::parse(file);
}

tempo::ModuleConfigs module_of(const json& drive) {
    return tempo::ModuleConfigs{}
        .wheel_radius(drive["wheelRadiusM"].get<double>())
        .top_speed(drive["speedAt12VMps"].get<double>())
        .cof(drive["wheelCof"].get<double>())
        .motor(tempo::DcMotor::kraken_x60_foc())
        .ratio(drive["gearReduction"].get<double>())
        .stator_current_limit(drive["currentLimitA"].get<double>())
        .motor_count(drive["motorCount"].get<int>());
}

tempo::detail::RobotConfig robot(const json& drive, const tempo::ModuleConfigs& module) {
    std::vector<std::array<double, 2>> offsets;
    for (const auto& o : drive["moduleOffsets"]) offsets.push_back({o[0].get<double>(), o[1].get<double>()});
    return tempo::detail::resolve(tempo::TempoConfig{}
                                      .with_module(module)
                                      .with_mass(drive["massKg"].get<double>())
                                      .with_module_offsets(offsets));
}

std::array<double, 5> full_of(const tempo::detail::RobotConfig& config) {
    const auto full = tempo::speed_of(tempo::Speed::Full, config);
    return {full.max_velocity_mps, full.max_acceleration_mps2, full.max_centripetal_mps2,
            full.max_angular_velocity_rad_s, full.max_angular_acceleration_rad_s2};
}

double amps_of(const json& value) {
    if (!value.is_string()) return value.get<double>();
    const auto text = value.get<std::string>();
    if (text == "nan") return std::numeric_limits<double>::quiet_NaN();
    if (text == "inf") return std::numeric_limits<double>::infinity();
    return -std::numeric_limits<double>::infinity();
}

}  // namespace

TEST(SupplyCurrentLimitTest, ASupplyLimitReachesTheDriveModelAndMovesNoLimitFromRest) {
    const json table = fixture();
    const json& drive = table["drivetrain"];
    const auto plain = full_of(robot(drive, module_of(drive)));
    for (const auto& c : table["cases"]) {
        const std::string name = c["name"].get<std::string>();
        auto module = module_of(drive);
        if (c.contains("supplyCurrentLimitA")) {
            const double amps = c["supplyCurrentLimitA"].get<double>();
            module.supply_current_limit(amps);
            ASSERT_TRUE(module.supply_current_limit_a().has_value()) << name;
            EXPECT_EQ(*module.supply_current_limit_a(), amps) << name;
        } else {
            EXPECT_FALSE(module.supply_current_limit_a().has_value()) << name;
        }
        const auto config = robot(drive, module);
        const json group = json::parse(tempo::detail::route_config_blob(config))["physics"]["groups"][0];
        const json& expected = c["expected"]["supplyCurrent"];
        if (expected.is_null()) {
            EXPECT_FALSE(group.contains("supplyCurrent")) << name;
        } else {
            EXPECT_EQ(group["supplyCurrent"].get<double>(), expected.get<double>()) << name;
        }
        EXPECT_EQ(full_of(config), plain) << name;
    }
}

TEST(SupplyCurrentLimitTest, ASupplyLimitSurvivesEveryOtherOverrideAndRefusesANonPositiveValue) {
    const json table = fixture();
    auto module = module_of(table["drivetrain"]).supply_current_limit(50.0);
    auto changed = module;
    changed.stator_current_limit(80).cof(1.2).wheel_radius(0.05).top_speed(4.0).motor_count(2);
    EXPECT_EQ(changed.supply_current_limit_a(), std::optional<double>(50.0));
    auto geared = tempo::ModuleConfigs{}.wheel_radius(0.0508).top_speed(4.2).cof(1.5)
                      .motor(tempo::DcMotor::kraken_x60_foc()).ratio(7.03)
                      .stator_current_limit(120.0).supply_current_limit(40.0);
    EXPECT_EQ(geared.ratio(6.75).motor(tempo::DcMotor::kraken_x60()).supply_current_limit_a(),
              std::optional<double>(40.0));
    for (const auto& rejected : table["rejected"]) {
        EXPECT_THROW(module.supply_current_limit(amps_of(rejected)), std::invalid_argument) << rejected.dump();
    }
}
