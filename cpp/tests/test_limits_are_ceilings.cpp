// A stated limit rises to the drivetrain's ceiling and no further, against
// tests/fixtures/api/limitsAreCeilings.json, which Java, Python and the core
// replay too.

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <fstream>
#include <limits>
#include <optional>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "internal/AngularDefaults.h"
#include "internal/RouteConfig.h"
#include "tempo/Tempo.h"
#include "tempo/TempoConfig.h"

namespace {

using json = nlohmann::json;

json fixture() {
    std::ifstream file(std::string(TEMPO_REPO_ROOT) + "/tests/fixtures/api/limitsAreCeilings.json");
    return json::parse(file);
}

void expect_close(double expected, double actual, const std::string& what) {
    EXPECT_NEAR(actual, expected, std::abs(expected) * 1e-12) << what;
}

tempo::TempoConfig build(const json& table, const json& c) {
    json drive = table["drivetrain"];
    if (c.contains("drive")) {
        for (const auto& [key, value] : c["drive"].items()) drive[key] = value;
    }
    tempo::TempoConfig config = tempo::TempoConfig{}
        .with_frame(drive["frameWidthLength"][0].get<double>(),
                    drive["frameWidthLength"][1].get<double>())
        .with_bumpers(tempo::BumperConfigs{}.thickness(drive["bumpersM"].get<double>()));
    std::optional<tempo::LimitsConfigs> trajectory;
    if (c.contains("trajectory")) {
        const auto& stated = c["trajectory"];
        trajectory = tempo::LimitsConfigs{}.max_velocity(stated["velocity"].get<double>());
        if (stated.contains("acceleration")) trajectory->max_acceleration(stated["acceleration"].get<double>());
        if (stated.contains("centripetal")) trajectory->max_centripetal(stated["centripetal"].get<double>());
        if (stated.contains("angularVelocity")) {
            trajectory->max_angular_velocity(stated["angularVelocity"].get<double>());
        }
        if (stated.contains("angularAcceleration")) {
            trajectory->max_angular_acceleration(stated["angularAcceleration"].get<double>());
        }
    }
    if (c.contains("trajectoryOf")) {
        const auto& v = c["trajectoryOf"];
        trajectory = tempo::LimitsConfigs::of(tempo::TrajectoryConstraints{
            v[0].get<double>(), v[1].get<double>(), v[2].get<double>(), v[3].get<double>(),
            v[4].get<double>(), v[5].get<double>(), v[6].get<double>(), v[7].get<double>()});
    }
    std::optional<tempo::MeasuredConfigs> measured;
    if (c.contains("measured")) {
        measured = tempo::MeasuredConfigs{};
        if (c["measured"].contains("maxVelocityMps")) {
            measured->max_velocity(c["measured"]["maxVelocityMps"].get<double>());
        }
        if (c["measured"].contains("maxAccelerationMps2")) {
            measured->max_acceleration(c["measured"]["maxAccelerationMps2"].get<double>());
        }
    }
    if (measured) config.with_measured(*measured);
    if (c["drivetrain"] != "swerve") {
        if (trajectory) config.with_limits(*trajectory);
        return config.with_mecanum(tempo::MecanumConfigs{});
    }
    std::vector<std::array<double, 2>> offsets;
    for (const auto& o : drive["moduleOffsets"]) offsets.push_back({o[0].get<double>(), o[1].get<double>()});
    config.with_module(tempo::ModuleConfigs{}
                           .wheel_radius(drive["wheelRadiusM"].get<double>())
                           .top_speed(drive["speedAt12VMps"].get<double>())
                           .cof(drive["wheelCof"].get<double>())
                           .motor(tempo::DcMotor::kraken_x60_foc())
                           .ratio(drive["gearReduction"].get<double>())
                           .stator_current_limit(drive["currentLimitA"].get<double>())
                           .motor_count(drive["motorCount"].get<int>()))
        .with_mass(drive["massKg"].get<double>())
        .with_module_offsets(offsets);
    // a stated trajectory angular limit on swerve is the constraint-set channel,
    // which `LimitsConfigs::of` keeps; the angular setters write the robot-wide cap
    if (c.contains("trajectory") && (c["trajectory"].contains("angularVelocity")
                                     || c["trajectory"].contains("angularAcceleration"))) {
        const auto& stated = c["trajectory"];
        auto whole = tempo::detail::resolve(config).constraints;
        whole.max_velocity_mps = stated["velocity"].get<double>();
        if (stated.contains("acceleration")) {
            whole.max_acceleration_mps2 = stated["acceleration"].get<double>();
            whole.max_centripetal_mps2 = whole.max_acceleration_mps2;
        }
        if (stated.contains("centripetal")) {
            whole.max_centripetal_mps2 = stated["centripetal"].get<double>();
        }
        whole.max_angular_velocity_rad_s = stated.value("angularVelocity", 0.0);
        whole.max_angular_acceleration_rad_s2 = stated.value("angularAcceleration", 0.0);
        trajectory = tempo::LimitsConfigs::of(whole);
    }
    if (c.contains("angular")) {
        if (!trajectory) trajectory = tempo::LimitsConfigs{};
        if (c["angular"][0].get<double>() > 0.0) trajectory->max_angular_velocity(c["angular"][0].get<double>());
        if (c["angular"][1].get<double>() > 0.0) trajectory->max_angular_acceleration(c["angular"][1].get<double>());
    }
    if (trajectory) config.with_limits(*trajectory);
    return config;
}

}  // namespace

TEST(LimitsAreCeilingsTest, StatedLimitsRiseToTheDrivetrainsCeilingsAndNoFurther) {
    const json table = fixture();
    for (const auto& c : table["cases"]) {
        const std::string name = c["name"].get<std::string>();
        const tempo::detail::RobotConfig config = tempo::detail::resolve(build(table, c));
        const auto full = tempo::speed_of(tempo::Speed::Full, config);
        const std::array<double, 5> actual{full.max_velocity_mps, full.max_acceleration_mps2,
            full.max_centripetal_mps2, full.max_angular_velocity_rad_s,
            full.max_angular_acceleration_rad_s2};
        const auto& expected = c["expected"];
        for (std::size_t i = 0; i < actual.size(); ++i) {
            expect_close(expected["full"][i].get<double>(), actual[i], name + " full " + std::to_string(i));
        }
        const std::array<double, 2> angular{tempo::detail::angular_defaults::velocity_radps(config),
            tempo::detail::angular_defaults::acceleration_radps2(config)};
        const auto ceilings = tempo::detail::resolved_config(config)->angular_ceilings;
        const auto robot = tempo::detail::robot_angular_within_drivetrain(config);
        const auto command = tempo::detail::resolved_config(config)->command_ceilings;
        if (expected["commandCeilings"].is_null()) {
            EXPECT_FALSE(command.has_value()) << name;
        } else {
            ASSERT_TRUE(command.has_value()) << name;
            for (std::size_t i = 0; i < command->size(); ++i) {
                expect_close(expected["commandCeilings"][i].get<double>(), (*command)[i],
                             name + " command ceiling " + std::to_string(i));
            }
        }
        const std::array<double, 2> stated{config.max_angular_velocity_rad_s,
                                           config.max_angular_acceleration_rad_s2};
        for (std::size_t i = 0; i < 2; ++i) {
            expect_close(expected["angular"][i].get<double>(), angular[i], name + " angular");
            if (expected["angularCeilings"][i].is_null()) {
                EXPECT_EQ(ceilings[i], std::numeric_limits<double>::infinity()) << name;
            } else {
                expect_close(expected["angularCeilings"][i].get<double>(), ceilings[i], name + " ceiling");
            }
            if (stated[i] > 0.0) expect_close(expected["angular"][i].get<double>(), robot[i], name + " robot");
        }
        // a standalone replanner takes the same limits a route plans with
        const auto within = tempo::detail::within_drivetrain(config);
        expect_close(actual[0], within.max_velocity_mps, name + " within velocity");
        expect_close(actual[1], within.max_acceleration_mps2, name + " within acceleration");
        expect_close(actual[2], within.max_centripetal_mps2, name + " within centripetal");
    }
}
