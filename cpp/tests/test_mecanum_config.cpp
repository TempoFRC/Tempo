// MecanumConfigs against the shared table tests/fixtures/api/mecanumConfig.json:
// the refusals and their text, and the config.mecanum object a mecanum robot's
// route carries. Mirrors Java MecanumConfigTest and Python test_mecanum_config.py.

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <fstream>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "config_refusal.h"
#include "internal/ComposerAccess.h"
#include "tempo/Tempo.h"
#include "tempo/SwerveModules.h"
#include "tempo/TempoConfig.h"

namespace {

constexpr const char* kPack = R"toml(
[meta]
name = "Mecanum"
year = 2026
schemaVersion = 1
tempoVersion = "^1.0"
[field]
lengthM = 20.0
widthM = 20.0
origin = "alwaysBlue"
[mirroring.alliance]
strategy = "centerRotate"
fieldCenterM = [10.0, 10.0]
[mirroring.naming]
allianceSwaps = []
symmetrySwaps = []
)toml";

using Offsets = std::vector<std::array<double, 2>>;

const nlohmann::json& table() {
    static const auto parsed = [] {
        std::ifstream file(std::string(TEMPO_REPO_ROOT) + "/tests/fixtures/api/mecanumConfig.json");
        EXPECT_TRUE(file.good()) << "tests/fixtures/api/mecanumConfig.json is missing";
        return nlohmann::json::parse(file);
    }();
    return parsed;
}

/// a table number; the non-finite values are spelled as strings.
double number(const nlohmann::json& value) {
    if (value.is_string()) return std::stod(value.get<std::string>());
    return value.get<double>();
}

Offsets offsets(const nlohmann::json& rows) {
    Offsets out;
    for (const auto& row : rows) out.push_back({number(row[0]), number(row[1])});
    return out;
}

std::string filled(std::string text, const std::string& key, const std::string& value) {
    const std::string slot = "{" + key + "}";
    text.replace(text.find(slot), slot.size(), value);
    return text;
}

template <typename Fn>
std::string refusal_text(Fn&& fn) {
    try {
        fn();
    } catch (const std::invalid_argument& error) {
        return error.what();
    }
    ADD_FAILURE() << "no std::invalid_argument";
    return {};
}

/// the route's config object for a robot driven by `drivetrain`.
nlohmann::json route_config(tempo::TempoConfig drivetrain) {
    tempo::Tempo::reset_for_testing();
    tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(kPack));
    tempo::Tempo::configure(
        drivetrain.with_footprint(tempo::RobotFootprint::circle(0.3))
            .with_limits(tempo::LimitsConfigs::of(tempo::TrajectoryConstraints::defaults())));
    auto route = tempo::Composer::start_at(2.0, 2.0, 0.0);
    route.to(6.0, 2.0);
    auto runtime = tempo::detail::ComposerAccess::new_runtime(std::move(route));
    const auto text = tempo::TempoAutoTestAccess::route_json(*runtime);
    EXPECT_TRUE(text.has_value());
    return nlohmann::json::parse(*text)["config"];
}

class MecanumConfigTest : public ::testing::Test {
protected:
    void TearDown() override { tempo::Tempo::reset_for_testing(); }
};

}  // namespace

TEST_F(MecanumConfigTest, EveryEfficiencyRefusalRaisesTheSharedText) {
    const auto t = table();
    const std::string text = t["messages"]["strafeEfficiency"].get<std::string>();
    for (const auto& refusal : t["efficiencyRefusals"]) {
        const std::string name = refusal["name"].get<std::string>();
        const double efficiency = number(refusal["strafeEfficiency"]);
        const std::string message = refusal_text(
            [&] { tempo::MecanumConfigs{}.strafe_efficiency(efficiency); });
        if (refusal.contains("value")) {
            EXPECT_EQ(filled(text, "value", refusal["value"].get<std::string>()), message) << name;
        } else {
            EXPECT_EQ(0u, message.rfind(text.substr(0, text.find("{value}")), 0)) << name;
        }
    }
}

TEST_F(MecanumConfigTest, EveryOffsetRefusalRaisesTheSharedText) {
    const auto t = table();
    for (const auto& refusal : t["offsetRefusals"]) {
        const Offsets given = offsets(refusal["wheelOffsets"]);
        EXPECT_EQ(filled(t["messages"]["wheelOffsetFinite"].get<std::string>(), "wheel",
                         refusal["wheel"].get<std::string>()),
                  refusal_text([&] { tempo::MecanumConfigs{}.wheel_offsets(given); }))
            << refusal["name"].get<std::string>();
    }
    Offsets square;
    for (const auto& c : t["cases"]) {
        if (c.contains("wheelOffsets")) { square = offsets(c["wheelOffsets"]); break; }
    }
    for (const auto& refusal : t["countRefusals"]) {
        const int count = refusal["count"].get<int>();
        Offsets given;
        for (int i = 0; i < count; ++i) given.push_back(square[i % 4]);
        EXPECT_EQ(filled(t["messages"]["wheelOffsetCount"].get<std::string>(), "count",
                         std::to_string(count)),
                  refusal_text([&] { tempo::MecanumConfigs{}.wheel_offsets(given); }))
            << refusal["name"].get<std::string>();
    }
}

TEST_F(MecanumConfigTest, TheDefaultEfficiencyIsTheTables) {
    const double expected = table()["defaultStrafeEfficiency"].get<double>();
    EXPECT_EQ(expected, tempo::MecanumConfigs::kDefaultStrafeEfficiency);
    EXPECT_EQ(expected, tempo::MecanumSettings{}.strafe_efficiency);
}

TEST_F(MecanumConfigTest, AMecanumRouteCarriesItsSettings) {
    for (const auto& c : table()["cases"]) {
        const std::string name = c["name"].get<std::string>();
        auto mecanum = tempo::MecanumConfigs{};
        if (c.contains("mecanumMargin")) mecanum.margin(c["mecanumMargin"].get<double>());
        if (c.contains("strafeEfficiency")) mecanum.strafe_efficiency(c["strafeEfficiency"].get<double>());
        std::optional<Offsets> given;
        if (c.contains("wheelOffsets")) {
            given = offsets(c["wheelOffsets"]);
            mecanum.wheel_offsets(*given);
        }
        const auto actual = route_config(tempo::TempoConfig{}.with_mecanum(mecanum))["mecanum"];
        const auto& expected = c["mecanum"];
        ASSERT_TRUE(actual.is_object()) << name;
        EXPECT_EQ(expected.size(), actual.size()) << name;
        for (const auto& [key, value] : expected.items()) {
            ASSERT_TRUE(actual.contains(key)) << name << ": " << key;
            EXPECT_NEAR(value.get<double>(), actual[key].get<double>(), 1e-12) << name << ": " << key;
        }

        const tempo::detail::RobotConfig& config = tempo::Tempo::config();
        EXPECT_EQ(tempo::DrivetrainType::Mecanum, config.drivetrain_type) << name;
        ASSERT_TRUE(config.mecanum.has_value()) << name;
        EXPECT_EQ(expected["strafeEfficiency"].get<double>(), config.mecanum->strafe_efficiency);
        if (!given) {
            EXPECT_FALSE(config.mecanum->wheel_offsets_m.has_value()) << name;
            EXPECT_FALSE(config.mecanum->turn_radius_m().has_value()) << name;
        } else {
            EXPECT_EQ(*given, *config.mecanum->wheel_offsets_m) << name;
            EXPECT_NEAR(expected["turnRadiusM"].get<double>(), *config.mecanum->turn_radius_m(),
                        1e-12) << name;
        }
    }
}

TEST_F(MecanumConfigTest, AnAggregateWithBadSettingsIsRefusedAsItsRouteSerializes) {
    const auto t = table();
    tempo::detail::RobotConfig config;
    config.drivetrain_type = tempo::DrivetrainType::Mecanum;
    config.mecanum = tempo::MecanumSettings{1.5, std::nullopt};
    tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(kPack));
    tempo::Tempo::configure(config);
    auto route = tempo::Composer::start_at(2.0, 2.0, 0.0);
    route.to(6.0, 2.0);
    auto runtime = tempo::detail::ComposerAccess::new_runtime(std::move(route));
    EXPECT_EQ(filled(t["messages"]["strafeEfficiency"].get<std::string>(), "value", "1.5"),
              refusal_text([&] { (void)tempo::TempoAutoTestAccess::route_json(*runtime); }));
}

namespace {
tempo::TempoConfig swerve_drive() {
    return tempo::TempoConfig{}
        .with_module(tempo::SwerveModules::SDS::MK4i(tempo::SwerveModules::SdsMk4iGear::L2,
                                                     tempo::DcMotor::kraken_x60_foc(), 60.0))
        .with_mass(55.0)
        .with_module_offsets({{0.3, 0.3}, {0.3, -0.3}, {-0.3, 0.3}, {-0.3, -0.3}});
}

tempo::TankConfigs tank_drive() {
    const auto side = tempo::TankSideConfigs{}.motor(tempo::DcMotor::kraken_x60_foc()).ratio(8.45)
                          .motor_count(2).wheel_radius(0.0762).stator_current_limit(60.0);
    return tempo::TankConfigs{}.left(side).right(side).top_speed(5.5).track_width(0.6);
}
}  // namespace

TEST_F(MecanumConfigTest, SwerveAndTankRoutesCarryNoMecanumKey) {
    EXPECT_FALSE(route_config(swerve_drive()).contains("mecanum"));
    EXPECT_FALSE(tempo::Tempo::config().mecanum.has_value());

    EXPECT_FALSE(route_config(tempo::TempoConfig{}.with_tank(tank_drive()).with_mass(55.0))
                     .contains("mecanum"));
    EXPECT_FALSE(tempo::Tempo::config().mecanum.has_value());
}

using tempo_test::config_refusal;

template <typename Error, typename Fn>
std::string thrown(Fn&& fn) {
    try {
        fn();
    } catch (const Error& error) {
        return error.what();
    }
    ADD_FAILURE() << "nothing thrown";
    return {};
}

TEST_F(MecanumConfigTest, MoreThanOneDrivetrainIsRefusedWhenResolved) {
    const auto outline = tempo::RobotFootprint::circle(0.4);
    const auto module = tempo::SwerveModules::SDS::MK4i(tempo::SwerveModules::SdsMk4iGear::L2,
                                                        tempo::DcMotor::kraken_x60_foc(), 60.0);
    EXPECT_EQ(config_refusal("twoDrivetrains", {{"first", "with_module"}, {"second", "with_tank"}}),
              thrown<std::invalid_argument>([&] {
                  (void)tempo::detail::resolve(
                      swerve_drive().with_tank(tank_drive()).with_footprint(outline));
              }));
    EXPECT_EQ(config_refusal("twoDrivetrains",
                             {{"first", "with_module"}, {"second", "with_mecanum"}}),
              thrown<std::invalid_argument>([&] {
                  (void)tempo::detail::resolve(tempo::TempoConfig{}
                                                   .with_mecanum(tempo::MecanumConfigs{})
                                                   .with_footprint(outline)
                                                   .with_module(module));
              }));
    EXPECT_EQ(config_refusal("twoDrivetrains", {{"first", "with_tank"}, {"second", "with_mecanum"}}),
              thrown<std::invalid_argument>([&] {
                  (void)tempo::detail::resolve(tempo::TempoConfig{}
                                                   .with_mecanum(tempo::MecanumConfigs{})
                                                   .with_tank(tank_drive())
                                                   .with_mass(55.0));
              }));
    EXPECT_EQ(config_refusal("noDrivetrain"), thrown<std::invalid_argument>([&] {
                  (void)tempo::detail::resolve(tempo::TempoConfig{}.with_footprint(outline));
              }));
}

TEST_F(MecanumConfigTest, AConfigWithNoOutlineOrNoLimitsIsRefused) {
    const auto limits = tempo::LimitsConfigs::of(tempo::TrajectoryConstraints::defaults());
    EXPECT_EQ(config_refusal("noOutline"), thrown<std::logic_error>([&] {
        (void)tempo::detail::resolve(
            tempo::TempoConfig{}.with_mecanum(tempo::MecanumConfigs{}).with_limits(limits));
    }));
    EXPECT_EQ(config_refusal("noOutline"), thrown<std::logic_error>([&] {
        (void)tempo::detail::resolve(tempo::TempoConfig{}.with_tank(tank_drive()).with_mass(55.0));
    }));
    EXPECT_EQ(config_refusal("noLimits"), thrown<std::logic_error>([&] {
        (void)tempo::detail::resolve(tempo::TempoConfig{}
                                         .with_mecanum(tempo::MecanumConfigs{})
                                         .with_footprint(tempo::RobotFootprint::circle(0.4)));
    }));
    EXPECT_EQ(config_refusal("noLimits"), thrown<std::logic_error>([&] {
        (void)tempo::detail::resolve(
            tempo::TempoConfig{}
                .with_mecanum(tempo::MecanumConfigs{})
                .with_footprint(tempo::RobotFootprint::circle(0.4))
                .with_limits(tempo::LimitsConfigs{}.max_angular_velocity(6.0)));
    }));
}

TEST_F(MecanumConfigTest, MarginRefusalsShareTheMessage) {
    const auto fixture = table();
    for (const auto& value : fixture["marginRefusals"]) {
        EXPECT_EQ(fixture["messages"]["mecanumMargin"].get<std::string>(), refusal_text([&] {
            tempo::MecanumConfigs{}.margin(number(value));
        }));
    }
}
