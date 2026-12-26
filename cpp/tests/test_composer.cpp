#include "internal/AllianceSource.h"
#include <gtest/gtest.h>

#include "console_capture.h"

#include <algorithm>
#include <bit>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <thread>
#include <utility>
#include <vector>

#include <nlohmann/json.hpp>
#include <fstream>

#include "tempo/Tempo.h"
#include "internal/ComposerAccess.h"
#include "internal/PlanningMode.h"
#include "geometry.h"

namespace {

constexpr const char* kPack = R"toml(
[meta]
name = "Open"
year = 2026
schemaVersion = 1
tempoVersion = "^1.0"

[field]
lengthM = 20.0
widthM = 20.0
origin = "alwaysBlue"

[[field.zones]]
id = "midZone"
type = "rectangle"
minM = [2.0, 2.0]
maxM = [18.0, 18.0]

[mirroring.alliance]
strategy = "centerRotate"
fieldCenterM = [10.0, 10.0]

[mirroring.naming]
allianceSwaps = []
symmetrySwaps = []
)toml";

class ComposerTest : public ::testing::Test {
protected:
    void SetUp() override {
        tempo::detail::RobotConfig config;
        config.robot_radius_m = 0.4;
        tempo::Tempo::configure(config);
        tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(kPack));
    }
    void TearDown() override { tempo::Tempo::reset_for_testing(); }
};

// the shared table of which first legs require no heading, read by all three bindings.
TEST_F(ComposerTest, EverySharedWaypointHeadingClassifiesAsRecorded) {
    std::ifstream input(std::string(TEMPO_REPO_ROOT) + "/tests/fixtures/sequencing/routeJoins.json");
    ASSERT_TRUE(input.good());
    const auto rows = nlohmann::json::parse(input)["waypointHeadings"];
    ASSERT_FALSE(rows.empty());
    for (const auto& row : rows) {
        const auto& leg = row["leg"];
        auto route = tempo::Composer::start_at(Pose2d{2, 4, 0});
        if (leg["heading"].is_null()) {
            route.to(5, 4);
        } else {
            route.to(5, 4, leg["heading"].get<double>());
        }
        if (leg.contains("rotationTarget")) {
            route.rotation_target(leg["rotationTarget"][0].get<double>(),
                                  leg["rotationTarget"][1].get<double>());
        }
        auto definition = tempo::detail::ComposerAccess::freeze(route);
        EXPECT_EQ(tempo::detail::ComposerAccess::route_section(definition).entry_heading_free,
                  row["classify"].get<std::string>() == "free")
            << row["name"].get<std::string>();
    }
}

TEST_F(ComposerTest, AWaypointThatNamesNoHeadingSerializesFreeHeadingOnlyThere) {
    auto route = tempo::Composer::start_at(Pose2d{2, 4, 0});
    route.to(5, 4).to(Translation2d{8, 4}).to(10, 4, 1.5707963267948966);
    auto runtime = tempo::detail::ComposerAccess::new_runtime(std::move(route));
    const auto text = tempo::TempoAutoTestAccess::route_json(*runtime);
    ASSERT_TRUE(text.has_value());
    const auto segments = nlohmann::json::parse(*text)["segments"];
    EXPECT_TRUE(segments[0]["rotation"]["freeHeading"].get<bool>());
    EXPECT_TRUE(segments[1]["rotation"]["freeHeading"].get<bool>());
    EXPECT_FALSE(segments[2]["rotation"].contains("freeHeading"));
    tempo::detail::HeadingSpec heading(0, false, {});
    heading.free_heading = true;
    EXPECT_TRUE(heading.flipped(3.14, [](double a) { return a + 3.14; }).free_heading);
}

TEST_F(ComposerTest, RotationLocksSerializePerLegInAuthoredOrder) {
    std::ifstream input(std::string(TEMPO_REPO_ROOT) + "/tests/fixtures/api/rotationLocks.json");
    const auto fixture = nlohmann::json::parse(input);
    const auto& route_fixture = fixture["route"];
    const auto& start = route_fixture["startPose"];
    auto route = tempo::Composer::start_at(Pose2d{start[0], start[1], start[2]});
    for (const auto& leg : route_fixture["legs"]) {
        route.to(Translation2d{leg["target"][0], leg["target"][1]});
        for (const auto& marker : leg["markers"]) {
            if (marker[0].get<std::string>() == "lock") {
                route.rotation_lock(marker[1].get<double>());
            } else {
                route.rotation_key(marker[1].get<double>());
            }
        }
    }
    auto runtime = tempo::detail::ComposerAccess::new_runtime(std::move(route));
    const auto text = tempo::TempoAutoTestAccess::route_json(*runtime);
    ASSERT_TRUE(text.has_value());
    const auto segments = nlohmann::json::parse(*text)["segments"];
    const auto& expected = route_fixture["rotationLocks"];
    for (size_t i = 0; i < expected.size(); ++i) {
        if (expected[i].is_null()) {
            EXPECT_FALSE(segments[i].contains("rotationLocks"));
        } else {
            EXPECT_EQ(segments[i]["rotationLocks"], expected[i]);
        }
    }
    tempo::detail::HeadingSpec heading(0, false, {});
    heading.rotation_locks = {{0.25, false}, {0.75, true}};
    EXPECT_EQ(heading.flipped(3.14, [](double a) { return a + 3.14; }).rotation_locks,
              heading.rotation_locks);
}

TEST_F(ComposerTest, RotationLockPositionsOutsideTheLegAreRefused) {
    std::ifstream input(std::string(TEMPO_REPO_ROOT) + "/tests/fixtures/api/rotationLocks.json");
    const auto fixture = nlohmann::json::parse(input);
    const auto tmpl = fixture["errors"]["position"].get<std::string>();
    for (const auto& bad : fixture["badPositions"]) {
        const double value = bad["value"].is_string()
            ? std::strtod(bad["value"].get<std::string>().c_str(), nullptr)
            : bad["value"].get<double>();
        const std::string expected =
            tmpl.substr(0, tmpl.find("{value}")) + bad["text"].get<std::string>();
        for (bool key : {false, true}) {
            auto route = tempo::Composer::start_at(2, 4, 0).to(Translation2d{5, 4});
            try {
                if (key) {
                    route.rotation_key(value);
                } else {
                    route.rotation_lock(value);
                }
                ADD_FAILURE() << "accepted " << value;
            } catch (const std::invalid_argument& refused) {
                EXPECT_EQ(std::string(refused.what()), expected);
            }
        }
    }
    try {
        tempo::Composer::start_at(2, 4, 0).rotation_lock(0.5);
        ADD_FAILURE() << "a Lock before any leg was accepted";
    } catch (const std::logic_error& refused) {
        EXPECT_EQ(std::string(refused.what()), fixture["errors"]["noLeg"].get<std::string>());
    }
    EXPECT_THROW(tempo::Composer::start_at(2, 4, 0).rotation_key(0.5), std::logic_error);
}

TEST_F(ComposerTest, ExitHeadingsFollowTheCoresLockResolution) {
    std::ifstream input(std::string(TEMPO_REPO_ROOT) + "/tests/fixtures/api/rotationLocks.json");
    const auto fixture = nlohmann::json::parse(input);
    for (const auto& exit_case : fixture["exitHeadings"]) {
        auto route = tempo::Composer::start_at(2, 4, 0);
        for (const auto& leg : exit_case["legs"]) {
            const double x = leg["to"][0].get<double>();
            const double y = leg["to"][1].get<double>();
            if (leg.contains("heading")) {
                route.to(Pose2d{x, y, leg["heading"].get<double>()});
            } else {
                route.to(Translation2d{x, y});
            }
            for (const auto& target : leg.value("targets", nlohmann::json::array())) {
                route.rotation_target(target[0].get<double>(), target[1].get<double>());
            }
            if (leg.contains("aim")) {
                route.aim_target(leg["aim"]["from"].get<double>(),
                                 Translation2d{leg["aim"]["at"][0].get<double>(),
                                                leg["aim"]["at"][1].get<double>()});
            }
            for (const auto& marker : leg.value("markers", nlohmann::json::array())) {
                if (marker[0].get<std::string>() == "lock") {
                    route.rotation_lock(marker[1].get<double>());
                } else {
                    route.rotation_key(marker[1].get<double>());
                }
            }
            if (leg.value("facingTravel", false)) route.facing_travel();
        }
        const auto exit = tempo::detail::ComposerAccess::route_section(
                              tempo::detail::ComposerAccess::freeze(route))
                              .static_exit_heading_rad;
        const std::string name = exit_case["name"].get<std::string>();
        if (exit_case["exit"].is_null()) {
            EXPECT_FALSE(exit.has_value()) << name;
        } else {
            ASSERT_TRUE(exit.has_value()) << name;
            EXPECT_NEAR(*exit, exit_case["exit"].get<double>(), 1e-12) << name;
        }
    }
}

namespace {

const nlohmann::json& bias_fixture() {
    static const auto parsed = [] {
        std::ifstream input(std::string(TEMPO_REPO_ROOT) + "/tests/fixtures/api/bias.json");
        return nlohmann::json::parse(input);
    }();
    return parsed;
}

/// a fixture number; the non-finite values are spelled as strings.
double fixture_double(const nlohmann::json& value) {
    if (value.is_string()) return std::stod(value.get<std::string>());
    return value.get<double>();
}

/// the part of a WPILib Rotation2d the binding reads.
struct RotationLike {
    struct Radians_ {
        double v;
        double value() const { return v; }
    };
    double rad;
    Radians_ Radians() const { return {rad}; }
};

nlohmann::json bias_segments(tempo::Composer route) {
    auto runtime = tempo::detail::ComposerAccess::new_runtime(std::move(route));
    const auto text = tempo::TempoAutoTestAccess::route_json(*runtime);
    EXPECT_TRUE(text.has_value());
    return nlohmann::json::parse(*text)["segments"];
}

void expect_bias(const nlohmann::json& expected, const nlohmann::json& segment) {
    ASSERT_TRUE(segment.contains("bias")) << segment.dump();
    ASSERT_EQ(segment["bias"].size(), 2u);
    EXPECT_NEAR(segment["bias"][0].get<double>(), expected[0].get<double>(), 1e-12);
    EXPECT_NEAR(segment["bias"][1].get<double>(), expected[1].get<double>(), 1e-12);
}

} // namespace

// ReplanSettings::mode as tests/fixtures/api/replanMode.json gives it for every
// binding: the default, each mode's native code and route JSON spelling, and the
// mode carried through every copy and through a leg's own replanning.
TEST_F(ComposerTest, ReplanModeMatchesTheSharedFixture) {
    std::ifstream input(std::string(TEMPO_REPO_ROOT) + "/tests/fixtures/api/replanMode.json");
    ASSERT_TRUE(input.good());
    const auto fixture = nlohmann::json::parse(input);
    auto named = [](const std::string& name) {
        if (name == "RejoinPath") return tempo::ReplanMode::RejoinPath;
        if (name == "NewPath") return tempo::ReplanMode::NewPath;
        throw std::invalid_argument(name);
    };
    const auto expected = fixture["default"].get<std::string>() == "NEW_PATH"
        ? tempo::ReplanMode::NewPath
        : tempo::ReplanMode::RejoinPath;
    EXPECT_EQ(expected, tempo::ReplanSettings::defaults().mode);
    EXPECT_EQ(expected, tempo::ReplanSettings{}.mode);
    EXPECT_EQ(expected, tempo::ReplanningConfigs{}.mode());
    EXPECT_EQ(expected, tempo::ReplanningConfigs::off().mode());
    EXPECT_EQ(expected, tempo::detail::RobotConfig{}.replan.mode);

    ASSERT_EQ(fixture["modes"].size(), 2u);
    for (const auto& entry : fixture["modes"]) {
        const auto mode = named(entry["cpp"].get<std::string>());
        EXPECT_EQ(entry["code"].get<int>(), static_cast<int>(mode));
        auto route = tempo::Composer::start_at(Pose2d{2, 4, 0});
        route.to(8, 4).replanning(tempo::ReplanSettings::defaults().with_mode(mode));
        const auto replan = bias_segments(std::move(route))[0]["replan"];
        if (entry["json"].is_null()) {
            EXPECT_FALSE(replan.contains("mode")) << replan.dump();
        } else {
            EXPECT_EQ(entry["json"].get<std::string>(), replan["mode"].get<std::string>());
        }
    }

    const auto fresh = tempo::ReplanSettings::defaults().with_mode(tempo::ReplanMode::NewPath);
    EXPECT_EQ(tempo::ReplanMode::NewPath, fresh.disabled().mode);
    const auto config = tempo::ReplanningConfigs{}
                            .mode(tempo::ReplanMode::NewPath)
                            .drift(0.4)
                            .drift(tempo::Sensitivity::High)
                            .rate(8.0)
                            .blend(0.3)
                            .opening_first(true);
    EXPECT_EQ(tempo::ReplanMode::NewPath, config.mode());
    EXPECT_EQ(tempo::ReplanMode::NewPath, config.settings().mode);

    // a leg's own replanning names a mode; a leg that names none sends the default
    auto route = tempo::Composer::start_at(Pose2d{2, 4, 0});
    route.to(8, 4).replanning(fresh).to(14, 4).replanning(tempo::ReplanSettings::defaults());
    const auto segments = bias_segments(std::move(route));
    EXPECT_EQ("NEW_PATH", segments[0]["replan"]["mode"].get<std::string>());
    EXPECT_FALSE(segments[1]["replan"].contains("mode")) << segments[1].dump();
}

// a ReplanningConfigs scoped to a leg means what it means on the robot:
// Sensitivity scales the robot's derived threshold, and every setting the leg
// does not name comes from the robot. Mirrors Java's PerLegReplanningTest and
// python/tests/test_per_leg_replanning.py.
namespace per_leg {

constexpr double kRobotRadiusM = 0.9;
constexpr double kDerivedM = 0.4 * kRobotRadiusM;

void configure(const tempo::ReplanningConfigs& replanning) {
    tempo::Tempo::configure(
        tempo::TempoConfig{}
            .with_mecanum(tempo::MecanumConfigs{})
            .with_limits(tempo::LimitsConfigs::of(tempo::TrajectoryConstraints{}))
            .with_footprint(tempo::RobotFootprint::circle(kRobotRadiusM))
            .with_replanning(replanning));
}

nlohmann::json leg_two(const tempo::ReplanningConfigs& leg) {
    auto route = tempo::Composer::start_at(Pose2d{2, 10, 0});
    route.to(8, 10).to(16, 10).replanning(leg);
    return bias_segments(std::move(route))[1]["replan"];
}

}  // namespace per_leg

TEST_F(ComposerTest, ALegsSensitivityScalesTheRobotsDerivedThreshold) {
    per_leg::configure(tempo::ReplanningConfigs{});
    ASSERT_NEAR(per_leg::kDerivedM, tempo::Tempo::config().replan.tracking_error_threshold_m, 1e-9);
    const tempo::ReplanningConfigs standard;
    EXPECT_NEAR(per_leg::kDerivedM * 0.5,
                per_leg::leg_two(tempo::ReplanningConfigs{}.drift(tempo::Sensitivity::High))
                    ["trackingErrorThresholdM"].get<double>(), 1e-9);
    EXPECT_NEAR(per_leg::kDerivedM * 2.0,
                per_leg::leg_two(tempo::ReplanningConfigs{}.drift(tempo::Sensitivity::Low))
                    ["trackingErrorThresholdM"].get<double>(), 1e-9);
    EXPECT_NEAR(per_leg::kDerivedM,
                per_leg::leg_two(standard)["trackingErrorThresholdM"].get<double>(), 1e-9);
    EXPECT_NEAR(1.5, per_leg::leg_two(tempo::ReplanningConfigs{}.drift(1.5))["trackingErrorThresholdM"]
                         .get<double>(), 1e-9);
}

TEST_F(ComposerTest, ALegsUnnamedReplanSettingsKeepTheRobots) {
    per_leg::configure(tempo::ReplanningConfigs{}
                           .opening_first(true)
                           .rate(5.0)
                           .blend(0.4)
                           .mode(tempo::ReplanMode::NewPath));
    const auto inherited = per_leg::leg_two(tempo::ReplanningConfigs{});
    EXPECT_TRUE(inherited["asyncReplan"].get<bool>());
    EXPECT_NEAR(0.2, inherited["minIntervalS"].get<double>(), 1e-12);
    EXPECT_NEAR(0.4, inherited["blendDurationS"].get<double>(), 1e-12);
    EXPECT_EQ("NEW_PATH", inherited["mode"].get<std::string>());

    const auto named = per_leg::leg_two(tempo::ReplanningConfigs{}
                                            .opening_first(false)
                                            .rate(10.0)
                                            .blend(0.25)
                                            .mode(tempo::ReplanMode::RejoinPath));
    EXPECT_FALSE(named["asyncReplan"].get<bool>());
    EXPECT_NEAR(0.1, named["minIntervalS"].get<double>(), 1e-12);
    EXPECT_NEAR(0.25, named["blendDurationS"].get<double>(), 1e-12);
    EXPECT_FALSE(named.contains("mode")) << named.dump();

    EXPECT_FALSE(per_leg::leg_two(tempo::ReplanningConfigs::off())["enabled"].get<bool>());
}

TEST_F(ComposerTest, ReplanningOverloadsReplaceEachOther) {
    per_leg::configure(tempo::ReplanningConfigs{}.mode(tempo::ReplanMode::NewPath));
    auto route = tempo::Composer::start_at(Pose2d{2, 10, 0});
    route.to(6, 10).replanning(tempo::ReplanningConfigs{})
        .to(10, 10).replanning(tempo::ReplanSettings::defaults())
        .to(14, 10).replanning(std::nullopt);
    const auto segments = bias_segments(std::move(route));
    EXPECT_EQ("NEW_PATH", segments[0]["replan"]["mode"].get<std::string>());
    EXPECT_FALSE(segments[1]["replan"].contains("mode")) << segments[1].dump();
    EXPECT_NEAR(0.25, segments[1]["replan"]["trackingErrorThresholdM"].get<double>(), 1e-12);
    EXPECT_FALSE(segments[2].contains("replan")) << segments[2].dump();
}

TEST_F(ComposerTest, BiasSerializesItsVectorInEveryUnitForm) {
    const Pose2d pose{2, 2, 0};
    for (const auto& c : bias_fixture()["cases"]) {
        const double dir = c["directionRad"].get<double>();
        const double reach = c["reachM"].get<double>();
        const double degrees = dir * (180.0 / std::numbers::pi);
        std::vector<tempo::Bias> forms{
            tempo::Bias::Toward(dir, reach),
            tempo::Bias::Toward(RotationLike{dir}, reach),
            tempo::Bias::Toward(tempo::angles::deg(degrees), reach),
        };
#if TEMPO_BIAS_UNITS_SEASON >= 2027
        forms.push_back(tempo::Bias::Toward(::wpi::units::degree_t{degrees}, reach));
        forms.push_back(tempo::Bias::Toward(::wpi::units::degree_t{degrees}, ::wpi::units::meter_t{reach}));
        forms.push_back(tempo::Bias::Toward(dir, ::wpi::units::meter_t{reach}));
        forms.push_back(tempo::Bias::Toward(RotationLike{dir}, ::wpi::units::meter_t{reach}));
        EXPECT_EQ(tempo::Bias::Toward(dir, ::wpi::units::meter_t{reach}), tempo::Bias::Toward(dir, reach));
#elif TEMPO_BIAS_UNITS_SEASON > 0
        forms.push_back(tempo::Bias::Toward(::units::degree_t{degrees}, reach));
        forms.push_back(tempo::Bias::Toward(::units::degree_t{degrees}, ::units::meter_t{reach}));
        forms.push_back(tempo::Bias::Toward(dir, ::units::meter_t{reach}));
        forms.push_back(tempo::Bias::Toward(RotationLike{dir}, ::units::meter_t{reach}));
        EXPECT_EQ(tempo::Bias::Toward(dir, ::units::meter_t{reach}), tempo::Bias::Toward(dir, reach));
#endif
        EXPECT_NEAR(tempo::Bias::Toward(dir, tempo::inches(reach / 0.0254)).reach_m(), reach, 1e-12);
        for (const tempo::Bias& bias : forms) {
            expect_bias(c["bias"], bias_segments(tempo::Composer::start_at(pose).to(5, 3, bias))[0]);
            expect_bias(c["bias"], bias_segments(
                tempo::Composer::start_at(pose).to(Translation2d{5, 3}, bias))[0]);
            expect_bias(c["bias"], bias_segments(
                tempo::Composer::start_at(pose).to(Pose2d{5, 3, 0.5}, bias))[0]);
        }
    }
}

namespace {

nlohmann::json route_object(tempo::Composer route) {
    auto runtime = tempo::detail::ComposerAccess::new_runtime(std::move(route));
    const auto text = tempo::TempoAutoTestAccess::route_json(*runtime);
    EXPECT_TRUE(text.has_value());
    return text ? nlohmann::json::parse(*text) : nlohmann::json::object();
}

void expect_start_bias(const nlohmann::json& expected, const nlohmann::json& route) {
    ASSERT_TRUE(route.contains("startBias")) << route.dump();
    ASSERT_EQ(route["startBias"].size(), 2u);
    EXPECT_NEAR(route["startBias"][0].get<double>(), expected[0].get<double>(), 1e-12);
    EXPECT_NEAR(route["startBias"][1].get<double>(), expected[1].get<double>(), 1e-12);
}

} // namespace

TEST_F(ComposerTest, StartBiasSerializesItsVectorInEveryForm) {
    const Pose2d pose{2, 2, 0};
    int named = 0;
    for (const auto& c : bias_fixture()["cases"]) {
        const double dir = c["directionRad"].get<double>();
        const double reach = c["reachM"].get<double>();
        const double degrees = dir * (180.0 / std::numbers::pi);
        std::vector<tempo::Bias> forms{
            tempo::Bias::Toward(dir, reach),
            tempo::Bias::Toward(RotationLike{dir}, reach),
            tempo::Bias::Toward(tempo::angles::deg(degrees), reach),
        };
#if TEMPO_BIAS_UNITS_SEASON >= 2027
        forms.push_back(tempo::Bias::Toward(::wpi::units::degree_t{degrees}, ::wpi::units::meter_t{reach}));
#elif TEMPO_BIAS_UNITS_SEASON > 0
        forms.push_back(tempo::Bias::Toward(::units::degree_t{degrees}, ::units::meter_t{reach}));
#endif
        for (const tempo::Bias& bias : forms) {
            expect_start_bias(c["bias"], route_object(tempo::Composer::start_at(pose, bias).to(5, 3)));
            expect_start_bias(c["bias"],
                route_object(tempo::Composer::start_at(2.0, 2.0, 0.0, bias).to(5, 3)));
            const std::string suffix = std::to_string(named++);
            expect_start_bias(c["bias"], route_object(
                tempo::Composer::named("StartBiasPose" + suffix).start_at(pose, bias).to(5, 3)));
            expect_start_bias(c["bias"], route_object(
                tempo::Composer::named("StartBiasXY" + suffix).start_at(2.0, 2.0, 0.0, bias).to(5, 3)));
        }
    }
    const auto plain = route_object(tempo::Composer::start_at(pose).to(5, 3));
    EXPECT_TRUE(plain.contains("startPose"));
    EXPECT_FALSE(plain.contains("startBias"));
    EXPECT_FALSE(route_object(tempo::Composer::start_at(pose).to(5, 3, tempo::Bias::Toward(0.5, 1.0)))
        .contains("startBias"));
}

TEST_F(ComposerTest, ADifferentialStartBiasMustPointAlongTheStartHeading) {
    tempo::detail::RobotConfig config;
    config.robot_radius_m = 0.3;
    config.drivetrain_type = tempo::DrivetrainType::Differential;
    config.track_width_m = 0.6;
    tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(kPack));
    tempo::Tempo::configure(config);
    std::ifstream input(std::string(TEMPO_REPO_ROOT) + "/tests/fixtures/api/authoringRefusals.json");
    const auto refusals = nlohmann::json::parse(input);
    std::string message;
    for (const auto& c : refusals["cases"]) {
        if (c["name"] == "differential start bias off its heading") {
            message = c["messages"]["cpp"].get<std::string>();
        }
    }
    ASSERT_FALSE(message.empty());
    const auto refused = [&](tempo::Composer route) {
        try {
            tempo::detail::ComposerAccess::new_runtime(std::move(route));
            ADD_FAILURE() << "an off-heading start bias froze";
        } catch (const std::logic_error& e) {
            EXPECT_EQ(std::string(e.what()), message);
        }
    };
    refused(tempo::Composer::start_at(Pose2d{1, 1, 0},
        tempo::Bias::Toward(std::numbers::pi / 2, 0.8)).to(4, 2));
    refused(tempo::Composer::start_at(1.0, 1.0, std::numbers::pi / 2,
        tempo::Bias::Toward(0.0, 0.8)).to(4, 2));
    const auto along = route_object(
        tempo::Composer::start_at(Pose2d{1, 1, 0}, tempo::Bias::Toward(0.0, 0.8)).to(4, 2));
    expect_start_bias(nlohmann::json::array({0.8, 0.0}), along);
    EXPECT_NO_THROW(tempo::detail::ComposerAccess::new_runtime(tempo::Composer::start_at(
        Pose2d{1, 1, 0}, tempo::Bias::Toward(std::numbers::pi, 0.8)).to(4, 2)));
    EXPECT_NO_THROW(tempo::detail::ComposerAccess::new_runtime(tempo::Composer::start_at(
        1.0, 1.0, std::numbers::pi / 2, tempo::Bias::Toward(-std::numbers::pi / 2, 0.8)).to(4, 2)));
}

TEST_F(ComposerTest, BiasRejectsTheFixtureInvalidEntriesWithItsMessages) {
    const auto fixture = bias_fixture();
    for (const auto& c : fixture["invalid"]) {
        const double dir = fixture_double(c["directionRad"]);
        const double reach = fixture_double(c["reachM"]);
        const auto message = fixture["errors"][c["error"].get<std::string>()].get<std::string>();
        try {
            tempo::Bias::Toward(dir, reach);
            ADD_FAILURE() << "accepted " << c.dump();
        } catch (const std::invalid_argument& e) {
            EXPECT_EQ(std::string(e.what()), message);
        }
    }
}

TEST_F(ComposerTest, BiasRouteSerializesPerLegAndKeepsTheHeading) {
    const auto block = bias_fixture()["route"];
    const auto& start = block["startAt"];
    auto route = tempo::Composer::start_at(Pose2d{start[0], start[1], start[2]});
    const auto& legs = block["legs"];
    for (const auto& leg : legs) {
        const double x = leg["target"][0].get<double>();
        const double y = leg["target"][1].get<double>();
        std::optional<tempo::Bias> bias;
        if (leg.contains("bias")) {
            bias = tempo::Bias::Toward(leg["bias"]["directionRad"].get<double>(),
                leg["bias"]["reachM"].get<double>());
        }
        if (leg.contains("headingRad")) {
            route.to(x, y, leg["headingRad"].get<double>(), *bias);
        } else if (bias) {
            route.to(x, y, *bias);
        } else {
            route.to(x, y);
        }
    }
    const auto segments = bias_segments(std::move(route));
    const auto& expected = block["expectedBias"];
    for (size_t i = 0; i < legs.size(); ++i) {
        if (expected[i].is_null()) {
            EXPECT_FALSE(segments[i].contains("bias"));
        } else {
            expect_bias(expected[i], segments[i]);
        }
        if (legs[i].contains("headingRad")) {
            const auto& keyframes = segments[i]["rotation"]["keyframes"];
            ASSERT_EQ(keyframes.size(), 1u);
            EXPECT_EQ(keyframes[0][0].get<double>(), 1.0);
            EXPECT_NEAR(keyframes[0][1].get<double>(), legs[i]["headingRad"].get<double>(), 1e-12);
        }
    }
}

TEST_F(ComposerTest, PoseSamplesPreserveCappedValuesAndOwnTheirStorage) {
    auto auto_ref = tempo::detail::ComposerAccess::new_runtime(
        tempo::Composer::start_at(2.0, 5.0, 0.3)
            .origin_alliance(tempo::Alliance::Neutral).to(10.0, 7.0));
    EXPECT_TRUE(GA::planned_poses(*auto_ref, 50).empty());
    GA::tick(*auto_ref, Pose2d{2.0, 5.0, 0.3}, 0.0);
    const auto first = GA::planned_poses(*auto_ref, 50);
    const auto capped = GA::planned_poses(*auto_ref, 65'536);
    ASSERT_EQ(first.size(), 50u);
    ASSERT_EQ(capped.size(), 65'536u);
    for (int count : {-1, 0, 1, 2, 50, 250, 65'535, 65'536, 65'537, 1'000'000}) {
        auto poses = GA::planned_poses(*auto_ref, count);
        ASSERT_EQ(poses.size(), static_cast<size_t>(std::clamp(count, 1, 65'536)));
        if (count >= 65'536) {
            for (size_t i = 0; i < poses.size(); ++i) {
                EXPECT_EQ(std::bit_cast<uint64_t>(poses[i].x_m),
                          std::bit_cast<uint64_t>(capped[i].x_m));
                EXPECT_EQ(std::bit_cast<uint64_t>(poses[i].y_m),
                          std::bit_cast<uint64_t>(capped[i].y_m));
                EXPECT_EQ(std::bit_cast<uint64_t>(poses[i].heading_rad),
                          std::bit_cast<uint64_t>(capped[i].heading_rad));
            }
        }
        EXPECT_DOUBLE_EQ(poses.front().x_m, first.front().x_m);
        poses.front() = {-1.0, -2.0, -3.0};
        EXPECT_DOUBLE_EQ(first.front().x_m, 2.0);
        EXPECT_DOUBLE_EQ(capped.front().x_m, 2.0);
    }
    auto_ref->cancel();
    EXPECT_TRUE(GA::planned_poses(*auto_ref, 50).empty());
    auto_ref.reset();
    EXPECT_DOUBLE_EQ(first.front().x_m, 2.0);
    EXPECT_DOUBLE_EQ(capped.front().x_m, 2.0);
}

// the paced path telemetry samples into buffers it keeps across publishes:
// the same poses as the owning queries, and no new storage once grown.
TEST_F(ComposerTest, PoseSamplesIntoKeptBuffersMatchTheOwningQueries) {
    using tempo::detail::ComposerAccess;
    auto auto_ref = ComposerAccess::new_runtime(
        tempo::Composer::start_at(2.0, 5.0, 0.3)
            .origin_alliance(tempo::Alliance::Neutral)
            .to(10.0, 7.0).arrival(tempo::Arrival::Stop())
            .to(14.0, 3.0)
            .to(4.0, 4.0)
            .preplan_ahead(2));
    std::vector<tempo::detail::Pose2d> out{{9.0, 9.0, 9.0}};
    std::vector<double> raw;
    ComposerAccess::planned_poses_into(*auto_ref, 250, out, raw);
    EXPECT_TRUE(out.empty()) << "no core runtime yet";

    const auto same = [](const std::vector<tempo::detail::Pose2d>& a, const std::vector<tempo::detail::Pose2d>& b) {
        if (a.size() != b.size()) return false;
        for (size_t i = 0; i < a.size(); ++i) {
            if (std::bit_cast<uint64_t>(a[i].x_m) != std::bit_cast<uint64_t>(b[i].x_m)
                    || std::bit_cast<uint64_t>(a[i].y_m) != std::bit_cast<uint64_t>(b[i].y_m)
                    || std::bit_cast<uint64_t>(a[i].heading_rad)
                           != std::bit_cast<uint64_t>(b[i].heading_rad)) {
                return false;
            }
        }
        return true;
    };
    // worker threads plan the look-ahead, so it lands some ticks after the
    // tick that asks for it
    double t = 0.0;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(60);
    while (GA::planned_poses_ahead(*auto_ref, 80).empty()
            && std::chrono::steady_clock::now() < deadline) {
        GA::tick(*auto_ref, Pose2d{2.0, 5.0, 0.3}, t);
        t += 0.02;
        if (GA::planned_poses_ahead(*auto_ref, 80).empty()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }
    const auto ahead = GA::planned_poses_ahead(*auto_ref, 80);
    ASSERT_FALSE(ahead.empty()) << "a pre-generated unit to sample";
    ComposerAccess::planned_poses_into(*auto_ref, 250, out, raw);
    EXPECT_TRUE(same(out, GA::planned_poses(*auto_ref, 250)));
    ComposerAccess::planned_poses_ahead_into(*auto_ref, 80, out, raw);
    EXPECT_TRUE(same(out, ahead));

    const tempo::detail::Pose2d* poses = out.data();
    const double* triples = raw.data();
    for (int i = 0; i < 3; ++i) {
        ComposerAccess::planned_poses_into(*auto_ref, 250, out, raw);
        EXPECT_TRUE(same(out, GA::planned_poses(*auto_ref, 250)));
        ComposerAccess::planned_poses_ahead_into(*auto_ref, 80, out, raw);
        EXPECT_TRUE(same(out, ahead));
    }
    EXPECT_EQ(out.data(), poses);
    EXPECT_EQ(raw.data(), triples);
}

TEST_F(ComposerTest, MixedCurvesKeepSmoothNeighborsOnSwerveAndTank) {
    for (bool tank : {false, true}) {
        tempo::detail::RobotConfig config;
        config.robot_radius_m = 0.3;
        if (tank) {
            config.drivetrain_type = tempo::DrivetrainType::Differential;
            config.track_width_m = 0.6;
        }
        tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(kPack));
        tempo::Tempo::configure(config);
        auto route = tempo::Composer::start_at(2.0, 2.0, 0.0)
            .origin_alliance(tempo::Alliance::Blue).preplan_ahead(0)
            .limits({3, 2, 2, 0, 0}).replanning(tempo::ReplanSettings::defaults().disabled())
            .to(6, 2)
            .to(6, 6).curve(tempo::CurveStyle::Straight)
            .to(10, 6).curve(tempo::CurveStyle::Smooth);
        auto runtime = tempo::detail::ComposerAccess::new_runtime(route);
        runtime->warm();
        const auto poses = GA::planned_poses(*runtime, 2000);
        ASSERT_EQ(poses.size(), 2000u);
        double min_y = 2.0, max_y = 6.0;
        int straight_samples = 0;
        for (const auto& pose : poses) {
            min_y = std::min(min_y, pose.y_m);
            max_y = std::max(max_y, pose.y_m);
            if (pose.y_m > 2.1 && pose.y_m < 5.9) {
                EXPECT_NEAR(pose.x_m, 6.0, 1e-9);
                ++straight_samples;
            }
        }
        EXPECT_LT(min_y, 1.9);
        EXPECT_GT(max_y, 6.1);
        EXPECT_GT(straight_samples, 100);
        EXPECT_DOUBLE_EQ(poses.back().x_m, 10.0);
        EXPECT_DOUBLE_EQ(poses.back().y_m, 6.0);
    }
}

tempo::Composer named_partially_authored_composer() {
    auto composer = tempo::Composer::start_at(2.0, 10.0, 0.0);
    composer.to(6.0, 10.0);
    return composer;
}

// An unknown avoid-zone id stays a no-op, and the report is error-severity and
// names what the pack declares. Mirrors the Java and Python tests.
TEST_F(ComposerTest, UnknownAvoidZoneIdReportsErrorButStillNoOps) {
    ::tempo::testing::capture_stderr();
    auto composer = tempo::Composer::start_at(2.0, 10.0, 0.0);
    composer.ignore(tempo::Zone::named("nope"));
    composer.to(6.0, 10.0);
    const std::string err = ::tempo::testing::captured_stderr();
    EXPECT_NE(err.find("[Tempo] ignore(Zone.named(\"nope\")) does nothing"),
              std::string::npos)
        << err;
    EXPECT_NE(err.find("declares no avoid zones at all"), std::string::npos) << err;
}

TEST_F(ComposerTest, NamedComposerCanBeReturnedStoredAndReassigned) {
    std::optional<tempo::Composer> stored;
    stored.emplace(named_partially_authored_composer());
    stored->to(10.0, 10.0);

    auto replacement = tempo::Composer();
    replacement = std::move(*stored);
    replacement.to(14.0, 10.0);
    EXPECT_EQ(tempo::detail::ComposerAccess::new_runtime(replacement)->segment_count(), 3);
}

TEST_F(ComposerTest, RuntimeAllianceResolvesOnTick) {
    auto a = tempo::detail::ComposerAccess::new_runtime(
        tempo::Composer::start_at(2.0, 10.0, 0.0)
                 .origin_alliance(tempo::Alliance::Blue)
                 .to(Translation2d{10.0, 10.0}));
    // Mirrors Java runtimeAlliance() / Python runtime_alliance: empty until the
    // first tick resolves the flip, then a concrete BLUE/RED consistent with is_flipped.
    EXPECT_FALSE(a->runtime_alliance().has_value());
    GA::tick(*a, Pose2d{2.0, 10.0, 0.0}, 0.0);
    ASSERT_TRUE(a->runtime_alliance().has_value());
    EXPECT_EQ(*a->runtime_alliance(),
              a->is_flipped() ? tempo::Alliance::Red : tempo::Alliance::Blue);
}

// The runtime frame follows the alliance source by default, and follows it
// whenever the source is read: a routine that never names its origin is
// authored for Blue and mirrors on Red, as in Java and Python. The pack
// mirrors by rotation about (10, 10), so the start (2, 10) lands on (18, 10).
TEST_F(ComposerTest, RouteMirrorsByDefaultWhenTheSourceSaysRed) {
    tempo::detail::alliance_source_for_testing([] { return tempo::Alliance::Red; });
    auto a = tempo::detail::ComposerAccess::new_runtime(
        tempo::Composer::start_at(2.0, 10.0, 0.0).to(Translation2d{10.0, 10.0}));
    const auto start = GA::runtime_start_pose(*a);
    EXPECT_TRUE(a->is_flipped());
    ASSERT_TRUE(a->runtime_alliance().has_value());
    EXPECT_EQ(*a->runtime_alliance(), tempo::Alliance::Red);
    EXPECT_NEAR(start.x_m, 18.0, 1e-9);
    EXPECT_NEAR(start.y_m, 10.0, 1e-9);
}

// A mirrored run arrives at the authored end heading turned by the pack's
// symmetry, the angle its mirrored profile ends on.
TEST_F(ComposerTest, MirroredRunArrivesAtTheMirroredEndHeading) {
    tempo::detail::alliance_source_for_testing([] { return tempo::Alliance::Red; });
    const tempo::detail::HeadingSpec authored = tempo::detail::HeadingSpec::to_angle(0.0, 0.5);
    auto a = tempo::detail::ComposerAccess::new_runtime(
        tempo::Composer::start_at(2.0, 10.0, 0.0).to(Pose2d{10.0, 10.0, 0.5}));
    GA::tick(*a, GA::runtime_start_pose(*a), 0.0);
    ASSERT_TRUE(a->is_flipped());
    const std::optional<double> heading = a->current_target_heading_rad();
    ASSERT_TRUE(heading.has_value());
    EXPECT_EQ(*heading, *tempo::detail::flip_heading_spec(
                            authored, {10.0, 10.0}, tempo::Tempo::pack().symmetry_code())
                             .target_heading_rad());
    EXPECT_NEAR(*heading, 0.5 - std::numbers::pi, 1e-12);
    EXPECT_TRUE(GA::arrived_by_tolerance(*a, Pose2d{2.0, 10.0, 0.5 - std::numbers::pi}, 50.0, 1e-9));
    EXPECT_FALSE(GA::arrived_by_tolerance(*a, Pose2d{2.0, 10.0, 0.5}, 50.0, 1e-9));
}

// The source is read when the runtime resolves its frame, not when the route
// is composed, so robot init may install it after the routes exist (the WPILib
// layer installs the DriverStation-backed source inside tempo::wpi::configure).
TEST_F(ComposerTest, AllianceSourceInstalledAfterComposingStillMirrors) {
    auto route = tempo::Composer::start_at(2.0, 10.0, 0.0)
                     .origin_alliance(tempo::Alliance::Blue)
                     .to(Translation2d{10.0, 10.0});
    auto a = tempo::detail::ComposerAccess::new_runtime(route);
    tempo::detail::alliance_source_for_testing([] { return tempo::Alliance::Red; });
    const auto start = GA::runtime_start_pose(*a);
    EXPECT_TRUE(a->is_flipped());
    EXPECT_NEAR(start.x_m, 18.0, 1e-9);
    EXPECT_NEAR(start.y_m, 10.0, 1e-9);
}

// No source installed: the runtime alliance is Blue, what Java's default
// source (Alliance.fromDriverStation) answers with no DriverStation. A
// Blue-authored routine runs unmirrored and a Red-authored one flips.
TEST_F(ComposerTest, NoAllianceSourceResolvesBlueLikeJavasDriverStationDefault) {
    auto blue = tempo::detail::ComposerAccess::new_runtime(
        tempo::Composer::start_at(2.0, 10.0, 0.0).to(Translation2d{10.0, 10.0}));
    EXPECT_NEAR(GA::runtime_start_pose(*blue).x_m, 2.0, 1e-9);
    EXPECT_FALSE(blue->is_flipped());
    ASSERT_TRUE(blue->runtime_alliance().has_value());
    EXPECT_EQ(*blue->runtime_alliance(), tempo::Alliance::Blue);

    auto red = tempo::detail::ComposerAccess::new_runtime(
        tempo::Composer::start_at(2.0, 10.0, 0.0)
            .origin_alliance(tempo::Alliance::Red)
            .to(Translation2d{10.0, 10.0}));
    const auto start = GA::runtime_start_pose(*red);
    EXPECT_TRUE(red->is_flipped());
    ASSERT_TRUE(red->runtime_alliance().has_value());
    EXPECT_EQ(*red->runtime_alliance(), tempo::Alliance::Blue);
    EXPECT_NEAR(start.x_m, 18.0, 1e-9);
    EXPECT_NEAR(start.y_m, 10.0, 1e-9);
}

// neutral opts out of mirroring whatever the source says.
TEST_F(ComposerTest, NeutralOriginNeverMirrors) {
    tempo::detail::alliance_source_for_testing([] { return tempo::Alliance::Red; });
    auto a = tempo::detail::ComposerAccess::new_runtime(
        tempo::Composer::start_at(2.0, 10.0, 0.0)
            .origin_alliance(tempo::Alliance::Neutral)
            .to(Translation2d{10.0, 10.0}));
    const auto start = GA::runtime_start_pose(*a);
    EXPECT_FALSE(a->is_flipped());
    EXPECT_NEAR(start.x_m, 2.0, 1e-9);
}

// a route coordinate off the loaded field is an authoring error, refused at
// the verb that wrote it: the planner would otherwise accept the target,
// drive into the wall and report the leg complete metres away. The slack is
// one robot circumradius (0.4 m here on a 20 x 20 m pack).
TEST_F(ComposerTest, OffFieldCoordinatesAreRejectedWithinOneCircumradius) {
    EXPECT_THROW(tempo::Composer::start_at(2.0, 10.0, 0.0).to(160.0, 4.0),
                 std::invalid_argument);
    EXPECT_THROW(tempo::Composer::start_at(2.0, 10.0, 0.0).to(Pose2d{4.0, -1.0, 0.0}),
                 std::invalid_argument);
    EXPECT_THROW(tempo::Composer::start_at(-0.5, 10.0, 0.0), std::invalid_argument);
    EXPECT_THROW(tempo::Composer::start_at(2.0, std::nan(""), 0.0), std::invalid_argument);
    // Bumpers over the line are a legitimate start.
    EXPECT_NO_THROW(tempo::Composer::start_at(-0.3, 10.0, 0.0).to(20.3, 10.0));
    try {
        tempo::Composer::start_at(2.0, 10.0, 0.0).to(160.0, 4.0);
        FAIL() << "expected a throw";
    } catch (const std::invalid_argument& e) {
        EXPECT_NE(std::string(e.what()).find("off the field"), std::string::npos) << e.what();
        EXPECT_NE(std::string(e.what()).find("transposed x/y"), std::string::npos) << e.what();
    }
}

// the field is the pack's coordinate bounds, so a fieldCenter pack takes
// negative coordinates. The cases are tests/fixtures/api/routeBounds.json,
// which the Java and Python suites read too.
TEST(ComposerRouteBounds, EverySharedCaseIsDecidedAsRecorded) {
    std::ifstream input(std::string(TEMPO_REPO_ROOT) + "/tests/fixtures/api/routeBounds.json");
    ASSERT_TRUE(input.good()) << "tests/fixtures/api/routeBounds.json is missing";
    const auto table = nlohmann::json::parse(input);
    const std::string center_phrase = table["messages"]["fieldCenter"].get<std::string>();
    ASSERT_FALSE(table["cases"].empty());
    for (const auto& row : table["cases"]) {
        const std::string name = row["name"].get<std::string>();
        SCOPED_TRACE(name);
        const std::string pack_name = row["pack"].get<std::string>();
        std::string pack;
        for (const auto& line : table["packs"][pack_name]) pack += line.get<std::string>() + "\n";
        tempo::Tempo::reset_for_testing();
        tempo::detail::RobotConfig config;
        config.robot_radius_m = table["robotRadiusM"].get<double>();
        tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(pack));
        tempo::Tempo::configure(config);
        auto author = [&row] {
            auto route = tempo::Composer::start_at(row["start"][0].get<double>(), row["start"][1].get<double>(), 0.0);
            if (row.contains("target")) {
                route.to(row["target"][0].get<double>(), row["target"][1].get<double>());
            }
        };
        if (row["refused"].is_null()) {
            EXPECT_NO_THROW(author());
            continue;
        }
        try {
            author();
            ADD_FAILURE() << "expected a refusal of " << row["refused"].get<std::string>();
        } catch (const std::invalid_argument& e) {
            const std::string message = e.what();
            EXPECT_NE(message.find("route " + row["refused"].get<std::string>() + " = "),
                      std::string::npos) << message;
            EXPECT_NE(message.find("off the field"), std::string::npos) << message;
            EXPECT_EQ(message.find(center_phrase) != std::string::npos, pack_name == "fieldCenter")
                << message;
        }
    }
    tempo::Tempo::reset_for_testing();
}

// the slack is the circumradius of the footprint the robot is planned with,
// as Java and Python measure it: a hand-built config whose vertices reach
// farther than its clearance radius gets the vertices' reach.
TEST_F(ComposerTest, OffFieldSlackIsTheResolvedFootprintsCircumradius) {
    tempo::detail::RobotConfig config;
    config.robot_radius_m = 0.1;
    config.footprint_vertices = outline_of(tempo::RobotFootprint::rectangle(0.8, 0.6));  // 0.5 m
    tempo::Tempo::configure(config);
    tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(kPack));
    EXPECT_NO_THROW(tempo::Composer::start_at(-0.45, 10.0, 0.0));
    try {
        tempo::Composer::start_at(-0.55, 10.0, 0.0);
        FAIL() << "0.55 m over the line exceeds the 0.5 m circumradius";
    } catch (const std::invalid_argument& e) {
        EXPECT_NE(std::string(e.what()).find("at most 0.500 m"), std::string::npos) << e.what();
        EXPECT_NE(std::string(e.what()).find("x = -0.55 m"), std::string::npos) << e.what();
    }
}

// a negative tolerance is never met and a NaN one compares false, so either
// would run the leg to its timeout. Python refuses both; Java refuses the
// negative one (a NaN passes its `< 0` check).
TEST_F(ComposerTest, ArriveWithinRejectsNegativeAndNonFiniteTolerances) {
    auto leg = [] {
        return tempo::Composer::start_at(2.0, 10.0, 0.0).to(Translation2d{10.0, 10.0});
    };
    EXPECT_THROW(leg().arrive_within(-0.05, 0.1), std::invalid_argument);
    EXPECT_THROW(leg().arrive_within(0.05, -0.1), std::invalid_argument);
    EXPECT_THROW(leg().arrive_within(std::nan(""), 0.1), std::invalid_argument);
    EXPECT_THROW(leg().arrive_within(0.05, std::numeric_limits<double>::infinity()),
                 std::invalid_argument);
    EXPECT_NO_THROW(leg().arrive_within(0.0, 0.0));
}

// a config that states no footprint vertices is planned as a 32-gon circle of
// its clearance radius, as Java and Python plan it. The core builds its swept
// outline from vertices and uses that outline to apply a leg's extension.
// A radius-only config therefore needs vertices for .extension(...) to affect
// the plan.
TEST_F(ComposerTest, RadiusOnlyConfigReachesTheCoreAsACircleFootprint) {
    tempo::detail::RobotConfig config;
    config.robot_radius_m = 0.4;
    ASSERT_TRUE(config.footprint_vertices.empty());
    tempo::Tempo::configure(config);
    tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(kPack));

    auto a = tempo::detail::ComposerAccess::new_runtime(
        tempo::Composer::start_at(2.0, 10.0, 0.0)
            .to(Translation2d{10.0, 10.0})
            .extension(tempo::RobotExtension::front(0.5)));
    std::optional<std::string> json_text = tempo::TempoAutoTestAccess::route_json(*a);
    ASSERT_TRUE(json_text.has_value());
    const auto route = nlohmann::json::parse(*json_text);
    ASSERT_TRUE(route["config"].contains("footprint")) << *json_text;
    EXPECT_EQ(route["config"]["footprint"].size(), 32u);
    EXPECT_TRUE(route["config"]["footprintPlainCircle"].get<bool>());
    for (const auto& v : route["config"]["footprint"]) {
        EXPECT_NEAR(std::hypot(v[0].get<double>(), v[1].get<double>()), 0.4, 1e-9);
    }
    EXPECT_EQ(route["segments"][0]["extension"][0].get<double>(), 0.5);
}

// a route leaves its planning mode to the core, which runs a robot's mode
// unless TEMPO_PLANNING_MODE says otherwise; SimRun's runtime names the
// replay mode, so a simulation repeats tick for tick however fast it ticks.
TEST_F(ComposerTest, OnlyAReplayRuntimeNamesItsPlanningMode) {
    auto route = [] {
        return tempo::Composer::start_at(2.0, 10.0, 0.0).to(Translation2d{10.0, 10.0});
    };
    auto robot = tempo::detail::ComposerAccess::new_runtime(route());
    auto robot_text = tempo::TempoAutoTestAccess::route_json(*robot);
    ASSERT_TRUE(robot_text.has_value());
    EXPECT_FALSE(nlohmann::json::parse(*robot_text)["config"].contains("planningMode"));
    tempo::Composer composer = route();
    auto replay = tempo::detail::ComposerAccess::new_replay_runtime(composer);
    auto replay_text = tempo::TempoAutoTestAccess::route_json(*replay);
    ASSERT_TRUE(replay_text.has_value());
    EXPECT_EQ(nlohmann::json::parse(*replay_text)["config"]["planningMode"], "replay");
}

TEST_F(ComposerTest, ObstacleMarginReachesNativeRouteConfig) {
    for (double margin : {0.0, 0.10, 0.12}) {
        auto config = tempo::Tempo::config();
        config.obstacle_margin_m = margin;
        tempo::Tempo::configure(config);
        auto runtime = tempo::detail::ComposerAccess::new_runtime(
            tempo::Composer::start_at(2.0, 10.0, 0.0).to(Translation2d{10.0, 10.0}));
        auto text = tempo::TempoAutoTestAccess::route_json(*runtime);
        ASSERT_TRUE(text.has_value());
        EXPECT_EQ(nlohmann::json::parse(*text)["config"]["obstacleMarginM"], margin);
    }
}

// a TempoAuto built where the HAL reports robot hardware plans in robot mode
// whatever TEMPO_PLANNING_MODE says, with no TempoCommand or Setlist to say so
TEST_F(ComposerTest, ARuntimeBuiltOnARealRobotPlansInRobotMode) {
    tempo::detail::set_hal_report_for_test(true);
    auto robot = tempo::detail::ComposerAccess::new_runtime(
        tempo::Composer::start_at(2.0, 10.0, 0.0).to(Translation2d{10.0, 10.0}));
    tempo::detail::set_hal_report_for_test(std::nullopt);
    const bool recorded = tempo::detail::on_real_robot();
    auto text = tempo::TempoAutoTestAccess::route_json(*robot);
    tempo::detail::set_on_real_robot(false);
    ASSERT_TRUE(recorded);
    ASSERT_TRUE(text.has_value());
    EXPECT_EQ(nlohmann::json::parse(*text)["config"]["planningMode"], "robot");
}

TEST_F(ComposerTest, AngularLimitsStayStickyAndSerializeWithTheirLeg) {
    auto runtime = tempo::detail::ComposerAccess::new_runtime(
        tempo::Composer::start_at(2.0, 10.0, 0.0)
            .limits(4, 3, 2, 1.2, 2.4).to(3, 10).to(4, 10)
            .limits(4, 3, 2).to(5, 10));
    auto text = tempo::TempoAutoTestAccess::route_json(*runtime);
    ASSERT_TRUE(text.has_value());
    auto route = nlohmann::json::parse(*text);
    EXPECT_EQ(route["segments"][0]["constraints"][6], 1.2);
    EXPECT_EQ(route["segments"][1]["constraints"][7], 2.4);
    EXPECT_EQ(route["segments"][2]["constraints"].size(), 6u);
    for (double invalid : {-1.0, std::nan(""), std::numeric_limits<double>::infinity()}) {
        EXPECT_THROW(tempo::Composer::start_at(2, 10, 0).limits(4, 3, 2, invalid, 1), std::invalid_argument);
        EXPECT_THROW(tempo::Composer::start_at(2, 10, 0).limits(4, 3, 2, 1, invalid), std::invalid_argument);
    }
}

/// the wrapper's drain loop, headless: tick, collect what fired, advance the
/// blocking phases. Mirrors Java SkippedLegTest.pump.
std::vector<tempo::CommandHandle> pump(tempo::TempoAuto& a, const Pose2d& pose, int ticks) {
    std::vector<tempo::CommandHandle> scheduled;
    double t = 0.0;
    for (int i = 0; i < ticks && !a.is_complete(t); ++i) {
        GA::tick(a, pose, t);
        for (tempo::CommandHandle c : a.drain_pending_schedule_commands()) scheduled.push_back(c);
        const auto phase = a.phase();
        if (phase == tempo::TempoAuto::Phase::PreBlocking
                || phase == tempo::TempoAuto::Phase::PostBlocking) {
            a.drain_pending_blocking_commands();
            a.notify_blocking_done(t);
        }
        t += 0.02;
    }
    return scheduled;
}

// a leg with no plannable route is dropped so the auto cannot hang, and the
// drop is reported: skipped_segments() counts it, skipped_segment_indices()
// names it, and the leg's run_on_failure command fires even though a dropped
// leg never drives. The target below sits outside a keep-in box the robot
// cannot leave, so no route to it exists; the route then moves on to the
// reachable leg. Mirrors Java SkippedLegTest.
TEST_F(ComposerTest, AnUnplannableLegIsReportedAsSkippedAndFiresItsRunOnFailure) {
    int recover_storage = 0;
    tempo::CommandHandle recover = &recover_storage;
    const Pose2d start{2.0, 10.0, 0.0};
    auto a = tempo::detail::ComposerAccess::new_runtime(
        tempo::Composer::start_at(start)
            .origin_alliance(tempo::Alliance::Blue)
            .to(Translation2d{10.0, 10.0})
                .stay_within(tempo::Region::rectangle(1.0, 9.0, 5.0, 11.0))
                .give_up_after(3.0)
                .run_on_failure(recover)
            .to(Translation2d{4.0, 10.0}));

    const auto scheduled = pump(*a, start, 25);

    EXPECT_EQ(a->skipped_segments(), 1) << "the doomed leg must be reported as skipped";
    EXPECT_EQ(a->skipped_segment_indices(), std::vector<int>{0}) << "leg 0 has no route";
    EXPECT_EQ(std::count(scheduled.begin(), scheduled.end(), recover), 1)
        << "run_on_failure must fire once for a leg that never got to drive";
    EXPECT_EQ(a->current_segment(), 1) << "the following plannable leg must still run";
    EXPECT_TRUE(a->missed_segment_indices().empty());
}

TEST_F(ComposerTest, AHealthyRouteReportsNoSkippedOrMissedLegs) {
    const Pose2d start{2.0, 10.0, 0.0};
    auto a = tempo::detail::ComposerAccess::new_runtime(
        tempo::Composer::start_at(start).to(Translation2d{4.0, 10.0}));
    pump(*a, start, 25);
    EXPECT_EQ(a->skipped_segments(), 0);
    EXPECT_TRUE(a->skipped_segment_indices().empty());
    EXPECT_EQ(a->missed_segments(), 0);
}

// a leg whose deadline expires short of its target is missed. The counts are
// read without the list (a route with a failure listener asks every tick), so
// they must agree with it.
TEST_F(ComposerTest, LegsThatRunOutTheirDeadlineAreReportedAsMissed) {
    const Pose2d start{2.0, 10.0, 0.0};
    auto a = tempo::detail::ComposerAccess::new_runtime(
        tempo::Composer::start_at(start)
            .origin_alliance(tempo::Alliance::Blue)
            .to(Translation2d{10.0, 10.0})
                .stay_within(tempo::Region::rectangle(1.0, 9.0, 5.0, 11.0))
            .to(Translation2d{4.0, 10.0}).give_up_after(1.0)
            .to(Translation2d{6.0, 10.0}).give_up_after(1.0));

    pump(*a, start, 500);  // the robot never moves

    EXPECT_EQ(a->skipped_segment_indices(), std::vector<int>{0});
    EXPECT_EQ(a->skipped_segments(), 1);
    EXPECT_EQ(a->missed_segment_indices(), (std::vector<int>{1, 2}));
    EXPECT_EQ(a->missed_segments(), 2);
}

// remaining(1.0) fires once, on the first tick the robot is within a meter of
// the leg's target. The robot follows the reference the core expects, so the
// run is deterministic. Mirrors Java TriggerArmingTest.
TEST_F(ComposerTest, RemainingFiresOnceAMeterFromTheTarget) {
    int near_storage = 0;
    tempo::CommandHandle near = &near_storage;
    const Translation2d target{8.0, 10.0};
    auto composer = tempo::Composer::start_at(2.0, 10.0, 0.0);
    composer.origin_alliance(tempo::Alliance::Neutral)
        .to(target)
        .run(tempo::Condition::remaining(1.0), near);
    auto a = tempo::detail::ComposerAccess::new_runtime(composer);

    std::vector<double> fired_at_m;
    Pose2d pose{2.0, 10.0, 0.0};
    double t = 0.0;
    while (t <= 12.0 && !a->is_complete(t)) {
        GA::tick(*a, pose, t);
        for (tempo::CommandHandle c : a->drain_pending_schedule_commands()) {
            if (c == near) fired_at_m.push_back(std::hypot(target.x_m - pose.x_m, target.y_m - pose.y_m));
        }
        const auto phase = a->phase();
        if (phase == tempo::TempoAuto::Phase::PreBlocking
                || phase == tempo::TempoAuto::Phase::PostBlocking) {
            a->drain_pending_blocking_commands();
            a->notify_blocking_done(t);
        }
        if (auto expected = GA::expected_pose(*a, t)) pose = *expected;
        t += 0.02;
    }

    ASSERT_EQ(fired_at_m.size(), 1u);
    EXPECT_LE(fired_at_m[0], 1.0);
    EXPECT_GT(fired_at_m[0], 0.8);
}

// when the core refuses a route, the message carries the core's reason (read
// from tempo_last_error on the same thread) rather than a fixed text. A
// non-finite gain serialises as JSON null, which the core's route parser
// rejects by name.
TEST_F(ComposerTest, CoreRouteRejectionCarriesTheCoresReason) {
    tempo::detail::RobotConfig config;
    config.robot_radius_m = 0.4;
    config.gains.translation.kp = std::numeric_limits<double>::quiet_NaN();
    tempo::Tempo::configure(config);
    tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(kPack));
    auto a = tempo::detail::ComposerAccess::new_runtime(
        tempo::Composer::start_at(2.0, 10.0, 0.0).to(Translation2d{10.0, 10.0}));
    try {
        GA::tick(*a, Pose2d{2.0, 10.0, 0.0}, 0.0);
        FAIL() << "the core must refuse a route it cannot parse";
    } catch (const std::runtime_error& e) {
        const std::string what = e.what();
        EXPECT_NE(what.find("rejected this route"), std::string::npos) << what;
        EXPECT_NE(what.find("gains: expected a number"), std::string::npos)
            << "the core's own reason must follow the fixed text: " << what;
    }
}

// warm() builds the core runtime and takes the first plan from the
// runtime-frame start while the robot is still disabled, so enabling does
// not pay for it; warm_consistent() reports whether the alliance that plan
// was taken in is still the live one. A warm after the auto has ticked never
// rewinds a live auto.
TEST_F(ComposerTest, WarmTakesTheFirstPlanAndTracksTheAllianceSource) {
    tempo::Alliance live = tempo::Alliance::Blue;
    tempo::detail::alliance_source_for_testing([&] { return live; });
    auto a = tempo::detail::ComposerAccess::new_runtime(
        tempo::Composer::start_at(2.0, 10.0, 0.0).to(Translation2d{10.0, 10.0}));
    EXPECT_FALSE(tempo::TempoAutoTestAccess::native_engaged(*a));

    a->warm();
    EXPECT_TRUE(tempo::TempoAutoTestAccess::native_engaged(*a));
    EXPECT_EQ(a->phase(), tempo::TempoAuto::Phase::NotStarted);
    EXPECT_FALSE(GA::planned_poses(*a, 50).empty()) << "warm must take the first plan";
    ASSERT_TRUE(a->runtime_alliance().has_value());
    EXPECT_EQ(*a->runtime_alliance(), tempo::Alliance::Blue);
    EXPECT_TRUE(a->warm_consistent());

    live = tempo::Alliance::Red;
    EXPECT_FALSE(a->warm_consistent()) << "a runtime warmed for the other colour is stale";

    // Already running: warm() leaves the clock where the first tick anchored it.
    GA::tick(*a, Pose2d{2.0, 10.0, 0.0}, 0.5);
    a->warm();
    EXPECT_DOUBLE_EQ(a->auto_elapsed_s(0.5), 0.0);
}

TEST_F(ComposerTest, WarmLeavesGuardsAndHooksForTheFirstEnabledTick) {
    int guard_calls = 0;
    int hook_calls = 0;
    int trigger_storage = 0;
    tempo::CommandHandle trigger = &trigger_storage;
    bool enabled = false;
    auto route = [&] {
        return tempo::detail::ComposerAccess::new_runtime(
            tempo::Composer::start_at(2.0, 10.0, 0.0)
                .origin_alliance(tempo::Alliance::Neutral)
                .control(tempo::Control::custom([&](const tempo::ControlContext& context) {
                    ++hook_calls;
                    return ChassisSpeeds(GA::suggested(context));
                }))
                .to(Translation2d{8.0, 10.0})
                .end_when([&] { ++guard_calls; return !enabled; })
                .run(tempo::Condition::match_time(0.0), trigger)
                .to(Translation2d{12.0, 10.0}));
    };
    auto warm = route();
    auto cold = route();
    warm->warm();
    warm->warm();
    EXPECT_EQ(guard_calls, 0);
    EXPECT_EQ(hook_calls, 0);
    EXPECT_EQ(warm->phase(), tempo::TempoAuto::Phase::NotStarted);
    EXPECT_TRUE(std::isnan(warm->auto_elapsed_s(12.0)));
    EXPECT_TRUE(warm->drain_pending_blocking_commands().empty());
    EXPECT_TRUE(warm->drain_pending_schedule_commands().empty());
    EXPECT_FALSE(GA::planned_poses(*warm, 8).empty());
    enabled = true;
    for (double now : {12.0, 12.02, 12.1}) {
        auto a = GA::tick(*warm, Pose2d{2.0, 10.0, 0.0}, now);
        auto b = GA::tick(*cold, Pose2d{2.0, 10.0, 0.0}, now);
        EXPECT_DOUBLE_EQ(a.vx_mps, b.vx_mps);
        EXPECT_DOUBLE_EQ(a.vy_mps, b.vy_mps);
        EXPECT_DOUBLE_EQ(a.omega_rad_ps, b.omega_rad_ps);
        EXPECT_EQ(warm->current_segment(), 0);
        EXPECT_EQ(warm->drain_pending_schedule_commands(), cold->drain_pending_schedule_commands());
    }
}

TEST_F(ComposerTest, NonfiniteTicksRunNoRobotCodeAndOnlyAFiniteClockStartsTheAuto) {
    for (bool started : {false, true}) {
        int calls = 0;
        // a leg's Condition::when trigger, an aim's when activation and an aim supplier
        int when_calls = 0;
        int aim_when_calls = 0;
        int supplier_calls = 0;
        int hook = 0;
        auto auto_run = tempo::detail::ComposerAccess::new_runtime(
            tempo::Composer::start_at(2.0, 10.0, 0.0)
                .origin_alliance(tempo::Alliance::Neutral)
                .control(tempo::Control::custom([&](const tempo::ControlContext&) {
                    ++calls;
                    return ChassisSpeeds{1.0, 0.0, 0.0};
                }))
                .to(Translation2d{8.0, 10.0})
                .end_when([&] { ++calls; return false; })
                .run(tempo::Condition::when([&] { ++when_calls; return false; }), &hook)
                .aim_target(tempo::Condition::when([&] { ++aim_when_calls; return false; }),
                            []() -> std::optional<double> { return std::numbers::pi / 2; })
                .aim_target([&]() -> std::optional<double> {
                    ++supplier_calls;
                    return 0.0;
                }));
        if (started) {
            GA::tick(*auto_run, Pose2d{2.0, 10.0, 0.0}, 10.0);
            EXPECT_GT(when_calls, 0);
            EXPECT_GT(aim_when_calls, 0);
            EXPECT_GT(supplier_calls, 0);
        }
        calls = 0;
        when_calls = 0;
        aim_when_calls = 0;
        supplier_calls = 0;
        const double nan = std::numeric_limits<double>::quiet_NaN();
        for (const auto& input : std::vector<std::pair<Pose2d, double>>{
                 {{2.0, 10.0, 0.0}, nan}, {{nan, 10.0, 0.0}, 10.02},
                 {{2.0, 10.0, nan}, 10.02}}) {
            const auto output = GA::tick(*auto_run, input.first, input.second);
            EXPECT_DOUBLE_EQ(output.vx_mps, 0.0);
            EXPECT_DOUBLE_EQ(output.vy_mps, 0.0);
            EXPECT_DOUBLE_EQ(output.omega_rad_ps, 0.0);
            EXPECT_EQ(calls, 0);
            EXPECT_EQ(when_calls, 0) << "a Condition::when trigger sampled without a pose";
            EXPECT_EQ(aim_when_calls, 0) << "an aim's when sampled without a pose";
            EXPECT_EQ(supplier_calls, 0) << "an aim supplier sampled without a pose";
            if (!started && std::isnan(input.second)) {
                EXPECT_TRUE(std::isnan(auto_run->auto_elapsed_s(10.0)));
            }
        }
        // a tick without a pose is a loop of the auto: it starts the auto clock,
        // and still runs no end_when guard or controller.
        EXPECT_NEAR(auto_run->auto_elapsed_s(10.04), started ? 0.04 : 0.02, 1e-9);
        EXPECT_DOUBLE_EQ(GA::tick(*auto_run, Pose2d{2.0, 10.0, 0.0}, 10.04).vx_mps, 1.0);
        EXPECT_EQ(calls, 2);
        EXPECT_GT(when_calls, 0) << "the next tick with a pose samples the trigger";
        EXPECT_GT(aim_when_calls, 0) << "and the aim's when";
        EXPECT_GT(supplier_calls, 0) << "and the aim supplier";
    }
}

TEST_F(ComposerTest, WarmOffersBlockingHooksOnlyAfterTheFirstTick) {
    int before_storage = 0;
    tempo::CommandHandle before = &before_storage;
    auto auto_run = tempo::detail::ComposerAccess::new_runtime(
        tempo::Composer::start_at(2.0, 10.0, 0.0)
            .origin_alliance(tempo::Alliance::Neutral)
            .to(Translation2d{8.0, 10.0}).run_before(before));
    auto_run->warm();
    EXPECT_TRUE(auto_run->drain_pending_blocking_commands().empty());
    GA::tick(*auto_run, Pose2d{2.0, 10.0, 0.0}, 15.0);
    EXPECT_EQ(auto_run->drain_pending_blocking_commands(), std::vector<tempo::CommandHandle>{before});
}

TEST_F(ComposerTest, BuildsMultiSegmentAuto) {
    auto a = tempo::detail::ComposerAccess::new_runtime(
        tempo::Composer::start_at(2.0, 10.0, 0.0)
                 .speed(tempo::Speed::Full)
                 .to(Translation2d{10.0, 10.0})
                 .to(Translation2d{15.0, 10.0}));
    EXPECT_EQ(a->segment_count(), 2);
    EXPECT_EQ(a->phase(), tempo::TempoAuto::Phase::NotStarted);
    EXPECT_FALSE(a->is_complete(0.0));
}

TEST_F(ComposerTest, PerSegmentReplanningIsStickyAndOverridable) {
    tempo::ReplanSettings looser{true, 0.5, 0.1, 0.25};
    auto composer = tempo::Composer::start_at(2.0, 10.0, 0.0);
    composer.to(Translation2d{6.0, 10.0});
    composer.to(Translation2d{10.0, 10.0}).no_replanning();
    composer.to(Translation2d{12.0, 10.0});  // sticky: still disabled
    composer.to(Translation2d{14.0, 10.0}).replanning(looser);
    composer.to(Translation2d{16.0, 10.0}).replanning(std::nullopt);
    auto a = tempo::detail::ComposerAccess::new_runtime(composer);
    const auto& segs = a->segments_view();
    EXPECT_FALSE(segs[0].replan_settings.has_value());
    ASSERT_TRUE(segs[1].replan_settings.has_value());
    EXPECT_FALSE(segs[1].replan_settings->enabled);
    EXPECT_FALSE(segs[2].replan_settings->enabled);   // sticky
    ASSERT_TRUE(segs[3].replan_settings.has_value());
    EXPECT_EQ(*segs[3].replan_settings, looser);
    EXPECT_FALSE(segs[4].replan_settings.has_value()); // back to global
}

TEST_F(ComposerTest, TickDrivesThroughPhases) {
    void* cmd = reinterpret_cast<void*>(0x1);  // opaque command handle
    auto a = tempo::detail::ComposerAccess::new_runtime(
        tempo::Composer::start_at(2.0, 10.0, 0.0)
                 .to(Translation2d{10.0, 10.0})
                    .run_before(cmd));

    // first tick: NOT_STARTED -> PRE_BLOCKING; speeds are zero.
    auto speeds = GA::tick(*a, Pose2d{2.0, 10.0, 0.0}, 0.0);
    EXPECT_EQ(a->phase(), tempo::TempoAuto::Phase::PreBlocking);
    EXPECT_DOUBLE_EQ(speeds.vx_mps, 0.0);

    // wrapper picks up the runBefore command.
    auto blocking = a->drain_pending_blocking_commands();
    ASSERT_EQ(blocking.size(), 1u);
    EXPECT_EQ(blocking[0], cmd);

    // after the command finishes -> DRIVING.
    a->notify_blocking_done(0.02);
    EXPECT_EQ(a->phase(), tempo::TempoAuto::Phase::Driving);

    auto driving = GA::tick(*a, Pose2d{2.0, 10.0, 0.0}, 0.04);
    EXPECT_TRUE(std::isfinite(driving.vx_mps));
}

TEST_F(ComposerTest, StayWithinNamedZonePopulatesSegment) {
    auto a = tempo::detail::ComposerAccess::new_runtime(
        tempo::Composer::start_at(6.0, 4.0, 0.0)
                 .to(Translation2d{12.0, 4.0})
                    .stay_within(tempo::Zone::named("midZone")));
    ASSERT_EQ(a->segments_view().size(), 1u);
    EXPECT_EQ(a->segments_view()[0].keep_in.size(), 1u);
}

TEST_F(ComposerTest, StayWithinUnknownElementThrows) {
    EXPECT_THROW(
        tempo::Composer::start_at(6.0, 4.0, 0.0)
            .to(Translation2d{12.0, 4.0})
            .stay_within(tempo::Zone::named("nope")),
        std::runtime_error);
}

TEST_F(ComposerTest, RequiresStartAndSegment) {
    EXPECT_THROW(tempo::detail::ComposerAccess::new_runtime(tempo::Composer()), std::logic_error);
    EXPECT_THROW(
        tempo::detail::ComposerAccess::new_runtime(
            tempo::Composer::start_at(0.0, 0.0, 0.0)),
        std::logic_error);
}

TEST_F(ComposerTest, ConfigAccessorReturnsTheValuesThatWereConfigured) {
    tempo::detail::RobotConfig cfg;
    cfg.robot_radius_m = 0.42;
    cfg.default_translation_tolerance_m = 0.11;
    tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(kPack));
    tempo::Tempo::configure(cfg);
    const tempo::detail::RobotConfig& c = tempo::Tempo::config();
    EXPECT_DOUBLE_EQ(c.robot_radius_m, 0.42);
    EXPECT_DOUBLE_EQ(c.default_translation_tolerance_m, 0.11);
}

} // namespace
