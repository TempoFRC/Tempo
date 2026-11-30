// the aim evaluator under a mecanum turn limit against the core's parity table
// tests/fixtures/api/mecanumAimLimit.json, which the Java and Python evaluators
// replay too (MecanumAimLimitTest, test_mecanum_aim_limit.py), and a standalone
// replanner that reads the limit from its native handle.

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <fstream>
#include <limits>
#include <numbers>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <nlohmann/json.hpp>

#include "Native.h"
#include "tempo/AimEvaluator.h"
#include "tempo/Tempo.h"
#include "geometry.h"

namespace tempo::detail {
struct AimEvaluatorTestAccess {
    static void plan_fixed_aims(tempo::detail::AimEvaluator& evaluator, double tolerance, bool fixed) { evaluator.plan_fixed_aims(tolerance, fixed); }
};
}

namespace {

constexpr double kTolerance = 1e-12;
constexpr int kTicks = 5;
constexpr double kLoopS = 0.02;
// Sample after translation stops so the planned heading is constant.
constexpr double kAtRestS = 10.0;

constexpr const char* kOpenField = R"toml(
[meta]
name = "Mecanum aims"
year = 2026
schemaVersion = 1
tempoVersion = "^1.0"

[field]
lengthM = 20.0
widthM = 10.0
origin = "alwaysBlue"

[mirroring.alliance]
strategy = "centerRotate"
fieldCenterM = [10.0, 5.0]

[mirroring.naming]
allianceSwaps = []
symmetrySwaps = []
)toml";

nlohmann::json table() {
    std::ifstream file(std::string(TEMPO_REPO_ROOT) + "/tests/fixtures/api/mecanumAimLimit.json");
    EXPECT_TRUE(file.good()) << "tests/fixtures/api/mecanumAimLimit.json is missing";
    return nlohmann::json::parse(file);
}

std::optional<double> optional(const nlohmann::json& value) {
    if (value.is_null()) return std::nullopt;
    return value.get<double>();
}

TEST(MecanumAimLimitTest, LiveInterruptionRejoinsAMovingPlan) {
    for (const auto name : {"movingPlanRejoin", "tightMovingPlanRejoin", "faceTravelMovingPlanRejoin"}) {
        const auto scenario = table()[name];
        const double rate = scenario["rate"];
        bool armed = false;
        auto aim = tempo::detail::Aim::heading([] { return std::optional<double>{1.0}; })
            .when(tempo::Condition::when([&] { return armed; }));
        tempo::detail::AimEvaluator evaluator({aim}, nullptr, {0.0, 0.0}, {10.0, 0.0}, std::nullopt, 0.0, 4.0);
        tempo::detail::AimEvaluatorTestAccess::plan_fixed_aims(evaluator, scenario["rotationTolerance"], !scenario.value("faceTravel", false));
        for (const auto& row : scenario["ticks"]) {
            armed = row["armed"];
            const double time = row["t"];
            const double actual = evaluator.override_rad({0.0, 0.0, 0.0}, time, [] { return 0.0; },
                [&] { return rate * time; }, [&] {
                    return std::optional{std::pair<double, double>{scenario["limit"][0], scenario["limit"][1]}};
                }, rate);
            if (row["expected"].is_null()) EXPECT_TRUE(std::isnan(actual)) << row.dump();
            else EXPECT_NEAR(actual, row["expected"].get<double>(), kTolerance);
        }
    }
}

TEST(MecanumAimLimitTest, ProportionalSaturationMatchesTheCore) {
    std::ifstream file(std::string(TEMPO_REPO_ROOT) + "/tests/fixtures/api/mecanumSaturation.json");
    ASSERT_TRUE(file.good());
    const auto fixture = nlohmann::json::parse(file);
    for (const auto& row : fixture["cases"]) {
        const auto command = row["command"].get<std::array<double, 3>>();
        const auto previous = row["previous"].get<std::array<double, 3>>();
        double out[3] = {};
        ASSERT_EQ(1, tempo::native::symbols().mecanum_limit_command(
            row["efficiency"], row["radius"], row["margin"], row["speed"], row["acceleration"], row["dt"],
            command.data(), previous.data(), out));
        for (int i = 0; i < 3; ++i) EXPECT_NEAR(out[i], row["expected"][i].get<double>(), kTolerance);
    }
}

TEST(MecanumAimLimitTest, LimitedStepsMatchTheCore) {
    const nlohmann::json steps = table()["steps"];
    ASSERT_FALSE(steps.empty());
    for (const auto& step : steps) {
        double out[2] = {0.0, 0.0};
        ASSERT_EQ(1, tempo::native::symbols().aim_limited_step(
            step["from"].get<double>(), step["target"].get<double>(),
            step["lastRate"].get<double>(), step["dt"].get<double>(),
            step["rate"].get<double>(), step["acceleration"].get<double>(), out));
        EXPECT_NEAR(out[0], step["expectedHeading"].get<double>(), kTolerance) << step.dump();
        EXPECT_NEAR(out[1], step["expectedRate"].get<double>(), kTolerance) << step.dump();
    }
}

TEST(MecanumAimLimitTest, AimScenariosMatchTheCore) {
    const nlohmann::json scenarios = table()["scenarios"];
    ASSERT_FALSE(scenarios.empty());
    for (const auto& scenario : scenarios) {
        const std::string name = scenario["name"].get<std::string>();
        const nlohmann::json& ticks = scenario["ticks"];
        // one aim on a state condition: armed while the tick says so. Its
        // target and cap are the same on every tick of a scenario.
        const std::optional<double> target = optional(ticks[0]["target"]);
        const std::optional<double> cap = optional(ticks[0]["cap"]);
        bool armed = false;
        double planned = std::numeric_limits<double>::quiet_NaN();
        std::optional<std::pair<double, double>> limit;
        tempo::detail::Aim aim =
            tempo::detail::Aim::heading([&target] { return target; })
                .when(tempo::Condition::when([&armed] { return armed; }));
        if (cap) aim = aim.turning_at(*cap);
        tempo::detail::AimEvaluator evaluator({aim}, nullptr, Translation2d{0.0, 0.0},
                                      Translation2d{10.0, 0.0}, std::nullopt, 0.0,
                                      scenario["maxRateRadS"].get<double>());
        const Pose2d pose{1.0, 0.0, 0.0};
        for (const auto& tick : ticks) {
            ASSERT_EQ(optional(tick["target"]), target) << name << ": one target per scenario";
            ASSERT_EQ(optional(tick["cap"]), cap) << name << ": one cap per scenario";
            const double t = tick["t"].get<double>();
            armed = tick["armed"].get<bool>();
            planned = tick["planned"].get<double>();
            limit.reset();
            if (!tick["limit"].is_null()) {
                limit = std::pair<double, double>{tick["limit"][0].get<double>(),
                                                  tick["limit"][1].get<double>()};
            }
            const double commanded = evaluator.override_rad(
                pose, t, [] { return 0.0; }, [&planned] { return planned; },
                [&limit] { return limit; });
            const std::optional<double> expected = optional(tick["expected"]);
            if (!expected) {
                EXPECT_TRUE(std::isnan(commanded)) << name << " at " << t << ": " << commanded;
            } else {
                ASSERT_FALSE(std::isnan(commanded))
                    << name << " at " << t << ": none, expected " << *expected;
                EXPECT_NEAR(commanded, *expected, kTolerance) << name << " at " << t;
            }
        }
    }
}

tempo::detail::RobotConfig swerve_config() {
    tempo::detail::RobotConfig c;
    c.robot_radius_m = 0.4;
    return c;
}

tempo::detail::RobotConfig mecanum_config() {
    tempo::detail::RobotConfig c = swerve_config();
    c.drivetrain_type = tempo::DrivetrainType::Mecanum;
    c.mecanum = tempo::MecanumSettings{0.6, std::nullopt};
    return c;
}

tempo::Replanner replanner(const tempo::GamePack& pack, const tempo::detail::RobotConfig& cfg) {
    return tempo::detail::ReplannerTestAccess::build(pack, cfg, tempo::Alliance::Neutral,
        tempo::detail::HeadingSpec::hold(0), {4, 4, 0}, {7, 4}, 0, 0,
        {}, {}, {}, {}, tempo::Control::standard(), tempo::CurveStyle::Smooth,
        {}, {tempo::detail::Aim::heading([] { return std::optional<double>(std::numbers::pi / 2); })}, std::nullopt,
        tempo::RobotExtension::none());
}

TEST(MecanumAimLimitTest, FixedPointAimIsNativePlannedRotation) {
    const auto pack = tempo::GamePack::from_toml(kOpenField);
    auto r = tempo::detail::ReplannerTestAccess::build(pack, mecanum_config(), tempo::Alliance::Neutral,
        tempo::detail::HeadingSpec::hold(0), {4, 4, 0}, {7, 4}, 0, 0,
        {}, {}, {}, {}, tempo::Control::standard(), tempo::CurveStyle::Smooth,
        {}, {tempo::detail::Aim::toward(Translation2d{4, 1000})}, std::nullopt, tempo::RobotExtension::none());
    ASSERT_TRUE(GA::target_pose(r, 0.0));
    ASSERT_TRUE(GA::target_pose(r, 60.0));
    EXPECT_NEAR(GA::target_pose(r, 0.0)->heading_rad, 0.0, 1e-12);
    EXPECT_NEAR(GA::target_pose(r, 60.0)->heading_rad, std::atan2(996.0, -3.0), 1e-6);
    EXPECT_TRUE(std::isnan(tempo::detail::ReplannerTestAccess::heading_override(r, {4,4,0}, 0.0)));
}

TEST(MecanumAimLimitTest, FaceTravelKeepsFixedPointAimsReactive) {
    const auto pack = tempo::GamePack::from_toml(kOpenField);
    auto r = tempo::detail::ReplannerTestAccess::build(pack, mecanum_config(), tempo::Alliance::Neutral,
        tempo::detail::HeadingSpec::face_travel_at(0), {4, 4, 0}, {7, 4}, 0, 0,
        {}, {}, {}, {}, tempo::Control::standard(), tempo::CurveStyle::Smooth,
        {}, {tempo::detail::Aim::toward(Translation2d{4, 1000})}, std::nullopt, tempo::RobotExtension::none());
    EXPECT_TRUE(std::isfinite(tempo::detail::ReplannerTestAccess::heading_override(r, {4,4,0}, 0.0)));
    EXPECT_GT(tempo::detail::ReplannerTestAccess::heading_override(r, {4,4,0}, 0.02), 0.0);
    bool armed = true;
    auto gated = tempo::detail::ReplannerTestAccess::build(pack, mecanum_config(), tempo::Alliance::Neutral,
        tempo::detail::HeadingSpec::face_travel_at(0), {4, 4, 0}, {7, 4}, 0, 0,
        {}, {}, {}, {}, tempo::Control::standard(), tempo::CurveStyle::Smooth,
        {}, {tempo::detail::Aim::toward(Translation2d{4, 1000}).when(tempo::Condition::when([&] { return armed; }))},
        std::nullopt, tempo::RobotExtension::none());
    tempo::detail::ReplannerTestAccess::heading_override(gated, {4,4,0}, 0.0);
    EXPECT_GT(tempo::detail::ReplannerTestAccess::heading_override(gated, {4,4,0}, 0.02), 0.0);
    armed = false;
    EXPECT_TRUE(std::isnan(tempo::detail::ReplannerTestAccess::heading_override(gated, {4,4,0}, 0.04)));
}

// the heading override over the replanner's first ticks, at rest on the end.
std::array<double, kTicks> headings(tempo::Replanner& r) {
    std::array<double, kTicks> out{};
    for (int i = 0; i < kTicks; ++i) {
        out[i] = tempo::detail::ReplannerTestAccess::heading_override(r, {7, 4, 0}, kAtRestS + kLoopS * i);
        EXPECT_TRUE(std::isfinite(out[i])) << "the aim steers at tick " << i;
    }
    return out;
}

TEST(MecanumAimLimitTest, AMecanumReplannerSteersItsAimUnderTheWheelLimit) {
    auto pack = tempo::GamePack::from_toml(kOpenField);
    auto r = replanner(pack, mecanum_config());
    ASSERT_TRUE(r.has_reactive_rotation());
    const auto h = headings(r);
    // from rest, each loop's turn rate changes by at most the limit's
    // acceleration, the limit the native handle gives for that loop.
    double previous_rate = 0.0;
    for (int i = 1; i < kTicks; ++i) {
        const auto limit = tempo::detail::ReplannerTestAccess::aim_turn_limit(r, kAtRestS + kLoopS * i);
        ASSERT_TRUE(limit.has_value()) << "a mecanum replanner limits the turn";
        const double rate = (h[i] - h[i - 1]) / kLoopS;
        EXPECT_GT(rate, 0.0) << "turning toward the aim at tick " << i;
        EXPECT_LE(rate, limit->first + 1e-9) << "tick " << i;
        EXPECT_LE(rate - previous_rate, limit->second * kLoopS + 1e-9) << "tick " << i;
        previous_rate = rate;
    }
    EXPECT_LT(h[kTicks - 1], std::numbers::pi / 2) << "still short of the aim";
}

TEST(MecanumAimLimitTest, ASwerveReplannerSteersItsAimAsBefore) {
    auto pack = tempo::GamePack::from_toml(kOpenField);
    auto swerve = replanner(pack, swerve_config());
    auto mecanum = replanner(pack, mecanum_config());
    EXPECT_FALSE(tempo::detail::ReplannerTestAccess::aim_turn_limit(swerve, 0.0).has_value())
        << "a swerve turn has no wheel limit";
    const auto plain = headings(swerve);
    const auto limited = headings(mecanum);
    // the plain command slews at a constant rate, or takes the aim's heading at
    // once with no angular-velocity limit; the limited one starts from rest.
    const double first = plain[1] - plain[0];
    for (int i = 2; i < kTicks; ++i) {
        const double step = plain[i] - plain[i - 1];
        EXPECT_TRUE(std::abs(step - first) <= 1e-12 || plain[i] == plain[kTicks - 1])
            << "tick " << i << ": " << step << " rad after " << first << " rad";
    }
    EXPECT_LT(std::numbers::pi / 2 - plain[kTicks - 1], std::numbers::pi / 2 - limited[kTicks - 1]);
}

} // namespace
