// the freeze-time line for limits above Speed::Full and the default angular limits,
// against the tables Java and Python replay too (limitsAboveFull.json and
// defaultAngularLimits.json); and which legs a route's limits reach: the leg a
// Tempo::to starter opens takes the speed(...) or limits(...) written before the
// route's next to(...), every other open leg keeps its own. Mirrors the Java
// LimitsFixtureTest and LimitsRoutingTest.
#include <gtest/gtest.h>

#include "console_capture.h"

#include <array>
#include <cmath>
#include <fstream>
#include <limits>
#include <map>
#include <numbers>
#include <optional>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "internal/AngularDefaults.h"
#include "internal/ComposerAccess.h"
#include "internal/LimitsCheck.h"
#include "geometry.h"
#include "tempo/Tempo.h"
#include "tempo/sim/SimRun.h"
#include "tempo/SwerveModules.h"
#include "tempo/TempoConfig.h"

namespace {

using json = nlohmann::json;
namespace angular = tempo::detail::angular_defaults;
namespace check = tempo::detail::limits_check;

const json& table(const std::string& name) {
    static std::map<std::string, json> parsed;
    const auto [entry, added] = parsed.try_emplace(name);
    if (added) {
        std::ifstream file(std::string(TEMPO_REPO_ROOT) + "/tests/fixtures/api/" + name);
        entry->second = json::parse(file);
    }
    return entry->second;
}

std::array<double, 3> triple(const json& value) {
    return {value[0].get<double>(), value[1].get<double>(), value[2].get<double>()};
}

std::vector<std::array<double, 2>> points(const json& value) {
    std::vector<std::array<double, 2>> out;
    if (value.is_null()) return out;
    for (const auto& point : value) out.push_back({point[0].get<double>(), point[1].get<double>()});
    return out;
}

double number(const json& value) {
    if (value.is_string() && value.get<std::string>() == "inf") {
        return std::numeric_limits<double>::infinity();
    }
    return value.get<double>();
}

void expect_close(double expected, double actual, const std::string& what) {
    EXPECT_NEAR(actual, expected, std::abs(expected) * 1e-12) << what;
}

TEST(LimitsFixtureTest, TheLineForLimitsAboveFullMatchesTheTable) {
    for (const auto& c : table("limitsAboveFull.json")["cases"]) {
        std::vector<check::Limits> legs;
        for (const auto& leg : c["legs"]) legs.push_back(triple(leg));
        const std::optional<std::string> route = c["route"].is_null()
            ? std::nullopt : std::optional<std::string>(c["route"].get<std::string>());
        const std::optional<std::string> expected = c["expected"].is_null()
            ? std::nullopt : std::optional<std::string>(c["expected"].get<std::string>());
        EXPECT_EQ(check::line(route, triple(c["full"]), legs), expected)
            << c["name"].get<std::string>();
    }
}

TEST(LimitsFixtureTest, TheDriveRadiusMatchesTheTable) {
    for (const auto& c : table("defaultAngularLimits.json")["radius"]) {
        const std::string name = c["name"].get<std::string>();
        const std::string kind = c["kind"].get<std::string>();
        const double robot = c["robotRadius"].get<double>();
        double radius = 0.0;
        if (kind == "mecanum") {
            const std::optional<double> stated = c["mecanumTurnRadius"].is_null()
                ? std::nullopt : std::optional<double>(c["mecanumTurnRadius"].get<double>());
            radius = angular::mecanum_radius_m(stated, points(c["vertices"]), robot);
        } else if (kind == "swerve") {
            radius = angular::swerve_radius_m(points(c["moduleOffsets"]), robot);
        }
        expect_close(c["expected"].get<double>(), radius, name);
    }
}

TEST(LimitsFixtureTest, TheDefaultAngularAccelerationMatchesTheTable) {
    for (const auto& c : table("defaultAngularLimits.json")["acceleration"]) {
        const std::string name = c["name"].get<std::string>();
        std::optional<std::array<double, 6>> frame;
        if (!c["frame"].is_null()) {
            const json bumpers = c["bumpers"].is_null() ? json::array({0.0, 0.0, 0.0, 0.0})
                                                        : c["bumpers"];
            frame = std::array<double, 6>{c["frame"][0].get<double>(), c["frame"][1].get<double>(),
                bumpers[0].get<double>(), bumpers[1].get<double>(), bumpers[2].get<double>(),
                bumpers[3].get<double>()};
        }
        const std::optional<double> stated = c["mecanumTurnRadius"].is_null()
            ? std::nullopt : std::optional<double>(c["mecanumTurnRadius"].get<double>());
        const std::string kind = c["kind"].get<std::string>();
        expect_close(c["expected"].get<double>(),
                     angular::acceleration_radps2(kind.c_str(), points(c["moduleOffsets"]),
                         points(c["vertices"]), frame, stated, c["robotRadius"].get<double>(),
                         c["acceleration"].get<double>()),
                     name);
    }
}

TEST(LimitsFixtureTest, TheDefaultAngularLimitsMatchTheTable) {
    for (const auto& c : table("defaultAngularLimits.json")["limits"]) {
        const std::string name = c["name"].get<std::string>();
        const std::array<double, 2> derived{
            angular::caps(c["radius"].get<double>(), c["velocity"].get<double>(), 0.0)[0],
            c["derivedAcceleration"].get<double>()};
        for (std::size_t which = 0; which < 2; ++which) {
            expect_close(c["expected"][which].get<double>(),
                         angular::effective(number(c["stated"][which]), derived[which]),
                         name + (which == 0 ? " velocity" : " acceleration"));
        }
    }
}

TEST(LimitsFixtureTest, ARobotConfigRunsUnderTheTablesAngularLimits) {
    for (const auto& c : table("defaultAngularLimits.json")["configs"]) {
        const std::string name = c["name"].get<std::string>();
        const tempo::detail::RobotConfig config = tempo::detail::resolve(
            tempo::TempoConfig{}
                .with_module(tempo::SwerveModules::SDS::MK4i(tempo::SwerveModules::SdsMk4iGear::L2,
                                                             tempo::DcMotor::kraken_x60_foc(),
                                                             c["currentLimitA"].get<double>()))
                .with_mass(c["massKg"].get<double>())
                .with_module_offsets(points(c["moduleOffsets"]))
                .with_frame(c["frameWidthLength"][0].get<double>(),
                            c["frameWidthLength"][1].get<double>())
                .with_bumpers(tempo::BumperConfigs{}.thickness(c["bumpersM"].get<double>())));
        expect_close(c["expected"][0].get<double>(), angular::velocity_radps(config),
                     name + " velocity");
        expect_close(c["expected"][1].get<double>(), angular::acceleration_radps2(config),
                     name + " acceleration");
    }
}

constexpr double kInch = 0.0254;

class LimitsRoutingTest : public ::testing::Test {
protected:
    void SetUp() override {
        const double offset = 10.625 * kInch;
        tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::load(std::string(TEMPO_REPO_ROOT) + "/assets/fields/rebuilt-2026.toml"));
        tempo::Tempo::configure(
            tempo::TempoConfig{}
                .with_module(tempo::ModuleConfigs{}.wheel_radius(2 * kInch).top_speed(4.81584).cof(2.0)
                                 .motor(tempo::DcMotor::kraken_x60_foc()).ratio(6.03)
                                 .stator_current_limit(100.0))
                .with_mass(60.6226203)
                .with_module_offsets({{offset, offset}, {offset, -offset}, {-offset, offset},
                                      {-offset, -offset}})
                .with_lag(0.020)
                .with_frame(27.5 * kInch, 27.0 * kInch)
                .with_bumpers(tempo::BumperConfigs{}.front_thickness(3.5 * kInch)
                                  .back_thickness(3.0 * kInch).left_thickness(3.5 * kInch)
                                  .right_thickness(3.5 * kInch)));
    }
    void TearDown() override { tempo::Tempo::reset_for_testing(); }

    static tempo::TrajectoryConstraints limits(tempo::Composer& route, std::size_t leg) {
        return tempo::detail::ComposerAccess::segments(
            tempo::detail::ComposerAccess::freeze(route)).at(leg).constraints;
    }

    static void expect_limits(const tempo::TrajectoryConstraints& expected,
                              const tempo::TrajectoryConstraints& actual, const char* what) {
        EXPECT_EQ(actual.max_velocity_mps, expected.max_velocity_mps) << what;
        EXPECT_EQ(actual.max_acceleration_mps2, expected.max_acceleration_mps2) << what;
        EXPECT_EQ(actual.max_centripetal_mps2, expected.max_centripetal_mps2) << what;
    }

    static tempo::TrajectoryConstraints route_limits() { return {2, 6, 8, 0, 0}; }
    static tempo::TrajectoryConstraints level(tempo::Speed speed) {
        return tempo::speed_of(speed, tempo::Tempo::config());
    }
};

TEST_F(LimitsRoutingTest, TheLegATempoToStarterOpensTakesTheLimitsAfterIt) {
    tempo::Composer limited =
        tempo::Tempo::to(2.0, 7.0, std::numbers::pi / 2).limits(2, 6, 8);
    expect_limits(route_limits(), limits(limited, 0), "limits");
    tempo::Composer half =
        tempo::Tempo::to(2.0, 7.0, std::numbers::pi / 2).speed(tempo::Speed::Half);
    expect_limits(level(tempo::Speed::Half), limits(half, 0), "speed");
}

TEST_F(LimitsRoutingTest, TheLimitsAlsoReachTheLegsAfterTheStartersLeg) {
    tempo::Composer route = tempo::Tempo::to(2.0, 7.0).limits(2, 6, 8).to(3.0, 7.0);
    expect_limits(route_limits(), limits(route, 0), "the starter's leg");
    expect_limits(route_limits(), limits(route, 1), "the next leg");
}

TEST_F(LimitsRoutingTest, OnlyTheStartersOwnLegTakesLimitsWrittenAfterIt) {
    tempo::Composer route =
        tempo::Tempo::to(2.0, 7.0).to(3.0, 7.0).limits(2, 6, 8).to(4.0, 7.0);
    expect_limits(level(tempo::Speed::Full), limits(route, 0), "the starter's leg");
    expect_limits(level(tempo::Speed::Full), limits(route, 1), "the open leg");
    expect_limits(route_limits(), limits(route, 2), "the next leg");
}

TEST_F(LimitsRoutingTest, ASuppliedStarterLegTakesTheLimitsAfterIt) {
    tempo::Composer route = tempo::Tempo::to(std::function<std::optional<tempo_test::Pose2d>()>(
                                                 [] { return tempo_test::Pose2d{2.0, 7.0, 0.0}; }))
                                .limits(2, 6, 8);
    expect_limits(route_limits(), limits(route, 0), "the supplied starter's leg");
}

TEST_F(LimitsRoutingTest, ARouteWithAStartKeepsTheOpenLegsLimits) {
    tempo::Composer route = tempo::Composer::start_at(2.0, 1.0, 0.0)
                                .to(2.0, 4.0).limits(2, 6, 8).to(2.0, 7.0);
    expect_limits(level(tempo::Speed::Full), limits(route, 0), "the open leg");
    expect_limits(route_limits(), limits(route, 1), "the next leg");
}

TEST_F(LimitsRoutingTest, ARouteAskingForMoreThanFullSaysSoOnceAsItFreezes) {
    tempo::Composer route = tempo::Composer::start_at(2.0, 1.0, 0.0)
                                .to(2.0, 4.0)
                                .limits(4.5, 17.522, 22.122)
                                .to(2.0, 7.0, std::numbers::pi / 2);
    ::tempo::testing::capture_stderr();
    auto state = tempo::detail::ComposerAccess::retain(route);
    tempo::detail::ComposerAccess::prepare(state);
    tempo::detail::ComposerAccess::freeze(route);
    const std::string console = ::tempo::testing::captured_stderr();
    const std::string line =
        "[Tempo] leg 2 asks for more than this drivetrain's Speed.FULL:"
        " acceleration 17.52 m/s^2 against 14.50 m/s^2, centripetal acceleration"
        " 22.12 m/s^2 against 19.62 m/s^2. Tempo lowers them to Speed.FULL.";
    std::size_t count = 0;
    for (auto at = console.find(line); at != std::string::npos; at = console.find(line, at + 1)) {
        ++count;
    }
    EXPECT_EQ(count, 1u) << console;

    tempo::Composer within =
        tempo::Composer::start_at(2.0, 1.0, 0.0).limits(2, 6, 8).to(2.0, 7.0);
    ::tempo::testing::capture_stderr();
    tempo::detail::ComposerAccess::freeze(within);
    const std::string quiet = ::tempo::testing::captured_stderr();
    EXPECT_EQ(quiet.find("Speed.FULL"), std::string::npos) << quiet;
    EXPECT_EQ(quiet.find("asks for more"), std::string::npos) << quiet;
}

}  // namespace

TEST_F(LimitsRoutingTest, ALegAskingForMoreThanFullDrivesAsOneAtFull) {
    const tempo::TrajectoryConstraints full = level(tempo::Speed::Full);
    auto run = [](double v, double a, double c) {
        tempo::SimRun sim = tempo::SimRun::of(
            tempo::Composer::start_at(2.0, 1.0, 0.0).limits(v, a, c).to(2.0, 4.0));
        sim.go();
        return sim;
    };
    tempo::SimRun at_full =
        run(full.max_velocity_mps, full.max_acceleration_mps2, full.max_centripetal_mps2);
    tempo::SimRun above = run(10 * full.max_velocity_mps, 100.0, 100.0);
    EXPECT_EQ(above.duration_s(), at_full.duration_s());
    ASSERT_EQ(above.frames().size(), at_full.frames().size());
    for (std::size_t i = 0; i < above.frames().size(); ++i) {
        const auto& a = tempo::detail::GeometryAccess::pose(above.frames()[i]);
        const auto& b = tempo::detail::GeometryAccess::pose(at_full.frames()[i]);
        EXPECT_EQ(a.x_m, b.x_m) << "frame " << i;
        EXPECT_EQ(a.y_m, b.y_m) << "frame " << i;
        EXPECT_EQ(a.heading_rad, b.heading_rad) << "frame " << i;
    }
}

