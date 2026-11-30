#include <gtest/gtest.h>

#include <cmath>
#include <fstream>
#include <string>

#include <nlohmann/json.hpp>

#include "tempo/Tempo.h"
#include "test_access.h"
#include "geometry.h"

// tests/fixtures/api/fractionBasis.json: an aim's from(fraction) arms where the
// robot has covered that fraction of the distance along the planned path, the
// point the core, the other bindings and the editor place it at. The straight
// leg accelerates from rest and brakes to a stop, so a fraction of its
// duration would arm 0.25 and 0.75 well inside the slow ends. Mirrors the Java
// and Python FractionBasisTest.

namespace {

constexpr double kTickS = 0.002;
constexpr double kTurnedRad = 1.0;

TEST(FractionBasisTest, AimsArmWhereTheSharedFractionsOfThePathLand) {
    std::ifstream file(std::string(TEMPO_REPO_ROOT) + "/tests/fixtures/api/fractionBasis.json");
    ASSERT_TRUE(file.good()) << "tests/fixtures/api/fractionBasis.json is missing";
    const auto fixture = nlohmann::json::parse(file);
    const double tolerance = fixture.at("toleranceM").get<double>();
    const auto& leg = fixture.at("leg");
    const Pose2d start{leg.at("start")[0].get<double>(), leg.at("start")[1].get<double>(), 0.0};
    const Translation2d end{leg.at("end")[0].get<double>(), leg.at("end")[1].get<double>()};
    auto pack = tempo::GamePack::from_toml(leg.at("packToml").get<std::string>());
    tempo::detail::RobotConfig config;
    config.robot_radius_m = 0.3;
    config.constraints = {4.0, 2.0, 8.0, 0.0, 0.0};
    config.replan.enabled = false;
    for (const auto& item : leg.at("cases")) {
        const double fraction = item.at("fraction").get<double>();
        auto replanner = tempo::detail::ReplannerTestAccess::build(pack, config, tempo::Alliance::Neutral,
            tempo::detail::HeadingSpec::hold(0.0), start, end, 0.0,
            tempo::GamePackTestAccess::default_avoid_mask(pack), {}, {}, {}, {},
            tempo::Control::standard(), tempo::CurveStyle::Smooth, {},
            {tempo::detail::Aim::heading(kTurnedRad).from(fraction)});
        std::optional<Pose2d> armed;
        for (double t = 0.0; t < 20.0 && !armed; t += kTickS) {
            const auto pose = GA::target_pose(replanner, t);
            ASSERT_TRUE(pose.has_value());
            if (std::abs(GA::tick(replanner, *pose, t).omega_rad_ps) > 1e-6) {
                armed = pose;
                EXPECT_GE(GA::leg_distance_fraction(replanner, *pose, t), fraction);
            }
        }
        ASSERT_TRUE(armed.has_value()) << "the aim at " << fraction << " never armed";
        const double off = std::hypot(armed->x_m - item.at("point")[0].get<double>(),
                                      armed->y_m - item.at("point")[1].get<double>());
        EXPECT_LE(off, tolerance) << "the aim at " << fraction << " armed at (" << armed->x_m
                                  << ", " << armed->y_m << ")";
    }
}

} // namespace
