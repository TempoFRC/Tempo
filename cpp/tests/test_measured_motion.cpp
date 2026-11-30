// a route whose drivetrain reports its motion steps its first command from that
// motion within the first leg's limits, against tests/fixtures/api/measuredMotion.json,
// the table Java and Python replay too; and the measured speeds Tempo::configure is given
// reach a route as it starts. Mirrors the Java MeasuredMotionTest.
#include "internal/AllianceSource.h"
#include <gtest/gtest.h>

#include <array>
#include <chrono>
#include <thread>
#include <cmath>
#include <fstream>
#include <limits>
#include <optional>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "internal/ComposerAccess.h"
#include "internal/DirectRuns.h"
#include "internal/DirectScheduler.h"
#include "internal/RouteConfig.h"
#include "setlist_harness.h"
#include "tempo/Tempo.h"
#include "tempo/TempoConfig.h"
#include "geometry.h"

namespace {

using json = nlohmann::json;
constexpr double kInch = 0.0254;

json table() {
    std::ifstream file(std::string(TEMPO_REPO_ROOT) + "/tests/fixtures/api/measuredMotion.json");
    return json::parse(file);
}

void configure(const json& robot) {
    std::vector<std::array<double, 2>> offsets;
    for (const auto& xy : robot["moduleOffsets"]) {
        offsets.push_back({xy[0].get<double>(), xy[1].get<double>()});
    }
    tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::load(std::string(TEMPO_REPO_ROOT) + "/assets/fields/rebuilt-2026.toml"));
    tempo::Tempo::configure(
        tempo::TempoConfig{}
            .with_module(tempo::ModuleConfigs{}.wheel_radius(2 * kInch).top_speed(4.81584).cof(2.0)
                             .motor(tempo::DcMotor::kraken_x60_foc()).ratio(6.03)
                             .stator_current_limit(100.0))
            .with_mass(60.6226203)
            .with_module_offsets(offsets)
            .with_frame(27.5 * kInch, 27.0 * kInch));
}

class MeasuredMotionTest : public ::testing::Test {
protected:
    void TearDown() override { tempo::Tempo::reset_for_testing(); }
};

TEST_F(MeasuredMotionTest, TheFirstCommandStepsFromTheMeasuredMotion) {
    const json fixture = table();
    configure(fixture["robot"]);
    for (const auto& c : fixture["cases"]) {
        const std::string name = c["name"].get<std::string>();
        const double x = c["start"][0].get<double>();
        const double y = c["start"][1].get<double>();
        const double heading = c["start"][2].get<double>();
        auto route = tempo::Composer::start_at(x, y, heading);
        route.limits(c["limits"][0].get<double>(), c["limits"][1].get<double>(),
                     c["limits"][2].get<double>())
            .to(c["target"][0].get<double>(), c["target"][1].get<double>());
        auto runtime = tempo::detail::ComposerAccess::new_runtime(route);
        double measured_x = 0.0;
        double measured_y = 0.0;
        if (!c["measured"].is_null()) {
            const double vx = c["measured"][0].get<double>();
            const double vy = c["measured"][1].get<double>();
            tempo::detail::ComposerAccess::set_measured_motion(
                *runtime, {vx, vy, c["measured"][2].get<double>()});
            measured_x = vx * std::cos(heading) - vy * std::sin(heading);
            measured_y = vx * std::sin(heading) + vy * std::cos(heading);
        }
        const tempo::detail::RobotSpeeds first =
            GA::tick(*runtime, tempo_test::Pose2d{x, y, heading}, 0.0);
        const double field_x = first.vx_mps * std::cos(heading) - first.vy_mps * std::sin(heading);
        const double field_y = first.vx_mps * std::sin(heading) + first.vy_mps * std::cos(heading);
        const double step = std::hypot(field_x - measured_x, field_y - measured_y);
        EXPECT_LE(step, c["maxStep"].get<double>())
            << name << ": (" << first.vx_mps << ", " << first.vy_mps << ") steps " << step
            << " from the measured motion";
    }
}

TEST_F(MeasuredMotionTest, TheSpeedsTempoConfigureIsGivenReachTheRoute) {
    tempo::detail::RobotConfig config;
    config.robot_radius_m = 0.2;
    tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(setlist_test::kPack));
    tempo::Tempo::configure(config);
    tempo::detail::alliance_source_for_testing([] { return tempo::Alliance::Blue; });
    setlist_test::Harness harness;
    const tempo::detail::RouteIo io = harness.io();
    std::vector<tempo::detail::RobotSpeeds> written;
    tempo::Tempo::configure([read = io.pose] { return tempo_test::Pose2d(read()); },
                            [reset = io.reset_pose](const tempo_test::Pose2d& at) { reset(at); },
                            [] { return tempo_test::ChassisSpeeds{1.5, 0.0, 0.0}; },
                            [&written, out = io.output](const tempo_test::ChassisSpeeds& speeds) {
                                written.push_back(speeds);
                                out(speeds);
                            },
                            config);
    tempo::detail::set_drive_clock_for_testing(io.clock);
    auto route = tempo::Composer::start_at(2, 2, 0).reset_odometry(true);
    route.limits(2.0, 6.0, 8.0).to(8.0, 2.0);
    route.start();
    // the loops before the route's runtime is built write rest; its first own
    // command is the first that moves
    std::optional<tempo::detail::RobotSpeeds> first;
    for (int i = 0; i < 2000 && !first; ++i) {
        tempo::Tempo::update();
        harness.advance();
        // a build the start handed to a helper lands while the loop waits
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
        for (const auto& speeds : written) {
            if (std::hypot(speeds.vx_mps, speeds.vy_mps) > 0.0) {
                first = speeds;
                break;
            }
        }
    }
    tempo::Tempo::stop();
    tempo::detail::reset_direct_scheduler_for_testing();
    ASSERT_TRUE(first.has_value()) << "the route never drove";
    // the first command steps from 1.5 m/s within the leg's 8 m/s^2, one loop's worth
    EXPECT_NEAR(first->vx_mps, 1.5, 0.16);
    EXPECT_NEAR(first->vy_mps, 0.0, 0.16);
}

TEST_F(MeasuredMotionTest, ANonFiniteClockDiscardsTheMeasuredReading) {
    configure(table()["robot"]);
    for (bool started : {false, true}) {
        for (double clock : {std::numeric_limits<double>::quiet_NaN(),
                             std::numeric_limits<double>::infinity(),
                             -std::numeric_limits<double>::infinity()}) {
            auto route = tempo::Composer::start_at(2, 2, 0).limits(2, 1, 1).to(6, 2);
            auto runtime = tempo::detail::ComposerAccess::new_runtime(route);
            const tempo_test::Pose2d pose{2, 2, 0};
            if (started) GA::tick(*runtime, pose, 0.0);
            tempo::detail::ComposerAccess::set_measured_motion(*runtime, {1.5, 0, 0});
            GA::tick(*runtime, pose, clock);
            const auto resumed = GA::tick(*runtime, pose, 0.02);
            // the discarded 1.5 m/s is not what the command steps from: it is
            // within one loop of the acceleration ceiling of rest
            const auto ceilings =
                tempo::detail::resolved_config(tempo::Tempo::config())->command_ceilings;
            ASSERT_TRUE(ceilings.has_value());
            EXPECT_LE(std::hypot(resumed.vx_mps, resumed.vy_mps), (*ceilings)[1] * 0.02 + 1e-9);
        }
    }
}

}  // namespace
