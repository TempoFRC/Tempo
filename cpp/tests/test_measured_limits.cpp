// measured limits take the drive model's place in the configuration the core
// reads: in the speed levels, the angular caps and the follower latency, with a
// stated limit kept as a ceiling. Mirrors the Java MeasuredConfigsTest.
#include <gtest/gtest.h>

#include "console_capture.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <stdexcept>
#include <string>

#include <nlohmann/json.hpp>

#include "internal/RouteConfig.h"
#include "tempo/Tempo.h"

namespace {

using tempo::MeasuredConfigs;

tempo::TempoConfig robot() {
    return tempo::TempoConfig{}
        .with_module(tempo::ModuleConfigs{}.wheel_radius(0.0508).top_speed(4.5).cof(1.1)
                         .motor(tempo::DcMotor::kraken_x60_foc()).ratio(6.75)
                         .stator_current_limit(60))
        .with_mass(55)
        .with_module_offsets({{0.3, 0.3}, {0.3, -0.3}, {-0.3, 0.3}, {-0.3, -0.3}})
        .with_footprint(tempo::RobotFootprint::circle(0.45));
}

MeasuredConfigs measured(double velocity, double acceleration) {
    MeasuredConfigs limits = MeasuredConfigs{};
    limits.max_velocity(velocity)
        .max_acceleration(acceleration)
        .max_deceleration(acceleration + 1)
        .max_angular_velocity(9.0)
        .max_angular_acceleration(21.0)
        .lag(0.045)
        .steering_lag(0.031)
        .turning_at(0.8, 7.0, 20.0)
        .turning_at(1.7, 4.5, 15.0);
    return limits;
}

tempo::TrajectoryConstraints full(const tempo::detail::RobotConfig& config) {
    return tempo::detail::config_speed(*tempo::detail::resolved_config(config),
                                       tempo::Speed::Full);
}

TEST(MeasuredConfigsTest, TheSavedJsonReadsBack) {
    MeasuredConfigs limits = measured(3.4, 6.6);
    std::string saved = limits.to_json();
    saved.insert(saved.size() - 1, R"(,"wheelRadiusM":0.0495)");
    const std::string result = R"({"schema":"tempo.calibration/v1","measured":)" + saved + "}";
    const MeasuredConfigs read = MeasuredConfigs::from_json(result);
    EXPECT_EQ(0.0495, read.wheel_radius_m()) << "a saved wheel radius still reads";
    EXPECT_NE(read.to_json().find("wheelRadiusM"), std::string::npos)
        << "and is written back";
    ASSERT_EQ(read.turning().size(), 2u);
    EXPECT_EQ((std::array<double, 3>{1.7, 4.5, 15.0}), read.turning()[1]);
    EXPECT_EQ(6.6, read.planning_acceleration_mps2());
    EXPECT_EQ(0.045, read.lag_s());
    EXPECT_EQ(0.031, read.steering_lag_s());
    EXPECT_TRUE(std::isnan(MeasuredConfigs{}.steering_lag_s()));
    EXPECT_FALSE(MeasuredConfigs{}.steering_lag(0.0).is_empty());
    EXPECT_TRUE(MeasuredConfigs{}.is_empty());
    // a steering lag of zero is a value: written, and read back as zero
    MeasuredConfigs at_once = MeasuredConfigs{};
    at_once.lag(0.045).steering_lag(0.0);
    EXPECT_NE(at_once.to_json().find("steeringLagS"), std::string::npos);
    const MeasuredConfigs read_at_once = MeasuredConfigs::from_json(
        R"({"schema":"tempo.calibration/v1","measured":)" + at_once.to_json() + "}");
    EXPECT_EQ(0.0, read_at_once.steering_lag_s());
    EXPECT_EQ(0.045, read_at_once.lag_s());
}

TEST(MeasuredConfigsTest, TheAccelerationCurveReadsBackAndGivesTheAccelerationFromRest) {
    MeasuredConfigs curve = MeasuredConfigs{};
    curve.acceleration_at(2.0, 5.5).acceleration_at(0.8, 7.0).acceleration_at(3.4, 0.0);
    ASSERT_EQ(curve.acceleration().size(), 3u);
    EXPECT_EQ((std::array<double, 2>{0.8, 7.0}), curve.acceleration()[1]);
    EXPECT_EQ(7.0, curve.planning_acceleration_mps2());
    const MeasuredConfigs read = MeasuredConfigs::from_json(curve.to_json());
    EXPECT_EQ(curve.to_json(), read.to_json());
    EXPECT_FALSE(read.is_empty());
    curve.max_deceleration(6.0);
    EXPECT_EQ(6.0, curve.planning_acceleration_mps2());
    EXPECT_THROW(MeasuredConfigs{}.acceleration_at(1.0, -2.0), std::invalid_argument);
}

TEST(MeasuredConfigsTest, AConfigRefusesACurveWhoseSlowestPointHasNoAcceleration) {
    MeasuredConfigs curve = MeasuredConfigs{};
    curve.acceleration_at(1.0, 2.0).acceleration_at(0.0, 0.0);
    try {
        (void)tempo::detail::resolve(robot().with_measured(curve));
        FAIL() << "the config took the curve";
    } catch (const std::invalid_argument& refused) {
        EXPECT_STREQ(
            "[Tempo] measured.acceleration: the slowest point needs a positive acceleration",
            refused.what());
    }
    EXPECT_THROW(MeasuredConfigs::from_json(curve.to_json()), std::invalid_argument);
}

TEST(MeasuredConfigsTest, AValueThatIsNotALimitThrows) {
    EXPECT_THROW(MeasuredConfigs{}.max_velocity(-1), std::invalid_argument);
    EXPECT_THROW(MeasuredConfigs{}.max_angular_acceleration(
                     std::numeric_limits<double>::quiet_NaN()),
                 std::invalid_argument);
    EXPECT_THROW(MeasuredConfigs{}.lag(-0.01), std::invalid_argument);
    EXPECT_THROW(MeasuredConfigs{}.steering_lag(-0.01), std::invalid_argument);
    EXPECT_THROW(MeasuredConfigs{}.turning_at(1.0, 2.0, 0.0), std::invalid_argument);
    try {
        MeasuredConfigs{}.max_velocity(-1);
    } catch (const std::invalid_argument& e) {
        EXPECT_STREQ("[Tempo] a measured top speed must be finite and positive; got -1.0",
                     e.what());
    }
}

TEST(MeasuredConfigsTest, MeasuredLimitsReplaceTheDerivedOnesInEitherDirection) {
    const tempo::detail::RobotConfig plain = tempo::detail::resolve(robot());
    const tempo::TrajectoryConstraints derived = full(plain);
    for (double share : {0.75, 1.1}) {
        const double velocity = derived.max_velocity_mps * share;
        const double acceleration = derived.max_acceleration_mps2 * share;
        const tempo::detail::RobotConfig config =
            tempo::detail::resolve(robot().with_measured(measured(velocity, acceleration)));
        const tempo::TrajectoryConstraints limits = full(config);
        EXPECT_NEAR(velocity, limits.max_velocity_mps, 1e-12);
        EXPECT_NEAR(acceleration, limits.max_acceleration_mps2, 1e-12);
        const auto angular =
            tempo::detail::config_angular(*tempo::detail::resolved_config(config));
        EXPECT_NEAR(9.0, angular[0], 1e-12);
        EXPECT_NEAR(21.0, angular[1], 1e-12);
        EXPECT_EQ(0.045, config.follower_latency_s);
        EXPECT_TRUE(
            nlohmann::json::parse(tempo::detail::route_config_blob(config)).contains("measured"));
    }
}

TEST(MeasuredConfigsTest, AStatedLimitStaysACeilingAndAStatedLatencyWins) {
    const tempo::detail::RobotConfig config = tempo::detail::resolve(
        robot().with_lag(0.020).with_limits(tempo::LimitsConfigs{}.max_velocity(3.0))
            .with_measured(measured(3.4, 6.6)));
    EXPECT_NEAR(3.0, full(config).max_velocity_mps, 1e-12);
    EXPECT_NEAR(6.6, full(config).max_acceleration_mps2, 1e-12);
    EXPECT_NEAR(0.02, config.follower_latency_s, 1e-12);
}

TEST(MeasuredConfigsTest, AnEmptyPartLeavesTheConfigUnmeasuredAndCopiesKeepIt) {
    const tempo::detail::RobotConfig empty =
        tempo::detail::resolve(robot().with_measured(MeasuredConfigs{}));
    EXPECT_FALSE(empty.measured_limits.has_value());
    const tempo::TempoConfig config = robot().with_measured(measured(3.4, 6.6));
    tempo::TempoConfig changed = config;
    changed.with_obstacle_margin(0.2);
    const tempo::detail::RobotConfig before = tempo::detail::resolve(config);
    const tempo::detail::RobotConfig copy = tempo::detail::resolve(changed);
    ASSERT_TRUE(copy.measured_limits.has_value());
    EXPECT_EQ(before.measured_limits->to_json(), copy.measured_limits->to_json());
    EXPECT_EQ(0.045, copy.follower_latency_s);
}

const std::string kWhole =
    R"({"schema":"tempo.calibration/v1","measured":{"maxVelocityMps":4.1,"maxAccelerationMps2":6.0}})";

// a robot's operating directory with nothing in it; the WPILib-free build
// reads the saved file and the deploy copy under the working directory.
struct RobotDirectory {
    std::filesystem::path previous = std::filesystem::current_path();
    std::filesystem::path root = std::filesystem::temp_directory_path() /
        ("tempo-saved-limits-" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    RobotDirectory() {
        std::filesystem::create_directories(root / "tempo");
        std::filesystem::create_directories(root / "src/main/deploy/tempo");
        std::filesystem::current_path(root);
    }
    ~RobotDirectory() {
        MeasuredConfigs::saved_file_for_testing(std::nullopt);
        std::filesystem::current_path(previous);
        std::filesystem::remove_all(root);
    }
    static void write(const std::filesystem::path& file, const std::string& text) {
        std::ofstream(file, std::ios::binary | std::ios::trunc) << text;
    }
};

TEST(MeasuredConfigsTest, ADamagedSavedFileIsIgnoredWithOneWarning) {
    RobotDirectory robot;
    const std::filesystem::path file = robot.root / "calibration.json";
    MeasuredConfigs::saved_file_for_testing(file);
    for (const std::string& damaged : {std::string(), kWhole.substr(0, kWhole.size() / 2),
                                       std::string(4, '\0'),
                                       std::string(R"({"measured":{"maxVelocityMps":0.0}})"),
                                       std::string("[]")}) {
        RobotDirectory::write(file, damaged);
        ::tempo::testing::capture_stderr();
        const bool empty = MeasuredConfigs::saved().is_empty();
        const std::string printed = ::tempo::testing::captured_stderr();
        EXPECT_TRUE(empty) << damaged;
        EXPECT_TRUE(printed.starts_with("[Tempo] ignored the saved calibration in " + file.string()
                                        + ": it cannot be read (")) << printed;
        EXPECT_NE(printed.find("Run the calibration again"), std::string::npos) << printed;
        EXPECT_EQ(std::count(printed.begin(), printed.end(), '\n'), 1) << printed;
    }
    RobotDirectory::write(file, kWhole);
    ::tempo::testing::capture_stderr();
    EXPECT_EQ(MeasuredConfigs::saved().max_velocity_mps(), 4.1);
    EXPECT_EQ(::tempo::testing::captured_stderr(), "");
}

TEST(MeasuredConfigsTest, ADamagedSavedFileFallsBackToTheDeployCopy) {
    RobotDirectory robot;
    RobotDirectory::write(robot.root / "tempo/calibration.json", "");
    RobotDirectory::write(robot.root / "src/main/deploy/tempo/calibration.json", kWhole);
    ::tempo::testing::capture_stderr();
    EXPECT_EQ(MeasuredConfigs::saved().max_velocity_mps(), 4.1);
    EXPECT_NE(::tempo::testing::captured_stderr().find("ignored the saved calibration in"),
              std::string::npos);
}

TEST(MeasuredConfigsTest, ADamagedDeployCopyIsAnErrorThatNamesTheFile) {
    RobotDirectory robot;
    const std::filesystem::path deployed = robot.root / "src/main/deploy/tempo/calibration.json";
    for (const std::string& damaged : {std::string(), kWhole.substr(0, kWhole.size() / 2)}) {
        RobotDirectory::write(deployed, damaged);
        try {
            MeasuredConfigs::saved();
            FAIL() << "a damaged deploy copy must not load";
        } catch (const std::invalid_argument& error) {
            const std::string what = error.what();
            EXPECT_TRUE(what.starts_with("[Tempo] cannot read ")) << what;
            // the file as this platform spells its path, backslashes on Windows.
            const std::string shown = std::filesystem::path(deployed).make_preferred().string();
            EXPECT_NE(what.find(shown + ": "), std::string::npos) << what;
        }
    }
}

// the shared cases: what loads, and what saved() skips on the robot with a
// warning.
TEST(MeasuredConfigsTest, TheSharedSavedCalibrationCasesAreDecidedAsRecorded) {
    std::ifstream input(std::filesystem::path(TEMPO_REPO_ROOT)
                        / "tests/fixtures/api/savedCalibration.json");
    const auto fixture = nlohmann::json::parse(input);
    RobotDirectory robot;
    const std::filesystem::path file = robot.root / "calibration.json";
    MeasuredConfigs::saved_file_for_testing(file);
    for (const auto& c : fixture.at("cases")) {
        SCOPED_TRACE(c.at("name").get<std::string>());
        const std::string text = c.at("text").get<std::string>();
        const bool valid = c.at("valid").get<bool>();
        if (valid) {
            EXPECT_NO_THROW(MeasuredConfigs::from_json(text));
        } else {
            EXPECT_THROW(MeasuredConfigs::from_json(text), std::invalid_argument);
        }
        RobotDirectory::write(file, text);
        ::tempo::testing::capture_stderr();
        const MeasuredConfigs limits = MeasuredConfigs::saved();
        const std::string printed = ::tempo::testing::captured_stderr();
        EXPECT_EQ(std::count(printed.begin(), printed.end(), '\n'), valid ? 0 : 1) << printed;
        if (!valid) {
            EXPECT_TRUE(limits.is_empty());
            EXPECT_TRUE(printed.starts_with("[Tempo] ignored the saved calibration in "
                                            + file.string())) << printed;
        }
    }
}

// a file the core would refuse in a config never reaches one, and a measured
// block that is not an object is a damaged file, not an empty one.
TEST(MeasuredConfigsTest, AFileTheCoreWouldRefuseFallsBackToTheDeployCopy) {
    RobotDirectory robot;
    RobotDirectory::write(robot.root / "src/main/deploy/tempo/calibration.json", kWhole);
    for (const std::string& damaged : {std::string(R"({"measured":{"acceleration":[[0,0],[1,2]]}})"),
                                       std::string(R"({"measured":5})")}) {
        RobotDirectory::write(robot.root / "tempo/calibration.json", damaged);
        ::tempo::testing::capture_stderr();
        const MeasuredConfigs limits = MeasuredConfigs::saved();
        const std::string printed = ::tempo::testing::captured_stderr();
        EXPECT_EQ(limits.max_velocity_mps(), 4.1) << damaged;
        EXPECT_EQ(limits.planning_acceleration_mps2(), 6.0) << damaged;
        EXPECT_NE(printed.find("ignored the saved calibration in"), std::string::npos) << printed;
    }
    RobotDirectory::write(robot.root / "tempo/calibration.json", "");
    RobotDirectory::write(robot.root / "src/main/deploy/tempo/calibration.json", R"({"measured":5})");
    ::tempo::testing::capture_stderr();
    EXPECT_THROW(MeasuredConfigs::saved(), std::invalid_argument);
    ::tempo::testing::captured_stderr();
}

}  // namespace
