// calibration routines run without the command scheduler on a drivetrain
// weaker than its configuration read the drivetrain's own limits, stop at once
// on disable, log their result and save it where MeasuredConfigs::saved()
// reads it back. Mirrors the Java TempoCalibrationTest.
#include <cerrno>
#include <system_error>
#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <deque>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iterator>
#include <future>
#include <limits>
#include <memory>
#include <numbers>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "internal/DirectRuns.h"
#include "internal/CalibrationAccess.h"
#include "tempo/Tempo.h"
#include "tempo/TempoLogging.h"
#include "geometry.h"

namespace {

constexpr const char* kPack = R"toml(
[meta]
name = "Calibration"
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

constexpr double kDt = 0.02;

/// a swerve drive at 75% of its configuration: commands act 30 ms late, a
/// velocity loop of gain 25 drives toward them within the current-limited
/// acceleration, and the modules share their speed between driving and
/// turning.
struct Plant {
    const double module_speed = 3.375;
    const double radius = 0.36;
    const double accel = 6.75;
    const double decel = 7.5;
    const double alpha = 22.5;
    double x = 2.0;
    double y = 2.0;
    double heading = 0.0;
    double vx = 0.0;
    double vy = 0.0;
    double w = 0.0;
    double time = 0.0;
    std::deque<std::array<double, 4>> queue;
    std::array<double, 3> applied{0.0, 0.0, 0.0};

    void step(const ChassisSpeeds& c, double dt) {
        queue.push_back({time + 0.03, c.vx.v, c.vy.v, c.omega.v});
        const int n = 20;
        const double h = dt / n;
        for (int i = 0; i < n; ++i) {
            while (!queue.empty() && queue.front()[0] <= time + 1e-12) {
                const auto q = queue.front();
                queue.pop_front();
                applied = {q[1], q[2], q[3]};
            }
            const double cos = std::cos(heading);
            const double sin = std::sin(heading);
            double dvx = applied[0] * cos - applied[1] * sin;
            double dvy = applied[0] * sin + applied[1] * cos;
            double dw = applied[2];
            const double demand = std::hypot(dvx, dvy) + std::abs(dw) * radius;
            if (demand > module_speed) {
                const double k = module_speed / demand;
                dvx *= k;
                dvy *= k;
                dw *= k;
            }
            const double speed = std::hypot(vx, vy);
            const double headroom = std::max(
                0.0, std::min(1.0, (module_speed - speed - std::abs(w) * radius)
                                       / (0.25 * module_speed)));
            const double ex = dvx - vx;
            const double ey = dvy - vy;
            const double err = std::hypot(ex, ey);
            if (err > 0) {
                const double cap = std::hypot(dvx, dvy) > speed ? accel * headroom : decel;
                const double a = std::min(25.0 * err, cap);
                vx += ex / err * a * h;
                vy += ey / err * a * h;
            }
            const double turn_cap = std::abs(dw) > std::abs(w) ? alpha * headroom : alpha * 1.1;
            w += std::max(-turn_cap, std::min(turn_cap, 25.0 * (dw - w))) * h;
            x += vx * h;
            y += vy * h;
            heading += w * h;
            time += h;
        }
    }

    ChassisSpeeds measured() const {
        const double cos = std::cos(heading);
        const double sin = std::sin(heading);
        return ChassisSpeeds(vx * cos + vy * sin, -vx * sin + vy * cos, w);
    }
};

class TempoCalibrationTest : public ::testing::Test {
protected:
    void SetUp() override {
        directory_ = std::filesystem::temp_directory_path()
            / ("tempo-calibration-" + std::to_string(::testing::UnitTest::GetInstance()->random_seed())
               + "-" + ::testing::UnitTest::GetInstance()->current_test_info()->name());
        std::filesystem::remove_all(directory_);
        std::filesystem::create_directories(directory_);
        tempo::detail::RobotConfig config;
        config.constraints = tempo::TrajectoryConstraints{4.5, 9.0, 9.0, 0.0, 0.0};
        config.robot_radius_m = 0.45;
        tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(kPack));
        tempo::Tempo::configure(config);
        tempo::detail::set_drive_clock_for_testing([this] { return t_; });
        tempo::Tempo::configure(
            [this] { return Pose2d{plant_.x, plant_.y, plant_.heading}; },
            [](const Pose2d&) {},
            [this] { return plant_.measured(); },
            [this](const ChassisSpeeds& speeds) {
                if (output_fails_) throw std::runtime_error("the drive output failed");
                command_ = speeds;
            },
            config);
        tempo::detail::set_disabled_source([this] { return disabled_; });
        tempo::MeasuredConfigs::saved_file_for_testing(directory_ / "calibration.json");
        tempo::TempoAutos::auto_register(false);
    }

    void TearDown() override {
        tempo::Tempo::stop();
        tempo::TempoLogging::off();
        tempo::MeasuredConfigs::saved_file_for_testing(std::nullopt);
        tempo::Tempo::reset_for_testing();
        std::error_code ignored;
        std::filesystem::remove_all(directory_, ignored);
    }

    /// run `routine` a loop at a time through Tempo::update() until it ends.
    void run(tempo::Auto& routine, double max_s, const std::function<void()>& every_loop = {}) {
        routine.start();
        // the calibration is made off the loop; wait for it so the loops below drive it
        auto* calibration = dynamic_cast<tempo::TempoCalibration::Routine*>(&routine);
        if (calibration != nullptr) calibration->result();
        const double until = t_ + max_s;
        while (!routine.is_finished() && t_ < until) {
            tempo::Tempo::update();
            if (every_loop) every_loop();
            plant_.step(command_, kDt);
            t_ += kDt;
        }
        ASSERT_TRUE(routine.is_finished()) << "still running after " << max_s << " s";
        // the run's report and saving finish off the loop; result() waits for them
        if (calibration != nullptr) calibration->result();
    }

    static void near(const char* what, double measured, double truth, double share) {
        EXPECT_LE(std::abs(measured / truth - 1.0), share)
            << what << ": " << measured << " against " << truth;
    }

    std::filesystem::path directory_;
    Plant plant_;
    double t_ = 0.0;
    bool disabled_ = false;
    bool output_fails_ = false;
    ChassisSpeeds command_{};
};

TEST_F(TempoCalibrationTest, RotationAndTranslationReadTheDrivetrainsOwnLimits) {
    std::vector<tempo::TempoCalibrationResult> logged;
    tempo::TempoLogging::calibration(
        [&logged](const tempo::TempoCalibrationResult& r) { logged.push_back(r); })
        .apply();
    tempo::TempoCalibration::Routine rotation_auto =
        tempo::TempoCalibration::rotation().space(6.0).save_to_robot();
    tempo::TempoCalibration::Routine translation_auto =
        tempo::TempoCalibration::translation().space(6.0).save_to_robot();
    run(rotation_auto, 60.0);
    ASSERT_TRUE(rotation_auto.result());
    const tempo::TempoCalibrationResult rotation = *rotation_auto.result();
    near("top turn rate", rotation.max_angular_velocity_rad_s,
         plant_.module_speed / plant_.radius, 0.03);
    near("angular acceleration", rotation.max_angular_acceleration_rad_s2, plant_.alpha, 0.03);
    // a spin ends facing the heading it started at
    EXPECT_LT(std::abs(std::remainder(plant_.heading, 2.0 * std::numbers::pi)), 0.06)
        << plant_.heading;
    run(translation_auto, 90.0);
    ASSERT_TRUE(translation_auto.result());
    const tempo::TempoCalibrationResult translation = *translation_auto.result();
    near("top speed", translation.max_velocity_mps, plant_.module_speed, 0.03);
    near("acceleration", translation.max_acceleration_mps2, plant_.accel, 0.03);
    near("deceleration", translation.max_deceleration_mps2, plant_.decel, 0.03);
    EXPECT_TRUE(translation.capped.empty());
    EXPECT_TRUE(std::isnan(translation.extrapolated_above_mps));
    EXPECT_NE(translation.report.find("MeasuredConfigs{}"), std::string::npos)
        << translation.report;
    // each routine's result was logged, and the saved file keeps both runs' readings
    ASSERT_FALSE(logged.empty());
    EXPECT_EQ("translation", logged.back().routine);
    EXPECT_TRUE(logged.back().finished);
    const tempo::MeasuredConfigs saved = tempo::MeasuredConfigs::saved();
    EXPECT_EQ(translation.max_velocity_mps, saved.max_velocity_mps());
    EXPECT_EQ(rotation.max_angular_velocity_rad_s, saved.max_angular_velocity_rad_s());
    EXPECT_EQ(translation.limits().to_json(),
              tempo::MeasuredConfigs::from_json(translation.json).to_json());
}

TEST_F(TempoCalibrationTest, AShortFloorEstimatesTheTopSpeed) {
    tempo::TempoCalibration::Routine routine = tempo::TempoCalibration::translation().space(2.0);
    run(routine, 90.0);
    ASSERT_TRUE(routine.result());
    const tempo::TempoCalibrationResult result = *routine.result();
    EXPECT_LT(result.extrapolated_above_mps, plant_.module_speed) << result.json;
    EXPECT_GT(result.max_velocity_mps, result.extrapolated_above_mps) << result.json;
    EXPECT_NE(result.json.find("\"topSpeedEstimate\""), std::string::npos) << result.json;
    EXPECT_NE(result.report.find("(extrapolated)"), std::string::npos) << result.report;
}

TEST_F(TempoCalibrationTest, AMeasuredTopSpeedReplacesTheEstimateInTheSavedFile) {
    tempo::TempoCalibration::Routine translation =
        tempo::TempoCalibration::translation().space(2.0).save_to_robot();
    run(translation, 90.0);
    EXPECT_GT(tempo::MeasuredConfigs::saved().max_velocity_mps(), plant_.module_speed * 1.05);
    tempo::TempoCalibration::Routine short_run =
        tempo::TempoCalibration::top_speed().space(2.0).save_to_robot();
    run(short_run, 90.0);
    ASSERT_TRUE(short_run.result());
    EXPECT_NE(short_run.result()->json.find("\"topSpeedAtLeastMps\""), std::string::npos)
        << short_run.result()->json;
    EXPECT_NE(short_run.result()->json.find("\"floorNeededM\""), std::string::npos);
    tempo::TempoCalibration::Routine measured =
        tempo::TempoCalibration::top_speed().space(10.0).save_to_robot();
    run(measured, 90.0);
    ASSERT_TRUE(measured.result());
    const double top = measured.result()->max_velocity_mps;
    near("top speed", top, plant_.module_speed, 0.03);
    const tempo::MeasuredConfigs saved = tempo::MeasuredConfigs::saved();
    EXPECT_EQ(top, saved.max_velocity_mps());
    near("acceleration kept", saved.max_acceleration_mps2(), plant_.accel, 0.03);
}

/// the limits the report's config line builds, as pasting it would: each call
/// made in turn.
tempo::MeasuredConfigs pasted(const std::string& report) {
    std::istringstream in(report);
    std::string line;
    while (std::getline(in, line) && line.find("tempo::MeasuredConfigs{}") ==
                                         std::string::npos) {
    }
    tempo::MeasuredConfigs out = tempo::MeasuredConfigs{};
    while (std::getline(in, line)) {
        const auto dot = line.find_first_not_of(' ');
        if (dot == std::string::npos || line[dot] != '.') break;
        const auto open = line.find('(');
        const std::string method = line.substr(dot + 1, open - dot - 1);
        std::vector<double> args;
        std::istringstream list(line.substr(open + 1, line.rfind(')') - open - 1));
        std::string part;
        while (std::getline(list, part, ',')) args.push_back(std::stod(part));
        if (method == "max_velocity") out.max_velocity(args.at(0));
        else if (method == "max_acceleration") out.max_acceleration(args.at(0));
        else if (method == "acceleration_at") out.acceleration_at(args.at(0), args.at(1));
        else if (method == "max_deceleration") out.max_deceleration(args.at(0));
        else if (method == "max_angular_velocity") out.max_angular_velocity(args.at(0));
        else if (method == "max_angular_acceleration") out.max_angular_acceleration(args.at(0));
        else if (method == "lag") out.lag(args.at(0));
        else if (method == "turning_at") out.turning_at(args.at(0), args.at(1), args.at(2));
        else ADD_FAILURE() << "unknown call " << method;
    }
    return out;
}

TEST_F(TempoCalibrationTest, TheConfigLineBuildsTheLimitsSavedLoads) {
    tempo::TempoCalibration::Routine translation =
        tempo::TempoCalibration::translation().space(6.0).save_to_robot();
    run(translation, 90.0);
    tempo::TempoCalibration::Routine rotation = tempo::TempoCalibration::rotation().save_to_robot();
    run(rotation, 60.0);
    ASSERT_TRUE(rotation.result());
    const std::string report = rotation.result()->report;
    EXPECT_EQ(tempo::MeasuredConfigs::saved().to_json(), pasted(report).to_json()) << report;
    EXPECT_NE(report.find(".acceleration_at("), std::string::npos) << report;
}

TEST_F(TempoCalibrationTest, WithoutSavingNothingIsWrittenAndTheLineHoldsThisRun) {
    tempo::TempoCalibration::Routine rotation = tempo::TempoCalibration::rotation();
    run(rotation, 60.0);
    EXPECT_FALSE(std::filesystem::exists(tempo::MeasuredConfigs::saved_file()));
    ASSERT_TRUE(rotation.result());
    const std::string report = rotation.result()->report;
    EXPECT_NE(report.find("this run's readings only"), std::string::npos) << report;
    EXPECT_NE(report.find("save_to_robot()"), std::string::npos) << report;
    EXPECT_EQ(rotation.result()->limits().to_json(), pasted(report).to_json()) << report;
}

TEST_F(TempoCalibrationTest, ASaveThatFailsSaysSoInTheReport) {
    // the file's directory is a regular file, so the write cannot succeed
    const std::filesystem::path blocker = directory_ / "blocker";
    std::ofstream(blocker).close();
    tempo::MeasuredConfigs::saved_file_for_testing(blocker / "calibration.json");
    tempo::TempoCalibration::Routine rotation = tempo::TempoCalibration::rotation();
    rotation.save_to_robot();
    run(rotation, 60.0);
    ASSERT_TRUE(rotation.result());
    const std::string report = rotation.result()->report;
    EXPECT_EQ(report.find("Saved to"), std::string::npos) << report;
    EXPECT_NE(report.find("Could not save to " + (blocker / "calibration.json").string()),
              std::string::npos)
        << report;
    std::error_code ignored;
    EXPECT_FALSE(std::filesystem::exists(blocker / "calibration.json", ignored));
}

TEST_F(TempoCalibrationTest, AZeroCommandThatThrowsStillEndsTheRun) {
    tempo::TempoCalibration::Routine routine = tempo::TempoCalibration::rotation();
    routine.start();
    routine.result();
    for (int i = 0; i < 5; ++i) {
        tempo::Tempo::update();
        plant_.step(command_, kDt);
        t_ += kDt;
    }
    output_fails_ = true;
    EXPECT_THROW(routine.cancel(), std::runtime_error);
    output_fails_ = false;
    const std::optional<tempo::TempoCalibrationResult> result = routine.result();
    ASSERT_TRUE(result) << "the run's end never reached the worker";
    EXPECT_TRUE(result->finished);
    EXPECT_NE(result->json.find("\"outcome\":\"stopped\""), std::string::npos) << result->json;
}

TEST_F(TempoCalibrationTest, CompletedJobsReleaseTheWheelSupplier) {
    auto readings = std::make_shared<std::vector<double>>(4, 0.0);
    std::weak_ptr<std::vector<double>> held = readings;
    {
        auto routine = tempo::TempoCalibration::wheel_radius().wheel_positions(
            [readings = std::move(readings)] { return *readings; });
        routine.start();
        routine.cancel();
        ASSERT_TRUE(routine.result());
    }
    EXPECT_TRUE(held.expired());
}

TEST_F(TempoCalibrationTest, ALoggingConsumerReadsTheResultWithoutWaitingOnItself) {
    tempo::TempoCalibration::Routine routine = tempo::TempoCalibration::rotation();
    std::promise<std::optional<tempo::TempoCalibrationResult>> read;
    std::future<std::optional<tempo::TempoCalibrationResult>> seen = read.get_future();
    std::atomic<bool> first{true};
    tempo::TempoLogging::calibration([&](const tempo::TempoCalibrationResult&) {
        if (first.exchange(false)) read.set_value(routine.result());
    }).apply();
    routine.start();
    routine.cancel();
    ASSERT_EQ(seen.wait_for(std::chrono::seconds(10)), std::future_status::ready)
        << "result() from the consumer waited on the work calling it";
    const std::optional<tempo::TempoCalibrationResult> result = seen.get();
    ASSERT_TRUE(result);
    EXPECT_TRUE(result->finished);
}

TEST_F(TempoCalibrationTest, ASaveReplacesTheFileRatherThanWritingOverIt) {
    const std::filesystem::path file = tempo::MeasuredConfigs::saved_file();
    const std::string previous = R"({"schema":"tempo.calibration/v1","measured":{"wheelRadiusM":0.05012,"lagS":0.0312},"configured":{},"routines":[],"notes":[]})";
    std::ofstream(file, std::ios::binary) << previous;
    // a second name for the file saved before sees any write made into it
    const std::filesystem::path kept = directory_ / "kept.json";
    std::filesystem::create_hard_link(file, kept);
    tempo::TempoCalibration::Routine routine = tempo::TempoCalibration::rotation();
    routine.save_to_robot();
    run(routine, 60.0);
    const auto read = [](const std::filesystem::path& path) {
        std::ifstream in(path, std::ios::binary);
        return std::string(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
    };
    EXPECT_EQ(read(kept), previous);
    const std::string saved = read(file);
    EXPECT_NE(saved.find("maxAngularVelocityRadS"), std::string::npos) << saved;
    EXPECT_NE(saved.find("0.05012"), std::string::npos) << saved;
    std::filesystem::path partial = file;
    partial += ".tmp";
    EXPECT_FALSE(std::filesystem::exists(partial));
}

TEST_F(TempoCalibrationTest, ASaveOverADamagedFileLeavesAWholeOne) {
    const std::filesystem::path file = tempo::MeasuredConfigs::saved_file();
    for (const std::string& damaged :
         {std::string(), std::string(R"({"schema":"tempo.calibration/v1","measured":{"maxVel)")}) {
        std::ofstream(file, std::ios::binary | std::ios::trunc) << damaged;
        EXPECT_TRUE(tempo::MeasuredConfigs::saved().is_empty());
        tempo::TempoCalibration::Routine routine = tempo::TempoCalibration::rotation();
        routine.save_to_robot();
        run(routine, 60.0);
        EXPECT_GT(tempo::MeasuredConfigs::saved().max_angular_velocity_rad_s(), 0.0);
    }
}

// a directory sync that fails after the rename leaves the file whole: an I/O
// error is reported, and a filesystem with no directory sync is not.
TEST_F(TempoCalibrationTest, ADirectorySyncThatFailsIsToldApartFromOneThatIsUnsupported) {
    const std::filesystem::path file = directory_ / "synced.json";
    const auto read = [&file] {
        std::ifstream in(file, std::ios::binary);
        return std::string(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
    };
    std::filesystem::path asked;
    const std::string failed = tempo::detail::write_replacing(
        file, "one", [&asked](const std::filesystem::path& directory) {
            asked = directory;
            return EIO;
        });
    EXPECT_EQ(asked, directory_);
    EXPECT_EQ(failed, std::generic_category().message(EIO));
    EXPECT_EQ(read(), "one");
    for (int unsupported : {0, EINVAL, ENOTSUP}) {
        EXPECT_EQ(tempo::detail::write_replacing(
                      file, "two", [unsupported](const std::filesystem::path&) { return unsupported; }),
                  "");
    }
    EXPECT_EQ(read(), "two");
    EXPECT_EQ(tempo::detail::write_replacing(file, "three"), "");
    EXPECT_EQ(read(), "three");
}

TEST_F(TempoCalibrationTest, RespectingTheLimitsCapsTheReadings) {
    tempo::detail::RobotConfig config;
    config.constraints = tempo::TrajectoryConstraints{2.5, 4.0, 9.0, 0.0, 0.0};
    config.robot_radius_m = 0.45;
    tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(kPack));
    tempo::Tempo::configure(config);
    tempo::TempoCalibration::Routine routine =
        tempo::TempoCalibration::translation().space(6.0).respect_limits();
    double fastest = 0.0;
    run(routine, 90.0, [&] { fastest = std::max(fastest, std::hypot(command_.vx.v, command_.vy.v)); });
    ASSERT_TRUE(routine.result());
    const tempo::TempoCalibrationResult result = *routine.result();
    EXPECT_LE(fastest, 2.5 + 1e-9);
    EXPECT_NE(std::find(result.capped.begin(), result.capped.end(), "maxVelocityMps"),
              result.capped.end())
        << result.json;
    EXPECT_LE(result.max_velocity_mps, 2.5 * 1.02);
    // by default the same limits cap nothing
    tempo::TempoCalibration::Routine free = tempo::TempoCalibration::translation().space(6.0);
    run(free, 90.0);
    ASSERT_TRUE(free.result());
    EXPECT_TRUE(free.result()->capped.empty()) << free.result()->json;
    near("top speed", free.result()->max_velocity_mps, plant_.module_speed, 0.03);
}

TEST_F(TempoCalibrationTest, AWheelRadiusWithoutWheelPositionsSaysItWasSkipped) {
    tempo::TempoCalibration::Routine routine = tempo::TempoCalibration::wheel_radius();
    run(routine, 10.0);
    ASSERT_TRUE(routine.result());
    EXPECT_NE(routine.result()->json.find("\"outcome\":\"skipped\""), std::string::npos)
        << routine.result()->json;
    EXPECT_NE(routine.result()->report.find("[skipped:"), std::string::npos);
}

TEST_F(TempoCalibrationTest, DisablingStopsTheRoutineAtOnce) {
    tempo::TempoCalibration::Routine routine = tempo::TempoCalibration::translation().space(6.0);
    double disable_at = std::numeric_limits<double>::quiet_NaN();
    run(routine, 30.0, [&] {
        if (std::isnan(disable_at) && std::hypot(plant_.vx, plant_.vy) > 1.0) {
            disable_at = t_;
            disabled_ = true;
        }
    });
    EXPECT_FALSE(std::isnan(disable_at));
    EXPECT_EQ(0.0, command_.vx.v);
    EXPECT_EQ(0.0, command_.vy.v);
    EXPECT_EQ(0.0, command_.omega.v);
    ASSERT_TRUE(routine.result());
    const tempo::TempoCalibrationResult result = *routine.result();
    EXPECT_NE(result.json.find("\"outcome\":\"stopped\""), std::string::npos) << result.json;
    EXPECT_NE(result.report.find("disabled"), std::string::npos) << result.report;
}

TEST_F(TempoCalibrationTest, EachCalibrationAutoRegistersItselfUnderItsName) {
    tempo::TempoAutos::auto_register(true);
    tempo::TempoCalibration::Routine everything = tempo::TempoCalibration::all();
    tempo::TempoCalibration::Routine again = tempo::TempoCalibration::all();
    tempo::TempoCalibration::Routine wheels =
        tempo::TempoCalibration::wheel_radius().wheel_distances([] { return std::vector<double>{}; });
    EXPECT_EQ(everything.name(), "Tempo Calibration: All");
    EXPECT_EQ((std::vector<std::string>{"Tempo Calibration: All",
                                        "Tempo Calibration: Wheel Radius"}),
              tempo::TempoAutos::names());
    EXPECT_EQ(tempo::TempoAutos::get("Tempo Calibration: All"), &everything);
    // a moved routine keeps its registration at its new address
    tempo::TempoCalibration::Routine moved = std::move(wheels);
    EXPECT_EQ(tempo::TempoAutos::get("Tempo Calibration: Wheel Radius"), &moved);
}

TEST_F(TempoCalibrationTest, ASpaceOrFractionThatIsNotOneThrows) {
    EXPECT_THROW(tempo::TempoCalibration::all().space(0.0), std::invalid_argument);
    EXPECT_THROW(tempo::TempoCalibration::all().space(std::numeric_limits<double>::infinity()),
                 std::invalid_argument);
    tempo::TempoCalibration::Routine routine = tempo::TempoCalibration::all();
    EXPECT_THROW(routine.turning_fractions({0.5, 1.5}), std::invalid_argument);
    EXPECT_NO_THROW(routine.turning_fractions({0.5, 1.0}));
}

}  // namespace
