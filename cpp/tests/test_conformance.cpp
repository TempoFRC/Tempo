// conformance suite: C++ wrapper against core-generated fixtures.
//
// Fixture directory: tests/fixtures/planning/ (generated + self-verified by
// rust/core/tests/conformance.rs). This test file consumes both retained
// fixture groups through the public C++ API and asserts that the C++ wrapper
// produces results that agree with the Rust core within the tolerances
// specified in each fixture (1e-6 for planner geometry; structural deep-equal
// for auto round-trip).
//
// Groups
// 1. cases.json: Replanner::build() per case, assert 20 sampled poses
//    and via-time bracketing.
//    fixture-field presence check (assert_subset helper).

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "tempo/GamePack.h"
#include "tempo/Replanner.h"
#include "tempo/Tempo.h"
#include "tempo/TempoAuto.h"
#include "tempo/Types.h"
#include "tempo/sim/TempoSimulator.h"

#include "test_access.h"
#include "geometry.h"

using json = nlohmann::json;
namespace fs = std::filesystem;

namespace {

// Fixture directory

#ifndef TEMPO_REPO_ROOT
#error "TEMPO_REPO_ROOT must be defined by CMake (target_compile_definitions)"
#endif

static const fs::path kConformance =
    fs::path(TEMPO_REPO_ROOT) / "tests" / "fixtures" / "planning";

// per-case config/pack setup (mirrors Python _case_facade)

// legacy conformance fixtures encode terrain crossing as a bitmask
// (cross_terrain_mask, bit i => pack terrain i is crossed). Expand it into the
// ordered-crossings form the current API takes (each set bit becomes a
// zero-allowance Crossing, in ascending terrain-index order), mirrors the
// Java/Python conformance test helpers.
static std::vector<tempo::detail::Crossing> expand_cross_mask(uint64_t mask) {
    std::vector<tempo::detail::Crossing> out;
    for (uint32_t bit = 0; bit < 64 && (uint64_t{1} << bit) <= mask; ++bit) {
        if (mask & (uint64_t{1} << bit)) {
            out.push_back({bit, 0.0});
        }
    }
    return out;
}

// Build the ordered crossing list for a planner case. If the fixture carries a
// non-empty "cross_order" (the ordered .cross(id, allowanceM) surface,
// [{"terrainIndex": i, "allowanceM": a}, ...] in crossing order), that takes
// precedence: tempo::detail::Crossing already takes a resolved terrain_index directly
// (unlike Java/Python's id-based Crossing), so each entry maps straight
// through, order and allowance preserved. Otherwise falls back to the legacy
// cross_terrain_mask bitmask (unordered, zero-allowance). Mirrors the
// Java/Python conformance test helpers' crossingsFromCase.
static std::vector<tempo::detail::Crossing> crossings_from_case(const json& c) {
    if (c.contains("cross_order") && c.at("cross_order").is_array() &&
        !c.at("cross_order").empty()) {
        std::vector<tempo::detail::Crossing> out;
        for (const auto& entry : c.at("cross_order")) {
            out.push_back(tempo::detail::Crossing{
                entry.at("terrainIndex").get<uint32_t>(),
                entry.at("allowanceM").get<double>()});
        }
        return out;
    }
    return expand_cross_mask(c.value("cross_terrain_mask", uint64_t{0}));
}

static tempo::detail::RobotConfig make_config(const json& c_json) {
    tempo::detail::RobotConfig config;
    config.constraints = tempo::TrajectoryConstraints{
        c_json.at("maxVelocityMps").get<double>(),
        c_json.at("maxAccelerationMps2").get<double>(),
        c_json.at("maxCentripetalMps2").get<double>(),
        c_json.at("startVelocityMps").get<double>(),
        c_json.at("endVelocityMps").get<double>()};
    config.robot_radius_m = 0.3;
    config.obstacle_margin_m = 0.0;
    return config;
}

// parse a planner case's rotation (start_heading_rad / face_travel /
// rotation_keyframes) into a detail::HeadingSpec. Mirrors the Java/Python
// conformance parseRotation helpers.
static tempo::detail::HeadingSpec parse_rotation(const json& c) {
    double start = c.value("start_heading_rad", 0.0);
    bool face_travel = c.value("face_travel", false);
    std::vector<tempo::detail::HeadingSpec::Keyframe> kfs;
    if (c.contains("rotation_keyframes") && c.at("rotation_keyframes").is_array()) {
        for (const auto& k : c.at("rotation_keyframes")) {
            std::optional<double> cap;
            if (k.contains("max_turn_rate_rad_s") && !k.at("max_turn_rate_rad_s").is_null()) {
                cap = k.at("max_turn_rate_rad_s").get<double>();
            }
            kfs.push_back(tempo::detail::HeadingSpec::Keyframe{
                k.at("at_fraction").get<double>(), k.at("angle_rad").get<double>(), cap});
        }
    }
    return tempo::detail::HeadingSpec(start, face_travel, std::move(kfs));
}

// assert_subset: recursive deep-equal for auto round-trip
//
// Asserts that every key/element present in `fixture` also appears in
// `reserialized` with the same value. Extra keys in `reserialized`
// (loader-applied defaults) are tolerated. Lists compared index-wise with
// length equality; objects recurse on fixture keys; scalars / null use ==.

static void assert_subset(const json& fixture, const json& reserialized,
                           const std::string& path) {
    if (fixture.is_object()) {
        ASSERT_TRUE(reserialized.is_object())
            << path << ": expected object, got " << reserialized.type_name();
        for (auto& [key, fval] : fixture.items()) {
            ASSERT_TRUE(reserialized.contains(key))
                << path << "." << key
                << ": key present in fixture but missing in re-serialization";
            assert_subset(fval, reserialized.at(key), path + "." + key);
            if (::testing::Test::HasFatalFailure()) return;
        }
    } else if (fixture.is_array()) {
        ASSERT_TRUE(reserialized.is_array())
            << path << ": expected array, got " << reserialized.type_name();
        ASSERT_EQ(fixture.size(), reserialized.size())
            << path << ": fixture array length " << fixture.size()
            << " != re-serialized length " << reserialized.size();
        for (std::size_t i = 0; i < fixture.size(); ++i) {
            assert_subset(fixture[i], reserialized[i],
                          path + "[" + std::to_string(i) + "]");
            if (::testing::Test::HasFatalFailure()) return;
        }
    } else {
        // primitive (number, string, bool) or null, exact equality
        EXPECT_EQ(fixture, reserialized)
            << path << ": fixture value " << fixture
            << " != re-serialized value " << reserialized;
    }
}

static std::string read_file(const fs::path& p) {
    std::ifstream in(p);
    if (!in) throw std::runtime_error("cannot open " + p.string());
    std::ostringstream ss;
    ss << in.rdbuf();
    return ss.str();
}

// group 1: planner cases (poses)

TEST(ConformanceTest, PlannerCasesPosesMatchCore) {
    std::string raw = read_file(kConformance / "cases.json");
    json cases = json::parse(raw);
    ASSERT_FALSE(cases.empty()) << "cases.json must not be empty";

    // every case name cases.json is allowed to contain.
    // the generic pose loop below substitutes defaults for
    // any fixture field it does not parse, so a new case that keeps the generic
    // shape while adding semantics (a replan_settings override, a
    // follower_kind, a footprint, and so on) could pass without checking those
    // fields. This list rejects unknown cases, so each Rust generator case needs an
    // extended generic loop or a dedicated test and an explicit skip.
    // Java's ConformanceTest.java and Python's test_conformance.py carry the
    // same pin.
    static const std::set<std::string> kExpectedCaseNames = {
        "straight_12m",
        "dogleg_via",
        "two_vias_scurve",
        "obstacle_detour",
        "terrain_allow_crossing",
        "carry_velocity",
        "end_rotation_90deg",
        "terrain_ordered_multicross",
        "drift_replan_blend",
    };
    std::set<std::string> fixture_names;
    for (const auto& c : cases) {
        fixture_names.insert(c.at("name").get<std::string>());
    }
    ASSERT_EQ(fixture_names, kExpectedCaseNames)
        << "cases.json case set changed: update kExpectedCaseNames "
           "only after deciding how this suite covers the new/renamed case "
           "(extend the generic loop or add a dedicated test)";

    for (const auto& c : cases) {
        std::string name = c.at("name").get<std::string>();
        if (name == "drift_replan_blend") {
            // Different fixture shape (tick-index-sampled drift/replan
            // scenario, not a static 20-pose plan), asserted by its own
            // dedicated test, DriftReplanCaseMatchesCore, instead.
            continue;
        }
        double tol = c.at("tolerance").get<double>();

        tempo::detail::RobotConfig config = make_config(c.at("constraints"));
        std::string pack_toml = c.at("pack_toml").get<std::string>();

        Pose2d start_pose{
            c.at("start").at("x").get<double>(),
            c.at("start").at("y").get<double>(),
            c.at("start").at("heading").get<double>()};
        Translation2d end{
            c.at("end").at("x").get<double>(),
            c.at("end").at("y").get<double>()};

        std::vector<Translation2d> vias;
        if (c.contains("vias") && c.at("vias").is_array()) {
            for (const auto& v : c.at("vias")) {
                vias.push_back({v.at("x").get<double>(), v.at("y").get<double>()});
            }
        }

        auto cross_order = crossings_from_case(c);

        auto pack = tempo::GamePack::from_toml(pack_toml);
        auto replanner = tempo::detail::ReplannerTestAccess::build(
            pack, config,
            tempo::Alliance::Blue,
            parse_rotation(c),
            start_pose,
            end,
            0.0,
            tempo::GamePackTestAccess::default_avoid_mask(pack),
            /*avoid=*/{},
            /*keep_in=*/{},
            cross_order,
            /*terrain_cross_speed=*/{},
            /*follow=*/tempo::Control::standard(),
            /*curve=*/tempo::CurveStyle::Smooth,
            internal_points(vias));

        const auto& expected_poses = c.at("sampled_poses");
        auto actual_poses = GA::planned_poses(replanner, 20);

        ASSERT_EQ(static_cast<std::size_t>(expected_poses.size()),
                  actual_poses.size())
            << "[" << name << "] planned_poses(20) returned "
            << actual_poses.size() << " poses, expected "
            << expected_poses.size();

        // Sample the commanded rotation heading profile through the ABI. The baked
        // HeadingSpec output differs from the path tangent, so this checks that
        // rotation keyframes reach the Rust core through the dlopen ABI.
        // 1e-3 rad tolerance (< 0.06°) catches any struct-layout mis-mapping.
        const double heading_tol = 1e-3;
        auto actual_headings = replanner.sampled_rotation_headings(
            static_cast<int>(expected_poses.size()));
        ASSERT_EQ(actual_headings.size(), actual_poses.size())
            << "[" << name << "] sampled_rotation_headings returned "
            << actual_headings.size() << ", expected " << actual_poses.size();

        for (std::size_t i = 0; i < actual_poses.size(); ++i) {
            double exp_x = expected_poses[i].at("x").get<double>();
            double exp_y = expected_poses[i].at("y").get<double>();
            EXPECT_LE(std::abs(actual_poses[i].x_m - exp_x), tol)
                << "[" << name << "] pose[" << i << "].x: got "
                << actual_poses[i].x_m << ", expected " << exp_x
                << " (tol=" << tol << ")";
            EXPECT_LE(std::abs(actual_poses[i].y_m - exp_y), tol)
                << "[" << name << "] pose[" << i << "].y: got "
                << actual_poses[i].y_m << ", expected " << exp_y
                << " (tol=" << tol << ")";
            if (expected_poses[i].contains("heading_rad")) {
                double exp_h = expected_poses[i].at("heading_rad").get<double>();
                EXPECT_LE(std::abs(actual_headings[i] - exp_h), heading_tol)
                    << "[" << name << "] pose[" << i << "].heading_rad: got "
                    << actual_headings[i] << ", expected " << exp_h
                    << " (tol=" << heading_tol << ")";
            }
        }
    }
}

// group 1: planner cases (via times)

TEST(ConformanceTest, PlannerCasesViaProgressMatchesCore) {
    std::string raw = read_file(kConformance / "cases.json");
    json cases = json::parse(raw);

    for (const auto& c : cases) {
        std::string name = c.at("name").get<std::string>();

        std::vector<Translation2d> vias;
        if (c.contains("vias") && c.at("vias").is_array()) {
            for (const auto& v : c.at("vias")) {
                vias.push_back({v.at("x").get<double>(), v.at("y").get<double>()});
            }
        }
        if (vias.empty()) {
            continue;  // no vias to track
        }

        tempo::detail::RobotConfig config = make_config(c.at("constraints"));
        std::string pack_toml = c.at("pack_toml").get<std::string>();

        Pose2d start_pose{
            c.at("start").at("x").get<double>(),
            c.at("start").at("y").get<double>(),
            c.at("start").at("heading").get<double>()};
        Translation2d end{
            c.at("end").at("x").get<double>(),
            c.at("end").at("y").get<double>()};

        auto cross_order = crossings_from_case(c);

        auto pack = tempo::GamePack::from_toml(pack_toml);
        auto replanner = tempo::detail::ReplannerTestAccess::build(
            pack, config,
            tempo::Alliance::Blue,
            tempo::detail::HeadingSpec::hold(0.0),
            start_pose,
            end,
            0.0,
            tempo::GamePackTestAccess::default_avoid_mask(pack),
            /*avoid=*/{},
            /*keep_in=*/{},
            cross_order,
            /*terrain_cross_speed=*/{},
            /*follow=*/tempo::Control::standard(),
            /*curve=*/tempo::CurveStyle::Smooth,
            internal_points(vias));

        // via progress is position-based and monotonic: nothing is passed until
        // the robot reaches a via. Drive it to each via in order and confirm the
        // count steps up by one, identical across languages.
        EXPECT_EQ(0, replanner.via_points_passed(0.0)) << "[" << name << "] starts at 0";
        for (std::size_t k = 0; k < vias.size(); ++k) {
            GA::tick(replanner, Pose2d{vias[k].x_m, vias[k].y_m, 0.0}, 0.1 * (k + 1));
            int count = replanner.via_points_passed(0.0);
            EXPECT_EQ(static_cast<int>(k) + 1, count)
                << "[" << name << "] reaching via " << k
                << " should advance count to " << (k + 1) << ", got " << count;
        }
    }
}

// drift-replan case: the one fixture case with non-default ReplanSettings

// The cases above use ReplanSettings::defaults() and sample only the initial
// plan. This test checks replanning with the drift_replan_blend fixture's
// non-default settings. TempoSimulator reproduces its 50 Hz tick/integrate
// loop, the same pattern used by ShoveRecoveryTest, and compares poses,
// tracking error, and completion at every sampled tick index.
//
// Lowering tracking_error_threshold_m makes the same drift trigger a replan.
// The fixture checks that this setting's effect and the resulting replan/blend
// decision match the Rust core across language bindings.
TEST(ConformanceTest, DriftReplanCaseMatchesCore) {
    std::string raw = read_file(kConformance / "cases.json");
    json cases = json::parse(raw);

    auto it = std::find_if(cases.begin(), cases.end(), [](const json& c) {
        return c.at("name").get<std::string>() == "drift_replan_blend";
    });
    ASSERT_NE(it, cases.end()) << "drift_replan_blend case missing from cases.json";
    const json& c = *it;

    double tol = c.at("tolerance").get<double>();

    tempo::detail::RobotConfig config = make_config(c.at("constraints"));
    // the case's realized path depends on the follower gains, so it names the
    // six the core recorded it with
    config.gains = tempo::FollowerGains{{3.0, 0.0, 0.1}, {4.0, 0.0, 0.1}};
    const auto& rs = c.at("replan_settings");
    config.replan = tempo::ReplanSettings{
        rs.at("enabled").get<bool>(),
        rs.at("tracking_error_threshold_m").get<double>(),
        rs.at("min_interval_s").get<double>(),
        rs.at("blend_duration_s").get<double>(),
        rs.at("async_replan").get<bool>()};

    Pose2d start_pose{
        c.at("start").at("x").get<double>(),
        c.at("start").at("y").get<double>(),
        c.at("start").at("heading").get<double>()};
    Translation2d end{
        c.at("end").at("x").get<double>(),
        c.at("end").at("y").get<double>()};

    const auto& drift = c.at("drift");
    tempo::detail::TempoSimulator::Shove shove{
        drift.at("at_s").get<double>(),
        drift.at("dx").get<double>(),
        drift.at("dy").get<double>()};

    std::string pack_toml = c.at("pack_toml").get<std::string>();
    auto pack = tempo::GamePack::from_toml(pack_toml);
    tempo::Tempo::use_game_pack_for_testing(std::move(pack));
    tempo::Tempo::configure(config);

    tempo::detail::TempoSimulator sim(
        start_pose, end, tempo::Alliance::Blue,
        std::nullopt, 0.0, shove);
    sim.run();

    const auto& frames = sim.frames();
    std::size_t total_ticks = c.at("total_ticks").get<std::size_t>();
    ASSERT_EQ(total_ticks, frames.size())
        << "[drift_replan_blend] recorded " << frames.size()
        << " frames, fixture expects " << total_ticks;

    for (const auto& exp : c.at("sampled_poses")) {
        std::size_t idx = exp.at("tick_index").get<std::size_t>();
        const auto& f = frames.at(idx);
        EXPECT_LE(std::abs(f.actual_pose.x_m - exp.at("x").get<double>()), tol)
            << "[drift_replan_blend] frame[" << idx << "].x: got "
            << f.actual_pose.x_m << ", expected " << exp.at("x").get<double>();
        EXPECT_LE(std::abs(f.actual_pose.y_m - exp.at("y").get<double>()), tol)
            << "[drift_replan_blend] frame[" << idx << "].y: got "
            << f.actual_pose.y_m << ", expected " << exp.at("y").get<double>();
        EXPECT_LE(
            std::abs(f.actual_pose.heading_rad - exp.at("heading_rad").get<double>()), tol)
            << "[drift_replan_blend] frame[" << idx << "].heading_rad: got "
            << f.actual_pose.heading_rad << ", expected "
            << exp.at("heading_rad").get<double>();
        EXPECT_LE(std::abs(f.tracking_error_m - exp.at("tracking_error_m").get<double>()), tol)
            << "[drift_replan_blend] frame[" << idx << "].tracking_error_m: got "
            << f.tracking_error_m << ", expected " << exp.at("tracking_error_m").get<double>();
        EXPECT_EQ(exp.at("complete").get<bool>(), f.complete)
            << "[drift_replan_blend] frame[" << idx << "].complete mismatch";
    }

    ASSERT_TRUE(frames.back().complete) << "drift_replan_blend did not complete";

    tempo::Tempo::reset_for_testing();
}

}  // namespace
