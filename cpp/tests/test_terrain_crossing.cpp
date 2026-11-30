#include <gtest/gtest.h>

#include <cmath>
#include <algorithm>
#include <fstream>
#include <limits>
#include <optional>
#include <vector>
#include <nlohmann/json.hpp>

#include "tempo/Tempo.h"
#include "internal/ComposerAccess.h"

#include "test_access.h"
#include "geometry.h"

namespace {

// a terrain zone "block" [7,9] x [2,6]; start (1,4) -> end (15,4) can go straight
// through it, or route around it if it is not crossed.
constexpr const char* kPack = R"toml(
[meta]
name = "T"
year = 2026
version = 1

[field]
lengthM = 16.0
widthM = 8.0
origin = "alwaysBlue"
symmetry = "none"

[[terrain]]
id = "block"
shape = "rectangle"
minM = [7.0, 2.0]
maxM = [9.0, 6.0]
alliance = "neutral"

# Two more, off the (1,4) -> (15,4) corridor, so the ordering tests below have
# real ids to author with: .cross() resolves against the loaded pack now.
[[terrain]]
id = "leftBump"
shape = "rectangle"
minM = [3.0, 4.6]
maxM = [4.0, 5.4]
alliance = "neutral"

[[terrain]]
id = "rightBump"
shape = "rectangle"
minM = [11.0, 4.6]
maxM = [12.0, 5.4]
alliance = "neutral"
)toml";

class TerrainCrossingTest : public ::testing::Test {
protected:
    void SetUp() override {
        tempo::detail::RobotConfig config;
        config.robot_radius_m = 0.1;
        tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(kPack));
        tempo::Tempo::configure(config);
    }
    void TearDown() override { tempo::Tempo::reset_for_testing(); }
};

bool crosses_block(tempo::Replanner& r) {
    for (const auto& p : GA::planned_poses(r, 80)) {
        if (p.x_m >= 7.0 && p.x_m <= 9.0 && p.y_m >= 2.0 && p.y_m <= 6.0) {
            return true;
        }
    }
    return false;
}

// Build a replanner with the given ordered crossings (terrain index 0 = "block").
tempo::Replanner build(std::vector<tempo::detail::Crossing> cross_order) {
    return tempo::detail::ReplannerTestAccess::build(
        tempo::Tempo::pack(), tempo::Tempo::config(), tempo::Alliance::Blue,
        tempo::detail::HeadingSpec::hold(0.0), Pose2d{1.0, 4.0, 0.0},
        Translation2d{15.0, 4.0}, 0.0,
        tempo::GamePackTestAccess::default_avoid_mask(tempo::Tempo::pack()),
        /*avoid=*/{}, /*keep_in=*/{}, cross_order);
}

TEST_F(TerrainCrossingTest, CrossedTerrainRoutesThrough) {
    auto r = build({{0, 0.0}});  // cross "block"
    EXPECT_TRUE(crosses_block(r));
}

TEST_F(TerrainCrossingTest, UncrossedTerrainRoutesAround) {
    auto r = build({});  // default: terrain is a hard obstacle
    EXPECT_FALSE(crosses_block(r));
}

// the Composer's ordered .cross(Terrain) selects the same terrain by id
// and produces a route through it; a segment with no .cross(...) at all routes
// around every terrain.
TEST_F(TerrainCrossingTest, UnknownTerrainIdThrowsLoudly) {
    // An unknown terrain id must fail at the authoring call site. Skipping it
    // would omit the crossing, and deferring the error to the planner would
    // raise it from the periodic loop mid-match. The pack is already loaded,
    // so the authoring call can check the id with a string lookup.
    auto typo = tempo::Composer::start_at(Pose2d{1.0, 4.0, 0.0});
    EXPECT_THROW(typo.to(15.0, 4.0).cross(tempo::Terrain::named("blcok")),
                 std::invalid_argument);
}

TEST_F(TerrainCrossingTest, ComposerCrossRoutesThroughEndToEnd) {
    auto crossing = tempo::Composer::start_at(Pose2d{1.0, 4.0, 0.0})
                        .to(15.0, 4.0)
                            .cross(tempo::Terrain::named("block"))
                        | tempo::detail::new_runtime;
    auto avoiding = tempo::Composer::start_at(Pose2d{1.0, 4.0, 0.0})
                        .to(15.0, 4.0)
                        | tempo::detail::new_runtime;

    // Drive the phase machine into DRIVING so a replanner exists (no adapter here).
    auto begin = [](std::unique_ptr<tempo::TempoAuto>& a) {
        GA::tick(*a, Pose2d{1.0, 4.0, 0.0}, 0.0);
        a->drain_pending_blocking_commands();
        a->notify_blocking_done(0.0);
    };
    begin(crossing);
    begin(avoiding);

    auto through = GA::planned_poses(*crossing, 80);
    auto around = GA::planned_poses(*avoiding, 80);

    auto in_block = [](const std::vector<tempo::detail::Pose2d>& poses) {
        for (const auto& p : poses) {
            if (p.x_m >= 7.0 && p.x_m <= 9.0 && p.y_m >= 2.0 && p.y_m <= 6.0) return true;
        }
        return false;
    };
    EXPECT_TRUE(in_block(through)) << "cross(\"block\") should route through the zone";
    EXPECT_FALSE(in_block(around)) << "default should route around the zone";
}

// TerrainConfigs caps the reference speed only inside a crossed terrain zone.
// sample the follower's time-indexed target pose at a fixed dt and measure the
// peak reference speed while inside the zone: a cap must hold it near/below the
// configured value, and clearly below the uncapped peak.
TEST_F(TerrainCrossingTest, TerrainConfigCapsCrossSpeed) {
    auto peak_speed_in_block = [](tempo::Replanner& r) {
        constexpr double kDt = 0.02;
        double best = 0.0;
        std::optional<Pose2d> prev;
        bool prev_in = false;
        for (double t = 0.0; t <= 12.0; t += kDt) {
            auto tp = GA::target_pose(r, t);
            if (!tp) { prev.reset(); prev_in = false; continue; }
            bool in_block = tp->x_m >= 7.0 && tp->x_m <= 9.0
                            && tp->y_m >= 2.0 && tp->y_m <= 6.0;
            // measure the *interior* reference speed (both endpoints inside the zone).
            // a pair straddling the boundary spans the decel-into-the-zone ramp, so
            // its finite-difference reads above the cap even though the in-zone
            // reference honors it, that boundary pair must not count as an overshoot.
            if (prev && prev_in && in_block) {
                double v = std::hypot(tp->x_m - prev->x_m, tp->y_m - prev->y_m) / kDt;
                best = std::max(best, v);
            }
            prev = tp;
            prev_in = in_block;
        }
        return best;
    };

    auto uncapped = build({{0, 0.0}});  // cross "block", no cap
    double uncapped_peak = peak_speed_in_block(uncapped);

    std::vector<double> caps = {2.0};  // index 0 = "block": cap 2 m/s inside it
    std::vector<tempo::detail::Crossing> cross_order = {{0, 0.0}};  // cross "block"
    auto capped = tempo::detail::ReplannerTestAccess::build(
        tempo::Tempo::pack(), tempo::Tempo::config(), tempo::Alliance::Blue,
        tempo::detail::HeadingSpec::hold(0.0), Pose2d{1.0, 4.0, 0.0},
        Translation2d{15.0, 4.0}, 0.0,
        tempo::GamePackTestAccess::default_avoid_mask(tempo::Tempo::pack()),
        /*avoid=*/{}, /*keep_in=*/{}, cross_order, caps);
    double capped_peak = peak_speed_in_block(capped);

    EXPECT_TRUE(crosses_block(capped)) << "capped plan still crosses the zone";
    EXPECT_GT(uncapped_peak, 2.0)
        << "uncapped crossing should exceed the cap (else the test proves nothing)";
    // The speed-zone cap applies per sample. Deceleration starts inside the
    // zone, with no braking before entry, so the early-interior reference can
    // exceed the cap for about one deceleration ramp before settling to it.
    // Allow that transition while checking that the crossing slows toward the
    // cap; it is not an instantaneous bound. Rust and Python use the same
    // build_with_speed_zones behavior.
    EXPECT_LE(capped_peak, 2.0 + 0.5)
        << "cross-speed cap should hold the in-zone reference near 2 m/s";
    EXPECT_LT(capped_peak, 0.7 * uncapped_peak)
        << "the cap should substantially reduce the in-zone reference speed";
}

TEST(TerrainConfigsTest, CapsResolvePerIdThenDefaultThenNothing) {
    tempo::TerrainConfigs terrain = tempo::TerrainConfigs{};
    EXPECT_TRUE(terrain.empty());
    EXPECT_FALSE(terrain.cap_for("block").has_value());

    const tempo::TerrainConfigs uncapped_start = terrain;
    terrain.default_cap(2.0);
    EXPECT_TRUE(uncapped_start.empty()) << "a copy is its own object";
    EXPECT_FALSE(terrain.empty());
    ASSERT_TRUE(terrain.default_cap().has_value());
    EXPECT_DOUBLE_EQ(*terrain.default_cap(), 2.0);
    ASSERT_TRUE(terrain.cap_for("block").has_value());
    EXPECT_DOUBLE_EQ(*terrain.cap_for("block"), 2.0);

    terrain.cap("block", 3.5);
    EXPECT_DOUBLE_EQ(*terrain.cap_for("block"), 3.5);
    EXPECT_DOUBLE_EQ(*terrain.cap_for("leftBump"), 2.0);

    // a non-positive or non-finite entry leaves its terrain uncapped over the
    // default: a cap of zero would mean the robot may not move inside it at all.
    for (double uncapped : {0.0, -1.0, std::numeric_limits<double>::quiet_NaN(),
                            std::numeric_limits<double>::infinity()}) {
        auto open = terrain;
        open.cap("block", uncapped);
        EXPECT_FALSE(open.cap_for("block").has_value()) << uncapped;
        EXPECT_DOUBLE_EQ(*open.cap_for("leftBump"), 2.0) << uncapped;
    }
    terrain.default_cap(-1.0);
    EXPECT_FALSE(terrain.default_cap().has_value());
    EXPECT_FALSE(terrain.cap_for("leftBump").has_value());
    EXPECT_DOUBLE_EQ(*terrain.cap_for("block"), 3.5);
    EXPECT_FALSE(terrain.empty());
}

TEST_F(TerrainCrossingTest, ConfiguredCrossSpeedReachesTheRouteAsCapMps) {
    tempo::detail::RobotConfig config;
    config.robot_radius_m = 0.1;
    config.terrain = tempo::TerrainConfigs{}.default_cap(4.0).cap("block", 2.0);
    tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(kPack));
    tempo::Tempo::configure(config);

    auto run = tempo::Composer::start_at(Pose2d{1.0, 4.0, 0.0})
        .origin_alliance(tempo::Alliance::Neutral)
        .to(15.0, 4.0)
            .cross(tempo::Terrain::named("block"))
            .cross(tempo::Terrain::named("rightBump"))
        | tempo::detail::new_runtime;
    const auto json_text = tempo::TempoAutoTestAccess::route_json(*run);
    ASSERT_TRUE(json_text.has_value());
    const auto route = nlohmann::json::parse(*json_text);
    const auto& crossings = route["segments"][0]["crossings"];
    ASSERT_EQ(crossings.size(), 2u);
    EXPECT_EQ(crossings[0]["id"], "block");
    EXPECT_DOUBLE_EQ(crossings[0]["capMps"].get<double>(), 2.0);
    EXPECT_EQ(crossings[1]["id"], "rightBump");
    EXPECT_DOUBLE_EQ(crossings[1]["capMps"].get<double>(), 4.0);
}

TEST_F(TerrainCrossingTest, UncappedCrossingCarriesNoCapMps) {
    auto run = tempo::Composer::start_at(Pose2d{1.0, 4.0, 0.0})
        .origin_alliance(tempo::Alliance::Neutral)
        .to(15.0, 4.0)
            .cross(tempo::Terrain::named("block"))
        | tempo::detail::new_runtime;
    const auto json_text = tempo::TempoAutoTestAccess::route_json(*run);
    ASSERT_TRUE(json_text.has_value());
    const auto route = nlohmann::json::parse(*json_text);
    EXPECT_FALSE(route["segments"][0]["crossings"][0].contains("capMps"));
}

TEST_F(TerrainCrossingTest, CrossAccumulatesOrdered) {
    auto a = tempo::Composer::start_at(Pose2d{1.0, 4.0, 0.0})
        .to(15.0, 4.0)
            .cross(tempo::Terrain::named("block"))
        | tempo::detail::new_runtime;
    GA::tick(*a, Pose2d{1.0, 4.0, 0.0}, 0.0);
    a->drain_pending_blocking_commands();
    a->notify_blocking_done(0.0);
    bool in_block = false;
    for (const auto& p : GA::planned_poses(*a, 80))
        if (p.x_m >= 7.0 && p.x_m <= 9.0 && p.y_m >= 2.0 && p.y_m <= 6.0) in_block = true;
    EXPECT_TRUE(in_block) << ".cross(Terrain) should route through the zone";
}

// Composer-level unit tests of the ordered-crossing semantics: assert directly
// on the built SegmentSpec.crossings (not routing behavior), mirroring Java
// CrossOrderTest (crossAccumulatesOrderedWithAllowance / crossResetsAfterTo)
// and Python test_cross_order.py (test_cross_accumulates_ordered /
// test_cross_resets_after_to). No terrain needs to exist in the pack, since
// crossings are stored as ids pre-resolution, the shared TerrainCrossingTest
// pack fixture is reused for convenience.
TEST_F(TerrainCrossingTest, CrossAccumulatesOrderedWithAllowance) {
    auto a = tempo::Composer::start_at(Pose2d{1.0, 5.0, 0.0})
        .to(9.0, 5.0)
            
                .cross(tempo::Terrain::named("leftBump"))
                .cross(tempo::Terrain::named("rightBump").crossing_depth(tempo::inches(3)))
        | tempo::detail::new_runtime;

    const auto& xs = a->segments_view()[0].crossings;
    ASSERT_EQ(xs.size(), 2u);
    EXPECT_EQ(xs[0].id, "leftBump");
    EXPECT_DOUBLE_EQ(xs[0].allowance_m, 0.0);
    EXPECT_EQ(xs[1].id, "rightBump");
    EXPECT_NEAR(xs[1].allowance_m, 0.1524, 1e-4);  // 6 in
}

TEST_F(TerrainCrossingTest, CrossResetsAfterTo) {
    auto a = tempo::Composer::start_at(Pose2d{1.0, 5.0, 0.0});
    a.to(9.0, 5.0)
        .cross(tempo::Terrain::named("leftBump"));
    a.to(15.0, 5.0);
    auto built = tempo::detail::ComposerAccess::new_runtime(a);

    const auto& segs = built->segments_view();
    ASSERT_EQ(segs.size(), 2u);
    EXPECT_EQ(segs[0].crossings.size(), 1u);
    EXPECT_TRUE(segs[1].crossings.empty())
        << "crossings must not carry over to the next segment";
}

TEST(TerrainTargetTest, PoseTargetUsesThePoseHeading) {
    auto crossing = tempo::Terrain::named("block").target(Pose2d{8, 5, 0.4});
    ASSERT_TRUE(crossing.heading_rad());
    EXPECT_DOUBLE_EQ(*crossing.heading_rad(), 0.4);
}

TEST(TerrainDepthTest, InvalidDepthIsRejected) {
    auto terrain = tempo::Terrain::named("block");
    for (double invalid : {-0.1, std::numeric_limits<double>::quiet_NaN(),
            std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity(),
            std::nextafter(std::numeric_limits<double>::max() / 2, std::numeric_limits<double>::infinity()),
            std::numeric_limits<double>::max()}) {
        EXPECT_THROW(terrain.crossing_depth(invalid), std::invalid_argument);
    }
    EXPECT_NO_THROW(terrain.crossing_depth(std::numeric_limits<double>::max() / 2));
}

TEST(TerrainDepthTest, PositiveDepthAndTargetAreMutuallyExclusive) {
    auto terrain = tempo::Terrain::named("block");
    auto automatic = terrain.crossing_depth(0.1);
    EXPECT_THROW(automatic.target(8, 5), std::invalid_argument);
    EXPECT_THROW(automatic.target(8, 5, 0), std::invalid_argument);
    EXPECT_THROW(automatic.target(Translation2d{8, 5}), std::invalid_argument);
    EXPECT_THROW(automatic.target(Translation2d{8, 5}, 0), std::invalid_argument);
    EXPECT_THROW(automatic.target(Pose2d{8, 5, 0.4}), std::invalid_argument);
    EXPECT_THROW(automatic.target(Pose2d{8, 5, 0.4}, 0), std::invalid_argument);
    for (auto targeted : {terrain.target(8, 5), terrain.target(8, 5, 0),
            terrain.target(Translation2d{8, 5}), terrain.target(Translation2d{8, 5}, 0),
            terrain.target(Pose2d{8, 5, 0.4}), terrain.target(Pose2d{8, 5, 0.4}, 0)}) {
        EXPECT_THROW(targeted.crossing_depth(0.1), std::invalid_argument);
    }
}

TEST(TerrainDepthTest, ZeroDepthPreservesTargetPositionAndHeading) {
    auto terrain = tempo::Terrain::named("block");
    auto targeted = terrain.target(Pose2d{8, 5, 0.4});
    for (auto crossing : {targeted.crossing_depth(0),
            targeted.crossing_depth(-0.0),
            terrain.crossing_depth(0).target(Pose2d{8, 5, 0.4}),
            terrain.crossing_depth(1).crossing_depth(0).target(Pose2d{8, 5, 0.4})}) {
        ASSERT_TRUE(GA::target_point(crossing));
        EXPECT_DOUBLE_EQ(GA::target_point(crossing)->x_m, 8);
        EXPECT_DOUBLE_EQ(GA::target_point(crossing)->y_m, 5);
        ASSERT_TRUE(crossing.heading_rad());
        EXPECT_DOUBLE_EQ(*crossing.heading_rad(), 0.4);
    }
    EXPECT_DOUBLE_EQ(*targeted.heading_rad(), 0.4);
}

TEST_F(TerrainCrossingTest, DepthDescriptorsAreImmutableAndEachCallReplacesDepth) {
    auto plain = tempo::Terrain::named("block");
    auto shallow = plain.crossing_depth(0.5);
    auto deep = shallow.crossing_depth(1);
    auto cleared = deep.crossing_depth(0);
    for (const auto& [crossing, allowance] : std::vector<std::pair<tempo::Terrain, double>>{
            {plain, 0}, {shallow, 1}, {deep, 2}, {cleared, 0}}) {
        auto auto_run = tempo::Composer::start_at(Pose2d{1, 7, 0.2})
            .to(15, 7).cross(crossing) | tempo::detail::new_runtime;
        const auto& stored = auto_run->segments_view()[0].crossings[0];
        EXPECT_DOUBLE_EQ(stored.allowance_m, allowance);
        EXPECT_FALSE(stored.target);
        EXPECT_FALSE(stored.heading_rad);
    }
}

TEST_F(TerrainCrossingTest, CrossingDepthSerializesAsTwiceThePhysicalDistance) {
    auto auto_run = tempo::Composer::start_at(Pose2d{1, 7, 0.2})
        .to(15, 7).cross(tempo::Terrain::named("block").crossing_depth(1))
        | tempo::detail::new_runtime;
    auto text = tempo::TempoAutoTestAccess::route_json(*auto_run);
    ASSERT_TRUE(text);
    auto crossings = nlohmann::json::parse(*text)["segments"][0]["crossings"];
    ASSERT_EQ(crossings.size(), 1u);
    EXPECT_EQ(crossings[0], (nlohmann::json{{"id", "block"}, {"allowanceM", 2}}));
}

TEST_F(TerrainCrossingTest, CrossingDepthPreservesNativeAutomaticCrossingGeometry) {
    auto auto_run = tempo::Composer::start_at(Pose2d{1, 7, 0.2})
        .to(15, 7).cross(tempo::Terrain::named("block").crossing_depth(1))
        | tempo::detail::new_runtime;
    const auto& stored = auto_run->segments_view()[0].crossings[0];
    auto plan = [](double allowance) {
        std::vector<tempo::detail::Crossing> crossings{{0, allowance}};
        return tempo::detail::ReplannerTestAccess::build(
            tempo::Tempo::pack(), tempo::Tempo::config(), tempo::Alliance::Blue,
            tempo::detail::HeadingSpec::hold(0.2), Pose2d{1, 7, 0.2},
            Translation2d{15, 7}, 0, 0, {}, {}, crossings);
    };
    auto actual = plan(stored.allowance_m);
    auto expected = plan(2);
    auto boundary = plan(0);
    auto poses = GA::planned_poses(actual, 500);
    auto expected_poses = GA::planned_poses(expected, 500);
    ASSERT_EQ(poses.size(), expected_poses.size());
    double lowest = 8;
    for (std::size_t i = 0; i < poses.size(); ++i) {
        EXPECT_DOUBLE_EQ(poses[i].x_m, expected_poses[i].x_m);
        EXPECT_DOUBLE_EQ(poses[i].y_m, expected_poses[i].y_m);
        EXPECT_DOUBLE_EQ(poses[i].heading_rad, expected_poses[i].heading_rad);
        lowest = std::min(lowest, poses[i].y_m);
    }
    EXPECT_EQ(actual.sampled_rotation_headings(500), expected.sampled_rotation_headings(500));
    double boundary_lowest = 8;
    for (const auto& pose : GA::planned_poses(boundary, 500)) boundary_lowest = std::min(boundary_lowest, pose.y_m);
    EXPECT_LT(lowest, boundary_lowest - 0.5);
}

TEST(TerrainTargetTest, DescriptorsAreImmutableAndEachCallReplacesHeading) {
    auto plain = tempo::Terrain::named("block");
    auto targeted = plain.target(Pose2d{8, 5, 1.7});
    auto overridden = targeted.target(Pose2d{8, 5, 1.7}, 0.4);
    EXPECT_FALSE(GA::target_point(plain));
    EXPECT_FALSE(plain.heading_rad());
    ASSERT_TRUE(GA::target_point(targeted));
    EXPECT_DOUBLE_EQ(GA::target_point(targeted)->x_m, 8);
    EXPECT_DOUBLE_EQ(GA::target_point(targeted)->y_m, 5);
    ASSERT_TRUE(targeted.heading_rad());
    EXPECT_DOUBLE_EQ(*targeted.heading_rad(), 1.7);
    ASSERT_TRUE(overridden.heading_rad());
    EXPECT_DOUBLE_EQ(*overridden.heading_rad(), 0.4);
    auto replaced = overridden.target(Translation2d{3, 4});
    EXPECT_DOUBLE_EQ(GA::target_point(replaced)->x_m, 3);
    EXPECT_DOUBLE_EQ(GA::target_point(replaced)->y_m, 4);
    EXPECT_FALSE(replaced.heading_rad());
    EXPECT_FALSE(overridden.target(3, 4).heading_rad());
    EXPECT_DOUBLE_EQ(*overridden.target(Pose2d{3, 4, 0.8}).heading_rad(), 0.8);
}

TEST(TerrainTargetTest, EveryHeadingOverrideAcceptsZero) {
    auto terrain = tempo::Terrain::named("block");
    for (const auto& crossing : {terrain.target(8, 5, 0),
            terrain.target(Translation2d{8, 5}, 0),
            terrain.target(Pose2d{8, 5, 1.7}, 0)}) {
        ASSERT_TRUE(crossing.heading_rad());
        EXPECT_DOUBLE_EQ(*crossing.heading_rad(), 0);
    }
}

TEST(TerrainTargetTest, NonfiniteValuesAreRejected) {
    auto terrain = tempo::Terrain::named("block");
    for (double invalid : {std::numeric_limits<double>::quiet_NaN(),
            std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity()}) {
        EXPECT_THROW(terrain.target(invalid, 5), std::invalid_argument);
        EXPECT_THROW(terrain.target(8, invalid), std::invalid_argument);
        EXPECT_THROW(terrain.target(8, 5, invalid), std::invalid_argument);
        EXPECT_THROW(terrain.target(Pose2d{8, 5, invalid}), std::invalid_argument);
        EXPECT_THROW(terrain.target(Translation2d{8, 5}, invalid), std::invalid_argument);
        EXPECT_THROW(terrain.target(Pose2d{invalid, 5, 0.2}, 0), std::invalid_argument);
        EXPECT_THROW(terrain.target(Pose2d{8, 5, 0.2}, invalid), std::invalid_argument);
        EXPECT_DOUBLE_EQ(*terrain.target(Pose2d{8, 5, invalid}, 0).heading_rad(), 0);
    }
}

TEST_F(TerrainCrossingTest, HeadingWithoutTargetIsRejectedByDirectConstructor) {
    EXPECT_THROW(build({{0, 0, std::nullopt, 0.4}}), std::invalid_argument);
}

TEST_F(TerrainCrossingTest, TargetJsonPreservesPositionAndOptionalHeading) {
    const auto terrain = tempo::Terrain::named("block");
    std::vector<std::pair<tempo::Terrain, std::optional<double>>> cases = {
        {terrain.target(Translation2d{8, 5}), std::nullopt},
        {terrain.target(Pose2d{8, 5, 1.7}), 1.7},
        {terrain.target(Pose2d{8, 5, 1.7}, 0), 0},
        {terrain.target(8, 5, 0.4), 0.4},
        {terrain.target(Translation2d{8, 5}, 0.6), 0.6},
    };
    for (const auto& [crossing, heading] : cases) {
        auto auto_run = tempo::Composer::start_at(Pose2d{1, 4, 0.2})
            .to(15, 4).cross(crossing) | tempo::detail::new_runtime;
        auto text = tempo::TempoAutoTestAccess::route_json(*auto_run);
        ASSERT_TRUE(text);
        auto target = nlohmann::json::parse(*text)["segments"][0]["crossings"][0]["target"];
        EXPECT_EQ(target["xM"], 8);
        EXPECT_EQ(target["yM"], 5);
        EXPECT_EQ(target.contains("headingRad"), heading.has_value());
        if (heading) {
            EXPECT_EQ(target["headingRad"], *heading);
        }
    }
}

TEST_F(TerrainCrossingTest, DirectConstructorPreservesTargetsWithOptionalVias) {
    for (auto heading : {std::optional<double>{}, std::optional<double>{0.4}, std::optional<double>{0}}) {
        for (int via_mode : {0, 1, 2}) {
            const auto terrain = tempo::Terrain::named("block");
            const auto crossing = !heading ? terrain.target(Translation2d{8, 5})
                : *heading == 0 ? terrain.target(Pose2d{8, 5, 1.7}, 0)
                : terrain.target(Pose2d{8, 5, *heading});
            std::vector<tempo::detail::Crossing> crossings = {{0, 0, GA::target_point(crossing), crossing.heading_rad()}};
            std::vector<Translation2d> vias = via_mode == 0
                ? std::vector<Translation2d>{} : std::vector<Translation2d>{{12, 4}};
            std::vector<double> caps = via_mode == 2 ? std::vector<double>{0.8} : std::vector<double>{};
            auto replanner = tempo::detail::ReplannerTestAccess::build(
                tempo::Tempo::pack(), tempo::Tempo::config(), tempo::Alliance::Blue,
                tempo::detail::HeadingSpec::hold(0.2), {1, 4, 0.2}, {15, 4}, 0, 0,
                {}, {}, crossings, {}, tempo::Control::standard(), tempo::CurveStyle::Smooth,
                internal_points(vias), {}, std::nullopt, tempo::RobotExtension::none(), caps);
            auto poses = GA::planned_poses(replanner, 1000);
            auto headings = replanner.sampled_rotation_headings(1000);
            double nearest = std::numeric_limits<double>::infinity();
            double maximum_heading_error = 0;
            size_t inside_count = 0;
            for (size_t i = 0; i < poses.size(); ++i) {
                const auto& pose = poses[i];
                nearest = std::min(nearest, std::hypot(pose.x_m - 8, pose.y_m - 5));
                if (pose.x_m > 7.2 && pose.x_m < 8.8) {
                    ++inside_count;
                    maximum_heading_error = std::max(maximum_heading_error,
                        std::abs(headings[i] - heading.value_or(0.2)));
                }
            }
            EXPECT_LT(nearest, 0.04);
            EXPECT_GT(inside_count, 0u);
            EXPECT_LE(maximum_heading_error, 1e-6);
            // Terrain [7,9], body radius .1, and .02 clearance set the crossing endpoints.
            for (double x : {6.88, 9.12, 12.0}) {
                if (x == 12 && via_mode != 2) continue;
                double lower = 0, upper = 30;
                for (int i = 0; i < 40; ++i) {
                    double middle = (lower + upper) / 2;
                    if (GA::target_pose(replanner, middle)->x_m < x) lower = middle;
                    else upper = middle;
                }
                auto velocity = tempo::detail::ReplannerTestAccess::target_velocity(replanner, upper);
                ASSERT_TRUE(velocity);
                EXPECT_GT(std::hypot(velocity->first, velocity->second), 0.1);
                if (x == 12) EXPECT_LE(std::hypot(velocity->first, velocity->second), 0.8 + 1e-6);
                else EXPECT_NEAR(velocity->second, 0, 1e-6);
            }
        }
    }
}

TEST_F(TerrainCrossingTest, ComposerRuntimeKeepsTarget) {
    auto auto_run = tempo::Composer::start_at(Pose2d{1, 4, 0.2})
        .origin_alliance(tempo::Alliance::Blue).to(15, 4)
        .cross(tempo::Terrain::named("block").target(Translation2d{8, 5}))
        | tempo::detail::new_runtime;
    GA::tick(*auto_run, Pose2d{1, 4, 0.2}, 0);
    double nearest = std::numeric_limits<double>::infinity();
    for (const auto& pose : GA::planned_poses(*auto_run, 1000)) {
        nearest = std::min(nearest, std::hypot(pose.x_m - 8, pose.y_m - 5));
    }
    EXPECT_LT(nearest, 0.04);
}

TEST_F(TerrainCrossingTest, DirectConstructorRejectsTargetOutsideNamedTerrain) {
    EXPECT_THROW(build({{0, 0, Translation2d{6, 5}}}), std::runtime_error);
}

TEST_F(TerrainCrossingTest, DirectTargetMetadataUsesCrossingOrderNotTerrainIndex) {
    std::vector<tempo::detail::Crossing> crossings = {{1, 0, Translation2d{3.5, 5}}};
    auto replanner = tempo::detail::ReplannerTestAccess::build(
        tempo::Tempo::pack(), tempo::Tempo::config(), tempo::Alliance::Blue,
        tempo::detail::HeadingSpec::hold(0.2), {1, 5, 0.2}, {6, 5}, 0, 0,
        {}, {}, crossings);
    double nearest = std::numeric_limits<double>::infinity();
    for (const auto& pose : GA::planned_poses(replanner, 1000)) {
        nearest = std::min(nearest, std::hypot(pose.x_m - 3.5, pose.y_m - 5));
    }
    EXPECT_LT(nearest, 0.02);
}

TEST_F(TerrainCrossingTest, ComposerRuntimeRunsTargetedCrossingsOnAnyLeg) {
    for (bool later_leg : {false, true}) {
        auto route = tempo::Composer::start_at(Pose2d{1, 4, 0.2});
        if (later_leg) route.to(3, 4);
        route.to(15, 4).cross(tempo::Terrain::named("block").target(8, 5));
        auto auto_run = route | tempo::detail::new_runtime;
        Pose2d pose{1, 4, 0.2};
        double nearest = std::numeric_limits<double>::infinity();
        bool finished = false;
        for (int tick = 0; tick < 2000; ++tick) {
            const double now = tick * 0.02;
            const auto output = GA::tick(*auto_run, pose, now);
            nearest = std::min(nearest, std::hypot(pose.x_m - 8, pose.y_m - 5));
            if (auto_run->is_complete(now)) {
                finished = true;
                break;
            }
            const auto c = std::cos(pose.heading_rad), s = std::sin(pose.heading_rad);
            pose.x_m += (output.vx_mps * c - output.vy_mps * s) * 0.02;
            pose.y_m += (output.vx_mps * s + output.vy_mps * c) * 0.02;
            pose.heading_rad += output.omega_rad_ps * 0.02;
        }
        EXPECT_TRUE(finished) << "later_leg=" << later_leg;
        EXPECT_LT(nearest, 0.08) << "later_leg=" << later_leg;
        EXPECT_LT(std::hypot(pose.x_m - 15, pose.y_m - 4), 0.06) << "later_leg=" << later_leg;
    }
}

// the terrain caps of tests/fixtures/api/terrainCaps.json, which the Java and
// Python bindings replay too (RouteConfigHandleTest, test_terrain_caps.py).
double fixture_number(const nlohmann::json& value) {
    if (value.is_string()) {
        const std::string text = value.get<std::string>();
        if (text == "inf") return std::numeric_limits<double>::infinity();
        if (text == "-inf") return -std::numeric_limits<double>::infinity();
        return std::numeric_limits<double>::quiet_NaN();
    }
    return value.get<double>();
}

TEST(TerrainCapsFixtureTest, EveryBindingResolvesTheSameCaps) {
    std::ifstream file(std::string(TEMPO_REPO_ROOT) + "/tests/fixtures/api/terrainCaps.json");
    ASSERT_TRUE(file.good()) << "tests/fixtures/api/terrainCaps.json is missing";
    const auto fixture = nlohmann::json::parse(file);
    // "block" and "small" on the (1,4) -> (15,4) line, one leg crossing each
    constexpr const char* kCapsPack = R"toml(
[meta]
name = "T"
year = 2026
version = 1

[field]
lengthM = 16.0
widthM = 8.0
origin = "alwaysBlue"
symmetry = "none"

[[terrain]]
id = "block"
shape = "rectangle"
minM = [7.0, 2.0]
maxM = [9.0, 6.0]
alliance = "neutral"

[[terrain]]
id = "small"
shape = "rectangle"
minM = [11.0, 3.5]
maxM = [11.5, 4.5]
alliance = "neutral"
)toml";
    for (const auto& c : fixture.at("cases")) {
        const std::string name = c.at("name").get<std::string>();
        tempo::detail::RobotConfig config;
        config.robot_radius_m = 0.1;
        if (!c.at("default").is_null()) {
            config.terrain = config.terrain.default_cap(fixture_number(c.at("default")));
        }
        for (const char* key : {"caps", "then"}) {
            if (!c.contains(key)) continue;
            for (const auto& [id, cap] : c.at(key).items()) {
                config.terrain = config.terrain.cap(id, fixture_number(cap));
            }
        }
        const auto& expected = c.at("expected");
        for (const auto& [id, cap] : expected.items()) {
            const std::optional<double> resolved = config.terrain.cap_for(id);
            if (cap.is_null()) {
                EXPECT_FALSE(resolved.has_value()) << name << " " << id;
            } else {
                ASSERT_TRUE(resolved.has_value()) << name << " " << id;
                EXPECT_DOUBLE_EQ(*resolved, cap.get<double>()) << name << " " << id;
            }
        }

        tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(kCapsPack));
        tempo::Tempo::configure(config);
        auto run = tempo::Composer::start_at(Pose2d{1.0, 4.0, 0.0})
            .origin_alliance(tempo::Alliance::Neutral)
            .to(10.0, 4.0).cross(tempo::Terrain::named("block"))
            .to(15.0, 4.0).cross(tempo::Terrain::named("small"))
            | tempo::detail::new_runtime;
        const auto text = tempo::TempoAutoTestAccess::route_json(*run);
        ASSERT_TRUE(text.has_value()) << name;
        const auto route = nlohmann::json::parse(*text);
        for (std::size_t leg = 0; leg < 2; ++leg) {
            const auto& crossing = route["segments"][leg]["crossings"][0];
            const std::string id = crossing["id"].get<std::string>();
            const auto& cap = expected.at(id);
            if (cap.is_null()) {
                EXPECT_FALSE(crossing.contains("capMps")) << name << " " << crossing.dump();
            } else {
                ASSERT_TRUE(crossing.contains("capMps")) << name << " " << crossing.dump();
                EXPECT_DOUBLE_EQ(crossing["capMps"].get<double>(), cap.get<double>()) << name;
            }
        }
        run.reset();
        tempo::Tempo::reset_for_testing();
    }
}

} // namespace
