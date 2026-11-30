// value-type tests; these don't load the native library.
#include <gtest/gtest.h>

#include <bit>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <string>

#include <nlohmann/json.hpp>

#include "tempo/Tempo.h"
#include "geometry.h"


TEST(JunctionTest, Factories) {
    EXPECT_DOUBLE_EQ(tempo::Junction::smooth().velocity_fraction, 0.7);
    EXPECT_DOUBLE_EQ(tempo::Junction::smooth(0.5).velocity_fraction, 0.5);
    EXPECT_THROW(tempo::Junction::smooth(0.0), std::invalid_argument);
    EXPECT_THROW(tempo::Junction::smooth(1.5), std::invalid_argument);
    EXPECT_THROW(tempo::Junction::smooth(std::nan("")), std::invalid_argument);
    EXPECT_THROW(tempo::Junction::wait(std::nan("")), std::invalid_argument);
    try {
        tempo::Junction::smooth(1.5);
    } catch (const std::invalid_argument& refused) {
        EXPECT_STREQ("fraction must be in (0, 1]; got 1.5", refused.what());
    }
    EXPECT_DOUBLE_EQ(tempo::Junction::wait(1.5).wait_s, 1.5);
    EXPECT_THROW(tempo::Junction::wait(-1.0), std::invalid_argument);
    EXPECT_EQ(tempo::Junction::stop().kind, tempo::Junction::Kind::Stop);
}

TEST(MirroringTest, FlipPointAndPose) {
    Translation2d center{8.0, 4.0};
    auto p = tempo::Mirroring::flip(Translation2d{2.0, 1.0}, center);
    EXPECT_DOUBLE_EQ(p.x_m, 14.0);
    EXPECT_DOUBLE_EQ(p.y_m, 7.0);

    auto pose = tempo::Mirroring::flip(Pose2d{2.0, 1.0, 0.0}, center);
    EXPECT_DOUBLE_EQ(pose.x_m, 14.0);
    EXPECT_DOUBLE_EQ(pose.heading_rad, std::numbers::pi);
}

// a flipped heading that lands in [-π, π] comes back as computed, as the
// core's wrap_pi and Python's _wrap_pi return it. The atan2 round trip moves
// this one by an ulp.
TEST(MirroringTest, AnInRangeHeadingIsNotRoundTrippedThroughAtan2) {
    const double rad = -2.193243390238891;
    const double flipped = rad + std::numbers::pi;
    ASSERT_NE(std::atan2(std::sin(flipped), std::cos(flipped)), flipped)
        << "the premise: atan2 moves this heading";
    EXPECT_EQ(tempo::Mirroring::flip_heading(rad), flipped);
    EXPECT_EQ(tempo::Mirroring::flip(Pose2d{2.0, 1.0, rad}, Translation2d{8.0, 4.0})
                  .heading_rad,
              flipped);
}

// every flip in the shared table returns the core's bits, the flips that
// leave [-π, π] included: the wrap takes std::fmod by 2π and one correction,
// as the core's wrap_pi does. The core, Java and Python suites read the same
// table.
TEST(MirroringTest, EveryFlipInTheSharedTableReturnsTheCoresBits) {
    std::ifstream file(std::string(TEMPO_REPO_ROOT) + "/tests/fixtures/api/mirroredHeadings.json");
    ASSERT_TRUE(file.good()) << "tests/fixtures/api/mirroredHeadings.json is missing";
    const auto table = nlohmann::json::parse(file);
    const auto bits = [](const nlohmann::json& entry, const char* key) {
        return std::bit_cast<double>(
            static_cast<std::uint64_t>(std::stoull(entry.at(key).get<std::string>(), nullptr, 16)));
    };
    int moved = 0;
    for (const auto& entry : table.at("cases")) {
        const int symmetry = entry.at("symmetry").get<int>();
        const double heading = bits(entry, "headingBits");
        const double expected = bits(entry, "flippedBits");
        const double flipped = tempo::Mirroring::flip_heading(heading, symmetry);
        EXPECT_EQ(std::bit_cast<std::uint64_t>(flipped), std::bit_cast<std::uint64_t>(expected))
            << entry.dump();
        EXPECT_EQ(tempo::Mirroring::flip(Pose2d{0.0, 0.0, heading},
                                         Translation2d{8.27, 4.035}, symmetry)
                      .heading_rad,
                  expected)
            << entry.dump();
        const double unwrapped = symmetry == 1 ? std::numbers::pi - heading
                                               : heading + std::numbers::pi;
        moved += std::atan2(std::sin(unwrapped), std::cos(unwrapped)) != expected;
    }
    EXPECT_GT(moved, 0) << "the premise: the atan2 round trip misses some of these";
}

TEST(MirroringTest, MirrorSymmetryReflectsAcrossCenterX) {
    const Translation2d center{8.0, 4.0};
    // symmetry 1 reflects across x = cx: y is preserved and a heading maps
    // theta -> pi - theta, where the rotational flip would negate both axes.
    auto point = tempo::Mirroring::flip(Translation2d{2.0, 1.0}, center, 1);
    EXPECT_DOUBLE_EQ(point.x_m, 14.0);
    EXPECT_DOUBLE_EQ(point.y_m, 1.0);

    auto pose = tempo::Mirroring::flip(Pose2d{2.0, 1.0, 0.3}, center, 1);
    EXPECT_DOUBLE_EQ(pose.x_m, 14.0);
    EXPECT_DOUBLE_EQ(pose.y_m, 1.0);
    EXPECT_NEAR(pose.heading_rad, std::numbers::pi - 0.3, 1e-12);
    EXPECT_NEAR(tempo::Mirroring::flip_heading(0.3, 1), std::numbers::pi - 0.3, 1e-12);

    // symmetry 2 ("none") takes the rotational path, as the core does.
    auto none = tempo::Mirroring::flip(Translation2d{2.0, 1.0}, center, 2);
    EXPECT_DOUBLE_EQ(none.x_m, 14.0);
    EXPECT_DOUBLE_EQ(none.y_m, 7.0);

    auto aimed = tempo::detail::Aim::toward(Translation2d{2.0, 1.0}).flipped(center, 1);
    ASSERT_TRUE(aimed.point().has_value());
    EXPECT_DOUBLE_EQ(aimed.point()->x_m, 14.0);
    EXPECT_DOUBLE_EQ(aimed.point()->y_m, 1.0);
    auto held = tempo::detail::Aim::heading(0.3).flipped(center, 1);
    EXPECT_NEAR(held.heading_rad(), std::numbers::pi - 0.3, 1e-12);

    auto spec = tempo::detail::flip_heading_spec(
        tempo::detail::HeadingSpec::to_angle(0.3, 0.7), center, 1);
    EXPECT_NEAR(spec.start_heading_rad, std::numbers::pi - 0.3, 1e-12);
    ASSERT_EQ(spec.keyframes.size(), 1u);
    EXPECT_NEAR(spec.keyframes[0].angle_rad, std::numbers::pi - 0.7, 1e-12);
}

TEST(MirroringTest, FlipHeadingSpec) {
    Translation2d center{8.0, 4.0};

    // Hold: start heading flips by π; face_travel preserved (false here).
    auto held = tempo::detail::flip_heading_spec(tempo::detail::HeadingSpec::hold(0.0), center);
    EXPECT_FALSE(held.face_travel);
    EXPECT_DOUBLE_EQ(held.start_heading_rad, std::numbers::pi);
    EXPECT_TRUE(held.keyframes.empty());

    // end keyframe angle flips by π too.
    auto baked = tempo::detail::flip_heading_spec(tempo::detail::HeadingSpec::to_angle(0.0, 0.0), center);
    ASSERT_EQ(baked.keyframes.size(), 1u);
    EXPECT_DOUBLE_EQ(baked.keyframes[0].angle_rad, std::numbers::pi);

    // face_travel survives the mirror.
    auto ft = tempo::detail::flip_heading_spec(tempo::detail::HeadingSpec::face_travel_at(0.0), center);
    EXPECT_TRUE(ft.face_travel);
}

TEST(AimTest, AimAndFlip) {
    // TowardPoint resolves to the bearing from the robot to the point.
    auto t = tempo::detail::Aim::toward(Translation2d{1.0, 1.0});
    EXPECT_FALSE(t.is_static());
    auto resolved = t.resolve_heading_rad(Pose2d{0.0, 0.0, 0.0});
    ASSERT_TRUE(resolved.has_value());
    EXPECT_NEAR(*resolved, std::numbers::pi / 4.0, 1e-9);

    // a fixed angle flips by π; a toward point flips like any field point.
    auto s = tempo::detail::Aim::heading(0.0).flipped(Translation2d{8.0, 4.0});
    ASSERT_TRUE(s.is_static());
    EXPECT_DOUBLE_EQ(s.heading_rad(), std::numbers::pi);
}

TEST(AimTest, ModifiersValidateAndDisplaceEachOther) {
    const auto base = tempo::detail::Aim::heading(0.5);
    EXPECT_THROW(base.from(1.5), std::invalid_argument);
    EXPECT_THROW(base.from(-0.1), std::invalid_argument);
    EXPECT_THROW(base.from(std::numeric_limits<double>::quiet_NaN()), std::invalid_argument);
    EXPECT_THROW(base.turning_at(0.0), std::invalid_argument);
    EXPECT_THROW(base.turning_at(-1.0), std::invalid_argument);
    EXPECT_THROW(base.turning_at(std::numeric_limits<double>::infinity()),
                 std::invalid_argument);

    // a keyframe fraction and a condition are two ways to say when the aim
    // arms, so setting one clears the other.
    const auto gated = base.when(tempo::Condition::passed("marker"));
    ASSERT_TRUE(gated.condition().has_value());
    EXPECT_FALSE(gated.at_fraction().has_value());
    const auto placed = gated.from(0.5);
    EXPECT_FALSE(placed.condition().has_value());
    ASSERT_TRUE(placed.at_fraction().has_value());
    EXPECT_DOUBLE_EQ(*placed.at_fraction(), 0.5);
    const auto regated = placed.when(tempo::Condition::passed("marker"));
    EXPECT_FALSE(regated.at_fraction().has_value());
    EXPECT_TRUE(regated.condition().has_value());

    // the turn-rate cap is independent of both and survives either.
    const auto capped = base.turning_at(1.25).when(tempo::Condition::passed("marker")).from(0.25);
    ASSERT_TRUE(capped.turn_rate_rad_s().has_value());
    EXPECT_DOUBLE_EQ(*capped.turn_rate_rad_s(), 1.25);
}

TEST(KeepInTest, FactoriesAndGrow) {
    auto r = tempo::KeepIn::rectangle(0.0, 0.0, 4.0, 4.0);
    EXPECT_EQ(r.kind, tempo::KeepIn::Kind::Rect);
    auto g = r.grown_by(0.5);
    EXPECT_DOUBLE_EQ(g.min_x, -0.5);
    EXPECT_DOUBLE_EQ(g.max_x, 4.5);

    auto c = tempo::KeepIn::circle(1.0, 2.0, 3.0);
    EXPECT_DOUBLE_EQ(c.grown_by(0.5).radius_m, 3.5);
}

// value types (mirrors Java LegOrderTest's Region/Speed cases)

TEST(RegionTest, OneShapeServesBothVerbs) {
    // One Region value reaches either verb, lowering to KeepIn or AvoidRegion
    // at the call site.
    auto circle = tempo::Region::circle(Translation2d{5.0, 5.0}, 0.6096);
    EXPECT_EQ(circle.as_keep_in().kind, tempo::KeepIn::Kind::Circle);
    EXPECT_NEAR(circle.as_keep_in().radius_m, 0.6096, 1e-12);
    EXPECT_EQ(circle.as_avoid_region().kind, tempo::AvoidRegion::Kind::Circle);
    EXPECT_NEAR(circle.as_avoid_region().radius_m, 0.6096, 1e-12);
}

TEST(RegionTest, ASquareLowersToItsRectangleForBothCarriers) {
    // C++'s AvoidRegion has no square case (Java's AvoidZone does), so the
    // square lowers on both sides here. Same area either way.
    auto square = tempo::Region::square(Translation2d{4.0, 4.0}, 2.0);
    EXPECT_EQ(square.as_keep_in().kind, tempo::KeepIn::Kind::Rect);
    EXPECT_NEAR(square.as_keep_in().min_x, 3.0, 1e-12);
    EXPECT_NEAR(square.as_keep_in().max_y, 5.0, 1e-12);
    EXPECT_EQ(square.as_avoid_region().kind, tempo::AvoidRegion::Kind::Rect);
    EXPECT_NEAR(square.as_avoid_region().max_x, 5.0, 1e-12);
}

TEST(RegionTest, RejectsShapesWithNoArea) {
    EXPECT_THROW(tempo::Region::rectangle(5, 5, 5, 6), std::invalid_argument);
    EXPECT_THROW(tempo::Region::circle(0, 0, 0), std::invalid_argument);
    EXPECT_THROW(tempo::Region::square(0, 0, -1), std::invalid_argument);
}

TEST(SpeedTest, ScalesWithTheCeilingRatherThanHardcodingNumbers) {
    // full resolves against this tank robot's 4 m/s ceiling, and Half keeps
    // its ratio to Full.
    tempo::TrajectoryConstraints tank;
    tank.max_velocity_mps = 4.0;
    tank.max_acceleration_mps2 = 3.0;
    tank.max_centripetal_mps2 = 5.0;

    EXPECT_NEAR(tempo::speed_of(tempo::Speed::Full, tank).max_velocity_mps, 4.0, 1e-12);
    EXPECT_NEAR(tempo::speed_of(tempo::Speed::Half, tank).max_velocity_mps, 2.0, 1e-12);
    EXPECT_NEAR(
        tempo::speed_of(tempo::Speed::Half, tank).max_acceleration_mps2, 1.5, 1e-12);
    EXPECT_NEAR(
        tempo::speed_of(tempo::Speed::Crawl, tank).max_centripetal_mps2, 1.25, 1e-12);
    // Entry/exit velocity belongs to the junction rather than to the speed
    // level.
    EXPECT_NEAR(
        tempo::speed_of(tempo::Speed::Crawl, tank).start_velocity_mps, 0.0, 1e-12);
}

TEST(ProgressTest, TypedWhensRejectTheValuesThatCannotMeanAnything) {
    EXPECT_NEAR(tempo::Condition::progress(0.75).trigger_value(), 0.75, 1e-12);
    EXPECT_NEAR(tempo::Condition::match_time(5.0).trigger_value(), 5.0, 1e-12);
    EXPECT_THROW(tempo::Condition::progress(1.5), std::invalid_argument);
    EXPECT_THROW(tempo::Condition::progress(-0.1), std::invalid_argument);
    EXPECT_THROW(tempo::Condition::match_time(-1.0), std::invalid_argument);
    // Java and Python reject a non-finite match time at the authoring call;
    // serialized as JSON, infinity becomes null and the core refuses the whole
    // route at the first tick, far from the line that wrote it.
    EXPECT_THROW(tempo::Condition::match_time(std::numeric_limits<double>::infinity()),
                 std::invalid_argument);
    EXPECT_THROW(tempo::Condition::match_time(std::numeric_limits<double>::quiet_NaN()),
                 std::invalid_argument);
}
