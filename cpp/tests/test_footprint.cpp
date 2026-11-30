#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <numbers>

#include "config_refusal.h"
#include "internal/ResolvedFootprint.h"
#include "tempo/detail/Aim.h"
#include "tempo/RobotFootprint.h"
#include "tempo/Replanner.h"
#include "tempo/TempoConfig.h"
#include "tempo/BumperConfigs.h"
#include "geometry.h"

// footprint geometry parity with Java/Python: the C++ RobotFootprint must derive
// the same circumradius (the planner's rotation-safe clearance) from the same
// frame + bumper description. Reference values mirror RobotFootprintTest.java.

using tempo::BumperConfigs;
using tempo::Corner;
using tempo::RobotFootprint;

namespace {

tempo::TempoConfig robot() {
    return tempo::TempoConfig{}
        .with_mecanum(tempo::MecanumConfigs{})
        .with_limits(tempo::LimitsConfigs::of(tempo::TrajectoryConstraints::defaults()));
}

/// the config of a robot with this frame and these bumpers.
tempo::detail::RobotConfig framed(double width, double length, const BumperConfigs& bumpers = {}) {
    return tempo::detail::resolve(robot().with_frame(width, length).with_bumpers(bumpers));
}

/// the config of a robot with this whole outline.
tempo::detail::RobotConfig whole(const RobotFootprint& outline) {
    return tempo::detail::resolve(robot().with_footprint(outline));
}

void expect_footprint(const tempo::detail::RobotConfig& config, const RobotFootprint& expected) {
    EXPECT_DOUBLE_EQ(expected.circumradius_m(), config.robot_radius_m);
    ASSERT_EQ(GA::vertices(expected).size(), config.footprint_vertices.size());
    for (std::size_t i = 0; i < GA::vertices(expected).size(); ++i) {
        EXPECT_DOUBLE_EQ(GA::vertices(expected)[i].x_m, config.footprint_vertices[i][0]);
        EXPECT_DOUBLE_EQ(GA::vertices(expected)[i].y_m, config.footprint_vertices[i][1]);
    }
}

void expect_same_outline(const tempo::detail::RobotConfig& config,
                         const tempo::detail::RobotConfig& expected) {
    EXPECT_DOUBLE_EQ(expected.robot_radius_m, config.robot_radius_m);
    ASSERT_EQ(expected.footprint_vertices.size(), config.footprint_vertices.size());
    for (std::size_t i = 0; i < expected.footprint_vertices.size(); ++i) {
        EXPECT_DOUBLE_EQ(expected.footprint_vertices[i][0], config.footprint_vertices[i][0]);
        EXPECT_DOUBLE_EQ(expected.footprint_vertices[i][1], config.footprint_vertices[i][1]);
    }
}

} // namespace

TEST(ConfigOutline, AsymmetricBumpersChangeNativeRouteAndClearWall) {
    auto pack = tempo::GamePack::from_toml(R"(
[meta]
name="bumper clearance"
year=2026
version=1
[field]
lengthM=12.0
widthM=12.0
origin="alwaysBlue"
symmetry="none"
[[obstacles]]
id="wall"
shape="rectangle"
minM=[5.6,4.0]
maxM=[6.6,6.0]
)");
    const double headings[] = {0, std::numbers::pi, -std::numbers::pi / 2, std::numbers::pi / 2};
    for (int side = 0; side < 4; ++side) {
        for (double thickness : {0.0, 0.4}) {
            BumperConfigs bumpers;
            switch (side) {
                case 0: bumpers.front_thickness(thickness); break;
                case 1: bumpers.back_thickness(thickness); break;
                case 2: bumpers.left_thickness(thickness); break;
                case 3: bumpers.right_thickness(thickness); break;
            }
            const auto config = framed(0.6, 0.6, bumpers);
            EXPECT_NEAR(std::hypot(0.3 + thickness, 0.3), config.robot_radius_m, 1e-12);
            auto planner = tempo::Replanner::build(pack, config, tempo::Alliance::Blue, std::nullopt,
                Pose2d{5, 2, headings[side]}, Translation2d{5, 8}, 0);
            const auto poses = GA::planned_poses(planner, 1000);
            ASSERT_EQ(1000u, poses.size());
            double detour = 0;
            for (const auto& pose : poses) {
                const bool overlaps = pose.x_m + 0.3 + thickness > 5.6 + 1e-7
                    && pose.x_m - 0.3 < 6.6 - 1e-7
                    && pose.y_m + 0.3 > 4 + 1e-7 && pose.y_m - 0.3 < 6 - 1e-7;
                EXPECT_FALSE(overlaps) << "Bumper contact at " << pose.x_m << ", " << pose.y_m;
                detour = std::max(detour, std::abs(pose.x_m - 5));
            }
            EXPECT_TRUE(thickness == 0 ? detour < 1e-7 : detour > 0.09);
            EXPECT_NEAR(5, poses.back().x_m, 1e-5);
            EXPECT_NEAR(8, poses.back().y_m, 1e-5);
        }
    }
}

TEST(ConfigOutline, AFrameAloneHasNoBumpers) {
    const auto config = tempo::detail::resolve(robot().with_frame(0.6, 0.7));
    expect_same_outline(config, framed(0.6, 0.7, BumperConfigs{}));
    EXPECT_NEAR(std::hypot(0.35, 0.3), config.robot_radius_m, 1e-12);
    expect_footprint(config, RobotFootprint::rectangle(0.6, 0.7));
}

TEST(ConfigOutline, UniformBumpersMatchGeometry) {
    const auto config = framed(0.6, 0.7, BumperConfigs{}.thickness(0.075));
    expect_footprint(config, RobotFootprint::rectangle(0.75, 0.85));
    EXPECT_NEAR(std::hypot(0.425, 0.375), config.robot_radius_m, 1e-12);
}

TEST(ConfigOutline, AsymmetricBumpersMatchGeometry) {
    const auto config = framed(0.6, 0.7,
                               BumperConfigs{}.thickness(0.075).front_thickness(0.20)
                                   .back_thickness(0.05).left_thickness(0.10)
                                   .right_thickness(0.025));
    expect_same_outline(config, framed(0.6, 0.7,
                                       BumperConfigs{}.front_thickness(0.20).back_thickness(0.05)
                                           .left_thickness(0.10).right_thickness(0.025)));
    EXPECT_NEAR(0.55, config.footprint_vertices[0][0], 1e-12);
    EXPECT_NEAR(-0.325, config.footprint_vertices[0][1], 1e-12);
    EXPECT_NEAR(-0.40, config.footprint_vertices[2][0], 1e-12);
    EXPECT_NEAR(0.40, config.footprint_vertices[2][1], 1e-12);
}

TEST(ConfigOutline, MixedCornerShapesMatchGeometry) {
    const auto config = framed(0.6, 0.7,
                               BumperConfigs{}.thickness(0.075).chamfer_corners(0.05)
                                   .round_corner(Corner::FrontRight, 0.08)
                                   .square_corner(Corner::BackRight));
    expect_same_outline(config, framed(0.6, 0.7,
                                       BumperConfigs{}.thickness(0.075)
                                           .round_corner(Corner::FrontRight, 0.08)
                                           .chamfer_corner(Corner::FrontLeft, 0.05)
                                           .chamfer_corner(Corner::BackLeft, 0.05)));
    EXPECT_EQ(10u, config.footprint_vertices.size());
}

TEST(ConfigOutline, ASidesOwnThicknessBeatsTheAllSidesSettingInEitherOrder) {
    const auto side_first = framed(0.6, 0.7,
                                   BumperConfigs{}.front_thickness(0.10).back_thickness(0.20)
                                       .left_thickness(0.30).thickness(0.09));
    const auto side_last = framed(0.6, 0.7,
                                  BumperConfigs{}.thickness(0.09).front_thickness(0.10)
                                      .back_thickness(0.20).left_thickness(0.30));
    expect_same_outline(side_first, side_last);
    ASSERT_TRUE(side_first.frame_and_bumpers_m.has_value());
    const auto& f = *side_first.frame_and_bumpers_m;
    EXPECT_DOUBLE_EQ(0.10, f[2]);
    EXPECT_DOUBLE_EQ(0.20, f[3]);
    EXPECT_DOUBLE_EQ(0.30, f[4]);
    EXPECT_DOUBLE_EQ(0.09, f[5]) << "the side left out takes the all-sides thickness";
}

TEST(ConfigOutline, ACornersOwnShapeBeatsTheAllCornersSettingInEitherOrder) {
    const auto corner_first = framed(0.6, 0.7,
                                     BumperConfigs{}.thickness(0.075)
                                         .chamfer_corner(Corner::BackRight, 0.05)
                                         .square_corner(Corner::FrontLeft)
                                         .round_corners(0.08));
    const auto corner_last = framed(0.6, 0.7,
                                    BumperConfigs{}.thickness(0.075).round_corners(0.08)
                                        .square_corner(Corner::FrontLeft)
                                        .chamfer_corner(Corner::BackRight, 0.05));
    expect_same_outline(corner_first, corner_last);
    expect_same_outline(corner_first, framed(0.6, 0.7,
                                             BumperConfigs{}.thickness(0.075)
                                                 .chamfer_corner(Corner::BackRight, 0.05)
                                                 .round_corner(Corner::FrontRight, 0.08)
                                                 .round_corner(Corner::BackLeft, 0.08)));
}

TEST(ConfigOutline, BetweenRoundAndChamferCornersTheLaterCallWins) {
    expect_same_outline(framed(0.6, 0.7, BumperConfigs{}.round_corners(0.08).chamfer_corners(0.03)),
                        framed(0.6, 0.7, BumperConfigs{}.chamfer_corners(0.03)));
    expect_same_outline(framed(0.6, 0.7, BumperConfigs{}.chamfer_corners(0.03).round_corners(0.08)),
                        framed(0.6, 0.7, BumperConfigs{}.round_corners(0.08)));
}

TEST(ConfigOutline, UnsetCornersAreSquare) {
    const auto config = framed(0.6, 0.7, BumperConfigs{}.thickness(0.075)
                                             .chamfer_corner(Corner::FrontLeft, 0.05));
    EXPECT_EQ(5u, config.footprint_vertices.size());
}

TEST(ConfigOutline, TheLastBumpersGivenWin) {
    const auto first = BumperConfigs{}.thickness(0.50).round_corners(0.09);
    const auto last = BumperConfigs{}.front_thickness(0.01).back_thickness(0.02)
                          .left_thickness(0.03).right_thickness(0.04)
                          .chamfer_corner(Corner::BackRight, 0.05);
    const auto config = tempo::detail::resolve(
        robot().with_frame(0.6, 0.7).with_bumpers(first).with_bumpers(last));
    expect_same_outline(config, framed(0.6, 0.7, last));
}

TEST(ConfigOutline, AWholeOutlineRefusesBumpersAndAFrameInEitherOrder) {
    const auto outline = RobotFootprint::circle(0.45);
    const auto bumpers = BumperConfigs{}.thickness(0.05);
    const std::string message = tempo_test::config_refusal("footprintAndFrame");
    const auto refused = [&](const tempo::TempoConfig& config) {
        try {
            (void)tempo::detail::resolve(config);
            ADD_FAILURE() << "both outlines were taken";
        } catch (const std::logic_error& error) {
            EXPECT_EQ(message, error.what());
        }
    };
    refused(robot().with_footprint(outline).with_frame(0.6, 0.7).with_bumpers(bumpers));
    refused(robot().with_frame(0.6, 0.7).with_bumpers(bumpers).with_footprint(outline));
    refused(robot().with_footprint(outline).with_bumpers(bumpers));
    refused(robot().with_bumpers(bumpers).with_footprint(outline));
    refused(robot().with_footprint(outline).with_frame(0.6, 0.7));
    expect_footprint(whole(outline), outline);
}

TEST(ConfigOutline, BumpersNeedAFrame) {
    try {
        (void)tempo::detail::resolve(robot().with_bumpers(BumperConfigs{}.thickness(0.05)));
        ADD_FAILURE() << "bumpers with no frame resolved";
    } catch (const std::logic_error& error) {
        EXPECT_EQ(tempo_test::config_refusal("bumpersNoFrame"), error.what());
    }
}

TEST(ConfigOutline, CustomPolygonAndMissingOutlineKeepExistingSemantics) {
    const std::vector<Translation2d> vertices{{0.3, 0.0}, {0.0, 0.3}, {-0.3, 0.0}};
    const auto outline = RobotFootprint::polygon(vertices);
    expect_footprint(whole(outline), outline);

    // no outline to plan with, as in Java and Python
    EXPECT_THROW((void)tempo::detail::resolve(robot()), std::logic_error);
}

TEST(ConfigOutline, GivingBumpersCopiesThem) {
    BumperConfigs bumpers;
    bumpers.thickness(0.075).round_corner(Corner::FrontLeft, 0.04);
    auto copied = bumpers;
    const auto config = robot().with_frame(0.6, 0.7).with_bumpers(bumpers);
    const auto before = framed(0.6, 0.7,
                               BumperConfigs{}.thickness(0.075).round_corner(Corner::FrontLeft, 0.04));
    bumpers.front_thickness(0.25).square_corner(Corner::FrontLeft);
    expect_same_outline(tempo::detail::resolve(config), before);
    expect_same_outline(framed(0.6, 0.7, copied), before);
    expect_same_outline(framed(0.6, 0.7, bumpers),
                        framed(0.6, 0.7, BumperConfigs{}.thickness(0.075).front_thickness(0.25)));
    copied.back_thickness(0.30);
    expect_same_outline(framed(0.6, 0.7, bumpers),
                        framed(0.6, 0.7, BumperConfigs{}.thickness(0.075).front_thickness(0.25)));
}

TEST(ConfigOutline, AFrameRejectsNonfiniteAndNonpositiveDimensions) {
    for (const double invalid : {0.0, -0.1, std::nan(""),
                                std::numeric_limits<double>::infinity(),
                                -std::numeric_limits<double>::infinity()}) {
        SCOPED_TRACE(invalid);
        tempo::TempoConfig config;
        EXPECT_THROW(config.with_frame(invalid, 0.7), std::invalid_argument);
        EXPECT_THROW(config.with_frame(0.6, invalid), std::invalid_argument);
    }
}

TEST(BumperConfigs, ThicknessRejectsNonfiniteAndNegativeWithoutChange) {
    BumperConfigs bumpers;
    bumpers.thickness(0.075).round_corner(Corner::FrontLeft, 0.04);
    const auto expected = framed(0.6, 0.7, bumpers);
    for (const double invalid : {-0.1, std::nan(""),
                                std::numeric_limits<double>::infinity(),
                                -std::numeric_limits<double>::infinity()}) {
        SCOPED_TRACE(invalid);
        EXPECT_THROW(bumpers.thickness(invalid), std::invalid_argument);
        EXPECT_THROW(bumpers.front_thickness(invalid), std::invalid_argument);
        EXPECT_THROW(bumpers.back_thickness(invalid), std::invalid_argument);
        EXPECT_THROW(bumpers.left_thickness(invalid), std::invalid_argument);
        EXPECT_THROW(bumpers.right_thickness(invalid), std::invalid_argument);
        expect_same_outline(framed(0.6, 0.7, bumpers), expected);
    }
}

TEST(BumperConfigs, SettersReturnTheObjectAndAcceptZeroThickness) {
    BumperConfigs bumpers;
    EXPECT_EQ(&bumpers, &bumpers.thickness(0.0));
    EXPECT_EQ(&bumpers, &bumpers.front_thickness(0.0));
    EXPECT_EQ(&bumpers, &bumpers.back_thickness(0.0));
    EXPECT_EQ(&bumpers, &bumpers.left_thickness(0.0));
    EXPECT_EQ(&bumpers, &bumpers.right_thickness(0.0));
    EXPECT_EQ(&bumpers, &bumpers.round_corners(0.01));
    EXPECT_EQ(&bumpers, &bumpers.chamfer_corners(0.01));
    EXPECT_EQ(&bumpers, &bumpers.round_corner(Corner::FrontLeft, 0.01));
    EXPECT_EQ(&bumpers, &bumpers.chamfer_corner(Corner::FrontLeft, 0.01));
    EXPECT_EQ(&bumpers, &bumpers.square_corner(Corner::FrontLeft));
}

TEST(RobotFootprint, RectangleCircumradiusIsCornerDistance) {
    auto f = RobotFootprint::rectangle(0.8, 0.6);  // width(Y)=0.8, length(X)=0.6
    EXPECT_NEAR(std::hypot(0.4, 0.3), f.circumradius_m(), 1e-9);
    EXPECT_EQ(4u, GA::vertices(f).size());
}

TEST(RobotFootprint, CircleAndHexagon) {
    auto c = RobotFootprint::circle(0.55);
    EXPECT_NEAR(0.55, c.circumradius_m(), 1e-12);
    for (const auto& p : GA::vertices(c)) EXPECT_NEAR(0.55, std::hypot(p.x_m, p.y_m), 1e-9);

    auto h = RobotFootprint::hexagon(0.35);
    EXPECT_NEAR(0.35 / std::cos(std::numbers::pi / 6.0), h.circumradius_m(), 1e-9);
    EXPECT_EQ(6u, GA::vertices(h).size());
}

TEST(ConfigOutline, UniformBumpersExpandFrameEqually) {
    // Frame 0.6 (Y) x 0.7 (X) + 0.075 bumpers -> corner (0.425, 0.375).
    const auto config = framed(0.6, 0.7, BumperConfigs{}.thickness(0.075));
    EXPECT_NEAR(std::hypot(0.425, 0.375), config.robot_radius_m, 1e-9);
    EXPECT_EQ(4u, config.footprint_vertices.size());
}

TEST(ConfigOutline, PerSideThicknessIsApplied) {
    const auto config = framed(0.6, 0.7,
                               BumperConfigs{}.front_thickness(0.20).back_thickness(0.05)
                                   .left_thickness(0.05).right_thickness(0.05));
    double maxX = -1e9, minX = 1e9;
    for (const auto& p : config.footprint_vertices) {
        maxX = std::max(maxX, p[0]);
        minX = std::min(minX, p[0]);
    }
    EXPECT_NEAR(0.35 + 0.20, maxX, 1e-9);
    EXPECT_NEAR(-(0.35 + 0.05), minX, 1e-9);
}

TEST(BumperConfigs, EachSideReadsBackAndAnUnsetSideTakesTheAllSidesThickness) {
    const auto changed = BumperConfigs{}.thickness(0.075).front_thickness(0.10)
                             .back_thickness(0.02).left_thickness(0.03);
    EXPECT_DOUBLE_EQ(0.10, changed.front_m());
    EXPECT_DOUBLE_EQ(0.02, changed.back_m());
    EXPECT_DOUBLE_EQ(0.03, changed.left_m());
    EXPECT_DOUBLE_EQ(0.075, changed.right_m());
    EXPECT_DOUBLE_EQ(0.0, BumperConfigs{}.front_thickness(0.1).back_m());
    BumperConfigs base;
    EXPECT_THROW(base.left_thickness(-0.01), std::invalid_argument);
}

TEST(ConfigOutline, ChamferReducesCircumradiusAndAddsVertices) {
    const auto square = framed(0.6, 0.7, BumperConfigs{}.thickness(0.075));
    const auto chamfered = framed(0.6, 0.7, BumperConfigs{}.thickness(0.075).chamfer_corners(0.10));
    EXPECT_LT(chamfered.robot_radius_m, square.robot_radius_m);
    EXPECT_EQ(8u, chamfered.footprint_vertices.size());  // each chamfer -> 2 vertices
}

TEST(ConfigOutline, RoundedStaysWithinSquare) {
    const auto square = framed(0.6, 0.7, BumperConfigs{}.thickness(0.075));
    const auto rounded = framed(0.6, 0.7, BumperConfigs{}.thickness(0.075)
                                              .round_corner(Corner::FrontLeft, 0.08));
    EXPECT_LE(rounded.robot_radius_m, square.robot_radius_m + 1e-9);
    EXPECT_GT(rounded.footprint_vertices.size(), 4u);
}

TEST(RobotFootprint, RejectsInvalidDimensions) {
    EXPECT_THROW(RobotFootprint::circle(0.0), std::invalid_argument);
    EXPECT_THROW(RobotFootprint::rectangle(0.0, 0.5), std::invalid_argument);
    EXPECT_THROW(BumperConfigs{}.chamfer_corners(-1.0), std::invalid_argument);
    EXPECT_THROW(BumperConfigs{}.round_corner(Corner::BackLeft, 0.0), std::invalid_argument);
    EXPECT_THROW(BumperConfigs{}.round_corners(std::nan("")), std::invalid_argument);
    EXPECT_THROW(BumperConfigs{}.chamfer_corners(std::nan("")), std::invalid_argument);
    EXPECT_THROW(BumperConfigs{}.round_corner(Corner::BackLeft, std::nan("")), std::invalid_argument);
    EXPECT_THROW(BumperConfigs{}.chamfer_corner(Corner::BackLeft, std::nan("")), std::invalid_argument);
}

TEST(ConfigOutline, TheOutlineSetsTheClearanceRadius) {
    // robot_radius_m is the resolved outline's circumradius.
    const auto cfg = framed(0.6, 0.6, BumperConfigs{}.thickness(0.09));
    EXPECT_NEAR(std::hypot(0.39, 0.39), cfg.robot_radius_m, 1e-9);  // (0.3+0.09) per side
}

// the outline both TempoAuto's route JSON and Replanner::build hand the core.
// a config that states no vertices resolves to the 32-gon circle of its
// clearance radius, so a leg's extension is applied to an outline rather than
// dropped; stated vertices pass through; a radius the core cannot use yields
// no outline and is the core's to refuse.
TEST(ResolvedFootprint, RadiusOnlyConfigResolvesToACircleOfTheClearanceRadius) {
    tempo::detail::RobotConfig config;
    config.robot_radius_m = 0.4;
    const auto vertices = tempo::detail::resolved_footprint_vertices(config);
    ASSERT_EQ(32u, vertices.size());
    for (const auto& p : vertices) EXPECT_NEAR(0.4, std::hypot(p.x_m, p.y_m), 1e-9);
    EXPECT_TRUE(tempo::detail::is_plain_circular_footprint(vertices, 0.4));

    tempo::detail::RobotConfig shaped;
    shaped.footprint_vertices = outline_of(RobotFootprint::rectangle(0.8, 0.6));
    const auto passed = tempo::detail::resolved_footprint_vertices(shaped);
    ASSERT_EQ(shaped.footprint_vertices.size(), passed.size());
    for (std::size_t i = 0; i < passed.size(); ++i) {
        EXPECT_DOUBLE_EQ(shaped.footprint_vertices[i][0], passed[i].x_m);
        EXPECT_DOUBLE_EQ(shaped.footprint_vertices[i][1], passed[i].y_m);
    }

    tempo::detail::RobotConfig unusable;
    unusable.robot_radius_m = 0.0;
    EXPECT_TRUE(tempo::detail::resolved_footprint_vertices(unusable).empty());
}

// hypot(0.4, 0.4) and atan2(4, 5) correctly rounded, the bits Java and Python
// hand the planner. glibc on x86-64 rounds the hypot to the next double up,
// Java's StrictMath the atan2.
TEST(CoreMath, FootprintRadiusAndBakedAimTakeTheCoresBits) {
    double radius = RobotFootprint::square(0.8).circumradius_m();
    uint64_t radius_bits;
    std::memcpy(&radius_bits, &radius, sizeof radius);
    EXPECT_EQ(radius_bits, 0x3fe21a1851ff630aULL);
    double heading = *tempo::detail::Aim::toward(Translation2d{5.0, 4.0}).baked_heading_rad({0.0, 0.0});
    uint64_t heading_bits;
    std::memcpy(&heading_bits, &heading, sizeof heading);
    EXPECT_EQ(heading_bits, 0x3fe5977a5103ea92ULL);
}
