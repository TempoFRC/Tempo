// rotation-feature unit tests for the C++ wrapper: the authoring surface
// (Composer rotation chain, rotation_target and aim_target), detail::HeadingSpec
// factories, detail::Aim resolve/bake/flip math, the units helpers, and the reactive evaluator
// (arm-in-fire-order, most-recently-armed wins, turn-rate slew, NaN sentinel).
//
// these mirror the Java/Python rotation tests and run without the native core
// (except the Composer test, which builds a TempoAuto from a loaded pack).

#include <gtest/gtest.h>

#include <bit>
#include <cmath>
#include <cstdint>
#include <numbers>
#include <optional>

#include "tempo/Composer.h"
#include "tempo/GamePack.h"
#include "tempo/AimEvaluator.h"
#include "tempo/Angles.h"
#include "tempo/Rates.h"
#include "tempo/detail/Aim.h"
#include "tempo/detail/HeadingSpec.h"
#include "tempo/Tempo.h"
#include "tempo/Types.h"
#include "internal/ComposerAccess.h"
#include "geometry.h"

namespace {

using namespace tempo;
using tempo::detail::Aim;

constexpr const char* kPack = R"toml(
[meta]
name = "Open"
year = 2026
schemaVersion = 1
tempoVersion = "^1.0"

[field]
lengthM = 20.0
widthM = 20.0
origin = "alwaysBlue"

[[field.zones]]
id = "midZone"
type = "rectangle"
minM = [2.0, 2.0]
maxM = [18.0, 18.0]

# off-center, so a mirrored evaluator lands somewhere a pack-frame query would
# not: its centerRotate image is [14,18] x [14,18].
[[field.zones]]
id = "cornerZone"
type = "rectangle"
minM = [2.0, 2.0]
maxM = [6.0, 6.0]

[mirroring.alliance]
strategy = "centerRotate"
fieldCenterM = [10.0, 10.0]

[mirroring.naming]
allianceSwaps = []
symmetrySwaps = []
)toml";

// units helpers

TEST(AngleAndRateUnits, Factories) {
    EXPECT_NEAR(angles::deg(180.0), std::numbers::pi, 1e-12);
    EXPECT_NEAR(angles::turn_fraction(0.25), std::numbers::pi / 2, 1e-12);
    EXPECT_DOUBLE_EQ(angles::rad(1.23), 1.23);
    EXPECT_NEAR(rates::deg_per_sec(90.0), std::numbers::pi / 2, 1e-12);
    EXPECT_NEAR(rates::rot_per_sec(1.0), 2.0 * std::numbers::pi, 1e-12);
}

// Math.toRadians and math.radians multiply by pi/180 rounded once. Multiplying
// by pi first and dividing by 180 lands an ulp away on 384 of the integer
// degrees in [-720, 720], 3 among them.
TEST(AngleAndRateUnits, DegreesConvertAsJavaAndPythonDo) {
    EXPECT_EQ(std::bit_cast<uint64_t>(angles::deg(3.0)), 0x3faacee9f37bebd6ULL);
    EXPECT_EQ(std::bit_cast<uint64_t>(angles::deg(19.0)), 0x3fd53923e0c21ab4ULL);
    EXPECT_EQ(std::bit_cast<uint64_t>(angles::deg(23.0)), 0x3fd9b0f58956c202ULL);
    EXPECT_EQ(std::bit_cast<uint64_t>(rates::deg_per_sec(19.0)), 0x3fd53923e0c21ab4ULL);
    EXPECT_EQ(std::bit_cast<uint64_t>(tempo::detail::RobotConfig{}.default_rotation_tolerance_rad),
              0x3faacee9f37bebd6ULL);
}

// detail::HeadingSpec

TEST(HeadingSpecTest, FactoriesAndTargetHeading) {
    auto held = detail::HeadingSpec::hold(0.5);
    EXPECT_FALSE(held.face_travel);
    EXPECT_TRUE(held.keyframes.empty());
    ASSERT_TRUE(held.target_heading_rad().has_value());
    EXPECT_DOUBLE_EQ(*held.target_heading_rad(), 0.5);

    auto baked = detail::HeadingSpec::to_angle(0.0, std::numbers::pi / 2);
    ASSERT_EQ(baked.keyframes.size(), 1u);
    EXPECT_DOUBLE_EQ(baked.keyframes[0].at_fraction, 1.0);
    ASSERT_TRUE(baked.target_heading_rad().has_value());
    EXPECT_DOUBLE_EQ(*baked.target_heading_rad(), std::numbers::pi / 2);

    // face_travel has no determinate end heading.
    auto ft = detail::HeadingSpec::face_travel_at(0.0);
    EXPECT_TRUE(ft.face_travel);
    EXPECT_FALSE(ft.target_heading_rad().has_value());
}

// Aim

TEST(AimTest, StaticnessAndResolution) {
    auto stat = Aim::heading(1.0);
    EXPECT_TRUE(stat.is_static());
    EXPECT_DOUBLE_EQ(stat.heading_rad(), 1.0);

    // toward a pose's translation resolves to the bearing.
    auto fp = Aim::toward(Pose2d{0.0, 1.0, 0.0});
    EXPECT_FALSE(fp.is_static());
    auto r = fp.resolve_heading_rad(Pose2d{0.0, 0.0, 0.0});
    ASSERT_TRUE(r.has_value());
    EXPECT_NEAR(*r, std::numbers::pi / 2, 1e-9);

    // an angle supplier returning nullopt -> empty resolution (baked fallback).
    auto sup = Aim::heading([]() -> std::optional<double> { return std::nullopt; });
    EXPECT_FALSE(sup.resolve_heading_rad(Pose2d{0, 0, 0}).has_value());

    // a raw supplier passes through a flip unchanged (user owns alliance).
    auto same = sup.flipped(Translation2d{8.0, 4.0});
    EXPECT_EQ(same.kind(), Aim::Kind::SuppliedHeading);

    // a Condition gate makes even a fixed angle reactive, not bakeable.
    EXPECT_FALSE(Aim::heading(1.0).when(Condition::passed("marker")).is_static());

    // toward(...) bakes from a known end position, the standalone Replanner case.
    auto baked = Aim::toward(Translation2d{3.0, 9.0}).baked_heading_rad(Translation2d{3.0, 4.0});
    ASSERT_TRUE(baked.has_value());
    EXPECT_NEAR(*baked, std::numbers::pi / 2, 1e-9);
    EXPECT_FALSE(sup.baked_heading_rad(Translation2d{0.0, 0.0}).has_value());
}

// reactive evaluator

TEST(ReactiveEvaluatorTest, AtFractionArmsAndStaticResolves) {
    std::vector<Aim> aims{Aim::heading(1.0).from(0.5)};
    tempo::detail::AimEvaluator eval(aims, nullptr, Translation2d{0.0, 0.0}, Translation2d{10.0, 0.0});

    // Before half the path's distance is covered, nothing is armed -> NaN sentinel.
    double before = eval.override_rad(Pose2d{2.0, 0.0, 0.0}, 0.0, [] { return 0.2; });
    EXPECT_TRUE(std::isnan(before));

    // past halfway the target arms and resolves to 1.0.
    double after = eval.override_rad(Pose2d{6.0, 0.0, 0.0}, 0.1, [] { return 0.6; });
    EXPECT_NEAR(after, 1.0, 1e-9);
}

TEST(ReactiveEvaluatorTest, MostRecentlyArmedWins) {
    std::vector<Aim> aims{Aim::heading(0.5).from(0.2), Aim::heading(1.5).from(0.6)};
    tempo::detail::AimEvaluator eval(aims, nullptr, Translation2d{0.0, 0.0}, Translation2d{10.0, 0.0});

    // only the first is armed at 30% of the path.
    EXPECT_NEAR(eval.override_rad(Pose2d{3.0, 0.0, 0.0}, 0.0, [] { return 0.3; }), 0.5, 1e-9);
    // both armed at 70%, the most-recently-armed (second) wins.
    EXPECT_NEAR(eval.override_rad(Pose2d{7.0, 0.0, 0.0}, 0.1, [] { return 0.7; }), 1.5, 1e-9);
}

TEST(ReactiveEvaluatorTest, WhenTriggerAndTurnRateSlew) {
    bool fire = false;
    std::vector<Aim> aims{
        Aim::heading(1.0).when(Condition::when([&] { return fire; })).turning_at(1.0)};
    tempo::detail::AimEvaluator eval(aims, nullptr, Translation2d{0.0, 0.0}, Translation2d{10.0, 0.0});

    // predicate false -> NaN.
    EXPECT_TRUE(std::isnan(eval.override_rad(Pose2d{1.0, 0.0, 0.0}, 0.0)));

    // Fire. First active tick snaps to the resolved value (1.0).
    fire = true;
    double first = eval.override_rad(Pose2d{1.0, 0.0, 0.0}, 1.0);
    EXPECT_NEAR(first, 1.0, 1e-9);
}

// a rate-capped aim that has reached its target keeps commanding the target's
// own bits: the slew wraps an in-range heading unchanged, as the core's wrap_pi
// and the Java and Python evaluators do. The atan2 round trip moves this
// heading by an ulp.
TEST(ReactiveEvaluatorTest, ASettledCappedAimCommandsItsTargetUnrounded) {
    const double heading = -2.193243390238891 + std::numbers::pi;
    ASSERT_NE(std::atan2(std::sin(heading), std::cos(heading)), heading)
        << "the premise: atan2 moves this heading";
    std::vector<Aim> aims{Aim::heading(heading).turning_at(1.0)};
    tempo::detail::AimEvaluator eval(aims, nullptr, Translation2d{0.0, 0.0}, Translation2d{10.0, 0.0});
    const Pose2d pose{1.0, 0.0, 0.0};
    EXPECT_EQ(eval.override_rad(pose, 0.0), heading) << "the first tick snaps";
    EXPECT_EQ(eval.override_rad(pose, 0.02), heading) << "the slewed tick";
    EXPECT_EQ(eval.override_rad(pose, 0.04), heading) << "the slewed tick";
}

// a capped slew that crosses π wraps with the core's arithmetic. From 3.1 rad
// toward -3.1 rad at 2.5 rad/s, one 20 ms tick moves 0.05 rad to 3.15 rad,
// which wraps to -3.1331853071795863; the atan2 round trip lands an ulp away.
TEST(ReactiveEvaluatorTest, ASlewAcrossPiWrapsAsTheCoreDoes) {
    const double sum = 3.1 + 2.5 * 0.02;
    const double wrapped = std::bit_cast<double>(std::uint64_t{0xc00910c3755526fd});
    ASSERT_NE(std::atan2(std::sin(sum), std::cos(sum)), wrapped)
        << "the premise: atan2 moves this heading";
    double target = 3.1;
    std::vector<Aim> aims{
        Aim::heading([&target] { return std::optional<double>(target); }).turning_at(2.5)};
    tempo::detail::AimEvaluator eval(aims, nullptr, Translation2d{0.0, 0.0}, Translation2d{10.0, 0.0});
    const Pose2d pose{1.0, 0.0, 0.0};
    EXPECT_EQ(eval.override_rad(pose, 0.0), 3.1) << "the first tick snaps";
    target = -3.1;
    EXPECT_EQ(eval.override_rad(pose, 0.02), wrapped);
}

// A red run drives mirrored coordinates while the pack still describes the
// authored (blue) field, so every field-event leaf mirrors its query back
// before asking the pack. Nothing else in the suite drives the evaluator with
// flip_center set.
TEST(ReactiveEvaluatorTest, MirroredRunReadsZonesInTheAuthoredFrame) {
    auto pack = GamePack::from_toml(kPack);
    const Translation2d center{10.0, 10.0};
    const Pose2d inside_authored{4.0, 4.0, 0.0};
    const Pose2d inside_mirrored{16.0, 16.0, 0.0};

    auto evaluator = [&](std::optional<Translation2d> flip) {
        std::vector<Aim> aims{Aim::heading(1.0).when(Condition::inside("cornerZone"))};
        return tempo::detail::AimEvaluator(aims, &pack, Translation2d{0.0, 0.0}, Translation2d{20.0, 20.0}, flip);
    };

    tempo::detail::AimEvaluator unmirrored = evaluator(std::nullopt);
    EXPECT_NEAR(unmirrored.override_rad(inside_authored, 0.0), 1.0, 1e-9);
    tempo::detail::AimEvaluator unmirrored_elsewhere = evaluator(std::nullopt);
    EXPECT_TRUE(std::isnan(unmirrored_elsewhere.override_rad(inside_mirrored, 0.0)));

    tempo::detail::AimEvaluator mirrored = evaluator(center);
    EXPECT_NEAR(mirrored.override_rad(inside_mirrored, 0.0), 1.0, 1e-9);
    tempo::detail::AimEvaluator mirrored_elsewhere = evaluator(center);
    EXPECT_TRUE(std::isnan(mirrored_elsewhere.override_rad(inside_authored, 0.0)));
}

TEST(ReactiveEvaluatorTest, MirroredEnteredArmsOnTheCrossingAndExitedOnTheWayOut) {
    auto pack = GamePack::from_toml(kPack);
    const Translation2d center{10.0, 10.0};
    // runtime frame: the leg runs through [14,18] x [14,18], the mirror of
    // cornerZone, entering at x = 14 and leaving at x = 18.
    std::vector<Aim> aims{Aim::heading(1.0).when(Condition::entered("cornerZone")),
                          Aim::heading(2.0).when(Condition::exited("cornerZone"))};
    tempo::detail::AimEvaluator eval(aims, &pack, Translation2d{12.0, 16.0}, Translation2d{20.0, 16.0}, center);

    EXPECT_TRUE(std::isnan(eval.override_rad(Pose2d{13.0, 16.0, 0.0}, 0.0)));
    EXPECT_NEAR(eval.override_rad(Pose2d{15.0, 16.0, 0.0}, 0.02), 1.0, 1e-9);
    // still armed while inside; exited has not fired yet.
    EXPECT_NEAR(eval.override_rad(Pose2d{17.0, 16.0, 0.0}, 0.04), 1.0, 1e-9);
    // out the far side: exited arms later, so it wins.
    EXPECT_NEAR(eval.override_rad(Pose2d{19.0, 16.0, 0.0}, 0.06), 2.0, 1e-9);
}

TEST(ReactiveEvaluatorTest, MirroredPassedFiresAtTheProjectedFraction) {
    auto pack = GamePack::from_toml(kPack);
    const Translation2d center{10.0, 10.0};
    // the runtime leg (18,16) -> (10,16) mirrors to (2,4) -> (10,4) in the pack
    // frame. cornerZone's centre sits at (4,4), a quarter of the way along it.
    std::vector<Aim> aims{Aim::heading(1.0).when(Condition::passed("cornerZone"))};
    tempo::detail::AimEvaluator eval(aims, &pack, Translation2d{18.0, 16.0}, Translation2d{10.0, 16.0}, center);

    EXPECT_TRUE(std::isnan(eval.override_rad(Pose2d{17.0, 16.0, 0.0}, 0.0)));
    EXPECT_NEAR(eval.override_rad(Pose2d{15.0, 16.0, 0.0}, 0.02), 1.0, 1e-9);
}

// passed(id) measures the robot's projection onto the segment, as a route's
// run(passed(...)) does, not its straight-line distance from the start.
// cornerZone's centre (4, 4) projects to 0.4 along (0, 4) -> (10, 4).
TEST(ReactiveEvaluatorTest, PassedArmsOnTheRobotsProjectionNotItsDistance) {
    auto pack = GamePack::from_toml(kPack);
    std::vector<Aim> aims{Aim::heading(1.0).when(Condition::passed("cornerZone"))};
    tempo::detail::AimEvaluator eval(aims, &pack, Translation2d{0.0, 4.0}, Translation2d{10.0, 4.0}, std::nullopt, 0.05);

    // 4.24 m from the start, 0.42 of the leg, but only 0.3 along it.
    EXPECT_TRUE(std::isnan(eval.override_rad(Pose2d{3.0, 7.0, 0.0}, 0.0)));
    EXPECT_NEAR(eval.override_rad(Pose2d{4.0, 7.0, 0.0}, 0.02), 1.0, 1e-9);
}

// A standalone replanner sees no arrival: an element past the end, or closer
// to it than the end tolerance, arms once the robot's projection comes within
// that tolerance of the end.
TEST(ReactiveEvaluatorTest, PassedPastOrNearTheEndArmsWithinTheEndTolerance) {
    auto pack = GamePack::from_toml(kPack);
    std::vector<Aim> aims{Aim::heading(1.0).when(Condition::passed("cornerZone"))};

    // cornerZone's centre projects to 1.33 along the 3 m (0, 4) -> (3, 4): it
    // arms 5 cm short of the end.
    tempo::detail::AimEvaluator past(aims, &pack, Translation2d{0.0, 4.0}, Translation2d{3.0, 4.0}, std::nullopt, 0.05);
    EXPECT_TRUE(std::isnan(past.override_rad(Pose2d{2.94, 4.0, 0.0}, 0.0)));
    EXPECT_NEAR(past.override_rad(Pose2d{2.96, 4.0, 0.0}, 0.02), 1.0, 1e-9);

    // 3 cm short of the end of (0, 4) -> (4.03, 4), inside the 5 cm tolerance:
    // it arms 5 cm short too, before the robot reaches it.
    tempo::detail::AimEvaluator near(aims, &pack, Translation2d{0.0, 4.0}, Translation2d{4.03, 4.0}, std::nullopt, 0.05);
    EXPECT_TRUE(std::isnan(near.override_rad(Pose2d{3.97, 4.0, 0.0}, 0.0)));
    EXPECT_NEAR(near.override_rad(Pose2d{3.99, 4.0, 0.0}, 0.02), 1.0, 1e-9);

    // with no end tolerance an element past the end arms on the target line.
    tempo::detail::AimEvaluator exact(aims, &pack, Translation2d{0.0, 4.0}, Translation2d{3.0, 4.0});
    EXPECT_TRUE(std::isnan(exact.override_rad(Pose2d{2.99, 4.0, 0.0}, 0.0)));
    EXPECT_NEAR(exact.override_rad(Pose2d{3.0, 4.0, 0.0}, 0.02), 1.0, 1e-9);
}

TEST(ReactiveEvaluatorTest, EmptyIsNaN) {
    tempo::detail::AimEvaluator eval({}, nullptr, Translation2d{0.0, 0.0}, Translation2d{1.0, 0.0});
    EXPECT_TRUE(eval.empty());
    EXPECT_TRUE(std::isnan(eval.override_rad(Pose2d{0.0, 0.0, 0.0}, 0.0)));
}

TEST(ReactiveEvaluatorTest, AWindowRetiresAtItsEndAndNeverArmsAgain) {
    // a window from 0.2 to 0.5 over a whole-leg aim armed at 0: inside the
    // window it wins, past it the whole-leg aim takes the heading back, and a
    // progress reading that falls back inside the window does not re-arm it.
    std::vector<Aim> aims{Aim::heading(0.25).from(0.0),
                          Aim::heading(1.5).from(0.2).until(0.5)};
    tempo::detail::AimEvaluator eval(aims, nullptr, Translation2d{0.0, 0.0}, Translation2d{10.0, 0.0});
    const Pose2d pose{0.0, 0.0, 0.0};
    const auto at = [&](double progress, double now) {
        return eval.override_rad(pose, now, [progress] { return progress; });
    };
    EXPECT_DOUBLE_EQ(at(0.1, 0.00), 0.25);
    EXPECT_DOUBLE_EQ(at(0.3, 0.02), 1.5);
    EXPECT_DOUBLE_EQ(at(0.5, 0.04), 0.25) << "the window ends at its until fraction";
    EXPECT_DOUBLE_EQ(at(0.3, 0.06), 0.25) << "a retired window never arms again";
}

TEST(ReactiveEvaluatorTest, ARetiredWindowAloneFallsBackToThePlannedHeading) {
    std::vector<Aim> aims{Aim::heading(1.5).from(0.2).until(0.6)};
    tempo::detail::AimEvaluator eval(aims, nullptr, Translation2d{0.0, 0.0}, Translation2d{10.0, 0.0});
    const Pose2d pose{0.0, 0.0, 0.0};
    EXPECT_TRUE(std::isnan(eval.override_rad(pose, 0.0, [] { return 0.1; })));
    EXPECT_DOUBLE_EQ(eval.override_rad(pose, 0.02, [] { return 0.4; }), 1.5);
    EXPECT_TRUE(std::isnan(eval.override_rad(pose, 0.04, [] { return 0.7; })));
}

TEST(ReactiveEvaluatorTest, AWindowSkippedInOneTickArmsAndRetiresTogether) {
    std::vector<Aim> aims{Aim::heading(1.5).from(0.2).until(0.4)};
    tempo::detail::AimEvaluator eval(aims, nullptr, Translation2d{0.0, 0.0}, Translation2d{10.0, 0.0});
    const Pose2d pose{0.0, 0.0, 0.0};
    EXPECT_TRUE(std::isnan(eval.override_rad(pose, 0.0, [] { return 0.9; })));
    EXPECT_TRUE(std::isnan(eval.override_rad(pose, 0.02, [] { return 0.3; })));
}

// a state condition steers only while it holds: when(...) releases the aim
// when its predicate goes false, and arms it again, as the most recent aim,
// when it holds again. Mirrors the core's AimState release_when.
TEST(ReactiveEvaluatorTest, AStateConditionReleasesAndArmsAgain) {
    bool holds = false;
    std::vector<Aim> aims{Aim::heading(0.25).from(0.0),
                          Aim::heading(1.5).when(Condition::when([&] { return holds; }))};
    tempo::detail::AimEvaluator eval(aims, nullptr, Translation2d{0.0, 0.0}, Translation2d{10.0, 0.0});
    const Pose2d pose{1.0, 0.0, 0.0};
    EXPECT_DOUBLE_EQ(eval.override_rad(pose, 0.00), 0.25);
    holds = true;
    EXPECT_DOUBLE_EQ(eval.override_rad(pose, 0.02), 1.5);
    holds = false;
    EXPECT_DOUBLE_EQ(eval.override_rad(pose, 0.04), 0.25) << "released when it stops holding";
    holds = true;
    EXPECT_DOUBLE_EQ(eval.override_rad(pose, 0.06), 1.5) << "armed again as the most recent";
}

TEST(ReactiveEvaluatorTest, AnInsideAimReleasesOnLeavingTheZone) {
    auto pack = GamePack::from_toml(kPack);
    std::vector<Aim> aims{Aim::heading(1.0).when(Condition::inside("cornerZone"))};
    tempo::detail::AimEvaluator eval(aims, &pack, Translation2d{0.0, 0.0}, Translation2d{20.0, 20.0});
    EXPECT_DOUBLE_EQ(eval.override_rad(Pose2d{4.0, 4.0, 0.0}, 0.0), 1.0);
    EXPECT_TRUE(std::isnan(eval.override_rad(Pose2d{10.0, 10.0, 0.0}, 0.02)))
        << "outside the zone with no planned heading, the plan steers at once";
    EXPECT_DOUBLE_EQ(eval.override_rad(Pose2d{4.0, 4.0, 0.0}, 0.04), 1.0);
}

TEST(ReactiveEvaluatorTest, AnEdgeConditionHoldsToTheEndOfTheLeg) {
    auto pack = GamePack::from_toml(kPack);
    std::vector<Aim> aims{Aim::heading(1.0).when(Condition::entered("cornerZone"))};
    tempo::detail::AimEvaluator eval(aims, &pack, Translation2d{0.0, 0.0}, Translation2d{20.0, 20.0});
    EXPECT_TRUE(std::isnan(eval.override_rad(Pose2d{1.0, 1.0, 0.0}, 0.0)));
    EXPECT_DOUBLE_EQ(eval.override_rad(Pose2d{4.0, 4.0, 0.0}, 0.02), 1.0);
    EXPECT_DOUBLE_EQ(eval.override_rad(Pose2d{10.0, 10.0, 0.0}, 0.04), 1.0);
}

// a handoff slews at the incoming aim's cap, else the outgoing aim's cap,
// else the robot's limit. The cases mirror the core's aim.rs tests.
TEST(ReactiveEvaluatorTest, AHandoffSlewsAtTheIncomingThenOutgoingCapThenTheRobotLimit) {
    const Pose2d pose{1.0, 0.0, 0.0};
    const auto run = [&](std::vector<Aim> aims, double max_rate) {
        return tempo::detail::AimEvaluator(std::move(aims), nullptr, Translation2d{0.0, 0.0}, Translation2d{10.0, 0.0},
                            std::nullopt, 0.0, max_rate);
    };
    const auto at = [](double progress) { return [progress] { return progress; }; };

    // incoming capped at 1 rad/s: from 0 toward 1.
    tempo::detail::AimEvaluator incoming = run({Aim::heading(0.0).from(0.0),
                                 Aim::heading(1.0).from(0.5).turning_at(1.0)}, 4.0);
    EXPECT_DOUBLE_EQ(incoming.override_rad(pose, 0.0, at(0.1)), 0.0);
    EXPECT_NEAR(incoming.override_rad(pose, 0.1, at(0.6)), 0.1, 1e-12);
    EXPECT_NEAR(incoming.override_rad(pose, 0.6, at(0.7)), 0.6, 1e-12);

    // uncapped incoming after a capped outgoing: the outgoing cap.
    tempo::detail::AimEvaluator outgoing = run({Aim::heading(0.0).from(0.0).turning_at(0.5),
                                 Aim::heading(1.0).from(0.5)}, 4.0);
    EXPECT_DOUBLE_EQ(outgoing.override_rad(pose, 0.0, at(0.1)), 0.0);
    EXPECT_DOUBLE_EQ(outgoing.override_rad(pose, 0.0, at(0.6)), 0.0);
    EXPECT_NEAR(outgoing.override_rad(pose, 1.0, at(0.7)), 0.5, 1e-12);
    EXPECT_DOUBLE_EQ(outgoing.override_rad(pose, 2.0, at(0.8)), 1.0);

    // neither capped: the robot's limit.
    tempo::detail::AimEvaluator robot = run({Aim::heading(0.0).from(0.0), Aim::heading(1.0).from(0.5)}, 2.0);
    EXPECT_DOUBLE_EQ(robot.override_rad(pose, 0.0, at(0.1)), 0.0);
    EXPECT_DOUBLE_EQ(robot.override_rad(pose, 0.0, at(0.6)), 0.0);
    EXPECT_NEAR(robot.override_rad(pose, 0.25, at(0.7)), 0.5, 1e-12);
}

// when the last aim stops steering, the heading slews back to the planned
// heading at the outgoing cap, and the plan takes over once it is reached.
TEST(ReactiveEvaluatorTest, ARetiringAimSlewsBackToThePlannedHeading) {
    std::vector<Aim> aims{Aim::heading(1.0).from(0.0).until(0.5).turning_at(0.5)};
    tempo::detail::AimEvaluator eval(aims, nullptr, Translation2d{0.0, 0.0}, Translation2d{10.0, 0.0}, std::nullopt, 0.0,
                      4.0);
    const Pose2d pose{1.0, 0.0, 0.0};
    double planned_rad = 1.0;
    const auto planned = [&] { return planned_rad; };
    EXPECT_DOUBLE_EQ(eval.override_rad(pose, 0.0, [] { return 0.1; }, planned), 1.0);
    planned_rad = 0.0;
    EXPECT_DOUBLE_EQ(eval.override_rad(pose, 0.0, [] { return 0.6; }, planned), 1.0);
    EXPECT_NEAR(eval.override_rad(pose, 1.0, [] { return 0.7; }, planned), 0.5, 1e-12);
    EXPECT_TRUE(std::isnan(eval.override_rad(pose, 2.0, [] { return 0.8; }, planned)));
}

// H1: an aim that starts while the plan steers slews in from the planned
// heading at its cap, else the robot's limit, and takes its heading at once
// with neither. Same numbers as the core's
// an_aim_that_starts_while_the_plan_steers_slews_from_the_planned_heading.
TEST(ReactiveEvaluatorTest, AnAimThatStartsWhileThePlanSteersSlewsFromThePlannedHeading) {
    const Pose2d pose{1.0, 0.0, 0.0};
    const auto planned = [] { return 0.0; };
    const auto none = [] { return 0.0; };
    const auto make = [](std::vector<Aim> aims, double max_rate) {
        return tempo::detail::AimEvaluator(std::move(aims), nullptr, Translation2d{0.0, 0.0}, Translation2d{10.0, 0.0},
                            std::nullopt, 0.0, max_rate);
    };

    // capped: from the planned 0 toward 1 at 0.5 rad/s.
    tempo::detail::AimEvaluator capped = make({Aim::heading(1.0).from(0.0).turning_at(0.5)}, 4.0);
    EXPECT_DOUBLE_EQ(capped.override_rad(pose, 0.0, none, planned), 0.0);
    const double after = capped.override_rad(pose, 1.0, none, planned);
    EXPECT_NEAR(after, 0.5, 1e-12);
    EXPECT_LE(std::abs(after - 0.0), 0.5 * 1.0 + 1e-12) << "entry change within cap * dt";

    // uncapped: the robot's limit, then the target exactly once reached.
    double target = 1.0;
    tempo::detail::AimEvaluator uncapped =
        make({Aim::heading([&target] { return std::optional<double>(target); }).from(0.0)},
             2.0);
    EXPECT_DOUBLE_EQ(uncapped.override_rad(pose, 0.0, none, planned), 0.0);
    const double quarter = uncapped.override_rad(pose, 0.25, none, planned);
    EXPECT_NEAR(quarter, 0.5, 1e-12);
    EXPECT_LE(std::abs(quarter), 2.0 * 0.25 + 1e-12) << "entry change within limit * dt";
    EXPECT_DOUBLE_EQ(uncapped.override_rad(pose, 1.0, none, planned), 1.0);
    target = 2.5;
    EXPECT_DOUBLE_EQ(uncapped.override_rad(pose, 1.02, none, planned), 2.5);

    // no limit at all: the heading is taken at once.
    tempo::detail::AimEvaluator unlimited = make({Aim::heading(1.0).from(0.0)}, 0.0);
    EXPECT_DOUBLE_EQ(unlimited.override_rad(pose, 0.0, none, planned), 1.0);
}

// H1: a state-condition aim that arms again slews in from the planned heading.
// Same numbers as the core's an_aim_that_arms_again_slews_from_the_planned_heading.
TEST(ReactiveEvaluatorTest, AnAimThatArmsAgainSlewsFromThePlannedHeading) {
    bool holds = true;
    std::vector<Aim> aims{Aim::heading(1.0).when(Condition::when([&] { return holds; }))};
    tempo::detail::AimEvaluator eval(aims, nullptr, Translation2d{0.0, 0.0}, Translation2d{10.0, 0.0}, std::nullopt, 0.0,
                      2.0);
    const Pose2d pose{1.0, 0.0, 0.0};
    double planned_rad = 1.0;
    const auto planned = [&] { return planned_rad; };
    const auto none = [] { return 0.0; };
    EXPECT_DOUBLE_EQ(eval.override_rad(pose, 0.0, none, planned), 1.0);
    holds = false;
    planned_rad = 0.0;
    EXPECT_TRUE(std::isnan(eval.override_rad(pose, 1.0, none, planned)));
    holds = true;
    // one quarter second since the plan took over: 0.5 rad at 2 rad/s.
    const double again = eval.override_rad(pose, 1.25, none, planned);
    EXPECT_NEAR(again, 0.5, 1e-12);
    EXPECT_LE(std::abs(again), 2.0 * 0.25 + 1e-12);
}

// H1: an armed live aim with no value slews back to the planned heading at its
// cap and stays armed; its value's return slews in from the planned heading.
// Same numbers as the core's
// a_live_aim_without_a_value_slews_back_to_the_plan_and_returns_from_it.
TEST(ReactiveEvaluatorTest, ALiveAimWithoutAValueSlewsBackToThePlanAndReturnsFromIt) {
    std::optional<double> value = 1.0;
    std::vector<Aim> aims{
        Aim::heading([&value] { return value; }).from(0.0).turning_at(0.5)};
    tempo::detail::AimEvaluator eval(aims, nullptr, Translation2d{0.0, 0.0}, Translation2d{10.0, 0.0}, std::nullopt, 0.0,
                      4.0);
    const Pose2d pose{1.0, 0.0, 0.0};
    double planned_rad = 1.0;
    const auto planned = [&] { return planned_rad; };
    const auto none = [] { return 0.0; };
    EXPECT_DOUBLE_EQ(eval.override_rad(pose, 0.0, none, planned), 1.0);
    planned_rad = 0.0;
    value.reset();
    EXPECT_NEAR(eval.override_rad(pose, 1.0, none, planned), 0.5, 1e-12);
    EXPECT_TRUE(std::isnan(eval.override_rad(pose, 2.0, none, planned)));
    value = 1.0;
    EXPECT_NEAR(eval.override_rad(pose, 3.0, none, planned), 0.5, 1e-12)
        << "the value returns: from the planned heading at the cap again";
    EXPECT_DOUBLE_EQ(eval.override_rad(pose, 4.0, none, planned), 1.0);
}

// Composer authoring

TEST(ComposerRotationTest, ChainAndBakedKeyframes) {
    Tempo::configure(detail::RobotConfig{});
    Tempo::use_game_pack_for_testing(GamePack::from_toml(kPack));

    auto auto_ = Composer::start_at(Pose2d{1.0, 1.0, 0.0})
                     .origin_alliance(Alliance::Blue)
                     .to(3.0, 1.0, angles::deg(180))
                        .rotation_target(0.5, angles::deg(90))
                     .to(5.0, 1.0)            // holds the chained heading
                     | tempo::detail::new_runtime;

    const auto& segs = auto_->segments_view();
    ASSERT_EQ(segs.size(), 2u);

    // segment 0: starts at 0, an intermediate kf at 0.5 (90°), an end kf (180°).
    EXPECT_DOUBLE_EQ(segs[0].rotation.start_heading_rad, 0.0);
    ASSERT_EQ(segs[0].rotation.keyframes.size(), 2u);
    EXPECT_DOUBLE_EQ(segs[0].rotation.keyframes[0].at_fraction, 0.5);
    EXPECT_NEAR(segs[0].rotation.keyframes[0].angle_rad, std::numbers::pi / 2, 1e-9);
    EXPECT_NEAR(segs[0].rotation.keyframes[1].angle_rad, std::numbers::pi, 1e-9);

    // the chain advances: segment 1 starts at segment 0's end heading (180°).
    EXPECT_NEAR(segs[1].rotation.start_heading_rad, std::numbers::pi, 1e-9);
    EXPECT_TRUE(segs[1].rotation.keyframes.empty());

    Tempo::reset_for_testing();
}

TEST(ComposerRotationTest, ReactiveTargetRecorded) {
    Tempo::configure(detail::RobotConfig{});
    Tempo::use_game_pack_for_testing(GamePack::from_toml(kPack));

    auto auto_ = Composer::start_at(Pose2d{1.0, 1.0, 0.0})
                     .to(3.0, 1.0)
                        .aim_target(0.3, Translation2d{8.0, 4.0})
                     | tempo::detail::new_runtime;

    const auto& segs = auto_->segments_view();
    ASSERT_EQ(segs.size(), 1u);
    // aim_target(...) is reactive: recorded as a reactive target, not a baked keyframe.
    EXPECT_TRUE(segs[0].rotation.keyframes.empty());
    ASSERT_EQ(segs[0].aims.size(), 1u);
    ASSERT_TRUE(segs[0].aims[0].at_fraction().has_value());
    EXPECT_DOUBLE_EQ(*segs[0].aims[0].at_fraction(), 0.3);

    Tempo::reset_for_testing();
}

// the whole-leg aim_target arms at fraction 0.0 (sticky for the whole
// segment), matching Java/Python.
TEST(ComposerRotationTest, ReactiveEndTargetArmsAtZero) {
    Tempo::configure(detail::RobotConfig{});
    Tempo::use_game_pack_for_testing(GamePack::from_toml(kPack));

    auto auto_ = Composer::start_at(Pose2d{1.0, 5.0, 0.0})
                     .to(5.0, 5.0).aim_target(Translation2d{5.0, 5.0})
                     | tempo::detail::new_runtime;

    const auto& segs = auto_->segments_view();
    ASSERT_EQ(segs.size(), 1u);
    EXPECT_TRUE(segs[0].rotation.keyframes.empty());
    ASSERT_EQ(segs[0].aims.size(), 1u);
    ASSERT_TRUE(segs[0].aims[0].at_fraction().has_value());
    EXPECT_DOUBLE_EQ(*segs[0].aims[0].at_fraction(), 0.0);

    Tempo::reset_for_testing();
}

// a leg steered by a reactive aim alone has no static end heading: its
// profile only holds the chain start, which the robot turns away from. With a
// baked keyframe the last keyframe stays the goal, as freeze reads it.
TEST(ComposerRotationTest, ReactiveAimLegArrivesWithoutAStaticHeading) {
    Tempo::configure(detail::RobotConfig{});
    Tempo::use_game_pack_for_testing(GamePack::from_toml(kPack));
    const double tol_m = Tempo::config().default_translation_tolerance_m;
    const double tol_rad = Tempo::config().default_rotation_tolerance_rad;
    const Pose2d aimed{10.0, 7.0, std::numbers::pi / 2};  // on target, facing (10, 12)
    const auto driving = [](std::unique_ptr<TempoAuto> route) {
        for (int i = 0; i < 20 && route->phase() != TempoAuto::Phase::Driving; ++i) {
            GA::tick(*route, Pose2d{2.0, 5.0, 0.0}, i * 0.02);
        }
        EXPECT_EQ(route->phase(), TempoAuto::Phase::Driving);
        return route;
    };

    const Translation2d target{10.0, 12.0};
    for (const std::optional<double>& from : {std::optional<double>{}, std::optional<double>{0.3}}) {
        Composer leg = Composer::start_at(Pose2d{2.0, 5.0, 0.0})
                           .origin_alliance(Alliance::Neutral)
                           .to(10.0, 7.0);
        if (from) {
            leg.aim_target(*from, target);
        } else {
            leg.aim_target(target);
        }
        auto reactive = driving(std::move(leg) | tempo::detail::new_runtime);
        EXPECT_FALSE(reactive->current_target_heading_rad().has_value());
        EXPECT_TRUE(reactive->arrived_by_tolerance(aimed, tol_m, tol_rad));
    }

    auto keyed = driving(Composer::start_at(Pose2d{2.0, 5.0, 0.0})
                             .origin_alliance(Alliance::Neutral)
                             .to(10.0, 7.0, angles::deg(180))
                                .aim_target(0.3, target)
                         | tempo::detail::new_runtime);
    ASSERT_TRUE(keyed->current_target_heading_rad().has_value());
    EXPECT_NEAR(*keyed->current_target_heading_rad(), std::numbers::pi, 1e-9);
    EXPECT_FALSE(keyed->arrived_by_tolerance(aimed, tol_m, tol_rad));

    Tempo::reset_for_testing();
}

TEST(ComposerRotationTest, HoldLegAfterAReactiveAimArrivesOnTheHeadingTheAimLeft) {
    // a leg with no rotation holds the heading it starts at. After a reactive
    // aim that is the heading the aim left the robot at, which only the core
    // knows, so arrival asks it rather than holding the route's pre-aim heading.
    Tempo::configure(detail::RobotConfig{});
    Tempo::use_game_pack_for_testing(GamePack::from_toml(kPack));
    auto route = Composer::start_at(Pose2d{2.0, 5.0, 0.0})
                     .origin_alliance(Alliance::Neutral)
                     .to(10.0, 7.0).aim_target(Translation2d{10.0, 12.0})
                     .arrival(Arrival::Stop())
                     .to(14.0, 7.0)
                 | tempo::detail::new_runtime;
    const double tol_m = Tempo::config().default_translation_tolerance_m;
    const double tol_rad = Tempo::config().default_rotation_tolerance_rad;
    Pose2d pose{2.0, 5.0, 0.0};
    double now = 0.0;
    for (int i = 0; i < 1000 && route->current_segment() < 1; ++i, now += 0.02) {
        const auto cmd = GA::tick(*route, pose, now);
        if (route->phase() == TempoAuto::Phase::Driving
                && route->arrived_by_tolerance(pose, tol_m, tol_rad)) {
            route->notify_segment_arrived_by_tolerance(now);
        }
        const double c = std::cos(pose.heading_rad), s = std::sin(pose.heading_rad);
        pose = Pose2d{pose.x_m + (cmd.vx_mps * c - cmd.vy_mps * s) * 0.02,
                      pose.y_m + (cmd.vx_mps * s + cmd.vy_mps * c) * 0.02,
                      pose.heading_rad + cmd.omega_rad_ps * 0.02};
    }
    ASSERT_EQ(route->current_segment(), 1);
    EXPECT_GT(std::abs(pose.heading_rad), 0.3) << "the aim turned the robot";
    const auto held = route->current_target_heading_rad();
    ASSERT_TRUE(held.has_value());
    EXPECT_NEAR(std::remainder(*held - pose.heading_rad, 2.0 * std::numbers::pi), 0.0, 0.05);
    Tempo::reset_for_testing();
}

}  // namespace
