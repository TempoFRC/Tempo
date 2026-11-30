package com.tempo;

import com.tempo.config.TestConfigs;
import com.tempo.internal.CorePose;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import com.tempo.internal.HeadingSpec;
import com.tempo.internal.Point2d;
import java.util.List;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;

class AimEvaluatorZoneTest {
    private static final double HEADING = 1.234;

    private static GamePack pack(String symmetry) {
        return GamePack.fromToml("""
            [meta]
            name = "Aim zone edges"
            year = 2026
            version = 1

            [field]
            lengthM = 20.0
            widthM = 20.0
            origin = "alwaysBlue"
            symmetry = "%s"

            [[regions]]
            id = "blueZone"
            shape = "rectangle"
            minM = [1.0, 1.0]
            maxM = [3.0, 3.0]
            alliance = "blue"
            """.formatted(symmetry));
    }

    private static CorePose pose(double x, String symmetry, boolean flipped) {
        return flipped
            ? new CorePose(20.0 - x, symmetry.equals("rotational") ? 18.0 : 2.0, 0.0)
            : new CorePose(x, 2.0, 0.0);
    }

    private static Point2d point(CorePose pose) {
        return new Point2d(pose.xM(), pose.yM());
    }

    private static AimEvaluator evaluator(
            GamePack pack, Condition condition, CorePose start, CorePose end, boolean flipped) {
        return new AimEvaluator(
            List.of(Aim.heading(Angles.rad(HEADING)).when(condition)),
            pack, point(start), point(end), flipped ? new Point2d(10.0, 10.0) : null, 0.0);
    }

    @ParameterizedTest
    @CsvSource({"rotational, false", "rotational, true", "mirror, false", "mirror, true"})
    void enteredWaitsForARealEntryAfterStartingInside(String symmetry, boolean flipped) {
        try (GamePack pack = pack(symmetry)) {
            CorePose inside = pose(2.0, symmetry, flipped);
            CorePose outside = pose(4.0, symmetry, flipped);
            AimEvaluator evaluator = evaluator(
                pack, Condition.entered("blueZone"), inside, outside, flipped);

            assertTrue(Double.isNaN(evaluator.overrideRad(inside, 0.0)));
            assertTrue(Double.isNaN(evaluator.overrideRad(outside, 0.02)));
            assertEquals(HEADING, evaluator.overrideRad(inside, 0.04), 1e-12);
        }
    }

    @ParameterizedTest
    @CsvSource({"rotational, false", "rotational, true", "mirror, false", "mirror, true"})
    void exitedDetectsAnExitBeforeTheFirstTick(String symmetry, boolean flipped) {
        try (GamePack pack = pack(symmetry)) {
            CorePose inside = pose(2.0, symmetry, flipped);
            CorePose outside = pose(4.0, symmetry, flipped);
            AimEvaluator evaluator = evaluator(
                pack, Condition.exited("blueZone"), inside, outside, flipped);

            assertEquals(HEADING, evaluator.overrideRad(outside, 0.02), 1e-12);
        }
    }

    @ParameterizedTest
    @CsvSource({"rotational, false", "rotational, true", "mirror, false", "mirror, true"})
    void exitedWaitsForEntryWhenStartingOutside(String symmetry, boolean flipped) {
        try (GamePack pack = pack(symmetry)) {
            CorePose inside = pose(2.0, symmetry, flipped);
            CorePose outside = pose(4.0, symmetry, flipped);
            AimEvaluator evaluator = evaluator(
                pack, Condition.exited("blueZone"), outside, inside, flipped);

            assertTrue(Double.isNaN(evaluator.overrideRad(outside, 0.0)));
            assertTrue(Double.isNaN(evaluator.overrideRad(inside, 0.02)));
            assertEquals(HEADING, evaluator.overrideRad(outside, 0.04), 1e-12);
        }
    }

    @ParameterizedTest
    @CsvSource({"rotational, false", "rotational, true", "mirror, false", "mirror, true"})
    void insideArmsImmediatelyWithoutAnEntry(String symmetry, boolean flipped) {
        try (GamePack pack = pack(symmetry)) {
            CorePose inside = pose(2.0, symmetry, flipped);
            CorePose outside = pose(4.0, symmetry, flipped);
            AimEvaluator evaluator = evaluator(
                pack, Condition.inside("blueZone"), inside, outside, flipped);

            assertEquals(HEADING, evaluator.overrideRad(inside, 0.0), 1e-12);
        }
    }

    /** inside(zone) is a state: the aim lets go outside the zone and steers again on return. */
    @ParameterizedTest
    @CsvSource({"rotational, false", "rotational, true", "mirror, false", "mirror, true"})
    void insideReleasesOutsideTheZoneAndArmsAgainOnReturn(String symmetry, boolean flipped) {
        try (GamePack pack = pack(symmetry)) {
            CorePose inside = pose(2.0, symmetry, flipped);
            CorePose outside = pose(4.0, symmetry, flipped);
            AimEvaluator evaluator = evaluator(
                pack, Condition.inside("blueZone"), inside, outside, flipped);

            assertEquals(HEADING, evaluator.overrideRad(inside, 0.0), 1e-12);
            assertTrue(Double.isNaN(evaluator.overrideRad(outside, 0.02)));
            assertEquals(HEADING, evaluator.overrideRad(inside, 0.04), 1e-12);
        }
    }

    @ParameterizedTest
    @CsvSource({"rotational, false", "rotational, true", "mirror, false", "mirror, true"})
    void replannerDoesNotTurnUntilTheEnteredEdge(String symmetry, boolean flipped) {
        try (GamePack pack = pack(symmetry)) {
            CorePose inside = pose(2.0, symmetry, flipped);
            CorePose outside = pose(4.0, symmetry, flipped);
            TempoConfig config = TestConfigs.exact(
                ReplanSettings.defaults().disabled(), TrajectoryConstraints.defaults(),
                FollowerGains.defaults(), RobotFootprint.circle(0.2));
            try (Replanner replanner = Replanner.build(
                    pack, config, Alliance.NEUTRAL, HeadingSpec.hold(0.0),
                    inside, point(outside), 0.0, 0, List.of(), List.of(), List.of(),
                    null, Control.standard(), CurveStyle.SMOOTH, List.of(),
                    List.of(Aim.heading(Angles.rad(HEADING)).when(Condition.entered("blueZone"))),
                    flipped ? new Point2d(10.0, 10.0) : null)) {
                assertEquals(0.0, replanner.tick(inside, 0.0).omegaRadPs(), 1e-12);
                assertEquals(0.0, replanner.tick(outside, 0.02).omegaRadPs(), 1e-12);
                assertTrue(replanner.tick(inside, 0.04).omegaRadPs() > 0.0);
            }
        }
    }
}
