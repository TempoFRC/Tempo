package com.tempo;

import com.tempo.internal.CorePose;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.tempo.internal.Point2d;
import java.util.List;
import org.junit.jupiter.api.Test;

/**
 * the standalone replanner's {@link AimEvaluator} measures {@code passed(id)} as a route's
 * {@code run(passed(...))} does: the robot's projection onto the segment against the
 * element's. It sees no arrival, so an element at or past the end, or closer to it than the
 * end tolerance, arms once the robot's projection comes within that tolerance of the end.
 * Mirrors the C++ and Python passed cases; cornerZone's center is (4, 4).
 */
class AimEvaluatorPassedTest {
    private static final double HEADING = 1.0;

    private static GamePack pack() {
        return GamePack.fromToml("""
            [meta]
            name = "Aim passed"
            year = 2026
            version = 1

            [field]
            lengthM = 20.0
            widthM = 20.0
            origin = "alwaysBlue"
            symmetry = "rotational"

            [[regions]]
            id = "cornerZone"
            shape = "rectangle"
            minM = [2.0, 2.0]
            maxM = [6.0, 6.0]
            """);
    }

    private static AimEvaluator evaluator(GamePack pack, double endX, double toleranceM) {
        return new AimEvaluator(
            List.of(Aim.heading(Angles.rad(HEADING)).when(Condition.passed("cornerZone"))),
            pack, new Point2d(0.0, 4.0), new Point2d(endX, 4.0), null, toleranceM);
    }

    private static boolean armed(AimEvaluator evaluator, double x, double y, double t) {
        double heading = evaluator.overrideRad(new CorePose(x, y, 0.0), t);
        if (Double.isNaN(heading)) {
            return false;
        }
        assertEquals(HEADING, heading, 1e-12);
        return true;
    }

    @Test
    void passedArmsOnTheRobotsProjectionNotItsDistance() {
        try (GamePack pack = pack()) {
            // cornerZone projects to 0.4 along (0, 4) -> (10, 4). At (3, 7) the robot is
            // 4.24 m from the start, 0.42 of the leg, but only 0.3 along it.
            AimEvaluator evaluator = evaluator(pack, 10.0, 0.05);
            assertTrue(!armed(evaluator, 3.0, 7.0, 0.0));
            assertTrue(armed(evaluator, 4.0, 7.0, 0.02));
        }
    }

    @Test
    void passedPastOrNearTheEndArmsWithinTheEndTolerance() {
        try (GamePack pack = pack()) {
            // 1.33 along the 3 m (0, 4) -> (3, 4): arms 5 cm short of the end.
            AimEvaluator past = evaluator(pack, 3.0, 0.05);
            assertTrue(!armed(past, 2.94, 4.0, 0.0));
            assertTrue(armed(past, 2.96, 4.0, 0.02));
            // 3 cm short of the end of (0, 4) -> (4.03, 4), inside the 5 cm tolerance:
            // arms 5 cm short too, before the robot reaches it.
            AimEvaluator near = evaluator(pack, 4.03, 0.05);
            assertTrue(!armed(near, 3.97, 4.0, 0.0));
            assertTrue(armed(near, 3.99, 4.0, 0.02));
            // with no end tolerance an element past the end arms on the target line.
            AimEvaluator exact = evaluator(pack, 3.0, 0.0);
            assertTrue(!armed(exact, 2.99, 4.0, 0.0));
            assertTrue(armed(exact, 3.0, 4.0, 0.02));
        }
    }
}
