package com.tempo;

import com.tempo.internal.CorePose;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.tempo.internal.Point2d;
import edu.wpi.first.math.geometry.Rotation2d;
import java.util.List;
import org.junit.jupiter.api.Test;

/**
 * an aim that takes over from the plan slews in from the planned heading, and a live aim
 * with no value slews back to it. The numbers are those of the core's tests of the same
 * names in rust/core/src/aim.rs, which the C++ and Python evaluators also mirror.
 */
class AimEvaluatorEntryTest {

    private static final CorePose POSE = new CorePose(0.0, 0.0, 0.0);

    private static AimEvaluator evaluator(Aim aim, double maxRateRadS) {
        return new AimEvaluator(List.of(aim), null, new Point2d(0.0, 0.0),
            new Point2d(10.0, 0.0), null, 0.0, maxRateRadS);
    }

    @Test
    void anAimThatStartsWhileThePlanSteersSlewsFromThePlannedHeading() {
        // capped: from the planned 0 toward 1 at 0.5 rad/s.
        AimEvaluator capped = evaluator(
            Aim.heading(() -> new Rotation2d(1.0)).from(0.0).withTurnRate(0.5), 4.0);
        capped.plannedFrom(nowS -> 0.0);
        assertEquals(0.0, capped.overrideRad(POSE, 0.0), 1e-12);
        double atOne = capped.overrideRad(POSE, 1.0);
        assertEquals(0.5, atOne, 1e-12);
        assertTrue(atOne <= 0.5 * 1.0 + 1e-12, "the entry turns no faster than the cap");

        // uncapped: the robot's limit, then the target exactly once reached.
        double[] value = {1.0};
        AimEvaluator uncapped = evaluator(
            Aim.heading(() -> new Rotation2d(value[0])).from(0.0), 2.0);
        uncapped.plannedFrom(nowS -> 0.0);
        assertEquals(0.0, uncapped.overrideRad(POSE, 0.0), 1e-12);
        double atQuarter = uncapped.overrideRad(POSE, 0.25);
        assertEquals(0.5, atQuarter, 1e-12);
        assertTrue(atQuarter <= 2.0 * 0.25 + 1e-12, "the entry turns no faster than the limit");
        assertEquals(1.0, uncapped.overrideRad(POSE, 1.0), 1e-12);
        value[0] = 2.5;
        assertEquals(2.5, uncapped.overrideRad(POSE, 1.02), 1e-12);

        // no limit at all: the heading is taken at once.
        AimEvaluator unlimited = evaluator(
            Aim.heading(() -> new Rotation2d(1.0)).from(0.0), Double.POSITIVE_INFINITY);
        unlimited.plannedFrom(nowS -> 0.0);
        assertEquals(1.0, unlimited.overrideRad(POSE, 0.0), 1e-12);
    }

    @Test
    void anAimThatArmsAgainSlewsFromThePlannedHeading() {
        boolean[] holds = {true};
        AimEvaluator evaluator = evaluator(
            Aim.heading(() -> new Rotation2d(1.0)).when(Condition.when(() -> holds[0])), 2.0);
        // the plan faces the aim when it starts, then turns to 0.
        evaluator.plannedFrom(nowS -> nowS < 0.5 ? 1.0 : 0.0);
        assertEquals(1.0, evaluator.overrideRad(POSE, 0.0), 1e-12);
        holds[0] = false;
        assertTrue(Double.isNaN(evaluator.overrideRad(POSE, 1.0)), "released: the plan steers");
        holds[0] = true;
        // one quarter second since the plan took over: 0.5 rad at 2 rad/s.
        assertEquals(0.5, evaluator.overrideRad(POSE, 1.25), 1e-12);
    }

    @Test
    void aLiveAimWithoutAValueSlewsBackToThePlanAndReturnsFromIt() {
        Rotation2d[] value = {new Rotation2d(1.0)};
        double[] planned = {1.0};
        AimEvaluator evaluator = evaluator(
            Aim.heading(() -> value[0]).from(0.0).withTurnRate(0.5), 4.0);
        evaluator.plannedFrom(nowS -> planned[0]);
        assertEquals(1.0, evaluator.overrideRad(POSE, 0.0), 1e-12);
        planned[0] = 0.0;
        value[0] = null;
        assertEquals(0.5, evaluator.overrideRad(POSE, 1.0), 1e-12, "back toward the plan at the cap");
        assertTrue(Double.isNaN(evaluator.overrideRad(POSE, 2.0)), "reached: the plan steers");
        // the value returns: from the planned heading at the cap again.
        value[0] = new Rotation2d(1.0);
        assertEquals(0.5, evaluator.overrideRad(POSE, 3.0), 1e-12);
        assertEquals(1.0, evaluator.overrideRad(POSE, 4.0), 1e-12);
    }
}
