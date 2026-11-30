package com.tempo;

import com.tempo.internal.CorePose;

import static edu.wpi.first.units.Units.RadiansPerSecond;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotEquals;

import com.tempo.internal.Point2d;
import edu.wpi.first.math.geometry.Rotation2d;
import java.util.List;
import org.junit.jupiter.api.Test;

/**
 * the reactive aim slew wraps with the core's wrap_pi arithmetic, as the C++ and Python
 * evaluators do. Each case uses a heading the atan2 round trip moves.
 */
class AimEvaluatorWrapTest {
    /**
     * a rate-capped aim that has reached its target keeps commanding the target's own bits:
     * the slew wraps an in-range heading unchanged. The target is the bearing from (1, 0) to
     * (4, 4), which no Rotation2d rounds on its way in.
     */
    @Test
    void aSettledCappedAimCommandsItsTargetUnrounded() {
        double heading = Math.atan2(4.0, 3.0);
        assertNotEquals(heading, Math.atan2(Math.sin(heading), Math.cos(heading)),
            "the premise: atan2 moves this heading");
        AimEvaluator evaluator = new AimEvaluator(
            List.of(Aim.toward(new Point2d(4.0, 4.0)).turningAt(RadiansPerSecond.of(1.0))),
            null, new Point2d(0.0, 0.0), new Point2d(10.0, 0.0), null, 0.0);
        CorePose pose = new CorePose(1.0, 0.0, 0.0);
        assertEquals(heading, evaluator.overrideRad(pose, 0.0), "the first tick snaps");
        assertEquals(heading, evaluator.overrideRad(pose, 0.02), "the slewed tick");
        assertEquals(heading, evaluator.overrideRad(pose, 0.04), "the slewed tick");
    }

    /**
     * a capped slew that crosses π wraps with the core's arithmetic. From 3.1 rad toward
     * -3.1 rad at 2.5 rad/s, one 20 ms tick moves 0.05 rad to 3.15 rad, which wraps to
     * -3.1331853071795863; the atan2 round trip lands an ulp away.
     */
    @Test
    void aSlewAcrossPiWrapsAsTheCoreDoes() {
        double sum = 3.1 + 2.5 * 0.02;
        double wrapped = Double.longBitsToDouble(0xc00910c3755526fdL);
        assertNotEquals(wrapped, Math.atan2(Math.sin(sum), Math.cos(sum)),
            "the premise: atan2 moves this heading");
        double[] target = {3.1};
        AimEvaluator evaluator = new AimEvaluator(
            List.of(Aim.heading(() -> new Rotation2d(target[0]))
                .turningAt(RadiansPerSecond.of(2.5))),
            null, new Point2d(0.0, 0.0), new Point2d(10.0, 0.0), null, 0.0);
        CorePose pose = new CorePose(1.0, 0.0, 0.0);
        assertEquals(3.1, evaluator.overrideRad(pose, 0.0), "the first tick snaps");
        target[0] = -3.1;
        assertEquals(wrapped, evaluator.overrideRad(pose, 0.02));
    }
}
