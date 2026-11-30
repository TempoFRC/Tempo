package com.tempo;

import com.tempo.internal.CorePose;

import static org.junit.jupiter.api.Assertions.*;

import java.time.Duration;
import org.junit.jupiter.api.Test;

class Pose2dTest {
    @Test
    void ordinaryAnglesPreserveTheWholeTurnReductionBits() {
        double[] angles = {
            -64.0 * Math.PI, -17.0 * Math.PI, -3.0 * Math.PI, -Math.PI,
            -1.0, -0.0, 0.0, 0.1, Math.PI, 3.0 * Math.PI,
            17.0 * Math.PI, 64.0 * Math.PI
        };
        for (double angle : angles) {
            double expected = angle;
            while (expected > Math.PI) expected -= 2.0 * Math.PI;
            while (expected < -Math.PI) expected += 2.0 * Math.PI;
            assertEquals(Double.doubleToRawLongBits(expected),
                Double.doubleToRawLongBits(new CorePose(1.0, 2.0, angle).headingRad()));
        }
    }

    @Test
    void signedPiEndpointsAndZerosArePreserved() {
        for (double angle : new double[] {-Math.PI, -0.0, 0.0, Math.PI}) {
            assertEquals(Double.doubleToRawLongBits(angle),
                Double.doubleToRawLongBits(new CorePose(0.0, 0.0, angle).headingRad()));
        }
        assertEquals(Math.PI, new CorePose(0.0, 0.0, 3.0 * Math.PI).headingRad());
        assertEquals(-Math.PI, new CorePose(0.0, 0.0, -3.0 * Math.PI).headingRad());
    }

    @Test
    void hugeFiniteHeadingsNormalizeWithoutUnboundedWork() {
        assertTimeoutPreemptively(Duration.ofSeconds(1), () -> {
            for (double angle : new double[] {1e10, -1e10, 1e20, -1e20,
                    1e308, -1e308, Double.MAX_VALUE, -Double.MAX_VALUE}) {
                double actual = new CorePose(1.0, 2.0, angle).headingRad();
                assertTrue(Double.isFinite(actual));
                assertTrue(actual >= -Math.PI && actual <= Math.PI);
            }
        });
    }

    @Test
    void nonfiniteHeadingsRemainInvalidSentinelsWithoutBlocking() {
        assertTimeoutPreemptively(Duration.ofSeconds(1), () -> {
            for (double angle : new double[] {Double.NaN, Double.POSITIVE_INFINITY,
                    Double.NEGATIVE_INFINITY, Double.longBitsToDouble(0x7ff8000000000001L)}) {
                assertEquals(Double.doubleToRawLongBits(angle),
                    Double.doubleToRawLongBits(new CorePose(1.0, 2.0, angle).headingRad()));
            }
        });
    }

    @Test
    void replacementHeadingsUseTheSameBoundedNormalization() {
        assertTimeoutPreemptively(Duration.ofSeconds(1), () -> {
            CorePose initial = new CorePose(1.0, 2.0, 0.0);
            CorePose replaced = initial.withHeading(1e20);
            assertEquals(initial.xM(), replaced.xM());
            assertEquals(initial.yM(), replaced.yM());
            assertTrue(Math.abs(replaced.headingRad()) <= Math.PI);
            assertEquals(Double.POSITIVE_INFINITY,
                initial.withHeading(Double.POSITIVE_INFINITY).headingRad());
        });
    }
}
