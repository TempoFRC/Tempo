package com.tempo;

import com.tempo.internal.CorePose;

import com.google.gson.JsonElement;
import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import com.tempo.internal.Point2d;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;
import com.tempo.internal.HeadingSpec;

/**
 * unit tests for {@link Mirroring}: the centerRotate alliance-flip helpers.
 * no native library needed; pure Java math.
 */
class MirroringTest {

    private static final Point2d CENTER = new Point2d(8.27, 4.035);
    private static final double EPSILON = 1e-9;

    // Angle wrap

    /**
     * a flipped heading that lands in [-π, π] comes back as computed, as the core's
     * wrap_pi and Python's _wrap_pi return it. The atan2 round trip moves this one by
     * an ulp.
     */
    @Test
    void anInRangeHeadingIsNotRoundTrippedThroughAtan2() {
        double rad = -2.193243390238891;
        double flipped = rad + Math.PI;
        assertNotEquals(flipped, Math.atan2(Math.sin(flipped), Math.cos(flipped)),
            "the premise: atan2 moves this heading");
        assertEquals(flipped, Mirroring.flipHeading(rad));
        assertEquals(0.1, Mirroring.wrapPi(0.1));
        assertEquals(Math.PI, Mirroring.wrapPi(Math.PI));
        assertEquals(-Math.PI, Mirroring.wrapPi(-Math.PI));
    }

    private static double bits(JsonObject entry, String key) {
        return Double.longBitsToDouble(Long.parseUnsignedLong(entry.get(key).getAsString(), 16));
    }

    /**
     * every flip in the shared table returns the core's bits, the flips that leave [-π, π]
     * included: the wrap takes the truncated remainder of 2π and one correction, as the
     * core's wrap_pi does. The core, Python and C++ suites read the same table. A pose
     * flip agrees wherever the pose keeps its heading as given.
     */
    @Test
    void everyFlipInTheSharedTableReturnsTheCoresBits() throws IOException {
        JsonObject table = JsonParser.parseString(Files.readString(
            Path.of("../tests/fixtures/api/mirroredHeadings.json"))).getAsJsonObject();
        int moved = 0;
        for (JsonElement element : table.getAsJsonArray("cases")) {
            JsonObject entry = element.getAsJsonObject();
            int symmetry = entry.get("symmetry").getAsInt();
            double heading = bits(entry, "headingBits");
            double expected = bits(entry, "flippedBits");
            double flipped = Mirroring.flipHeading(heading, symmetry);
            assertEquals(Double.doubleToRawLongBits(expected), Double.doubleToRawLongBits(flipped),
                () -> entry + " flipped to " + flipped);
            if (Math.abs(heading) <= Math.PI) {
                assertEquals(expected,
                    Mirroring.flip(new CorePose(0.0, 0.0, heading), CENTER, symmetry).headingRad(),
                    entry::toString);
            }
            double unwrapped = symmetry == Mirroring.SYM_MIRROR
                ? Math.PI - heading : heading + Math.PI;
            if (Math.atan2(Math.sin(unwrapped), Math.cos(unwrapped)) != expected) {
                moved++;
            }
        }
        assertTrue(moved > 0, "the premise: the atan2 round trip misses some of these");
    }

    // Point

    @Test
    void flipPointAcrossCenter() {
        // Mirroring the center itself should return the center.
        Point2d p = Mirroring.flip(CENTER, CENTER);
        assertEquals(CENTER.xM(), p.xM(), EPSILON);
        assertEquals(CENTER.yM(), p.yM(), EPSILON);
    }

    @Test
    void flipPointSymmetry() {
        Point2d original = new Point2d(1.5, 4.03);
        Point2d mirrored = Mirroring.flip(original, CENTER);

        // should be symmetric: flip(flip(p)) == p
        Point2d roundTripped = Mirroring.flip(mirrored, CENTER);
        assertEquals(original.xM(), roundTripped.xM(), EPSILON);
        assertEquals(original.yM(), roundTripped.yM(), EPSILON);
    }

    @Test
    void flipPointMath() {
        // x' = 2*cx - x, y' = 2*cy - y
        Point2d p = new Point2d(2.0, 1.0);
        Point2d flipped = Mirroring.flip(p, new Point2d(5.0, 3.0));
        assertEquals(8.0, flipped.xM(), EPSILON); // 2*5 - 2
        assertEquals(5.0, flipped.yM(), EPSILON); // 2*3 - 1
    }

    // Pose

    @Test
    void flipPoseMath() {
        // position mirrors, heading += π.
        CorePose p = new CorePose(2.0, 1.0, 0.0);
        CorePose flipped = Mirroring.flip(p, new Point2d(5.0, 3.0));
        assertEquals(8.0, flipped.xM(), EPSILON);
        assertEquals(5.0, flipped.yM(), EPSILON);
        // heading 0 + π = π (or -π; same angle)
        assertEquals(Math.PI, Math.abs(flipped.headingRad()), EPSILON);
    }

    @Test
    void flipPoseHeadingWraps() {
        // heading 3π/4 + π = 7π/4 -> wraps to -π/4
        CorePose p = new CorePose(0.0, 0.0, 3 * Math.PI / 4);
        CorePose flipped = Mirroring.flip(p, new Point2d(0.0, 0.0));
        assertEquals(-Math.PI / 4, flipped.headingRad(), 1e-9);
    }

    @Test
    void flipPoseSymmetry() {
        CorePose original = new CorePose(1.0, 2.0, Math.PI / 3);
        CorePose roundTripped = Mirroring.flip(Mirroring.flip(original, CENTER), CENTER);
        assertEquals(original.xM(), roundTripped.xM(), EPSILON);
        assertEquals(original.yM(), roundTripped.yM(), EPSILON);
        assertEquals(original.headingRad(), roundTripped.headingRad(), EPSILON);
    }

    // heading

    @Test
    void flipHeadingZeroBecomesPI() {
        assertEquals(Math.PI, Math.abs(Mirroring.flipHeading(0.0)), EPSILON);
    }

    @Test
    void flipHeadingSymmetry() {
        double a = 1.23;
        assertEquals(a, Mirroring.flipHeading(Mirroring.flipHeading(a)), EPSILON);
    }

    @Test
    void flipHeadingStaysWrapped() {
        // all outputs should be in [-π, π]
        for (double deg = -360; deg <= 360; deg += 15) {
            double rad = Math.toRadians(deg);
            double flipped = Mirroring.flipHeading(rad);
            assertTrue(flipped >= -Math.PI && flipped <= Math.PI,
                "flipHeading(" + deg + "°) = " + flipped + " out of [-π, π]");
        }
    }

    // HeadingSpec mirroring

    @Test
    void flipHoldRotationFlipsStartAndHoldHeadings() {
        HeadingSpec rot = HeadingSpec.hold(0.0);
        HeadingSpec flipped = Mirroring.flip(rot, CENTER);
        assertEquals(Math.PI, Math.abs(flipped.startHeadingRad), EPSILON);
        assertTrue(flipped.keyframes.isEmpty());
    }

    @Test
    void flipToAngleRotationFlipsBothHeadings() {
        HeadingSpec rot = HeadingSpec.toAngle(0.0, Math.PI / 4);
        HeadingSpec flipped = Mirroring.flip(rot, CENTER);
        // startHeadingRad 0 -> ±π
        assertEquals(Math.PI, Math.abs(flipped.startHeadingRad), EPSILON);
        // end keyframe angle π/4 -> -(π - π/4) = -3π/4
        assertEquals(1, flipped.keyframes.size());
        double flippedAngle = flipped.keyframes.get(0).angleRad();
        assertEquals(
            Mirroring.flipHeading(Math.PI / 4), flippedAngle, EPSILON);
    }

    @Test
    void flipRotationSymmetry() {
        HeadingSpec orig = HeadingSpec.toAngle(Math.PI / 6, Math.PI / 3);
        HeadingSpec roundTripped = Mirroring.flip(Mirroring.flip(orig, CENTER), CENTER);
        assertEquals(orig.startHeadingRad, roundTripped.startHeadingRad, EPSILON);
        assertEquals(
            orig.keyframes.get(0).angleRad(),
            roundTripped.keyframes.get(0).angleRad(), EPSILON);
    }

    @Test
    void flipFaceTravelPreservesFaceTravelFlag() {
        HeadingSpec rot = HeadingSpec.faceTravel(0.0);
        HeadingSpec flipped = Mirroring.flip(rot, CENTER);
        assertTrue(flipped.faceTravel);
    }

    // fieldCenter origin: zero-center overloads (WPILib 2027+)

    @Test
    void flipPointZeroCenter() {
        // flip(p) with center=(0,0): x'=-x, y'=-y
        Point2d p = new Point2d(3.5, -2.0);
        Point2d flipped = Mirroring.flip(p);
        assertEquals(-3.5, flipped.xM(), EPSILON);
        assertEquals(2.0, flipped.yM(), EPSILON);
    }

    @Test
    void flipPointZeroCenterSymmetry() {
        Point2d original = new Point2d(4.1, -1.7);
        Point2d roundTripped = Mirroring.flip(Mirroring.flip(original));
        assertEquals(original.xM(), roundTripped.xM(), EPSILON);
        assertEquals(original.yM(), roundTripped.yM(), EPSILON);
    }

    @Test
    void flipPoseZeroCenter() {
        CorePose p = new CorePose(3.0, -1.5, 0.0);
        CorePose flipped = Mirroring.flip(p);
        assertEquals(-3.0, flipped.xM(), EPSILON);
        assertEquals(1.5, flipped.yM(), EPSILON);
        assertEquals(Math.PI, Math.abs(flipped.headingRad()), EPSILON);
    }

    @Test
    void flipPoseZeroCenterSymmetry() {
        CorePose original = new CorePose(-2.0, 1.0, Math.PI / 4);
        CorePose roundTripped = Mirroring.flip(Mirroring.flip(original));
        assertEquals(original.xM(), roundTripped.xM(), EPSILON);
        assertEquals(original.yM(), roundTripped.yM(), EPSILON);
        assertEquals(original.headingRad(), roundTripped.headingRad(), EPSILON);
    }

    @Test
    void zeroCenterFlipEqualsExplicitCenterFlipAtOrigin() {
        // flip(p) must match flip(p, new Point2d(0, 0)) exactly.
        CorePose p = new CorePose(2.5, -3.1, 0.7);
        CorePose zeroCenter = Mirroring.flip(p);
        CorePose explicit = Mirroring.flip(p, new Point2d(0.0, 0.0));
        assertEquals(explicit.xM(), zeroCenter.xM(), EPSILON);
        assertEquals(explicit.yM(), zeroCenter.yM(), EPSILON);
        assertEquals(explicit.headingRad(), zeroCenter.headingRad(), EPSILON);
    }

    @Test
    void flipRotationZeroCenterFlipsStartHeading() {
        HeadingSpec rot = HeadingSpec.hold(Math.PI / 4);
        HeadingSpec flipped = Mirroring.flip(rot);
        assertEquals(Mirroring.flipHeading(Math.PI / 4), flipped.startHeadingRad, EPSILON);
    }

    @Test
    void flipRotationZeroCenterSymmetry() {
        HeadingSpec orig = HeadingSpec.toAngle(0.3, -0.7);
        HeadingSpec roundTripped = Mirroring.flip(Mirroring.flip(orig));
        assertEquals(orig.startHeadingRad, roundTripped.startHeadingRad, EPSILON);
        assertEquals(
            orig.keyframes.get(0).angleRad(),
            roundTripped.keyframes.get(0).angleRad(), EPSILON);
    }
}
