package com.tempo;

import static com.tempo.TestPoses.wpiPose;




import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Distance;
import java.util.Arrays;
import org.junit.jupiter.api.Test;

class TerrainCrossingDepthTest {
    @Test
    void crossingOptionsBelongToTheTerrainDescriptor() throws ReflectiveOperationException {
        assertEquals(1, Arrays.stream(Composer.class.getDeclaredMethods())
            .filter(method -> method.getName().equals("cross")).count());
        assertEquals(Terrain.class,
            Terrain.class.getMethod("crossingDepth", double.class).getReturnType());
        assertThrows(ClassNotFoundException.class, () -> Class.forName("com.tempo.Detour"));
    }

    @Test
    void depthDescriptorsAreImmutableAndReplaceThePreviousDepth() {
        Terrain automatic = Terrain.named("bump");
        Terrain deeper = automatic.crossingDepth(1.0);
        Terrain shallow = deeper.crossingDepth(Units.Inches.of(2));
        assertEquals(0.0, automatic.crossingDepthM());
        assertEquals(1.0, deeper.crossingDepthM());
        assertEquals(0.0508, shallow.crossingDepthM(), 1e-12);
        assertNull(deeper.targetPoint());
        assertNull(deeper.headingRad());
        assertEquals(0.0, deeper.crossingDepth(0.0).crossingDepthM());
        assertEquals(1.0, deeper.crossingDepthM());
    }

    @Test
    void invalidDepthsFailBeforeAuthoring() {
        Terrain terrain = Terrain.named("bump");
        for (double invalid : new double[] {-1, Double.NaN, Double.POSITIVE_INFINITY,
                Double.NEGATIVE_INFINITY, Double.MAX_VALUE}) {
            assertThrows(IllegalArgumentException.class, () -> terrain.crossingDepth(invalid));
            assertThrows(IllegalArgumentException.class,
                () -> terrain.crossingDepth(Units.Meters.of(invalid)));
        }
        assertThrows(NullPointerException.class, () -> terrain.crossingDepth((Distance) null));
        assertTrue(Double.isFinite(2.0 * terrain.crossingDepth(Double.MAX_VALUE / 2).crossingDepthM()));
    }

    @Test
    void positiveDepthAndTargetAreMutuallyExclusiveInEitherOrder() {
        Terrain deeper = Terrain.named("bump").crossingDepth(1.0);
        assertThrows(IllegalArgumentException.class, () -> deeper.target(4, 2));
        assertThrows(IllegalArgumentException.class, () -> deeper.target(new Translation2d(4, 2)));
        assertThrows(IllegalArgumentException.class, () -> deeper.target(wpiPose(4, 2, 0.7)));
        assertThrows(IllegalArgumentException.class,
            () -> deeper.target(com.tempo.wpi.Pose.at(4, 2).heading(0.7), 0.0));

        Terrain target = Terrain.named("bump").target(wpiPose(4, 2, 0.7));
        assertThrows(IllegalArgumentException.class, () -> target.crossingDepth(1.0));
        assertThrows(IllegalArgumentException.class, () -> target.crossingDepth(Units.Inches.of(2)));
        Terrain unchanged = target.crossingDepth(0.0);
        assertEquals(target.targetPoint(), unchanged.targetPoint());
        assertEquals(target.headingRad(), unchanged.headingRad());
        assertEquals(0.0, unchanged.crossingDepthM());
        assertDoesNotThrow(() -> deeper.crossingDepth(0.0).target(wpiPose(4, 2, 0.7)));
        assertEquals(1.0, deeper.crossingDepthM());
    }
}
