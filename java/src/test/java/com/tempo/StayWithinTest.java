package com.tempo;

import com.tempo.config.TestConfigs;
import static com.tempo.TestPoses.wpiPose;

import edu.wpi.first.math.geometry.Pose2d;

import com.tempo.internal.CorePose;

import com.tempo.internal.Point2d;

import static edu.wpi.first.units.Units.Meters;
import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import java.nio.file.Path;
import java.util.List;

import static org.junit.jupiter.api.Assertions.*;
import com.tempo.internal.HeadingSpec;

/** Composer {@code stayWithin} API + the native keep-in plumbing. */
class StayWithinTest {

    private static final Path PACK_PATH = Path.of("../tests/fixtures/planning/fields/rebuilt2026Legacy.toml");

    private static TempoConfig config() {
        return TestConfigs.exact(
            ReplanSettings.defaults(),
            TrajectoryConstraints.defaults(),
            FollowerGains.defaults(),
            RobotFootprint.circle(0.46));
    }

    @BeforeEach
    void setUp() {
        Tempo.configureForTesting(config(), PACK_PATH);
    }

    @AfterEach
    void tearDown() {
        Tempo.resetForTesting();
    }

    // Named-element geometry lookup (FFI query)

    @Test
    void elementBoundsResolvesNamedZone() {
        // neutralZone: rect minM=[5.2, 0.0], maxM=[11.3, 8.069] in the pack TOML.
        double[] b = Tempo.pack().elementBounds("neutralZone");
        assertNotNull(b);
        assertEquals(5.2, b[0], 1e-6);
        assertEquals(0.0, b[1], 1e-6);
        assertEquals(11.3, b[2], 1e-6);
        assertEquals(8.069, b[3], 1e-6);
    }

    @Test
    void elementBoundsResolvesObstacle() {
        // hubBlue is a polygon obstacle; its AABB should be non-empty.
        // the legacy v1 field fixture contains the polygon representation.
        double[] b = Tempo.pack().elementBounds("hubBlue");
        assertNotNull(b);
        assertTrue(b[2] > b[0] && b[3] > b[1]);
    }

    @Test
    void elementBoundsReturnsNullForUnknown() {
        assertNull(Tempo.pack().elementBounds("doesNotExist"));
    }

    // Composer API

    @Test
    void stayWithinCustomRegionPopulatesSegment() {
        TempoAuto auto = Composer.startAt(wpiPose(6.0, 4.0, 0.0))
            .to(new Point2d(10.0, 4.0))
                .stayWithin(Region.rectangle(5.2, 0.0, 11.3, 8.069))
            .build();

        List<KeepIn> keepIn = auto.segmentsView().get(0).keepIn();
        assertEquals(1, keepIn.size());
        assertInstanceOf(KeepIn.Rectangle.class, keepIn.get(0));
    }

    @Test
    void stayWithinNamedZoneResolvesToBounds() {
        TempoAuto auto = Composer.startAt(wpiPose(6.0, 4.0, 0.0))
            .to(new Point2d(10.0, 4.0))
                .stayWithin(Zone.named("neutralZone"))
            .build();

        KeepIn k = auto.segmentsView().get(0).keepIn().get(0);
        KeepIn.Rectangle r = assertInstanceOf(KeepIn.Rectangle.class, k);
        assertEquals(5.2, r.minXM(), 1e-6);
        assertEquals(11.3, r.maxXM(), 1e-6);
    }

    @Test
    void stayWithinDistanceOfGrowsElement() {
        TempoAuto auto = Composer.startAt(wpiPose(6.0, 4.0, 0.0))
            .to(new Point2d(10.0, 4.0))
                .stayWithin(Region.near(Zone.named("neutralZone"), Meters.of(0.5)))
            .build();

        KeepIn.Rectangle r =
            assertInstanceOf(KeepIn.Rectangle.class, auto.segmentsView().get(0).keepIn().get(0));
        assertEquals(5.2 - 0.5, r.minXM(), 1e-6);
        assertEquals(11.3 + 0.5, r.maxXM(), 1e-6);
    }

    @Test
    void stayWithinUnknownElementThrows() {
        Composer c = Composer.startAt(wpiPose(6.0, 4.0, 0.0));
        assertThrows(TempoException.class,
            () -> c.to(new Point2d(10.0, 4.0))
                .stayWithin(Zone.named("nope")));
    }

    @Test
    void stayWithinIsPerSegmentAndResets() {
        TempoAuto auto = Composer.startAt(wpiPose(6.0, 4.0, 0.0))
            .to(new Point2d(10.0, 4.0))
                .stayWithin(Region.rectangle(5.2, 0.0, 11.3, 8.069)) // segment 0: constrained
            .to(new Point2d(11.0, 4.0)) // segment 1: no constraint
            .build();

        assertEquals(1, auto.segmentsView().get(0).keepIn().size());
        assertTrue(auto.segmentsView().get(1).keepIn().isEmpty());
    }

    // End-to-end through the native replanner (keep-in marshalling)

    @Test
    void replannerPlansWithKeepInRegion() {
        try (Replanner replanner = Replanner.build(
                Tempo.pack(), Tempo.config(), Alliance.BLUE, HeadingSpec.hold(0.0),
                new CorePose(6.0, 4.0, 0.0), new Point2d(10.0, 4.0), 0.0,
                Tempo.pack().defaultAvoidMask(), List.of(),
                List.of(KeepIn.rectangle(5.2, 0.0, 11.3, 8.069)))) {
            CorePose[] poses = replanner.corePlannedPoses(40);
            assertTrue(poses.length >= 2);
            for (CorePose p : poses) {
                assertTrue(p.xM() >= 5.2 - 1e-6 && p.xM() <= 11.3 + 1e-6,
                    "pose left keep-in region: " + p.xM());
                assertTrue(p.yM() >= 0.0 - 1e-6 && p.yM() <= 8.069 + 1e-6);
            }
        }
    }
}
