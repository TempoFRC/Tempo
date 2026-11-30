package com.tempo;

import com.tempo.config.TestConfigs;
import static com.tempo.TestPoses.wpiPose;

import com.tempo.internal.CorePose;

import com.tempo.internal.Point2d;

import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertEquals;

/**
 * unit tests for ordered, stackable {@code cross(Terrain)} calls:
 * crossings accumulate in call order per segment and reset after the segment commits.
 */
class CrossOrderTest {

    private static final String SIMPLE_PACK = """
        [meta]
        name = "CrossOrderTest"
        year = 2026
        # Schema 2 so the pack can declare terrain: .cross() resolves its id against the
        # pack at authoring time now, so the two bumps this file names have to exist.
        # Same geometry and rotational mirroring as the v1 spelling this replaced.
        version = 1
        tempoVersion = "^1.0"

        [field]
        lengthM = 20.0
        widthM = 20.0
        origin = "alwaysBlue"
        symmetry = "rotational"
        fieldCenterM = [10.0, 10.0]

        # They straddle the 1,5 -> 9,5 leg.
        [[terrain]]
        id = "leftBump"
        shape = "rectangle"
        minM = [3.0, 4.0]
        maxM = [4.0, 6.0]
        alliance = "neutral"

        [[terrain]]
        id = "rightBump"
        shape = "rectangle"
        minM = [6.0, 4.0]
        maxM = [7.0, 6.0]
        alliance = "neutral"
        """;

    private static TempoConfig makeTestConfig() {
        return TestConfigs.exact(
            ReplanSettings.defaults(),
            TrajectoryConstraints.defaults(),
            FollowerGains.defaults(),
            RobotFootprint.circle(0.46));
    }

    @BeforeEach
    void setUp() throws IOException {
        Path tmp = Files.createTempFile("cross-order-test-", ".toml");
        Files.writeString(tmp, SIMPLE_PACK);
        Tempo.configureForTesting(makeTestConfig(), tmp);
    }

    @AfterEach
    void cleanup() {
        Tempo.resetForTesting();
    }

    @Test
    void crossAccumulatesOrderedWithDepthEncodedAsNativeAllowance() {
        Composer composer = Composer.startAt(wpiPose(1.0, 5.0, 0.0))
            .to(new Point2d(9.0, 5.0))
                .cross(Terrain.named("leftBump"))
                .cross(Terrain.named("rightBump").crossingDepth(Distances.inches(3)));

        List<Composer.SegmentSpec> segments = composer.build().segmentsView();
        List<Composer.Crossing> xs = segments.get(0).crossings();
        assertEquals(2, xs.size());
        assertEquals("leftBump", xs.get(0).id());
        assertEquals(0.0, xs.get(0).allowanceM(), 1e-9);
        assertEquals("rightBump", xs.get(1).id());
        assertEquals(0.1524, xs.get(1).allowanceM(), 1e-4); // twice the 3 in depth.
    }

    @Test
    void crossResetsAfterTo() {
        Composer composer = Composer.startAt(wpiPose(1.0, 5.0, 0.0))
            .to(new Point2d(9.0, 5.0))
                .cross(Terrain.named("leftBump"))
            .to(new Point2d(15.0, 5.0));

        List<Composer.SegmentSpec> segments = composer.build().segmentsView();
        assertEquals(1, segments.get(0).crossings().size());
        assertEquals(0, segments.get(1).crossings().size(),
            "crossings must not carry over to the next segment");
    }
}
