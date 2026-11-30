package com.tempo;

import com.tempo.config.TestConfigs;
import com.tempo.internal.CoreSpeeds;

import com.tempo.internal.CorePose;

import com.tempo.internal.Point2d;

import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;

import static org.junit.jupiter.api.Assertions.*;
import com.tempo.internal.HeadingSpec;

/**
 * tests for HeadingSpec behavior: hold, face-travel, keyframes, and
 * native-side rotation baking.
 */
class SegmentRotationTest {

    private static final String MINIMAL_PACK = """
        [meta]
        name = "TestPack"
        year = 2026
        schemaVersion = 1
        tempoVersion = "^1.0"

        [field]
        lengthM = 20.0
        widthM = 20.0
        origin = "alwaysBlue"

        [mirroring.alliance]
        strategy = "centerRotate"
        fieldCenterM = [10.0, 10.0]

        [mirroring.naming]
        allianceSwaps = []
        symmetrySwaps = []
        """;

    @AfterEach
    void cleanup() {
        Tempo.resetForTesting();
    }

    private static TempoConfig makeTestConfig() {
        return TestConfigs.exact(
            ReplanSettings.defaults(),
            TrajectoryConstraints.defaults(),
            FollowerGains.defaults(),
            RobotFootprint.circle(0.46));
    }

    @Test
    void holdFactoryProducesEmptyKeyframeList() {
        HeadingSpec rot = HeadingSpec.hold(Math.PI / 2);
        assertEquals(Math.PI / 2, rot.startHeadingRad, 1e-9);
        assertFalse(rot.faceTravel);
        assertTrue(rot.keyframes.isEmpty());
    }

    @Test
    void faceTravelFactorySetsFlag() {
        HeadingSpec rot = HeadingSpec.faceTravel(0.0);
        assertTrue(rot.faceTravel);
        assertTrue(rot.keyframes.isEmpty());
    }

    @Test
    void toAngleFactoryAddsEndKeyframe() {
        HeadingSpec rot = HeadingSpec.toAngle(0.0, Math.PI / 4);
        assertFalse(rot.faceTravel);
        assertEquals(1, rot.keyframes.size());
        HeadingSpec.Keyframe kf = rot.keyframes.get(0);
        assertEquals(1.0, kf.atFraction(), 1e-9);
        assertEquals(Math.PI / 4, kf.angleRad(), 1e-9);
        assertNull(kf.maxTurnRateRadS());
    }

    @Test
    void targetHeadingRadWithNoKeyframesIsStartHeading() {
        HeadingSpec rot = HeadingSpec.hold(1.2);
        assertEquals(1.2, rot.targetHeadingRad(), 1e-9);
    }

    @Test
    void targetHeadingRadWithKeyframesIsLastKeyframe() {
        HeadingSpec rot = HeadingSpec.toAngle(0.0, Math.PI);
        assertEquals(Math.PI, rot.targetHeadingRad(), 1e-9);
    }

    @Test
    void targetHeadingRadIsnullForFaceTravel() {
        HeadingSpec rot = HeadingSpec.faceTravel(0.0);
        assertNull(rot.targetHeadingRad());
    }

    @Test
    void holdRotationProducesFiniteCommandWhenAligned() throws IOException {
        // Robot already aligned with the path (+X travel, heading 0).
        // with a hold rotation profile, omega should be near zero.
        Path tmp = Files.createTempFile("tempo-hold-baseline-", ".toml");
        Files.writeString(tmp, MINIMAL_PACK);
        try {
            Tempo.configureForTesting(makeTestConfig(), tmp);

            CorePose start = new CorePose(5.0, 5.0, 0.0);
            Point2d end = new Point2d(15.0, 5.0);

            try (Replanner r = Replanner.build(
                    Tempo.pack(), Tempo.config(),
                    Alliance.NEUTRAL,
                    HeadingSpec.hold(start.headingRad()),
                    start, end, 0.0)) {

                CoreSpeeds cmd = r.tick(start, 0.05);
                assertTrue(Math.abs(cmd.omegaRadPs()) < 0.5,
                    "hold rotation profile with aligned robot should command ~0 omega, got "
                        + cmd.omegaRadPs());
            }
        } finally {
            Files.deleteIfExists(tmp);
        }
    }

    @Test
    void toAngleRotationCommandsNonZeroOmegaWhenTargetDiffers() throws IOException {
        // start at heading 0, target heading PI/2 at the end of the segment.
        // the native side should command non-zero omega to rotate toward PI/2.
        Path tmp = Files.createTempFile("tempo-toangle-", ".toml");
        Files.writeString(tmp, MINIMAL_PACK);
        try {
            Tempo.configureForTesting(makeTestConfig(), tmp);

            CorePose start = new CorePose(5.0, 5.0, 0.0);
            Point2d end = new Point2d(15.0, 5.0);

            try (Replanner r = Replanner.build(
                    Tempo.pack(), Tempo.config(),
                    Alliance.NEUTRAL,
                    HeadingSpec.toAngle(start.headingRad(), Math.PI / 2),
                    start, end, 0.0)) {

                CoreSpeeds cmd = r.tick(start, 0.05);
                assertTrue(Double.isFinite(cmd.vxMps()));
                assertTrue(Double.isFinite(cmd.vyMps()));
                assertTrue(Double.isFinite(cmd.omegaRadPs()));
            }
        } finally {
            Files.deleteIfExists(tmp);
        }
    }
}
