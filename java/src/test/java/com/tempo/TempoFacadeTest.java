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

import static org.junit.jupiter.api.Assertions.*;
import com.tempo.internal.HeadingSpec;

/**
 * Full-stack tests driving the facade as robot code would: configure once,
 * build replanners, tick them, interact with commanded speeds.
 */
class TempoFacadeTest {

    private static final String PACK_WITH_OBSTACLE = """
        [meta]
        name = "TestPack"
        year = 2026
        schemaVersion = 1
        tempoVersion = "^1.0"

        [field]
        lengthM = 20.0
        widthM = 20.0
        origin = "alwaysBlue"

        [[field.obstacles]]
        id = "wall"
        type = "rectangle"
        minM = [8.0, 8.0]
        maxM = [12.0, 12.0]
        alliance = "neutral"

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
    void configureLoadsPackFromDisk() throws IOException {
        Path tmp = Files.createTempFile("tempo-facade-", ".toml");
        Files.writeString(tmp, PACK_WITH_OBSTACLE);
        try {
            TempoConfig config = makeTestConfig();
            Tempo.configureForTesting(config, tmp);

            assertTrue(Tempo.isReady());
            assertNotNull(Tempo.pack());
            assertSame(config, Tempo.config());
        } finally {
            Files.deleteIfExists(tmp);
        }
    }

    /** a read before the config is applied names the call that applies it. */
    @Test
    void aReadBeforeTheConfigIsAppliedNamesConfigure() {
        Tempo.resetForTesting();
        String expected = "[Tempo] no config is applied yet; call Tempo.configure(...) first";
        assertEquals(expected, assertThrows(IllegalStateException.class, Tempo::config).getMessage());
        assertEquals(expected, assertThrows(IllegalStateException.class, Tempo::pack).getMessage());
    }

    @Test
    void aRouteAuthoredBeforeTheConfigIsAppliedNamesConfigure() {
        Tempo.resetForTesting();
        String expected = "[Tempo] no config is applied yet; call Tempo.configure(...) first";
        var start = new edu.wpi.first.math.geometry.Pose2d(
            1.0, 1.0, new edu.wpi.first.math.geometry.Rotation2d());
        assertEquals(expected, assertThrows(IllegalStateException.class,
            () -> Composer.startAt(start)).getMessage());
        assertEquals(expected, assertThrows(IllegalStateException.class,
            () -> Tempo.to(start)).getMessage());
    }

    /**
     * {@code useGamePackForTesting} hands the pack to Tempo, which closes it on the next reset.
     * A configure() after that reset loads the bundled default rather than the pack it
     * was given and released.
     */
    @Test
    void resetForTestingDropsTheInstalledPackSelection() {
        Tempo.useGamePackForTesting(GamePack.fromToml(PACK_WITH_OBSTACLE));
        Tempo.resetForTesting();

        Tempo.configure(makeTestConfig());

        double bundledLengthM;
        try (GamePack bundled = Tempo.bundledGamePack()) {
            bundledLengthM = bundled.fieldLengthM();
        }
        assertEquals(bundledLengthM, Tempo.pack().fieldLengthM(), 1e-9);
    }

    @Test
    void unconfiguredGettersThrow() {
        assertThrows(IllegalStateException.class, Tempo::config);
        assertThrows(IllegalStateException.class, Tempo::pack);
    }

    @Test
    void buildAndTickReplannerWithObstacle() throws IOException {
        Path tmp = Files.createTempFile("tempo-facade-", ".toml");
        Files.writeString(tmp, PACK_WITH_OBSTACLE);
        try {
            Tempo.configureForTesting(TestConfigs.exact(
                ReplanSettings.defaults(),
                new TrajectoryConstraints(5.0, 2.0, 7.0, 0.0, 0.0),
                new FollowerGains(3.0, 0.0, 0.1, 4.0, 0.0, 0.1),
                RobotFootprint.circle(0.46)), tmp);

            // Plan a path from left of the obstacle to right of it.
            CorePose start = new CorePose(4.0, 10.0, 0.0);
            Point2d end = new Point2d(16.0, 10.0);

            try (Replanner replanner = Replanner.build(
                    Tempo.pack(), Tempo.config(),
                    Alliance.NEUTRAL,
                    HeadingSpec.hold(0.0),
                    start, end, 0.0)) {

                for (int i = 0; i < 5; i++) {
                    double t = 0.02 * i;
                    CoreSpeeds cmd = replanner.tick(start, t);
                    assertTrue(Double.isFinite(cmd.vxMps()));
                    assertTrue(Double.isFinite(cmd.vyMps()));
                    assertTrue(Double.isFinite(cmd.omegaRadPs()));
                }

                assertTrue(replanner.trackingErrorM(start, 0.0) < 0.01);
                assertFalse(replanner.isComplete(0.0));
                // completion is arrival-gated: parked at the start, an elapsed
                // clock alone is not complete...
                assertFalse(replanner.isComplete(1000.0));
                // ...but a robot at the target with the clock elapsed is.
                replanner.tick(new CorePose(16.0, 10.0, 0.0), 0.12);
                assertTrue(replanner.isComplete(1000.0));
            }
        } finally {
            Files.deleteIfExists(tmp);
        }
    }

    @Test
    void buildReplannerForUnreachableGoalThrows() throws IOException {
        Path tmp = Files.createTempFile("tempo-facade-", ".toml");
        Files.writeString(tmp, PACK_WITH_OBSTACLE);
        try {
            Tempo.configureForTesting(makeTestConfig(), tmp);

            CorePose trapped = new CorePose(10.0, 10.0, 0.0);
            Point2d target = new Point2d(16.0, 10.0);

            assertThrows(TempoException.class, () ->
                Replanner.build(
                    Tempo.pack(), Tempo.config(),
                    Alliance.NEUTRAL,
                    HeadingSpec.hold(0.0),
                    trapped, target, 0.0));
        } finally {
            Files.deleteIfExists(tmp);
        }
    }
}
