package com.tempo;

import com.tempo.config.TestConfigs;
import static com.tempo.TestPoses.wpiPose;

import com.tempo.internal.CorePose;

import com.tempo.internal.Point2d;

import static org.junit.jupiter.api.Assertions.*;

import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import edu.wpi.first.math.geometry.Translation2d;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * WPILib {@link Translation2d} overloads on the public authoring entry points that take a
 * {@link Point2d}: Composer targets and aims, {@code Aim.toward}, the polygon factories,
 * and the field and pack queries.
 */
class Translation2dOverloadTest {
    private static final String PACK = """
        [meta]
        name = "OverloadTest"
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

    @BeforeEach
    void setUp() throws IOException {
        com.tempo.internal.LiveAlliance.sourceForTesting(() -> Alliance.BLUE);
        Path pack = Files.createTempFile("overload-test-", ".toml");
        Files.writeString(pack, PACK);
        Tempo.configureForTesting(TestConfigs.exact(
            ReplanSettings.defaults(),
            TrajectoryConstraints.defaults(),
            FollowerGains.defaults(),
            RobotFootprint.circle(0.2)), pack);
    }

    @AfterEach
    void tearDown() {
        Tempo.resetForTesting();
    }

    @Test
    void composerToAndAimTargetAcceptTranslation2d() {
        Composer composer = Composer.startAt(wpiPose(1, 1, 0))
            .to(new Translation2d(6, 2))
            .aimTarget(new Translation2d(10, 10));
        composer.to(new Translation2d(7, 2));

        var segments = composer.build().segmentsView();
        assertEquals(new Point2d(6, 2), segments.get(0).target());
        assertEquals(new Point2d(10, 10), segments.get(0).aims().get(0).point());
        assertEquals(new Point2d(7, 2), segments.get(1).target());
    }

    @Test
    void aimTowardAcceptsTranslation2d() {
        assertEquals(new Point2d(3, 4), Aim.toward(new Translation2d(3, 4)).point());
    }

    @Test
    void polygonFactoriesAcceptTranslation2dVarargs() {
        RobotFootprint viaWpi = RobotFootprint.polygon(
            new Translation2d(0.3, 0), new Translation2d(0, 0.3),
            new Translation2d(-0.3, 0), new Translation2d(0, -0.3));
        assertEquals(0.3, viaWpi.circumradiusM(), 1e-12);
    }

    @Test
    void fieldAndGamePackQueriesAcceptTranslation2d() {
        assertFalse(Tempo.pack().pointInObstacle(new Translation2d(1, 1), Alliance.BLUE));
        assertFalse(Tempo.pack().pointInZone(new Translation2d(1, 1), "nowhere"));
        Translation2d mirrored = Field.mirror(new Translation2d(1, 1));
        assertEquals(19.0, mirrored.getX(), 1e-9);
        assertEquals(19.0, mirrored.getY(), 1e-9);
    }
}
