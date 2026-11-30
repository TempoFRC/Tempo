package com.tempo;

import com.tempo.config.TestConfigs;
import com.tempo.internal.CorePose;

import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * a route the core refuses at construction is reported with the core's own reason.
 *
 * <p>every refusal in the core names its cause in the error slot; a message
 * that only says "rejected" leaves the one fact that would locate the bug on the floor.
 * the slot is per thread, so the reason must be read on the thread that made the call,
 * before any other native call replaces it.
 */
class TempoAutoRouteRejectionTest {

    private static final String PACK = """
        [meta]
        name = "RouteRejection"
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

    private Path packPath;

    @BeforeEach
    void setUp() throws IOException {
        packPath = Files.createTempFile("tempo-route-rejection-", ".toml");
        Files.writeString(packPath, PACK);
        Tempo.configureForTesting(
            TestConfigs.exact(
                ReplanSettings.defaults(),
                TrajectoryConstraints.defaults(),
                FollowerGains.defaults(),
                RobotFootprint.circle(0.4)),
            packPath);
    }

    @AfterEach
    void tearDown() throws IOException {
        Tempo.resetForTesting();
        Files.deleteIfExists(packPath);
    }

    @Test
    void aRejectedRouteCarriesTheCoresReason() {
        CorePose start = new CorePose(2.0, 10.0, 0.0);
        // a route no Composer produces, with no leg: the core reads the authored route,
        // fails on the first field it cannot take, and says which one.
        TempoAuto auto = new TempoAuto(
            start, Alliance.NEUTRAL, null, true, List.of(), 0L, List.of(), 0,
            new TreeSlots.Layout(List.of()));

        TempoException error = assertThrows(TempoException.class, () -> auto.tick(start, 0.0));

        assertTrue(error.getMessage().startsWith("the Tempo core rejected this route: "),
            error.getMessage());
        assertTrue(error.getMessage().contains("segments: a route needs at least one segment"),
            "the message must carry the core's reason, got: " + error.getMessage());
    }
}
