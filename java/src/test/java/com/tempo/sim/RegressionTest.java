package com.tempo.sim;

import com.tempo.config.TestConfigs;
import com.tempo.internal.CorePose;

import com.tempo.internal.sim.Regression;
import com.tempo.internal.sim.TempoSimulator;

import static org.junit.jupiter.api.Assertions.*;

import com.tempo.Alliance;
import com.tempo.FollowerGains;
import com.tempo.internal.Point2d;
import com.tempo.ReplanSettings;
import com.tempo.Tempo;
import com.tempo.TrajectoryConstraints;
import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/** Java {@link Regression#assertPath} guardrail: parity with Python/C++ {@code assert_path}. */
class RegressionTest {

    private static final String PACK = """
        [meta]
        name = "RegrTest"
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
        Path tmp = Files.createTempFile("regr-pack-", ".toml");
        Files.writeString(tmp, PACK);
        Tempo.configureForTesting(
            TestConfigs.exact(
                ReplanSettings.defaults(),
                TrajectoryConstraints.defaults(),
                FollowerGains.defaults(),
                RobotFootprint.circle(0.3)),
            tmp);
    }

    @AfterEach
    void cleanup() {
        Tempo.resetForTesting();
    }

    @Test
    void passesWithinGenerousBudget() {
        TempoSimulator sim = Regression.assertPath(
                new CorePose(2.0, 10.0, 0.0), new Point2d(10.0, 10.0), Alliance.NEUTRAL)
            .maxDurationS(10.0)
            .maxTrackingErrorM(0.5)
            .endWithinM(0.2)
            .check();
        assertTrue(sim.durationS() > 0.0);
    }

    @Test
    void failsWhenEndToleranceTooTight() {
        AssertionError e = assertThrows(AssertionError.class, () ->
            Regression.assertPath(
                    new CorePose(2.0, 10.0, 0.0), new Point2d(10.0, 10.0), Alliance.NEUTRAL)
                .endWithinM(0.0001)
                .check());
        assertTrue(e.getMessage().contains("from target"));
    }

    @Test
    void failsWhenDurationBudgetTooTight() {
        AssertionError e = assertThrows(AssertionError.class, () ->
            Regression.assertPath(
                    new CorePose(2.0, 10.0, 0.0), new Point2d(10.0, 10.0), Alliance.NEUTRAL)
                .maxDurationS(0.1)
                .check());
        assertTrue(e.getMessage().contains("budget"));
    }
}
