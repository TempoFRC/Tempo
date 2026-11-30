package com.tempo;

import com.tempo.config.TestConfigs;
import static com.tempo.TestPoses.wpiPose;

import com.tempo.internal.CoreSpeeds;

import com.tempo.internal.CorePose;

import com.tempo.internal.Point2d;

import static org.junit.jupiter.api.Assertions.*;

import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * replanning is observable through {@code replans()}, {@code lastReplanAt()} and
 * {@code replanFailed()}. A failed replan is reported by {@code replanFailed()} and the auto
 * keeps running.
 */
class ReplanObservabilityTest {

    private static final String PACK = """
        [meta]
        name = "ReplanObs"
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
        packPath = Files.createTempFile("tempo-replanobs-", ".toml");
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
    void applyGainsChangesTheLiveCorrection() {
        try (TempoAuto auto = Composer.startAt(wpiPose(2.0, 10.0, 0.0))
                .originAlliance(Alliance.NEUTRAL)
                .to(new Point2d(10.0, 10.0))
                .noReplanning() // isolate the follower: no re-route between the two ticks
                .build()) {
            CorePose pose = new CorePose(2.0, 10.0, 0.0);
            double t = 0.0;
            for (int i = 0; i < 50 && auto.phase() != TempoAuto.Phase.DRIVING; i++) {
                auto.tick(pose, t);
                if (auto.phase() == TempoAuto.Phase.PRE_BLOCKING
                        || auto.phase() == TempoAuto.Phase.POST_BLOCKING) {
                    auto.coordination().drainPendingBlockingCommands();
                    auto.coordination().notifyBlockingDone(t);
                }
                t += 0.02;
            }
            // Off-path pose: with PID active the command corrects toward the path.
            CorePose off = new CorePose(3.0, 10.5, 0.0);
            CoreSpeeds withPid = auto.tick(off, t + 0.2);
            auto.applyGains(new FollowerGains(0, 0, 0, 0, 0, 0));
            CoreSpeeds withoutPid = auto.tick(off, t + 0.22);
            assertTrue(Math.abs(withPid.vyMps() - withoutPid.vyMps()) > 1e-6,
                "zeroing the PID live must change the correction ("
                    + withPid.vyMps() + " vs " + withoutPid.vyMps() + ")");
        }
    }

    @Test
    void aShovedAutoReportsItsReplans() {
        try (TempoAuto auto = Composer.startAt(wpiPose(2.0, 10.0, 0.0))
                .originAlliance(Alliance.NEUTRAL)
                .to(new Point2d(10.0, 10.0))
                .build()) {
            CorePose pose = new CorePose(2.0, 10.0, 0.0);
            double t = 0.0;
            for (int i = 0; i < 50 && auto.phase() != TempoAuto.Phase.DRIVING; i++) {
                auto.tick(pose, t);
                if (auto.phase() == TempoAuto.Phase.PRE_BLOCKING
                        || auto.phase() == TempoAuto.Phase.POST_BLOCKING) {
                    auto.coordination().drainPendingBlockingCommands();
                    auto.coordination().notifyBlockingDone(t);
                }
                t += 0.02;
            }
            assertEquals(TempoAuto.Phase.DRIVING, auto.phase());
            assertEquals(0, auto.replans(), "no replan before any drift");
            assertTrue(auto.lastReplanAt().isEmpty());

            // Drive a few ticks on the path, then displace the robot well off it and
            // keep ticking past the rate limit so a replan triggers.
            for (int i = 0; i < 10; i++) {
                CoreSpeeds cmd = auto.tick(pose, t);
                pose = new CorePose(pose.xM() + cmd.vxMps() * 0.02,
                    pose.yM() + cmd.vyMps() * 0.02, pose.headingRad());
                t += 0.02;
            }
            pose = new CorePose(pose.xM(), pose.yM() + 2.0, pose.headingRad()); // the shove
            for (int i = 0; i < 30; i++) {
                CoreSpeeds cmd = auto.tick(pose, t);
                pose = new CorePose(pose.xM() + cmd.vxMps() * 0.02,
                    pose.yM() + cmd.vyMps() * 0.02, pose.headingRad());
                t += 0.02;
            }

            assertTrue(auto.replans() >= 1, "a 2 m shove must trigger a replan");
            assertTrue(auto.lastReplanAt().isPresent());
            assertFalse(auto.replanFailed(), "a successful replan must not latch the failure flag");
        }
    }
}
