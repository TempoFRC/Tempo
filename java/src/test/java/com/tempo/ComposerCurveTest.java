package com.tempo;

import com.tempo.config.TestConfigs;
import com.tempo.internal.CoreSpeeds;

import com.tempo.internal.CorePose;

import static org.junit.jupiter.api.Assertions.*;

import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import java.nio.file.Files;
import java.nio.file.Path;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

class ComposerCurveTest {
    @TempDir Path directory;

    @AfterEach
    void cleanup() {
        Tempo.resetForTesting();
    }

    @Test
    void mixedCurvesKeepSmoothNeighborsAndCompleteAllLegs() throws Exception {
        Path pack = directory.resolve("open.toml");
        Files.writeString(pack, """
            [meta]
            name = "Mixed curves"
            year = 2026
            version = 1
            [field]
            lengthM = 16
            widthM = 8
            origin = "alwaysBlue"
            symmetry = "none"
            """);
        Tempo.configureForTesting(TestConfigs.exact(
            ReplanSettings.defaults().disabled(), TrajectoryConstraints.defaults(),
            FollowerGains.defaults(), RobotFootprint.circle(0.3)), pack);
        CorePose start = new CorePose(2, 2, 0);
        Composer route = Composer
            .startAt(start)
            .originAlliance(Alliance.BLUE)
            .preplanAhead(0)
            .limits(new TrajectoryConstraints(3, 2, 2, 0, 0))
            .to(6, 2)
            .to(6, 6).curve(CurveStyle.STRAIGHT)
            .to(10, 6).curve(CurveStyle.SMOOTH);
        try (TempoAuto auto = route.build()) {
            auto.warm();
            CorePose[] planned = auto.coordination().plannedPoses(2000);
            assertEquals(2000, planned.length);
            double minY = Double.POSITIVE_INFINITY, maxY = Double.NEGATIVE_INFINITY;
            int straightSamples = 0;
            for (CorePose pose : planned) {
                minY = Math.min(minY, pose.yM());
                maxY = Math.max(maxY, pose.yM());
                if (pose.yM() > 2.1 && pose.yM() < 5.9) {
                    assertEquals(6, pose.xM(), 1e-9);
                    straightSamples++;
                }
            }
            assertTrue(minY < 1.9 && maxY > 6.1);
            assertTrue(straightSamples > 100);
            CorePose pose = start;
            for (int i = 0; i < 5000; i++) {
                double now = i * 0.005;
                CoreSpeeds command = auto.tick(pose, now);
                if (auto.isComplete(now)) break;
                double sin = Math.sin(pose.headingRad()), cos = Math.cos(pose.headingRad());
                pose = new CorePose(
                    pose.xM() + (command.vxMps() * cos - command.vyMps() * sin) * 0.005,
                    pose.yM() + (command.vxMps() * sin + command.vyMps() * cos) * 0.005,
                    pose.headingRad() + command.omegaRadPs() * 0.005);
            }
            assertTrue(auto.isComplete(25));
            assertEquals(0, auto.skippedSegments());
            assertEquals(0, auto.missedSegments());
            assertEquals(10, pose.xM(), 0.05);
            assertEquals(6, pose.yM(), 0.05);
        }
    }
}
