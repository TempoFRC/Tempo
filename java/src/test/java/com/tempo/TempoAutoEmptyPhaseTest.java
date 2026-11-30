package com.tempo;

import com.tempo.config.TestConfigs;
import static com.tempo.TestPoses.wpiPose;

import com.tempo.internal.CorePose;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import com.tempo.sim.SimRun;
import java.nio.file.Path;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * empty blocking phases do not exist: a phase with no commands to await advances
 * inside the same tick. A hookless segment boundary therefore costs no 20 ms loop
 * cycles commanding zero speeds, so a flow-through junction carries velocity across
 * the boundary instead of ordering a stop in the middle of the carry.
 */
class TempoAutoEmptyPhaseTest {

    private static final Path PACK_PATH = Path.of("../tests/fixtures/planning/fields/rebuilt2026Legacy.toml");

    @BeforeEach
    void setUp() {
        Tempo.resetForTesting();
        Tempo.configureForTesting(TestConfigs.exact(
            ReplanSettings.defaults(),
            TrajectoryConstraints.defaults(),
            FollowerGains.defaults(),
            RobotFootprint.circle(0.46)), PACK_PATH);
    }

    @AfterEach
    void tearDown() {
        Tempo.resetForTesting();
    }

    @Test
    void hooklessRouteEntersDrivingOnTheFirstTick() {
        Composer route = Composer.startAt(wpiPose(1.5, 6.5, 0))
            .originAlliance(Alliance.BLUE)
            .to(2.5, 4.0);
        TempoAuto auto = com.tempo.internal.ComposerAccess.newRuntime(route);
        try {
            auto.tick(new CorePose(1.5, 6.5, 0), 0.0);
            assertEquals(TempoAuto.Phase.DRIVING, auto.phase(),
                "an empty PRE_BLOCKING phase must not survive the tick");
        } finally {
            auto.close();
        }
    }

    @Test
    void aRunBeforeStillHoldsTheLegForTheWrapper() {
        Composer route = Composer.startAt(wpiPose(1.5, 6.5, 0))
            .originAlliance(Alliance.BLUE);
        route.to(2.5, 4.0)
            .runBefore(edu.wpi.first.wpilibj2.command.Commands.none());
        TempoAuto auto = com.tempo.internal.ComposerAccess.newRuntime(route);
        try {
            auto.tick(new CorePose(1.5, 6.5, 0), 0.0);
            assertEquals(TempoAuto.Phase.PRE_BLOCKING, auto.phase(),
                "a phase with real commands still waits on the wrapper seam");
        } finally {
            auto.close();
        }
    }

    @Test
    void flowThroughBoundaryNeverCommandsAZeroTick() {
        // Different speeds prevent merging, so the boundary is a segment handoff
        // that carries velocity through a THROUGH junction.
        Composer route = Composer.startAt(wpiPose(1.5, 6.5, 0))
            .originAlliance(Alliance.BLUE)
            .speed(Speed.FULL).to(2.5, 4.0)
            .speed(Speed.CAREFUL).to(2.5, 1.5);
        List<SimRun.Frame> frames = SimRun.of(route).go().frames();

        // Exact-zero commands are legal only while starting from rest and on
        // the final completion tick; a blocked boundary would add more.
        int zeroFrames = 0;
        for (SimRun.Frame f : frames) {
            double norm = Math.abs(f.command().vxMetersPerSecond)
                + Math.abs(f.command().vyMetersPerSecond)
                + Math.abs(f.command().omegaRadiansPerSecond);
            if (norm == 0.0) {
                zeroFrames++;
            }
        }
        assertTrue(zeroFrames <= 2,
            "expected at most rest-start and completion zeros, saw " + zeroFrames);
    }
}
