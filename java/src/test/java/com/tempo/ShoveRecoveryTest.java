package com.tempo;

import com.tempo.config.TestConfigs;
import com.tempo.internal.CorePose;

import com.tempo.internal.Point2d;

import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import com.tempo.internal.sim.TempoSimulator;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import java.nio.file.Path;

import static org.junit.jupiter.api.Assertions.*;
import com.tempo.internal.HeadingSpec;

/**
 * Replanner shove recovery (Java half). Drives the simulated robot down a
 * straight cross-field run, kicks it 1.2 m sideways mid-run, and asserts the
 * replanner notices, re-routes, and still finishes on target.
 *
 * <p>the scenario constants here are the canonical ones, shared with the Rust
 * core test ({@code rust/core/tests/replanner_shove.rs}) and the
 * Python/C++ wrapper tests; all four run the same numbers.
 */
class ShoveRecoveryTest {

    private static final Path PACK_PATH = Path.of("../tests/fixtures/planning/fields/rebuilt2026Legacy.toml");

    // canonical scenario
    private static final CorePose START = new CorePose(2.0, 5.0, 0.0);
    private static final Point2d END = new Point2d(10.0, 5.0);
    private static final double SHOVE_AT_S = 1.2;
    private static final double SHOVE_DX = 0.0;
    private static final double SHOVE_DY = 1.2;

    @BeforeEach
    void configureTempo() {
        Tempo.configureForTesting(TestConfigs.exact(
            ReplanSettings.defaults(),
            TrajectoryConstraints.defaults(),
            FollowerGains.defaults(),
            RobotFootprint.circle(0.46)), PACK_PATH);
    }

    @AfterEach
    void cleanup() {
        Tempo.resetForTesting();
    }

    @Test
    void replannerRecoversFromMidRunShove() {
        TempoSimulator sim = new TempoSimulator(
            START, END, Alliance.BLUE, (edu.wpi.first.math.geometry.Rotation2d) null, 0.0,
            new TempoSimulator.Shove(SHOVE_AT_S, SHOVE_DX, SHOVE_DY));
        sim.run();

        assertFalse(sim.frames().isEmpty(), "no frames recorded");

        TempoSimulator.Frame last = sim.frames().get(sim.frames().size() - 1);
        assertTrue(last.complete(), "did not complete before the safety cap");
        assertTrue(sim.durationS() < 12.0, "took too long: " + sim.durationS() + "s");

        // the 1.2 m kick registers as a tracking-error spike.
        assertTrue(sim.maxTrackingErrorM() > 0.5,
            "shove never registered (max err " + sim.maxTrackingErrorM() + "m)");

        // the robot re-converges and arrives on target.
        double finalDist = Math.hypot(
            last.actualPose().xM() - END.xM(),
            last.actualPose().yM() - END.yM());
        assertTrue(finalDist < 0.15, "final pose " + finalDist + "m from target");
        assertTrue(last.trackingErrorM() < 0.15,
            "did not re-converge: " + last.trackingErrorM() + "m");
    }
}
