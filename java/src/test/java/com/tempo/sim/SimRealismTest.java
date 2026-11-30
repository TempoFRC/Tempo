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
import java.nio.file.Path;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/** Realism mode: opt-in, seeded-deterministic, and bit-identical to the default when off. */
class SimRealismTest {

    private static final Path PACK_PATH = Path.of("../tests/fixtures/planning/fields/rebuilt2026Legacy.toml");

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

    private static TempoSimulator sim() {
        return new TempoSimulator(new CorePose(2.0, 5.0, 0.0), new Point2d(10.0, 5.0), Alliance.BLUE);
    }

    private static void assertFramesEqual(
            List<TempoSimulator.Frame> a, List<TempoSimulator.Frame> b) {
        assertEquals(a.size(), b.size(), "frame counts differ");
        for (int i = 0; i < a.size(); i++) {
            TempoSimulator.Frame fa = a.get(i);
            TempoSimulator.Frame fb = b.get(i);
            assertEquals(fa.timeS(), fb.timeS(), 0.0, "timeS @" + i);
            assertEquals(fa.actualPose().xM(), fb.actualPose().xM(), 0.0, "x @" + i);
            assertEquals(fa.actualPose().yM(), fb.actualPose().yM(), 0.0, "y @" + i);
            assertEquals(fa.actualPose().headingRad(), fb.actualPose().headingRad(), 0.0, "h @" + i);
            assertEquals(fa.command().vxMps(), fb.command().vxMps(), 0.0, "vx @" + i);
            assertEquals(fa.command().vyMps(), fb.command().vyMps(), 0.0, "vy @" + i);
            assertEquals(fa.command().omegaRadPs(), fb.command().omegaRadPs(), 0.0, "omega @" + i);
            assertEquals(fa.trackingErrorM(), fb.trackingErrorM(), 0.0, "trackErr @" + i);
            assertEquals(fa.complete(), fb.complete(), "complete @" + i);
        }
    }

    @Test
    void noneIsBitIdenticalToDefault() {
        TempoSimulator plain = sim();
        plain.run();
        TempoSimulator none = sim().withRealism(Realism.none());
        none.run();
        assertFramesEqual(plain.frames(), none.frames());
    }

    @Test
    void typicalSeparatesReportedFromTrue() {
        TempoSimulator s = sim().withRealism(Realism.typical());
        s.run();
        double gap = Math.hypot(
            s.truePose().xM() - s.finalPose().xM(),
            s.truePose().yM() - s.finalPose().yM());
        assertTrue(gap > 0.0, "odometry noise produced no reported-vs-true gap");
    }

    @Test
    void sameSeedIsDeterministic() {
        TempoSimulator a = sim().withRealism(Realism.typical());
        a.run();
        TempoSimulator b = sim().withRealism(Realism.typical());
        b.run();
        assertFramesEqual(a.frames(), b.frames());
    }

    @Test
    void completesUnderTypicalRealism() {
        TempoSimulator s = sim().withRealism(Realism.typical());
        s.run();
        TempoSimulator.Frame last = s.frames().get(s.frames().size() - 1);
        assertTrue(last.complete(), "did not complete under realism");
        double err = Math.hypot(s.truePose().xM() - 10.0, s.truePose().yM() - 5.0);
        // the follower clamps commanded speed to the path's max_velocity, so PID
        // catch-up cannot exceed the drivetrain max. This synthetic sim's physics
        // free-speed is above the configured max_velocity, so catch-up is bounded and
        // the end error under realism settles around 0.48 m.
        assertTrue(err < 0.55, "true pose ended " + err + " m from target");
    }

    @Test
    void negativeParamsThrow() {
        assertThrows(IllegalArgumentException.class, () -> Realism.none().motorLagTau(-0.1));
        assertThrows(IllegalArgumentException.class, () -> Realism.none().accelLimit(-1.0));
        assertThrows(IllegalArgumentException.class, () -> Realism.none().odometryNoise(-0.01, 0.0));
        assertThrows(IllegalArgumentException.class, () -> Realism.none().loopJitter(-0.001));
    }

    @Test
    void nonFiniteParamsThrow() {
        assertThrows(IllegalArgumentException.class, () -> Realism.none().motorLagTau(Double.NaN));
        assertThrows(
            IllegalArgumentException.class,
            () -> Realism.none().accelLimit(Double.POSITIVE_INFINITY));
        assertThrows(
            IllegalArgumentException.class,
            () -> Realism.none().odometryNoise(0.0, Double.NaN));
    }

    @Test
    void nullRealismThrows() {
        assertThrows(IllegalArgumentException.class, () -> sim().withRealism(null));
    }
}
