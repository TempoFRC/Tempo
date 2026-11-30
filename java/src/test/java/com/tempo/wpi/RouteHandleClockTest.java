package com.tempo.wpi;

import com.tempo.config.TestConfigs;
import static com.tempo.TestPoses.wpiPose;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.tempo.Alliance;
import com.tempo.Composer;
import com.tempo.FollowerGains;
import com.tempo.ReplanSettings;
import com.tempo.RouteHandle;
import com.tempo.Tempo;
import com.tempo.TempoAuto;
import com.tempo.TrajectoryConstraints;
import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.Command;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/**
 * {@link RouteHandle#progress} and {@link RouteHandle#expectedPose} take the robot clock,
 * {@code Timer.getTimestamp()}, which here is the harness clock and starts at 100 s.
 */
class RouteHandleClockTest {
    private static final String PACK = """
        [meta]
        name = "HandleClock"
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

    @TempDir Path tempDirectory;
    private SetlistHarness harness;

    @BeforeEach
    void setUp() throws IOException {
        Path pack = tempDirectory.resolve("pack.toml");
        Files.writeString(pack, PACK);
        Tempo.configureForTesting(TestConfigs.exact(ReplanSettings.defaults(),
            TrajectoryConstraints.defaults(), FollowerGains.defaults(),
            RobotFootprint.circle(0.2)), pack);
        com.tempo.internal.LiveAlliance.sourceForTesting(() -> Alliance.BLUE);
        harness = new SetlistHarness();
    }

    @AfterEach
    void tearDown() {
        harness.close();
        Tempo.resetForTesting();
    }

    private static Composer first() {
        return Composer.startAt(wpiPose(2, 2, 0)).resetOdometry(true)
            .to(new Translation2d(8, 2));
    }

    private static Composer second() {
        return Composer.startAt(wpiPose(8, 2, 0)).to(new Translation2d(8, 8));
    }

    /** what a loop that reads the handle with the robot clock sees while the route drives. */
    private final class Reader implements Runnable {
        final RouteHandle handle;
        final double clockStartS;
        int drivingLoops;
        double worstReferenceGapM;
        double worstElapsedErrorS;

        Reader(RouteHandle handle, double clockStartS) {
            this.handle = handle;
            this.clockStartS = clockStartS;
        }

        @Override public void run() {
            if (handle.phase() != TempoAuto.Phase.DRIVING) {
                return;
            }
            drivingLoops++;
            Pose2d expected = handle.expectedPose(harness.t);
            assertNotNull(expected, "a driving route has a reference pose");
            worstReferenceGapM = Math.max(worstReferenceGapM,
                expected.getTranslation().getDistance(harness.pose().getTranslation()));
            worstElapsedErrorS = Math.max(worstElapsedErrorS,
                Math.abs(handle.progress(harness.t).elapsedS() - (harness.t - clockStartS)));
        }

        void assertReadTheRunningRoute() {
            assertTrue(drivingLoops > 20, "the route drove for " + drivingLoops + " loops");
            // the reference leads the robot by the follower's lag, never by the 6 m the leg
            // is long.
            assertTrue(worstReferenceGapM < 0.5,
                "the reference stood " + worstReferenceGapM + " m from the robot");
            assertTrue(worstElapsedErrorS <= SetlistHarness.DT + 1e-9,
                "the elapsed time was off by " + worstElapsedErrorS + " s");
        }
    }

    @Test
    void aRouteOnItsOwnAnswersOnTheRobotClock() {
        Composer route = first();
        RouteHandle handle = route.handle();
        assertEquals(new TempoAuto.Progress(0, 0, 0.0), handle.progress(harness.t));
        assertNull(handle.expectedPose(harness.t));

        Command command = Setlist.named("alone").drive(route).command();
        Reader reader = new Reader(handle, harness.t);
        assertTrue(harness.run(command, 0, 20.0, reader));
        reader.assertReadTheRunningRoute();

        // between runs the handle answers for the run that ended.
        double endedS = harness.t;
        assertNull(handle.expectedPose(endedS + 5.0));
        assertEquals(1, handle.progress(endedS + 5.0).of());

        // a second run starts its own clock.
        harness.t += 30.0;
        harness.place(wpiPose(2, 2, 0));
        Reader again = new Reader(handle, harness.t);
        assertTrue(harness.run(command, 0, 20.0, again));
        again.assertReadTheRunningRoute();
    }

    @Test
    void aRouteInsideASetlistAnswersOnTheRobotClock() {
        Composer later = second();
        Setlist auto = Setlist.named("two routes").drive(first()).drive(later);
        Setlist.CompiledRoutes compiled = auto.compiledRoutesForTesting();
        double autoStartS = harness.t;
        compiled.run().markStart(autoStartS);
        assertTrue(harness.runStep(compiled, 0, 20.0));

        // the elapsed time of a route inside a Setlist counts from the auto's start.
        Reader reader = new Reader(later.handle(), autoStartS);
        assertTrue(harness.run(compiled.steps().get(1), 1, 20.0, () -> {
            compiled.run().execute();
            reader.run();
        }, false));
        reader.assertReadTheRunningRoute();
    }
}
