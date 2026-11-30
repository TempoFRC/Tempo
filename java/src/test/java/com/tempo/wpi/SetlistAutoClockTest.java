package com.tempo.wpi;

import com.tempo.config.TestConfigs;
import static com.tempo.TestPoses.wpiPose;




import static org.junit.jupiter.api.Assertions.*;

import com.tempo.Alliance;
import com.tempo.Composer;
import com.tempo.Condition;
import com.tempo.FollowerGains;
import com.tempo.ReplanSettings;
import com.tempo.Tempo;
import com.tempo.TrajectoryConstraints;
import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import edu.wpi.first.wpilibj2.command.Command;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/** one auto clock: every route in a Setlist counts {@code Condition.matchTime} from its start. */
class SetlistAutoClockTest {
    private static final String PACK = """
        [meta]
        name = "AutoClock"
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

    /** records the harness clock the first time it starts. */
    private final class Moment extends Command {
        double at = Double.NaN;
        @Override public void initialize() {
            if (Double.isNaN(at)) at = harness.t;
        }
        @Override public boolean isFinished() { return true; }
    }

    private static Composer first() {
        return Composer.startAt(wpiPose(2, 2, 0)).resetOdometry(true)
            .to(new edu.wpi.first.math.geometry.Translation2d(4, 2));
    }

    /** how long the first route takes, measured on its own. */
    private double firstRouteSeconds() {
        Setlist alone = Setlist.named("measure").drive(first());
        Setlist.CompiledRoutes compiled = alone.compiledRoutesForTesting();
        double start = harness.t;
        compiled.run().markStart(start);
        assertTrue(harness.runStep(compiled, 0, 20.0));
        double seconds = harness.t - start;
        harness.ticks.clear();
        return seconds;
    }

    private static Composer second(Moment passed, Moment ahead, double aheadS) {
        return Composer.startAt(wpiPose(4, 2, 0))
            .to(new edu.wpi.first.math.geometry.Translation2d(10, 2))
            .run(Condition.matchTime(edu.wpi.first.units.Units.Seconds.of(0.5)), passed)
            .run(Condition.matchTime(edu.wpi.first.units.Units.Seconds.of(aheadS)), ahead);
    }

    @Test
    void matchTimeOnASecondRouteCountsFromTheAutoStart() {
        double firstS = firstRouteSeconds();
        Moment passed = new Moment();
        Moment ahead = new Moment();
        Setlist auto = Setlist.named("two routes")
            .drive(first()).drive(second(passed, ahead, firstS + 1.0));
        assertMomentsOnTheAutoClock(auto, passed, ahead, firstS);
    }

    @Test
    void matchTimeInsideANestedSetlistCountsFromTheOuterAutoStart() {
        double firstS = firstRouteSeconds();
        Moment passed = new Moment();
        Moment ahead = new Moment();
        Setlist nested = Setlist.named("nested").drive(second(passed, ahead, firstS + 1.0));
        Setlist auto = Setlist.named("outer").drive(first()).then(nested);
        assertMomentsOnTheAutoClock(auto, passed, ahead, firstS);
    }

    private void assertMomentsOnTheAutoClock(Setlist auto, Moment passed, Moment ahead,
            double firstS) {
        double autoStart = harness.t;
        Setlist.CompiledRoutes compiled = harness.runSteps(auto, 20.0);
        assertEquals(autoStart, compiled.run().startS());
        double secondStart = harness.ticks.get(harness.routeStart(1)).t();
        // 0.5 s into the auto had passed before the second route began: it fires on the
        // route's first tick instead of half a second into the route.
        assertFalse(Double.isNaN(passed.at), "the passed moment never fired");
        assertTrue(passed.at - secondStart <= SetlistHarness.DT + 1e-9,
            "fired " + (passed.at - secondStart) + " s into the second route");
        // a second after the first route's length is a second into the auto's second route.
        assertFalse(Double.isNaN(ahead.at), "the moment ahead never fired");
        double elapsed = ahead.at - autoStart;
        assertTrue(elapsed >= firstS + 1.0 - 1e-9 && elapsed <= firstS + 1.0 + 3 * SetlistHarness.DT,
            "fired " + elapsed + " s into the auto; expected " + (firstS + 1.0));
    }

    @Test
    void aRouteRunOnItsOwnCountsFromItsOwnStart() {
        Moment half = new Moment();
        Composer route = Composer.startAt(wpiPose(2, 2, 0)).resetOdometry(true)
            .to(new edu.wpi.first.math.geometry.Translation2d(8, 2))
            .run(Condition.matchTime(edu.wpi.first.units.Units.Seconds.of(0.5)), half);
        Command command = Setlist.named("alone").drive(route).command();
        double start = harness.t;
        assertTrue(harness.run(command, 20.0));
        assertFalse(Double.isNaN(half.at));
        assertEquals(0.5, half.at - start, SetlistHarness.DT + 1e-9);
    }

    /**
     * the pose getter has no pose from {@code lostFromS} to {@code lostUntilS} after the
     * route's first loop: matchTime(2) fires 2 s after that loop, and every loop without a
     * pose commands a stop.
     */
    private void assertMatchTimeThroughAPoseLoss(double lostFromS, double lostUntilS) {
        Moment moment = new Moment();
        Composer route = Composer.startAt(wpiPose(2, 2, 0)).resetOdometry(true)
            .to(new edu.wpi.first.math.geometry.Translation2d(8, 2))
            .run(Condition.matchTime(edu.wpi.first.units.Units.Seconds.of(2.0)), moment);
        Command command = Setlist.named("lost").drive(route).command();
        double start = harness.t;
        harness.poseLost = time ->
            time - start >= lostFromS - 1e-9 && time - start < lostUntilS - 1e-9;
        assertTrue(harness.run(command, 20.0));
        assertFalse(Double.isNaN(moment.at), "the matchTime moment never fired");
        assertEquals(2.0, moment.at - start, SetlistHarness.DT + 1e-9);
        double lastSpeed = 0.0;
        double lastTurn = 0.0;
        for (SetlistHarness.Tick tick : harness.ticks) {
            double speed = Math.hypot(tick.speeds().vxMetersPerSecond,
                tick.speeds().vyMetersPerSecond);
            double turn = Math.abs(tick.speeds().omegaRadiansPerSecond);
            if (harness.poseLost.test(tick.t())) {
                assertTrue(speed <= lastSpeed + 1e-12 && turn <= lastTurn + 1e-12,
                    "sped up without a pose at " + tick.t());
            }
            lastSpeed = speed;
            lastTurn = turn;
        }
    }

    @Test
    void matchTimeCountsFromTheAutoStartWhenThePoseIsMissingAtTheStart() {
        assertMatchTimeThroughAPoseLoss(0.0, 3.0);
    }

    @Test
    void matchTimeFiresOnTimeWhileThePoseIsLost() {
        assertMatchTimeThroughAPoseLoss(1.0, 5.0);
    }

    @Test
    void aMomentThatPassedBeforeTheRouteStartedFiresOnItsFirstTick() {
        Moment late = new Moment();
        Composer route = Composer.startAt(wpiPose(2, 2, 0)).resetOdometry(true)
            .to(new edu.wpi.first.math.geometry.Translation2d(8, 2))
            .run(Condition.matchTime(edu.wpi.first.units.Units.Seconds.of(1.0)), late);
        Setlist auto = Setlist.named("started early").drive(route);
        Setlist.CompiledRoutes compiled = auto.compiledRoutesForTesting();
        // the auto has already run two seconds of earlier steps.
        compiled.run().markStart(harness.t - 2.0);
        double routeStart = harness.t;
        assertTrue(harness.runStep(compiled, 0, 20.0));
        assertEquals(routeStart, late.at, 1e-9, "a moment already passed fires on the first tick");
    }
}
