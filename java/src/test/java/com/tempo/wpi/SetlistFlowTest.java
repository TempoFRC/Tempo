package com.tempo.wpi;

import com.tempo.config.TestConfigs;
import static com.tempo.TestPoses.wpiPose;
import static com.tempo.testcommands.TestCommands.*;
import static org.junit.jupiter.api.Assertions.*;

import com.tempo.Alliance;
import com.tempo.Arrival;
import com.tempo.Composer;
import com.tempo.FollowerGains;
import com.tempo.ReplanSettings;
import com.tempo.Tempo;
import com.tempo.TrajectoryConstraints;
import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import java.util.TreeMap;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/**
 * a Setlist's routes flow through their joins: a route followed by another ends moving into
 * it, and the next route starts from that motion on the loop the first ends, with no loop
 * commanding zero between them. The join stops where something is authored to happen at rest
 * there. Mirrors the Python {@code test_setlist_flow.py} and the C++ {@code SetlistFlow} tests.
 */
class SetlistFlowTest {
    private static final String PACK = """
        [meta]
        name = "SetlistFlow"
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
            new TrajectoryConstraints(5.0, 6.0, 7.0, 0.0, 0.0), FollowerGains.defaults(),
            RobotFootprint.circle(0.2)), pack);
        com.tempo.internal.LiveAlliance.sourceForTesting(() -> Alliance.BLUE);
        harness = new SetlistHarness();
        com.tempo.TempoAutos.autoRegister(false);
    }

    @AfterEach
    void tearDown() {
        harness.close();
        Tempo.resetForTesting();
    }

    private static Composer route(Pose2d start, Pose2d end) {
        return Composer.startAt(start).to(end);
    }

    private static double speed(ChassisSpeeds speeds) {
        return Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond);
    }

    /** the speeds the routes wrote, as {clock, speed}, in order. */
    private List<double[]> routeWrites() {
        List<double[]> out = new ArrayList<>();
        for (SetlistHarness.Write write : harness.writes) {
            if (write.by().equals("route")) {
                out.add(new double[] {write.t(), speed(write.speeds())});
            }
        }
        return out;
    }

    /** how many route writes each loop had, by clock. */
    private Map<Long, Integer> writesPerLoop() {
        Map<Long, Integer> out = new TreeMap<>();
        for (SetlistHarness.Write write : harness.writes) {
            if (write.by().equals("route")) {
                out.merge(Math.round(write.t() * 1e6), 1, Integer::sum);
            }
        }
        return out;
    }

    /** the route writes made while the robot stood at x within {@code from} to {@code to}. */
    private List<Double> speedsAlong(double from, double to) {
        List<Double> out = new ArrayList<>();
        for (SetlistHarness.Tick tick : harness.ticks) {
            if (tick.pose().getX() > from && tick.pose().getX() < to) {
                out.add(speed(tick.speeds()));
            }
        }
        return out;
    }

    @Test
    void aRouteEndingOnTheNextRoutesStartFlowsThroughTheJoin() {
        Composer first = route(wpiPose(2, 2, 0), wpiPose(5, 2, 0)).resetOdometry(true);
        Composer second = route(wpiPose(5, 2, 0), wpiPose(8, 2.8, 0));
        harness.runTopSteps(Setlist.named("flowing").drive(first).drive(second), 20.0);
        List<Double> around = speedsAlong(4.85, 5.15);
        assertFalse(around.isEmpty(), "the robot never reached the join");
        for (double speed : around) {
            assertTrue(speed > 0.5, "the robot slowed to " + speed + " m/s at the join");
        }
        List<double[]> writes = routeWrites();
        assertEquals(0.0, writes.get(writes.size() - 1)[1], 0.0,
            "the auto's last route ends at rest");
    }

    @Test
    void oneCommandReachesTheDrivetrainOnEachLoopOfTheJoin() {
        Composer first = route(wpiPose(2, 2, 0), wpiPose(5, 2, 0)).resetOdometry(true);
        Composer second = route(wpiPose(5, 2, 0), wpiPose(8, 2.8, 0));
        harness.runTopSteps(Setlist.named("one writer").drive(first).drive(second), 20.0);
        Map<Long, Integer> perLoop = writesPerLoop();
        long last = ((TreeMap<Long, Integer>) perLoop).lastKey();
        // the route that ends hands its loop to the next, which sends that loop's command;
        // only the auto's last loop writes twice, its command and then its stop
        perLoop.forEach((loop, count) -> {
            if (loop != last) {
                assertEquals(1, count, "loop " + loop + ": " + perLoop);
            }
        });
    }

    @Test
    void aDriveToTheNextStartFlowsInAndOut() {
        Composer first = route(wpiPose(2, 2, 0), wpiPose(5, 2, 0)).resetOdometry(true);
        // the next route starts 0.8 m on: a drive to its start comes between
        Composer second = route(wpiPose(5.8, 2, 0), wpiPose(9, 2.8, 0));
        Setlist.CompiledRoutes compiled = harness.runTopSteps(
            Setlist.named("connected").drive(first).drive(second), 20.0);
        assertNotNull(Setlist.lastConnectorForTesting(lifecycle(compiled.steps().get(1))),
            "no drive to the start ran");
        List<Double> moving = speedsAlong(4.7, 6.1);
        assertFalse(moving.isEmpty());
        for (double speed : moving) {
            assertTrue(speed > 0.5, "the robot slowed to " + speed + " m/s on the way");
        }
    }

    @Test
    void aRouteAuthoredToStopAtItsEndStillStops() {
        Composer first = route(wpiPose(2, 2, 0), wpiPose(5, 2, 0)).arrival(Arrival.STOP)
            .resetOdometry(true);
        Composer second = route(wpiPose(5, 2, 0), wpiPose(8, 2.8, 0));
        harness.runTopSteps(Setlist.named("stopped").drive(first).drive(second), 20.0);
        double slowest = speedsAlong(4.9, 5.1).stream().mapToDouble(Double::doubleValue).min()
            .orElseThrow();
        assertTrue(slowest < 0.05, "the robot passed the stop at " + slowest + " m/s");
    }

    @Test
    void aStepBetweenTwoRoutesStopsTheRobotForIt() {
        Composer first = route(wpiPose(2, 2, 0), wpiPose(5, 2, 0)).resetOdometry(true);
        Composer second = route(wpiPose(5, 2, 0), wpiPose(8, 2.8, 0));
        harness.runTopSteps(
            Setlist.named("stand").drive(first).then(new SetlistTest.CountingCommand()).drive(second),
            20.0);
        long zero = routeWrites().stream().filter(write -> write[1] == 0.0).count();
        assertTrue(zero >= 2,
            "the first route stops before the step, and the last at the end: " + zero);
    }

    @Test
    void theNextRoutePlansItsFirstLegBeforeTheJoin() {
        Composer first = route(wpiPose(2, 2, 0), wpiPose(5, 2, 0)).resetOdometry(true);
        Composer second = route(wpiPose(5, 2, 0), wpiPose(8, 2.8, 0));
        Setlist auto = Setlist.named("ahead").drive(first).drive(second);
        Setlist.CompiledRoutes compiled = auto.compiledTopStepsForTesting();
        compiled.run().markStart(harness.t);
        RouteCommand next = (RouteCommand) compiled.routes().get(1);
        assertTrue(harness.runStep(compiled, 0, 20.0));
        double[] asked = next.expectedEntryForTesting();
        assertNotNull(asked, "the next route was never asked to plan ahead");
        // the handoff the first route planned: its end, moving along +x
        assertEquals(5.0, asked[0], 1e-9);
        assertEquals(2.0, asked[1], 1e-9);
        assertTrue(asked[3] > 0.5 && Math.abs(asked[4]) < 1e-6, "moving along +x");
    }

    @Test
    void aHeadingTheNextRouteStartsOffFromStopsTheJoin() {
        Composer first = route(wpiPose(2, 2, 0), wpiPose(5, 2, 0)).resetOdometry(true);
        Composer second = route(wpiPose(5, 2, 1.0), wpiPose(8, 2.8, 1.0));
        Setlist.CompiledRoutes compiled = harness.runTopSteps(
            Setlist.named("turned").drive(first).drive(second), 20.0);
        assertNotNull(Setlist.lastConnectorForTesting(lifecycle(compiled.steps().get(1))),
            "a drive to the start turns the robot");
        double slowest = speedsAlong(4.9, 5.1).stream().mapToDouble(Double::doubleValue).min()
            .orElseThrow();
        assertTrue(slowest < 0.05, "the robot passed the join at " + slowest + " m/s");
        double furthest = harness.ticks.stream().filter(tick -> tick.step() == 0)
            .mapToDouble(tick -> tick.pose().getX()).max().orElseThrow();
        assertTrue(furthest <= 5.05, "the first route ran on to x = " + furthest);
    }

    @Test
    void aHandoverBesideTheNextStartAtSpeedFlowsWithNoDriveToIt() {
        Composer first = route(wpiPose(2, 2, 0), wpiPose(5, 2, 0)).resetOdometry(true);
        // 8 cm across the travel
        Composer second = route(wpiPose(5, 2.08, 0), wpiPose(8, 2.8, 0));
        Setlist.CompiledRoutes compiled = harness.runTopSteps(
            Setlist.named("beside").drive(first).drive(second), 20.0);
        assertNull(Setlist.lastConnectorForTesting(lifecycle(compiled.steps().get(1))),
            "no drive to the start");
        List<Double> around = speedsAlong(4.85, 5.15);
        assertFalse(around.isEmpty());
        for (double speed : around) {
            assertTrue(speed > 0.5, "the robot slowed to " + speed + " m/s at the join");
        }
    }

    @Test
    void aRouteShortOfASlowerNextStartEntersItNoFasterThanItsLimit() {
        Composer first = route(wpiPose(2, 2, 0), wpiPose(4.8, 2, 0)).resetOdometry(true);
        Composer second = Composer.startAt(wpiPose(5, 2, 0)).limits(1.0, 6.0, 7.0)
            .to(wpiPose(8, 2, 0));
        Setlist.CompiledRoutes compiled = harness.runTopSteps(
            Setlist.named("short").drive(first).drive(second), 20.0);
        assertNull(Setlist.lastConnectorForTesting(lifecycle(compiled.steps().get(1))),
            "no drive to the start");
        int start = harness.routeStart(1);
        assertTrue(start > 0);
        assertTrue(speed(harness.ticks.get(start - 1).speeds()) > 0.5, "the join flows");
        for (SetlistHarness.Tick tick : harness.ticks.subList(start, harness.ticks.size())) {
            assertTrue(speed(tick.speeds()) <= 1.0 + 1e-6,
                "the next route ran at " + speed(tick.speeds()) + " m/s");
        }
    }

    @Test
    void aRoutesFinallyDoRunsBeforeTheNextRoutesFirstCommand() {
        Composer first = route(wpiPose(2, 2, 0), wpiPose(5, 2, 0)).resetOdometry(true)
            .finallyDo(() -> harness.command(new ChassisSpeeds()));
        Composer second = route(wpiPose(5, 2, 0), wpiPose(8, 2.8, 0));
        harness.runTopSteps(Setlist.named("finally").drive(first).drive(second), 20.0);
        int finallyAt = -1;
        for (int i = 0; i < harness.writes.size(); i++) {
            if (harness.writes.get(i).by().equals("command")) {
                finallyAt = i;
            }
        }
        assertTrue(finallyAt >= 0, "the first route's finallyDo ran");
        SetlistHarness.Write after = harness.writes.get(finallyAt + 1);
        assertEquals("route", after.by(), "the next route writes after it");
        assertEquals(harness.writes.get(finallyAt).t(), after.t(), 1e-9,
            "on the same loop, so the route's command is the one that loop sends");
        assertTrue(speed(after.speeds()) > 0.5, "moving on");
    }

    @Test
    void aDriveTheCorePlannedForRunsWhereverTheRobotReads() {
        Composer first = route(wpiPose(2, 2, 0), wpiPose(5, 2, 0)).resetOdometry(true);
        Composer second = route(wpiPose(5.4, 2, 0), wpiPose(8, 2, 0));
        Setlist.CompiledRoutes compiled = Setlist.named("planned connector").drive(first)
            .then(new SetlistTest.CountingCommand()).drive(second).compiledTopStepsForTesting();
        compiled.run().markStart(harness.t);
        assertTrue(harness.runStep(compiled, 0, 20.0));
        assertTrue(harness.runStep(compiled, 1, 20.0));
        // the route before ended moving into a drive to this start, as the core chose
        // (flowed_out's fifth value 0), and the robot reads itself 2 cm short of the start,
        // inside the handover distance
        compiled.run().routeEnded(true, 0.05, 0.05235987755982989,
            new double[] {2.0, 0.0, 0.0, 0.25, 0.0});
        harness.place(wpiPose(5.38, 2, 0));
        assertTrue(harness.runStep(compiled, 2, 20.0));
        assertNotNull(Setlist.lastConnectorForTesting(lifecycle(compiled.steps().get(2))),
            "the drive the core planned the exit for ran");
    }

    @Test
    void aJoinHeldForTheNextRuntimeKeepsTheRobotsMotion() throws Exception {
        com.tempo.internal.Background.loopWaitsForTesting(false);
        try {
            Composer first = route(wpiPose(2, 2, 0), wpiPose(5, 2, 0)).resetOdometry(true);
            // short of x = 8, which is into the blue wall on a pack measured from the field center
            Composer second = route(wpiPose(5, 2, 0), wpiPose(7.4, 2.8, 0));
            Setlist.CompiledRoutes compiled = Setlist.named("held").drive(first).drive(second)
                .compiledTopStepsForTesting();
            compiled.run().markStart(harness.t);
            RouteCommand next = (RouteCommand) compiled.routes().get(1);
            java.util.concurrent.CountDownLatch release = new java.util.concurrent.CountDownLatch(1);
            int[] held = {-1};
            Runnable gate = () -> {
                if (held[0] < 0 && harness.pose().getX() > 4.8) {
                    // the next route's runtime is built again while both helpers stay busy
                    // until the join has waited two loops for it
                    java.util.concurrent.CountDownLatch busy =
                        new java.util.concurrent.CountDownLatch(2);
                    java.util.function.Supplier<Object> occupy = () -> {
                        busy.countDown();
                        try {
                            release.await(10, java.util.concurrent.TimeUnit.SECONDS);
                        } catch (InterruptedException interrupted) {
                            Thread.currentThread().interrupt();
                        }
                        return null;
                    };
                    com.tempo.internal.Background.submitUrgent(occupy);
                    com.tempo.internal.Background.submit(occupy);
                    try {
                        busy.await(10, java.util.concurrent.TimeUnit.SECONDS);
                    } catch (InterruptedException interrupted) {
                        Thread.currentThread().interrupt();
                    }
                    next.discardUpcoming();
                    next.prebuild();
                    held[0] = 0;
                } else if (held[0] >= 0 && joinHolding(next) && ++held[0] == 2) {
                    // released, the build lands on the next loop, the loop waiting for it
                    release.countDown();
                    com.tempo.internal.Background.loopWaitsForTesting(true);
                }
            };
            try {
                for (int i = 0; i < compiled.steps().size(); i++) {
                    assertTrue(harness.run(compiled.steps().get(i), i, 20.0, () -> {
                        compiled.run().execute();
                        gate.run();
                    }, false));
                }
            } finally {
                release.countDown();
            }
            assertTrue(held[0] >= 2, "the join never waited");
            // the join goes on from the robot's slowed motion: it has passed through the start
            // within the handover distance, so no drive to the start is planned from rest
            assertNull(Setlist.lastConnectorForTesting(lifecycle(compiled.steps().get(1))),
                "a drive to the start ran");
            List<Double> around = speedsAlong(4.9, 5.6);
            assertFalse(around.isEmpty());
            for (double speed : around) {
                assertTrue(speed > 0.5, "the robot slowed to " + speed + " m/s: " + around);
            }
        } finally {
            com.tempo.internal.Background.loopWaitsForTesting(null);
        }
    }

    /** whether {@code route}'s join waits for its runtime ({@code joinHolding}). */
    private static boolean joinHolding(RouteCommand route) {
        try {
            java.lang.reflect.Field holding = RouteCommand.class.getDeclaredField("joinHolding");
            holding.setAccessible(true);
            return holding.getBoolean(route);
        } catch (ReflectiveOperationException missing) {
            throw new AssertionError(missing);
        }
    }

    @Test
    void aCancelAfterAStepThatEndsAtOnceReachesTheStepAfterIt() {
        boolean[] started = {false};
        int[] cleaned = {0};
        Composer first = route(wpiPose(2, 2, 0), wpiPose(5, 2, 0)).resetOdometry(true);
        Composer brief = route(wpiPose(5, 2, 0), wpiPose(8, 2, 0));
        Composer last = route(wpiPose(5, 2, 0), wpiPose(8, 2.8, 0))
            .finallyDo(() -> cleaned[0]++);
        Setlist auto = Setlist.named("three").drive(first)
            .drive(brief).endWhen(() -> true)
            .drive(last).runBefore(() -> started[0] = true);
        Command root = exported(auto.rootForTesting(true));
        harness.place(wpiPose(2, 2, 0));
        class Stop extends RuntimeException {}
        try {
            harness.run(root, 0, 20.0, () -> {
                if (started[0]) throw new Stop();
            });
            fail("the last step never started");
        } catch (Stop stop) {
            // the last step has run its first loop: the auto is cancelled here
        }
        root.end(true);
        assertEquals(1, cleaned[0], "the cancel ended the last step");
    }

    /** runs {@code auto}'s whole tree from (2, 2) until it ends. */
    private void runTree(Setlist auto) {
        Command root = exported(auto.rootForTesting(true));
        harness.place(wpiPose(2, 2, 0));
        assertTrue(harness.run(root, 0, 30.0, null), "the auto ran to its end");
    }

    private void assertFlowsThrough(double x) {
        List<Double> around = speedsAlong(x - 0.15, x + 0.15);
        assertFalse(around.isEmpty(), "the robot never reached the join at x = " + x);
        for (double speed : around) {
            assertTrue(speed > 0.5, "the robot slowed to " + speed + " m/s at x = " + x);
        }
    }

    @Test
    void aRouteFlowsIntoTheFirstRouteOfANestedSetlist() {
        Composer first = route(wpiPose(2, 2, 0), wpiPose(5, 2, 0)).resetOdometry(true);
        Setlist nested = new Setlist()
            .drive(route(wpiPose(5, 2, 0), wpiPose(8, 2, 0)))
            .drive(route(wpiPose(8, 2, 0), wpiPose(11, 2.8, 0)));
        runTree(Setlist.named("into nested").drive(first).then(nested));
        assertFlowsThrough(5.0);
        assertFlowsThrough(8.0);
    }

    @Test
    void theLastRouteOfANestedSetlistFlowsIntoTheRouteAfterIt() {
        Setlist nested = new Setlist()
            .drive(route(wpiPose(2, 2, 0), wpiPose(5, 2, 0)).resetOdometry(true))
            .drive(route(wpiPose(5, 2, 0), wpiPose(8, 2, 0)));
        Composer last = route(wpiPose(8, 2, 0), wpiPose(11, 2.8, 0));
        runTree(Setlist.named("out of nested").then(nested).drive(last));
        assertFlowsThrough(5.0);
        assertFlowsThrough(8.0);
    }

    @Test
    void aRouteFlowsIntoASequenceThatStartsOnARoute() {
        Composer first = route(wpiPose(2, 2, 0), wpiPose(5, 2, 0)).resetOdometry(true);
        Composer second = route(wpiPose(5, 2, 0), wpiPose(8, 2.8, 0));
        runTree(Setlist.named("into sequence").drive(first)
            .sequence(second, new SetlistTest.CountingCommand()));
        assertFlowsThrough(5.0);
    }

    @Test
    void aNestedSetlistWhoseFinallyDoRunsAsItEndsStopsBeforeTheRouteAfterIt() {
        Setlist nested = new Setlist()
            .drive(route(wpiPose(2, 2, 0), wpiPose(5, 2, 0)).resetOdometry(true))
            .finallyDo(() -> { });
        Composer last = route(wpiPose(5, 2, 0), wpiPose(8, 2.8, 0));
        runTree(Setlist.named("finally nested").then(nested).drive(last));
        double slowest = speedsAlong(4.9, 5.1).stream().mapToDouble(Double::doubleValue).min()
            .orElseThrow();
        assertTrue(slowest < 0.05, "the robot passed the join at " + slowest + " m/s");
    }

    @Test
    void aCancelReachesARouteANestedSetlistStartedEarly() {
        boolean[] started = {false};
        int[] cleaned = {0};
        Composer first = route(wpiPose(2, 2, 0), wpiPose(5, 2, 0)).resetOdometry(true);
        Composer brief = route(wpiPose(5, 2, 0), wpiPose(8, 2, 0));
        Composer last = route(wpiPose(5, 2, 0), wpiPose(8, 2.8, 0))
            .finallyDo(() -> cleaned[0]++);
        Setlist nested = new Setlist()
            .drive(brief).endWhen(() -> true)
            .drive(last).runBefore(() -> started[0] = true);
        Setlist auto = Setlist.named("nested three").drive(first).then(nested);
        Command root = exported(auto.rootForTesting(true));
        harness.place(wpiPose(2, 2, 0));
        class Stop extends RuntimeException {}
        try {
            harness.run(root, 0, 20.0, () -> {
                if (started[0]) throw new Stop();
            });
            fail("the last step never started");
        } catch (Stop stop) {
            // the last step has run its first loop: the auto is cancelled here
        }
        root.end(true);
        assertEquals(1, cleaned[0], "the cancel ended the last step");
    }

    @Test
    void aNestedSetlistsFinallyDoRunsWhenItsFirstRouteFailsAsTheRouteBeforeStartsIt() {
        int[] cleaned = {0};
        Composer first = route(wpiPose(2, 2, 0), wpiPose(5, 2, 0)).resetOdometry(true);
        Setlist nested = new Setlist()
            .drive(route(wpiPose(5, 2, 0), wpiPose(8, 2.8, 0)))
            .endWhen(() -> { throw new IllegalStateException("endWhen failed"); })
            .finallyDo(() -> cleaned[0]++);
        Command root = exported(Setlist.named("throws nested").drive(first).then(nested)
            .rootForTesting(true));
        harness.place(wpiPose(2, 2, 0));
        assertTrue(harness.run(root, 0, 20.0, null),
            "the failure ended the auto without leaving its command");
        root.end(true);
        assertEquals(1, cleaned[0], "the nested Setlist's finallyDo ran once");
    }

    @Test
    void aCancelReachesTheFirstRouteOfANestedSetlistTheRouteBeforeStarted() {
        boolean[] started = {false};
        int[] cleaned = {0};
        Composer first = route(wpiPose(2, 2, 0), wpiPose(5, 2, 0)).resetOdometry(true);
        Composer brief = route(wpiPose(5, 2, 0), wpiPose(8, 2.8, 0))
            .finallyDo(() -> cleaned[0]++);
        Setlist nested = new Setlist()
            .drive(brief).runBefore(() -> started[0] = true)
            .drive(route(wpiPose(8, 2.8, 0), wpiPose(10, 2.8, 0)));
        Command root = exported(Setlist.named("nested first").drive(first).then(nested)
            .rootForTesting(true));
        harness.place(wpiPose(2, 2, 0));
        class Stop extends RuntimeException {}
        try {
            harness.run(root, 0, 20.0, () -> {
                if (started[0]) throw new Stop();
            });
            fail("the nested Setlist's first route never started");
        } catch (Stop stop) {
            // the route the link started across the nested boundary has run its first loop
        }
        root.end(true);
        assertEquals(1, cleaned[0], "the cancel ended the nested Setlist's first route");
    }

    @Test
    void aFinallyDoTwoNestedSetlistsShareRunsOnceWhenTheFirstRouteFails() {
        List<String> cleaned = new ArrayList<>();
        Composer first = route(wpiPose(2, 2, 0), wpiPose(5, 2, 0)).resetOdometry(true);
        Setlist inner = new Setlist()
            .drive(route(wpiPose(5, 2, 0), wpiPose(8, 2.8, 0)))
            .endWhen(() -> { throw new IllegalStateException("endWhen failed"); })
            .finallyDo(() -> cleaned.add("inner"));
        Setlist outer = new Setlist().then(inner);
        Command root = exported(Setlist.named("shared scope").drive(first).then(outer)
            .rootForTesting(true));
        harness.place(wpiPose(2, 2, 0));
        assertTrue(harness.run(root, 0, 20.0, null),
            "the failure ended the auto without leaving its command");
        root.end(true);
        assertEquals(List.of("inner"), cleaned, "the inner finallyDo ran once");
    }

    @Test
    void aRouteThatFailsAsItStartsRunsItsOwnFinallyDoBeforeItsNestedSetlists() {
        List<String> cleaned = new ArrayList<>();
        Composer first = route(wpiPose(2, 2, 0), wpiPose(5, 2, 0)).resetOdometry(true);
        Composer started = route(wpiPose(5, 2, 0), wpiPose(8, 2.8, 0))
            .finallyDo(() -> cleaned.add("route"));
        Setlist nested = new Setlist()
            .drive(started)
            .runBefore((Runnable) () -> { throw new IllegalStateException("runBefore failed"); })
            .finallyDo(() -> cleaned.add("nested"));
        Command root = exported(Setlist.named("fails starting").drive(first).then(nested)
            .rootForTesting(true));
        harness.place(wpiPose(2, 2, 0));
        assertTrue(harness.run(root, 0, 20.0, null),
            "the failure ended the auto without leaving its command");
        root.end(true);
        assertEquals(List.of("route", "nested"), cleaned);
    }

    @Test
    void aFinallyDoThatThrowsAtAMovingJoinStillStopsTheRobot() {
        Composer first = route(wpiPose(2, 2, 0), wpiPose(5, 2, 0)).resetOdometry(true)
            .finallyDo(() -> { throw new IllegalStateException("finally failed"); });
        Composer second = route(wpiPose(5, 2, 0), wpiPose(8, 2.8, 0));
        Setlist.CompiledRoutes compiled = Setlist.named("throws").drive(first).drive(second)
            .compiledTopStepsForTesting();
        compiled.run().markStart(harness.t);
        assertThrows(IllegalStateException.class,
            () -> harness.runStep(compiled, 0, 20.0));
        assertEquals(0.0, speed(harness.speeds()), 0.0, "the chassis was told to stop");
    }
}
