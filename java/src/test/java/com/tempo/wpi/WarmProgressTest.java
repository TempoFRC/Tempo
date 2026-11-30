package com.tempo.wpi;

import com.tempo.config.TestConfigs;
import static com.tempo.testcommands.TestCommands.*;

import static com.tempo.TestPoses.wpiPose;





import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.tempo.Alliance;
import com.tempo.Arrival;
import com.tempo.Composer;
import com.tempo.FollowerGains;
import com.tempo.ReplanSettings;
import com.tempo.Tempo;
import com.tempo.TempoAuto;
import com.tempo.TrajectoryConstraints;
import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import com.tempo.internal.ComposerAccess;
import edu.wpi.first.wpilibj2.command.Command;
import java.nio.file.Files;
import java.nio.file.Path;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/**
 * a warm-up plans every leg of a route whose start the route fixes while the robot is disabled,
 * and says how far that has got ({@link Warmable#warmProgress()}). A command robot code stops
 * warming drops what its warm-up built once other commands have been warmed on 50 more disabled
 * loops, and builds it again when it is warmed again; commands warmed together keep theirs, and
 * an auto that starts drops the others' warm-ups.
 */
class WarmProgressTest {
    @TempDir Path scratch;
    private SetlistHarness harness;

    @BeforeEach
    void setUp() throws Exception {
        Path pack = scratch.resolve("pack.toml");
        Files.writeString(pack, """
            [meta]
            name = "WarmProgress"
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
            """);
        Tempo.configureForTesting(TestConfigs.exact(ReplanSettings.defaults(),
            TrajectoryConstraints.defaults(), FollowerGains.defaults(),
            RobotFootprint.circle(0.2)), pack);
        com.tempo.internal.LiveAlliance.sourceForTesting(() -> Alliance.BLUE);
        harness = new SetlistHarness();
        WarmSelection.resetForTesting();
    }

    @AfterEach
    void tearDown() {
        harness.close();
        Tempo.resetForTesting();
    }

    /**
     * three legs, each stopping at its end, from the route's authored start: three planning
     * units, where legs driven through would share one plan.
     */
    private static Composer threeLegs() {
        return Composer.startAt(wpiPose(2, 2, 0)).originAlliance(Alliance.BLUE)
            .resetOdometry(true).arrival(Arrival.STOP).to(6.0, 2.0).to(6.0, 6.0).to(2.0, 6.0);
    }

    private RouteCommand command(Composer route, RouteCommand.ResetPolicy policy) {
        return new RouteCommand(harness.drive,
            () -> harness.pose(),
            reset -> harness.place(reset), harness::command,
            () -> ComposerAccess.newRuntime(route),
            policy, () -> harness.t, harness.scheduler.neutral());
    }

    /** warm {@code command} as robot code does and let the build land. */
    private static void warm(RouteCommand command) {
        command.warmup();
        command.settleWarmupForTesting();
        command.warmup();
    }

    private static volatile WarmProgress observedProgress;

    private static void assertSteadyWarmupAllocation(Warmable command) {
        com.sun.management.ThreadMXBean threads = (com.sun.management.ThreadMXBean)
            java.lang.management.ManagementFactory.getThreadMXBean();
        for (int i = 0; i < 20_000; i++) {
            command.warmup();
            observedProgress = command.warmProgress();
        }
        long before = threads.getCurrentThreadAllocatedBytes();
        for (int i = 0; i < 10_000; i++) {
            command.warmup();
            observedProgress = command.warmProgress();
        }
        long bytes = threads.getCurrentThreadAllocatedBytes() - before;
        assertTrue(bytes < 1024, "steady warm-up allocated " + bytes + " bytes");
    }

    @Test
    void thePrePlanConsumerHearsEachChangeOnceUntilTheAutoIsReady() {
        java.util.List<com.tempo.logging.TempoPrePlan> heard = new java.util.ArrayList<>();
        com.tempo.logging.TempoLogging.prePlan(heard::add).apply();
        RouteLog.resetForTesting();
        RouteCommand command = command(threeLegs(), RouteCommand.ResetPolicy.AUTHORED);
        command.setName("Three legs");
        warm(command);
        for (int i = 0; i < 5; i++) {
            command.warmup();
        }
        assertFalse(heard.isEmpty());
        com.tempo.logging.TempoPrePlan last = heard.get(heard.size() - 1);
        assertEquals(new com.tempo.logging.TempoPrePlan("Three legs", true, 3, 3), last);
        for (int i = 1; i < heard.size(); i++) {
            assertFalse(heard.get(i).equals(heard.get(i - 1)), "each change is heard once");
        }
    }

    @Test
    void steadyRouteWarmupAndProgressAllocateNothing() {
        RouteCommand command = command(threeLegs(), RouteCommand.ResetPolicy.AUTHORED);
        warm(command);
        assertSteadyWarmupAllocation(command);
        assertEquals(new WarmProgress(3, 3, true), observedProgress);
    }

    @Test
    void progressSnapshotsRemainIndependentAcrossEverySmallCountAndReadinessChange() {
        WarmProgress previous = WarmProgress.NOT_WARMED;
        for (int asked = 0; asked <= 8; asked++) {
            for (int landed = 0; landed <= asked; landed++) {
                for (boolean ready : new boolean[] {false, true}) {
                    WarmProgress snapshot = new WarmProgress(previous.plansLanded(),
                        previous.plansAsked(), previous.ready());
                    WarmProgress next = WarmProgress.reuse(previous, landed, asked, ready);
                    assertEquals(snapshot, previous);
                    assertEquals(new WarmProgress(landed, asked, ready), next);
                    previous = next;
                }
            }
        }
    }

    @Test
    void a_route_from_its_authored_start_plans_every_leg_while_disabled() {
        RouteCommand command = command(threeLegs(), RouteCommand.ResetPolicy.AUTHORED);
        assertEquals(WarmProgress.NOT_WARMED, command.warmProgress());
        warm(command);
        WarmProgress progress = command.warmProgress();
        assertEquals(new WarmProgress(3, 3, true), progress, "the first leg and the two after it");
    }

    /**
     * a later leg whose plan starts where the leg before it ends is asked for once that plan
     * lands: the warm-up robot code runs each disabled loop asks for it, so the route is ready
     * by enable with nothing else reading its progress
     */
    @Test
    void the_warm_up_alone_plans_every_later_leg_by_enable() {
        Composer route = threeLegs();
        // plans made by the workers, as on a robot, rather than in place
        RouteCommand command = new RouteCommand(harness.drive,
            () -> harness.pose(),
            reset -> harness.place(reset), harness::command,
            () -> {
                TempoAuto runtime = ComposerAccess.newRuntime(route);
                ComposerAccess.robotPlanning(runtime, 0.0015);
                return runtime;
            },
            RouteCommand.ResetPolicy.AUTHORED, () -> harness.t, harness.scheduler.neutral());
        warm(command);
        for (int loop = 0; loop < 150; loop++) {
            command.warmup();
            java.util.concurrent.locks.LockSupport.parkNanos(20_000_000L);
        }
        assertEquals(new WarmProgress(3, 3, true), command.warmProgress());
    }

    /** the core plans that leg from the route's start pose, as for a first route */
    @Test
    void a_route_a_run_reaches_after_another_plans_its_first_leg_too() {
        RouteCommand command = command(threeLegs(), RouteCommand.ResetPolicy.FORCE_NO_RESET);
        warm(command);
        assertEquals(new WarmProgress(3, 3, true), command.warmProgress());
    }

    /**
     * a Setlist's warm-up plans its first route's legs and its later route's legs, the first
     * from the route's start pose; its progress sums its routes'. The Setlist is compiled
     * privately, as the warm-up's throwaway one is, so no WPILib command group is made.
     */
    @Test
    void a_setlist_sums_its_routes_and_plans_the_later_route_s_legs() {
        Setlist.Bindings bindings = new Setlist.Bindings(harness.drive,
            () -> harness.pose(),
            reset -> harness.place(reset), harness::command);
        Setlist.Private own = new Setlist.Private(bindings, () -> harness.t, harness.scheduler.neutral(),
            () -> Alliance.BLUE, () -> null);
        Setlist.runPrivately(own, () -> {
            Composer first = threeLegs();
            Composer second = Composer.startAt(wpiPose(2, 6, 0)).originAlliance(Alliance.BLUE)
                .arrival(Arrival.STOP).to(2.0, 9.0).to(6.0, 9.0);
            Command root = Setlist.named("Two").drive(first).drive(second).command();
            Warmable warmable = (Warmable) root;
            warmable.warmup();
            for (RouteCommand route : Setlist.rootRoutesForTesting(lifecycle(root))) {
                route.settleWarmupForTesting();
            }
            warmable.warmup();
            // the first route's three legs, and the later route's two
            assertEquals(new WarmProgress(5, 5, true), warmable.warmProgress());
            assertSteadyWarmupAllocation(warmable);
            assertEquals(new WarmProgress(5, 5, true), observedProgress);
        });
    }

    @Test
    void an_auto_robot_code_stops_warming_drops_its_warm_up_and_builds_it_again() {
        RouteCommand selected = command(threeLegs(), RouteCommand.ResetPolicy.AUTHORED);
        RouteCommand other = command(threeLegs(), RouteCommand.ResetPolicy.AUTHORED);
        warm(selected);
        assertTrue(selected.warmProgress().ready());
        // warmed together on each loop, however long the loops take, both keep what they built
        for (int loop = 0; loop < 200; loop++) {
            selected.warmup();
            other.warmup();
            other.settleWarmupForTesting();
        }
        assertTrue(selected.warmProgress().ready());
        assertTrue(other.warmProgress().ready());
        // the chooser moves to the other auto: the first keeps its warm-up for 50 loops, and
        // drops it as the 51st begins
        for (int loop = 0; loop < WarmSelection.STALE_EPOCHS; loop++) {
            other.warmup();
        }
        assertTrue(selected.warmProgress().ready(), "50 loops unwarmed keep it");
        other.warmup();
        assertEquals(WarmProgress.NOT_WARMED, selected.warmProgress());
        assertTrue(other.warmProgress().ready());
        // and back: the first builds everything again
        warm(selected);
        assertEquals(new WarmProgress(3, 3, true), selected.warmProgress());
    }

    @Test
    void a_command_warmed_once_in_a_loop_is_dropped_only_as_a_loop_ends() {
        RouteCommand first = command(threeLegs(), RouteCommand.ResetPolicy.AUTHORED);
        RouteCommand second = command(threeLegs(), RouteCommand.ResetPolicy.AUTHORED);
        RouteCommand third = command(threeLegs(), RouteCommand.ResetPolicy.AUTHORED);
        warm(third);
        // a loop warms the first and the second; the third, warmed before, is unwarmed since
        for (int loop = 0; loop <= WarmSelection.STALE_EPOCHS; loop++) {
            first.warmup();
            assertTrue(third.warmProgress().ready(), "loop " + loop + " began with it kept");
            second.warmup();
        }
        first.warmup();
        assertEquals(WarmProgress.NOT_WARMED, third.warmProgress(), "dropped as a loop began");
    }

    @Test
    void an_auto_starting_drops_the_warm_up_of_one_robot_code_stopped_warming() {
        RouteCommand starting = command(threeLegs(), RouteCommand.ResetPolicy.AUTHORED);
        RouteCommand other = command(threeLegs(), RouteCommand.ResetPolicy.AUTHORED);
        warm(other);
        assertTrue(other.warmProgress().ready());
        // the chooser moved to the starting auto a few loops before the start
        warm(starting);
        for (int loop = 0; loop < 3; loop++) {
            starting.warmup();
        }
        assertTrue(other.warmProgress().ready(), "not stale yet");
        starting.initialize();
        assertNotNull(starting.auto());
        assertEquals(WarmProgress.NOT_WARMED, other.warmProgress(), "its plans ahead stop");
        starting.end(true);
    }

    /** the route commands of a command group robot code built, each warmed on every loop */
    @Test
    void a_command_starting_keeps_the_warm_ups_of_those_warmed_beside_it() {
        RouteCommand first = command(threeLegs(), RouteCommand.ResetPolicy.AUTHORED);
        RouteCommand second = command(threeLegs(), RouteCommand.ResetPolicy.AUTHORED);
        RouteCommand third = command(threeLegs(), RouteCommand.ResetPolicy.AUTHORED);
        warm(first);
        for (int loop = 0; loop < 3; loop++) {
            first.warmup();
            second.warmup();
            second.settleWarmupForTesting();
            third.warmup();
            third.settleWarmupForTesting();
        }
        assertTrue(second.warmProgress().ready());
        assertTrue(third.warmProgress().ready());
        TempoAuto warmedSecond = second.warmedAutoForTesting();
        first.initialize();
        assertNotNull(first.auto());
        assertTrue(second.warmProgress().ready(), "warmed beside the one that started");
        assertTrue(third.warmProgress().ready());
        first.end(true);
        second.initialize();
        assertSame(warmedSecond, second.auto(), "the second starts on its own warm-up");
        assertTrue(third.warmProgress().ready());
        second.end(true);
    }

    /** a robot that builds a command per run, as for a button press, warms it once and runs it */
    @Test
    void commands_made_warmed_and_run_once_leave_the_record() {
        for (int cycle = 0; cycle < 100; cycle++) {
            RouteCommand fresh = command(threeLegs(), RouteCommand.ResetPolicy.AUTHORED);
            warm(fresh);
            fresh.initialize();
            fresh.end(true);
            assertTrue(WarmSelection.sizeForTesting() <= 1, "cycle " + cycle + " kept "
                + WarmSelection.sizeForTesting() + " commands");
        }
        // one warmed and let go of without a run leaves as it is collected
        java.lang.ref.WeakReference<RouteCommand> released = warmedAndReleased();
        for (int i = 0; i < 50 && released.get() != null; i++) {
            System.gc();
            try {
                Thread.sleep(10);
            } catch (InterruptedException interrupted) {
                Thread.currentThread().interrupt();
            }
        }
        assertEquals(null, released.get(), "the record kept a released command alive");
        RouteCommand next = command(threeLegs(), RouteCommand.ResetPolicy.AUTHORED);
        next.warmup();
        next.initialize();
        next.end(true);
        assertEquals(0, WarmSelection.sizeForTesting());
    }

    private java.lang.ref.WeakReference<RouteCommand> warmedAndReleased() {
        RouteCommand released = command(threeLegs(), RouteCommand.ResetPolicy.AUTHORED);
        warm(released);
        released.discardUpcoming();
        return new java.lang.ref.WeakReference<>(released);
    }

    @Test
    void a_running_auto_keeps_its_runtime_when_another_is_warmed() {
        RouteCommand running = command(threeLegs(), RouteCommand.ResetPolicy.AUTHORED);
        RouteCommand other = command(threeLegs(), RouteCommand.ResetPolicy.AUTHORED);
        warm(running);
        running.initialize();
        assertNotNull(running.auto());
        for (int loop = 0; loop <= 2 * WarmSelection.STALE_EPOCHS; loop++) {
            other.warmup();
        }
        assertNotNull(running.auto(), "a running command keeps its runtime");
        assertFalse(running.warmProgress().ready(), "a running command reports no warm-up");
        running.end(true);
    }
}
