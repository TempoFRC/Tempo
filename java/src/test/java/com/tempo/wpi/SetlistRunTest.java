package com.tempo.wpi;

import com.tempo.config.TestConfigs;
import static com.tempo.testcommands.TestCommands.*;

import static com.tempo.TestPoses.wpiPose;


import edu.wpi.first.math.geometry.Pose2d;


import static edu.wpi.first.units.Units.Seconds;
import static org.junit.jupiter.api.Assertions.*;

import com.tempo.Alliance;
import com.tempo.Composer;
import com.tempo.Condition;
import com.tempo.FollowerGains;
import com.tempo.ReplanSettings;
import com.tempo.Tempo;
import com.tempo.TempoAuto;
import com.tempo.TrajectoryConstraints;
import com.tempo.internal.CorePose;
import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Subsystem;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Set;
import java.util.concurrent.atomic.AtomicInteger;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/**
 * the commands one run of a path carries, written after {@code drive(path)} or on
 * {@code Step.drive(path)}, and the one branch, {@code when(...).otherwise(...)}. A route or
 * branch that is the only step of a Setlist runs as the root's whole tree; a longer Setlist
 * runs its steps one at a time in one auto run, since this module has no HAL for WPILib's
 * command groups.
 */
class SetlistRunTest {
    private static final String PACK = """
        [meta]
        name = "Runs"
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
    private final Subsystem intake = named("Intake");
    private final Subsystem shooter = named("Shooter");

    /** a command that records its lifecycle against the harness clock and pose. */
    final class Probe extends Command {
        final List<String> events = new ArrayList<>();
        double startedAt = Double.NaN;
        double endedAt = Double.NaN;
        Pose2d startedPose;
        int executes;
        final int finishAfter;
        boolean cancelIncoming;

        Probe(String name, int finishAfter, Subsystem... requirements) {
            this.finishAfter = finishAfter;
            setName(name);
            addRequirements(requirements);
        }
        @Override public void initialize() {
            events.add("initialize");
            executes = 0;
            startedAt = harness.t;
            startedPose = harness.pose();
        }
        @Override public void execute() { executes++; }
        @Override public boolean isFinished() { return finishAfter >= 0 && executes >= finishAfter; }
        @Override public InterruptionBehavior getInterruptionBehavior() {
            return cancelIncoming ? InterruptionBehavior.kCancelIncoming
                : InterruptionBehavior.kCancelSelf;
        }
        @Override public void end(boolean interrupted) {
            events.add(interrupted ? "interrupted" : "finished");
            endedAt = harness.t;
        }
    }

    private static Subsystem named(String name) {
        return new Subsystem() { @Override public String getName() { return name; } };
    }

    @BeforeEach
    void setUp() throws IOException {
        Path pack = tempDirectory.resolve("pack.toml");
        Files.writeString(pack, PACK);
        Tempo.configureForTesting(TestConfigs.exact(ReplanSettings.defaults(),
            TrajectoryConstraints.defaults(), FollowerGains.defaults(),
            RobotFootprint.circle(0.2)), pack);
        com.tempo.internal.LiveAlliance.sourceForTesting(() -> Alliance.BLUE);
        harness = new SetlistHarness();
        // these tests make several Setlists under one name; none is meant as a chooser entry.
        com.tempo.TempoAutos.autoRegister(false);
    }

    @AfterEach
    void tearDown() {
        harness.close();
        Tempo.resetForTesting();
    }

    private static Composer path(Pose2d start, Translation2d... targets) {
        Composer path = Composer.startAt(start).resetOdometry(true);
        for (Translation2d target : targets) path.to(target);
        return path;
    }

    private static Translation2d at(double x, double y) {
        return new Translation2d(x, y);
    }

    @Test
    void aWholeRunRunBeforeHoldsTheDriveUntilItFinishes() {
        Probe before = new Probe("before", 25, intake);
        harness.place(wpiPose(2, 2, 0));
        Command auto = Setlist.named("before").drive(path(wpiPose(2, 2, 0), at(4, 2)))
            .runBefore(before).command();
        assertTrue(harness.run(auto, 20.0));
        assertEquals(List.of("initialize", "finished"), before.events);
        assertEquals(24 * SetlistHarness.DT, before.endedAt - before.startedAt, 1e-9);
        for (SetlistHarness.Tick tick : harness.ticks) {
            if (tick.t() <= before.endedAt + 1e-9) {
                assertEquals(2.0, tick.pose().getX(), 1e-6, "the robot moved during runBefore");
            }
        }
        assertEquals(4.0, harness.pose().getX(), 0.1);
    }

    @Test
    void aWholeRunRunBeforeComesBeforeTheConnectingDrive() {
        Probe before = new Probe("before", 25, intake);
        Setlist auto = Setlist.named("connect")
            .drive(path(wpiPose(2, 2, 0), at(4, 2)))
            .drive(path(wpiPose(4, 4, 0), at(6, 4))).runBefore(before);
        Setlist.CompiledRoutes compiled = harness.runSteps(auto, 20.0);
        assertTrue(Setlist.connectedForTesting(lifecycle(compiled.routes().get(1))));
        boolean connected = false;
        for (SetlistHarness.Tick tick : harness.ticks) {
            if (tick.step() != 1) continue;
            if (tick.connecting()) {
                connected = true;
                assertTrue(tick.t() >= before.endedAt - 1e-9,
                    "the connecting drive started during runBefore");
            }
            if (tick.t() <= before.endedAt + 1e-9) {
                assertEquals(2.0, tick.pose().getY(), 0.05, "the robot left during runBefore");
            }
        }
        assertTrue(connected);
    }

    /**
     * a whole-run window measures the route's own path: it starts once the route drives,
     * after the connecting drive, and ends as the route arrives.
     */
    @Test
    void aWholeRunWindowMeasuresTheRouteNotTheConnectingDrive() {
        Probe spin = new Probe("spin", -1, intake);
        Setlist auto = Setlist.named("during")
            .drive(path(wpiPose(2, 2, 0), at(4, 2)))
            .drive(path(wpiPose(4, 4, 0), at(6, 4), at(8, 4))).run(0, 1, spin);
        harness.runSteps(auto, 20.0);
        assertEquals(List.of("initialize", "interrupted"), spin.events,
            "one run of the window, ended as the route arrived");
        double lastConnecting = Double.NaN;
        for (SetlistHarness.Tick tick : harness.ticks) {
            if (tick.step() == 1 && tick.connecting()) lastConnecting = tick.t();
        }
        assertFalse(Double.isNaN(lastConnecting));
        assertTrue(spin.startedAt > lastConnecting, "the window started on the connecting drive");
        assertEquals(8.0, harness.pose().getX(), 0.1);
        assertTrue(spin.executes > 20);
    }

    @Test
    void aWholeRunRunAfterRunsOnArrivalAndTheAutoWaitsForIt() {
        Probe after = new Probe("after", 25, intake);
        Command auto = Setlist.named("after").drive(path(wpiPose(2, 2, 0), at(4, 2)))
            .runAfter(after).command();
        assertTrue(harness.run(auto, 20.0));
        assertEquals(List.of("initialize", "finished"), after.events);
        assertEquals(4.0, after.startedPose.getX(), 0.1, "runAfter started before arrival");
        assertTrue(harness.t >= after.startedAt + 25 * SetlistHarness.DT - 1e-9);
    }

    private enum DriveFailure { BUILD, TARGET, FAULT_ON_FIRST_TICK, FAULT_PARTWAY }

    @Test
    void aFirstRouteThatFailedSkipsRunAfterAndStartsItsRecoveryOnce() {
        for (DriveFailure failure : DriveFailure.values()) {
            assertFailedDrive(failure, false);
        }
    }

    @Test
    void aLaterRouteThatFailedSkipsRunAfterAndStartsItsRecoveryOnce() {
        for (DriveFailure failure : DriveFailure.values()) {
            assertFailedDrive(failure, true);
        }
    }

    private void assertFailedDrive(DriveFailure failure, boolean later) {
        String name = failure + (later ? " on a later route" : " on the first route");
        Probe recover = new Probe("recover", 1, intake);
        Probe after = new Probe("after", 1, shooter);
        Pose2d start = wpiPose(later ? 4 : 2, 2, 0);
        double targetX = start.getX() + 5.0;
        harness.place(wpiPose(2, 2, 0));
        harness.resets.clear();
        Composer failing = failure == DriveFailure.TARGET
            ? Tempo.to(() -> (Translation2d) null) : path(start, at(targetX, 2));
        Setlist list = Setlist.named(name);
        if (later) list = list.drive(path(wpiPose(2, 2, 0), at(4, 2)));
        Setlist.CompiledRoutes compiled = list.drive(failing).runOnFailure(recover)
            .runAfter(after).compiledRoutesForTesting();
        int index = later ? 1 : 0;
        RouteCommand route = Setlist.routeForTesting(lifecycle(compiled.steps().get(index)));
        boolean robotPlanning = failure == DriveFailure.BUILD;
        if (robotPlanning) {
            com.tempo.internal.Background.loopWaitsForTesting(false);
            route.flowInto(() -> {
                throw new IllegalStateException("no runtime");
            });
        }
        int faultAfter = failure == DriveFailure.FAULT_PARTWAY ? 10 : 0;
        boolean faults = failure == DriveFailure.FAULT_ON_FIRST_TICK
            || failure == DriveFailure.FAULT_PARTWAY;
        int[] driven = {0};
        Runnable everyLoop = () -> {
            compiled.run().execute();
            if (robotPlanning) sleepOneMillisecond();
            TempoAuto running = route.auto();
            if (faults && running != null && driven[0]++ == faultAfter) {
                com.tempo.ComposerTestAccess.faultNextTick(running);
            }
        };
        compiled.run().markStart(harness.t);
        try {
            String console = captureErr(() -> {
                if (later) assertTrue(harness.run(compiled.steps().get(0), 0, 20.0,
                    everyLoopOfFirst(compiled, robotPlanning), false), name);
                assertTrue(harness.run(compiled.steps().get(index), index, 20.0, everyLoop, false),
                    name);
            });
            for (int loop = 0; loop < 10; loop++) compiled.run().execute();
            if (robotPlanning) {
                assertTrue(console.contains("[Tempo] the route's runtime could not be built ("),
                    name + ": " + console);
            }
        } finally {
            com.tempo.internal.Background.loopWaitsForTesting(null);
        }
        assertEquals(List.of("initialize", "finished"), recover.events, name + ": runOnFailure");
        assertEquals(List.of(), after.events, name + ": runAfter");
        assertTrue(harness.pose().getX() < targetX - 0.5, name + ": the drive stopped short");
        assertEquals(0.0, Math.hypot(harness.speeds().vxMetersPerSecond,
            harness.speeds().vyMetersPerSecond), 1e-9, name + ": the run ended at rest");
    }

    private static Runnable everyLoopOfFirst(Setlist.CompiledRoutes compiled, boolean sleeps) {
        return () -> {
            compiled.run().execute();
            if (sleeps) sleepOneMillisecond();
        };
    }

    /** a custom controller whose end() throws. */
    private static final class EndThrows implements com.tempo.PathFollower {
        @Override public edu.wpi.first.math.kinematics.ChassisSpeeds compute(
                com.tempo.ControlContext ctx) {
            return ctx.suggested();
        }

        @Override public void end(boolean interrupted) {
            throw new IllegalStateException("cleanup failure");
        }
    }

    @Test
    void aControllerEndThatThrowsAfterTheLastLegArrivedIsNotAFailedDrive() {
        Probe recover = new Probe("recover", 1, intake);
        Probe legAfter = new Probe("leg after", 1, intake);
        Probe after = new Probe("after", 1, shooter);
        harness.place(wpiPose(2, 2, 0));
        Composer route = Composer.startAt(wpiPose(2, 2, 0)).resetOdometry(true)
            .control(com.tempo.Control.custom(new EndThrows())).to(at(4, 2)).runAfter(legAfter);
        Setlist.CompiledRoutes compiled = Setlist.named("arrived").drive(route)
            .runOnFailure(recover).runAfter(after).compiledRoutesForTesting();
        compiled.run().markStart(harness.t);
        String console = captureErr(() -> assertTrue(harness.runStep(compiled, 0, 20.0)));
        for (int loop = 0; loop < 10; loop++) compiled.run().execute();
        assertEquals(List.of("initialize", "finished"), legAfter.events, console);
        assertEquals(List.of("initialize", "finished"), after.events, console);
        assertEquals(4.0, after.startedPose.getX(), 0.1);
        assertEquals(List.of(), recover.events, console);
        assertEquals(1, console.split("custom controller cleanup failed", -1).length - 1, console);
        assertTrue(console.contains("cleanup failure; the route's last leg had already ended"),
            console);
        assertFalse(console.contains("auto tick failed"), console);
    }

    @Test
    void aLastWaypointOnlyMissedStillRunsItsRunAfter() {
        Probe recover = new Probe("recover", 1, climber());
        Probe legRecover = new Probe("leg recover", 1, named("Arm"));
        Probe legAfter = new Probe("leg after", 1, intake);
        Probe after = new Probe("after", 1, shooter);
        harness.place(wpiPose(2, 2, 0));
        Composer route = Composer.startAt(wpiPose(2, 2, 0)).to(at(4, 2))
            .arriveWithin(edu.wpi.first.units.Units.Meters.of(0.002),
                edu.wpi.first.units.Units.Degrees.of(30))
            .runAfter(legAfter).runOnFailure(legRecover);
        Setlist.CompiledRoutes compiled = Setlist.named("only missed").drive(route)
            .runOnFailure(recover).runAfter(after).compiledRoutesForTesting();
        RouteCommand command = Setlist.routeForTesting(lifecycle(compiled.steps().get(0)));
        harness.reported = truth -> {
            CorePose reference = command.referenceNow();
            return reference == null ? truth
                : wpiPose(reference.xM(), reference.yM() + 0.006, reference.headingRad());
        };
        compiled.run().markStart(harness.t);
        String console = captureErr(() -> assertTrue(harness.runStep(compiled, 0, 30.0)));
        for (int loop = 0; loop < 10; loop++) compiled.run().execute();
        harness.reported = truth -> truth;
        assertEquals(1, command.auto().missedSegments(), console);
        assertEquals(0, command.auto().coordination().failedSegments().length, console);
        assertFalse(command.driveFailed(), console);
        assertEquals(List.of("initialize", "finished"), legAfter.events, console);
        assertEquals(List.of("initialize", "finished"), after.events, console);
        assertEquals(List.of("initialize", "finished"), recover.events,
            "a missed arrival starts the run's runOnFailure");
        assertEquals(List.of(), legRecover.events, "a missed arrival is no failure of the leg");
    }

    @Test
    void aControllerEndOnAMissedLastLegChangesNothing() {
        for (boolean endThrows : new boolean[] {false, true}) {
            Probe recover = new Probe("recover", 1, climber());
            Probe legRecover = new Probe("leg recover", 1, named("Arm"));
            Probe legAfter = new Probe("leg after", 1, intake);
            Probe after = new Probe("after", 1, shooter);
            com.tempo.PathFollower follower = new com.tempo.PathFollower() {
                @Override public edu.wpi.first.math.kinematics.ChassisSpeeds compute(
                        com.tempo.ControlContext ctx) {
                    return ctx.suggested();
                }

                @Override public void end(boolean interrupted) {
                    if (endThrows) throw new IllegalStateException("cleanup failure");
                }
            };
            harness.place(wpiPose(2, 2, 0));
            Composer route = Composer.startAt(wpiPose(2, 2, 0)).resetOdometry(true)
                .control(com.tempo.Control.custom(follower)).to(at(4, 2))
                .runAfter(legAfter).runOnFailure(legRecover);
            Setlist.CompiledRoutes compiled = Setlist.named("missed " + endThrows).drive(route)
                .runOnFailure(recover).runAfter(after).compiledRoutesForTesting();
            RouteCommand command = Setlist.routeForTesting(lifecycle(compiled.steps().get(0)));
            compiled.run().markStart(harness.t);
            String console = captureErr(() -> assertTrue(harness.run(compiled.steps().get(0), 0,
                20.0, () -> {
                    compiled.run().execute();
                    if (command.auto() != null) {
                        com.tempo.ComposerTestAccess.reportLastLegMissed(command.auto());
                    }
                }, false)));
            for (int loop = 0; loop < 10; loop++) compiled.run().execute();
            assertEquals(List.of("initialize", "finished"), legAfter.events, console);
            assertEquals(List.of("initialize", "finished"), after.events, console);
            assertEquals(List.of("initialize", "finished"), recover.events, console);
            assertEquals(List.of(), legRecover.events, console);
            String line = "[Tempo] custom controller cleanup failed: "
                + "java.lang.IllegalStateException: cleanup failure; "
                + "the route's last leg had already ended";
            assertEquals(endThrows ? 1 : 0, console.split(
                java.util.regex.Pattern.quote(line), -1).length - 1, console);
            assertFalse(console.contains("auto tick failed"), console);
        }
    }

    @Test
    void aControllerEndThatThrowsAheadOfAWaitBeforeTheLastLegFailsTheDrive() {
        Probe first = new Probe("first", 1, intake);
        Probe second = new Probe("second", 1, named("Arm"));
        Probe whole = new Probe("whole", 1, climber());
        Probe after = new Probe("after", 1, shooter);
        harness.place(wpiPose(2, 2, 0));
        Composer route = com.tempo.ComposerTestAccess.waitAhead(
            Composer.startAt(wpiPose(2, 2, 0)).resetOdometry(true)
                .control(com.tempo.Control.custom(new EndThrows())).to(at(4, 2))
                .runOnFailure(first), 0.5)
            .to(at(8, 2)).runOnFailure(second);
        Setlist.CompiledRoutes compiled = Setlist.named("wait ahead").drive(route)
            .runOnFailure(whole).runAfter(after).compiledRoutesForTesting();
        compiled.run().markStart(harness.t);
        String console = captureErr(() -> assertTrue(harness.runStep(compiled, 0, 20.0)));
        for (int loop = 0; loop < 10; loop++) compiled.run().execute();
        assertEquals(List.of(), first.events, "a leg that arrived");
        assertEquals(List.of(), second.events, "a leg that never drove");
        assertEquals(List.of("initialize", "finished"), whole.events, console);
        assertEquals(List.of(), after.events, console);
        assertTrue(harness.pose().getX() < 6.0, "the last leg never drove");
        assertTrue(console.contains("; commanding zero and ending this route"), console);
    }

    @Test
    void aControllerEndThatThrowsBeforeTheLastLegFailsTheDrive() {
        Probe first = new Probe("first", 1, intake);
        Probe second = new Probe("second", 1, intake);
        Probe whole = new Probe("whole", 1, climber());
        Probe after = new Probe("after", 1, shooter);
        harness.place(wpiPose(2, 2, 0));
        Composer route = Composer.startAt(wpiPose(2, 2, 0)).resetOdometry(true)
            .control(com.tempo.Control.custom(new EndThrows()))
            .to(at(4, 2)).runOnFailure(first).to(at(8, 2)).runOnFailure(second);
        Setlist.CompiledRoutes compiled = Setlist.named("earlier leg").drive(route)
            .runOnFailure(whole).runAfter(after).compiledRoutesForTesting();
        compiled.run().markStart(harness.t);
        captureErr(() -> assertTrue(harness.runStep(compiled, 0, 20.0)));
        for (int loop = 0; loop < 10; loop++) compiled.run().execute();
        assertEquals(List.of(), first.events, "a leg that arrived");
        assertEquals(List.of(), second.events, "a leg the run never reached");
        assertEquals(List.of("initialize", "finished"), whole.events);
        assertEquals(List.of(), after.events);
    }

    private static Subsystem climber() {
        return named("Climber");
    }

    @Test
    void aTickFaultSaysItEndsThisRouteAndTheAutoGoesOn() {
        Probe recover = new Probe("recover", 1, intake);
        harness.place(wpiPose(2, 2, 0));
        Setlist auto = Setlist.named("fault line").drive(path(wpiPose(2, 2, 0), at(5, 2)))
            .runOnFailure(recover).drive(path(wpiPose(5, 2, 0), at(7, 2)));
        Setlist.CompiledRoutes compiled = auto.compiledRoutesForTesting();
        RouteCommand first = Setlist.routeForTesting(lifecycle(compiled.steps().get(0)));
        compiled.run().markStart(harness.t);
        boolean[] faulted = {false};
        String console = captureErr(() -> {
            assertTrue(harness.run(compiled.steps().get(0), 0, 20.0, () -> {
                compiled.run().execute();
                if (!faulted[0] && first.auto() != null) {
                    faulted[0] = true;
                    com.tempo.ComposerTestAccess.faultNextTick(first.auto());
                }
            }, false));
            assertTrue(harness.runStep(compiled, 1, 20.0));
        });
        assertEquals(1, console.split("; commanding zero and ending this route", -1).length - 1,
            console);
        assertFalse(console.contains("ending the auto"), console);
        assertEquals(List.of("initialize", "finished"), recover.events);
        assertEquals(7.0, harness.pose().getX(), 0.1, "the next step drove");
    }

    @Test
    void aFaultStartsTheRecoveryOfTheLegItStoppedOn() {
        Probe first = new Probe("first", 1, intake);
        Probe second = new Probe("second", 1, intake);
        Probe after = new Probe("after", 1, shooter);
        harness.place(wpiPose(2, 2, 0));
        Composer route = path(wpiPose(2, 2, 0)).to(at(4, 2)).runOnFailure(first)
            .to(at(8, 2)).runOnFailure(second);
        Setlist.CompiledRoutes compiled = Setlist.named("leg fault").drive(route).runAfter(after)
            .compiledRoutesForTesting();
        RouteCommand command = Setlist.routeForTesting(lifecycle(compiled.steps().get(0)));
        compiled.run().markStart(harness.t);
        boolean[] faulted = {false};
        int[] onSecondLeg = {0};
        captureErr(() -> assertTrue(harness.run(compiled.steps().get(0), 0, 20.0, () -> {
            compiled.run().execute();
            TempoAuto running = command.auto();
            if (!faulted[0] && running != null && running.coordination().currentSegment() == 1
                    && running.phase() == TempoAuto.Phase.DRIVING && ++onSecondLeg[0] > 3) {
                faulted[0] = true;
                com.tempo.ComposerTestAccess.faultNextTick(running);
            }
        }, false)));
        for (int loop = 0; loop < 10; loop++) compiled.run().execute();
        assertTrue(faulted[0], "the route drove its second leg");
        assertEquals(List.of(), first.events);
        assertEquals(List.of("initialize", "finished"), second.events);
        assertEquals(List.of(), after.events);
    }

    /** run {@code route} with a tick fault as the core waits ahead of its second leg. */
    private void faultInTheWait(Composer route, Probe whole, Probe after) {
        Setlist.CompiledRoutes compiled = Setlist.named("fault in wait").drive(route)
            .runOnFailure(whole).runAfter(after).compiledRoutesForTesting();
        RouteCommand command = Setlist.routeForTesting(lifecycle(compiled.steps().get(0)));
        compiled.run().markStart(harness.t);
        boolean[] faulted = {false};
        captureErr(() -> assertTrue(harness.run(compiled.steps().get(0), 0, 30.0, () -> {
            compiled.run().execute();
            TempoAuto running = command.auto();
            if (!faulted[0] && running != null
                    && running.phase() == TempoAuto.Phase.WAITING) {
                assertEquals(1, running.coordination().currentSegment(),
                    "the core's index is on the leg after the wait");
                faulted[0] = true;
                com.tempo.ComposerTestAccess.faultNextTick(running);
            }
        }, false)));
        for (int loop = 0; loop < 10; loop++) compiled.run().execute();
        assertTrue(faulted[0], "the run reached the wait");
    }

    @Test
    void aFaultInAWaitAfterAFailedLegStartsNoLegRecoveryAgain() {
        Probe first = new Probe("first", 1, intake);
        Probe second = new Probe("second", 1, named("Arm"));
        Probe whole = new Probe("whole", 1, climber());
        Probe after = new Probe("after", 1, shooter);
        harness.place(wpiPose(2, 2, 0));
        Composer route = com.tempo.ComposerTestAccess.waitAhead(
            Composer.startAt(wpiPose(2, 2, 0)).resetOdometry(true).limits(0.2, 0.5, 1.0)
                .to(at(6, 2)).giveUpAfter(Seconds.of(0.2)).runOnFailure(first), 5.0)
            .to(at(9, 2)).runOnFailure(second);
        faultInTheWait(route, whole, after);
        assertEquals(List.of("initialize", "finished"), first.events, "the leg that failed");
        assertEquals(List.of(), second.events, "a leg that never drove");
        assertEquals(List.of("initialize", "finished"), whole.events);
        assertEquals(List.of(), after.events);
    }

    @Test
    void aFaultInAWaitAfterAnArrivalStartsNoLegRecovery() {
        Probe first = new Probe("first", 1, intake);
        Probe second = new Probe("second", 1, named("Arm"));
        Probe whole = new Probe("whole", 1, climber());
        Probe after = new Probe("after", 1, shooter);
        harness.place(wpiPose(2, 2, 0));
        Composer route = com.tempo.ComposerTestAccess.waitAhead(
            path(wpiPose(2, 2, 0), at(4, 2)).runOnFailure(first), 5.0)
            .to(at(8, 2)).runOnFailure(second);
        faultInTheWait(route, whole, after);
        assertEquals(List.of(), first.events, "a leg that arrived");
        assertEquals(List.of(), second.events, "a leg that never drove");
        assertEquals(List.of("initialize", "finished"), whole.events);
        assertEquals(List.of(), after.events);
        assertEquals(4.0, harness.pose().getX(), 0.15, "the second leg never drove");
    }

    @Test
    void aFaultInTheNextLegsRunBeforeStartsNoLegRecovery() {
        Probe first = new Probe("first", 1, intake);
        Probe second = new Probe("second", 1, named("Arm"));
        Probe holding = new Probe("holding", -1, named("Wrist"));
        Probe whole = new Probe("whole", 1, climber());
        Probe after = new Probe("after", 1, shooter);
        harness.place(wpiPose(2, 2, 0));
        Composer route = path(wpiPose(2, 2, 0), at(4, 2)).runOnFailure(first)
            .to(at(8, 2)).runBefore(holding).runOnFailure(second);
        Setlist.CompiledRoutes compiled = Setlist.named("fault in runBefore").drive(route)
            .runOnFailure(whole).runAfter(after).compiledRoutesForTesting();
        RouteCommand command = Setlist.routeForTesting(lifecycle(compiled.steps().get(0)));
        compiled.run().markStart(harness.t);
        boolean[] faulted = {false};
        captureErr(() -> assertTrue(harness.run(compiled.steps().get(0), 0, 30.0, () -> {
            compiled.run().execute();
            TempoAuto running = command.auto();
            if (!faulted[0] && running != null
                    && running.phase() == TempoAuto.Phase.PRE_BLOCKING
                    && running.coordination().currentSegment() == 1
                    && !holding.events.isEmpty()) {
                faulted[0] = true;
                com.tempo.ComposerTestAccess.faultNextTick(running);
            }
        }, false)));
        for (int loop = 0; loop < 10; loop++) compiled.run().execute();
        assertTrue(faulted[0], "the run reached the second leg's runBefore");
        assertEquals(List.of(), first.events, "a leg that arrived");
        assertEquals(List.of(), second.events, "a leg that never drove");
        assertEquals(List.of("initialize", "finished"), whole.events);
        assertEquals(List.of(), after.events);
    }

    @Test
    void aFaultOnTheFirstTickStartsNoLegRecovery() {
        Probe leg = new Probe("leg", 1, intake);
        Probe whole = new Probe("whole", 1, climber());
        Probe after = new Probe("after", 1, shooter);
        harness.place(wpiPose(2, 2, 0));
        Setlist.CompiledRoutes compiled = Setlist.named("first tick")
            .drive(path(wpiPose(2, 2, 0), at(6, 2)).runOnFailure(leg))
            .runOnFailure(whole).runAfter(after).compiledRoutesForTesting();
        Command step = exported(compiled.steps().get(0));
        RouteCommand route = Setlist.routeForTesting(lifecycle(step));
        compiled.run().markStart(harness.t);
        captureErr(() -> {
            step.initialize();
            com.tempo.ComposerTestAccess.faultNextTick(route.auto());
            for (int loop = 0; loop < 5 && !step.isFinished(); loop++) {
                step.execute();
                compiled.run().execute();
            }
            assertTrue(step.isFinished(), "the fault ended the step");
            step.end(false);
            for (int loop = 0; loop < 10; loop++) compiled.run().execute();
        });
        assertEquals(List.of(), leg.events, "a leg before any successful tick");
        assertEquals(List.of("initialize", "finished"), whole.events);
        assertEquals(List.of(), after.events);
    }

    /** a custom controller whose compute() throws on call {@code throwsOn}, counted from 1. */
    private static final class ComputeThrows implements com.tempo.PathFollower {
        private final int throwsOn;
        private int calls;

        ComputeThrows(int throwsOn) {
            this.throwsOn = throwsOn;
        }

        @Override public edu.wpi.first.math.kinematics.ChassisSpeeds compute(
                com.tempo.ControlContext ctx) {
            if (++calls == throwsOn) throw new IllegalStateException("compute failure");
            return ctx.suggested();
        }
    }

    @Test
    void aFirstComputeThatThrowsCountsAsNeverDroveOnAnyLeg() {
        for (boolean later : new boolean[] {false, true}) {
            Probe first = new Probe("first", 1, intake);
            Probe second = new Probe("second", 1, named("Arm"));
            Probe whole = new Probe("whole", 1, climber());
            Probe after = new Probe("after", 1, shooter);
            harness.place(wpiPose(2, 2, 0));
            Composer route = Composer.startAt(wpiPose(2, 2, 0)).resetOdometry(true);
            if (!later) route.control(com.tempo.Control.custom(new ComputeThrows(1)));
            route.to(at(4, 2)).runOnFailure(first);
            if (later) route.control(com.tempo.Control.custom(new ComputeThrows(1)));
            route.to(at(8, 2)).runOnFailure(second);
            Setlist.CompiledRoutes compiled = Setlist.named("first compute " + later)
                .drive(route).runOnFailure(whole).runAfter(after).compiledRoutesForTesting();
            compiled.run().markStart(harness.t);
            String console = captureErr(() -> assertTrue(harness.runStep(compiled, 0, 20.0)));
            for (int loop = 0; loop < 10; loop++) compiled.run().execute();
            assertTrue(console.contains("compute failure"), console);
            assertEquals(List.of(), first.events, "later " + later);
            assertEquals(List.of(), second.events, "later " + later);
            assertEquals(List.of("initialize", "finished"), whole.events, "later " + later);
            assertEquals(List.of(), after.events, "later " + later);
        }
    }

    @Test
    void aLaterComputeThatThrowsStartsTheDrivingLegsRecoveryOnce() {
        Probe leg = new Probe("leg", 1, intake);
        Probe whole = new Probe("whole", 1, climber());
        Probe after = new Probe("after", 1, shooter);
        harness.place(wpiPose(2, 2, 0));
        Composer route = Composer.startAt(wpiPose(2, 2, 0)).resetOdometry(true)
            .control(com.tempo.Control.custom(new ComputeThrows(5))).to(at(6, 2))
            .runOnFailure(leg);
        Setlist.CompiledRoutes compiled = Setlist.named("later compute").drive(route)
            .runOnFailure(whole).runAfter(after).compiledRoutesForTesting();
        compiled.run().markStart(harness.t);
        captureErr(() -> assertTrue(harness.runStep(compiled, 0, 20.0)));
        for (int loop = 0; loop < 10; loop++) compiled.run().execute();
        assertEquals(List.of("initialize", "finished"), leg.events);
        assertEquals(List.of("initialize", "finished"), whole.events);
        assertEquals(List.of(), after.events);
    }

    @Test
    void aFaultWhileAnArriveWithCommandDrivesStartsThatLegsRecovery() {
        Probe arrival = new Probe("arrival", -1, harness.drive);
        Probe leg = new Probe("leg", 1, intake);
        Probe whole = new Probe("whole", 1, climber());
        Probe after = new Probe("after", 1, shooter);
        harness.place(wpiPose(2, 2, 0));
        Composer route = path(wpiPose(2, 2, 0)).to(at(4, 2)).arriveWith(0, arrival)
            .runOnFailure(leg);
        Setlist.CompiledRoutes compiled = Setlist.named("fault handed off").drive(route)
            .runOnFailure(whole).runAfter(after).compiledRoutesForTesting();
        RouteCommand command = Setlist.routeForTesting(lifecycle(compiled.steps().get(0)));
        compiled.run().markStart(harness.t);
        boolean[] faulted = {false};
        int[] handedOff = {0};
        captureErr(() -> assertTrue(harness.run(compiled.steps().get(0), 0, 20.0, () -> {
            compiled.run().execute();
            TempoAuto running = command.auto();
            if (!faulted[0] && running != null
                    && running.phase() == TempoAuto.Phase.HANDED_OFF && ++handedOff[0] > 3) {
                faulted[0] = true;
                com.tempo.ComposerTestAccess.faultNextTick(running);
            }
        }, false)));
        for (int loop = 0; loop < 10; loop++) compiled.run().execute();
        assertTrue(faulted[0], "the arriveWith command took the leg");
        assertEquals(List.of("initialize", "finished"), leg.events);
        assertEquals(List.of("initialize", "finished"), whole.events);
        assertEquals(List.of(), after.events);
    }

    @Test
    void aFaultInALegsRunAfterStartsNoLegRecovery() {
        Probe holding = new Probe("holding", -1, named("Wrist"));
        Probe first = new Probe("first", 1, intake);
        Probe second = new Probe("second", 1, named("Arm"));
        Probe whole = new Probe("whole", 1, climber());
        Probe after = new Probe("after", 1, shooter);
        harness.place(wpiPose(2, 2, 0));
        Composer route = path(wpiPose(2, 2, 0), at(4, 2)).runAfter(holding).runOnFailure(first)
            .to(at(8, 2)).runOnFailure(second);
        Setlist.CompiledRoutes compiled = Setlist.named("fault in runAfter").drive(route)
            .runOnFailure(whole).runAfter(after).compiledRoutesForTesting();
        RouteCommand command = Setlist.routeForTesting(lifecycle(compiled.steps().get(0)));
        compiled.run().markStart(harness.t);
        boolean[] faulted = {false};
        captureErr(() -> assertTrue(harness.run(compiled.steps().get(0), 0, 20.0, () -> {
            compiled.run().execute();
            TempoAuto running = command.auto();
            if (!faulted[0] && running != null
                    && running.phase() == TempoAuto.Phase.POST_BLOCKING
                    && !holding.events.isEmpty()) {
                faulted[0] = true;
                com.tempo.ComposerTestAccess.faultNextTick(running);
            }
        }, false)));
        for (int loop = 0; loop < 10; loop++) compiled.run().execute();
        assertTrue(faulted[0], "the leg's runAfter ran");
        assertEquals(List.of(), first.events, "a leg that arrived");
        assertEquals(List.of(), second.events, "a leg that never drove");
        assertEquals(List.of("initialize", "finished"), whole.events);
        assertEquals(List.of(), after.events);
    }

    @Test
    void aFaultAsALegFailsStartsItsRecoveryOnce() {
        Probe leg = new Probe("leg", 1, intake);
        Probe whole = new Probe("whole", 1, climber());
        Probe after = new Probe("after", 1, shooter);
        harness.place(wpiPose(2, 2, 0));
        Composer route = Composer.startAt(wpiPose(2, 2, 0)).resetOdometry(true)
            .limits(0.2, 0.5, 1.0).control(com.tempo.Control.custom(new EndThrows()))
            .to(at(6, 2)).giveUpAfter(Seconds.of(0.4)).runOnFailure(leg);
        Setlist.CompiledRoutes compiled = Setlist.named("leg and fault").drive(route)
            .runOnFailure(whole).runAfter(after).compiledRoutesForTesting();
        compiled.run().markStart(harness.t);
        captureErr(() -> assertTrue(harness.runStep(compiled, 0, 20.0)));
        for (int loop = 0; loop < 10; loop++) compiled.run().execute();
        assertEquals(List.of("initialize", "finished"), leg.events);
        assertEquals(List.of("initialize", "finished"), whole.events);
        assertEquals(List.of(), after.events);
    }

    @Test
    void aFaultAfterALegFailedStartsNeitherRecoveryAgain() {
        Probe leg = new Probe("leg", 1, intake);
        Probe whole = new Probe("whole", 1, climber());
        Probe after = new Probe("after", 1, shooter);
        harness.place(wpiPose(2, 2, 0));
        Composer route = Composer.startAt(wpiPose(2, 2, 0)).resetOdometry(true)
            .limits(0.2, 0.5, 1.0).to(at(6, 2)).giveUpAfter(Seconds.of(0.2)).runOnFailure(leg)
            .to(at(9, 2));
        Setlist.CompiledRoutes compiled = Setlist.named("leg then fault").drive(route)
            .runOnFailure(whole).runAfter(after).compiledRoutesForTesting();
        RouteCommand command = Setlist.routeForTesting(lifecycle(compiled.steps().get(0)));
        compiled.run().markStart(harness.t);
        boolean[] faulted = {false};
        int[] sinceRecovery = {0};
        captureErr(() -> assertTrue(harness.run(compiled.steps().get(0), 0, 20.0, () -> {
            compiled.run().execute();
            if (!whole.events.isEmpty() && !faulted[0] && ++sinceRecovery[0] > 5) {
                faulted[0] = true;
                com.tempo.ComposerTestAccess.faultNextTick(command.auto());
            }
        }, false)));
        for (int loop = 0; loop < 10; loop++) compiled.run().execute();
        assertTrue(faulted[0], "the leg's failure started the recovery before the fault");
        assertEquals(List.of("initialize", "finished"), leg.events);
        assertEquals(List.of("initialize", "finished"), whole.events);
        assertEquals(List.of(), after.events);
    }

    @Test
    void aRouteInterruptedAfterAFaultStartsNoRecovery() {
        Probe leg = new Probe("leg", 1, intake);
        Probe whole = new Probe("whole", 1, climber());
        Probe after = new Probe("after", 1, shooter);
        harness.place(wpiPose(2, 2, 0));
        Setlist.CompiledRoutes compiled = Setlist.named("interrupted")
            .drive(path(wpiPose(2, 2, 0), at(6, 2)).runOnFailure(leg))
            .runOnFailure(whole).runAfter(after).compiledRoutesForTesting();
        Command step = exported(compiled.steps().get(0));
        RouteCommand route = Setlist.routeForTesting(lifecycle(step));
        compiled.run().markStart(harness.t);
        captureErr(() -> {
            step.initialize();
            com.tempo.ComposerTestAccess.faultNextTick(route.auto());
            route.execute();
            assertNotNull(route.auto().tickFault(), "the tick faulted");
            step.end(true);
            for (int loop = 0; loop < 10; loop++) compiled.run().execute();
        });
        assertEquals(List.of(), leg.events);
        assertEquals(List.of(), whole.events);
        assertEquals(List.of(), after.events);
    }

    @Test
    void aRouteCommandThatFaultsStartsItsLegsRecoveryOnce() {
        Probe recover = new Probe("recover", 1, intake);
        harness.place(wpiPose(2, 2, 0));
        Composer route = path(wpiPose(2, 2, 0), at(6, 2)).runOnFailure(recover);
        RouteCommand command = new RouteCommand(harness.drive, () -> harness.pose(),
            reset -> harness.place(reset), harness::command,
            () -> com.tempo.internal.ComposerAccess.newRuntime(route),
            RouteCommand.ResetPolicy.AUTHORED, () -> harness.t, harness.scheduler.neutral());
        int[] loops = {0};
        captureErr(() -> {
            assertTrue(harness.run(command, 0, 20.0, () -> {
                if (loops[0]++ == 3) com.tempo.ComposerTestAccess.faultNextTick(command.auto());
            }));
            harness.runScheduled(0.5);
        });
        assertEquals(List.of("initialize", "finished"), recover.events);
    }

    @Test
    void aFaultOnTheConnectingDriveFailsItsRun() {
        Probe recover = new Probe("recover", 1, intake);
        Probe after = new Probe("after", 1, shooter);
        harness.place(wpiPose(2, 2, 0));
        Setlist.CompiledRoutes compiled = Setlist.named("connector fault")
            .drive(path(wpiPose(2, 2, 0), at(4, 2)))
            .drive(path(wpiPose(4, 8, 0), at(8, 8)))
            .runOnFailure(recover).runAfter(after).compiledRoutesForTesting();
        compiled.run().markStart(harness.t);
        assertTrue(harness.runStep(compiled, 0, 20.0));
        Command step = exported(compiled.steps().get(1));
        boolean[] faulted = {false};
        captureErr(() -> assertTrue(harness.run(step, 1, 20.0, () -> {
            compiled.run().execute();
            RouteCommand connector = Setlist.connectorForTesting(lifecycle(step));
            if (!faulted[0] && connector != null && connector.auto() != null) {
                faulted[0] = true;
                com.tempo.ComposerTestAccess.faultNextTick(connector.auto());
            }
        }, false)));
        for (int loop = 0; loop < 10; loop++) compiled.run().execute();
        assertTrue(faulted[0], "the connecting drive ran");
        assertEquals(List.of("initialize", "finished"), recover.events);
        assertEquals(List.of(), after.events);
        assertEquals(null, Setlist.routeForTesting(lifecycle(step)).auto(), "the route drove");
    }

    @Test
    void aRunThatArrivesAfterAFaultedRunStillRunsItsRunAfter() {
        Probe after = new Probe("after", 1, shooter);
        harness.place(wpiPose(2, 2, 0));
        Setlist.CompiledRoutes compiled = Setlist.named("fault then arrive")
            .drive(path(wpiPose(2, 2, 0), at(5, 2))).runAfter(after).compiledRoutesForTesting();
        RouteCommand route = Setlist.routeForTesting(lifecycle(compiled.steps().get(0)));
        boolean[] arm = {true};
        compiled.run().markStart(harness.t);
        captureErr(() -> assertTrue(harness.run(compiled.steps().get(0), 0, 20.0, () -> {
            compiled.run().execute();
            if (arm[0] && route.auto() != null) {
                arm[0] = false;
                com.tempo.ComposerTestAccess.faultNextTick(route.auto());
            }
        }, false)));
        assertEquals(List.of(), after.events, "the faulted run");

        harness.place(wpiPose(2, 2, 0));
        compiled.run().markStart(harness.t);
        assertTrue(harness.runStep(compiled, 0, 20.0));
        assertEquals(List.of("initialize", "finished"), after.events, "the run that arrived");
        assertEquals(5.0, after.startedPose.getX(), 0.1);
    }

    @Test
    void aRouteWhoseSuppliedTargetFailedRunsNoRunAfterAndItsNextRunDoes() {
        Probe recover = new Probe("recover", 1, intake);
        Probe after = new Probe("after", 1, shooter);
        Translation2d[] target = {null};
        harness.place(wpiPose(2, 2, 0));
        Command auto = Setlist.named("no target").drive(Tempo.to(() -> target[0]))
            .runOnFailure(recover).runAfter(after).command();
        captureErr(() -> assertTrue(harness.run(auto, 10.0)));
        assertFalse(recover.events.isEmpty(), "runOnFailure did not start");
        assertEquals(List.of(), after.events, "runAfter ran on a start that failed");

        target[0] = at(4, 2);
        assertTrue(harness.run(auto, 20.0));
        assertEquals(List.of("initialize", "finished"), after.events,
            "a run that drove keeps its runAfter");
        assertEquals(4.0, after.startedPose.getX(), 0.1);
    }

    @Test
    void aThrowingOdometryResetFailsTheDriveAndTheAutoGoesOn() {
        Probe recover = new Probe("recover", 1, intake);
        Probe after = new Probe("after", 1, shooter);
        harness.place(wpiPose(2, 2, 0));
        harness.resetFails = true;
        Setlist auto = Setlist.named("reset throws").drive(path(wpiPose(2, 2, 0), at(4, 2)))
            .runOnFailure(recover).runAfter(after)
            .drive(path(wpiPose(4, 2, 0), at(6, 2)));
        String console = captureErr(() -> harness.runSteps(auto, 20.0));
        harness.resetFails = false;
        assertEquals(1, console.split(
            java.util.regex.Pattern.quote("[Tempo] the route's start failed: the pose reset "
                + "callback threw (the odometry reset failed); the drive fails"), -1).length - 1,
            console);
        assertFalse(console.contains("it threw"), console);
        assertEquals(List.of("initialize", "finished"), recover.events);
        assertEquals(List.of(), after.events, "runAfter ran on a start that threw");
        assertEquals(6.0, harness.pose().getX(), 0.1, "the auto went on");
    }

    @Test
    void aThrowingPoseCallbackFailsAFirstRouteStart() {
        Probe recover = new Probe("recover", 1, intake);
        Probe after = new Probe("after", 1, shooter);
        harness.place(wpiPose(2, 2, 0));
        boolean[] thrown = {false};
        harness.reported = truth -> {
            if (!thrown[0]) {
                thrown[0] = true;
                throw new IllegalStateException("no pose");
            }
            return truth;
        };
        Setlist auto = Setlist.named("pose throws").drive(path(wpiPose(2, 2, 0), at(4, 2)))
            .runOnFailure(recover).runAfter(after)
            .drive(path(wpiPose(4, 2, 0), at(6, 2)));
        String console = captureErr(() -> harness.runSteps(auto, 20.0));
        assertTrue(thrown[0], "the pose callback was asked");
        assertTrue(console.contains("[Tempo] the route's start failed: the pose callback threw "
            + "(no pose); the drive fails"), console);
        assertFalse(console.contains("it threw"), console);
        assertEquals(List.of("initialize", "finished"), recover.events);
        assertEquals(List.of(), after.events);
        assertEquals(6.0, harness.pose().getX(), 0.1, "the auto went on");
    }

    @Test
    void aThrowingPoseCallbackFailsALaterRouteStartAtItsJoin() {
        Probe recover = new Probe("recover", 1, intake);
        Probe after = new Probe("after", 1, shooter);
        harness.place(wpiPose(2, 2, 0));
        Command poseGoes = new edu.wpi.first.wpilibj2.command.InstantCommand(
            () -> harness.reported = truth -> {
                throw new IllegalStateException("no pose");
            });
        Setlist.CompiledRoutes compiled = Setlist.named("join pose")
            .drive(path(wpiPose(2, 2, 0), at(4, 2))).runAfter(poseGoes)
            .drive(path(wpiPose(4, 8, 0), at(8, 8)))
            .runOnFailure(recover).runAfter(after).compiledRoutesForTesting();
        compiled.run().markStart(harness.t);
        String console = captureErr(() -> {
            assertTrue(harness.runStep(compiled, 0, 20.0));
            assertTrue(harness.runStep(compiled, 1, 5.0));
            for (int loop = 0; loop < 10; loop++) compiled.run().execute();
        });
        harness.reported = truth -> truth;
        assertTrue(console.contains("[Tempo] the route's start failed: the pose callback threw "
            + "(no pose); the drive fails"), console);
        assertNull(Setlist.routeForTesting(lifecycle(compiled.steps().get(1))).auto(),
            "the route drove");
        assertEquals(List.of("initialize", "finished"), recover.events);
        assertEquals(List.of(), after.events);
    }

    private static void sleepOneMillisecond() {
        try {
            Thread.sleep(1);
        } catch (InterruptedException interrupted) {
            Thread.currentThread().interrupt();
        }
    }

    @Test
    void aWholeRunEndWhenEndsTheRunEarlyAndItsRunAfterStillRuns() {
        Probe spin = new Probe("spin", -1, intake);
        Probe after = new Probe("after", 1, shooter);
        Command auto = Setlist.named("end early")
            .drive(path(wpiPose(2, 2, 0), at(12, 2)))
            .run(0, 1, spin).endWhen(() -> harness.pose().getX() > 5.0).runAfter(after)
            .command();
        assertTrue(harness.run(auto, 20.0));
        assertTrue(harness.pose().getX() < 7.0, "the run went on to x = " + harness.pose().getX());
        assertEquals(List.of("initialize", "interrupted"), spin.events);
        assertEquals(List.of("initialize", "finished"), after.events);
        assertTrue(after.startedPose.getX() > 5.0);
    }

    static final class SensorUnplugged extends RuntimeException {
        SensorUnplugged() {
            super("beam break read failed");
        }
    }

    /** a check that reads false {@code loops} times and then throws. */
    private static java.util.function.BooleanSupplier failsAfter(int loops) {
        AtomicInteger calls = new AtomicInteger();
        return () -> {
            if (calls.incrementAndGet() > loops) throw new SensorUnplugged();
            return false;
        };
    }

    private void assertEndedAtRest(RouteCommand route, int since) {
        assertTrue(harness.ticks.subList(since, harness.ticks.size()).stream()
            .anyMatch(tick -> tick.speeds().vxMetersPerSecond != 0.0), "it never drove");
        assertEquals(0.0, harness.speeds().vxMetersPerSecond, "the chassis still moves");
        assertEquals(0.0, harness.speeds().vyMetersPerSecond);
        assertEquals(0.0, harness.speeds().omegaRadiansPerSecond);
        assertEquals(TempoAuto.Phase.CANCELLED, route.auto().phase(),
            "the route command did not end");
    }

    /**
     * the run's own endWhen, and a run predicate, are robot code the step checks each loop:
     * when one throws, the step ends its route command, stopping the chassis, and the same
     * error reaches the caller, as a leg's endWhen does inside the route command. Mirrors
     * the Python and C++ run tests.
     */
    private void aWholeRunCheckThatThrowsEndsTheRouteAtRest(boolean endWhen) {
        Probe spin = new Probe("spin", -1, intake);
        Setlist run = Setlist.named("throwing check")
            .drive(path(wpiPose(2, 2, 0), at(12, 2))).run(0, 1, spin);
        if (endWhen) {
            run.endWhen(failsAfter(5));
        } else {
            run.run(Condition.when(failsAfter(5)), new Probe("at", 1));
        }
        Setlist.CompiledRoutes compiled = run.compiledRoutesForTesting();
        Command step = exported(compiled.steps().get(0));
        compiled.run().markStart(harness.t);
        SensorUnplugged thrown = assertThrows(SensorUnplugged.class,
            () -> harness.runStep(compiled, 0, 20.0));
        assertEquals("beam break read failed", thrown.getMessage());
        assertEndedAtRest(Setlist.routeForTesting(lifecycle(step)), 0);
        assertEquals(List.of("initialize", "interrupted"), spin.events);
        assertTrue(step.isFinished());
    }

    @Test
    void aWholeRunEndWhenThatThrowsEndsTheRouteAtRestAndReachesTheCaller() {
        aWholeRunCheckThatThrowsEndsTheRouteAtRest(true);
    }

    @Test
    void aWholeRunTriggerThatThrowsEndsTheRouteAtRestAndReachesTheCaller() {
        aWholeRunCheckThatThrowsEndsTheRouteAtRest(false);
    }

    /**
     * the second route starts away from where the first ends, so its step drives there
     * first; its run's endWhen throwing then ends the connecting drive at rest and discards
     * the route's runtime before the error reaches the caller.
     */
    @Test
    void aWholeRunEndWhenThatThrowsOnTheConnectingDriveStopsIt() {
        Composer first = path(wpiPose(2, 2, 0), at(4, 2));
        Composer second = Composer.startAt(wpiPose(8, 2, 0)).to(at(10, 2));
        Setlist.CompiledRoutes compiled = Setlist.named("throwing connector")
            .drive(first).drive(second).endWhen(failsAfter(5)).compiledRoutesForTesting();
        compiled.run().markStart(harness.t);
        assertTrue(harness.runStep(compiled, 0, 20.0));
        Command step = exported(compiled.steps().get(1));
        int before = harness.ticks.size();
        assertThrows(SensorUnplugged.class, () -> harness.runStep(compiled, 1, 20.0));
        assertTrue(harness.ticks.subList(before, harness.ticks.size()).stream()
            .allMatch(SetlistHarness.Tick::connecting), "the route itself started");
        RouteCommand connector = Setlist.lastConnectorForTesting(lifecycle(step));
        assertNotNull(connector, "the step never connected");
        assertEndedAtRest(connector, before);
        assertNull(Setlist.connectorForTesting(lifecycle(step)));
        assertTrue(step.isFinished());
    }

    @Test
    void aWholeRunGiveUpEndsTheRunAndStartsItsRecovery() {
        Probe recover = new Probe("recover", 5, intake);
        Composer slow = path(wpiPose(2, 2, 0));
        slow.limits(0.2, 0.5, 1.0).to(at(8, 2));
        Command auto = Setlist.named("give up").drive(slow)
            .giveUpAfter(Seconds.of(0.5)).runOnFailure(recover).command();
        double start = harness.t;
        assertTrue(harness.run(auto, 20.0));
        assertEquals(0.5, recover.startedAt - start, 0.1);
        assertTrue(harness.pose().getX() < 3.0);
        // the auto's steps are done; the recovery goes on in its own tail.
        harness.runScheduled(2.0);
        assertEquals(List.of("initialize", "finished"), recover.events);
    }

    @Test
    void aWholeRunRecoveryStartsOnceWhenALegFails() {
        Probe recover = new Probe("recover", 5, intake);
        Composer slow = path(wpiPose(2, 2, 0));
        slow.limits(0.2, 0.5, 1.0).to(at(6, 2)).to(at(6, 2.5));
        Command auto = Setlist.named("leg fails").drive(slow).runOnFailure(recover)
            .at(1).giveUpAfter(Seconds.of(0.4))
            .at(2).giveUpAfter(Seconds.of(0.4))
            .command();
        assertTrue(harness.run(auto, 20.0));
        harness.runScheduled(2.0);
        assertEquals(List.of("initialize", "finished"), recover.events,
            "the whole-run recovery starts once, however many legs fail");
    }

    @Test
    void aLegsRecoveryRunsBesideThePathsOwnOrAlone() {
        Probe pathRecovery = new Probe("path recovery", 5, intake);
        Probe runRecovery = new Probe("run recovery", 5, shooter);
        Composer both = path(wpiPose(2, 2, 0));
        both.limits(0.2, 0.5, 1.0).to(at(6, 2)).giveUpAfter(Seconds.of(0.4))
            .runOnFailure(pathRecovery);
        assertTrue(harness.run(Setlist.named("both").drive(both).at(1).runOnFailure(runRecovery)
            .command(), 20.0));
        harness.runScheduled(2.0);
        assertEquals(List.of("initialize", "finished"), pathRecovery.events);
        assertEquals(List.of("initialize", "finished"), runRecovery.events);

        Probe alone = new Probe("alone", 5, shooter);
        Composer plain = path(wpiPose(2, 2, 0));
        plain.limits(0.2, 0.5, 1.0).to(at(6, 2));
        harness.place(wpiPose(2, 2, 0));
        assertTrue(harness.run(Setlist.named("alone").drive(plain).at(1)
            .giveUpAfter(Seconds.of(0.4)).runOnFailure(alone).command(), 20.0));
        harness.runScheduled(2.0);
        assertEquals(List.of("initialize", "finished"), alone.events);
    }

    @Test
    void aWholeRunRunAtFiresOnTheAutoClockAndOnAPredicate() {
        Probe clocked = new Probe("clocked", 1);
        Probe predicate = new Probe("predicate", 1, intake);
        Command auto = Setlist.named("run at").drive(path(wpiPose(2, 2, 0), at(8, 2)))
            .run(Condition.matchTime(Seconds.of(0.5)), clocked)
            .run(Condition.when(() -> harness.pose().getX() > 3.0), predicate)
            .command();
        double start = harness.t;
        assertTrue(harness.run(auto, 20.0));
        assertEquals(List.of("initialize", "finished"), clocked.events);
        assertEquals(0.5, clocked.startedAt - start, 0.05);
        assertEquals(List.of("initialize", "finished"), predicate.events);
        assertEquals(3.0, predicate.startedPose.getX(), 0.2);
    }

    /** the example from the Setlist reference: whole-run and leg commands on one path. */
    @Test
    void legCommandsRunOnTheirLegAndEndWhenOnALegLetsThePathGoOn() {
        Probe spin = new Probe("spin", -1, intake);
        Probe deploy = new Probe("deploy", 10, shooter);
        Probe spinUp = new Probe("spinUp", 1);
        Probe shoot = new Probe("shoot", 5);
        Composer toNote = path(wpiPose(2, 2, 0), at(4, 2), at(8, 2), at(8, 5));
        Command auto = Setlist.named("legs").drive(toNote)
            .run(0, 1, spin)
            .at(2)
                .runBefore(deploy)
                .run(Condition.progress(0.25), spinUp)
                .endWhen(() -> harness.pose().getX() > 5.5)
            .at(3)
                .runAfter(shoot)
            .command();
        assertTrue(harness.run(auto, 30.0));
        assertEquals(4.0, deploy.startedPose.getX(), 0.15, "leg 2's runBefore runs where leg 2 starts");
        assertEquals(List.of("initialize", "finished"), deploy.events);
        assertEquals(5.0, spinUp.startedPose.getX(), 0.3, "a quarter of the way along leg 2");
        assertEquals(List.of("initialize", "finished"), shoot.events);
        assertEquals(5.0, shoot.startedPose.getY(), 0.1, "leg 3's runAfter runs on its arrival");
        for (SetlistHarness.Tick tick : harness.ticks) {
            if (tick.pose().getY() > 2.3) {
                assertTrue(tick.pose().getX() < 7.5,
                    "leg 2 ran on to x = " + tick.pose().getX() + " after its endWhen");
                break;
            }
        }
        assertEquals(List.of("initialize", "interrupted"), spin.events);
    }

    @Test
    void aRequiredLegTriggerFiresOnItsLegsArrival() {
        Probe late = new Probe("late", 1);
        Command auto = Setlist.named("required").drive(path(wpiPose(2, 2, 0), at(6, 2)))
            .at(1).run(Condition.progress(0.995), late)
            .giveUpAfter(Seconds.of(10))
            .command();
        assertTrue(harness.run(auto, 20.0));
        assertEquals(List.of("initialize", "finished"), late.events);
        // the 5 cm arrival tolerance reaches the end of the path before 99.5% of it.
        assertTrue(late.startedPose.getX() >= 6 - 0.05 - 1e-6);
    }

    @Test
    void aRunsCommandsStayWithThatRunAndNeverChangeThePath() {
        Probe spin = new Probe("spin", -1, intake);
        Composer shared = path(wpiPose(2, 2, 0), at(4, 2));
        Setlist with = Setlist.named("with").drive(shared).at(1).run(0, 1, spin);
        Setlist without = Setlist.named("without").drive(shared);

        assertTrue(with.requirementsForTesting().contains(intake));
        assertFalse(without.requirementsForTesting().contains(intake));
        assertTrue(shared.isFrozen());
        assertTrue(Setlist.routeForTesting(lifecycle(without.compiledTopStepsForTesting().steps().get(0)))
            .getRequirements().stream().noneMatch(intake::equals));

        assertTrue(harness.run(without.command(), 20.0));
        assertTrue(spin.events.isEmpty(), "the other auto ran this run's command");
        harness.place(wpiPose(2, 2, 0));
        assertTrue(harness.run(with.command(), 20.0));
        assertEquals(List.of("initialize", "interrupted"), spin.events);
        harness.place(wpiPose(2, 2, 0));
        assertTrue(harness.run(without.command(), 20.0));
        assertEquals(2, spin.events.size(), "running the other auto again ran this run's command");
    }

    @Test
    void aWholeRunCommandOnTheDrivetrainFailsTheFreezeNamingIt() {
        Probe nudge = new Probe("nudge", 1, harness.drive);
        Setlist auto = Setlist.named("drive hook").drive(path(wpiPose(2, 2, 0), at(4, 2)))
            .run(0, 1, nudge);
        IllegalArgumentException error =
            assertThrows(IllegalArgumentException.class, auto::freezeForTesting);
        assertEquals("[Tempo] run command 'nudge' on the whole drive of the route from"
            + " (2.00, 2.00) requires the drivetrain, which its route already drives",
            error.getMessage());
    }

    @Test
    void aRunsCommandsCountInTheConcurrencyCheck() {
        Probe spin = new Probe("spin", -1, intake);
        Probe stow = new Probe("stow", 1, intake);
        Setlist auto = Setlist.named("conflict").parallel(
            Step.drive(path(wpiPose(2, 2, 0), at(4, 2))).run(0, 1, spin), stow);
        IllegalArgumentException error =
            assertThrows(IllegalArgumentException.class, auto::freezeForTesting);
        assertEquals("concurrent Setlist steps share a requirement: run command 'spin'"
            + " on the whole drive of the route from (2.00, 2.00) and the command 'stow'"
            + " both require"
            + " Intake", error.getMessage());

        Probe grab = new Probe("grab", 1, intake);
        Setlist legs = Setlist.named("leg conflict").deadline(
            Step.drive(path(wpiPose(2, 2, 0), at(4, 2))).at(1).runAfter(grab), stow);
        error = assertThrows(IllegalArgumentException.class, legs::freezeForTesting);
        assertTrue(error.getMessage().startsWith("concurrent Setlist steps share a requirement:"
            + " runAfter command 'grab' on the way to waypoint 1 of the route from (2.00, 2.00)"),
            error.getMessage());
    }

    @Test
    void stepDriveCarriesItsCommandsIntoEveryKindOfGroup() {
        Probe spin = new Probe("spin", -1, intake);
        Probe feed = new Probe("feed", 1, shooter);
        Composer route = path(wpiPose(2, 2, 0), at(4, 2), at(6, 2));
        Setlist auto = Setlist.named("groups")
            .sequence(Step.drive(route).run(0, 1, spin), feed)
            .parallel(Step.drive(route).at(2).run(Condition.progress(0.5), spin), feed)
            .race(Step.drive(route).runAfter(spin), new Probe("wait", 50))
            .deadline(Step.drive(route).at(1).runBefore(spin), feed);
        assertEquals("sequence(sequence(route, command), parallel(route, command),"
            + " race(route, command), deadline(route, command))", auto.shapeForTesting());
        assertEquals(Set.of(harness.drive, intake, shooter), auto.requirementsForTesting());
        List<RouteCommand> routes = auto.compiledComposersForTesting();
        assertEquals(4, routes.size());
        for (RouteCommand command : routes.subList(1, 4)) {
            assertEquals(command == routes.get(1) || command == routes.get(3),
                command.getRequirements().contains(intake),
                "leg commands belong to the route command, whole-run ones to its step");
        }
    }

    @Test
    void aStepDriveIsFixedOncePassedAndCanBePassedAgain() {
        Probe spin = new Probe("spin", -1, intake);
        DriveStep step = Step.drive(path(wpiPose(2, 2, 0), at(4, 2))).run(0, 1, spin);
        Setlist first = Setlist.named("first").parallel(step, new Probe("feed", 1, shooter));
        IllegalStateException error = assertThrows(IllegalStateException.class,
            () -> step.runAfter(new Probe("late", 1)));
        assertEquals("[Tempo] this step is already part of an auto; start a new Step.drive",
            error.getMessage());
        Setlist second = Setlist.named("second").race(step, new Probe("wait", 50));
        assertTrue(first.requirementsForTesting().contains(intake));
        assertTrue(second.requirementsForTesting().contains(intake));
    }

    /**
     * a whole-run window on the intake gives way to leg 2's runBefore on the intake and stays
     * ended; the drive goes on.
     */
    @Test
    void aWholeRunWindowALegCommandTakesOverFromStaysEnded() {
        Probe spin = new Probe("spin", -1, intake);
        Probe deploy = new Probe("deploy", 10, intake);
        Composer toNote = path(wpiPose(2, 2, 0), at(4, 2), at(8, 2), at(8, 5));
        Command auto = Setlist.named("restart").drive(toNote)
            .run(0, 1, spin)
            .at(2)
                .runBefore(deploy)
            .command();
        assertTrue(harness.run(auto, 30.0));
        assertEquals(List.of("initialize", "finished"), deploy.events);
        assertEquals(List.of("initialize", "interrupted"), spin.events,
            "the window gives way to leg 2's runBefore");
        assertTrue(spin.endedAt <= deploy.startedAt + 1e-9);
    }

    /**
     * a failure the route finds only as it finishes: leg 1's runAfter ends, leg 2 cannot be
     * planned, and the route is skipped past it and done on that tick. The whole-run recovery
     * starting then still meets leg 1's run command, which refuses it.
     */
    @Test
    void aFailureFoundAsTheRouteFinishesStillMeetsItsHooks() {
        Probe hold = new Probe("hold", -1, intake);
        hold.cancelIncoming = true;
        Probe settle = new Probe("settle", 3);
        Probe recover = new Probe("recover", 5, intake);
        Composer route = Composer.startAt(wpiPose(2, 10, 0)).resetOdometry(true);
        route.to(at(4, 10)).run(0.0, hold).runAfter(settle)
            .to(at(10, 10)).stayWithin(com.tempo.Region.rectangle(1, 9, 5, 11));
        Command auto = Setlist.named("finish").drive(route).runOnFailure(recover).command();
        String console = captureErr(() -> assertTrue(harness.run(auto, 20.0)));
        harness.runScheduled(2.0);
        assertEquals(List.of("initialize", "finished"), settle.events);
        assertTrue(recover.events.isEmpty(), "the recovery started: " + recover.events);
        assertTrue(console.contains("[Tempo] command 'recover' did not start: 'hold' is running"
            + " and cannot be interrupted"), console);
    }

    /**
     * a whole-run recovery started as a leg fails meets the route's own running hooks under
     * the claim rule: it takes over from one that allows it and is refused by one that does
     * not.
     */
    @Test
    void aWholeRunRecoveryMeetsTheRoutesRunningHooks() {
        for (boolean cancelIncoming : new boolean[] {false, true}) {
            Probe spin = new Probe("spin", -1, intake);
            spin.cancelIncoming = cancelIncoming;
            Probe recover = new Probe("recover", 5, intake);
            Composer slow = path(wpiPose(2, 2, 0));
            slow.limits(0.2, 0.5, 1.0).to(at(6, 2)).run(0.0, spin);
            harness.place(wpiPose(2, 2, 0));
            Command auto = Setlist.named("meets hooks").drive(slow).runOnFailure(recover)
                .at(1).giveUpAfter(Seconds.of(0.4))
                .command();
            String console = captureErr(() -> assertTrue(harness.run(auto, 20.0)));
            harness.runScheduled(2.0);
            if (cancelIncoming) {
                assertTrue(recover.events.isEmpty(), "the recovery started: " + recover.events);
                assertTrue(console.contains("[Tempo] command 'recover' did not start: 'spin' is"
                    + " running and cannot be interrupted"), console);
                assertEquals(List.of("initialize", "interrupted"), spin.events);
            } else {
                assertEquals(List.of("initialize", "finished"), recover.events);
                assertEquals(List.of("initialize", "interrupted"), spin.events);
                assertTrue(spin.endedAt <= recover.startedAt + 1e-9,
                    "the hook ended after the recovery started");
            }
        }
    }

    @Test
    void aGroupRefusesSomethingThatIsNotAStepAtTheCall() {
        Setlist auto = Setlist.named("types");
        Composer route = path(wpiPose(2, 2, 0), at(4, 2));
        IllegalArgumentException error = assertThrows(IllegalArgumentException.class,
            () -> auto.parallel(route, "a string"));
        assertEquals("[Tempo] a Setlist step is a Composer path, a command, an action, a Setlist or"
            + " Step.drive(path); got java.lang.String", error.getMessage());
        assertThrows(IllegalArgumentException.class, () -> auto.sequence(route, 42));
        assertThrows(IllegalArgumentException.class, () -> auto.race(route, route, 1.0));
        assertThrows(IllegalArgumentException.class, () -> auto.deadline(new Object(), route));
        assertThrows(IllegalArgumentException.class, () -> auto.when(() -> true, List.of()));
        assertThrows(IllegalArgumentException.class, () -> auto.when(() -> true, route).otherwise(7));
    }

    @Test
    void aNestedSetlistIsAGroupMemberLikeAnyOther() {
        Probe stow = new Probe("stow", 1, shooter);
        Setlist back = Setlist.named("Return").drive(path(wpiPose(2, 2, 0), at(4, 2)));
        Setlist auto = Setlist.named("Depot Cycle").parallel(back, stow);
        assertEquals("sequence(parallel(sequence(route), command))", auto.shapeForTesting());
        assertEquals(Set.of(harness.drive, shooter), auto.requirementsForTesting());
    }

    @Test
    void whenRunsTheSideItsCheckPicks() {
        for (boolean check : new boolean[] {true, false}) {
            harness.place(wpiPose(0, 0, 0));
            harness.resets.clear();
            Command auto = Setlist.named("pick")
                .when(() -> check, path(wpiPose(2, 2, 0), at(4, 2)))
                .otherwise(path(wpiPose(2, 6, 0), at(4, 6)))
                .command();
            assertTrue(harness.run(auto, 20.0));
            assertEquals(check ? 2.0 : 6.0, harness.pose().getY(), 0.1);
            assertEquals(List.of(check ? wpiPose(2, 2, 0) : wpiPose(2, 6, 0)),
                harness.resets, "the side that ran is the auto's first route");
        }
    }

    @Test
    void aFalseCheckWithoutOtherwiseRunsNothing() {
        Probe probe = new Probe("probe", 1);
        Command auto = Setlist.named("nothing").when(() -> false, probe).command();
        assertTrue(harness.run(auto, 1.0));
        assertTrue(probe.events.isEmpty());
        assertTrue(harness.ticks.size() <= 1);
    }

    @Test
    void theCheckIsMadeOnceWhenTheAutoReachesIt() {
        AtomicInteger checks = new AtomicInteger();
        Probe yes = new Probe("yes", 3);
        Command auto = Setlist.named("once").when(() -> checks.incrementAndGet() > 0, yes)
            .command();
        assertEquals(0, checks.get(), "the check ran before the auto reached it");
        assertTrue(harness.run(auto, 1.0));
        assertEquals(1, checks.get());
        assertEquals(List.of("initialize", "finished"), yes.events);
    }

    @Test
    void whenTakesAMatchTimeOrAWhenCondition() {
        Probe early = new Probe("early", 1);
        Probe late = new Probe("late", 1);
        Probe predicate = new Probe("predicate", 1);
        assertTrue(harness.run(Setlist.named("t0").when(Condition.matchTime(Seconds.of(0)), early)
            .command(), 1.0));
        assertTrue(harness.run(Setlist.named("t100")
            .when(Condition.matchTime(Seconds.of(100)), late).command(), 1.0));
        assertTrue(harness.run(Setlist.named("p").when(Condition.when(() -> true), predicate)
            .command(), 1.0));
        assertEquals(List.of("initialize", "finished"), early.events);
        assertTrue(late.events.isEmpty());
        assertEquals(List.of("initialize", "finished"), predicate.events);
    }

    @Test
    void aBranchHoldsTheRequirementsOfBothSidesAndTheFreezeChecksBoth() {
        Setlist auto = Setlist.named("both")
            .when(() -> true, new Probe("intake", 1, intake))
            .otherwise(new Probe("shoot", 1, shooter));
        assertEquals("sequence(when(command, command))", auto.shapeForTesting());
        assertEquals(Set.of(intake, shooter), auto.requirementsForTesting());

        Composer hooked = path(wpiPose(2, 2, 0), at(4, 2));
        Setlist driveHook = Setlist.named("drive hook").when(() -> true, new Probe("x", 1))
            .otherwise(Step.drive(hooked).run(0, 1, new Probe("nudge", 1, harness.drive)));
        assertThrows(IllegalArgumentException.class, driveHook::freezeForTesting);

        Setlist lane = Setlist.named("lane")
            .parallel(new Probe("a", 1, intake), new Probe("b", 1, intake));
        Setlist concurrent = Setlist.named("concurrent").when(() -> true, new Probe("x", 1))
            .otherwise(lane);
        assertThrows(IllegalArgumentException.class, concurrent::freezeForTesting);

        Composer mirrored = path(wpiPose(2, 2, 0), at(4, 2));
        Composer fixed = path(wpiPose(2, 2, 0), at(4, 2)).originAlliance(Alliance.NEUTRAL);
        Setlist frames = Setlist.named("frames").when(() -> true, mirrored).otherwise(fixed);
        assertThrows(IllegalArgumentException.class, frames::freezeForTesting);
    }

    /**
     * the first route the auto starts resets odometry by its own setting, whichever route it
     * is: here the route after a branch that ran nothing.
     */
    @Test
    void odometryResetsAtTheFirstRouteTheAutoStartsThroughABranch() {
        harness.place(wpiPose(0, 0, 0));
        Composer skipped = path(wpiPose(2, 2, 0), at(4, 2));
        Composer after = path(wpiPose(6, 6, 0), at(8, 6));
        Setlist auto = Setlist.named("skip").when(() -> false, skipped).drive(after);
        assertEquals(List.of(RouteCommand.ResetPolicy.AUTHORED, RouteCommand.ResetPolicy.AUTHORED),
            auto.composerResetPoliciesForTesting(), "either route may be the first to start");
        Setlist.CompiledRoutes compiled = harness.runTopSteps(auto, 20.0);
        assertEquals(List.of(wpiPose(6, 6, 0)), harness.resets);
        assertFalse(Setlist.connectedForTesting(lifecycle(compiled.steps().get(1))),
            "the first route to start never connects");
        assertEquals(8.0, harness.pose().getX(), 0.1);
    }

    @Test
    void theRouteAfterABranchThatDroveJoinsIt() {
        harness.place(wpiPose(0, 0, 0));
        Composer taken = path(wpiPose(2, 2, 0), at(4, 2));
        Composer after = path(wpiPose(6, 6, 0), at(8, 6));
        Setlist auto = Setlist.named("take").when(() -> true, taken).drive(after);
        Setlist.CompiledRoutes compiled = harness.runTopSteps(auto, 20.0);
        assertEquals(List.of(wpiPose(2, 2, 0)), harness.resets);
        assertTrue(Setlist.connectedForTesting(lifecycle(compiled.steps().get(1))));
        assertEquals(8.0, harness.pose().getX(), 0.1);
    }

    /**
     * a run whose connecting drive fails has failed, as one whose giveUpAfter ran out has:
     * its runOnFailure starts, its route does not drive and its runAfter commands are skipped.
     * The endings and what follows each are the {@code connectingDriveEndings} table the
     * Python and C++ bindings read too.
     */
    @Test
    void aFailedConnectingDriveFailsItsRunAsTheSharedTableSays() throws IOException {
        com.google.gson.JsonObject table = com.google.gson.JsonParser.parseString(
                Files.readString(Path.of("../tests/fixtures/sequencing/routeJoins.json")))
            .getAsJsonObject().getAsJsonObject("connectingDriveEndings");
        double[] firstStart = numbers(table.getAsJsonObject("first").getAsJsonArray("start"));
        double[] firstTarget = numbers(table.getAsJsonObject("first").getAsJsonArray("target"));
        double[] nextStart = numbers(table.getAsJsonObject("next").getAsJsonArray("start"));
        double[] nextTarget = numbers(table.getAsJsonObject("next").getAsJsonArray("target"));
        double[] avoid = numbers(table.getAsJsonArray("avoid"));
        double[] offField = numbers(table.getAsJsonArray("offField"));
        double giveUpAfterS = table.get("giveUpAfterS").getAsDouble();
        com.google.gson.JsonArray cases = table.getAsJsonArray("cases");
        assertEquals(5, cases.size());
        for (com.google.gson.JsonElement element : cases) {
            com.google.gson.JsonObject c = element.getAsJsonObject();
            String ending = c.get("ending").getAsString();
            Probe recover = new Probe("recover", 2, intake);
            Probe after = new Probe("after", 1, shooter);
            harness.place(wpiPose(firstStart[0], firstStart[1], firstStart[2]));
            Composer first = path(wpiPose(firstStart[0], firstStart[1], firstStart[2]),
                at(firstTarget[0], firstTarget[1]));
            Composer next = Composer.startAt(wpiPose(nextStart[0], nextStart[1], nextStart[2]));
            if (ending.equals("noRoute")) {
                next.avoid(com.tempo.Region.rectangle(avoid[0], avoid[1], avoid[2], avoid[3]));
            }
            next.to(at(nextTarget[0], nextTarget[1]));
            Setlist setlist = Setlist.named("connecting drive " + ending).drive(first)
                .drive(next).runOnFailure(recover).runAfter(after);
            if (ending.equals("gaveUp")) setlist.giveUpAfter(Seconds.of(giveUpAfterS));
            Setlist.CompiledRoutes compiled = setlist.compiledRoutesForTesting();
            compiled.run().markStart(harness.t);
            assertTrue(harness.runStep(compiled, 0, 20.0), ending);
            Pose2d held = harness.pose();
            if (ending.equals("unbuilt")) {
                harness.place(wpiPose(offField[0], offField[1], offField[2]));
            }
            Command step = exported(compiled.steps().get(1));
            String console = captureErr(() -> assertTrue(harness.run(step, 1, 30.0, () -> {
                compiled.run().execute();
                if (ending.equals("stalled") && !step.isFinished()) harness.place(held);
            }, false), ending));
            for (int loop = 0; loop < 10; loop++) {
                compiled.run().execute();
            }
            boolean drove = Setlist.routeForTesting(lifecycle(step)).auto() != null;
            assertEquals(c.get("routeDrives").getAsBoolean(), drove, ending + ": route drove");
            assertEquals(c.get("runOnFailureStarts").getAsBoolean(), !recover.events.isEmpty(),
                ending + ": runOnFailure " + recover.events);
            assertEquals(c.get("runAfterRuns").getAsBoolean(), !after.events.isEmpty(),
                ending + ": runAfter " + after.events);
            assertTrue(recover.events.size() <= 2, ending + ": recovery ran once " + recover.events);
            if (!drove) {
                assertEquals(0.0, Math.hypot(harness.speeds().vxMetersPerSecond,
                    harness.speeds().vyMetersPerSecond), 1e-9, ending + ": the run ended at rest");
            }
            if (ending.equals("unbuilt")) {
                assertTrue(console.contains("[Tempo] the drive to the next route's start could not"
                    + " be built"), console);
                assertTrue(console.contains("; the run fails"), console);
            }
        }
    }

    private static double[] numbers(com.google.gson.JsonArray values) {
        double[] out = new double[values.size()];
        for (int i = 0; i < out.length; i++) out[i] = values.get(i).getAsDouble();
        return out;
    }

    private static String captureErr(Runnable body) {
        java.io.PrintStream original = System.err;
        java.io.ByteArrayOutputStream buffer = new java.io.ByteArrayOutputStream();
        System.setErr(new java.io.PrintStream(buffer, true,
            java.nio.charset.StandardCharsets.UTF_8));
        try {
            body.run();
            // console lines print from the console thread, after the body returns
            com.tempo.internal.TempoConsole.flush();
        } finally {
            System.setErr(original);
        }
        return buffer.toString(java.nio.charset.StandardCharsets.UTF_8);
    }

    @Test
    void theFirstRouteToStartUsesItsOwnResetSetting() {
        harness.place(wpiPose(1, 1, 0));
        Composer skipped = path(wpiPose(2, 2, 0), at(4, 2));
        Composer noReset = Composer.startAt(wpiPose(1, 1, 0)).to(at(3, 1));
        Composer after = path(wpiPose(3, 1, 0), at(5, 1));
        Setlist auto = Setlist.named("own setting").when(() -> false, skipped)
            .otherwise(noReset).drive(after);
        harness.runTopSteps(auto, 20.0);
        assertTrue(harness.resets.isEmpty(), "reset to " + harness.resets);
        assertEquals(5.0, harness.pose().getX(), 0.1);
    }
}
