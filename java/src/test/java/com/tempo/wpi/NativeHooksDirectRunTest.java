package com.tempo.wpi;

import com.tempo.config.TestConfigs;
import static com.tempo.testcommands.TestCommands.*;

import static com.tempo.TestPoses.wpiPose;



import edu.wpi.first.math.geometry.Pose2d;


import static edu.wpi.first.units.Units.Milliseconds;
import static edu.wpi.first.units.Units.Seconds;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.tempo.Alliance;
import com.tempo.Composer;
import com.tempo.Condition;
import com.tempo.FollowerGains;
import com.tempo.ReplanSettings;
import com.tempo.Tempo;
import com.tempo.TrajectoryConstraints;
import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.function.BooleanSupplier;
import java.util.function.Function;
import java.util.function.UnaryOperator;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/**
 * an auto written with actions and checks alone runs from a plain robot loop with no command
 * scheduler: {@code start()}, then {@code Tempo.update()} each loop. The same auto written with
 * commands and run as the scheduler runs a Setlist root makes the same core decisions, loop for
 * loop.
 */
class NativeHooksDirectRunTest {
    private static final String PACK = """
        [meta]
        name = "NativeRun"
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
    private static final int GATE_LOOPS = 25;
    private static final int MAX_LOOPS = 2000;

    @TempDir Path tempDirectory;
    private SetlistHarness harness;
    private final List<String> log = new ArrayList<>();
    // the loop the robot code is on, which the wait gate counts against.
    private int loop;
    private int firstGatePoll = -1;
    private int gateOpenedAt = -1;

    /** one loop: the speeds commanded and the pose after them. */
    private record Sample(double vx, double vy, double omega, Pose2d pose) {}

    @BeforeEach
    void setUp() throws IOException {
        Path pack = tempDirectory.resolve("pack.toml");
        Files.writeString(pack, PACK);
        Tempo.configureForTesting(TestConfigs.exact(ReplanSettings.defaults(),
            TrajectoryConstraints.defaults(), FollowerGains.defaults(),
            RobotFootprint.circle(0.2)), pack);
        com.tempo.internal.LiveAlliance.sourceForTesting(() -> Alliance.BLUE);
        harness = new SetlistHarness();
        // a robot with no command scheduler: no subsystem, only its three methods.
        Setlist.configure(() -> harness.pose(),
            reset -> {
                harness.resets.add(reset);
                harness.place(reset);
            },
            harness::command);
        harness.place(wpiPose(2, 2, 0));
        // these tests make several Setlists under one name; none is meant as a chooser entry.
        com.tempo.TempoAutos.autoRegister(false);
    }

    @AfterEach
    void tearDown() {
        Tempo.stop();
        harness.close();
        Tempo.resetForTesting();
    }

    private void note(String what) {
        log.add(what);
    }

    /** true {@value #GATE_LOOPS} loops after it is first asked. */
    private boolean gate() {
        if (firstGatePoll < 0) firstGatePoll = loop;
        boolean open = loop - firstGatePoll >= GATE_LOOPS;
        if (open && gateOpenedAt < 0) gateOpenedAt = loop;
        return open;
    }

    /**
     * the auto, its hooks made by {@code once} from an action and {@code until} from a check:
     * two routes whose second starts away from where the first ends, so it connects.
     */
    private Setlist auto(Function<Runnable, Object> once, Function<BooleanSupplier, Object> until) {
        Composer a = Composer.startAt(wpiPose(2, 2, 0)).resetOdometry(true).to(4, 2);
        hook(a, "runBefore", once.apply(() -> note("aBefore")));
        hook(a, "runDuring", once.apply(() -> note("aDuring")));
        Object half = once.apply(() -> note("aHalf"));
        if (half instanceof Command command) a.run(Condition.progress(0.5), command);
        else a.run(Condition.progress(0.5), (Runnable) half);
        hook(a, "runAfter", until.apply(this::gate));
        Composer b = Composer.startAt(wpiPose(4.5, 2.5, 0)).to(6, 2.5);
        hook(b, "runBefore", once.apply(() -> note("bBefore")));
        hook(b, "runAfter", once.apply(() -> note("bAfter")));
        Setlist auto = Setlist.named("native").drive(a).drive(b);
        Object after = once.apply(() -> note("runAfter"));
        if (after instanceof Command command) auto.runAfter(command);
        else auto.runAfter((Runnable) after);
        return auto;
    }

    private static void hook(Composer path, String kind, Object hook) {
        if (hook instanceof Command command) {
            switch (kind) {
                case "runBefore" -> path.runBefore(command);
                case "runDuring" -> path.run(0, 1, command);
                default -> path.runAfter(command);
            }
        } else if (hook instanceof BooleanSupplier check) {
            if (kind.equals("runBefore")) path.runBefore(check);
            else path.runAfter(check);
        } else {
            Runnable action = (Runnable) hook;
            switch (kind) {
                case "runBefore" -> path.runBefore(action);
                case "runDuring" -> path.run(0, 1, action);
                default -> path.runAfter(action);
            }
        }
    }

    private Setlist nativeAuto() {
        return auto(action -> action, check -> check);
    }

    private Sample sample() {
        ChassisSpeeds speeds = harness.speeds();
        return new Sample(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond,
            speeds.omegaRadiansPerSecond, harness.pose());
    }

    /** start {@code auto} and run robot loops calling only {@code Tempo.update()} until it ends. */
    private List<Sample> runDirectly(Setlist auto) {
        List<Sample> samples = new ArrayList<>();
        auto.start();
        for (loop = 0; loop < MAX_LOOPS && !auto.isFinished(); loop++) {
            Tempo.update();
            samples.add(sample());
            harness.advance();
        }
        assertTrue(auto.isFinished(), "the auto finished");
        return samples;
    }

    @Test
    void anAutoOfActionsAndChecksRunsWithoutTheScheduler() {
        Setlist auto = nativeAuto();
        List<Sample> samples = runDirectly(auto);
        assertEquals(List.of("aBefore", "aDuring", "aHalf", "bBefore", "bAfter", "runAfter"), log);
        assertEquals(1, harness.resets.size(), "the first route localizes");
        assertTrue(firstGatePoll >= 0 && gateOpenedAt == firstGatePoll + GATE_LOOPS);
        // while the check is false the robot holds still and the next route waits.
        Pose2d held = samples.get(firstGatePoll).pose();
        for (int i = firstGatePoll; i < gateOpenedAt; i++) {
            Sample s = samples.get(i);
            assertEquals(0.0, s.vx());
            assertEquals(0.0, s.vy());
            assertEquals(0.0, s.omega());
            assertEquals(held.getX(), s.pose().getX(), 0.02);
            assertEquals(held.getY(), s.pose().getY(), 0.02);
        }
        assertTrue(log.indexOf("bBefore") >= 0);
        // the second route starts half a meter off, so it drives there first and then on.
        Pose2d last = samples.get(samples.size() - 1).pose();
        assertEquals(6.0, last.getX(), 0.1);
        assertEquals(2.5, last.getY(), 0.1);
        boolean movedTowardB = false;
        for (int i = gateOpenedAt; i < samples.size(); i++) {
            if (samples.get(i).pose().getY() > 2.2) movedTowardB = true;
        }
        assertTrue(movedTowardB, "the robot connected to the second route's start");
    }

    @Test
    void theSameAutoMakesTheSameDecisionsOnTheCommandPath() {
        List<Sample> direct = runDirectly(nativeAuto());
        List<String> directLog = List.copyOf(log);

        log.clear();
        firstGatePoll = -1;
        gateOpenedAt = -1;
        harness.place(wpiPose(2, 2, 0));
        Setlist commanded = auto(Commands::runOnce, Commands::waitUntil);
        List<Sample> scheduled = runAsScheduledRoot(commanded);

        assertEquals(directLog, log);
        assertEquals(direct.size(), scheduled.size());
        for (int i = 0; i < direct.size(); i++) {
            assertEquals(direct.get(i), scheduled.get(i), "loop " + i);
        }
    }

    /**
     * run {@code auto}'s command, the root the scheduler runs, the way the scheduler runs it
     * directly: initialize, then each loop execute and isFinished, and end once it finishes.
     * Its groups are Tempo's own, which run their members as WPILib's do, since a WPILib group
     * needs the HAL-backed command scheduler this host does not have.
     */
    private List<Sample> runAsScheduledRoot(Setlist auto) {
        Setlist.ownGroupsForTesting(true);
        Command root = auto.command();
        harness.scheduler.direct = root;
        List<Sample> samples = new ArrayList<>();
        root.initialize();
        boolean finished = false;
        try {
            for (loop = 0; loop < MAX_LOOPS && !finished; loop++) {
                harness.scheduler.beginLoop();
                root.execute();
                finished = root.isFinished();
                if (finished) root.end(false);
                samples.add(sample());
                harness.scheduler.loop();
                harness.advance();
            }
        } finally {
            harness.scheduler.direct = null;
        }
        assertTrue(finished, "the scheduled root finished");
        return samples;
    }

    @Test
    void cancelAndStopEndTheRunAndStopTheChassis() {
        Setlist auto = nativeAuto();
        assertFalse(auto.isFinished(), "not finished before it starts");
        auto.start();
        for (loop = 0; loop < 40; loop++) {
            Tempo.update();
            harness.advance();
        }
        assertFalse(auto.isFinished());
        assertNotEquals(0.0, harness.speeds().vxMetersPerSecond);
        auto.cancel();
        assertTrue(auto.isFinished());
        assertEquals(new ChassisSpeeds(), harness.speeds());

        auto.start();
        assertFalse(auto.isFinished(), "a fresh start runs again");
        Tempo.update();
        Tempo.stop();
        assertTrue(auto.isFinished());
        Tempo.update();
    }

    @Test
    void startingAnotherAutoEndsTheOneRunning() {
        Setlist first = nativeAuto();
        Composer second = Composer.startAt(wpiPose(2, 2, 0)).resetOdometry(true).to(3, 2);
        first.start();
        Tempo.update();
        second.start();
        assertTrue(first.isFinished());
        assertFalse(second.isFinished());
        for (loop = 0; loop < MAX_LOOPS && !second.isFinished(); loop++) {
            Tempo.update();
            harness.advance();
        }
        assertTrue(second.isFinished());
        assertEquals(3.0, harness.pose().getX(), 0.1);
    }

    @Test
    void anActionThatThrowsEndsTheAuto() {
        Composer path = Composer.startAt(wpiPose(2, 2, 0)).resetOdometry(true).to(4, 2)
            .runBefore((Runnable) () -> { throw new IllegalStateException("arm jammed"); });
        // the runBefore runs as the route's first loop starts its leg.
        String printed = errorOutputOf(() -> {
            path.start();
            for (loop = 0; loop < 10; loop++) {
                Tempo.update();
                harness.advance();
            }
        });
        assertTrue(path.isFinished());
        assertEquals(new ChassisSpeeds(), harness.speeds());
        assertEquals(1, endedLines(printed), printed);
        assertTrue(printed.contains("ended: its hook 'runOnce' threw"
            + " java.lang.IllegalStateException: arm jammed. The drivetrain is stopped and the"
            + " rest of the auto does not run"), printed);
    }

    /** what {@code body} printed to standard error, console lines included. */
    private static String errorOutputOf(Runnable body) {
        java.io.PrintStream real = System.err;
        java.io.ByteArrayOutputStream captured = new java.io.ByteArrayOutputStream();
        System.setErr(new java.io.PrintStream(captured, true,
            java.nio.charset.StandardCharsets.UTF_8));
        try {
            body.run();
            com.tempo.internal.TempoConsole.flush();
        } finally {
            System.setErr(real);
        }
        return captured.toString(java.nio.charset.StandardCharsets.UTF_8);
    }

    /** how many autos {@code printed} says ended on a failure. */
    private static int endedLines(String printed) {
        return printed.split(java.util.regex.Pattern.quote("\" ended: "), -1).length - 1;
    }

    /** an auto whose route runs {@code hook} mid-leg, with a finallyDo that notes its end. */
    private Setlist failing(String name, UnaryOperator<Composer> hook) {
        return Setlist.named(name)
            .drive(hook.apply(Composer.startAt(wpiPose(2, 2, 0)).resetOdometry(true).to(4, 2)))
            .then(() -> note("after"))
            .finallyDo(() -> note("finally"));
    }

    private static Composer throwingHook(Composer leg) {
        return leg.run(0.5, (Runnable) () -> { throw new IllegalStateException("arm jammed"); });
    }

    private Composer undeclaredFactoryHook(Composer leg) {
        Mechanism motor = new Mechanism("Motor");
        return leg.run(0.5, () -> named(Commands.runOnce(() -> note("spun"), motor), "Spin"));
    }

    private static final String THREW = "ended: its hook 'runOnce' threw"
        + " java.lang.IllegalStateException: arm jammed. The drivetrain is stopped";
    private static final String UNDECLARED = "ended: the run command factory made 'Spin', which"
        + " requires Motor that the hook did not declare; declare them beside the factory:"
        + " run(factory, Motor). The drivetrain is stopped";

    /** run {@code auto} with Tempo.update() and check its failure stayed inside it. */
    private void endsInsideUpdate(Setlist auto, String line) {
        String printed = errorOutputOf(() -> {
            auto.start();
            for (loop = 0; loop < MAX_LOOPS && !auto.isFinished(); loop++) {
                Tempo.update();
                harness.advance();
            }
            // the loops after the failure run nothing of the auto.
            Tempo.update();
        });
        assertTrue(auto.isFinished(), "the auto ended");
        assertEquals(new ChassisSpeeds(), harness.speeds());
        assertEquals(List.of("finally"), log, "the step after never ran");
        assertEquals(1, endedLines(printed), printed);
        assertTrue(printed.contains(line), printed);
    }

    /** run {@code auto} on the scheduler and check its failure stayed inside it. */
    private void endsInsideTheScheduler(Setlist auto, String line) {
        bindCommandBasedDrive();
        String printed = errorOutputOf(() -> {
            auto.start();
            Command root = exported(auto.startRootForTesting());
            assertTrue(harness.scheduler.active.contains(root), "the scheduler runs the auto");
            for (loop = 0; loop < MAX_LOOPS && !auto.isFinished(); loop++) {
                harness.scheduler.beginLoop();
                harness.scheduler.loop();
                harness.advance();
            }
            harness.scheduler.beginLoop();
            harness.scheduler.loop();
            assertFalse(harness.scheduler.active.contains(root), "the scheduler ended it");
        });
        assertTrue(auto.isFinished(), "the auto ended");
        assertEquals(null, harness.scheduler.requiring(harness.drive),
            "the drivetrain is released");
        assertEquals(new ChassisSpeeds(), harness.speeds());
        assertEquals(List.of("finally"), log, "the step after never ran");
        assertEquals(1, endedLines(printed), printed);
        assertTrue(printed.contains(line), printed);
    }

    @Test
    void theEndedLineIsTheSharedTables() {
        com.google.gson.JsonObject failure = com.google.gson.JsonParser.parseString(readTable())
            .getAsJsonObject().getAsJsonObject("autoFailure");
        assertEquals(failure.get("line").getAsString(), Setlist.AUTO_ENDED);
        assertEquals(failure.get("hookThrew").getAsString(), Setlist.HOOK_THREW);
        assertEquals(failure.get("threw").getAsString(), Setlist.THREW);
        assertEquals(failure.get("lineNoDrivetrain").getAsString(),
            Setlist.AUTO_ENDED_NO_DRIVETRAIN);
    }

    /** a step that drives the drivetrain itself at 2 m/s and then throws. */
    private Runnable shove() {
        return () -> {
            note("shoved");
            harness.command(new ChassisSpeeds(2.0, 0.0, 0.0));
            throw new IllegalStateException("wheel slipped");
        };
    }

    private static final String SLIPPED = "ended: it threw java.lang.IllegalStateException:"
        + " wheel slipped. The drivetrain is stopped and the rest of the auto does not run";

    @Test
    void aDrivingStepThatThrowsLeavesTheDrivetrainAtZeroInsideUpdate() {
        Setlist auto = Setlist.named("shoves").then(shove());
        String printed = errorOutputOf(() -> {
            auto.start();
            for (loop = 0; loop < MAX_LOOPS && !auto.isFinished(); loop++) {
                Tempo.update();
                harness.advance();
            }
            Tempo.update();
        });
        assertTrue(auto.isFinished(), "the auto ended");
        assertEquals(List.of("shoved"), log);
        assertEquals(new ChassisSpeeds(), harness.speeds(), "no speed the step sent stays");
        assertEquals(1, endedLines(printed), printed);
        assertTrue(printed.contains(SLIPPED), printed);
    }

    @Test
    void aDrivingStepThatThrowsLeavesTheDrivetrainAtZeroInsideTheScheduler() {
        bindCommandBasedDrive();
        Setlist auto = Setlist.named("shoves")
            .then(named(Commands.runOnce(shove(), harness.drive), "shove"));
        String printed = errorOutputOf(() -> {
            auto.start();
            for (loop = 0; loop < MAX_LOOPS && !auto.isFinished(); loop++) {
                harness.scheduler.beginLoop();
                harness.scheduler.loop();
                harness.advance();
            }
            harness.scheduler.beginLoop();
            harness.scheduler.loop();
        });
        assertTrue(auto.isFinished(), "the auto ended");
        assertEquals(List.of("shoved"), log);
        assertEquals(null, harness.scheduler.requiring(harness.drive),
            "the drivetrain is released");
        assertEquals(new ChassisSpeeds(), harness.speeds(), "no speed the step sent stays");
        assertEquals(1, endedLines(printed), printed);
        assertTrue(printed.contains(SLIPPED), printed);
    }

    @Test
    void aZeroCommandThatThrowsStaysInsideTheRootAndIsNotClaimed() {
        boolean[] stuck = {false};
        Setlist.configure(() -> harness.pose(), reset -> harness.place(reset), speeds -> {
            if (stuck[0]) throw new IllegalStateException("CAN bus off");
            harness.command(speeds);
        });
        Setlist auto = Setlist.named("stuck").then((Runnable) () -> {
            stuck[0] = true;
            throw new IllegalStateException("arm jammed");
        });
        String printed = errorOutputOf(() -> {
            auto.start();
            for (loop = 0; loop < MAX_LOOPS && !auto.isFinished(); loop++) {
                Tempo.update();
                harness.advance();
            }
        });
        assertTrue(auto.isFinished(), "the auto ended");
        assertEquals(1, endedLines(printed), printed);
        assertTrue(printed.contains("ended: it threw java.lang.IllegalStateException: arm jammed."
            + " The rest of the auto does not run"), printed);
        assertFalse(printed.contains("The drivetrain is stopped"), printed);
    }

    @Test
    void aHookThatThrowsEndsTheAutoInsideUpdate() {
        endsInsideUpdate(failing("throws", NativeHooksDirectRunTest::throwingHook), THREW);
    }

    @Test
    void aHookThatThrowsEndsTheAutoInsideTheScheduler() {
        endsInsideTheScheduler(failing("throws", NativeHooksDirectRunTest::throwingHook), THREW);
    }

    @Test
    void anUndeclaredFactoryEndsTheAutoInsideUpdate() {
        endsInsideUpdate(failing("undeclared", this::undeclaredFactoryHook), UNDECLARED);
    }

    @Test
    void anUndeclaredFactoryEndsTheAutoInsideTheScheduler() {
        endsInsideTheScheduler(failing("undeclared", this::undeclaredFactoryHook), UNDECLARED);
    }

    @Test
    void aHookThatStopsTempoEndsTheAutoAfterItsLoop() {
        Composer path = Composer.startAt(wpiPose(2, 2, 0)).resetOdometry(true).to(4, 2)
            .run(0, 1, Tempo::stop);
        path.start();
        for (loop = 0; loop < 10 && !path.isFinished(); loop++) {
            Tempo.update();
            harness.advance();
        }
        assertTrue(path.isFinished());
        assertEquals(new ChassisSpeeds(), harness.speeds());
        Tempo.update();
    }

    @Test
    void aHookThatCancelsItsAutoEndsItAfterItsLoop() {
        Setlist[] auto = new Setlist[1];
        Composer path = Composer.startAt(wpiPose(2, 2, 0)).resetOdometry(true).to(4, 2)
            .run(Condition.progress(0.3), () -> auto[0].cancel());
        auto[0] = Setlist.named("cancels itself").drive(path).runAfter(() -> note("after"));
        auto[0].start();
        for (loop = 0; loop < MAX_LOOPS && !auto[0].isFinished(); loop++) {
            Tempo.update();
            harness.advance();
        }
        assertTrue(auto[0].isFinished());
        assertTrue(harness.pose().getX() < 4.0, "it ended mid-route");
        assertEquals(List.of(), log, "the run's runAfter never started");
        assertEquals(new ChassisSpeeds(), harness.speeds());
    }

    @Test
    void anUpdateWhileDisabledEndsTheAuto() {
        boolean[] disabled = {false};
        com.tempo.internal.DirectRuns.disabledSourceForTesting(() -> disabled[0]);
        Setlist auto = nativeAuto();
        auto.start();
        for (loop = 0; loop < 20; loop++) {
            Tempo.update();
            harness.advance();
        }
        assertFalse(auto.isFinished());
        disabled[0] = true;
        Tempo.update();
        assertTrue(auto.isFinished());
        assertEquals(new ChassisSpeeds(), harness.speeds());
    }

    @Test
    void aWarmedStartAdoptsItsWarmPlan() {
        Setlist auto = nativeAuto();
        auto.warmup();
        Command root = exported(auto.startRootForTesting());
        for (RouteCommand route : Setlist.rootRoutesForTesting(lifecycle(root))) {
            route.settleWarmupForTesting();
        }
        auto.warmup();
        auto.start();
        Tempo.update();
        RouteCommand first = Setlist.rootRoutesForTesting(lifecycle(root)).get(0);
        // the first leg's runBefore holds its plan on the first tick
        assertEquals(java.util.Optional.of("plan pending"), first.planSource());
        for (loop = 0; loop < GATE_LOOPS && first.planSource().get().equals("plan pending");
                loop++) {
            harness.advance();
            Tempo.update();
        }
        assertEquals(java.util.Optional.of("warm-adopted plan"), first.planSource());
    }

    @Test
    void withADriveSubsystemStartSchedulesTheAuto() {
        Setlist.ownGroupsForTesting(true);
        Setlist.configure(harness.drive, () -> harness.pose(),
            reset -> harness.place(reset), harness::command);
        Setlist.setSchedulerForTesting(body -> harness.scheduler.schedule(exported(body)));
        Setlist auto = nativeAuto();
        auto.start();
        Command root = exported(auto.startRootForTesting());
        assertTrue(harness.scheduler.active.contains(root), "start() scheduled the auto");
        assertFalse(auto.isFinished());
        Tempo.update();
        assertFalse(auto.isFinished(), "Tempo.update() leaves a scheduled auto alone");
        auto.cancel();
        assertTrue(auto.isFinished());
        assertFalse(harness.scheduler.active.contains(root));
    }

    @Test
    void isFinishedAndCancelFollowARunScheduleBegan() {
        Setlist.ownGroupsForTesting(true);
        Setlist.configure(harness.drive, () -> harness.pose(),
            reset -> harness.place(reset), harness::command);
        Setlist.setSchedulerForTesting(body -> harness.scheduler.schedule(exported(body)));
        Setlist auto = nativeAuto();
        auto.schedule();
        Command root = exported(auto.startRootForTesting());
        assertTrue(harness.scheduler.active.contains(root), "schedule() scheduled the auto");
        assertFalse(auto.isFinished(), "the scheduled run is going");
        auto.cancel();
        assertTrue(auto.isFinished(), "cancel() ended the scheduled run");
        assertFalse(harness.scheduler.active.contains(root));

        Composer path = Composer.startAt(wpiPose(2, 2, 0)).resetOdometry(true).to(3, 2);
        assertFalse(path.isFinished(), "not finished before it runs");
        path.schedule();
        assertFalse(path.isFinished());
        for (loop = 0; loop < MAX_LOOPS && !path.isFinished(); loop++) {
            harness.scheduler.loop();
            harness.advance();
        }
        assertTrue(path.isFinished(), "the scheduled route ran to its end");
        assertEquals(3.0, harness.pose().getX(), 0.1);
    }

    @Test
    void aScheduleTheSchedulerRefusesEndsTheRun() throws InterruptedException {
        Setlist.ownGroupsForTesting(true);
        Setlist.configure(harness.drive, () -> harness.pose(),
            reset -> harness.place(reset), harness::command);
        // a scheduler that takes nothing, as one refuses a command while disabled
        Setlist.setSchedulerForTesting(body -> {});
        Setlist auto = nativeAuto();
        auto.schedule();
        assertFalse(auto.isFinished(), "a schedule may start on the scheduler's next loop");
        Thread.sleep(150);
        assertTrue(auto.isFinished(), "a root never started nor held has ended");

        auto.schedule();
        auto.cancel();
        assertTrue(auto.isFinished(), "cancel() ends a run the scheduler never started");
    }

    /** a stand-in mechanism whose command factory and boolean action read as team code does. */
    private final class Arm implements edu.wpi.first.wpilibj2.command.Subsystem {
        int made;
        Command deployCommand() {
            made++;
            return Commands.runOnce(() -> note("deployed"));
        }
        boolean tryDeploy() {
            note("tried");
            return log.stream().filter("tried"::equals).count() >= 3;
        }
    }

    @Test
    void aCommandFactoryReferenceRunsItsCommandAndABooleanOneWaits() {
        Arm arm = new Arm();
        Composer path = Composer.startAt(wpiPose(2, 2, 0)).resetOdometry(true).to(3, 2)
            .runBefore(arm::deployCommand, arm)
            .runAfter(arm::tryDeploy);
        path.start();
        for (loop = 0; loop < MAX_LOOPS && !path.isFinished(); loop++) {
            Tempo.update();
            harness.advance();
        }
        assertTrue(path.isFinished());
        // made once, as it ran.
        assertEquals(1, arm.made);
        assertEquals(List.of("deployed", "tried", "tried", "tried"), log);
    }

    /** a mechanism subsystem, named so refusals read as they would on a robot. */
    private record Mechanism(String name) implements edu.wpi.first.wpilibj2.command.Subsystem {
        @Override public String getName() { return name; }
    }

    /** the factory refusal {@code key} filled in as the shared table states it. */
    private static String factoryMessage(String key, String hook, String command,
            String subsystems) {
        com.google.gson.JsonObject messages = com.google.gson.JsonParser.parseString(
                readTable()).getAsJsonObject().getAsJsonObject("factoryMessages");
        String declaration = messages.getAsJsonObject("declaration").get("java").getAsString()
            .replace("{hook}", hook).replace("{subsystems}", subsystems);
        return messages.get(key).getAsString().replace("{hook}", hook)
            .replace("{command}", command).replace("{subsystems}", subsystems)
            .replace("{declaration}", declaration);
    }

    private static String readTable() {
        try {
            return Files.readString(Path.of("../tests/fixtures/api/runnableAcceptance.json"));
        } catch (IOException e) {
            throw new AssertionError(e);
        }
    }

    /** bind the drivetrain with its subsystem, as a command-based robot does. */
    private void bindCommandBasedDrive() {
        Setlist.configure(harness.drive, () -> harness.pose(),
            reset -> harness.place(reset), harness::command);
        Setlist.setSchedulerForTesting(body -> harness.scheduler.schedule(exported(body)));
        Setlist.ownGroupsForTesting(true);
    }

    /**
     * run {@code auto}'s command as the scheduler runs it directly until it ends, and return
     * what it printed: a refusal ends the auto and is said on the console.
     */
    private String runUntilRefused(Setlist auto) {
        Command root = auto.command();
        return errorOutputOf(() -> {
            harness.scheduler.direct = root;
            root.initialize();
            try {
                for (loop = 0; loop < MAX_LOOPS; loop++) {
                    harness.scheduler.beginLoop();
                    root.execute();
                    if (root.isFinished()) {
                        root.end(false);
                        return;
                    }
                    harness.scheduler.loop();
                    harness.advance();
                }
            } finally {
                harness.scheduler.direct = null;
            }
            throw new AssertionError("the auto did not end");
        });
    }

    /** {@code message}, one of Tempo's refusals, as the line of an auto it ended quotes it. */
    private static String quoted(String message) {
        return "ended: " + message.substring("[Tempo] ".length()) + ". The drivetrain";
    }

    private static Command named(Command command, String name) {
        command.setName(name);
        return command;
    }

    private Composer leg() {
        return Composer.startAt(wpiPose(2, 2, 0)).resetOdometry(true).to(3, 2);
    }

    @Test
    void aFactoryThatMakesADrivetrainCommandIsRefusedAsItRuns() {
        bindCommandBasedDrive();
        Mechanism arm = new Mechanism("Arm");
        Composer path = leg().runBefore(
            () -> named(Commands.runOnce(() -> note("drove"), harness.drive), "Shove"), arm);
        String printed = runUntilRefused(Setlist.named("shove").drive(path));
        assertTrue(printed.contains(quoted(factoryMessage("drivetrain", "runBefore", "Shove", ""))),
            printed);
        assertEquals(List.of(), log);
    }

    @Test
    void aFactoryMakingMoreThanItDeclaredIsRefusedAsItRuns() {
        bindCommandBasedDrive();
        Mechanism intake = new Mechanism("Intake");
        Mechanism arm = new Mechanism("Arm");
        Composer path = leg().run(0, 1, 
            () -> named(Commands.runOnce(() -> note("both"), intake, arm), "Both"), intake);
        String printed = runUntilRefused(Setlist.named("more").drive(path));
        assertTrue(printed.contains(quoted(factoryMessage("undeclared", "run", "Both", "Arm"))),
            printed);
    }

    @Test
    void aDeclaredFactoryHoldsItsSubsystemAndInterruptsItsDefaultCommand() {
        bindCommandBasedDrive();
        Mechanism intake = new Mechanism("Intake");
        Command idle = named(Commands.idle(intake), "IntakeIdle");
        harness.scheduler.startDefault(idle);
        Composer path = leg().runBefore(
            () -> named(Commands.runOnce(() -> note("intook"), intake), "Intake"), intake);
        Setlist auto = Setlist.named("declared").drive(path);
        auto.start();
        Command root = exported(auto.startRootForTesting());
        assertTrue(root.getRequirements().contains(intake), "the auto holds the intake");
        assertFalse(harness.scheduler.active.contains(idle), "its default command ended");
        for (loop = 0; loop < MAX_LOOPS && !auto.isFinished(); loop++) {
            harness.scheduler.beginLoop();
            harness.scheduler.loop();
            harness.advance();
        }
        assertTrue(auto.isFinished());
        assertEquals(List.of("intook"), log);
    }

    @Test
    void declaringTheDrivetrainFailsTheFreeze() {
        bindCommandBasedDrive();
        Composer path = leg().runBefore(() -> Commands.none(), harness.drive);
        IllegalArgumentException thrown = assertThrows(IllegalArgumentException.class,
            () -> Setlist.named("declares drive").drive(path).command());
        assertTrue(thrown.getMessage().contains("requires the drivetrain"), thrown.getMessage());
    }

    @Test
    void aFixedWaitStepRunsOnTheTempoClockWithoutTheScheduler() {
        // half a second of 20 ms loops on the clock the Setlist reads, and the loops the steps on
        // either side of it take to hand over.
        int loops = waitLoops(auto -> auto.wait(Seconds.of(0.5)));
        assertTrue(loops >= 25 && loops <= 27, "the wait took " + loops + " loops");
    }

    @Test
    void aWaitTakesItsDurationInAnyTimeUnit() {
        int loops = waitLoops(auto -> auto.wait(Milliseconds.of(500)));
        assertTrue(loops >= 25 && loops <= 27, "the wait took " + loops + " loops");
    }

    /** a plain number is seconds: {@code wait(0.5)} and {@code wait(1)} reach Tempo. */
    @Test
    void aPlainNumberWaitIsSeconds() {
        int half = waitLoops(auto -> auto.wait(0.5));
        assertTrue(half >= 25 && half <= 27, "wait(0.5) took " + half + " loops");
        int whole = waitLoops(auto -> auto.wait(1));
        assertTrue(whole >= 50 && whole <= 52, "wait(1) took " + whole + " loops");
    }

    /** the loops between the steps on either side of the wait step {@code addWait} adds. */
    private int waitLoops(UnaryOperator<Setlist> addWait) {
        log.clear();
        Setlist auto = addWait.apply(Setlist.named("waits")
            .drive(Composer.startAt(wpiPose(2, 2, 0)).resetOdometry(true).to(3, 2))
            .then(() -> note("before wait")))
            .then(() -> note("after wait"));
        auto.start();
        int waitStarted = -1;
        int waitEnded = -1;
        for (loop = 0; loop < MAX_LOOPS && !auto.isFinished(); loop++) {
            Tempo.update();
            if (waitStarted < 0 && log.contains("before wait")) waitStarted = loop;
            if (waitEnded < 0 && log.contains("after wait")) waitEnded = loop;
            harness.advance();
        }
        assertTrue(auto.isFinished());
        return waitEnded - waitStarted;
    }
    /** an arriveWith command that notes handoff as it starts and finishes after five executes. */
    private Command handoff() {
        return new Command() {
            private int executes;
            @Override public void initialize() {
                executes = 0;
                note("handoff");
            }
            @Override public void execute() { executes++; }
            @Override public boolean isFinished() { return executes >= 5; }
        };
    }

    @Test
    void sharedRunWindowDecisions() throws IOException {
        var fixture = com.google.gson.JsonParser.parseString(Files.readString(
            Path.of("../tests/fixtures/sequencing/runWindows.json"))).getAsJsonObject();
        for (var item : fixture.getAsJsonArray("cases")) {
            var c = item.getAsJsonObject();
            log.clear();
            harness.place(wpiPose(2, 2, 0));
            double started = harness.t;
            String finish = c.get("finish").getAsString();
            String shape = c.has("shape") ? c.get("shape").getAsString() : "leg";
            double from = c.get("from").getAsDouble();
            double to = c.get("to").getAsDouble();
            double point = c.get("point").getAsDouble();
            Runnable onStart = () -> note("start");
            Runnable onEnd = () -> note("end");
            com.tempo.Auto route;
            if (shape.equals("merged") || shape.equals("setlist")) {
                Composer path = Composer.startAt(wpiPose(2, 2, 0)).to(4, 2)
                    .arrival(com.tempo.Arrival.through(1.0));
                if (shape.equals("merged")) {
                    path.run(from, to, onStart, onEnd);
                }
                path.to(6, 2);
                if (shape.equals("merged")) {
                    path.run(point, () -> note("point")).runAfter(() -> note("after"));
                    route = path;
                } else {
                    route = Setlist.named("whole drive").drive(path)
                        .run(from, to, onStart, onEnd)
                        .run(point, () -> note("point"))
                        .runAfter(() -> note("after"));
                }
            } else {
                Composer leg = Composer.startAt(wpiPose(2, 2, 0)).to(6, 2)
                    .run(from, to, onStart, onEnd)
                    .run(point, () -> note("point"))
                    .runAfter(() -> note("after"));
                if (shape.equals("arriveWith")) leg.arriveWith(handoff());
                if (finish.equals("giveUp")) leg.giveUpAfter(Seconds.of(0.2));
                if (finish.equals("deadline")) leg.giveUpAfter(Seconds.of(0.5));
                if (finish.equals("endWhen")) leg.endWhen(() -> harness.t - started >= 0.2);
                route = leg;
            }
            route.start();
            for (int i = 0; i < MAX_LOOPS && !route.isFinished(); i++) {
                Tempo.update();
                harness.advance();
                if (finish.equals("giveUp") || finish.equals("endWhen")) {
                    harness.place(wpiPose(2, 2, 0));
                }
            }
            assertTrue(route.isFinished(), c.get("name").getAsString());
            List<String> expected = new ArrayList<>();
            for (var event : c.getAsJsonArray("events")) expected.add(event.getAsString());
            assertEquals(expected, log, c.get("name").getAsString());
        }
    }

}
