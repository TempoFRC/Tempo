package com.tempo.wpi;

import static com.tempo.TestPoses.wpiPose;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.tempo.Alliance;
import com.tempo.Composer;
import com.tempo.Speed;
import com.tempo.Tempo;
import com.tempo.config.LimitsConfigs;
import com.tempo.config.MecanumConfigs;
import com.tempo.config.ModuleConfigs;
import com.tempo.config.RobotFootprint;
import com.tempo.config.SwerveModules.SDS;
import com.tempo.config.SwerveModules.SdsMk4iGear;
import com.tempo.config.TankConfigs;
import com.tempo.config.TankSideConfigs;
import com.tempo.config.TempoConfig;
import com.tempo.internal.Background;
import com.tempo.internal.ComposerAccess;
import com.tempo.internal.ConfigAccess;
import com.tempo.internal.ConfigHandle;
import com.tempo.internal.CoreSpeeds;
import com.tempo.internal.LiveConfig;
import com.tempo.internal.TempoConsole;
import com.tempo.internal.TestSchedulerPort;
import com.tempo.internal.commands.Lifecycle;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Subsystem;
import java.io.ByteArrayOutputStream;
import java.io.PrintStream;
import java.nio.charset.StandardCharsets;
import java.nio.file.Path;
import java.util.List;
import java.util.Set;
import java.util.concurrent.ConcurrentHashMap;
import java.util.concurrent.CountDownLatch;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.function.Consumer;
import java.util.function.DoubleSupplier;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;

/**
 * what a live change must never do: leave a route unable to run, reach a running route, stick on
 * a value that was refused or overtaken, or run team code on one of Tempo's helper threads.
 */
class LiveGuardsTest {
    private static final Path PACK =
        Path.of("../tests/fixtures/planning/fields/rebuilt2026Legacy.toml");
    private static final Pose2d START = wpiPose(2.0, 2.0, 0.0);
    private static final Translation2d[] OFFSETS = {new Translation2d(0.3, 0.3),
        new Translation2d(0.3, -0.3), new Translation2d(-0.3, 0.3), new Translation2d(-0.3, -0.3)};

    private CountDownLatch helperHeld;

    @AfterEach
    void tearDown() throws Exception {
        releaseHelper();
        awaitHelpers();
        Tempo.stop();
        Setlist.resetForTesting();
        Tempo.resetForTesting();
    }

    private void holdHelper() throws Exception {
        CountDownLatch running = new CountDownLatch(1);
        CountDownLatch release = new CountDownLatch(1);
        helperHeld = release;
        Background.submitUrgent(() -> {
            running.countDown();
            try {
                release.await(20, TimeUnit.SECONDS);
            } catch (InterruptedException interrupted) {
                Thread.currentThread().interrupt();
            }
            return null;
        });
        assertTrue(running.await(10, TimeUnit.SECONDS));
    }

    private void releaseHelper() {
        if (helperHeld != null) {
            helperHeld.countDown();
            helperHeld = null;
        }
    }

    private static void awaitHelpers() throws Exception {
        long deadline = System.nanoTime() + 20_000_000_000L;
        while (!Background.idle() && System.nanoTime() < deadline) {
            Thread.sleep(1);
        }
        assertTrue(Background.idle(), "the helpers finished");
    }

    private static void awaitRebuild() throws Exception {
        long deadline = System.nanoTime() + 20_000_000_000L;
        while (LiveConfig.rebuilding() && System.nanoTime() < deadline) {
            Thread.sleep(1);
        }
        assertFalse(LiveConfig.rebuilding(), "the rebuild landed");
    }

    private static TempoConfig swerve(ModuleConfigs module) {
        return new TempoConfig().withModule(module).withModuleOffsets(OFFSETS).withMass(55.0)
            .withFrame(0.7, 0.7);
    }

    private static ModuleConfigs mk4i() {
        return SDS.MK4i(SdsMk4iGear.L3, DCMotor.getKrakenX60Foc(1), 60.0);
    }

    /** the highest top speed this drive plans Speed.FULL at and refuses Speed.CAREFUL at. */
    private static double topSpeedLosingCareful() {
        for (double speed = 5.04; speed > 2.0; speed -= 0.005) {
            ConfigHandle handle =
                ConfigHandle.of(ConfigAccess.frozen(swerve(mk4i().topSpeed(speed))));
            handle.speed(Speed.FULL.ordinal());
            try {
                handle.speed(Speed.CAREFUL.ordinal());
            } catch (RuntimeException refused) {
                return speed;
            }
        }
        throw new IllegalStateException("no top speed loses Speed.CAREFUL");
    }

    private static List<String> ignoredLines(ByteArrayOutputStream captured) {
        TempoConsole.flush();
        return captured.toString(StandardCharsets.UTF_8).lines()
            .filter(line -> line.startsWith("[Tempo] live config value ignored:")).toList();
    }

    @Test
    void aValueThatLosesASpeedLevelKeepsTheActiveConfig() throws Exception {
        double lost = topSpeedLosingCareful();
        for (boolean onLoop : new boolean[] {true, false}) {
            Tempo.resetForTesting();
            double[] top = {4.6};
            Tempo.configureForTesting(swerve(mk4i().topSpeed(() -> top[0])), PACK);
            Background.loopWaitsForTesting(onLoop);
            TempoConfig before = Tempo.config();
            PrintStream original = System.err;
            ByteArrayOutputStream captured = new ByteArrayOutputStream();
            System.setErr(new PrintStream(captured, true, StandardCharsets.UTF_8));
            List<String> lines;
            try {
                top[0] = lost;
                LiveConfig.pollNow();
                awaitRebuild();
                LiveConfig.pollNow();
                lines = ignoredLines(captured);
            } finally {
                System.setErr(original);
            }
            assertSame(before, Tempo.config(), "on the loop: " + onLoop);
            assertEquals(1, lines.size(), lines.toString());
            assertTrue(lines.get(0).contains("Speed.CAREFUL"), lines.toString());
            Speed.CAREFUL.of(Tempo.config());

            top[0] = 4.58;
            LiveConfig.pollNow();
            awaitRebuild();
            assertEquals(4.58, Tempo.config().moduleConfig().maxDriveSpeedMps());
        }
    }

    @Test
    void aSpeedLevelRefusedFromTheStartBlocksNothing() throws Exception {
        double lost = topSpeedLosingCareful();
        double[] margin = {0.1};
        Tempo.configureForTesting(swerve(mk4i().topSpeed(lost))
            .withObstacleMargin(() -> margin[0]), PACK);
        margin[0] = 0.2;
        assertTrue(LiveConfig.pollNow());
        assertEquals(0.2, Tempo.config().obstacleMarginM());
    }

    private static final class IdleScheduler implements TestSchedulerPort {
        @Override public boolean isScheduled(Command command) { return false; }
        @Override public void schedule(Command command) {}
        @Override public void cancel(Command command) {}
        @Override public Command requiring(Subsystem subsystem) { return null; }
        @Override public Command defaultCommand(Subsystem subsystem) { return null; }
        @Override public Object identity() { return this; }
        @Override public void onCommandEnd(Consumer<Command> action) {}
        @Override public void onCommandInitialize(Consumer<Command> action) {}
        @Override public void onLoopStart(Runnable action) {}
    }

    /** the tick a route stuck 1 m short of its target ends on; -1 where it never does. */
    private int ticksStuckShort(double raiseToleranceTo) {
        Tempo.resetForTesting();
        double[] tolerance = {0.05};
        Tempo.configureForTesting(new TempoConfig().withMecanum(new MecanumConfigs())
            .withFootprint(RobotFootprint.circle(0.4))
            .withLimits(new LimitsConfigs().maxVelocity(3.0).maxAcceleration(4.0))
            .withTolerance(() -> tolerance[0], () -> 3.0), PACK);
        com.tempo.internal.LiveAlliance.sourceForTesting(() -> Alliance.BLUE);
        WarmSelection.resetForTesting();
        double[] clock = {0.0};
        Pose2d[] pose = {START};
        Composer route = Composer.startAt(START).originAlliance(Alliance.BLUE).to(10.0, 2.0);
        RouteCommand command = new RouteCommand(new Subsystem() {}, () -> pose[0],
            reset -> pose[0] = reset, speeds -> { }, () -> ComposerAccess.newRuntime(route),
            RouteCommand.ResetPolicy.FORCE_RESET, () -> clock[0], new IdleScheduler().neutral())
            .waitsForBuildsForTesting(true);
        command.initialize(clock[0]);
        try {
            for (int tick = 0; tick < 3000; tick++) {
                clock[0] += 0.02;
                pose[0] = wpiPose(Math.min(9.0, 2.0 + tick * 0.04), 2.0, 0.0);
                if (tick == 150) {
                    tolerance[0] = raiseToleranceTo;
                }
                command.execute();
                if (command.isFinished()) {
                    assertEquals(0.05, command.auto().coordination().builtConfig()
                        .defaultTranslationToleranceM());
                    return tick;
                }
            }
            return -1;
        } finally {
            command.end(true);
        }
    }

    @Test
    void aRunningRouteKeepsTheToleranceItWasBuiltWith() {
        int unchanged = ticksStuckShort(0.05);
        assertTrue(unchanged > 0, "the stall watchdog ends a blocked leg");
        assertEquals(unchanged, ticksStuckShort(1.5), "a raised tolerance does not reach the run");
    }

    @Test
    void aRefusedAnswerNeverBecomesTheLastGoodValue() {
        double[] top = {4.6};
        boolean[] throwing = {false};
        double[] margin = {0.1};
        DoubleSupplier topSpeed = () -> {
            if (throwing[0]) {
                throw new IllegalStateException("dashboard offline");
            }
            return top[0];
        };
        Tempo.configureForTesting(swerve(mk4i().topSpeed(topSpeed))
            .withObstacleMargin(() -> margin[0]), PACK);
        TempoConfig before = Tempo.config();
        PrintStream original = System.err;
        System.setErr(new PrintStream(new ByteArrayOutputStream(), true, StandardCharsets.UTF_8));
        try {
            // a number on its own, which the drive cannot move on
            top[0] = 1.0;
            assertFalse(LiveConfig.pollNow());
            assertSame(before, Tempo.config());
            throwing[0] = true;
            assertFalse(LiveConfig.pollNow());
            margin[0] = 0.2;
            assertTrue(LiveConfig.pollNow(), "the margin applies on the last installed top speed");
            TempoConsole.flush();
        } finally {
            System.setErr(original);
        }
        assertEquals(0.2, Tempo.config().obstacleMarginM());
        assertEquals(4.6, Tempo.config().moduleConfig().maxDriveSpeedMps());
    }

    private static TankSideConfigs tankSide() {
        return new TankSideConfigs().motor(DCMotor.getKrakenX60Foc(1)).ratio(8.45).motorCount(2)
            .wheelRadius(0.0762).statorCurrentLimit(60.0);
    }

    @Test
    void anInfiniteTurnLimitOnTankOrMecanumKeepsOnlyThatSetting() {
        TempoConfig[] drives = {
            new TempoConfig().withMecanum(new MecanumConfigs())
                .withFootprint(RobotFootprint.circle(0.4)),
            new TempoConfig().withTank(new TankConfigs().left(tankSide()).right(tankSide())
                .topSpeed(5.5).trackWidth(0.6)).withMass(55.0)
                .withFootprint(RobotFootprint.circle(0.3))};
        for (boolean turnRate : new boolean[] {true, false}) {
            for (TempoConfig drive : drives) {
                Tempo.resetForTesting();
                double[] speed = {3.0};
                double[] turn = {2.0};
                LimitsConfigs limits = new LimitsConfigs().maxVelocity(() -> speed[0])
                    .maxAcceleration(4.0);
                if (turnRate) {
                    limits.maxAngularVelocity(() -> turn[0]);
                } else {
                    limits.maxAngularAcceleration(() -> turn[0]);
                }
                Tempo.configureForTesting(drive.withLimits(limits), PACK);
                PrintStream original = System.err;
                ByteArrayOutputStream captured = new ByteArrayOutputStream();
                System.setErr(new PrintStream(captured, true, StandardCharsets.UTF_8));
                List<String> lines;
                try {
                    turn[0] = Double.POSITIVE_INFINITY;
                    speed[0] = 2.5;
                    assertTrue(LiveConfig.pollNow(), "the speed applies beside the bad turn limit");
                    speed[0] = 2.0;
                    assertTrue(LiveConfig.pollNow());
                    lines = ignoredLines(captured);
                } finally {
                    System.setErr(original);
                }
                assertEquals(2.0, Tempo.config().constraints().maxVelocityMps());
                assertEquals(2.0, turnRate ? Tempo.config().constraints().maxAngularVelocityRadS()
                    : Tempo.config().constraints().maxAngularAccelerationRadS2());
                assertEquals(1, lines.size(), lines.toString());
                assertTrue(lines.get(0).contains(turnRate ? "limits.maxAngularVelocity: "
                    : "limits.maxAngularAcceleration: "), lines.toString());
            }
        }
    }

    @Test
    void anOvertakenBuildDoesNotInstallWhenTheNewestAnswerIsRefused() throws Exception {
        double[] top = {4.6};
        Tempo.configureForTesting(swerve(mk4i().topSpeed(() -> top[0])), PACK);
        Background.loopWaitsForTesting(false);
        TempoConfig before = Tempo.config();
        PrintStream original = System.err;
        System.setErr(new PrintStream(new ByteArrayOutputStream(), true, StandardCharsets.UTF_8));
        try {
            holdHelper();
            top[0] = 4.7;
            assertFalse(LiveConfig.pollNow());
            top[0] = 1.0;
            assertFalse(LiveConfig.pollNow());
            releaseHelper();
            long deadline = System.nanoTime() + 20_000_000_000L;
            while (LiveConfig.rebuilding() && System.nanoTime() < deadline) {
                assertEquals(4.6, Tempo.config().moduleConfig().maxDriveSpeedMps());
                Thread.sleep(1);
            }
            TempoConsole.flush();
        } finally {
            System.setErr(original);
        }
        assertSame(before, Tempo.config());
    }

    @Test
    void anAnswerBackOnTheInstalledValueDropsTheBuildInFlight() throws Exception {
        double[] top = {4.6};
        Tempo.configureForTesting(swerve(mk4i().topSpeed(() -> top[0])), PACK);
        Background.loopWaitsForTesting(false);
        TempoConfig before = Tempo.config();
        holdHelper();
        top[0] = 4.7;
        assertFalse(LiveConfig.pollNow());
        top[0] = 4.6;
        assertFalse(LiveConfig.pollNow());
        releaseHelper();
        awaitRebuild();
        assertSame(before, Tempo.config());
    }

    /** a team's own motor class, whose methods are team code. */
    private static final class TeamMotor extends DCMotor {
        private final Set<String> threads;

        TeamMotor(DCMotor motor, Set<String> threads) {
            super(motor.nominalVoltageVolts, motor.stallTorqueNewtonMeters, motor.stallCurrentAmps,
                motor.freeCurrentAmps, motor.freeSpeedRadPerSec, 1);
            this.threads = threads;
        }

        @Override public DCMotor withReduction(double ratio) {
            threads.add(Thread.currentThread().getName());
            return super.withReduction(ratio);
        }
    }

    @Test
    void aTeamMotorClassRunsOnlyOnTheLoop() throws Exception {
        Set<String> threads = ConcurrentHashMap.newKeySet();
        double[] grip = {1.2};
        Tempo.configureForTesting(swerve(new ModuleConfigs().wheelRadius(0.0508).ratio(6.12)
            .motor(new TeamMotor(DCMotor.getKrakenX60Foc(1), threads)).statorCurrentLimit(60.0)
            .cof(() -> grip[0])), PACK);
        Background.loopWaitsForTesting(false);
        grip[0] = 1.0;
        assertTrue(LiveConfig.pollNow(), "this drive's rebuild runs here, on the loop");
        assertEquals(1.0, Tempo.config().moduleConfig().wheelCof());
        TempoConfig active = Tempo.config();
        var read = Background.submitUrgent(() -> ConfigHandle.blob(active));
        awaitHelpers();
        assertTrue(read.isDone() && !read.failed());
        assertEquals(Set.of(Thread.currentThread().getName()), threads);
    }

    /** a team command that notes which threads ask it what a freeze asks. */
    private static class TeamCommand extends Command {
        private final Set<String> threads;

        TeamCommand(Set<String> threads, Subsystem... requirements) {
            this.threads = threads;
            addRequirements(requirements);
        }

        void asked() {
            threads.add(Thread.currentThread().getName());
        }

        // raw, so this compiles over the neutral command the 2027 suite translates it to
        @SuppressWarnings({"rawtypes", "unchecked"})
        @Override public Set getRequirements() {
            asked();
            return super.getRequirements();
        }

        @Override public String getName() {
            asked();
            return super.getName();
        }

        @Override public boolean runsWhenDisabled() {
            asked();
            return false;
        }

        @Override public InterruptionBehavior getInterruptionBehavior() {
            asked();
            return InterruptionBehavior.kCancelSelf;
        }

        @Override public boolean isFinished() {
            return true;
        }
    }

    // what each question to a slow command costs the loop, and the most a loop may ask: its 1 ms
    // budget, one command's questions past it, and a second window where a loop straddles two
    private static final long ASK_NS = 20_000L;
    // the requirements as it is wrapped, then its name, requirements, runsWhenDisabled and
    // interruption behavior
    private static final int QUESTIONS_PER_COMMAND = 5;
    private static final int MOST_ASKS_IN_A_LOOP = 2 * ((int) (1_000_000L / ASK_NS) + 5);

    private static final class SlowCommand extends TeamCommand {
        private final AtomicInteger asks;

        SlowCommand(AtomicInteger asks) {
            this(asks, ConcurrentHashMap.newKeySet());
        }

        SlowCommand(AtomicInteger asks, Set<String> threads) {
            super(threads);
            this.asks = asks;
        }

        @Override void asked() {
            super.asked();
            asks.incrementAndGet();
            long end = System.nanoTime() + ASK_NS;
            while (System.nanoTime() < end) {
                Thread.onSpinWait();
            }
        }
    }

    /**
     * the 2027 suite translates a WPILib command to Tempo's neutral one, which is not team code;
     * CommandsV2Test and CommandsV3Test hold this guard on the real commands there.
     */
    private static void assumeRealCommands() {
        org.junit.jupiter.api.Assumptions.assumeFalse(
            (Object) new TeamCommand(ConcurrentHashMap.newKeySet())
                instanceof com.tempo.internal.commands.Lifecycle);
    }

    private void bindDisabledRobot(double[] clock) {
        Tempo.configureForTesting(new TempoConfig().withMecanum(new MecanumConfigs())
            .withFootprint(RobotFootprint.circle(0.4))
            .withLimits(new LimitsConfigs().maxVelocity(3.0).maxAcceleration(4.0)), PACK);
        com.tempo.internal.LiveAlliance.sourceForTesting(() -> Alliance.BLUE);
        WarmSelection.resetForTesting();
        Setlist.resetForTesting();
        com.tempo.internal.DirectRuns.disabledSourceForTesting(() -> false);
        com.tempo.internal.AutoRegistry.setDisabledForTesting(() -> true);
        com.tempo.internal.AutoRegistry.setHelpersIdleForTesting(() -> true);
        Background.loopWaitsForTesting(false);
        Setlist.setSchedulerPortForTesting(new IdleScheduler().neutral());
        Setlist.setClockForTesting(() -> clock[0]);
        Setlist.configure(() -> START, reset -> { }, speeds -> { });
    }

    private static void prePlanUntilFrozen(Setlist auto, Composer route, double[] clock)
            throws Exception {
        com.tempo.TempoAutos.prePlan(() -> auto);
        for (int loop = 0; loop < 2000 && !(route.isFrozen() && Background.idle()); loop++) {
            clock[0] += 0.02;
            Tempo.update();
            Thread.sleep(1);
        }
        assertTrue(route.isFrozen(), "the pick froze");
    }

    @Test
    void aFreezeOnTheHelperAsksTeamCommandsNothing() throws Exception {
        assumeRealCommands();
        double[] clock = {0.0};
        bindDisabledRobot(clock);
        Set<String> commands = ConcurrentHashMap.newKeySet();
        Set<String> freezes = ConcurrentHashMap.newKeySet();
        Subsystem arm = new Subsystem() {};
        Subsystem wrist = new Subsystem() {};
        Composer route = Composer.startAt(START).originAlliance(Alliance.BLUE).to(5.0, 2.0)
            .runBefore(new TeamCommand(commands, arm))
            .runBefore(new com.tempo.internal.commands.Lifecycle() {
                @Override public Set<Object> getRequirements() {
                    freezes.add(Thread.currentThread().getName());
                    return super.getRequirements();
                }
            })
            .run(0.5, new TeamCommand(commands, wrist))
            .runAfter(new TeamCommand(commands));
        Setlist auto = Setlist.named("teamCommands").drive(route)
            .runAfter(new TeamCommand(commands, wrist))
            .then(new TeamCommand(commands))
            .parallel(new TeamCommand(commands, arm), new TeamCommand(commands, wrist))
            .sequence(new TeamCommand(commands), new TeamCommand(commands))
            .race(new TeamCommand(commands), new TeamCommand(commands))
            .deadline(new TeamCommand(commands), new TeamCommand(commands));
        prePlanUntilFrozen(auto, route, clock);
        assertTrue(freezes.contains("TempoUrgent"), "the freeze ran on the helper: " + freezes);
        assertEquals(Set.of(Thread.currentThread().getName()), commands);
    }

    @Test
    void aCommandReadWithinTheBudgetIsNotReadAgainByACapture() throws Exception {
        assumeRealCommands();
        double[] clock = {0.0};
        bindDisabledRobot(clock);
        AtomicInteger asks = new AtomicInteger();
        Composer route = Composer.startAt(START).originAlliance(Alliance.BLUE).to(5.0, 2.0);
        Setlist many = Setlist.named("manyCommands").drive(route);
        for (int i = 0; i < 300; i++) many = many.then(new SlowCommand(asks));
        Setlist auto = many;
        com.tempo.TempoAutos.prePlan(() -> auto);
        asks.set(0);
        int most = 0;
        for (int loop = 0; loop < 4000 && !(route.isFrozen() && Background.idle()); loop++) {
            clock[0] += 0.02;
            Tempo.update();
            most = Math.max(most, asks.getAndSet(0));
            Thread.sleep(1);
        }
        assertTrue(route.isFrozen(), "the pick froze");
        assertTrue(most > 0, "the loop read the commands");
        assertTrue(most <= MOST_ASKS_IN_A_LOOP, "one loop asked " + most);

        asks.set(0);
        com.tempo.internal.BuildInputs.capture().release();
        assertEquals(0, asks.get(), "a capture read the commands again");
    }

    // reads what earlier tests left, and leaves this loop's budget whole
    private static void finishCommandReads() throws InterruptedException {
        while (!Lifecycle.readNewInputsOnLoop()) {
            Thread.sleep(16);
        }
        Thread.sleep(16);
    }

    @Test
    void aCaptureStaysInItsBudgetAndReadsEachNewCommandOnce() throws Exception {
        assumeRealCommands();
        double[] clock = {0.0};
        bindDisabledRobot(clock);
        finishCommandReads();
        AtomicInteger asks = new AtomicInteger();
        List<Lifecycle> held = new java.util.ArrayList<>();
        for (int i = 0; i < 300; i++) held.add(Lifecycle.from(new SlowCommand(asks)));
        com.tempo.internal.BuildInputs.capture().release();
        int first = asks.getAndSet(0);
        assertTrue(first > 0 && first <= MOST_ASKS_IN_A_LOOP, "one capture asked " + first);
        int total = first;
        boolean done = false;
        for (int loop = 0; loop < 2000 && !done; loop++) {
            Thread.sleep(16);
            done = Lifecycle.readNewInputsOnLoop();
            int asked = asks.getAndSet(0);
            assertTrue(asked <= MOST_ASKS_IN_A_LOOP, "one loop asked " + asked);
            total += asked;
        }
        assertTrue(done, "the reads finished");
        assertEquals(300 * QUESTIONS_PER_COMMAND, total, "each command was read once");
        assertEquals(300, held.size());
    }

    @Test
    void aStartDoesNotWaitOnTheReadBudget() throws Exception {
        assumeRealCommands();
        double[] clock = {0.0};
        bindDisabledRobot(clock);
        finishCommandReads();
        AtomicInteger others = new AtomicInteger();
        List<Lifecycle> held = new java.util.ArrayList<>();
        for (int i = 0; i < 400; i++) held.add(Lifecycle.from(new SlowCommand(others)));
        AtomicInteger own = new AtomicInteger();
        Set<String> ownThreads = ConcurrentHashMap.newKeySet();
        Composer route = Composer.startAt(START).originAlliance(Alliance.BLUE).to(5.0, 2.0);
        for (int i = 0; i < 60; i++) route.run(0.5, new SlowCommand(own, ownThreads));
        RouteCommand command = new RouteCommand(new Subsystem() {}, () -> START, reset -> { },
            speeds -> { }, () -> ComposerAccess.newRuntime(route),
            RouteCommand.ResetPolicy.AUTHORED, () -> clock[0], new IdleScheduler().neutral());
        ByteArrayOutputStream printed = new ByteArrayOutputStream();
        PrintStream original = System.err;
        System.setErr(new PrintStream(printed, true, StandardCharsets.UTF_8));
        try {
            command.initialize(clock[0]);
            for (int loop = 0; loop < 5000 && command.startPendingForTesting(); loop++) {
                Thread.sleep(1);
                clock[0] += 0.02;
                command.execute();
            }
            TempoConsole.flush();
            assertFalse(command.startPendingForTesting(), "the start never went ahead");
            assertNotNull(command.auto(), () -> "the route started: "
                + printed.toString(StandardCharsets.UTF_8));
            assertTrue(others.get() < 400 * QUESTIONS_PER_COMMAND,
                "the start waited for other commands: " + others.get());
            assertTrue(own.get() > 0, "the route's own commands were read");
            assertEquals(Set.of(Thread.currentThread().getName()), ownThreads);
        } finally {
            System.setErr(original);
            command.end(true);
        }
        TempoConsole.flush();
        assertFalse(printed.toString(StandardCharsets.UTF_8).contains("could not be built"),
            printed.toString(StandardCharsets.UTF_8));
        assertEquals(400, held.size());
    }

    @Test
    void aCommandTheLoopCouldNotReadSendsTheFreezeBackToTheLoop() throws Exception {
        assumeRealCommands();
        double[] clock = {0.0};
        bindDisabledRobot(clock);
        Set<String> commands = ConcurrentHashMap.newKeySet();
        boolean[] first = {true};
        Command flaky = new TeamCommand(commands) {
            @Override public String getName() {
                asked();
                if (first[0]) {
                    first[0] = false;
                    throw new IllegalStateException("not ready yet");
                }
                return "flaky";
            }
        };
        Composer route = Composer.startAt(START).originAlliance(Alliance.BLUE).to(5.0, 2.0)
            .runBefore(flaky);
        Setlist auto = Setlist.named("flakyCommand").drive(route);
        prePlanUntilFrozen(auto, route, clock);
        assertNotNull(auto);
        assertEquals(Set.of(Thread.currentThread().getName()), commands);
    }
}
