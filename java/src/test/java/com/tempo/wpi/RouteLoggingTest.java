package com.tempo.wpi;

import com.tempo.config.TestConfigs;
import static com.tempo.testcommands.TestCommands.*;

import com.tempo.internal.CoreSpeeds;

import static com.tempo.TestPoses.wpiPose;

import edu.wpi.first.math.geometry.Pose2d;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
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
import com.tempo.internal.TestSchedulerPort;
import com.tempo.logging.TempoArrival;
import com.tempo.logging.TempoCommandEvent;
import com.tempo.logging.TempoGiveUp;
import com.tempo.logging.TempoLogSink;
import com.tempo.logging.TempoLogging;
import com.tempo.logging.TempoReplan;
import com.tempo.logging.TempoState;
import com.tempo.logging.TempoTiming;
import com.tempo.logging.TempoWarning;
import com.tempo.logging.TempoZone;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Subsystem;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.function.Consumer;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/**
 * what a route command hands the logging consumers {@link TempoLogging} installed: nothing
 * without them, the per-loop items every loop, the path only when the core's plan key says
 * another plan stands, the core's events as they happen, and the state when it changes.
 */
class RouteLoggingTest {
    private static final Pose2d START = wpiPose(2.0, 10.0, 0.0);
    private static final double TICK_S = 0.02;
    @TempDir Path scratch;

    @BeforeEach
    void setUp() throws Exception {
        Path pack = scratch.resolve("pack.toml");
        Files.writeString(pack, """
            [meta]
            name = "RouteLogging"
            year = 2026
            schemaVersion = 1
            tempoVersion = "^1.0"
            [field]
            lengthM = 20.0
            widthM = 20.0
            origin = "alwaysBlue"
            [[field.obstacles]]
            id = "pillar"
            type = "rectangle"
            minM = [9.0, 1.0]
            maxM = [10.0, 2.0]
            alliance = "neutral"
            [mirroring.alliance]
            strategy = "centerRotate"
            fieldCenterM = [10.0, 10.0]
            [mirroring.naming]
            allianceSwaps = []
            symmetrySwaps = []
            """);
        Tempo.configureForTesting(TestConfigs.exact(ReplanSettings.defaults(),
            TrajectoryConstraints.defaults(), FollowerGains.defaults(),
            RobotFootprint.circle(0.4)), pack);
    }

    @AfterEach void tearDown() { Tempo.resetForTesting(); }

    /** a scheduler that never has anything scheduled. */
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

    /** a route command on a fake clock and a robot that follows its command exactly. */
    private static final class Rig {
        final RouteCommand command;
        double t;
        Pose2d pose = START;
        double shoveY;
        int loops;
        private CoreSpeeds lastSpeeds = CoreSpeeds.ZERO;

        Rig(Composer route) {
            command = new RouteCommand(new Subsystem() {},
                () -> wpiPose(pose.getX(), pose.getY() + shoveY, pose.getRotation().getRadians()),
                reset -> {}, speeds -> lastSpeeds = CoreSpeeds.of(speeds),
                () -> ComposerAccess.newRuntime(route),
                RouteCommand.ResetPolicy.FORCE_RESET, () -> t, new IdleScheduler().neutral());
            command.setName("Rig");
        }

        void start() {
            command.initialize(t);
        }

        /** one loop: execute, then the robot moves under what was commanded. */
        void step() {
            command.execute();
            loops++;
            double cos = Math.cos(pose.getRotation().getRadians());
            double sin = Math.sin(pose.getRotation().getRadians());
            pose = wpiPose(pose.getX() + (lastSpeeds.vxMps() * cos - lastSpeeds.vyMps() * sin) * TICK_S, pose.getY() + (lastSpeeds.vxMps() * sin + lastSpeeds.vyMps() * cos) * TICK_S, pose.getRotation().getRadians() + lastSpeeds.omegaRadPs() * TICK_S);
            t += TICK_S;
        }

        void runToEnd(int limit) {
            for (int i = 0; i < limit && !command.isFinished(); i++) {
                step();
            }
        }
    }

    private static Composer straight() {
        return Composer.startAt(START).originAlliance(Alliance.NEUTRAL).to(16.0, 10.0);
    }

    /** every value a sink was given, in order, as key and value. */
    private static final class RecordingSink implements TempoLogSink {
        record Entry(String key, Object value) {}
        final List<Entry> entries = new ArrayList<>();

        @Override public void pose(String key, Pose2d value) {
            entries.add(new Entry(key, value));
        }
        @Override public void poses(String key, Pose2d[] value) {
            entries.add(new Entry(key, value));
        }
        @Override public void number(String key, double value) {
            entries.add(new Entry(key, value));
        }
        @Override public void text(String key, String value) {
            entries.add(new Entry(key, value));
        }
        @Override public void flag(String key, boolean value) {
            entries.add(new Entry(key, value));
        }

        List<String> keys() {
            return entries.stream().map(Entry::key).distinct().toList();
        }

        Object last(String key) {
            for (int i = entries.size() - 1; i >= 0; i--) {
                if (entries.get(i).key().equals(key)) return entries.get(i).value();
            }
            return null;
        }
    }

    private static String captureErr(Runnable body) {
        java.io.PrintStream original = System.err;
        java.io.ByteArrayOutputStream captured = new java.io.ByteArrayOutputStream();
        System.setErr(new java.io.PrintStream(captured, true,
            java.nio.charset.StandardCharsets.UTF_8));
        try {
            body.run();
            com.tempo.internal.TempoConsole.flush();
        } finally {
            System.setErr(original);
        }
        return captured.toString(java.nio.charset.StandardCharsets.UTF_8);
    }

    /**
     * a route whose second leg, planned on its own for its other limits, turns back on the
     * first, a corner it cannot carry speed through, and whose limits exceed Speed.FULL: a core
     * warning and a line the binding prints.
     */
    private static String runCornerRoute(double y) {
        return captureErr(() -> {
            Rig rig = new Rig(Composer.startAt(wpiPose(2.0, y, 0.0)).originAlliance(Alliance.NEUTRAL)
                .limits(100, 100, 100).to(6.0, y).arrival(Arrival.through(0.8))
                .limits(90, 90, 2.0).to(2.5, y));
            rig.start();
            for (int i = 0; i < 5; i++) rig.step();
            rig.command.end(true);
        });
    }

    /** the text of the warnings the core has queued for {@code auto}, read at {@code nowS}. */
    private static String queuedWarnings(com.tempo.internal.AutoCoordination auto, double nowS) {
        byte[] text = new byte[4096];
        auto.readLog(nowS, new double[21], new double[16 * 8], text);
        return new String(text, java.nio.charset.StandardCharsets.UTF_8);
    }

    /**
     * a route with no start pose, pre-planned from where the robot is parked, whose first leg
     * gives up after a time and so ends its own plan: the corner at that leg's end turns 180
     * degrees from the parked pose, a start a Setlist's later route never drives from. The core
     * says nothing of it until the route's first tick, and says it then, where the route does
     * start from that pose. The same route from an authored start says it as it is built.
     */
    @Test
    void aLiveStartHoldsTheFirstCornersAdviceUntilTheRouteTicks() {
        Pose2d parked = wpiPose(6.0, 14.0, Math.PI);
        Composer path = Tempo.to(3.0, 14.0)
            .giveUpAfter(edu.wpi.first.units.Units.Seconds.of(2)).to(5.5, 14.0);
        TempoAuto liveAuto = ComposerAccess.newReplayRuntime(path);
        var live = liveAuto.coordination();
        assertTrue(live.awaitsLiveStart());
        live.startFrom(com.tempo.internal.CorePose.of(parked));
        live.setLogMask(1 << 13);
        live.warmStep();
        assertFalse(queuedWarnings(live, 0.0).contains("carries no speed"),
            "the advice read the parked pose before the route ticked");
        live.tick(com.tempo.internal.CorePose.of(parked), 0.0);
        assertTrue(queuedWarnings(live, 0.0).contains("carries no speed into leg 2"),
            "the route's first tick said nothing of its corner");
        liveAuto.close();

        Composer authored = Composer.startAt(parked).originAlliance(Alliance.NEUTRAL)
            .to(3.0, 14.0).giveUpAfter(edu.wpi.first.units.Units.Seconds.of(2)).to(5.5, 14.0);
        TempoAuto fixedAuto = ComposerAccess.newReplayRuntime(authored);
        var fixed = fixedAuto.coordination();
        fixed.setLogMask(1 << 13);
        fixed.warmStep();
        assertTrue(queuedWarnings(fixed, 0.0).contains("carries no speed into leg 2"),
            "an authored start held back its advice");
        fixedAuto.close();
    }

    @Test
    void aSilencedWarningPrintsNothingAndItsEventStillArrives() {
        List<TempoWarning> warnings = new ArrayList<>();
        TempoLogging.warnings(warnings::add).apply();
        TempoLogging.silence(TempoWarning.Code.ARRIVAL, true);
        TempoLogging.silenceConsole(true);
        try {
            var core = com.tempo.internal.ConsoleSettings.coreSettings().getAsJsonObject();
            assertTrue(core.get("quiet").getAsBoolean(), core.toString());
            assertEquals("[\"planWait\",\"arrival\"]", core.get("silenced").toString());
            String console = runCornerRoute(5.0);
            assertTrue(warnings.stream().anyMatch(w -> w.code() == TempoWarning.Code.ARRIVAL
                && w.message().contains("carries no speed into leg 2")), warnings.toString());
            assertFalse(console.contains("[Tempo]"), console);
        } finally {
            TempoLogging.silenceConsole(false);
            TempoLogging.silence(TempoWarning.Code.ARRIVAL, false);
        }
        var core = com.tempo.internal.ConsoleSettings.coreSettings().getAsJsonObject();
        assertFalse(core.get("quiet").getAsBoolean(), core.toString());
        assertEquals("[\"planWait\"]", core.get("silenced").toString());
        assertTrue(runCornerRoute(12.0).contains("asks for more than this drivetrain's Speed.FULL"));
    }

    @Test
    void withNothingAppliedNoConsumerRunsAndTheCoreLogsNothing() {
        List<Object> seen = new ArrayList<>();
        TempoLogging.pose(seen::add).apply();
        TempoLogging.off();
        Rig rig = new Rig(straight());
        rig.start();
        for (int i = 0; i < 30; i++) rig.step();
        assertTrue(seen.isEmpty());
        rig.command.end(true);
    }

    @Test
    void perLoopItemsArriveEveryLoopAndThePathOnlyWhenThePlanChanges() {
        List<Pose2d> poses = new ArrayList<>();
        List<Pose2d> planned = new ArrayList<>();
        List<ChassisSpeeds> speeds = new ArrayList<>();
        List<Pose2d[]> paths = new ArrayList<>();
        TempoLogging.pose(poses::add).plannedPose(planned::add).speeds(speeds::add)
            .path(paths::add).apply();
        Rig rig = new Rig(straight());
        rig.start();
        for (int i = 0; i < 60; i++) rig.step();
        assertEquals(60, poses.size());
        assertEquals(60, speeds.size());
        assertTrue(planned.size() >= 55, "the planned pose arrives while the leg drives");
        assertEquals(1, paths.size(), "one path while one plan stands");
        assertEquals(RouteLog.PATH_SAMPLES, paths.get(0).length);
        assertEquals(START.getX(), paths.get(0)[0].getX(), 1e-9);
        assertEquals(rig.lastSpeeds.vxMps(), speeds.get(59).vxMetersPerSecond, 0.0);
        rig.command.end(true);
        // a new run hands the path over again
        rig.pose = START;
        rig.start();
        rig.step();
        assertEquals(2, paths.size());
        rig.command.end(true);
    }

    /**
     * a run whose first loop holds the robot at rest before its plan drives hands the consumer
     * zero planned speeds there, so a dashboard key never shows the speeds of the run
     * cancelled before it while the state already names the new run.
     */
    @Test
    void aLoopHeldBeforeThePlanDrivesHandsOverZeroPlannedSpeeds() {
        List<ChassisSpeeds> planned = new ArrayList<>();
        List<TempoState> states = new ArrayList<>();
        TempoLogging.plannedSpeeds(planned::add).state(states::add).apply();
        Rig cancelled = new Rig(straight());
        cancelled.start();
        for (int i = 0; i < 60; i++) cancelled.step();
        cancelled.command.end(true);
        ChassisSpeeds last = planned.get(planned.size() - 1);
        assertTrue(Math.hypot(last.vxMetersPerSecond, last.vyMetersPerSecond) > 1.0,
            "the cancelled run was planned at speed: " + last);

        Rig next = new Rig(Composer.startAt(START).originAlliance(Alliance.NEUTRAL)
            .to(16.0, 10.0).runBefore(() -> {}));
        next.start();
        int heard = planned.size();
        next.step();
        assertEquals(TempoAuto.Phase.PRE_BLOCKING, states.get(states.size() - 1).phase());
        assertEquals(heard + 1, planned.size(), "the held loop hands planned speeds over");
        assertEquals(new ChassisSpeeds(), planned.get(planned.size() - 1));
        for (int i = 0; i < 30; i++) {
            heard = planned.size();
            next.step();
            assertEquals(heard + 1, planned.size(), "planned speeds arrive every loop");
        }
        assertEquals(TempoAuto.Phase.DRIVING, states.get(states.size() - 1).phase());
        next.command.end(true);
    }

    @Test
    void aShoveReplansAndSaysWhyAndThePathFollowsOnTheSameLoop() {
        List<TempoReplan> replans = new ArrayList<>();
        List<Integer> replanLoops = new ArrayList<>();
        List<Integer> pathLoops = new ArrayList<>();
        Rig rig = new Rig(straight());
        TempoLogging.replans(replan -> {
            replans.add(replan);
            replanLoops.add(rig.loops);
        }).path(path -> pathLoops.add(rig.loops)).apply();
        rig.start();
        for (int tick = 1; tick <= 1000 && replans.isEmpty(); tick++) {
            rig.step();
            if (rig.pose.getX() > 7.0) {
                rig.shoveY = 0.6; // over the 0.25 m drift threshold, under the 0.75 m jump
            }
        }
        assertFalse(replans.isEmpty(), "the shove must replan");
        TempoReplan replan = replans.get(0);
        assertEquals(0, replan.leg());
        assertTrue(replan.installed());
        assertTrue(replan.reason() == TempoReplan.Reason.OFF_PATH
            || replan.reason() == TempoReplan.Reason.BEHIND_SCHEDULE, replan.toString());
        assertTrue(pathLoops.contains(replanLoops.get(0)),
            "the new path is handed over on the loop the replan lands");
        rig.command.end(true);
    }

    @Test
    void aLegThatEndsReportsItsArrivalAndTheStateFollowsThePhases() {
        List<TempoArrival> arrivals = new ArrayList<>();
        List<TempoState> states = new ArrayList<>();
        TempoLogging.arrivals(arrivals::add).state(states::add).apply();
        Composer route = Composer.startAt(START).originAlliance(Alliance.NEUTRAL)
            .to(6.0, 10.0).to(6.0, 13.0);
        Rig rig = new Rig(route);
        rig.start();
        rig.runToEnd(2000);
        assertTrue(rig.command.isFinished());
        assertFalse(arrivals.isEmpty());
        TempoArrival last = arrivals.get(arrivals.size() - 1);
        assertEquals(1, last.leg());
        assertTrue(last.reached(), last.toString());
        assertTrue(last.translationErrorMeters() < 0.05, last.toString());
        assertEquals(new TempoState("Rig", 0, 0, TempoAuto.Phase.DRIVING), states.get(0));
        assertTrue(states.stream().anyMatch(s -> s.waypoint() == 1));
        for (int i = 1; i < states.size(); i++) {
            assertFalse(states.get(i).equals(states.get(i - 1)), "a state is handed over once");
        }
        rig.command.end(true);
    }

    @Test
    void aRouteInterruptedMidLegEndsItsStateCancelled() {
        List<TempoState> states = new ArrayList<>();
        TempoLogging.state(states::add).apply();
        Composer route = Composer.startAt(START).originAlliance(Alliance.NEUTRAL).to(14.0, 10.0);
        Rig rig = new Rig(route);
        rig.start();
        for (int i = 0; i < 20; i++) {
            rig.step();
        }
        assertEquals(TempoAuto.Phase.DRIVING, states.get(states.size() - 1).phase());
        rig.command.end(true);
        assertEquals(new TempoState("Rig", 0, 0, TempoAuto.Phase.CANCELLED),
            states.get(states.size() - 1));
        int heard = states.size();
        rig.command.end(true);
        assertEquals(heard, states.size(), "a cancel is handed over once");
    }

    @Test
    void aRouteThatFinishesEndsItsStateDoneNotCancelled() {
        List<TempoState> states = new ArrayList<>();
        TempoLogging.state(states::add).apply();
        Composer route = Composer.startAt(START).originAlliance(Alliance.NEUTRAL).to(6.0, 10.0);
        Rig rig = new Rig(route);
        rig.start();
        rig.runToEnd(2000);
        assertTrue(rig.command.isFinished());
        rig.command.end(false);
        assertEquals(TempoAuto.Phase.DONE, states.get(states.size() - 1).phase());
    }

    @Test
    void aLegThatRunsOutOfTimeGivesUp() {
        List<TempoGiveUp> giveUps = new ArrayList<>();
        TempoLogging.giveUps(giveUps::add).apply();
        Composer route = Composer.startAt(START).originAlliance(Alliance.NEUTRAL)
            .to(16.0, 10.0).giveUpAfter(edu.wpi.first.units.Units.Seconds.of(0.5));
        Rig rig = new Rig(route);
        rig.start();
        rig.runToEnd(200);
        assertEquals(1, giveUps.size());
        assertEquals(TempoGiveUp.Cause.TIMEOUT, giveUps.get(0).cause());
        assertNotNull(giveUps.get(0).pose());
        rig.command.end(true);
    }

    @Test
    void aStartedHookIsACommandEvent() {
        List<TempoCommandEvent> commands = new ArrayList<>();
        TempoLogging.commands(commands::add).apply();
        Command after = new Command() {
            @Override public boolean isFinished() { return true; }
        };
        after.setName("Score");
        Composer route = Composer.startAt(START).originAlliance(Alliance.NEUTRAL)
            .to(6.0, 10.0).runAfter(after);
        Rig rig = new Rig(route);
        rig.start();
        rig.runToEnd(2000);
        assertEquals(List.of(new TempoCommandEvent("Score", 0)), commands);
        rig.command.end(true);
    }

    @Test
    void theZonesAreTheLegsAndArriveOnceALeg() {
        List<TempoZone[]> zones = new ArrayList<>();
        TempoLogging.zones(zones::add).apply();
        Rig rig = new Rig(straight());
        rig.start();
        for (int i = 0; i < 20; i++) rig.step();
        assertEquals(1, zones.size());
        assertEquals(1, zones.get(0).length);
        TempoZone pillar = zones.get(0)[0];
        assertEquals(TempoZone.Kind.OBSTACLE, pillar.kind());
        assertEquals("pillar", pillar.name());
        assertEquals(4, pillar.outline().length);
        assertEquals(9.0, pillar.outline()[0].getX(), 0.0);
        rig.command.end(true);
    }

    @Test
    void errorAndTimingArriveEachLoopWhileDriving() {
        List<Transform2d> errors = new ArrayList<>();
        List<TempoTiming> timings = new ArrayList<>();
        TempoLogging.error(errors::add).timing(timings::add).apply();
        Rig rig = new Rig(straight());
        rig.start();
        for (int i = 0; i < 30; i++) rig.step();
        assertTrue(errors.size() >= 25);
        assertEquals(30, timings.size());
        TempoTiming last = timings.get(29);
        assertTrue(last.coreTickSeconds() > 0 && last.coreTickSeconds() < 1, last.toString());
        assertTrue(last.routeTickSeconds() >= last.coreTickSeconds(), last.toString());
        rig.command.end(true);
    }

    @Test
    void everythingWritesTheDocumentedKeysAndExceptLeavesItemsOut() {
        RecordingSink sink = new RecordingSink();
        List<TempoTiming> timings = new ArrayList<>();
        TempoLogging.everything("Auto/Tempo", sink).except(TempoLogging.TIMING)
            .timing(timings::add).apply();
        Rig rig = new Rig(straight());
        rig.start();
        for (int i = 0; i < 30; i++) rig.step();
        List<String> keys = sink.keys();
        for (String key : List.of("Auto/Tempo/Pose", "Auto/Tempo/PlannedPose", "Auto/Tempo/Path",
                "Auto/Tempo/Target", "Auto/Tempo/Error/X", "Auto/Tempo/Error/Rotation",
                "Auto/Tempo/Speeds/Vx", "Auto/Tempo/PlannedSpeeds/Omega", "Auto/Tempo/State/Auto",
                "Auto/Tempo/State/Phase", "Auto/Tempo/Zones/Count", "Auto/Tempo/Zones/0")) {
            assertTrue(keys.contains(key), key + " in " + keys);
        }
        assertFalse(keys.stream().anyMatch(key -> key.startsWith("Auto/Tempo/Timing/")), keys.toString());
        assertEquals(30, timings.size(), "a consumer added on top still runs");
        assertEquals("driving", sink.last("Auto/Tempo/State/Phase"));
        assertEquals("obstacle:pillar", sink.last("Auto/Tempo/Zones/Names"));
        Pose2d[] outline =
            (Pose2d[]) sink.last("Auto/Tempo/Zones/0");
        assertEquals(5, outline.length, "the outline is closed");
        rig.command.end(true);
    }

    @Test
    void theFrameAndEventLengthsAreTheFixtures() throws Exception {
        com.google.gson.JsonObject table = com.google.gson.JsonParser.parseString(
            Files.readString(Path.of("../tests/fixtures/api/logging.json"))).getAsJsonObject();
        assertEquals(table.get("frameLength").getAsInt(), RouteLog.FRAME_LEN);
        assertEquals(table.get("eventLength").getAsInt(), RouteLog.EVENT_LEN);
    }

    @Test
    void firstTickConsoleTimingIsOptInButTheTimingSampleStillExists() {
        var original = System.out;
        var capture = new java.io.ByteArrayOutputStream();
        var encoding = java.nio.charset.StandardCharsets.UTF_8;
        assertTrue(com.tempo.internal.ConsoleSettings.silenced(TempoWarning.Code.PLAN_WAIT));
        try {
            System.setOut(new java.io.PrintStream(capture, true, encoding));
            for (boolean timingVisible : new boolean[] {false, true}) {
                if (timingVisible) TempoLogging.silence(TempoWarning.Code.PLAN_WAIT, false);
                var rig = new Rig(Composer.startAt(START).to(6.0, 10.0));
                rig.start();
                rig.step();
                assertTrue(rig.command.firstTickMicros().isPresent());
                com.tempo.internal.TempoConsole.flush();
                assertEquals(timingVisible, capture.toString(encoding).contains("[Tempo] first tick"));
                rig.command.end(true);
                capture.reset();
            }
        } finally {
            TempoLogging.silence(TempoWarning.Code.PLAN_WAIT, true);
            System.setOut(original);
        }
    }

    @Test
    void droppedEventsAreSaidOnceInAFewSecondsAsTheirCountGrows() {
        java.io.PrintStream err = System.err;
        java.io.ByteArrayOutputStream captured = new java.io.ByteArrayOutputStream();
        RouteLog log = RouteLog.forTesting(com.tempo.internal.LogWiring.NONE);
        try {
            System.setErr(new java.io.PrintStream(captured, true,
                java.nio.charset.StandardCharsets.UTF_8));
            for (long count : new long[] {0, 3, 3, 5, 5}) {
                log.noteDropped(count);
            }
            com.tempo.internal.TempoConsole.flush();
        } finally {
            System.setErr(err);
        }
        String printed = captured.toString(java.nio.charset.StandardCharsets.UTF_8);
        assertEquals(1, printed.lines().filter(l -> l.startsWith("[Tempo] logging dropped")).count(),
            printed);
        assertTrue(printed.contains("dropped 3 events"), printed);
        assertEquals(5, log.dropped());
    }

    @Test
    void aRunCostsNoMoreThanBeforeWithNothingApplied() {
        // the core's mask stays clear: nothing is queued, and the path is never sampled.
        Rig rig = new Rig(straight());
        rig.start();
        for (int i = 0; i < 30; i++) rig.step();
        double[] frame = new double[RouteLog.FRAME_LEN];
        int read = rig.command.auto().coordination().readLog(rig.t, frame, new double[0], new byte[0]);
        assertEquals(0, read);
        for (int i = 1; i < 20; i++) {
            assertTrue(Double.isNaN(frame[i]), "slot " + i + " is " + frame[i]);
        }
        assertEquals(0.0, frame[20], "no event was dropped");
        rig.command.end(true);
    }
}
