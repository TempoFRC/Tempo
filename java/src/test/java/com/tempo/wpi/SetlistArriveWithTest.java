package com.tempo.wpi;

import com.tempo.config.TestConfigs;
import static com.tempo.testcommands.TestCommands.*;

import static com.tempo.TestPoses.wpiPose;

import edu.wpi.first.math.geometry.Pose2d;

import static edu.wpi.first.units.Units.Seconds;
import static org.junit.jupiter.api.Assertions.assertDoesNotThrow;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.tempo.Alliance;
import com.tempo.Composer;
import com.tempo.ComposerTestAccess;
import com.tempo.FollowerGains;
import com.tempo.ReplanSettings;
import com.tempo.Tempo;
import com.tempo.TempoAuto;
import com.tempo.TrajectoryConstraints;
import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Subsystem;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/**
 * {@code arriveWith}: the team's drivetrain command performs a waypoint's arrival inside the
 * route command, which holds the drivetrain. While it drives the route sends the drivetrain
 * nothing; its end is the arrival, after which the waypoint's runAfter runs and the next leg
 * starts from the live pose.
 */
class SetlistArriveWithTest {
    private static final String PACK = """
        [meta]
        name = "ArriveWith"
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
    private static final Pose2d WAYPOINT = wpiPose(6, 2, 0);

    @TempDir Path tempDirectory;
    private SetlistHarness harness;
    private final Subsystem intake = new Subsystem() { };

    /**
     * a team's align: drives the robot to {@code goal} with its own controller, through the
     * velocity the harness's drivetrain runs, and finishes within a centimeter of it.
     */
    final class Align extends Command {
        final Pose2d goal;
        final List<String> events = new ArrayList<>();
        ChassisSpeeds sent;
        double endedAt = Double.NaN;
        boolean finishes = true;

        Align(Pose2d goal) {
            this.goal = goal;
            setName("align");
            addRequirements(harness.drive);
        }
        @Override public void initialize() { events.add("initialize"); }
        @Override public void execute() {
            Pose2d at = harness.pose();
            sent = new ChassisSpeeds(clamp(3.0 * (goal.getX() - at.getX())),
                clamp(3.0 * (goal.getY() - at.getY())), -2.0 * at.getRotation().getRadians());
            harness.command(sent);
        }
        @Override public boolean isFinished() {
            Pose2d at = harness.pose();
            return finishes && Math.hypot(goal.getX() - at.getX(), goal.getY() - at.getY()) < 0.01;
        }
        @Override public void end(boolean interrupted) {
            events.add(interrupted ? "interrupted" : "finished");
            endedAt = harness.t;
            // a team's drive command stops the drivetrain as it ends
            harness.command(new ChassisSpeeds());
        }
        private static double clamp(double v) { return Math.max(-1.5, Math.min(1.5, v)); }
    }

    /** a command that records when it started and ends after {@code loops} loops. */
    static class Probe extends Command {
        final List<String> events = new ArrayList<>();
        final SetlistHarness harness;
        final int loops;
        int executes;
        double startedAt = Double.NaN;

        Probe(SetlistHarness harness, String name, int loops, Subsystem... requirements) {
            this.harness = harness;
            this.loops = loops;
            setName(name);
            addRequirements(requirements);
        }
        @Override public void initialize() { events.add("initialize"); startedAt = harness.t; }
        @Override public void execute() { executes++; }
        @Override public boolean isFinished() { return executes >= loops; }
        @Override public void end(boolean interrupted) {
            events.add(interrupted ? "interrupted" : "finished");
        }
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
    }

    @AfterEach
    void tearDown() {
        harness.close();
        Tempo.resetForTesting();
    }

    private static Composer start() {
        return Composer.startAt(wpiPose(2, 2, 0)).resetOdometry(true);
    }

    @Test
    void aFinalArrivalThatLeavesMotionBrakesBeforeTheRouteEnds() {
        harness.reportSpeeds(harness::speeds);
        double[] endedAt = {Double.NaN};
        Command arrival = new Command() {
            { addRequirements(harness.drive); }
            @Override public void execute() { harness.command(new ChassisSpeeds(2, 0, 0)); }
            @Override public boolean isFinished() { return true; }
            @Override public void end(boolean interrupted) { endedAt[0] = harness.t; }
        };
        Composer path = start().limits(3, 1, 4).to(6, 2).arriveWith(0, arrival);
        assertTrue(harness.run(Setlist.named("brake after arrival").drive(path).command(), 5.0));
        List<SetlistHarness.Write> braking = harness.writes.stream()
            .filter(write -> write.by().equals("route") && write.t() > endedAt[0]).toList();
        assertFalse(braking.isEmpty(), "the route must send braking commands after arrival");
        assertEquals(1.98, braking.get(0).speeds().vxMetersPerSecond, 1e-9);
        double previous = 2.0;
        for (SetlistHarness.Write write : braking) {
            double speed = write.speeds().vxMetersPerSecond;
            assertTrue(previous - speed <= 0.02 + 1e-9, write.toString());
            previous = speed;
        }
        assertEquals(0.0, previous);
    }

    @Test
    void aDrivetrainCommandPassesTheFreezeAsArriveWithAlone() {
        Align align = new Align(WAYPOINT);
        Composer path = start().to(6, 2).arriveWith(0.5, align).to(6, 5);
        Setlist auto = Setlist.named("align").drive(path);
        assertDoesNotThrow(auto::freezeForTesting);
        assertTrue(auto.requirementsForTesting().contains(harness.drive));
        // a factory's command may require the drivetrain undeclared, and others declared
        Composer made = start().to(6, 2)
            .arriveWith(() -> new Probe(harness, "made", 1, harness.drive, intake), intake);
        Setlist factory = Setlist.named("factory").drive(made);
        assertDoesNotThrow(factory::freezeForTesting);
        assertTrue(factory.requirementsForTesting().contains(intake));
        // every other hook still may not
        Composer runBefore = start().to(6, 2).runBefore(new Align(WAYPOINT));
        assertThrows(IllegalArgumentException.class,
            () -> Setlist.named("before").drive(runBefore).freezeForTesting());
    }

    /** the first planned pose of the leg after the handover, read on its first driving loop. */
    private Pose2d[] runHandingBackAt(Pose2d handBack, Probe after, Align[] aligned) {
        Align align = new Align(handBack);
        aligned[0] = align;
        Composer path = start().to(6, 2).arriveWith(0.5, align).runAfter(after).to(6, 5);
        Command command = Setlist.named("hand back").drive(path).command();
        Pose2d[] nextStart = new Pose2d[1];
        List<String> violations = new ArrayList<>();
        assertTrue(harness.run(command, 0, 30.0, () -> {
            TempoAuto runtime = ComposerTestAccess.liveRuntime(path);
            if (runtime == null) {
                return;
            }
            if (runtime.phase() == TempoAuto.Phase.HANDED_OFF && align.sent != null
                    && !align.sent.equals(harness.speeds())) {
                violations.add("the route commanded " + harness.speeds() + " at " + harness.t);
            }
            if (nextStart[0] == null && runtime.phase() == TempoAuto.Phase.DRIVING
                    && runtime.progress(0).leg() == 1) {
                nextStart[0] = runtime.plannedPath()[0];
            }
        }));
        assertEquals(List.of(), violations, "the route sends nothing while the align drives");
        assertEquals(List.of("initialize", "finished"), align.events);
        assertEquals(List.of("initialize", "finished"), after.events);
        assertTrue(after.startedAt >= align.endedAt - 1e-9,
            "runAfter starts once the align ends: " + after.startedAt + " vs " + align.endedAt);
        assertNotNull(nextStart[0], "the next leg drove");
        Pose2d end = harness.pose();
        assertEquals(6.0, end.getX(), 0.1);
        assertEquals(5.0, end.getY(), 0.1);
        return nextStart;
    }

    @Test
    void theCommandArrivesThenRunAfterRunsAndTheNextLegPlansFromTheLivePose() {
        Pose2d handBack = wpiPose(6.0, 2.6, 0);
        Align[] align = new Align[1];
        Pose2d nextStart = runHandingBackAt(handBack, new Probe(harness, "after", 5), align)[0];
        assertEquals(handBack.getX(), nextStart.getX(), 0.02, "planned from where the align left it");
        assertEquals(handBack.getY(), nextStart.getY(), 0.02);
        for (SetlistHarness.Tick tick : harness.ticks) {
            if (tick.t() > align[0].endedAt) {
                assertTrue(tick.pose().getY() > 2.5,
                    "the next leg went back toward the waypoint: " + tick.pose());
            }
        }
    }

    @Test
    void handedBackNearTheWaypointTheNextLegKeepsItsPlan() {
        Pose2d nextStart = runHandingBackAt(wpiPose(6.1, 2.0, 0),
            new Probe(harness, "after", 5), new Align[1])[0];
        assertEquals(WAYPOINT.getX(), nextStart.getX(), 1e-9, "the plan made from the waypoint");
        assertEquals(WAYPOINT.getY(), nextStart.getY(), 1e-9);
    }

    @Test
    void theGiveUpTimeEndsTheCommandAndRunsTheRecovery() {
        Align align = new Align(wpiPose(6.0, 2.4, 0));
        align.finishes = false;
        Probe recover = new Probe(harness, "recover", 1, intake);
        Probe after = new Probe(harness, "after", 1);
        Composer path = start().to(6, 2).arriveWith(align).giveUpAfter(Seconds.of(5))
            .runOnFailure(recover).runAfter(after).to(6, 5);
        Command command = Setlist.named("give up").drive(path).command();
        assertTrue(harness.run(command, 30.0));
        assertEquals(List.of("initialize", "interrupted"), align.events);
        assertEquals(List.of("initialize", "finished"), recover.events);
        // a leg that gives up skips its runAfter; its runOnFailure covers that ending.
        assertEquals(List.of(), after.events);
        assertEquals(1, path.handle().missedSegments(), "the leg gave up");
        assertEquals(5.0, harness.pose().getY(), 0.1, "the route went on");
        // on the loop the leg gave up, the align's stop reaches the drivetrain first and the
        // route's command last, so one of the two drives that loop: the route.
        List<String> givingUp = harness.writes.stream()
            .filter(write -> write.t() == align.endedAt).map(SetlistHarness.Write::by).toList();
        assertEquals(List.of("command", "route"), givingUp);
    }

    /**
     * the give-up time ends one leg's command on the loop the next leg hands over at once: the
     * first command ends, and the second starts and arrives.
     */
    @Test
    void backToBackHandoffsEndTheFirstCommandAndRunTheSecond() {
        Align a = new Align(wpiPose(6.0, 2.4, 0));
        a.finishes = false;
        Align b = new Align(wpiPose(6.0, 5.0, 0));
        Composer path = start().to(6, 2).arriveWith(0.5, a).giveUpAfter(Seconds.of(3))
            .to(6, 5).arriveWith(0.0, b);
        Command command = Setlist.named("back to back").drive(path).command();
        assertTrue(harness.run(command, 30.0), "the auto finished");
        assertEquals(List.of("initialize", "interrupted"), a.events);
        assertEquals(List.of("initialize", "finished"), b.events);
        assertEquals(5.0, harness.pose().getY(), 0.02);
    }

    /**
     * on no loop do the route and the arriveWith command both drive the drivetrain, whichever
     * way the leg hands over: at a fraction from the tick, or at the arrival gate.
     */
    @Test
    void theRouteAndTheCommandNeverDriveOnTheSameLoop() {
        for (boolean atGate : new boolean[] {true, false}) {
            harness.writes.clear();
            harness.place(wpiPose(2, 2, 0));
            Align align = new Align(wpiPose(6.05, 2.0, 0));
            Composer path = atGate ? start().to(6, 2).arriveWith(align)
                : start().to(6, 2).arriveWith(0.5, align);
            assertTrue(harness.run(Setlist.named("one writer " + atGate).drive(path).command(),
                30.0));
            assertEquals(List.of("initialize", "finished"), align.events);
            // a stop the command or the route sends as it ends drives nothing
            java.util.Map<Double, java.util.Set<String>> byLoop = new java.util.TreeMap<>();
            for (SetlistHarness.Write write : harness.writes) {
                ChassisSpeeds v = write.speeds();
                if (v.vxMetersPerSecond != 0 || v.vyMetersPerSecond != 0
                        || v.omegaRadiansPerSecond != 0) {
                    byLoop.computeIfAbsent(write.t(), t -> new java.util.HashSet<>())
                        .add(write.by());
                }
            }
            byLoop.forEach((t, by) -> assertTrue(by.size() == 1,
                (atGate ? "gate" : "fraction") + ": both wrote at " + t));
        }
    }

    /** an align that stops short of a required crossing misses the leg and runs runOnFailure. */
    @Test
    void anAlignThatStopsShortOfARequiredCrossingRunsTheRecovery() throws IOException {
        Path pack = tempDirectory.resolve("bump.toml");
        Files.writeString(pack, """
            [meta]
            name = "ArriveWithBump"
            year = 2026
            version = 1
            tempoVersion = "^1.0"
            [field]
            lengthM = 20.0
            widthM = 20.0
            origin = "alwaysBlue"
            symmetry = "rotational"
            fieldCenterM = [10.0, 10.0]
            [[terrain]]
            id = "bump"
            shape = "rectangle"
            minM = [3.6, 1.0]
            maxM = [4.4, 3.0]
            alliance = "neutral"
            """);
        Tempo.configureForTesting(TestConfigs.exact(ReplanSettings.defaults(),
            TrajectoryConstraints.defaults(), FollowerGains.defaults(),
            RobotFootprint.circle(0.2)), pack);
        Align align = new Align(wpiPose(3.0, 2.0, 0));
        Probe recover = new Probe(harness, "recover", 1, intake);
        Composer path = start().to(6, 2).cross(com.tempo.Terrain.named("bump").target(4.0, 2.0))
            .arriveWith(0.0, align).runOnFailure(recover);
        assertTrue(harness.run(Setlist.named("short").drive(path).command(), 30.0));
        // the recovery outlives the route in a tail the scheduler runs
        harness.runScheduled(1.0);
        assertEquals(List.of("initialize", "finished"), align.events);
        assertEquals(List.of("initialize", "finished"), recover.events);
        assertEquals(1, path.handle().missedSegments());
    }

    /** stderr while {@code body} runs. */
    private static String stderrOf(Runnable body) {
        java.io.PrintStream original = System.err;
        java.io.ByteArrayOutputStream captured = new java.io.ByteArrayOutputStream();
        System.setErr(new java.io.PrintStream(captured, true));
        try {
            body.run();
        } finally {
            System.setErr(original);
        }
        return captured.toString();
    }

    private static int count(String text, String line) {
        int n = 0;
        for (int at = text.indexOf(line); at >= 0; at = text.indexOf(line, at + 1)) n++;
        return n;
    }

    @Test
    void aCommandThatCannotStartHandsTheArrivalBackToTempo() {
        Probe guard = new Probe(harness, "guard", -1, intake) {
            @Override public InterruptionBehavior getInterruptionBehavior() {
                return InterruptionBehavior.kCancelIncoming;
            }
            @Override public boolean isFinished() { return false; }
        };
        Align align = new Align(wpiPose(6.0, 2.5, 0));
        align.addRequirements(intake);
        Composer path = start().to(6, 2).run(0, 1, guard).arriveWith(0.5, align);
        Command command = Setlist.named("refused").drive(path).command();
        String err = stderrOf(() -> assertTrue(harness.run(command, 20.0)));
        assertEquals(List.of(), align.events, "the align never started");
        assertEquals(1, count(err, "[Tempo] command 'align' did not start: 'guard' is running"
            + " and cannot be interrupted"), err);
        assertEquals(6.0, harness.pose().getX(), 0.06, "Tempo drove the arrival");
        assertEquals(2.0, harness.pose().getY(), 0.06);
        assertEquals(0, path.handle().missedSegments());
    }

    @Test
    void aPublicConstructorRouteRefusesACommandNeedingMoreThanTheDrivetrain() throws Exception {
        java.util.Map<String, String> messages = new java.util.HashMap<>();
        com.google.gson.JsonParser.parseString(java.nio.file.Files.readString(
            Path.of("../tests/fixtures/api/arriveWith.json"))).getAsJsonObject()
            .getAsJsonObject("messages").entrySet()
            .forEach(e -> messages.put(e.getKey(), e.getValue().getAsString()));
        Subsystem vision = new Subsystem() {
            @Override public String getName() { return "Vision"; }
        };
        Align align = new Align(wpiPose(6.0, 2.5, 0));
        align.addRequirements(vision);
        Composer path = start().to(6, 2).arriveWith(0.5, align);
        RouteCommand command = new RouteCommand(harness.drive,
            () -> harness.pose(),
            pose -> harness.place(pose), speeds -> harness.command(speeds),
            () -> ComposerTestAccess.build(path), RouteCommand.ResetPolicy.AUTHORED,
            () -> harness.t, harness.scheduler.neutral());
        String err = stderrOf(() -> assertTrue(harness.run(command, 20.0)));
        assertEquals(List.of(), align.events);
        assertEquals(1, count(err, messages.get("outsideTheRoute")
            .replace("{command}", "align").replace("{subsystems}", "Vision")), err);
        assertEquals(6.0, harness.pose().getX(), 0.06, "Tempo drove the arrival");
    }

    /**
     * the join after a route that ends in arriveWith reads that leg's arriveWithin: 12 cm off
     * is inside a 20 cm tolerance and outside the default 5 cm.
     */
    @Test
    void theJoinAfterAnArriveWithRouteReadsItsWaypointsTolerance() {
        for (boolean wide : new boolean[] {true, false}) {
            Align align = new Align(wpiPose(6.12, 2.0, 0));
            Composer first = start().to(6, 2).arriveWith(align);
            if (wide) {
                first.arriveWithin(edu.wpi.first.units.Units.Meters.of(0.2),
                    edu.wpi.first.units.Units.Degrees.of(10));
            }
            Composer second = Composer.startAt(wpiPose(6, 2, 0)).to(6, 5);
            harness.place(wpiPose(2, 2, 0));
            Setlist.CompiledRoutes compiled =
                Setlist.named("join " + wide).drive(first).drive(second).compiledRoutesForTesting();
            compiled.run().markStart(harness.t);
            assertTrue(harness.runStep(compiled, 0, 30.0));
            assertEquals(List.of("initialize", "finished"), align.events);
            assertEquals(wide ? 0.2 : 0.05, compiled.run().joinTranslationToleranceM(), 1e-12);
            assertTrue(harness.runStep(compiled, 1, 30.0));
            assertEquals(!wide, Setlist.connectedForTesting(lifecycle(compiled.routes().get(1))),
                wide ? "inside the waypoint's 20 cm" : "outside the default 5 cm");
        }
    }

    @Test
    void theRouteEndingEndsACommandStillDriving() {
        Align align = new Align(WAYPOINT);
        align.finishes = false;
        Composer path = start().to(6, 2).arriveWith(align);
        Command command = Setlist.named("cut short").drive(path).command();
        assertFalse(harness.run(command, 6.0));
        assertEquals(List.of("initialize", "interrupted"), align.events);
    }

    @Test
    void anAutoStartedWithoutTheSchedulerHandsOverTheSameWay() {
        // a robot with no command scheduler: no subsystem, only its three methods.
        Setlist.configure(() -> harness.pose(),
            reset -> harness.place(reset), harness::command);
        Align align = new Align(wpiPose(6.0, 2.3, 0));
        Composer path = start().to(6, 2).arriveWith(0.5, align).to(6, 5);
        path.start();
        for (int loop = 0; loop < 2000 && !path.isFinished(); loop++) {
            Tempo.update();
            harness.advance();
        }
        Tempo.stop();
        assertTrue(path.isFinished());
        assertEquals(List.of("initialize", "finished"), align.events);
        assertEquals(5.0, harness.pose().getY(), 0.1);
    }
}
