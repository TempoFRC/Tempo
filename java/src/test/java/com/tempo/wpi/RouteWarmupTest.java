package com.tempo.wpi;

import com.tempo.config.TestConfigs;
import static com.tempo.testcommands.TestCommands.*;

import edu.wpi.first.math.geometry.Pose2d;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.tempo.FollowerGains;
import com.tempo.ReplanSettings;
import com.tempo.Tempo;
import com.tempo.TrajectoryConstraints;
import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import com.tempo.internal.TestSchedulerPort;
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
 * the throwaway route commands and the throwaway Setlist of the boot warm-up read and command
 * nothing of the robot: the drivetrain callbacks, clock and scheduler a configured Setlist holds
 * and the robot's alliance source are never called, and the warm-up leaves no runtime and no
 * scheduled command behind. The throwaway Setlist runs through its join and connecting drive.
 */
class RouteWarmupTest {
    @TempDir Path scratch;

    @BeforeEach
    void setUp() throws Exception {
        Path pack = scratch.resolve("pack.toml");
        Files.writeString(pack, """
            [meta]
            name = "RouteWarmup"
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
            RobotFootprint.circle(0.4)), pack);
        com.tempo.internal.LiveAlliance.sourceForTesting(() -> com.tempo.Alliance.BLUE);
    }

    @AfterEach
    void tearDown() {
        Setlist.resetForTesting();
        Tempo.resetForTesting();
    }

    private static final class RecordingScheduler implements TestSchedulerPort {
        boolean scheduled;
        @Override public boolean isScheduled(Command command) { return false; }
        @Override public void schedule(Command command) { scheduled = true; }
        @Override public void cancel(Command command) {}
        @Override public Command requiring(Subsystem subsystem) { return null; }
        @Override public Command defaultCommand(Subsystem subsystem) { return null; }
        @Override public Object identity() { return this; }
        @Override public void onCommandEnd(Consumer<Command> action) {}
        @Override public void onCommandInitialize(Consumer<Command> action) {}
        @Override public void onLoopStart(Runnable action) {}
    }

    @Test
    void aConfiguredSetlistsDrivetrainIsNeverCalledAndNothingIsScheduled() {
        boolean[] called = {false};
        Setlist.configure(
            new Subsystem() {},
            () -> {
                called[0] = true;
                return new Pose2d();
            },
            reset -> called[0] = true,
            speeds -> called[0] = true);
        RecordingScheduler scheduler = new RecordingScheduler();
        Setlist.setSchedulerPortForTesting(scheduler.neutral());
        Setlist.setClockForTesting(() -> 0.0);
        RouteWarmup.run(new double[] {4.0, 4.0, 1.0, 0.6});
        assertFalse(called[0], "the warm-up read or commanded the drivetrain");
        assertFalse(scheduler.scheduled, "the warm-up scheduled a command");
    }

    /** a warm-up already told to stop, as an enabled robot tells it, starts no Setlist run. */
    @Test
    void aStoppedWarmupStartsNoSetlistRun() {
        int before = RouteWarmup.setlistRunsForTesting();
        com.tempo.internal.WarmupAccess.whileTrue(() -> false,
            () -> RouteWarmup.run(new double[] {4.0, 4.0, 1.0, 0.6}));
        assertEquals(before, RouteWarmup.setlistRunsForTesting(),
            "a stopped warm-up started a Setlist run");
        RouteWarmup.run(new double[] {4.0, 4.0, 1.0, 0.6});
        assertTrue(RouteWarmup.setlistRunsForTesting() > before);
    }

    @Test
    void anUnconfiguredSetlistLeavesOnlyTheRouteCommandsToRun() {
        RouteWarmup.run(new double[] {4.0, 4.0, 1.0, 0.6});
    }

    @Test
    void theWarmupNeverAsksTheRobotsAllianceSourceOrClockAndJoinsItsOwnSetlist() {
        int[] asked = {0};
        com.tempo.internal.LiveAlliance.sourceForTesting(() -> {
            asked[0]++;
            return com.tempo.Alliance.RED;
        });
        boolean[] clockRead = {false};
        Setlist.configure(new Subsystem() {},
            () -> new Pose2d(), reset -> {}, speeds -> {});
        Setlist.setClockForTesting(() -> {
            clockRead[0] = true;
            return 0.0;
        });
        RouteWarmup.run(new double[] {4.0, 4.0, 1.0, 0.6});
        assertEquals(0, asked[0], "the warm-up asked the robot's alliance source");
        assertFalse(clockRead[0], "the warm-up read the robot's clock");
        assertTrue(RouteWarmup.setlistJoinedForTesting(),
            "the throwaway Setlist never ran its second route through a connecting drive");
    }

    @Test
    void theWarmupsSetlistHandsTheTeamsConsumersNothingEvenAsItConnects() {
        List<Object> logged = new java.util.ArrayList<>();
        com.tempo.logging.TempoLogging.connects(logged::add).pose(logged::add)
            .speeds(logged::add).path(logged::add).state(logged::add).commands(logged::add)
            .arrivals(logged::add).replans(logged::add).giveUps(logged::add)
            .zones(logged::add).timing(logged::add).apply();
        Setlist.configure(new Subsystem() {},
            () -> new Pose2d(), reset -> {}, speeds -> {});
        RouteWarmup.run(new double[] {4.0, 4.0, 1.0, 0.6});
        assertTrue(RouteWarmup.setlistJoinedForTesting(),
            "the throwaway Setlist never ran its second route through a connecting drive");
        assertTrue(logged.isEmpty(), "the warm-up logged " + logged);
    }

    /** a step that runs for {@code loops} loops and records its start and end. */
    private static final class Step extends Command {
        private final String name;
        private final int loops;
        private final List<String> events;
        private int ran;

        Step(String name, int loops, List<String> events) {
            this.name = name;
            this.loops = loops;
            this.events = events;
        }

        @Override public void initialize() {
            ran = 0;
            events.add(name + " start");
        }
        @Override public void execute() { ran++; }
        @Override public boolean isFinished() { return ran >= loops; }
        @Override public void end(boolean interrupted) {
            events.add(name + (interrupted ? " interrupted" : " finished"));
        }
    }

    /**
     * a Setlist that drives on a drivetrain of its own needs no {@code Setlist.configure(...)}:
     * its routes, and so its root command, require that drivetrain.
     */
    @Test
    void aPrivateSetlistDrivesWithoutAConfiguredDrivetrain() {
        Subsystem drive = new Subsystem() {};
        Setlist.Bindings bindings = new Setlist.Bindings(drive,
            () -> new Pose2d(), reset -> {}, speeds -> {});
        Setlist.Private own = new Setlist.Private(bindings, () -> 0.0,
            new RecordingScheduler().neutral(), () -> com.tempo.Alliance.BLUE, () -> null);
        Setlist.runPrivately(own, () -> {
            com.tempo.Composer first = com.tempo.Composer.startAt(new Pose2d(4, 4,
                new edu.wpi.first.math.geometry.Rotation2d())).originAlliance(com.tempo.Alliance.BLUE)
                .to(5, 4);
            com.tempo.Composer second = com.tempo.Composer.startAt(new Pose2d(5, 4,
                new edu.wpi.first.math.geometry.Rotation2d())).originAlliance(com.tempo.Alliance.BLUE)
                .to(6, 4);
            Command root = Setlist.named("private drive").drive(first).drive(second).command();
            assertTrue(root.getRequirements().contains(drive),
                "the root requires " + root.getRequirements());
        });
    }

    /**
     * a Setlist compiled privately, as the warm-up's throwaway one is, makes none of WPILib's
     * command groups, each of which records its members with the singleton command scheduler as
     * it is made; a host without WPILib's natives cannot make one at all. Its own groups run
     * their members as WPILib's do.
     */
    @Test
    void aPrivateSetlistMakesNoWpilibGroupAndRunsItsGroupsAsWpilibDoes() {
        List<String> events = new ArrayList<>();
        double[] clock = {0.0};
        Setlist.Bindings bindings = new Setlist.Bindings(new Subsystem() {},
            () -> new Pose2d(), reset -> {}, speeds -> {});
        Setlist.Private own = new Setlist.Private(bindings, () -> clock[0],
            new RecordingScheduler().neutral(), () -> com.tempo.Alliance.BLUE, () -> null);
        Setlist.runPrivately(own, () -> {
            Setlist setlist = Setlist.named("private groups")
                .sequence(new Step("a", 2, events), new Step("b", 1, events))
                .parallel(new Step("c", 1, events), new Step("d", 3, events))
                .race(new Step("e", 1, events), new Step("f", 5, events))
                .deadline(new Step("g", 2, events), new Step("h", 10, events));
            Command root = setlist.command();
            root.initialize();
            Command tree = exported(Setlist.rootTreeForTesting(lifecycle(root)));
            assertTrue(tree.getClass().getName().startsWith("com.tempo."),
                "the private Setlist made a " + tree.getClass().getName());
            boolean finished = false;
            for (int loop = 0; loop < 50 && !finished; loop++) {
                root.execute();
                finished = root.isFinished();
                clock[0] += 0.02;
            }
            root.end(!finished);
            assertTrue(finished, "the private Setlist never finished");
        });
        assertEquals(List.of(
            "a start", "a finished", "b start", "b finished",
            "c start", "d start", "c finished", "d finished",
            "e start", "f start", "e finished", "f interrupted",
            "g start", "h start", "g finished", "h interrupted"), events);
    }

    @Test
    void theWarmupLeavesTheRobotsPrePlannedAutoWarm() {
        Setlist.configure(new Subsystem() {},
            () -> com.tempo.TestPoses.wpiPose(2.0, 2.0, 0.0), reset -> {}, speeds -> {});
        Setlist.setClockForTesting(() -> 0.0);
        Setlist auto = Setlist.named("Picked").drive(com.tempo.Composer
            .startAt(com.tempo.TestPoses.wpiPose(2.0, 2.0, 0.0)).resetOdometry(true)
            .to(6.0, 2.0).to(6.0, 5.0));
        auto.warmup();
        RouteCommand route = Setlist.rootRoutesForTesting(
            lifecycle(exported(auto.startRootForTesting()))).get(0);
        route.settleWarmupForTesting();
        com.tempo.TempoAuto warmed = route.warmedAutoForTesting();
        assertTrue(warmed != null, "the pick was not warmed");
        // the warm-up starts throwaway routes of its own, on its own thread on a robot; the
        // robot's warmed runtime, and a build the robot loop may be waiting for, stay.
        RouteWarmup.run(new double[] {4.0, 4.0, 1.0, 0.6});
        assertTrue(warmed == route.warmedAutoForTesting(),
            "a throwaway route's start dropped the robot's warmed runtime");
        route.dropWarmup();
    }
}
