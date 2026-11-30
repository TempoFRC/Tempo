package com.tempo.wpi;

import com.tempo.internal.CoreSpeeds;

import com.tempo.internal.CorePose;
import edu.wpi.first.math.geometry.Pose2d;

import com.tempo.Alliance;
import com.tempo.Composer;
import com.tempo.Condition;
import com.tempo.Field;
import com.tempo.FollowerGains;
import com.tempo.internal.Point2d;
import com.tempo.TempoAuto;
import com.tempo.internal.ComposerAccess;
import com.tempo.internal.SchedulerPort;
import com.tempo.internal.WarmupAccess;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import com.tempo.internal.commands.Lifecycle;
import java.util.ArrayList;
import java.util.List;
import java.util.function.Consumer;

/**
 * runs throwaway route commands through every stage a robot's route command goes through, on
 * the warm-up thread, so the classes they load, the call sites they link and the code they
 * compile are paid for before the auto: initialize, a driving route with hooks of every kind
 * and blocking phases, the arrival checks, the first-tick console line and the end, then a
 * two-route Setlist through its route steps, the join between them and its connecting drive.
 * The drivetrain is a stand-in that moves a point mass at the commanded speeds, and no hook
 * touches a subsystem. Nothing here reaches the robot's state: the routes run on the blue
 * alliance without asking the robot's alliance source, keep to gains of their own without
 * sampling the robot's live config, log nothing, and the Setlist uses a drivetrain, clock and
 * scheduler of its own.
 */
final class RouteWarmup {

    private static final double TICK_S = 0.02;
    private static final int MAX_TICKS = 1500;
    // ticks before an interrupted throwaway run ends: past the runBefore hook's three loops,
    // with the leg's run hooks still going.
    private static final int INTERRUPT_AFTER_TICKS = 8;
    // whether the latest throwaway Setlist ran to its end through a connecting drive.
    private static volatile boolean setlistJoined;
    // how many throwaway Setlist runs have started.
    private static final java.util.concurrent.atomic.AtomicInteger setlistRuns =
        new java.util.concurrent.atomic.AtomicInteger();

    static {
        WarmupAccess.install(RouteWarmup::run);
        WarmupAccess.installPrepare(RouteWarmup::prepare);
    }

    private RouteWarmup() {}

    /** whether the latest throwaway Setlist ran to its end through a connecting drive. */
    static boolean setlistJoinedForTesting() {
        return setlistJoined;
    }

    /** how many throwaway Setlist runs have started. */
    static int setlistRunsForTesting() {
        return setlistRuns.get();
    }

    /** a scheduler with nothing scheduled. */
    private static final class Idle implements SchedulerPort {
        @Override public boolean isScheduled(Lifecycle command) { return false; }
        @Override public void schedule(Lifecycle command) {}
        @Override public void cancel(Lifecycle command) {}
        @Override public Lifecycle requiring(Object subsystem) { return null; }
        @Override public Lifecycle defaultCommand(Object subsystem) { return null; }
        @Override public Object identity() { return this; }
        @Override public void onCommandEnd(Consumer<Lifecycle> action) {}
        @Override public void onCommandInitialize(Consumer<Lifecycle> action) {}
        @Override public void onLoopStart(Runnable action) {}
    }

    /** a hook that runs for a few loops, then ends. */
    private static final class Brief extends Lifecycle {
        private int loops;

        @Override public void initialize() { loops = 0; }
        @Override public void execute() { loops++; }
        @Override public boolean isFinished() { return loops >= 3; }
    }

    /** the stand-in drivetrain: a point mass that follows the commanded speeds exactly. */
    private static final class Robot {
        double x;
        double y;
        double heading;
        double clockS;
        ChassisSpeeds commanded = new ChassisSpeeds();

        void step() {
            double cos = Math.cos(heading);
            double sin = Math.sin(heading);
            CoreSpeeds speeds = CoreSpeeds.of(commanded);
            x += (speeds.vxMps() * cos - speeds.vyMps() * sin) * TICK_S;
            y += (speeds.vxMps() * sin + speeds.vyMps() * cos) * TICK_S;
            heading += speeds.omegaRadPs() * TICK_S;
            clockS += TICK_S;
        }
    }

    /** {@code spot} is the route's start and the hop it makes: x, y, dx, dy. */
    /** what the warm-up does before its first route: load classes and link call sites. */
    static void prepare() {
        preload();
        exerciseRecordsAndText();
    }

    static void run(double[] spot) {
        FollowerGains gains = FollowerGains.defaults();
        prepare();
        // an enable that came during the loading starts no run.
        if (WarmupAccess.stopping()) {
            return;
        }
        // the root Tempo.update() runs and an inline route first: a boot warm-up that stops at
        // enable has by then reached the code every auto runs.
        runThroughSetlist(spot, gains);
        List<Runnable> steps = List.of(
            () -> runRoute(spot, true, false, gains, true),
            () -> runRoute(spot, false, false, gains, true),
            () -> runRoute(spot, true, false, gains, true),
            () -> runRoute(spot, false, false, gains, true),
            () -> runRoute(spot, true, false, gains, true),
            () -> runRoute(spot, false, false, gains, true),
            // a route authored for the other alliance runs mirrored onto the same spot, which
            // reaches the code a red alliance runs in a blue-authored auto and the reverse.
            () -> runRoute(spot, true, true, gains, true),
            () -> runRoute(spot, false, true, gains, true),
            // a run that starts while its warm-up still builds takes the start a robot takes
            // then: on the first loop after the build lands.
            () -> runRoute(spot, true, false, gains, false),
            // a run interrupted while its hooks run, as a disabled robot or a cancelled auto
            // ends one: its end stops the hooks it runs and cancels the ones it scheduled.
            () -> runRoute(spot, true, false, gains, true, INTERRUPT_AFTER_TICKS),
            () -> runRoute(spot, false, false, gains, true, INTERRUPT_AFTER_TICKS),
            () -> runThroughSetlist(spot, gains));
        for (Runnable step : steps) {
            if (WarmupAccess.stopping()) {
                return;
            }
            step.run();
        }
    }

    /**
     * run a throwaway two-route Setlist root, the one {@code Tempo.update()} runs, with a
     * command, an action and a check among its hooks, through warm-up, initialize, every loop
     * and end,
     * so the route steps, the join between the routes and the connecting drive it builds are
     * linked and compiled before the first auto. The second route starts off the first one's
     * end, so the join drives there first. The root runs on a drivetrain, clock and scheduler
     * of its own ({@link Setlist#runPrivately}): it reads none of the robot's callbacks, and its
     * groups are Tempo's own, so making them records nothing with WPILib's command scheduler.
     */
    private static void runThroughSetlist(double[] spot, FollowerGains gains) {
        double x = spot[0];
        double y = spot[1];
        double dx = spot[2];
        double dy = spot[3];
        setlistRuns.incrementAndGet();
        Robot robot = new Robot();
        robot.x = x;
        robot.y = y;
        Object drive = new Object() {};
        Setlist.Bindings bindings = new Setlist.Bindings(drive,
            () -> new Pose2d(
                robot.x, robot.y, new Rotation2d(robot.heading)),
            reset -> {
                robot.x = reset.getX();
                robot.y = reset.getY();
                robot.heading = reset.getRotation().getRadians();
            },
            speeds -> robot.commanded = speeds);
        Setlist.Private own = new Setlist.Private(bindings, () -> robot.clockS, new Idle(),
            () -> Alliance.BLUE, () -> gains);
        Setlist.runPrivately(own, () -> {
            Composer first = Composer.startAt(new Pose2d(x, y, new Rotation2d(0.0)))
                .originAlliance(Alliance.BLUE)
                .resetOdometry(true)
                .to(x + dx, y);
            Composer second = Composer.startAt(new Pose2d(x + dx, y + dy * 0.5, new Rotation2d(0.0)))
                .originAlliance(Alliance.BLUE)
                .to(x + dx * 0.4, y + dy);
            Setlist setlist = new Setlist("TempoWarmup", false)
                .drive(first).run(0, 1, new Brief()).runBefore(() -> { })
                .drive(second).runAfter(new Brief()).runAfter(() -> true);
            // the root Tempo.update() runs for a robot without the scheduler, whose groups and
            // waits are the ones a private Setlist uses.
            Lifecycle root = Setlist.directRoot(setlist);
            boolean finished = false;
            try {
                Setlist.warmupHere(root);
                for (RouteCommand routeCommand : Setlist.rootRoutesForTesting(root)) {
                    routeCommand.settleWarmupForTesting();
                }
                root.initialize();
                for (int tick = 0; tick < MAX_TICKS && !finished; tick++) {
                    root.execute();
                    finished = root.isFinished();
                    robot.step();
                }
                setlistJoined = finished && Setlist.rootConnectedForTesting(root);
            } finally {
                root.end(!finished);
            }
        });
    }

    /** load and initialize the classes a route command uses that no throwaway route reaches. */
    private static void preload() {
        String[] names = {
            "com.tempo.wpi.Setlist", "com.tempo.wpi.AutoRun", "com.tempo.wpi.RunHooks",
            "com.tempo.wpi.RunCommands", "com.tempo.wpi.RouteJoin", "com.tempo.wpi.DriveStep",
            "com.tempo.wpi.CommandCleanup", "com.tempo.wpi.RouteLog",
            "com.tempo.wpi.RouteCommand", "com.tempo.wpi.Setlist$1",
            "com.tempo.internal.NativeHooks", "com.tempo.internal.LogWiring",
            "com.tempo.internal.commands.Frameworks",
            // what the disabled loops that pre-plan a pick load: its freeze and compile off the
            // loop, the warm-up of its routes and the console line a loop may print
            "com.tempo.wpi.WarmSelection", "com.tempo.wpi.RouteBuild",
            "com.tempo.internal.AllianceSignal", "com.tempo.internal.AutoRegistry",
            "com.tempo.internal.Background", "com.tempo.internal.DirectRuns",
            "com.tempo.internal.FreezeAhead", "com.tempo.internal.FreezeTransaction",
            "com.tempo.internal.PlanningSettings", "com.tempo.internal.WarmupAccess",
            "com.tempo.internal.ConsoleSettings", "com.tempo.internal.TempoConsole",
            "com.tempo.logging.TempoWarning", "com.tempo.logging.TempoReplan",
            "com.tempo.logging.TempoGiveUp", "com.tempo.logging.TempoZone",
        };
        ClassLoader loader = RouteWarmup.class.getClassLoader();
        for (String name : names) {
            try {
                Class<?> type = Class.forName(name, true, loader);
                for (Class<?> nested : type.getDeclaredClasses()) {
                    Class.forName(nested.getName(), true, loader);
                }
            } catch (ClassNotFoundException | LinkageError unavailable) {
                // a class a build leaves out has nothing to load.
            }
        }
        com.tempo.internal.TempoConsole.prepare();
        exportThroughFramework();
    }

    /**
     * hand a throwaway command to the robot's command framework the way a scheduled auto's root
     * is handed to it, without scheduling it: the framework's command classes load and the call
     * sites that wrap a Tempo command link before the first auto is scheduled.
     */
    private static void exportThroughFramework() {
        try {
            com.tempo.internal.commands.Framework framework =
                com.tempo.internal.commands.Frameworks.get();
            if (framework.available()) {
                framework.export(new Brief().withName("TempoWarmup"));
            }
        } catch (RuntimeException | LinkageError unavailable) {
            // a robot without a command framework schedules nothing.
        }
    }

    private static void sleepBriefly() {
        try {
            Thread.sleep(1L);
        } catch (InterruptedException interrupted) {
            Thread.currentThread().interrupt();
        }
    }

    private static Point2d mirrored(Point2d point) {
        return Point2d.of(Field.mirror(point.toWpi()));
    }

    /** the record equality and text a run's bookkeeping and its first-tick line use. */
    private static void exerciseRecordsAndText() {
        FollowerGains gains = FollowerGains.defaults();
        boolean same = gains.equals(FollowerGains.defaults())
            && gains.hashCode() == FollowerGains.defaults().hashCode();
        String text = gains + " " + same + " " + RouteCommand.firstTickLine(
            1500.0, 12.0, 25532.0, 1, 250, TempoAuto.Phase.DRIVING)
            + RouteCommand.firstTickLine(
                812.0, 0.0, 130000.0, 0, 0, TempoAuto.Phase.PRE_BLOCKING);
        if (text.isEmpty()) {
            throw new IllegalStateException("unreachable");
        }
        RouteJoin.needsConnector(
            new CorePose(1.0, 1.0, 0.0), new CorePose(2.0, 2.0, 0.5), true, false, 0.05, 0.05);
        RouteJoin.needsConnector(
            new CorePose(1.0, 1.0, 0.0), new CorePose(1.0, 1.0, 0.0), true, true, 0.05, 0.05);
    }

    /**
     * one throwaway route command run to its end: {@code inline} hooks run as part of the
     * command, as a Setlist's do, and otherwise the command schedules them.
     */
    private static void runRoute(double[] spot, boolean inline, boolean otherAlliance,
            FollowerGains gains, boolean settle) {
        runRoute(spot, inline, otherAlliance, gains, settle, MAX_TICKS);
    }

    /** {@link #runRoute} ended as interrupted after {@code ticks} driving ticks. */
    private static void runRoute(double[] spot, boolean inline, boolean otherAlliance,
            FollowerGains gains, boolean settle, int ticks) {
        double x = spot[0];
        double y = spot[1];
        double dx = spot[2];
        double dy = spot[3];
        Alliance origin = Alliance.BLUE;
        // the points of the route in the frame it is authored in: the spot itself, or its
        // mirror when the route is authored for the alliance the runtime is not.
        Pose2d start = new Pose2d(x, y, new Rotation2d(0.0));
        Point2d first = new Point2d(x + dx, y);
        Point2d second = new Point2d(x + dx * 0.4, y + dy);
        if (otherAlliance) {
            // the throwaway runs on the blue alliance, so a red-authored route runs mirrored.
            origin = Alliance.RED;
            start = Field.mirror(start);
            first = mirrored(first);
            second = mirrored(second);
        }
        Lifecycle before = new Brief();
        Lifecycle during = new Brief();
        Lifecycle atProgress = new Brief();
        Lifecycle atWhen = com.tempo.internal.NativeHooks.once(() -> {});
        Lifecycle after = new Brief();
        Lifecycle onFailure = com.tempo.internal.NativeHooks.once(() -> {});
        Composer opening = Composer.startAt(start)
            .originAlliance(origin)
            .resetOdometry(true);
        // a differential drive takes a waypoint heading only where it stops, and the robot
        // flows through this waypoint
        Composer route = (com.tempo.Tempo.config().isDifferential()
                ? opening.to(first.xM(), first.yM())
                : opening.to(first.xM(), first.yM(), new Rotation2d(0.4)))
            .runBefore(before).run(0, 1, during)
            .run(Condition.progress(0.5), atProgress)
            .run(Condition.when(() -> false), atWhen)
            .runAfter(after).runOnFailure(onFailure)
            .to(second.xM(), second.yM());
        List<Lifecycle> hooks = new ArrayList<>(
            List.of(before, during, atProgress, atWhen, after, onFailure));

        Robot robot = new Robot();
        robot.x = x;
        robot.y = y;
        Object drive = new Object() {};
        RouteCommand command = new RouteCommand(drive,
            () -> new Pose2d(
                robot.x, robot.y, new Rotation2d(robot.heading)),
            reset -> {
                robot.x = reset.getX();
                robot.y = reset.getY();
                robot.heading = reset.getRotation().getRadians();
            },
            speeds -> robot.commanded = speeds,
            () -> {
                TempoAuto throwaway = ComposerAccess.newRuntime(route);
                ComposerAccess.warmupRoute(throwaway);
                return throwaway;
            },
            RouteCommand.ResetPolicy.FORCE_RESET, () -> robot.clockS, new Idle())
            .quiet()
            .allianceFrom(() -> Alliance.BLUE)
            .gainsFrom(() -> gains);
        AutoRun run = new AutoRun();
        if (inline) {
            command.requireHooks(hooks).inRun(run, true, null, null);
            run.markStart(robot.clockS);
        }
        command.warmupHere();
        if (settle) {
            command.settleWarmupForTesting();
        }
        command.initialize();
        try {
            for (int tick = 0; tick < ticks && !command.isFinished(); tick++) {
                boolean waiting = command.startPendingForTesting();
                command.execute();
                if (waiting) {
                    // the build lands in its own time; the stand-in clock waits for it.
                    sleepBriefly();
                    continue;
                }
                robot.step();
            }
        } finally {
            command.end(!command.isFinished());
            command.discardUpcoming();
            for (Lifecycle hook : hooks) {
                RouteCommand.forgetScheduled(hook);
            }
        }
    }
}
