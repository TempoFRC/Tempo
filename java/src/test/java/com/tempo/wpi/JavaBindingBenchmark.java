package com.tempo.wpi;

import com.tempo.config.TestConfigs;
import static com.tempo.testcommands.TestCommands.*;

import static com.tempo.TestPoses.wpiPose;

import com.tempo.internal.CorePose;

import edu.wpi.first.math.geometry.Rotation2d;

import edu.wpi.first.math.geometry.Pose2d;

import com.tempo.Alliance;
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
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Subsystem;
import java.lang.management.ManagementFactory;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Arrays;
import java.util.Locale;
import java.util.function.Consumer;

/** Steady public-call costs with a fixed pose and clock, excluding HAL and scheduler dispatch. */
public final class JavaBindingBenchmark {
    static final com.sun.management.ThreadMXBean THREADS =
        (com.sun.management.ThreadMXBean) ManagementFactory.getThreadMXBean();
    static final Pose2d POSE = wpiPose(2, 10, 0);
    static final Pose2d WPI_POSE =
        new Pose2d(2, 10, new edu.wpi.first.math.geometry.Rotation2d());
    static volatile Object output;
    static volatile double speed;
    static double now;
    static final class Scheduler implements TestSchedulerPort {
        public boolean isScheduled(Command c) { return false; }
        public void schedule(Command c) {}
        public void cancel(Command c) {}
        public Command requiring(Subsystem s) { return null; }
        public Command defaultCommand(Subsystem s) { return null; }
        public Object identity() { return this; }
        public void onCommandEnd(Consumer<Command> c) {}
        public void onCommandInitialize(Consumer<Command> c) {}
        public void onLoopStart(Runnable r) {}
    }
    static Composer route() {
        return Composer.startAt(POSE).originAlliance(Alliance.NEUTRAL)
            .limits(1, 1, 3).to(18, 10);
    }
    static final class RouteCommand extends com.tempo.wpi.RouteCommand {
        RouteCommand() {
            super(new Subsystem() {}, () -> WPI_POSE, p -> {},
                s -> speed = s.vxMetersPerSecond,
                () -> ComposerAccess.newRuntime(route()), ResetPolicy.FORCE_RESET,
                () -> now, new Scheduler().neutral());
        }
    }
    // the simulated robot of the moving runs: it drives exactly the speeds commanded
    static double x;
    static double y;
    static double heading;

    static Composer curve() {
        return Composer.startAt(POSE).originAlliance(Alliance.NEUTRAL)
            .to(7, 12).to(12, 11, Rotation2d.fromDegrees(90)).to(16, 8);
    }

    static Pose2d robot() {
        return new Pose2d(x, y, new Rotation2d(heading));
    }

    static void drive(edu.wpi.first.math.kinematics.ChassisSpeeds speeds) {
        double cos = Math.cos(heading);
        double sin = Math.sin(heading);
        x += (speeds.vxMetersPerSecond * cos - speeds.vyMetersPerSecond * sin) * .02;
        y += (speeds.vxMetersPerSecond * sin + speeds.vyMetersPerSecond * cos) * .02;
        heading += speeds.omegaRadiansPerSecond * .02;
    }

    static final class MovingRoute extends com.tempo.wpi.RouteCommand {
        MovingRoute() {
            super(new Subsystem() {}, JavaBindingBenchmark::robot, p -> {},
                JavaBindingBenchmark::drive, () -> ComposerAccess.newRuntime(curve()),
                ResetPolicy.FORCE_RESET, () -> now, new Scheduler().neutral());
        }
    }

    /**
     * every loop after the first of {@code runs} whole runs of {@code curve()} on a 20 ms clock,
     * through a route command or, with {@code command} false, through the runtime alone. The
     * two differ by the command's own work around the same native tick.
     */
    static void moving(String name, boolean command, int warm, int runs) {
        long[] times = new long[runs * 1000];
        int count = 0;
        long allocated = 0;
        for (int r = 0; r < warm + runs; r++) {
            x = 2;
            y = 10;
            heading = 0;
            now = 0;
            com.tempo.wpi.RouteCommand route = command ? new MovingRoute().quiet() : null;
            TempoAuto auto = command ? null : ComposerAccess.newRuntime(curve());
            if (command) route.initialize(0);
            for (int loop = 0; loop < 1000; loop++) {
                if (command ? route.isFinished() : auto.isComplete(now)) break;
                long bytes = THREADS.getCurrentThreadAllocatedBytes();
                long start = System.nanoTime();
                if (command) {
                    route.execute();
                } else {
                    drive(auto.tick(robot(), now));
                }
                long ns = System.nanoTime() - start;
                if (r >= warm && loop > 0) {
                    times[count++] = ns;
                    allocated += THREADS.getCurrentThreadAllocatedBytes() - bytes;
                }
                now += .02;
            }
            if (command) route.end(false); else auto.close();
        }
        long[] sorted = Arrays.copyOf(times, count);
        Arrays.sort(sorted);
        long over2 = Arrays.stream(sorted).filter(n -> n > 2_000_000).count();
        long over20 = Arrays.stream(sorted).filter(n -> n > 20_000_000).count();
        System.out.printf(Locale.ROOT, "RESULT,%s,%d,%d,%d,%d,%d,%.3f%n", name,
            sorted[count / 2], sorted[(int) (count * .95)], sorted[count - 1], over2, over20,
            (double) allocated / count);
    }

    static void measure(String name, Runnable tick, int warm, int count) {
        for (int i = 0; i < warm; i++) tick.run();
        long[] times = new long[count];
        long before = THREADS.getCurrentThreadAllocatedBytes();
        for (int i = 0; i < count; i++) {
            long start = System.nanoTime();
            tick.run();
            times[i] = System.nanoTime() - start;
        }
        long allocated = THREADS.getCurrentThreadAllocatedBytes() - before;
        Arrays.sort(times);
        long over2 = Arrays.stream(times).filter(n -> n > 2_000_000).count();
        long over20 = Arrays.stream(times).filter(n -> n > 20_000_000).count();
        System.out.printf(Locale.ROOT, "RESULT,%s,%d,%d,%d,%d,%d,%.3f%n", name,
            times[count / 2], times[(int)(count * .95)], times[count - 1], over2, over20,
            (double) allocated / count);
    }
    public static void main(String[] args) throws Exception {
        Path pack = Files.createTempFile("tempo-java-binding-bench-", ".toml");
        Files.writeString(pack, """
            [meta]
            name = "JavaBindingBench"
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
        try {
            run(pack);
        } finally {
            Setlist.resetForTesting();
            Tempo.resetForTesting();
            Files.deleteIfExists(pack);
        }
    }

    private static void run(Path pack) throws Exception {
        Tempo.configureForTesting(TestConfigs.exact(ReplanSettings.defaults(),
            TrajectoryConstraints.defaults(), FollowerGains.defaults(), RobotFootprint.circle(.4)),
            pack);
        try (TempoAuto auto = ComposerAccess.newRuntime(route())) {
            for (int i = 0; i < 20; i++) auto.tick(POSE, i * .02);
            measure("auto", () -> output = auto.tick(POSE, .4), 50000, 30000);
        }
        moving("auto-moving", false, 40, 60);
        moving("command-moving", true, 40, 60);
        RouteCommand cmd = new RouteCommand();
        cmd.initialize(0);
        now = .4;
        measure("command", cmd::execute, 50000, 30000);
        cmd.end(true);
        cmd.warmup();
        cmd.settleWarmupForTesting();
        measure("idle", cmd::warmup, 50000, 30000);
        measure("idle-progress", () -> { cmd.warmup(); output = cmd.warmProgress(); }, 50000, 30000);
        cmd.dropWarmup();
        com.tempo.logging.TempoLogging.plannedPose(p -> output = p)
            .warnings(w -> output = w).apply();
        RouteCommand logged = new RouteCommand();
        logged.initialize(0);
        measure("command-logged", logged::execute, 50000, 30000);
        logged.end(true);
        com.tempo.logging.TempoLogging.off();
        Subsystem drive = new Subsystem() {};
        Setlist.runPrivately(new Setlist.Private(
            new Setlist.Bindings(drive, () -> WPI_POSE, p -> {},
                s -> speed = s.vxMetersPerSecond), () -> now, new Scheduler().neutral(),
                () -> Alliance.NEUTRAL, () -> null), () -> {
            ComposerAccess.Occurrence next = ComposerAccess.prepare(
                route(), new com.tempo.internal.FreezeTransaction()).occurrence();
            CorePose joinPose = new CorePose(1, 10, .2);
            measure("connector", () -> {
                ComposerAccess.Occurrence connector = next.connector(joinPose);
                try (TempoAuto auto = connector.runtimeFactory().apply(Alliance.NEUTRAL)) {
                    auto.coordination().runtimeStartPose();
                    output = auto;
                }
            }, 1000, 2000);
            Command setlist = Setlist.named("Bench").drive(route()).drive(route()).command();
            now = 0;
            setlist.initialize();
            now = .4;
            measure("setlist", setlist::execute, 50000, 30000);
            setlist.end(true);
            measure("freeze", () -> output = Setlist.named("Freeze").drive(route()).drive(route()).command(),
                1000, 2000);
        });
    }
}
