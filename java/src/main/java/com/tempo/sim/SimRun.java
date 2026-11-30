package com.tempo.sim;

import com.tempo.internal.CoreSpeeds;
import com.tempo.internal.CorePose;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;

import com.tempo.Composer;
import com.tempo.internal.Point2d;
import com.tempo.TempoAuto;
import com.tempo.internal.AutoCoordination;
import com.tempo.internal.commands.Lifecycle;
import java.io.IOException;
import java.io.Writer;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Objects;

/**
 * headless simulation of a whole authored route, hooks included, rather than a single
 * start/end pair. Ticks the {@link TempoAuto} at 50 Hz with a holonomic point-mass, advancing blocking
 * phases immediately (a simulation runs no Commands) and arriving legs by the configured
 * tolerance, exactly the way the WPILib adapter does on a robot. An {@code arriveWith} command
 * reaches its waypoint at the handover: the robot stands there at rest.
 *
 * <pre>{@code
 * SimRun run = SimRun.of(route).withRealism(Realism.typical()).go();
 * run.finalPose();  run.duration();  run.maxError();  run.frames();  run.writeCsv("run.csv");
 * }</pre>
 */
public final class SimRun {

    /** one recorded tick. {@code errorM} is distance from the follower's expected pose. */
    public record Frame(double timeS, Pose2d pose, ChassisSpeeds command, double errorM) {}

    /**
     * one hook the route scheduled, and when.
     *
     * <p>Records scheduling decisions without executing Commands: when each hook starts, and
     * not when a {@code run} window ends it. The record supports assertions on hook order and
     * timing, including {@code runBefore}, {@code run(0.75, ...)}, {@code run(0.2, 0.8, ...)}
     * and {@code matchTime} triggers.
     *
     * @param timeS   simulated time the hook was scheduled
     * @param command the command that would have been scheduled (never run)
     * @param name    {@code command.getName()}, cached so assertions read well
     * @param segmentIndex the leg that was current when it fired
     * @param phase   route phase, distinguishing {@code runBefore} from {@code runAfter}
     */
    public record Fired(
        double timeS, Lifecycle command, String name, int segmentIndex, TempoAuto.Phase phase) {}

    private static final double TICK_S = 0.02;
    private static final double MAX_DURATION_S = 60.0;

    private final Composer route;
    private Realism realism = Realism.none();

    private final List<Frame> frames = new ArrayList<>();
    private final List<Fired> fired = new ArrayList<>();
    private CorePose finalPose;
    private double durationS;
    private double maxErrorM;
    private Point2d lastTarget;
    private boolean ran;

    private SimRun(Composer route) {
        this.route = Objects.requireNonNull(route, "route");
    }

    /** Simulate this route. Call {@link #go()} to execute. */
    public static SimRun of(Composer route) {
        return new SimRun(route);
    }

    /**
     * start the simulated robot at {@code pose}, in the field frame, for a route with no start
     * pose ({@link com.tempo.Tempo#to(edu.wpi.first.math.geometry.Pose2d)}), which starts wherever the robot is.
     */
    public SimRun startingAt(Pose2d pose) {
        this.liveStart = CorePose.of(Objects.requireNonNull(pose, "pose"));
        return this;
    }

    private CorePose liveStart;

    /** enable realism effects (motor lag, accel limit, odometry noise, loop jitter). */
    public SimRun withRealism(Realism realism) {
        this.realism = Objects.requireNonNull(realism, "realism");
        return this;
    }

    /**
     * execute the simulation. Returns {@code this} for the result accessors.
     *
     * <p>the point-mass integrator and the seeded realism streams run in the
     * Rust core ({@code sim_physics}), so a seeded run produces the same
     * frames in Java, Python, and C++. This loop owns what a robot program
     * would: ticking the runtime, advancing blocking phases instantly (a
     * simulation runs no Commands), and arriving legs by tolerance.
     */
    public SimRun go() {
        frames.clear();
        fired.clear();
        maxErrorM = 0.0;
        // the loop below ticks as fast as it can, so each plan lands on the tick that asks
        // for it, as on any machine
        TempoAuto auto = com.tempo.internal.ComposerAccess.newReplayRuntime(route);
        AutoCoordination coordination = auto.coordination();
        double translationTolM = com.tempo.Tempo.config().defaultTranslationToleranceM();
        double rotationTolRad = com.tempo.Tempo.config().defaultRotationToleranceRad();

        if (coordination.awaitsLiveStart()) {
            if (liveStart == null) {
                auto.close();
                throw new IllegalStateException(
                    "[Tempo] a route with no start pose starts wherever the robot is; say where"
                        + " with SimRun.startingAt(pose)");
            }
            coordination.startFrom(liveStart);
        } else if (liveStart != null) {
            auto.close();
            throw new IllegalStateException(
                "[Tempo] SimRun.startingAt(pose) places the robot for a route with no start pose;"
                    + " this route starts at its own");
        }
        if (coordination.readsTargetsAtStart()) {
            com.tempo.TempoAuto.TargetFailure failure = coordination.readTargets();
            if (failure != null) {
                auto.close();
                throw new IllegalStateException(failure.line());
            }
        }
        CorePose start = coordination.startsAtLivePose() ? liveStart : coordination.authoredStartPose();
        com.sun.jna.Pointer sim;
        try {
            sim = newPhysics(start);
        } catch (RuntimeException rejected) {
            auto.close();
            throw rejected;
        }

        CorePose truePose = start;
        CorePose reported = start;
        double[] step = new double[8];
        double t = 0.0;
        // a physics session placed at a waypoint counts its clock from zero; the run's clock
        // goes on from the handover.
        double clockBaseS = 0.0;
        try {
            while (t <= MAX_DURATION_S && !auto.isComplete(t)) {
                CoreSpeeds cmd = coordination.tick(reported, t);
                // the pose the follower drove from this tick. Placing the robot at an arriveWith
                // waypoint moves it without the follower, so that frame's error is measured
                // from where the robot handed over.
                CorePose tracked = reported;

                TempoAuto.Phase phase = auto.phase();
                if (phase == TempoAuto.Phase.PRE_BLOCKING
                        || phase == TempoAuto.Phase.POST_BLOCKING) {
                    // a simulation runs no Commands: blocking work completes instantly.
                    // the decision to schedule them is still recorded; that is the only
                    // trace a route author gets of runBefore/runAfter having happened.
                    record(coordination.drainPendingBlockingCommands(), t, coordination, phase);
                    coordination.notifyBlockingDone(t);
                } else if (phase == TempoAuto.Phase.HANDED_OFF) {
                    // a simulation runs no Commands: the arriveWith command reaches the
                    // waypoint at once, and the robot stands there at rest, at the leg's end
                    // heading or, with none, the heading it handed over at. The next leg
                    // starts from there.
                    record(coordination.drainPendingScheduleCommands(), t, coordination, phase);
                    Lifecycle arrival = coordination.takeArrival();
                    if (arrival != null) {
                        record(List.of(arrival), t, coordination, phase);
                    }
                    Point2d waypoint = coordination.currentSegmentTarget();
                    if (waypoint != null) {
                        java.util.OptionalDouble heading = coordination.currentTargetHeadingRad();
                        CorePose arrived = new CorePose(waypoint.xM(), waypoint.yM(),
                            heading.isPresent() ? heading.getAsDouble() : truePose.headingRad());
                        com.sun.jna.Pointer placed = newPhysics(arrived);
                        com.tempo.internal.TempoNative.INSTANCE.tempo_sim_physics_free(sim);
                        sim = placed;
                        truePose = arrived;
                        reported = arrived;
                        clockBaseS = t;
                    }
                    coordination.notifyHandoffDone(t);
                } else if (phase == TempoAuto.Phase.DRIVING) {
                    Point2d target = coordination.currentSegmentTarget();
                    if (target != null) {
                        lastTarget = target;
                    }
                    // Per-segment arriveWithin/rotateWithin override the config
                    // defaults, the same resolution TempoCommand does on a robot.
                    Double legTol = coordination.currentTranslationToleranceM();
                    Double legRotTol = coordination.currentRotationToleranceRad();
                    double tol = legTol != null ? legTol : translationTolM;
                    double rotTol = legRotTol != null ? legRotTol : rotationTolRad;
                    // the same predicate the robot runs, heading term included. A sim
                    // that arrived on distance alone would pass routes that hang on
                    // the field.
                    if (coordination.arrivedByTolerance(reported, tol, rotTol)) {
                        coordination.notifySegmentArrivedByTolerance(t);
                    }
                }
                record(coordination.drainPendingScheduleCommands(), t, coordination, phase);

                CorePose expected = coordination.expectedPose(t);
                double errorM = expected == null
                    ? 0.0
                    : Math.hypot(tracked.xM() - expected.xM(), tracked.yM() - expected.yM());
                maxErrorM = Math.max(maxErrorM, errorM);
                frames.add(new Frame(t, reported.toWpi(), cmd.toWpi(), errorM));

                requireStepped(com.tempo.internal.TempoNativeFast.tempo_sim_physics_step(
                    sim, cmd.vxMps(), cmd.vyMps(), cmd.omegaRadPs(), step));
                truePose = new CorePose(step[0], step[1], step[2]);
                reported = new CorePose(step[3], step[4], step[5]);
                t = clockBaseS + step[6];
            }
        } finally {
            com.tempo.internal.TempoNative.INSTANCE.tempo_sim_physics_free(sim);
            auto.close();
        }
        finalPose = truePose;
        durationS = t;
        ran = true;
        return this;
    }

    /** the point-mass physics this run's realism describes, at rest at {@code pose}. */
    private com.sun.jna.Pointer newPhysics(CorePose pose) {
        com.sun.jna.Pointer physics = com.tempo.internal.TempoNative.INSTANCE.tempo_sim_physics_new(
            pose.xM(), pose.yM(), pose.headingRad(),
            TICK_S, realism.motorLagTauS(), realism.accelLimitMps2(),
            realism.odomSigmaXyM(), realism.odomSigmaThetaRad(), realism.loopJitterSigmaS(),
            realism.seed());
        if (physics == null) {
            throw new com.tempo.TempoException(
                "sim physics rejected the realism parameters: "
                    + com.tempo.internal.TempoNative.INSTANCE.tempo_last_error());
        }
        return physics;
    }

    /**
     * {@code tempo_sim_physics_step} reports 0 only when the core panicked inside the
     * step, leaving the output buffer holding the previous tick. Continuing would
     * record a run that silently stopped advancing, so the run fails.
     */
    static void requireStepped(byte status) {
        if (status != 0) {
            return;
        }
        String detail = com.tempo.internal.TempoNative.INSTANCE.tempo_last_error();
        throw new com.tempo.TempoException(
            "tempo: sim physics step failed: "
                + (detail == null || detail.isEmpty() ? "unknown error" : detail));
    }

    /** final simulated (physical) pose. */
    public Pose2d finalPose() {
        requireRan();
        return finalPose.toWpi();
    }

    /** total simulated duration in seconds. */
    public double duration() {
        requireRan();
        return durationS;
    }

    /** maximum distance from the follower's expected pose observed during the run. */
    public double maxError() {
        requireRan();
        return maxErrorM;
    }

    /** Frames recorded during the run, one per tick. */
    public List<Frame> frames() {
        requireRan();
        return List.copyOf(frames);
    }

    /**
     * every hook this route scheduled, in the order the sequencer scheduled them.
     *
     * <p>the simulation drains the sequencer's pending lists on every tick; this records
     * what it drained, which is what makes a route's triggers assertable. The commands
     * themselves do not execute, so the record is the schedule decision alone.
     */
    public List<Fired> fired() {
        requireRan();
        return List.copyOf(fired);
    }

    /** whether a hook named {@code name} fired at any point in the run. */
    public boolean firedAny(String name) {
        requireRan();
        return fired.stream().anyMatch(f -> name.equals(f.name()));
    }

    /** when the hook named {@code name} first fired, or {@code NaN} if it never did. */
    public double firstFiredAt(String name) {
        requireRan();
        return fired.stream()
            .filter(f -> name.equals(f.name()))
            .mapToDouble(Fired::timeS)
            .findFirst()
            .orElse(Double.NaN);
    }

    private void record(
            List<Lifecycle> commands, double t, AutoCoordination coordination,
            TempoAuto.Phase phase) {
        for (Lifecycle c : commands) {
            fired.add(new Fired(t, c, c.getName(), coordination.currentSegment(), phase));
        }
    }

    /**
     * write the frames as CSV. Columns:
     * {@code time_s, x, y, heading, vx, vy, omega, error_m}.
     */
    public void writeCsv(String fileName) throws IOException {
        writeCsv(Path.of(fileName));
    }

    public void writeCsv(Path path) throws IOException {
        requireRan();
        try (Writer w = Files.newBufferedWriter(path)) {
            w.write("time_s,x,y,heading,vx,vy,omega,error_m\n");
            for (Frame f : frames) {
                w.write(String.format(
                    "%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f%n",
                    f.timeS(), f.pose().getX(), f.pose().getY(), f.pose().getRotation().getRadians(),
                    f.command().vxMetersPerSecond, f.command().vyMetersPerSecond,
                    f.command().omegaRadiansPerSecond,
                    f.errorM()));
            }
        }
    }

    // the last driving target the run saw, the route's final destination once complete.
    Point2d lastTarget() {
        requireRan();
        return lastTarget;
    }

    private void requireRan() {
        if (!ran) {
            throw new IllegalStateException("call go() first");
        }
    }
}
