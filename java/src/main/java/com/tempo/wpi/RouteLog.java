package com.tempo.wpi;

import com.tempo.internal.CorePose;

import com.tempo.TempoAuto;
import com.tempo.internal.AutoCoordination;
import com.tempo.internal.LogWiring;
import com.tempo.internal.TempoConsole;
import com.tempo.logging.TempoArrival;
import com.tempo.logging.TempoCommandEvent;
import com.tempo.logging.TempoConnect;
import com.tempo.logging.TempoGiveUp;
import com.tempo.logging.TempoPrePlan;
import com.tempo.logging.TempoReplan;
import com.tempo.logging.TempoRotationEvent;
import com.tempo.logging.TempoState;
import com.tempo.logging.TempoTiming;
import com.tempo.logging.TempoWarning;
import com.tempo.logging.TempoZone;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import java.nio.charset.StandardCharsets;
import java.util.function.Consumer;

/**
 * what one run of a route command hands its logging consumers. The consumers are read from the
 * installed {@link LogWiring} as the run starts, and the core is asked for the items that have
 * one; a run with no consumer has no {@code RouteLog}, so its loop does no logging work.
 *
 * <p>Each loop, after the route's tick: the robot pose and commanded speeds, then the core's
 * per-tick values (planned pose, target, error, planned speeds), its events in the order they
 * happened, the path when the plan key moves, the zones when the leg changes, the state when
 * it changes, and the loop's timing last.
 */
final class RouteLog {

    // the planned path's sample count, the polyline dashboards draw.
    static final int PATH_SAMPLES = 250;
    static final int FRAME_LEN = 21;
    static final int EVENT_LEN = 8;
    // events one read takes; a loop's events beyond these are read again in the same loop.
    private static final int EVENT_CAP = 16;
    private static final int TEXT_CAP = 4096;
    private static final TempoAuto.Phase[] PHASES = TempoAuto.Phase.values();
    private static final TempoReplan.Reason[] REASONS = TempoReplan.Reason.values();
    private static final TempoGiveUp.Cause[] CAUSES = TempoGiveUp.Cause.values();
    private static final TempoWarning.Code[] CODES = TempoWarning.Code.values();
    private static final TempoZone.Kind[] ZONE_KINDS = TempoZone.Kind.values();
    // the core reads these items; the rest are the binding's own.
    private static final int CORE_FRAME_ITEMS = (1 << LogWiring.PLANNED_POSE)
        | (1 << LogWiring.TARGET) | (1 << LogWiring.ERROR) | (1 << LogWiring.PLANNED_SPEEDS)
        | (1 << LogWiring.TIMING);
    private static final int CORE_EVENT_ITEMS = (1 << LogWiring.REPLANS)
        | (1 << LogWiring.GIVE_UPS) | (1 << LogWiring.ROTATION_EVENTS)
        | (1 << LogWiring.ARRIVALS) | (1 << LogWiring.WARNINGS);

    private final Consumer<Pose2d> pose;
    private final Consumer<Pose2d> plannedPose;
    private final Consumer<Pose2d[]> path;
    private final Consumer<Pose2d> target;
    private final Consumer<Transform2d> error;
    private final Consumer<ChassisSpeeds> speeds;
    private final Consumer<ChassisSpeeds> plannedSpeeds;
    private final Consumer<TempoReplan> replans;
    private final Consumer<TempoGiveUp> giveUps;
    private final Consumer<TempoCommandEvent> commands;
    private final Consumer<TempoRotationEvent> rotationEvents;
    private final Consumer<TempoArrival> arrivals;
    private final Consumer<TempoWarning> warnings;
    private final Consumer<TempoState> state;
    private final Consumer<TempoZone[]> zones;
    private final Consumer<TempoTiming> timing;
    private final boolean readsCore;

    private final String autoName;
    private final int step;
    private final double[] frame = new double[FRAME_LEN];
    private final double[] events;
    private final byte[] text;
    private long pathKey = -1L;
    private int zonesLeg = -1;
    private int stateLeg = -1;
    private TempoAuto.Phase statePhase;
    // events the core dropped this run, as last read from frame slot 20.
    private long dropped;

    private RouteLog(LogWiring wiring, String autoName, int step) {
        pose = wiring.consumer(LogWiring.POSE);
        plannedPose = wiring.consumer(LogWiring.PLANNED_POSE);
        path = wiring.consumer(LogWiring.PATH);
        target = wiring.consumer(LogWiring.TARGET);
        error = wiring.consumer(LogWiring.ERROR);
        speeds = wiring.consumer(LogWiring.SPEEDS);
        plannedSpeeds = wiring.consumer(LogWiring.PLANNED_SPEEDS);
        replans = wiring.consumer(LogWiring.REPLANS);
        giveUps = wiring.consumer(LogWiring.GIVE_UPS);
        commands = wiring.consumer(LogWiring.COMMANDS);
        rotationEvents = wiring.consumer(LogWiring.ROTATION_EVENTS);
        arrivals = wiring.consumer(LogWiring.ARRIVALS);
        warnings = wiring.consumer(LogWiring.WARNINGS);
        state = wiring.consumer(LogWiring.STATE);
        zones = wiring.consumer(LogWiring.ZONES);
        timing = wiring.consumer(LogWiring.TIMING);
        readsCore = (wiring.mask() & (CORE_FRAME_ITEMS | CORE_EVENT_ITEMS)) != 0;
        boolean coreEvents = (wiring.mask() & CORE_EVENT_ITEMS) != 0;
        events = new double[coreEvents ? EVENT_CAP * EVENT_LEN : 0];
        text = new byte[(wiring.mask() & (1 << LogWiring.WARNINGS)) != 0 ? TEXT_CAP : 0];
        this.autoName = autoName;
        this.step = step;
    }

    /**
     * the log of a run of {@code auto}, step {@code step} of the auto named {@code autoName}, or
     * null when nothing consumes: the core is asked for the items the installed wiring has a
     * consumer for, and for none otherwise.
     */
    /** a log of {@code wiring}'s consumers with no runtime behind it: a test seam. */
    static RouteLog forTesting(LogWiring wiring) {
        return new RouteLog(wiring, "Test", 0);
    }

    static RouteLog begin(TempoAuto auto, String autoName, int step) {
        LogWiring wiring = LogWiring.active();
        if (wiring.mask() == 0) {
            return null;
        }
        auto.coordination().setLogMask(wiring.mask());
        return new RouteLog(wiring, autoName, step);
    }

    /** whether loop timing is logged, so the route measures its loop. */
    boolean timesLoops() {
        return timing != null;
    }

    /**
     * one loop of the route, at {@code nowS} on its clock: {@code robotPose} as the pose
     * getter answered it, {@code commanded} as the drivetrain was given it, and
     * {@code routeTickS} the loop's own cost so far.
     */
    void tick(TempoAuto auto, Pose2d robotPose, ChassisSpeeds commanded, double nowS,
            double routeTickS) {
        AutoCoordination route = auto.coordination();
        if (pose != null) {
            pose.accept(robotPose);
        }
        if (speeds != null) {
            speeds.accept(commanded);
        }
        int read = readsCore ? route.readLog(nowS, frame, events, text) : 0;
        if (plannedPose != null && frame[1] == 1.0) {
            plannedPose.accept(new Pose2d(frame[2], frame[3], new Rotation2d(frame[4])));
        }
        if (target != null && frame[5] == 1.0) {
            double heading = Double.isNaN(frame[8]) ? 0.0 : frame[8];
            target.accept(new Pose2d(frame[6], frame[7], new Rotation2d(heading)));
        }
        if (error != null && frame[9] == 1.0) {
            error.accept(new Transform2d(frame[10], frame[11], new Rotation2d(frame[12])));
        }
        if (plannedSpeeds != null && frame[13] == 1.0) {
            plannedSpeeds.accept(new ChassisSpeeds(frame[14], frame[15], frame[16]));
        }
        noteDropped((long) frame[20]);
        int textAt = 0;
        while (read > 0) {
            for (int i = 0; i < read; i++) {
                textAt = dispatch(i * EVENT_LEN, textAt);
            }
            // the core keeps what one read had no room for; it is read again on this loop.
            read = frame[0] > 0 ? route.readLog(nowS, frame, events, text) : 0;
            textAt = 0;
        }
        if (path != null) {
            long key = route.planKey();
            if (key != pathKey) {
                pathKey = key;
                path.accept(CorePose.toWpi(route.plannedPoses(PATH_SAMPLES)));
            }
        }
        int leg = route.currentSegment();
        if (zones != null && leg != zonesLeg) {
            TempoZone[] inUse = zonesInUse(auto);
            if (inUse != null) {
                zonesLeg = leg;
                zones.accept(inUse);
            }
        }
        TempoAuto.Phase phase = auto.phase();
        if (state != null && (leg != stateLeg || phase != statePhase)) {
            stateLeg = leg;
            statePhase = phase;
            state.accept(new TempoState(autoName, step, leg, phase));
        }
        if (timing != null) {
            timing.accept(new TempoTiming(frame[17], routeTickS, (int) frame[18], frame[19],
                dropped));
        }
    }

    /**
     * the core has dropped {@code count} events this run: say so on the console when the count
     * grows, since a consumer never sees what was dropped, the first time and then at most every
     * few seconds, since the count can grow every loop.
     */
    void noteDropped(long count) {
        if (count > dropped) {
            long now = count;
            if (TempoConsole.due(droppedSaid)) {
                TempoConsole.err(() -> "[Tempo] logging dropped " + now
                    + " events so far this run: more arrived in one loop than the core's queue of"
                    + " 64 holds");
            }
            dropped = count;
        }
    }

    private final java.util.concurrent.atomic.AtomicLong droppedSaid =
        new java.util.concurrent.atomic.AtomicLong(Long.MIN_VALUE);

    /** the events the core has dropped this run, as last read. */
    long dropped() {
        return dropped;
    }

    /** one event at {@code at} in the events buffer; returns where the next one's text starts. */
    private int dispatch(int at, int textAt) {
        int kind = (int) events[at];
        int leg = (int) events[at + 1];
        switch (kind) {
            case 1 -> {
                if (replans != null) {
                    replans.accept(new TempoReplan(leg, REASONS[(int) events[at + 2]],
                        events[at + 3] == 1.0, events[at + 4]));
                }
            }
            case 2 -> {
                if (giveUps != null) {
                    Pose2d where = Double.isNaN(events[at + 3]) ? null
                        : new Pose2d(events[at + 3], events[at + 4], new Rotation2d(events[at + 5]));
                    giveUps.accept(new TempoGiveUp(leg, CAUSES[(int) events[at + 2]], where));
                }
            }
            case 3 -> {
                if (arrivals != null) {
                    arrivals.accept(new TempoArrival(leg, events[at + 2] == 1.0, events[at + 3],
                        events[at + 4]));
                }
            }
            case 4 -> {
                if (rotationEvents != null) {
                    double heading = events[at + 3];
                    rotationEvents.accept(new TempoRotationEvent(leg, TempoRotationEvent.Kind.AIM,
                        (int) events[at + 2], Double.isNaN(heading) ? null : new Rotation2d(heading)));
                }
            }
            case 5 -> {
                int length = (int) events[at + 7];
                if (warnings != null) {
                    warnings.accept(new TempoWarning(CODES[(int) events[at + 2]],
                        new String(text, textAt, length, StandardCharsets.UTF_8)));
                }
                return textAt + length;
            }
            default -> { }
        }
        return textAt;
    }

    /** the zones the current leg plans around, or null with no runtime. */
    private static TempoZone[] zonesInUse(TempoAuto auto) {
        int[] sizes = new int[2];
        AutoCoordination route = auto.coordination();
        if (route.logZones(new double[0], new byte[0], sizes) < 0) {
            return null;
        }
        double[] points = new double[sizes[0]];
        byte[] names = new byte[sizes[1]];
        int count = route.logZones(points, names, sizes);
        if (count < 0) {
            return null;
        }
        String[] nameList = new String(names, StandardCharsets.UTF_8).split("\n", -1);
        TempoZone[] out = new TempoZone[count];
        int at = 0;
        for (int i = 0; i < count; i++) {
            TempoZone.Kind kind = ZONE_KINDS[(int) points[at]];
            int corners = (int) points[at + 1];
            at += 2;
            Translation2d[] outline = new Translation2d[corners];
            for (int c = 0; c < corners; c++, at += 2) {
                outline[c] = new Translation2d(points[at], points[at + 1]);
            }
            out[i] = new TempoZone(kind, nameList[i], outline);
        }
        return out;
    }

    /**
     * the run was interrupted before its route finished: the state moves to {@code phase} on the
     * leg the route was driving, cancelled for a cancel and done for a Setlist run's endWhen or
     * giveUpAfter. A route that finishes reaches the done phase on its own ticks.
     */
    void ended(TempoAuto auto, TempoAuto.Phase phase) {
        if (state == null) {
            return;
        }
        int leg = auto.coordination().currentSegment();
        if (leg == stateLeg && statePhase == phase) {
            return;
        }
        stateLeg = leg;
        statePhase = phase;
        state.accept(new TempoState(autoName, step, leg, phase));
    }

    /** the route started command {@code name} on leg {@code leg}. */
    void command(String name, int leg) {
        if (commands != null) {
            commands.accept(new TempoCommandEvent(name, leg));
        }
    }

    /**
     * a Setlist route, step {@code step} of its auto, drives from {@code from} to its start
     * {@code to} first.
     */
    static void connect(int step, CorePose from, CorePose to) {
        Consumer<TempoConnect> connects = LogWiring.active().consumer(LogWiring.CONNECTS);
        if (connects != null) {
            connects.accept(new TempoConnect(step, from.toWpi(), to.toWpi()));
        }
    }

    // the pre-planning last handed to the prePlan consumer, so it hears each change once.
    private static String prePlanAuto;
    private static WarmProgress prePlanProgress;

    /** how the pre-planning of the auto named {@code auto}, warmed now, stands. */
    static void prePlan(String auto, Warmable warmed) {
        Consumer<TempoPrePlan> prePlan = LogWiring.active().consumer(LogWiring.PRE_PLAN);
        if (prePlan == null) {
            return;
        }
        WarmProgress progress = warmed.warmProgress();
        synchronized (RouteLog.class) {
            if (auto.equals(prePlanAuto) && progress.equals(prePlanProgress)) {
                return;
            }
            prePlanAuto = auto;
            prePlanProgress = progress;
        }
        prePlan.accept(new TempoPrePlan(auto, progress.ready(), progress.plansLanded(),
            progress.plansAsked()));
    }

    /** forget the pre-planning last reported: a test seam. */
    static synchronized void resetForTesting() {
        prePlanAuto = null;
        prePlanProgress = null;
    }

    /** the phase of ordinal {@code ordinal}. */
    static TempoAuto.Phase phase(int ordinal) {
        return PHASES[ordinal];
    }
}
