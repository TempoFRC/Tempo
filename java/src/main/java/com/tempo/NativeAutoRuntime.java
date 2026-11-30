package com.tempo;

import com.tempo.internal.CoreSpeeds;

import com.tempo.internal.CorePose;

import com.tempo.internal.Point2d;

import com.sun.jna.Memory;
import com.sun.jna.Pointer;
import com.tempo.internal.TempoNative;
import com.tempo.internal.TempoConsole;
import com.tempo.internal.TempoNativeFast;
import com.tempo.internal.commands.Lifecycle;
import java.nio.ByteOrder;
import java.nio.DoubleBuffer;
import java.nio.IntBuffer;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.List;

/**
 * the Java shell over the core auto sequencer ({@code tempo_auto_*}).
 * commands never cross the boundary: host predicates go down as bits each
 * tick, and hooks come back as {@code (segment, kind, index)} references
 * resolved here against the route's own {@link Composer.SegmentSpec} lists.
 */
final class NativeAutoRuntime implements AutoCloseable {
    // a slow tick says so at most every few seconds, so a slow loop does not fill the console
    private static final java.util.concurrent.atomic.AtomicLong SLOW_NATIVE_SAID =
        new java.util.concurrent.atomic.AtomicLong(Long.MIN_VALUE);

    private static final int FIRED_CAP = 64;
    // matches the native pose sampler's maximum output count.
    private static final int POSE_SAMPLE_CAP = 65_536;
    private static final int[] EMPTY_SKIPPED = new int[0];

    // the slots of the core's status block (tempo_auto_status); every one is the value the
    // matching single query returns at that moment.
    static final int STATUS_LEN = 27;
    // the slots one logging event takes (tempo_auto_log_v1).
    static final int LOG_EVENT_LEN = 8;
    private static final int S_PHASE = 0;
    private static final int S_SEGMENT = 1;
    private static final int S_REPLANS = 2;
    private static final int S_LAST_REPLAN = 3;
    private static final int S_REPLAN_FAILED = 4;
    private static final int S_SKIPPED = 5;
    private static final int S_MISSED = 6;
    private static final int S_WEDGED = 7;
    private static final int S_ELAPSED = 8;
    private static final int S_HAS_EXPECTED = 9;
    private static final int S_EXPECTED = 10;
    private static final int S_HAS_TARGET = 13;
    private static final int S_TARGET = 14;
    private static final int S_HAS_TARGET_HEADING = 16;
    private static final int S_TARGET_HEADING = 17;
    private static final int S_PATH_SERIAL = 18;
    private static final int S_PATH_REVISION = 19;
    private static final int S_AHEAD_HIGH = 20;
    private static final int S_AHEAD_LOW = 21;
    private static final int S_TARGET_DISTANCE = 24;
    private static final int S_TICK_X = 25;
    private static final int S_TICK_Y = 26;
    // room for a few of the core's passed-on-arrival lines; more are read again at length.
    private static final int PASSED_LINES_BYTES = 512;

    private final Pointer ptr;
    private final List<Composer.SegmentSpec> segments;
    private final List<com.tempo.internal.AutoCoordination.HookEvent> fired = new ArrayList<>();
    // the arriveWith command the core fired (kind 3) and the wrapper has not taken yet.
    private Lifecycle firedArrival;
    private final Memory speedsPointer = new Memory(3L * Double.BYTES);
    private final DoubleBuffer speeds3 = doubles(speedsPointer);
    private final double[] out3 = new double[3];
    private final double[] out1 = new double[1];
    private final double[] controlReference = new double[7];
    private final ControlSession controlSession = new ControlSession();
    private final Memory firedPointer = new Memory(3L * FIRED_CAP * Integer.BYTES);
    private final IntBuffer firedBuf = firedPointer.getByteBuffer(0, firedPointer.size())
        .order(ByteOrder.nativeOrder()).asIntBuffer();
    // Retain at most the adapter's 80 samples across eight upcoming units.
    // larger explicit requests use temporary storage rather than growing a
    // long-lived runtime to the largest diagnostic request it has seen.
    private static final int MAX_RETAINED_AHEAD_DOUBLES = 3 * 80 * 8;
    // the dashboard polyline's sample count, which every route samples again at each plan.
    private static final int RETAINED_SAMPLE_POSES = 250;
    private final double[] sampleScratch = new double[3 * RETAINED_SAMPLE_POSES];
    private double[] aheadScratch = new double[0];
    private double[] aimScratch = new double[0];
    // the core's status block: the tick writes it in the same call, and the segment, phase,
    // leg clock, reference pose, target, replan counts, skipped and missed counts and plan keys
    // a wrapper reads after it come from here, not from a native call each. Every answer
    // moves only inside tick() or a notify, which drop the block; a read after one asks the
    // core for the whole block again, at the last time it was told.
    private final Memory statusPointer = new Memory((long) STATUS_LEN * Double.BYTES);
    private final DoubleBuffer status = doubles(statusPointer);
    private boolean statusValid;
    private long statusNowBits;
    private double lastNowS;
    // runtimeStartPose() cache: the core's first answer, which never changes.
    private CorePose runtimeStartPose;
    // Successful ticks drain the native event queue. Notifications may refill it
    // before the host next drains its local Command queue.
    private boolean nativeFiredMayBePending = true;
    private final double[] statsOut = new double[3];
    private boolean closed;
    // the core's reason for the tick that returned -1, or null while every tick has
    // succeeded. See tickFault().
    private String tickFault;
    // the fault is a controller's end() that threw once the last leg had ended, which leaves the
    // run going.
    private boolean faultAfterLastLeg;
    private boolean lastLegMissedForTest;
    // the leg the latest successful tick found under way (DRIVING or HANDED_OFF) and that has
    // not ended since, or -1. The core's index moves to the next leg as a leg ends, before that
    // leg drives, and a controller's leg drives once the controller has produced a command.
    private int drivingLeg = -1;
    // Routes the next tick's native call to a null handle, which is a -1 the core
    // produces for real (zeroed command, error slot set). A test-only stand-in for
    // the one -1 path a host cannot reach on demand: the poisoned handle a caught
    // panic leaves behind.
    private boolean faultNextTickForTest;

    private static DoubleBuffer doubles(Memory memory) {
        memory.clear();
        return memory.getByteBuffer(0, memory.size()).order(ByteOrder.nativeOrder()).asDoubleBuffer();
    }

    private NativeAutoRuntime(Pointer ptr, List<Composer.SegmentSpec> segments,
            TreeSlots.Layout layout) {
        this.ptr = ptr;
        this.segments = segments;
        this.treeSlots = new TreeSlots(layout);
    }

    // Answers belong to this runtime; the frozen route owns the shared layout.
    private final TreeSlots treeSlots;

    /** Null when the core rejects the route; the caller has nowhere to fall back to. */
    static NativeAutoRuntime create(
            String routeJson, Alliance runtimeAlliance, List<Composer.SegmentSpec> segments,
            TreeSlots.Layout layout) {
        // Pay the one-time direct-mapping registration during construction
        // (disabled-time on a robot), not inside the first control tick.
        TempoNativeFast.ensureRegistered();
        byte[] bytes = routeJson.getBytes(StandardCharsets.UTF_8);
        byte alliance = switch (runtimeAlliance) {
            case BLUE -> (byte) 0;
            case RED -> (byte) 1;
            case NEUTRAL -> (byte) 2;
        };
        Pointer p = TempoNative.INSTANCE.tempo_auto_new(
            Tempo.pack().nativeHandle(), bytes, bytes.length, alliance);
        if (p == null) {
            return null;
        }
        NativeAutoRuntime runtime = new NativeAutoRuntime(p, segments, layout);
        runtime.sayPassedOnArrivalOnce(routeJson);
        return runtime;
    }

    /**
     * the core sequencer built from the core's reading of a config and of an authored route
     * ({@code tempo_auto_new_v2}), with planning mode {@code planningMode} (0 the default, 1
     * replay, 2 robot) and wait {@code planWaitS} (NaN for the default). {@code connector} marks a
     * Setlist connector's drive, whose lines are said apart from every other route's.
     *
     * @throws RuntimeException of the type the core's refusal selects
     *     ({@link com.tempo.internal.AuthoredRoute#problem})
     */
    static NativeAutoRuntime create(com.tempo.internal.ConfigHandle config,
            com.tempo.internal.AuthoredRoute route, Alliance runtimeAlliance, byte planningMode,
            double planWaitS, boolean connector, List<Composer.SegmentSpec> segments,
            TreeSlots.Layout layout) {
        TempoNativeFast.ensureRegistered();
        byte[] problem = new byte[1];
        Pointer pack = Tempo.pack().nativeHandle();
        Pointer p = TempoNative.INSTANCE.tempo_auto_new_v2(pack, config.pointer(),
            route.pointer(), allianceCode(runtimeAlliance), planningMode, planWaitS, problem);
        route.reachable();
        java.lang.ref.Reference.reachabilityFence(config);
        if (p == null) {
            // read on this thread, before anything else can overwrite it
            throw com.tempo.internal.AuthoredRoute.problem(
                problem[0], TempoNative.INSTANCE.tempo_last_error());
        }
        NativeAutoRuntime runtime = new NativeAutoRuntime(p, segments, layout);
        runtime.sayPassedOnArrivalOnce(config, route, planningMode, planWaitS, connector, pack);
        return runtime;
    }

    private static byte allianceCode(Alliance alliance) {
        return switch (alliance) {
            case BLUE -> (byte) 0;
            case RED -> (byte) 1;
            case NEUTRAL -> (byte) 2;
        };
    }

    // the routes whose passed-on-arrival lines were asked for, so a route that is built for
    // every run and every warm-up says them once. A warm-up's own throwaway route says none.
    private static final java.util.Set<String> ROUTES_SAID =
        java.util.concurrent.ConcurrentHashMap.newKeySet();
    // counts forgetSaidRoutes calls, so a route that said its lines before one says them again.
    private static volatile int saidEpoch;

    /** forget which routes have said their lines; for tests that build the same route again. */
    static void forgetSaidRoutes() {
        ROUTES_SAID.clear();
        saidEpoch++;
    }

    /**
     * say the lines once per route content: the serialized route the pair resolves to and the
     * planning mode, as a route built from that text says them. A connector's drive keys apart
     * from every other route's, so the two never share a key. The text is read only for a route
     * with lines whose pair has not said them yet.
     */
    private void sayPassedOnArrivalOnce(com.tempo.internal.ConfigHandle config,
            com.tempo.internal.AuthoredRoute route, byte planningMode, double planWaitS,
            boolean connector, Pointer pack) {
        String planning = planningMode + ":" + planWaitS + (connector ? ":connector" : "");
        if (!route.firstToSay(config, planning + ":" + saidEpoch)) {
            return;
        }
        List<String> lines = passedOnArrivalLines();
        if (lines.isEmpty()) {
            return;
        }
        String text = route.text(config, pack) + planning;
        if (!ROUTES_SAID.add(text.hashCode() + ":" + text.length())) {
            return;
        }
        for (String line : lines) {
            TempoConsole.err(line);
        }
    }

    private void sayPassedOnArrivalOnce(String routeJson) {
        if (routeJson.contains(",\"warmup\":true")
                || !ROUTES_SAID.add(routeJson.hashCode() + ":" + routeJson.length())) {
            return;
        }
        for (String line : passedOnArrivalLines()) {
            TempoConsole.err(line);
        }
    }

    /**
     * the core's console lines for passed triggers the leg's arrival may fire rather than the
     * robot reaching the element; printed once when the runtime is built.
     */
    List<String> passedOnArrivalLines() {
        byte[] buffer = new byte[PASSED_LINES_BYTES];
        int length = TempoNative.INSTANCE.tempo_auto_passed_on_arrival_lines(
            ptr, buffer, buffer.length);
        if (length <= 0) {
            return List.of();
        }
        if (length > buffer.length) {
            buffer = new byte[length];
            length = TempoNative.INSTANCE.tempo_auto_passed_on_arrival_lines(
                ptr, buffer, buffer.length);
        }
        String text = new String(
            buffer, 0, Math.min(length, buffer.length), StandardCharsets.UTF_8);
        return List.of(text.split("\n"));
    }

    /** whether the first plan is cached: false while a worker negotiates, or with no first route. */
    boolean warm() {
        statusValid = false;
        int cached = TempoNative.INSTANCE.tempo_auto_warm(ptr);
        if (cached < 0) {
            String reason = TempoNative.INSTANCE.tempo_last_error();
            coreFault(reason == null || reason.isEmpty()
                ? "the core warm failed without a reason" : reason);
        }
        return cached == 1;
    }

    /**
     * {@link #warm()} for a disabled robot that reports the pose given, in the frame the tick
     * takes, at {@code nowS}: the core also plans the first leg from where the robot rests.
     * Returns the core's code: bit 1 where the first plan is cached, bit 2 where this call
     * asked for a plan from the robot's pose, bit 4 where nothing is left to plan for a robot
     * that stays at this pose; 0 on a fault, which {@link #tickFault()} holds.
     */
    int warmFrom(double xM, double yM, double headingRad, double nowS) {
        statusValid = false;
        int code = TempoNativeFast.tempo_auto_warm_from_v1(ptr, xM, yM, headingRad, nowS);
        if (code < 0) {
            String reason = TempoNative.INSTANCE.tempo_last_error();
            coreFault(reason == null || reason.isEmpty()
                ? "the core warm failed without a reason" : reason);
            return 0;
        }
        return code;
    }

    /**
     * whether the later legs' look-ahead plans are asked for, for a route whose first leg plans
     * from the live pose: false while a worker negotiates the route's junctions, or once the
     * auto runs.
     */
    boolean warmLaterLegs() {
        statusValid = false;
        int asked = TempoNative.INSTANCE.tempo_auto_warm_later_legs_v1(ptr);
        if (asked < 0) {
            String reason = TempoNative.INSTANCE.tempo_last_error();
            coreFault(reason == null || reason.isEmpty()
                ? "the core warm failed without a reason" : reason);
        }
        return asked == 1;
    }

    /**
     * end the route moving into the drive {@code request} names, the next route as the core
     * holds it ({@code tempo_auto_flow_into_v2}): whether it now ends moving.
     *
     * @throws RuntimeException of the type the core's refusal selects
     *     ({@link com.tempo.internal.AuthoredRoute#problem}) where the next route does not
     *     resolve or the drive cannot give Speed.FULL
     */
    boolean flowInto(com.tempo.internal.ComposerAccess.FlowRequest request) {
        byte[] code = new byte[1];
        int result;
        try {
            result = TempoNative.INSTANCE.tempo_auto_flow_into_v2(ptr, request.route().pointer(),
                request.config().pointer(), request.fraction(),
                (byte) (request.freeHeading() ? 1 : 0), (byte) (request.compareHeading() ? 1 : 0),
                request.translationM(), request.rotationRad(), code);
        } finally {
            request.route().reachable();
            java.lang.ref.Reference.reachabilityFence(request.config());
        }
        if (result < 0) {
            // read on this thread, before anything else can overwrite it
            String why = TempoNative.INSTANCE.tempo_last_error();
            if (code[0] != 0) {
                throw com.tempo.internal.AuthoredRoute.problem(code[0], why);
            }
            throw new TempoException("tempo_auto_flow_into_v1 failed: " + why);
        }
        return result == 1;
    }

    /**
     * start the first leg from the robot moving at the field-frame velocity and turn rate the
     * route before it left: whether the route flows in.
     */
    boolean flowIn(double vxMps, double vyMps, double omegaRadS) {
        int result = TempoNative.INSTANCE.tempo_auto_flow_in_v1(ptr, vxMps, vyMps, omegaRadS);
        if (result < 0) {
            throw new TempoException("tempo_auto_flow_in_v1 failed: "
                + TempoNative.INSTANCE.tempo_last_error());
        }
        return result == 1;
    }

    /** plan the first leg ahead from {@code state}, six values: whether it was asked for. */
    boolean expectEntry(double[] state) {
        int result = TempoNative.INSTANCE.tempo_auto_expect_entry_v1(ptr, state);
        if (result < 0) {
            throw new TempoException("tempo_auto_expect_entry_v1 failed: "
                + TempoNative.INSTANCE.tempo_last_error());
        }
        return result == 1;
    }

    /**
     * x, y, heading, vx, vy and turn rate where the route's last plan hands the robot over,
     * then the last leg's moving handover distance and 1 where the route flows into the next
     * route itself or 0 where into a drive to its start; null while there is no such plan.
     */
    double[] plannedExit() {
        if (closed) {
            return null;
        }
        double[] out = new double[8];
        int result = TempoNative.INSTANCE.tempo_auto_planned_exit_v1(ptr, out);
        if (result < 0) {
            throw new TempoException("tempo_auto_planned_exit_v1 failed: "
                + TempoNative.INSTANCE.tempo_last_error());
        }
        return result == 1 ? out : null;
    }

    /**
     * vx, vy, turn rate and the moving handover distance a route that ended moving into the
     * next drive left, then 1 where it flowed into the next route itself or 0 where into a
     * drive to its start; or null.
     */
    double[] flowedOut() {
        if (closed) {
            return null;
        }
        double[] out = new double[5];
        int result = TempoNative.INSTANCE.tempo_auto_flowed_out_v1(ptr, out);
        if (result < 0) {
            throw new TempoException("tempo_auto_flowed_out_v1 failed: "
                + TempoNative.INSTANCE.tempo_last_error());
        }
        return result == 1 ? out : null;
    }

    /**
     * the planning groups whose warm-up plan found no route, the first and last leg of each
     * into {@code out}, which holds two values a group; how many were written, 0 on a closed
     * or faulted runtime.
     */
    int warmNoRoute(int[] out) {
        if (closed) {
            return 0;
        }
        int cap = out.length / 2;
        int found = TempoNative.INSTANCE.tempo_auto_warm_no_route_v1(ptr, out, cap);
        return Math.max(0, Math.min(found, cap));
    }

    /**
     * the warm-up's plans landed and asked for, into {@code out[0]} and {@code out[1]}; false,
     * with {@code out} untouched, on a closed or faulted runtime.
     */
    boolean warmProgress(int[] out) {
        if (closed) {
            return false;
        }
        return TempoNativeFast.tempo_auto_warm_progress_v1(ptr, out) == 0;
    }

    /**
     * what the first leg drove, as {@code tempo_auto_first_plan_source_v1} codes it; 0, not yet
     * decided, on a closed runtime.
     */
    int firstPlanSource() {
        if (closed) {
            return 0;
        }
        return Math.max(0, TempoNativeFast.tempo_auto_first_plan_source_v1(ptr));
    }

    /** ask the core for exactly the logging items in {@code mask}. */
    void setLogMask(int mask) {
        if (!closed) {
            TempoNative.INSTANCE.tempo_auto_set_log_mask(ptr, mask);
        }
    }

    private Memory logFrame;
    private Memory logEvents;
    private Memory logText;

    private static Memory logBuffer(Memory previous, long bytes) {
        if (previous != null && previous.size() >= bytes) return previous;
        Memory next = new Memory(Math.max(1L, bytes));
        next.clear();
        if (previous != null) previous.close();
        return next;
    }

    /**
     * the logging frame at {@code nowS} and the queued events, as {@code tempo_auto_log_v1}
     * writes them; returns the events written, 0 on a refused call.
     */
    int readLog(double nowS, double[] frame, double[] events, byte[] text) {
        if (closed) {
            return 0;
        }
        logFrame = logBuffer(logFrame, (long) frame.length * Double.BYTES);
        logEvents = logBuffer(logEvents, (long) events.length * Double.BYTES);
        logText = logBuffer(logText, text.length);
        int written = TempoNativeFast.tempo_auto_log_v1(ptr, nowS, logFrame, frame.length,
            logEvents, events.length / LOG_EVENT_LEN, logText, text.length);
        if (written >= 0) {
            logFrame.read(0, frame, 0, frame.length);
            logEvents.read(0, events, 0, written * LOG_EVENT_LEN);
            int bytes = 0;
            for (int i = 0; i < written; i++) bytes += (int) events[i * LOG_EVENT_LEN + 7];
            if (bytes > 0) logText.read(0, text, 0, bytes);
        }
        return Math.max(written, 0);
    }

    /** the zones the current leg plans around, as {@code tempo_auto_log_zones_v1} writes them. */
    int logZones(double[] points, byte[] names, int[] sizes) {
        if (closed) {
            return -1;
        }
        return TempoNative.INSTANCE.tempo_auto_log_zones_v1(
            ptr, points, points.length, names, names.length, sizes);
    }

    /**
     * anchor the auto clock matchTime counts from, in the tick time base; accepted only
     * before the first tick.
     */
    void anchorAutoClock(double autoStartS) {
        if (!closed) {
            TempoNative.INSTANCE.tempo_auto_set_auto_start(ptr, autoStartS);
        }
    }

    /**
     * the robot code has just reset odometry to the runtime start, the pose getter having
     * reported {@code before} just before it; the route rests until the getter shows the
     * reset. Accepted only before the first tick.
     */
    void awaitStartReset(CorePose before) {
        if (!closed) {
            TempoNative.INSTANCE.tempo_auto_await_start_reset_v1(
                ptr, before.xM(), before.yM(), before.headingRad());
        }
    }

    void rejectInput(CorePose pose, double nowS) {
        if (!closed) {
            TempoNativeFast.tempo_auto_tick(
                ptr, pose.xM(), pose.yM(), pose.headingRad(), nowS,
                (byte) 0, 0, 0, null, 0, speedsPointer, null, 0);
            invalidateCaches();
            lastNowS = Double.isFinite(nowS) ? nowS : lastNowS;
        }
    }

    /**
     * one tick. A predicate, aim supplier or other robot-code callback that throws
     * cancels the core run before the exception leaves, as Python's runtime does, so a
     * caller that ticks the auto directly is left with no run that drives on. A tick
     * fault returns zero and latches {@link #tickFault()} with nothing thrown.
     */
    CoreSpeeds tick(CorePose pose, double nowS) {
        try {
            return sampleAndTick(pose, nowS);
        } catch (RuntimeException | Error failure) {
            if (!closed) {
                try {
                    cancel();
                } catch (RuntimeException | Error cleanup) {
                    failure.addSuppressed(cleanup);
                }
            }
            throw failure;
        }
    }

    private CoreSpeeds sampleAndTick(CorePose pose, double nowS) {
        // the re-entry loop: -2 means the tick transitioned into a segment
        // whose predicates/suppliers must be sampled fresh: re-read the
        // current spec and call again at the same time, so the answers a leg
        // drives with are always its own (bounded: each re-entry starts at a
        // strictly later segment).
        int n;
        int reentries = 0;
        long loopStart = 0;
        boolean posed = Double.isFinite(pose.xM()) && Double.isFinite(pose.yM())
            && Double.isFinite(pose.headingRad());
        do {
            // Defensive bound: the reentry contract is already bounded (each -2
            // advances a segment), but an unbounded loop here stalls the main loop
            // with no output. The cap sits far above any legitimate chain of
            // mid-tick transitions, so exceeding it throws instead of spinning.
            if (++reentries > 4 * segments.size() + 16) {
                throw new IllegalStateException(
                    "[Tempo] native tick re-entry loop exceeded " + (4 * segments.size() + 16)
                        + " iterations in " + (System.nanoTime() - loopStart) / 1_000_000
                        + " ms on leg " + (currentSegment() + 1)
                        + ". This is a Tempo bug; please report the log");
            }
            Composer.SegmentSpec spec = currentSpec();
            // the core reads no host answer on a tick without a pose, so no robot-code
            // predicate or supplier runs for one.
            // each check this leg can read is asked once; endWhen, when triggers, when aims
            // and the trees' slots share the answer.
            byte until = 0;
            long whenBits = 0;
            long aimWhenBits = 0;
            if (posed) {
                treeSlots.ask(currentSegment());
                until = (byte) (treeSlots.until() ? 1 : 0);
                whenBits = treeSlots.whenBits();
                aimWhenBits = treeSlots.aimBits();
            }

            // Aims evaluate in the core; only what lives in robot code
            // crosses: Condition.when answers as bits, supplier values as
            // two slots per aim.
            double[] aimSupplied = null;
            List<Aim> aims = posed ? spec.aims() : List.of();
            for (int i = 0; i < aims.size(); i++) {
                Aim a = aims.get(i);
                if (a.kind() == Aim.Kind.SUPPLIED_HEADING) {
                    if (aimSupplied == null) {
                        aimSupplied = nanScratch(2 * aims.size());
                    }
                    edu.wpi.first.math.geometry.Rotation2d r = a.headingSupplier().get();
                    if (r != null) {
                        aimSupplied[2 * i] = r.getRadians();
                    }
                } else if (a.kind() == Aim.Kind.TOWARD_SUPPLIER) {
                    if (aimSupplied == null) {
                        aimSupplied = nanScratch(2 * aims.size());
                    }
                    Point2d p = a.pointSupplier().get();
                    if (p != null) {
                        aimSupplied[2 * i] = p.xM();
                        aimSupplied[2 * i + 1] = p.yM();
                    }
                }
            }

            long nativeStart = System.nanoTime();
            if (reentries == 1) loopStart = nativeStart;
            Pointer handle = ptr;
            if (faultNextTickForTest) {
                faultNextTickForTest = false;
                handle = null;
            }
            // a tick can enqueue before returning -2 or failing. Until a final
            // successful tick drains it, the native queue must remain readable.
            nativeFiredMayBePending = true;
            n = TempoNativeFast.tempo_auto_tick_status(
                handle, pose.xM(), pose.yM(), pose.headingRad(), nowS,
                until, whenBits, aimWhenBits,
                aimSupplied, aimSupplied == null ? 0 : aimSupplied.length,
                speedsPointer, firedPointer, FIRED_CAP, statusPointer, STATUS_LEN);
            // the tick is the seam that advances segments; every re-entry
            // (and the post-tick spec lookup) must re-read. A tick that returned 0 or more
            // wrote the status block at nowS; the other returns left it alone.
            invalidateCaches();
            if (n == -2) {
                drivingLeg = -1;
            }
            if (n >= 0) {
                statusValid = true;
                statusNowBits = Double.doubleToRawLongBits(nowS);
            }
            lastNowS = Double.isFinite(nowS) ? nowS : lastNowS;
            long nativeMs = (System.nanoTime() - nativeStart) / 1_000_000;
            if (nativeMs > 250 && TempoConsole.due(SLOW_NATIVE_SAID)) {
                TempoConsole.err("[Tempo] SLOW NATIVE tempo_auto_tick: " + nativeMs
                    + " ms (reentry " + reentries + ", leg " + (currentSegment() + 1) + ")");
            }
        } while (n == -2);
        if (n < 0) {
            // the -1 contract: the core has already written [0, 0, 0] into speeds3
            // and named the cause in its per-thread error slot, which is read here,
            // before any other native call on this thread can overwrite it. Nothing
            // was drained, and a handle whose tick panicked keeps answering -1, so
            // the reason is latched for the owner to end the auto on.
            String reason = TempoNative.INSTANCE.tempo_last_error();
            coreFault(reason == null || reason.isEmpty()
                ? "the core tick failed without a reason" : reason);
            return CoreSpeeds.ZERO;
        }
        // a tick on a non-finite clock returns zero without draining. TempoAuto
        // filters it before this call; preserve that distinction here as well. A
        // tick without a pose drains like any other. n counts every firing the
        // tick queued, and only FIRED_CAP of them fit the buffer; the rest stay
        // queued for drainFired on the same loop.
        if (nativeFiredMayBePending && n <= FIRED_CAP && Double.isFinite(nowS)) {
            nativeFiredMayBePending = false;
        }
        resolveFired(n);
        CoreSpeeds cmd = new CoreSpeeds(speeds3.get(0), speeds3.get(1), speeds3.get(2));

        Composer.SegmentSpec post = currentSpec();
        try {
            // the phase cannot move again until the next tick, so one read serves the
            // whole tail: the reads and the session calls below never advance the core.
            int phase = phaseCode();
            int activeLeg = controlSession.activeLeg();
            if (activeLeg >= 0 && (phase != 2 || currentSegment() != activeLeg)) {
                drivingLeg = -1;
                boolean endedShort = wasMissed(activeLeg) || phase == 6;
                if (lastLegEnded(phase)) {
                    endControl(endedShort);
                } else {
                    controlSession.end(endedShort);
                }
            }
            int underWay = phase == 2 || phase == 7 ? currentSegment() : -1;
            boolean controlled = post.followMode().hasHook() && phase == 2;
            // a controller's leg drives once the controller has produced a command
            drivingLeg = !controlled || activeLeg == underWay ? underWay : -1;
            if (controlled) {
                int status = TempoNativeFast.tempo_auto_control_reference(ptr, nowS, controlReference);
                cmd = controlSession.compute(post.followMode(), currentSegment(), pose, nowS,
                    segmentElapsedS(nowS), cmd, controlReference, status);
                if (closed || phaseCode() != 2) return CoreSpeeds.ZERO;
                if (TempoNativeFast.tempo_auto_record_output_v1(ptr, nowS,
                        cmd.vxMps(), cmd.vyMps(), cmd.omegaRadPs()) < 0) {
                    throw new IllegalStateException(TempoNative.INSTANCE.tempo_last_error());
                }
                drivingLeg = underWay;
            } else {
                controlSession.end(phase == 6);
            }
        } catch (RuntimeException error) {
            coreFault("custom controller failed: " + error);
            try { controlSession.end(true); }
            catch (RuntimeException cleanup) { error.addSuppressed(cleanup); }
            return CoreSpeeds.ZERO;
        }
        return cmd;
    }

    /**
     * the core's reason for a tick that returned -1, or {@code null} while every tick
     * has succeeded. A -1 comes with a zero command already; what the owner needs from
     * here is the reason, and the fact that the handle may be poisoned and must not be
     * driven again.
     */
    String tickFault() {
        return tickFault;
    }

    /** the leg driving as of the latest successful tick and not ended since, or -1. */
    int drivingLeg() {
        return drivingLeg;
    }

    /** a host signal may have ended the driving leg: it no longer counts once the core left it. */
    private void noteDrivingLegLeft() {
        if (drivingLeg < 0) {
            return;
        }
        int phase = phaseCode();
        if ((phase != 2 && phase != 7) || currentSegment() != drivingLeg) {
            drivingLeg = -1;
        }
    }

    /** {@link #tickFault()}, unless it leaves the run going to its end; else null. */
    String stoppingFault() {
        return faultAfterLastLeg ? null : tickFault;
    }

    /**
     * whether the fault in {@link #tickFault()} is a controller's end() that threw once the
     * last leg had ended, which leaves the run going.
     */
    boolean faultAfterLastLeg() {
        return faultAfterLastLeg;
    }

    private void coreFault(String reason) {
        tickFault = reason;
        faultAfterLastLeg = false;
    }

    /**
     * whether core phase {@code phase} has the last leg over without failing: POST_BLOCKING on
     * it, or DONE, and neither failed nor skipped. A leg only missed still counts, as it still
     * runs the runAfter commands. WAITING does not: it names the leg about to start.
     */
    private boolean lastLegEnded(int phase) {
        int last = segments.size() - 1;
        if (phase != 5 && (phase != 3 || currentSegment() < last)) {
            return false;
        }
        for (int index : failedSegments()) {
            if (index == last) return false;
        }
        for (int index : skippedSegments()) {
            if (index == last) return false;
        }
        return true;
    }

    /** Make the next {@link #tick} take the core's -1 path. Test seam. */
    void faultNextTickForTest() {
        faultNextTickForTest = true;
    }

    /**
     * the supplied-aim slots, NaN where robot code yielded nothing. Two per aim, so the
     * length only changes with the segment; the buffer is the runtime's, like the speeds
     * and fired-reference buffers beside it.
     */
    private double[] nanScratch(int len) {
        if (aimScratch.length != len) {
            aimScratch = new double[len];
        }
        java.util.Arrays.fill(aimScratch, Double.NaN);
        return aimScratch;
    }

    List<com.tempo.internal.AutoCoordination.HookEvent> drainFired() {
        // the notify seams (blocking-done, arrival, failure) fire runDuring /
        // fail-case references outside any tick; pull those from the core
        // before flushing, so they land in the same wrapper loop.
        if (nativeFiredMayBePending) {
            drainFiredIntoQueue();
        }
        if (fired.isEmpty()) {
            return List.of();
        }
        List<com.tempo.internal.AutoCoordination.HookEvent> out = List.copyOf(fired);
        fired.clear();
        return out;
    }

    private void drainFiredIntoQueue() {
        // a drain writes at most FIRED_CAP firings, and a full buffer may leave
        // more queued, so drain until one comes back short. Each pass takes a
        // full buffer off a finite queue.
        int n;
        do {
            n = TempoNativeFast.tempo_auto_drain_fired(ptr, firedPointer, FIRED_CAP);
            resolveFired(n);
        } while (n >= FIRED_CAP);
        nativeFiredMayBePending = false;
    }

    private void resolveFired(int n) {
        for (int i = 0; i < Math.min(n, FIRED_CAP); i++) {
            Composer.SegmentSpec s = segments.get(firedBuf.get(3 * i));
            int index = firedBuf.get(3 * i + 2);
            int kind = firedBuf.get(3 * i + 1);
            if (kind == 3) {
                firedArrival = s.arriveWith();
                continue;
            }
            Lifecycle cmd = switch (kind) {
                case 0 -> s.runDuring().get(index);
                case 1, 4 -> s.timedTriggers().get(index).lifecycle();
                default -> s.failCaseFallback();
            };
            if (cmd != null) {
                fired.add(new com.tempo.internal.AutoCoordination.HookEvent(cmd, kind == 4));
            }
        }
    }

    /** the current leg's end heading in the runtime frame, empty for face-travel. */
    java.util.OptionalDouble currentTargetHeading() {
        double heading = currentTargetHeadingOrNaN();
        return Double.isNaN(heading)
            ? java.util.OptionalDouble.empty()
            : java.util.OptionalDouble.of(heading);
    }

    /** the current leg's end heading in the runtime frame, NaN for face-travel. */
    double currentTargetHeadingOrNaN() {
        status();
        return status.get(S_HAS_TARGET_HEADING) == 0 ? Double.NaN : status.get(S_TARGET_HEADING);
    }

    /** Distance to the current target, using the tick's core result for the same XY. */
    double currentTargetDistance(CorePose pose) {
        DoubleBuffer block = status();
        if (pose.xM() == block.get(S_TICK_X) && pose.yM() == block.get(S_TICK_Y)) {
            return block.get(S_TARGET_DISTANCE);
        }
        if (block.get(S_HAS_TARGET) == 0) return Double.NaN;
        return com.tempo.internal.CoreMath.hypot(
            pose.xM() - block.get(S_TARGET), pose.yM() - block.get(S_TARGET + 1));
    }

    /** the status block as of the last tick or notify, asked of the core when one dropped it. */
    private DoubleBuffer status() {
        if (!statusValid) {
            refreshStatus(lastNowS);
        }
        return status;
    }

    /** the status block at {@code nowS}, for the slots that depend on the time. */
    private DoubleBuffer statusAt(double nowS) {
        if (!statusValid || Double.doubleToRawLongBits(nowS) != statusNowBits) {
            refreshStatus(nowS);
        }
        return status;
    }

    private void refreshStatus(double nowS) {
        if (TempoNativeFast.tempo_auto_status(ptr, nowS, statusPointer, STATUS_LEN) < 0) {
            if (ptr != null && tickFault == null) {
                // a live handle the core could not read: the reason is latched for the owner
                // to end the auto on, as a refused tick's is.
                String reason = TempoNative.INSTANCE.tempo_last_error();
                tickFault = "the core could not read the auto's status: "
                    + (reason == null || reason.isEmpty() ? "no reason given" : reason);
            }
            // nothing stands, and a phase read of a refused handle is CANCELLED, as the single
            // phase query answers a null one.
            for (int i = 0; i < STATUS_LEN; i++) status.put(i, 0.0);
            status.put(S_PHASE, 6.0);
            status.put(S_ELAPSED, Double.NaN);
            status.put(S_TARGET_DISTANCE, Double.NaN);
        }
        statusValid = true;
        statusNowBits = Double.doubleToRawLongBits(nowS);
    }

    Composer.SegmentSpec currentSpec() {
        return segments.get(Math.min(currentSegment(), segments.size() - 1));
    }

    int currentSegment() {
        // read 5-6 times per wrapper tick (spec lookups, tolerance checks,
        // telemetry) but it can only change inside tick() or a notify; the status
        // block serves it between those seams instead of crossing JNA every read.
        return (int) status().get(S_SEGMENT);
    }

    private void invalidateCaches() {
        statusValid = false;
    }

    int phaseCode() {
        return (int) status().get(S_PHASE);
    }

    TempoAuto.Phase phase() {
        return switch (phaseCode()) {
            case 0 -> TempoAuto.Phase.NOT_STARTED;
            case 1 -> TempoAuto.Phase.PRE_BLOCKING;
            case 2 -> TempoAuto.Phase.DRIVING;
            case 3 -> TempoAuto.Phase.POST_BLOCKING;
            case 4 -> TempoAuto.Phase.WAITING;
            case 5 -> TempoAuto.Phase.DONE;
            case 7 -> TempoAuto.Phase.HANDED_OFF;
            default -> TempoAuto.Phase.CANCELLED;
        };
    }

    boolean isComplete() {
        // CANCELLED, or DONE with the last command at rest: a route that ends
        // while the robot moves keeps ticking after DONE, slowing within the
        // last leg's limits, until the core reports it complete
        int phase = phaseCode();
        if (phase == 6) {
            return true;
        }
        return phase == 5 && TempoNativeFast.tempo_auto_is_complete(ptr) != 0;
    }

    /** the robot's measured robot-relative motion, for the core's command bound. */
    void setMeasuredMotion(double vxMps, double vyMps, double omegaRadPs) {
        TempoNativeFast.tempo_auto_set_measured_motion_v1(ptr, vxMps, vyMps, omegaRadPs);
    }

    void notifyBlockingDone(double nowS) {
        nativeFiredMayBePending = true;
        invalidateCaches();
        lastNowS = nowS;
        TempoNativeFast.tempo_auto_notify_blocking_done(ptr, nowS);
    }

    void notifyArrived(double nowS) {
        nativeFiredMayBePending = true;
        invalidateCaches();
        lastNowS = nowS;
        TempoNativeFast.tempo_auto_notify_arrived(ptr, nowS);
        noteDrivingLegLeft();
        if (phaseCode() != 2) endControl(false);
    }

    /** report the last leg as missed, with no failure, once it has left DRIVING. Test seam. */
    void reportLastLegMissedForTest() {
        lastLegMissedForTest = true;
    }

    /** the core takes the driving leg as arrived with no wrapper call. Test seam. */
    void arriveInCoreForTest(double nowS) {
        nativeFiredMayBePending = true;
        invalidateCaches();
        lastNowS = nowS;
        TempoNativeFast.tempo_auto_notify_arrived(ptr, nowS);
    }

    /**
     * the arriveWith command the core fired since the last call, or null. Drains the core's
     * queue first, so a handoff a notify fired is seen on the same loop.
     */
    Lifecycle takeFiredArrival() {
        if (nativeFiredMayBePending) {
            drainFiredIntoQueue();
        }
        Lifecycle arrival = firedArrival;
        firedArrival = null;
        return arrival;
    }

    void notifyHandoffRefused(double nowS) {
        nativeFiredMayBePending = true;
        invalidateCaches();
        lastNowS = nowS;
        TempoNativeFast.tempo_auto_notify_handoff_refused(ptr, nowS);
    }

    void notifyHandoffDone(double nowS) {
        nativeFiredMayBePending = true;
        invalidateCaches();
        lastNowS = nowS;
        TempoNativeFast.tempo_auto_notify_handoff_done(ptr, nowS);
        noteDrivingLegLeft();
    }

    /**
     * the runtime-frame start pose, or null while the core refuses the read. The core fixes
     * the pose when it builds the runtime (the authored start, mirrored or not), and the
     * wrapper publishes it every tick it is not driving, so the first answer is kept.
     */
    CorePose runtimeStartPose() {
        if (runtimeStartPose == null
                && TempoNativeFast.tempo_auto_runtime_start_pose(ptr, out3) != 0) {
            runtimeStartPose = new CorePose(out3[0], out3[1], out3[2]);
        }
        return runtimeStartPose;
    }

    boolean wedged() {
        return status().get(S_WEDGED) != 0;
    }

    CorePose expectedPose(double nowS) {
        DoubleBuffer block = statusAt(nowS);
        if (block.get(S_HAS_EXPECTED) == 0) {
            return null;
        }
        return new CorePose(block.get(S_EXPECTED), block.get(S_EXPECTED + 1), block.get(S_EXPECTED + 2));
    }

    /**
     * the reference pose at {@code nowS} written to {@code out3}: false, and {@code out3}
     * untouched, when the route is not driving.
     */
    boolean expectedPoseInto(double nowS, double[] out3) {
        DoubleBuffer block = statusAt(nowS);
        if (block.get(S_HAS_EXPECTED) == 0) {
            return false;
        }
        out3[0] = block.get(S_EXPECTED);
        out3[1] = block.get(S_EXPECTED + 1);
        out3[2] = block.get(S_EXPECTED + 2);
        return true;
    }

    Point2d currentTarget() {
        DoubleBuffer block = status();
        if (block.get(S_HAS_TARGET) == 0) {
            return null;
        }
        return new Point2d(block.get(S_TARGET), block.get(S_TARGET + 1));
    }

    /** whether the current leg has a target in the runtime frame. */
    boolean hasCurrentTarget() {
        return status().get(S_HAS_TARGET) != 0;
    }

    /** the current leg's target x in the runtime frame, NaN when there is none. */
    double currentTargetX() {
        return status().get(S_TARGET);
    }

    /** the current leg's target y in the runtime frame, NaN when there is none. */
    double currentTargetY() {
        return status().get(S_TARGET + 1);
    }

    /**
     * identifies the plan {@link #plannedPoses} samples: the plan's serial in the high 32
     * bits and its control revision in the low 32, 0 for none. While it stands that polyline
     * stands.
     */
    long pathKey() {
        DoubleBuffer block = status();
        return ((long) block.get(S_PATH_SERIAL) << 32) | (long) block.get(S_PATH_REVISION);
    }

    /** identifies the look-ahead polyline {@link #plannedPosesAhead} samples, 0 for none. */
    long aheadKey() {
        DoubleBuffer block = status();
        return ((long) block.get(S_AHEAD_HIGH) << 32) | (long) block.get(S_AHEAD_LOW);
    }

    /** Null when the core refuses the read; out3 then still holds the previous one. */
    TempoAuto.Progress progress(double nowS) {
        if (TempoNativeFast.tempo_auto_progress(ptr, nowS, out3) == 0) {
            return null;
        }
        return new TempoAuto.Progress((int) out3[0], (int) out3[1], out3[2]);
    }

    CorePose[] plannedPoses(int count) {
        int requested = Math.max(0, Math.min(POSE_SAMPLE_CAP, count));
        double[] out = new double[3 * Math.max(requested, 1)];
        int n = TempoNativeFast.tempo_auto_planned_poses(ptr, requested, out);
        CorePose[] poses = new CorePose[n];
        for (int i = 0; i < n; i++) {
            poses[i] = new CorePose(out[3 * i], out[3 * i + 1], out[3 * i + 2]);
        }
        return poses;
    }

    /**
     * the active plan sampled at up to {@code count} poses, three doubles each (x, y, heading),
     * in an array of exactly the poses the core wrote.
     */
    double[] plannedSamples(int count) {
        int requested = Math.max(0, Math.min(POSE_SAMPLE_CAP, count));
        double[] out = requested <= RETAINED_SAMPLE_POSES
            ? sampleScratch : new double[3 * Math.max(requested, 1)];
        int n = TempoNativeFast.tempo_auto_planned_poses(ptr, requested, out);
        return java.util.Arrays.copyOf(out, 3 * Math.max(n, 0));
    }

    /** the look-ahead polyline as {@link #plannedSamples} gives the plan's. */
    double[] plannedSamplesAhead(int countPerUnit) {
        int maxTotal = Math.multiplyExact(Math.max(countPerUnit, 1), 8);
        int required = Math.multiplyExact(3, maxTotal);
        double[] out;
        if (required <= MAX_RETAINED_AHEAD_DOUBLES) {
            if (aheadScratch.length < required) {
                aheadScratch = new double[required];
            }
            out = aheadScratch;
        } else {
            out = new double[required];
        }
        int n = TempoNativeFast.tempo_auto_planned_poses_ahead(
            ptr, countPerUnit, out, maxTotal);
        return java.util.Arrays.copyOf(out, 3 * Math.max(n, 0));
    }

    /** [replans, lastReplanAtS (NaN = none), failed(0/1)], reused buffer, valid until the next call. */
    double[] replanStats() {
        DoubleBuffer block = status();
        // the count is a u32 the core writes as a double: the int a signed read of it gives.
        statsOut[0] = (int) (long) block.get(S_REPLANS);
        statsOut[1] = block.get(S_LAST_REPLAN);
        statsOut[2] = block.get(S_REPLAN_FAILED) != 0 ? 1 : 0;
        return statsOut;
    }

    /** how many replans have installed a plan, as the signed view of the core's u32 count. */
    int replanCount() {
        return (int) (long) status().get(S_REPLANS);
    }

    /** whether any replan attempt has failed outright. */
    boolean replanFailed() {
        return status().get(S_REPLAN_FAILED) != 0;
    }

    /** how many legs the core dropped, without copying their indices out. */
    int skippedCount() {
        return (int) status().get(S_SKIPPED);
    }

    /** Legs the core dropped for want of a route, in drive order. */
    int[] skippedSegments() {
        int n = TempoNativeFast.tempo_auto_skipped_segments(ptr, null, 0);
        if (n <= 0) {
            return EMPTY_SKIPPED;
        }
        int[] out = new int[n];
        int written = TempoNativeFast.tempo_auto_skipped_segments(ptr, out, n);
        return written == n ? out : java.util.Arrays.copyOf(out, Math.min(written, n));
    }

    /** True when the core drove {@code segment} and it ended out of tolerance. */
    private boolean wasMissed(int segment) {
        for (int index : missedSegments()) {
            if (index == segment) {
                return true;
            }
        }
        return false;
    }

    /** how many legs ended out of tolerance, without copying their indices out. */
    int missedCount() {
        if (lastLegMissedForTest && phaseCode() != 2) {
            return 1;
        }
        return (int) status().get(S_MISSED);
    }

    /** Legs the core drove but which ended out of tolerance, in drive order. */
    int[] missedSegments() {
        if (lastLegMissedForTest && phaseCode() != 2) {
            return new int[] {segments.size() - 1};
        }
        int n = TempoNativeFast.tempo_auto_missed_segments(ptr, null, 0);
        if (n <= 0) {
            return EMPTY_SKIPPED;
        }
        int[] out = new int[n];
        int written = TempoNativeFast.tempo_auto_missed_segments(ptr, out, n);
        return written == n ? out : java.util.Arrays.copyOf(out, Math.min(written, n));
    }

    /** the legs that failed, in drive order: gave up, stalled, owed a crossing or had no route. */
    int[] failedSegments() {
        int n = TempoNativeFast.tempo_auto_failed_segments_v1(ptr, null, 0);
        if (n <= 0) {
            return EMPTY_SKIPPED;
        }
        int[] out = new int[n];
        int written = TempoNativeFast.tempo_auto_failed_segments_v1(ptr, out, n);
        return written == n ? out : java.util.Arrays.copyOf(out, Math.min(written, n));
    }

    double segmentElapsedS(double nowS) {
        return statusAt(nowS).get(S_ELAPSED);
    }

    void notifyFailed(double nowS) {
        nativeFiredMayBePending = true;
        invalidateCaches();
        lastNowS = nowS;
        TempoNativeFast.tempo_auto_notify_failed(ptr, nowS);
        noteDrivingLegLeft();
        endControl(true);
    }

    CorePose[] plannedPosesAhead(int countPerUnit) {
        int maxTotal = Math.multiplyExact(Math.max(countPerUnit, 1), 8);
        int required = Math.multiplyExact(3, maxTotal);
        double[] out;
        if (required <= MAX_RETAINED_AHEAD_DOUBLES) {
            if (aheadScratch.length < required) {
                aheadScratch = new double[required];
            }
            out = aheadScratch;
        } else {
            out = new double[required];
        }
        int n = TempoNativeFast.tempo_auto_planned_poses_ahead(
            ptr, countPerUnit, out, maxTotal);
        CorePose[] poses = new CorePose[n];
        for (int i = 0; i < n; i++) {
            poses[i] = new CorePose(out[3 * i], out[3 * i + 1], out[3 * i + 2]);
        }
        return poses;
    }

    void applyGains(FollowerGains g) {
        TempoNative.INSTANCE.tempo_auto_apply_gains(
            ptr,
            g.translation().kP(), g.translation().kI(), g.translation().kD(),
            g.rotation().kP(), g.rotation().kI(), g.rotation().kD());
    }

    void cancel() {
        nativeFiredMayBePending = true;
        invalidateCaches();
        TempoNative.INSTANCE.tempo_auto_cancel(ptr);
        endControl(true);
    }

    /**
     * end the leg's custom controller. One whose end() throws latches the reason and cancels the
     * run, unless the last leg is over: that drive has ended, and what follows it still runs.
     */
    private void endControl(boolean interrupted) {
        try { controlSession.end(interrupted); }
        catch (RuntimeException error) {
            boolean ended = !closed && lastLegEnded(phaseCode());
            if (tickFault == null) {
                tickFault = "custom controller cleanup failed: " + error;
                faultAfterLastLeg = ended;
            }
            if (ended) {
                return;
            }
            TempoNative.INSTANCE.tempo_auto_cancel(ptr);
            invalidateCaches();
        }
    }

    /**
     * end the route's controller here, and free the core runtime on the background helper:
     * dropping its plans, caches and pack count costs a roboRIO loop more than a millisecond.
     * The handle is never used from here on.
     */
    @Override
    public void close() {
        if (!closed) {
            closed = true;
            try { endControl(true); }
            finally {
                aheadScratch = new double[0];
                com.tempo.internal.Background.submit(this::free);
            }
        }
    }

    /** free the core runtime; this object, and the callbacks it holds, outlive it. */
    private Void free() {
        TempoNative.INSTANCE.tempo_auto_free(ptr);
        if (logFrame != null) logFrame.close();
        if (logEvents != null) logEvents.close();
        if (logText != null) logText.close();
        return null;
    }
}
