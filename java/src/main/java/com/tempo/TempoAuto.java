package com.tempo;

import com.tempo.internal.CoreSpeeds;

import com.tempo.internal.CorePose;
import com.tempo.internal.Decimals;

import com.tempo.internal.Point2d;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import com.tempo.internal.commands.Lifecycle;
import java.util.ArrayList;
import java.util.List;
import java.util.Objects;
import java.util.function.Supplier;
import com.tempo.internal.HeadingSpec;

/**
 * mutable per-occurrence runtime lowered internally from a frozen {@link Composer} definition.
 *
 * <p>the Rust core ({@code tempo_auto_*}) owns sequencing. This class builds the core
 * runtime from the config and the authored route, holds its native handle, and resolves
 * Java commands, predicates, suppliers, and mirrored route views. After closure, a snapshot
 * supplies the final phase state.
 *
 * <h2>Phase model</h2>
 * each segment progresses through phases:
 * <pre>
 *   PRE_BLOCKING  -> wrapper starts runBefore commands and waits;
 *                    auto.tick returns zero speeds; wrapper calls
 *                    {@link #notifyBlockingDone(double)} when all done
 *   DRIVING       -> auto.tick drives the segment's planned trajectory
 *   POST_BLOCKING -> wrapper starts runAfter commands and waits;
 *                    auto.tick returns zero speeds; wrapper calls
 *                    {@link #notifyBlockingDone(double)} when all done
 *   WAITING       -> junction wait between segments; tick returns zero until
 *                    duration elapses, then advances to the next segment's
 *                    PRE_BLOCKING
 *   HANDED_OFF    -> the segment's arriveWith command drives; auto.tick returns
 *                    zero and the wrapper sends nothing to the drivetrain;
 *                    wrapper calls {@link #notifyHandoffDone(double)} when the
 *                    command ends, which counts as arriving
 * </pre>
 *
 * <p>the wrapper polls {@link #drainPendingScheduleCommands()} each tick to pick up
 * runDuring commands at segment start and timed triggers (run) when
 * thresholds cross.
 */
public final class TempoAuto implements AutoCloseable {

    // null for a route with no start pose until startFrom names the robot's.
    private CorePose startPose;
    // the bias on the start pose, or null for none; serialized as the route's startBias.
    private Bias startBias;
    private final Alliance originAlliance;
    // Null when originAlliance is NEUTRAL (no mirroring).
    private final Supplier<Alliance> runtimeAllianceSupplier;
    private final boolean resetOdometry;
    private List<Composer.SegmentSpec> segments;
    private final long avoidZoneMask;
    private final List<AvoidZone> customAvoidZones;
    // a reactive aim decides the heading the legs after it start (and hold) from, and a
    // Rotation Lock drops the headings inside it: on such a route the core has the
    // heading an arrival checks.
    private final boolean headingsFromCore;

    // runtime state: resolved on first use.
    private Alliance runtimeAlliance;     // null until resolved
    private boolean flipped;              // true when running on opposite alliance
    // Per-segment cache for the mirrored rotation profile (see currentHeadingSpec):
    // keyed by source-spec identity, so a segment change swaps it naturally.
    private HeadingSpec flippedHeadingSpec;
    private HeadingSpec flippedHeadingSpecSource;
    private Point2d flipCenter;           // field center; non-null when flipped
    private int flipSymmetry;             // pack symmetry code while flipped (C5)

    // Snapshots for queries after the core handle closes. Queries read the core
    // while the handle is open; these fields do not advance during a run.
    private Phase phase = Phase.NOT_STARTED;
    private int currentSegmentIndex = -1;

    // how many planning units the core pre-generates ahead while driving (0 = off).
    // set once, at construction: the serialized route the core reads carries this
    // number, so it cannot be changed afterwards without the two disagreeing.
    private final int preplanAhead;

    // Auto-start wall clock (relative to nowS=0), the base for progress().
    private double autoStartTimeS = Double.NaN;
    // the auto clock's anchor in the tick time base, applied at the first tick; NaN
    // until anchorAutoClock, in which case the clock starts at the first tick.
    private double autoClockAnchorS = Double.NaN;
    // what the pose getter reported just before the robot code reset odometry to the runtime
    // start as this run began, while the core waits for the getter to show the reset; null
    // otherwise.
    private CorePose poseBeforeReset;

    // Legs the core dropped because no route to their target existed, in drive
    // order; copied off the handle before it closes. See skippedSegmentIndices().
    private final List<Integer> skippedSegments = new ArrayList<>();

    // Legs that DROVE but whose trajectory clock expired with the robot still outside
    // the leg's arrival tolerance, in drive order. See missedSegmentIndices().
    private final List<Integer> missedSegments = new ArrayList<>();
    // the legs that failed, kept past close as missedSegments is.
    private final List<Integer> failedSegments = new ArrayList<>();

    // the authored route every runtime of this route's definition shares, by drivetrain kind;
    // null where this runtime's route is its own (a live start, targets read at the start, or
    // a route no definition hands out).
    private java.util.function.Function<Boolean, com.tempo.internal.AuthoredRoute> sharedRoute;
    // the config the shared route's legs were resolved under and the core's reading of it.
    private com.tempo.config.TempoConfig routeConfigSource;
    private com.tempo.internal.ConfigHandle routeConfig;
    // per leg, the Speed its limits came from, or null for explicit limits.
    private List<Speed> speedLevels;
    // what the core runtime was built from; null until it is built.
    private com.tempo.internal.RouteKey builtKey;
    private NativeAutoRuntime nativeRt;
    // what a test changes in the serialized route, or null (editRouteText()).
    private java.util.function.UnaryOperator<String> routeTextEdit;
    // the runtime makes each plan in the tick that needs it (replayPlanning()).
    private boolean replayPlanning;
    // a robot runtime with this plan wait, whatever the environment says (robotPlanning()).
    private double robotPlanWaitS = Double.NaN;
    // the route is the boot warm-up's throwaway, ticked from a pose that never moves
    // (warmupRoute()): the core prints nothing about how its legs drive.
    private boolean warmupRoute;
    // makes this runtime the one its route's RouteHandle reads; null for a runtime no route
    // hands out.
    private java.util.function.Consumer<TempoAuto> livePublisher;
    // Dedupe key for the synthesized blocking-command drain: phase * 1e6 + segment.
    private long nativeBlockingDrainedKey = -1;
    // set when close() releases a core runtime. From then on the reads that would
    // otherwise build one (tick, the runtime-frame start) answer from the snapshot
    // instead, so a handle released at the end of a run stays released.
    private boolean closed;
    /** how many plans of the first leg the warm-up asked for from the robot's pose. */
    private int livePlansAsked;
    /** how many poses the warm-up has passed to the core. */
    private int livePosesReported;
    // the pose the core last called settled, what that call returned, and the warm-ups that
    // have passed no pose on since
    private boolean poseSettled;
    private double settledXM;
    private double settledYM;
    private double settledHeadingRad;
    private boolean settledCached;
    private int settledLoops;
    private CorePose runtimeStartPoseAtClose;
    // set on the runtime of a Setlist connector; see skippedLegMessage.
    private boolean connector;
    // the drive a Setlist route flows into at its end: the core's flow request, read as the
    // core runtime is built; null for a route that ends at rest.
    private java.util.function.Supplier<com.tempo.internal.ComposerAccess.FlowRequest> flowRequest;

    private final TreeSlots.Layout treeLayout;

    /** Package-private: constructed fresh for each Composer occurrence. */
    TempoAuto(CorePose startPose, Alliance originAlliance,
              Supplier<Alliance> runtimeAllianceSupplier,
              boolean resetOdometry, List<Composer.SegmentSpec> segments,
              long avoidZoneMask, List<AvoidZone> customAvoidZones) {
        this(startPose, originAlliance, runtimeAllianceSupplier, resetOdometry,
            segments, avoidZoneMask, customAvoidZones, configuredPreplanAhead(),
            new TreeSlots.Layout(segments));
    }

    /** the config-level pre-generation depth, for autos that were not composed here. */
    private static int configuredPreplanAhead() {
        return Tempo.isReady() ? Tempo.config().preplanAhead() : 0;
    }

    /**
     * occurrence constructor. The core builds the runtime from the config and the authored
     * route ({@link #routeFrom}, {@link #connectorRoute}).
     */
    TempoAuto(CorePose startPose, Alliance originAlliance,
              Supplier<Alliance> runtimeAllianceSupplier,
              boolean resetOdometry, List<Composer.SegmentSpec> segments,
              long avoidZoneMask, List<AvoidZone> customAvoidZones,
              int preplanAhead, TreeSlots.Layout treeLayout) {
        this.preplanAhead = Math.max(0, preplanAhead);
        this.startPose = startPose;
        this.originAlliance = originAlliance;
        this.runtimeAllianceSupplier = runtimeAllianceSupplier;
        this.resetOdometry = resetOdometry;
        this.segments = segments;
        this.treeLayout = treeLayout;
        this.avoidZoneMask = avoidZoneMask;
        this.customAvoidZones = customAvoidZones;
        this.builtConfig = Tempo.isReady() ? Tempo.config() : null;
        this.headingsFromCore = segments.stream().anyMatch(
            spec -> !spec.aims().isEmpty() && spec.rotation().keyframes.isEmpty()
                || !spec.rotation().rotationLocks.isEmpty());
    }

    /**
     * have the core runtime make each plan in the tick that needs it, so a run repeats tick
     * for tick however fast it is ticked: the core's replay planning mode
     * ({@code config.planningMode}). A simulation that steps time faster than a robot loop
     * uses it; a robot never does, since the wait stalls its loop for the plan's length.
     * Only before the core runtime is built.
     */
    void replayPlanning() {
        if (nativeRt != null) {
            throw new IllegalStateException(
                "replayPlanning(): the core runtime is already built with its planning mode");
        }
        replayPlanning = true;
    }

    /**
     * have the core runtime plan in robot mode, holding a leg for a plan a worker has not made
     * within {@code planWaitS} (at most 1.5 ms), whatever {@code TEMPO_PLANNING_MODE} says: how
     * a test drives the robot mode through a suite that replays. Only before the core runtime
     * is built.
     */
    void robotPlanning(double planWaitS) {
        if (nativeRt != null) {
            throw new IllegalStateException(
                "robotPlanning(): the core runtime is already built with its planning mode");
        }
        robotPlanWaitS = planWaitS;
    }

    /**
     * build the core runtime from the serialized route as {@code edit} returns it: how a test
     * sets a route key no config states. Only before the core runtime is built.
     */
    void editRouteText(java.util.function.UnaryOperator<String> edit) {
        if (nativeRt != null) {
            throw new IllegalStateException(
                "editRouteText(): the core runtime is already built from its route");
        }
        routeTextEdit = edit;
    }

    /**
     * build the core runtime from the authored route {@code shared} gives for the drivetrain
     * kind, which every runtime of this route's definition shares, under {@code config}, the
     * core's reading of the config the legs were resolved under; {@code levels} holds each
     * leg's {@link Speed}, or null for explicit limits. Only before the core runtime is built.
     */
    void routeFrom(java.util.function.Function<Boolean, com.tempo.internal.AuthoredRoute> shared,
            com.tempo.internal.ConfigHandle config, List<Speed> levels) {
        sharedRoute = shared;
        routeConfigSource = builtConfig;
        routeConfig = config;
        speedLevels = levels;
    }

    /**
     * build the core runtime from {@code route}, a Setlist connector's drive, under
     * {@code handle}, the core's reading of {@code config}, the config it was made under. Only
     * before the core runtime is built.
     */
    void connectorRoute(com.tempo.internal.AuthoredRoute route,
            com.tempo.config.TempoConfig config, com.tempo.internal.ConfigHandle handle,
            Supplier<String> refusedRoute) {
        sharedRoute = differential -> route;
        routeConfigSource = config;
        routeConfig = handle;
        speedLevels = null;
        this.refusedRoute = refusedRoute;
    }

    // a connector's drive as a serialized route, which its runtime is built from where the core
    // refuses the config's route settings; null for every other route.
    private Supplier<String> refusedRoute;

    // the robot clock's reading at this runtime's t=0. A route command ticks its runtime with
    // the time since the run started; a runtime ticked directly keeps 0, its own time base.
    // Volatile because a dashboard may read the handle from another thread.
    private volatile double clockStartS;

    /** the tick time base of {@code robotClockS}, a reading of the robot clock. */
    double tickTime(double robotClockS) {
        return robotClockS - clockStartS;
    }

    /** where {@code coordination().publishLive()} hands this runtime: its route's handle. */
    void publishLiveTo(java.util.function.Consumer<TempoAuto> publisher) {
        livePublisher = publisher;
    }

    /**
     * mark this route as a boot warm-up's throwaway ({@code config.warmup}): nothing drives
     * it, so the core prints none of the lines on how its legs drove, and it runs on the blue
     * alliance without asking the robot's alliance source, which may read state only the robot
     * loop writes. Only before the core runtime is built.
     */
    void warmupRoute() {
        if (nativeRt != null) {
            throw new IllegalStateException(
                "warmupRoute(): the core runtime is already built");
        }
        warmupRoute = true;
    }

    /**
     * resolve the runtime alliance as {@code alliance}, an answer of the alliance source read on
     * the robot loop, instead of asking the source here: a runtime is built on a helper thread,
     * and a team's source may read state only the loop writes. A route with no source keeps
     * its authored frame. Only before the core runtime is built.
     */
    void presetRuntimeAlliance(Alliance alliance) {
        if (nativeRt != null) {
            throw new IllegalStateException(
                "presetRuntimeAlliance(): the core runtime is already built");
        }
        if (runtimeAllianceSupplier == null || warmupRoute) {
            return;
        }
        applyRuntimeAlliance(alliance);
    }

    /** {@code routeJson} naming {@code planning}, and the warm-up a throwaway route is. */
    private String planned(String routeJson, Planning planning) {
        if (planning.stamp() == null && !warmupRoute) {
            return routeJson;
        }
        return RouteSerializer.planning(routeJson, planning.stamp(), planning.waitS(),
            warmupRoute);
    }

    /**
     * the serialized route the core runtime was built from, naming the planning mode it was
     * built with; null until it is built. A test seam.
     */
    private String plannedRouteJson() {
        if (builtPlanning == null) {
            return null;
        }
        return planned(builtKey.text(builtPack.nativeHandle()), builtPlanning);
    }

    /** a runtime's planning mode ({@code config.planningMode}, null for none) and wait. */
    private record Planning(String stamp, double waitS) {
        /** the mode as {@code tempo_auto_new_v2} takes it. */
        byte code() {
            return stamp == null ? (byte) 0 : stamp.equals("replay") ? (byte) 1 : (byte) 2;
        }
    }

    // the planning mode and wait the core runtime was built with; null until it is built.
    private Planning builtPlanning;

    /**
     * the planning mode a runtime is built with: replay where a simulation asked for it, robot
     * where a test did, and otherwise what the config it was built under decides
     * ({@link PlanningModes#decide}), where none leaves the core to read
     * {@code TEMPO_PLANNING_MODE}.
     */
    private Planning planning() {
        if (replayPlanning) {
            PlanningModes.replayActive();
            return new Planning("replay", Double.NaN);
        }
        if (!Double.isNaN(robotPlanWaitS)) {
            return new Planning("robot", robotPlanWaitS);
        }
        com.tempo.internal.PlanningSettings.Decision decision = PlanningModes.decide(
            builtConfig != null ? builtConfig : Tempo.isReady() ? Tempo.config() : null);
        PlanningModes.say(decision);
        return new Planning(decision.stamp(), Double.NaN);
    }

    /**
     * build the core sequencer on first use, when the runtime alliance is available.
     * the core runtime requires the pack and config, so routes constructed before
     * {@code Tempo.configure(...)} defer reading them until this point.
     */
    private void ensureNativeRuntime() {
        if (nativeRt != null) {
            return;
        }
        if (startPose == null) {
            throw new IllegalStateException(
                "[Tempo] a route with no start pose starts where the robot is; its command reads"
                    + " the robot's pose as it starts (TempoAuto.startFrom)");
        }
        if (!Tempo.isReady()) {
            // Other invalid inputs throw at freeze.
            throw new IllegalStateException(
                "[Tempo] a route cannot be driven before the robot states its config and game"
                    + " pack; call Tempo.configure(...) first");
        }
        buildFromHandles();
        if (flowRequest != null) {
            com.tempo.internal.ComposerAccess.FlowRequest request = flowRequest.get();
            if (request != null) {
                nativeRt.flowInto(request);
            }
        }
        if (liveGains != null) {
            // applyGains called before the first tick: carry it across.
            nativeRt.applyGains(liveGains);
        }
        if (logMask != 0) {
            nativeRt.setLogMask(logMask);
        }
    }

    /**
     * the runtime from the core's reading of the config and of the authored route: the shared
     * one of this route's definition, else this runtime's own. The core resolves each leg's
     * Speed, the angular caps, the configured track width and the terrain caps itself. Under a
     * config whose route settings the core refuses, a connector's runtime is built from its
     * drive as a serialized route, which gives the refusal that route reads with.
     */
    private void buildFromHandles() {
        boolean shared = sharedRoute != null && routeConfig != null;
        com.tempo.config.TempoConfig cfg = shared ? routeConfigSource : Tempo.config();
        com.tempo.internal.ConfigHandle config =
            shared ? routeConfig : com.tempo.internal.ConfigHandle.of(cfg);
        RouteSerializer.requireCrossingsInPack(segments);
        com.tempo.internal.AuthoredRoute route = shared
            ? sharedRoute.apply(cfg.isDifferential()) : null;
        if (route == null) {
            route = com.tempo.internal.AuthoredRoute.read(RouteSerializer.authored(startPose,
                startBias, originAlliance, segments, null, avoidZoneMask, customAvoidZones,
                preplanAhead, cfg.isDifferential(), startedFromLive));
        }
        if (runtimeAlliance == null) {
            resolveFlipState();
        }
        builtPack = Tempo.pack();
        Planning planning = planning();
        Alliance alliance = runtimeAlliance == null ? originAlliance : runtimeAlliance;
        long createStart = System.nanoTime();
        if (warmupRoute || routeTextEdit != null) {
            // a warm-up's throwaway names config.warmup, which only a serialized route carries
            String json = RouteSerializer.planning(route.text(config, builtPack.nativeHandle()),
                planning.stamp(), planning.waitS(), warmupRoute);
            if (routeTextEdit != null) {
                json = routeTextEdit.apply(json);
            }
            nativeRt = NativeAutoRuntime.create(json, alliance, segments, treeLayout);
            sayIfSlow(createStart);
            if (nativeRt == null) {
                throw com.tempo.internal.AuthoredRoute.coreRejected(
                    com.tempo.internal.TempoNative.INSTANCE.tempo_last_error());
            }
        } else if (config.coreRefusal() != null && refusedRoute != null) {
            nativeRt = NativeAutoRuntime.create(planned(refusedRoute.get(), planning), alliance,
                segments, treeLayout);
            sayIfSlow(createStart);
            if (nativeRt == null) {
                // read on this thread, before anything else can overwrite it
                throw com.tempo.internal.AuthoredRoute.coreRejected(
                    com.tempo.internal.TempoNative.INSTANCE.tempo_last_error());
            }
        } else {
            if (config.coreRefusal() != null) {
                throw com.tempo.internal.AuthoredRoute.coreRejected(config.coreRefusal());
            }
            nativeRt = NativeAutoRuntime.create(config, route, alliance, planning.code(),
                planning.waitS(), connector, segments, treeLayout);
            sayIfSlow(createStart);
        }
        builtKey = com.tempo.internal.RouteKey.of(route, config);
        builtPlanning = planning;
    }

    private static void sayIfSlow(long createStart) {
        long createMs = (System.nanoTime() - createStart) / 1_000_000;
        if (createMs > 250) {
            if (!com.tempo.internal.TempoConsole.quiet()) System.err.println(
                "[Tempo] SLOW NATIVE tempo_auto_new (runtime build + first plan): "
                    + createMs + " ms");
        }
    }

    // the logging items the route command asked the core for; carried into a runtime built
    // later.
    private int logMask;

    /** ask the core for exactly the logging items in {@code mask}, a bit each. */
    void setLogMask(int mask) {
        logMask = mask;
        if (nativeRt != null && !closed) {
            nativeRt.setLogMask(mask);
        }
    }

    /**
     * the core's logging frame at {@code nowS} into {@code frame} and its queued events into
     * {@code events} and {@code text}; the events written, or 0 with no runtime.
     */
    int readLog(double nowS, double[] frame, double[] events, byte[] text) {
        return nativeRt == null || closed ? 0 : nativeRt.readLog(nowS, frame, events, text);
    }

    /**
     * the zones the current leg plans around, as {@code tempo_auto_log_zones_v1} writes them;
     * -1 with no runtime.
     */
    int logZones(double[] points, byte[] names, int[] sizes) {
        return nativeRt == null || closed ? -1 : nativeRt.logZones(points, names, sizes);
    }

    /**
     * prepare the first trajectory while disabled, without starting clocks or
     * evaluating guards, aim suppliers, triggers, or control hooks. The first enabled
     * driving handoff adopts the cached plan and starts its clock.
     *
     * <p>only meaningful for a routine that will drive from its authored
     * start (the wrapper checks its reset policy before calling); a no-op if
     * the auto has already ticked.
     */
    public void warm() {
        warmStep();
    }

    /**
     * {@link #warm()}, saying whether the first plan is cached: false while a worker still
     * negotiates the route's junctions, when there is no first route, or when the auto
     * already runs.
     */
    boolean warmStep() {
        if (closed || phase == Phase.CANCELLED || !Double.isNaN(autoStartTimeS)) {
            return false; // already running: never rewind a live auto
        }
        ensureNativeRuntime();
        boolean cached = nativeRt.warm();
        if (nativeRt.stoppingFault() != null) {
            latchTickFault(nativeRt.stoppingFault());
        }
        return cached;
    }

    /**
     * {@link #warmStep()} for a disabled robot that reports the pose given, in the frame the
     * tick takes, at {@code nowS}: the core also plans the first leg from where the robot
     * rests, for a route that keeps the robot's own pose as it starts. A pose the core has
     * called settled is passed on again once it moves, and once in
     * {@code SETTLED_EVERY_LOOPS} calls meanwhile ({@link AutoCoordination#warmFromStep}).
     */
    boolean warmFromStep(double xM, double yM, double headingRad, double nowS) {
        if (closed || phase == Phase.CANCELLED || !Double.isNaN(autoStartTimeS)) {
            return false;
        }
        // a pose that is not finite compares false, so it is always passed on
        if (poseSettled
                && settledLoops < com.tempo.internal.AutoCoordination.SETTLED_EVERY_LOOPS
                && Math.abs(xM - settledXM) <= com.tempo.internal.AutoCoordination.SETTLED_WITHIN_M
                && Math.abs(yM - settledYM) <= com.tempo.internal.AutoCoordination.SETTLED_WITHIN_M
                && Math.abs(headingRad - settledHeadingRad)
                    <= com.tempo.internal.AutoCoordination.SETTLED_WITHIN_RAD) {
            return settledCached;
        }
        ensureNativeRuntime();
        int code = nativeRt.warmFrom(xM, yM, headingRad, nowS);
        if (nativeRt.stoppingFault() != null) {
            latchTickFault(nativeRt.stoppingFault());
        }
        livePosesReported++;
        if ((code & 2) != 0) {
            livePlansAsked++;
        }
        poseSettled = (code & 4) != 0;
        settledXM = xM;
        settledYM = yM;
        settledHeadingRad = headingRad;
        settledCached = (code & 1) != 0;
        settledLoops = 0;
        return settledCached;
    }

    /**
     * ask for the look-ahead plans of the later legs whose start the route fixes, with no plan
     * of the first leg, for a route that will not start at its authored start: false while a
     * worker still negotiates the route's junctions, or once the auto runs.
     */
    boolean warmLaterStep() {
        if (closed || phase == Phase.CANCELLED || !Double.isNaN(autoStartTimeS)) {
            return false;
        }
        ensureNativeRuntime();
        boolean asked = nativeRt.warmLaterLegs();
        if (nativeRt.stoppingFault() != null) {
            latchTickFault(nativeRt.stoppingFault());
        }
        return asked;
    }

    /**
     * the plans the warm-up asked for that have landed, into {@code out[0]}, and the count asked
     * for, into {@code out[1]}; false with no runtime built, or a closed one.
     */
    boolean warmProgress(int[] out) {
        return !closed && nativeRt != null && nativeRt.warmProgress(out);
    }

    // the first leg of each group noRouteLines has given.
    private final List<Integer> noRouteGiven = new ArrayList<>();

    /**
     * the console lines for the planning groups whose warm-up plan found no route
     * ({@code tempo_auto_warm_no_route_v1}), in the words of
     * {@code tests/fixtures/api/noRouteWarning.json}, with {@code autoName} as the auto. Each
     * group is given once for this runtime. Empty with no runtime built, for a connecting
     * drive, or once the auto runs.
     */
    List<String> noRouteLines(String autoName) {
        if (closed || nativeRt == null || connector || !Double.isNaN(autoStartTimeS)) {
            return List.of();
        }
        // a planning group holds at least one leg, so the legs bound the groups
        int[] groups = new int[2 * segments.size()];
        int found = nativeRt.warmNoRoute(groups);
        List<String> lines = new ArrayList<>();
        for (int i = 0; i < found; i++) {
            int first = groups[2 * i];
            int last = groups[2 * i + 1];
            if (first < 0 || first > last || last >= segments.size()
                    || noRouteGiven.contains(first)) {
                continue;
            }
            noRouteGiven.add(first);
            String route = startsAtLivePose()
                ? "the route from the robot's pose"
                : "the route from (" + Decimals.twoPlaces(startPose.xM()) + ", "
                    + Decimals.twoPlaces(startPose.yM()) + ")";
            Point2d a = segments.get(first).target();
            Point2d b = segments.get(last).target();
            String at = "(" + Decimals.twoPlaces(a.xM()) + ", " + Decimals.twoPlaces(a.yM()) + ")";
            String where = first == last
                ? "to waypoint " + (first + 1) + " " + at
                : "through waypoints " + (first + 1) + " to " + (last + 1) + " (" + at + " to ("
                    + Decimals.twoPlaces(b.xM()) + ", " + Decimals.twoPlaces(b.yM()) + "))";
            lines.add("[Tempo] auto '" + autoName + "': no path was found " + where + " of "
                + route + "; when the auto runs, the robot skips every leg it finds no path for,"
                + " with its commands. Check "
                + (first == last ? "that waypoint" : "those waypoints")
                + " against the field's obstacles and the route's avoid regions.");
        }
        return lines;
    }

    /**
     * what the first leg drove, as {@code tempo_auto_first_plan_source_v1} codes it: 0 until it
     * is decided, with no runtime built, or once closed.
     */
    int firstPlanSource() {
        return !closed && nativeRt != null ? nativeRt.firstPlanSource() : 0;
    }

    /**
     * True while the alliance this auto resolved at {@link #warm()} time still
     * matches the live alliance source; a warmed runtime for the wrong color
     * must be discarded, not driven.
     */
    public boolean warmConsistent() {
        if (runtimeAllianceSupplier == null || runtimeAlliance == null || warmupRoute) {
            return true;
        }
        Alliance current = runtimeAllianceSupplier.get();
        return runtimeAlliance == (current == null ? Alliance.NEUTRAL : current);
    }

    /** whether the wrapper command should reset odometry to startPose at auto-init. */
    boolean resetOdometry() {
        return resetOdometry;
    }

    /** whether this route starts wherever the robot is, from a pose {@link #startFrom} names. */
    boolean startsAtLivePose() {
        return startPose == null || startedFromLive;
    }

    /** whether this route still waits for {@link #startFrom} to name its start. */
    boolean awaitsLiveStart() {
        return startPose == null;
    }

    /** whether a leg's target is still to be read from its supplier ({@link #readTargets}). */
    boolean readsTargetsAtStart() {
        for (Composer.SegmentSpec spec : segments) {
            if (spec.targetSupplier() != null) return true;
        }
        return false;
    }

    /**
     * read each leg's target supplier once, on the robot loop as the run starts, and drive to what
     * it answers as to a fixed target. The value is in the field frame, so on a route that runs
     * flipped it goes into the authored frame mirrored, and the core mirrors it back: the robot
     * drives to the value as given. A pose names the leg's arrival heading; a point names none.
     * Only before the core runtime is built. Returns null, or the failure of the first supplier
     * that answered no target or threw, which leaves the targets unread.
     */
    TargetFailure readTargets() {
        if (nativeRt != null) {
            throw new IllegalStateException(
                "readTargets(): the core runtime is already built with its targets");
        }
        if (runtimeAlliance == null) {
            resolveFlipState();
        }
        double[] value = new double[3];
        List<Composer.SegmentSpec> out = new ArrayList<>(segments.size());
        for (Composer.SegmentSpec spec : segments) {
            if (spec.targetSupplier() == null) {
                out.add(spec);
                continue;
            }
            String failure = spec.targetSupplier().read(value, out.size() + 1);
            if (failure != null) {
                return new TargetFailure(out.size(), failure, spec.failCaseFallback());
            }
            Point2d field = new Point2d(value[0], value[1]);
            Point2d target = flipped ? Mirroring.flip(field, flipCenter, flipSymmetry) : field;
            HeadingSpec rotation = spec.rotation();
            if (!Double.isNaN(value[2])) {
                double heading = flipped ? Mirroring.flipHeading(value[2], flipSymmetry) : value[2];
                List<HeadingSpec.Keyframe> keyframes = new ArrayList<>(rotation.keyframes);
                keyframes.add(new HeadingSpec.Keyframe(1.0, heading, null));
                rotation = new HeadingSpec(rotation.startHeadingRad, rotation.faceTravel,
                    keyframes, rotation.rotationLocks, false);
            }
            out.add(spec.withSuppliedTarget(target, rotation));
        }
        segments = List.copyOf(out);
        // the legs now go where this run read them to, so the route is this runtime's own
        sharedRoute = null;
        return null;
    }

    /**
     * a supplied target that could not be read: the leg (counting from 0), the console line, and
     * the leg's {@code runOnFailure} recovery, or null.
     */
    public record TargetFailure(int leg, String line, com.tempo.internal.commands.Lifecycle lifecycle) implements com.tempo.wpi.CommandResults.Recovery {
        public TargetFailure(int leg, String line, Object recovery) {
            this(leg, line, recovery == null ? null : com.tempo.internal.commands.Lifecycle.from(recovery));
        }

    }

    // the start was the robot's live pose, which startFrom named.
    private boolean startedFromLive;

    /**
     * start a route with no start pose from {@code live}, the robot's pose in the field frame it
     * drives in. The pose goes into the route's authored frame, mirrored when the route runs
     * flipped, as a connecting drive's start does, so the first plan begins at the robot; every
     * leg holding the heading the route starts with holds the robot's. Only before the core
     * runtime is built.
     */
    void startFrom(CorePose live) {
        Objects.requireNonNull(live, "live");
        if (nativeRt != null) {
            throw new IllegalStateException(
                "startFrom(): the core runtime is already built with its start");
        }
        if (runtimeAlliance == null) {
            resolveFlipState();
        }
        CorePose authored = flipped ? Mirroring.flip(live, flipCenter, flipSymmetry) : live;
        startPose = authored;
        startedFromLive = true;
        segments = startingAt(segments, authored.headingRad());
        // the route now starts where this run does, so it is this runtime's own
        sharedRoute = null;
    }

    /**
     * {@code legs} with each leg chained from a route's start holding {@code headingRad}: the
     * leading legs a route with no start pose leaves NaN until a run names the robot's heading.
     */
    static List<Composer.SegmentSpec> startingAt(List<Composer.SegmentSpec> legs, double headingRad) {
        List<Composer.SegmentSpec> out = new ArrayList<>(legs.size());
        for (Composer.SegmentSpec leg : legs) {
            HeadingSpec rotation = leg.rotation();
            out.add(Double.isNaN(rotation.startHeadingRad)
                ? leg.withRotation(new HeadingSpec(headingRad, rotation.faceTravel,
                    rotation.keyframes, rotation.rotationLocks, rotation.freeHeading))
                : leg);
        }
        return List.copyOf(out);
    }

    /** set the bias on the start pose, null for none. Only before the core runtime is built. */
    void startBias(Bias bias) {
        startBias = bias;
    }

    /**
     * the serialized route this auto's core runtime is built from, without its planning mode,
     * or null where that is not fixed yet ({@link #builtRoute}).
     */
    String routeJson() {
        com.tempo.internal.RouteKey key = builtRoute();
        return key == null || !Tempo.isReady() ? null : key.text(Tempo.pack().nativeHandle());
    }

    /**
     * what the core runtime is built from: what it was built from once built, else what it will
     * be built from where that is fixed already (the shared authored route under the config its
     * legs were resolved under, a connector's drive under the config it was made under), else
     * null.
     */
    private com.tempo.internal.RouteKey builtRoute() {
        if (builtKey != null) {
            return builtKey;
        }
        if (sharedRoute == null || routeConfig == null) {
            return null;
        }
        com.tempo.internal.AuthoredRoute route =
            sharedRoute.apply(routeConfigSource.isDifferential());
        return route == null ? null : com.tempo.internal.RouteKey.of(route, routeConfig);
    }

    /** how many planning units this auto pre-generates ahead while driving (0 = off). */
    int preplanAhead() {
        return preplanAhead;
    }

    /** return a copy of this auto with every segment using {@code extension}. */
    public TempoAuto withExtension(RobotExtension extension) {
        Objects.requireNonNull(extension, "extension");
        List<Composer.SegmentSpec> copy = new ArrayList<>(segments.size());
        for (Composer.SegmentSpec s : segments) {
            copy.add(s.withExtension(extension));
        }
        TempoAuto extended = new TempoAuto(
            startPose,
            originAlliance,
            runtimeAllianceSupplier,
            resetOdometry,
            copy,
            avoidZoneMask,
            customAvoidZones,
            preplanAhead,
            treeLayout
        );
        extended.startBias = startBias;
        return extended;
    }

    // Public lifecycle API

    /**
     * compute the chassis command for this tick. Returns zero during
     * {@link Phase#PRE_BLOCKING}, {@link Phase#POST_BLOCKING},
     * {@link Phase#WAITING}, {@link Phase#DONE}, or {@link Phase#CANCELLED}.
     *
     * <p>the wrapper drives state forward by calling
     * {@link #notifyBlockingDone(double)} when the runBefore/runAfter
     * commands it started have finished.
     *
     * <p>a pose with a non-finite coordinate is a loop without a pose: the command
     * is zero, the legs hold, and the auto clock, matchTime moments and give-up
     * times run.
     */
    public ChassisSpeeds tick(Pose2d currentPose, double nowS) {
        return tick(CorePose.of(Objects.requireNonNull(currentPose, "currentPose")), nowS).toWpi();
    }

    /** {@link #tick(Pose2d, double)} on the internal pose, returning the internal speeds. */
    CoreSpeeds tick(CorePose currentPose, double nowS) {
        if (!Double.isFinite(nowS)) {
            measuredMotion = null;
            if (nativeRt != null) {
                nativeRt.rejectInput(currentPose, nowS);
            }
            return CoreSpeeds.ZERO;
        }
        // a tick without a pose goes to the core like any other: the auto clock starts on
        // the first tick either way, matchTime moments and a leg's clock triggers and
        // give-up time run on it, and the core holds every leg at rest until a tick
        // brings a pose.
        boolean firstTick = Double.isNaN(autoStartTimeS);
        if (firstTick) {
            autoStartTimeS = Double.isNaN(autoClockAnchorS) ? nowS : autoClockAnchorS;
        }
        if (phase == Phase.CANCELLED || closed) {
            return CoreSpeeds.ZERO;
        }
        ensureNativeRuntime();
        if (firstTick && poseBeforeReset != null) {
            nativeRt.awaitStartReset(poseBeforeReset);
        }
        if (firstTick && !Double.isNaN(autoClockAnchorS)) {
            nativeRt.anchorAutoClock(autoClockAnchorS);
        }
        if (measuredMotion != null) {
            nativeRt.setMeasuredMotion(measuredMotion[0], measuredMotion[1], measuredMotion[2]);
            measuredMotion = null;
        }
        CoreSpeeds cmd = nativeRt.tick(currentPose, nowS);
        String reason = nativeRt.stoppingFault();
        if (reason != null) {
            latchTickFault(reason);
            return CoreSpeeds.ZERO;
        }
        adoptCleanupFault();
        return cmd;
    }

    // Why the core refused a tick, latched for the run. See tickFault().
    private String tickFault;
    // the fault is a controller's end() that threw once the last leg had ended, which leaves
    // the run going.
    private boolean faultAfterLastLeg;
    // the latched fault's console line has printed.
    private boolean faultSaid;
    private static final String ENDING_ROUTE = "; commanding zero and ending this route";

    /**
     * a tick the core could not run (-1) ends this route. The command for that tick
     * was zero already; what remains is to make sure no later tick asks the core
     * again. A -1 means the handle itself is unusable: a handle whose tick panicked
     * keeps its torn state and refuses every later tick. So the auto cancels:
     * {@link #phase()} reads CANCELLED, {@link #isComplete} true, and the wrapper
     * command ends on that.
     *
     * <p>a tick without a usable pose or clock is not that. A tick without a pose is a
     * loop of the auto: it commands zero and the core holds every leg, with the route
     * unstarted before its first pose, and the next tick with a pose drives. A tick on a
     * non-finite clock commands zero and changes nothing. One bad odometry frame at
     * enable costs one loop period, never the auto.
     */
    private void latchTickFault(String reason) {
        // a controller's end() that threw after the last leg ended keeps its own line
        if (faultAfterLastLeg) {
            sayFault();
        }
        faultAfterLastLeg = false;
        faultSaid = true;
        tickFault = reason;
        // cancel is a state write on the core side, valid on a poisoned handle, and
        // keeps the core's phase in step with the one held here.
        nativeRt.cancel();
        phase = Phase.CANCELLED;
        System.err.println("[Tempo] auto tick failed: " + reason + ENDING_ROUTE);
    }

    /** print the latched fault's console line, once a run. */
    private void sayFault() {
        if (tickFault == null || faultSaid) {
            return;
        }
        faultSaid = true;
        com.tempo.internal.TempoConsole.fatal(faultAfterLastLeg
            ? "[Tempo] " + tickFault + "; the route's last leg had already ended"
            : "[Tempo] auto tick failed: " + tickFault + ENDING_ROUTE);
    }

    /** whether a fault stopped this run short of the end of its last leg. */
    private boolean stoppedShortByFault() {
        return tickFault != null && !faultAfterLastLeg;
    }

    /** report the last leg as missed, with no failure, once it has left DRIVING. Test seam. */
    void reportLastLegMissedForTest() {
        if (nativeRt != null) {
            nativeRt.reportLastLegMissedForTest();
        }
    }

    /** have the core take the driving leg as arrived with no wrapper call. Test seam. */
    void arriveInCoreForTest(double nowS) {
        ensureNativeRuntime();
        nativeRt.arriveInCoreForTest(nowS);
    }

    /**
     * Why the core refused a tick and ended this auto, or {@code null} while every
     * tick has been accepted. Latched for the run, readable after the run ends: an
     * auto that stopped short with this set did so because the core could not drive
     * it, which is worth more to a post-match report than the CANCELLED phase alone.
     */
    public String tickFault() {
        return tickFault;
    }

    /** Make the next {@link #tick} take the core's -1 path. Test seam. */
    void faultNextTickForTest() {
        ensureNativeRuntime();
        nativeRt.faultNextTickForTest();
    }

    /** True once all segments have finished or the auto was cancelled. */
    public boolean isComplete(double nowS) {
        if (nativeRt != null) {
            return nativeRt.isComplete();
        }
        return phase == Phase.DONE || phase == Phase.CANCELLED;
    }

    /**
     * True if the segment currently DRIVING is wedged (commanded to move but not
     * progressing); false when not driving. Callers (e.g. {@code TempoCommand})
     * use this to bail a stuck segment via {@link #notifySegmentFailed(double)}
     * instead of waiting out the trajectory clock.
     */
    public boolean wedged() {
        return nativeRt != null && nativeRt.wedged();
    }

    /**
     * The time-indexed reference pose tracked by the active segment's follower.
     * Useful for expected-vs-actual diagnostics; {@code null} when not driving.
     */
    public Pose2d expectedPose(double nowS) {
        CorePose expected = coreExpectedPose(nowS);
        return expected == null ? null : expected.toWpi();
    }

    CorePose coreExpectedPose(double nowS) {
        return nativeRt != null ? nativeRt.expectedPose(nowS) : null;
    }

    /** stop the auto. Subsequent ticks return zero speeds. */
    public void cancel() {
        if (nativeRt != null) {
            nativeRt.cancel();
            adoptCleanupFault();
        }
        phase = Phase.CANCELLED;
    }

    /**
     * a custom controller whose end() threw outside a tick (the leg ended by an arrival,
     * a failure notification, a cancel or a close) has cancelled the run, unless the last leg
     * had ended, which leaves the run going to its end. Its reason becomes this auto's
     * {@link #tickFault()} at once, as C++ {@code TempoAuto::end_control} and Python latch it.
     */
    private void adoptCleanupFault() {
        String reason = nativeRt.tickFault();
        if (tickFault == null && reason != null) {
            tickFault = reason;
            faultAfterLastLeg = nativeRt.faultAfterLastLeg();
            if (!faultAfterLastLeg) {
                phase = Phase.CANCELLED;
            }
        }
    }

    /**
     * returns the blocking commands that the wrapper must start and await, one after
     * another in written order, for the current phase ({@link Phase#PRE_BLOCKING} or
     * {@link Phase#POST_BLOCKING}). Returns an empty list if there are no
     * pending blocking commands or if the auto is not in a blocking phase. The
     * internal queue is cleared on retrieval; call once per phase entry.
     */
    List<Lifecycle> drainPendingBlockingCommands() {
        if (nativeRt == null) {
            return List.of();
        }
        // the core holds no Command objects; synthesize the drain from the
        // phase it reports, once per (phase, segment) entry.
        int code = nativeRt.phaseCode();
        if (code != 1 && code != 3) {
            return List.of();
        }
        long key = code * 1_000_000L + nativeRt.currentSegment();
        if (key == nativeBlockingDrainedKey) {
            return List.of();
        }
        nativeBlockingDrainedKey = key;
        Composer.SegmentSpec spec = nativeRt.currentSpec();
        // a leg that failed never stands here: the core moves past its runAfter.
        return code == 1 ? spec.runBefore() : spec.runAfter();
    }

    /**
     * returns commands the wrapper should start without waiting for them.
     * includes runDuring at segment start and timed-triggers (run) whose
     * thresholds have just crossed. The internal queue is cleared on
     * retrieval: call once per tick.
     */
    List<Lifecycle> drainPendingScheduleCommands() {
        return nativeRt == null ? List.of() : nativeRt.drainFired().stream()
            .filter(event -> !event.windowEnd()).map(com.tempo.internal.AutoCoordination.HookEvent::command).toList();
    }

    /**
     * wrapper signal that all blocking commands for the current
     * {@link Phase#PRE_BLOCKING} or {@link Phase#POST_BLOCKING} have
     * finished. Advances to the next phase.
     */
    void notifyBlockingDone(double nowS) {
        if (nativeRt != null) {
            nativeRt.notifyBlockingDone(nowS);
        }
    }

    /**
     * the drivetrain's measured robot-relative motion, handed to the core with the next tick:
     * the route's first command, and the first after an arriveWith hand-off, steps from it
     * within the leg's limits rather than from rest. A non-finite component reports nothing.
     */
    void setMeasuredMotion(double vxMps, double vyMps, double omegaRadPs) {
        if (!Double.isFinite(vxMps) || !Double.isFinite(vyMps) || !Double.isFinite(omegaRadPs)) {
            return;
        }
        measuredMotion = new double[] {vxMps, vyMps, omegaRadPs};
    }

    /**
     * wrapper signal that the current segment is "complete" by tolerance
     * (robot is within {@link Composer.SegmentSpec#translationToleranceM()}
     * and {@link Composer.SegmentSpec#rotationToleranceRad()} of the target).
     * bumps the segment forward into POST_BLOCKING (runAfter) phase.
     */
    void notifySegmentArrivedByTolerance(double nowS) {
        if (nativeRt != null) {
            nativeRt.notifyArrived(nowS);
            adoptCleanupFault();
        }
    }

    /**
     * wrapper signal that the current segment's {@code arriveWith} command ended, which counts
     * as the segment arriving: {@link Phase#HANDED_OFF} -> {@link Phase#POST_BLOCKING}.
     */
    void notifyHandoffDone(double nowS) {
        if (nativeRt != null) {
            nativeRt.notifyHandoffDone(nowS);
            adoptCleanupFault();
        }
    }

    /**
     * wrapper signal that the current segment hit its fail-case timeout
     * without arriving. Cancels the segment and advances. Distinct from
     * {@code .timeout()}: this method exists for the wrapper to call
     * after it has started the fail-case fallback Command.
     */
    void notifySegmentFailed(double nowS) {
        if (nativeRt != null) {
            nativeRt.notifyFailed(nowS);
            adoptCleanupFault();
        }
    }

    // queries

    public Phase phase() {
        return nativeRt != null ? nativeRt.phase() : phase;
    }

    int currentSegment() {
        return nativeRt != null ? nativeRt.currentSegment() : currentSegmentIndex;
    }

    int segmentCount() {
        return segments.size();
    }

    /** the current segment's spec, or null if NOT_STARTED. */
    Composer.SegmentSpec currentSegmentSpec() {
        int index = currentSegment();
        if (index < 0 || index >= segments.size()) {
            return null;
        }
        return segments.get(index);
    }

    /**
     * the active segment's target point in the <em>runtime</em> field frame, mirrored
     * from the authored target when the robot is playing the opposite alliance. The WPILib
     * adapter compares this against the robot's (runtime-frame) pose for tolerance arrival;
     * using the raw authored {@code spec.target()} would never converge on the red alliance.
     */
    Point2d currentSegmentTarget() {
        if (nativeRt != null) {
            return nativeRt.currentTarget();
        }
        Composer.SegmentSpec spec = currentSegmentSpec();
        if (spec == null) {
            return null;
        }
        return flipped ? Mirroring.flip(spec.target(), flipCenter, flipSymmetry) : spec.target();
    }

    /**
     * Runtime-frame target of an arbitrary leg. Used to name a leg in a report
     * (a skipped leg is never the current one by the time anyone asks).
     */
    /** mark this runtime as a Setlist connector, which names its skipped leg differently. */
    void markConnector() {
        connector = true;
    }

    /**
     * the console line for a leg with no plannable route. A connector's one leg is the
     * drive to the next route's start and carries no hooks, so it is not called a leg.
     */
    String skippedLegMessage(int index) {
        Point2d target = segmentTarget(index);
        String where = target == null ? "" : " (target " + target.xM() + ", " + target.yM() + ")";
        return connector
            ? "[Tempo] the drive to the next route's start" + where
                + " has no plannable route; skipped"
            : "[Tempo] leg " + (index + 1) + where
                + " has no plannable route; skipped, including its hooks";
    }

    Point2d segmentTarget(int index) {
        if (index < 0 || index >= segments.size()) {
            return null;
        }
        Point2d target = segments.get(index).target();
        return flipped ? Mirroring.flip(target, flipCenter, flipSymmetry) : target;
    }

    /** the active segment's rotation profile in the runtime frame (mirrored when flipped). */
    HeadingSpec currentHeadingSpec() {
        Composer.SegmentSpec spec = currentSegmentSpec();
        if (spec == null) {
            return null;
        }
        if (!flipped) {
            return spec.rotation();
        }
        // Mirroring a HeadingSpec rebuilds its keyframe list, constant per
        // segment, so cache it instead of reallocating at 50 Hz on the
        // flipped alliance.
        if (flippedHeadingSpec == null || flippedHeadingSpecSource != spec.rotation()) {
            flippedHeadingSpecSource = spec.rotation();
            flippedHeadingSpec = Mirroring.flip(spec.rotation(), flipCenter, flipSymmetry);
        }
        return flippedHeadingSpec;
    }

    /**
     * the heading the active segment aims to end at, in the runtime frame, or empty
     * when there is none to be "within"; a {@code facingTravel()} segment, like one
     * facing a target reactively, has no determinate heading goal. What an arrival
     * check needs; the profile that produces it is Tempo's business.
     */
    java.util.OptionalDouble currentTargetHeadingRad() {
        Composer.SegmentSpec segment = currentSegmentSpec();
        // a heading-coupled law (RAMSETE) puts the chassis on the path
        // tangent and never reads the rotation profile, so the authored heading
        // is not a goal the robot is driving toward; gating arrival on it parks
        // the robot a centimetre from its target forever. Same reasoning as
        // facingTravel(): there is nothing determinate to be "within".
        if (segment != null && segment.followMode() != null
                && segment.followMode().isHeadingCoupled()) {
            return java.util.OptionalDouble.empty();
        }
        // a reactive aim with no rotation keyframe (.facing a point, a pose or a supplier)
        // steers toward its target while the profile only holds the start heading, so that
        // heading is no goal either; Composer.freeze reads a route's exit heading the same way.
        if (segment != null && !segment.aims().isEmpty()
                && segment.rotation().keyframes.isEmpty()) {
            return java.util.OptionalDouble.empty();
        }
        if (headingsFromCore && nativeRt != null) {
            // the core knows the heading a reactive aim left, which the legs after it
            // start from.
            return nativeRt.currentTargetHeading();
        }
        HeadingSpec spec = currentHeadingSpec();
        Double target = spec == null ? null : spec.targetHeadingRad();
        return target == null ? java.util.OptionalDouble.empty()
            : java.util.OptionalDouble.of(target);
    }

    /**
     * the arrival test for the active leg: inside the translation tolerance of its
     * target and, when the leg has a determinate end heading, inside the
     * rotation tolerance of it.
     *
     * <p>the WPILib adapter and the headless {@code SimRun} harness both drive legs to
     * completion through this one test. A distance-only test on either side would pass
     * routes that hang on the robot.
     */
    boolean arrivedByTolerance(CorePose robotPose, double translationToleranceM,
            double rotationToleranceRad) {
        if (robotPose == null) {
            return false;
        }
        double distance;
        if (nativeRt != null) {
            distance = nativeRt.currentTargetDistance(robotPose);
        } else {
            Point2d target = currentSegmentTarget();
            if (target == null) {
                return false;
            }
            distance = com.tempo.internal.CoreMath.hypot(
                robotPose.xM() - target.xM(), robotPose.yM() - target.yM());
        }
        // written so a NaN distance fails: one NaN pose sample must not end a leg, and a
        // leg with no heading goal has no second check to catch it.
        if (!(distance <= translationToleranceM)) {
            return false;
        }
        java.util.OptionalDouble targetHeading = currentTargetHeadingRad();
        if (targetHeading.isEmpty()) {
            return true;
        }
        double headingErr = Math.abs(
            wrapPiRad(robotPose.headingRad() - targetHeading.getAsDouble()));
        return headingErr <= rotationToleranceRad;
    }

    private static double wrapPiRad(double angleRad) {
        return Math.atan2(Math.sin(angleRad), Math.cos(angleRad));
    }

    /**
     * the start pose in the runtime (actual-alliance) frame, mirrored from the authored
     * start when the robot is playing the opposite alliance. Resolves the flip state on
     * first call (safe once DriverStation knows the alliance), so the WPILib adapter can
     * seed odometry to where the robot physically is, not the authored (blue) start.
     */
    CorePose runtimeStartPose() {
        if (closed) {
            return runtimeStartPoseAtClose;
        }
        if (nativeRt == null && readsTargetsAtStart() && startPose != null) {
            // the route is built once its targets are read; its start is known before that
            if (runtimeAlliance == null) {
                resolveFlipState();
            }
            return runtimeFrameStartPose();
        }
        ensureNativeRuntime();
        // ensureNativeRuntime resolves the flip fields used by the
        // runtimeAlliance and isFlipped queries.
        CorePose fromCore = nativeRt.runtimeStartPose();
        return fromCore != null ? fromCore : runtimeFrameStartPose();
    }

    /** the authored start in the runtime frame: the same pose the core reports. */
    private CorePose runtimeFrameStartPose() {
        return new Mirroring.AllianceFrame(runtimeAlliance, flipped, flipCenter, flipSymmetry)
            .pose(startPose);
    }

    /**
     * start the auto clock that {@code Condition.matchTime} counts from at
     * {@code autoStartS}, in the same time base {@link #tick} takes, instead of at the
     * first tick. A route that runs as one step of a larger auto passes the moment that
     * auto started. Ignored once the route has ticked or for a non-finite time.
     */
    void anchorAutoClock(double autoStartS) {
        if (Double.isNaN(autoStartTimeS) && Double.isFinite(autoStartS)) {
            autoClockAnchorS = autoStartS;
        }
    }

    /**
     * the robot code has just reset odometry to the runtime start pose, its pose getter having
     * reported {@code before} just before the reset, and the getter may show the reset some
     * loops late. Until a tick's pose stands near the start or has left {@code before}, the
     * route rests and no leg starts; after 0.5 s it drives from the poses the getter reports
     * and warns once. Ignored once the route has ticked.
     */
    void awaitStartReset(CorePose before) {
        if (Double.isNaN(autoStartTimeS)) {
            poseBeforeReset = before;
        }
    }

    /** seconds elapsed since the current DRIVING phase started, or NaN if not driving. */
    double currentSegmentElapsedS(double nowS) {
        return nativeRt != null ? nativeRt.segmentElapsedS(nowS) : Double.NaN;
    }

    /** seconds elapsed on the auto clock. NaN if NOT_STARTED. */
    private double autoElapsedS(double nowS) {
        return Double.isNaN(autoStartTimeS) ? Double.NaN : nowS - autoStartTimeS;
    }

    /** sample the current trajectory polyline (empty if no active segment). */
    CorePose[] plannedPoses(int count) {
        return nativeRt != null ? nativeRt.plannedPoses(count) : new CorePose[0];
    }

    /** the plan's polyline as x, y, heading triples; empty when no plan stands. */
    double[] plannedSamples(int count) {
        return nativeRt != null ? nativeRt.plannedSamples(count) : new double[0];
    }

    /** the look-ahead polyline as x, y, heading triples. */
    double[] plannedSamplesAhead(int countPerUnit) {
        return nativeRt != null ? nativeRt.plannedSamplesAhead(countPerUnit) : new double[0];
    }

    /** identifies the plan {@link #plannedSamples} reads, 0 for none; see the core's status. */
    long planKey() {
        return nativeRt != null ? nativeRt.pathKey() : 0L;
    }

    /** identifies the look-ahead {@link #plannedSamplesAhead} reads, 0 for none. */
    long aheadKey() {
        return nativeRt != null ? nativeRt.aheadKey() : 0L;
    }

    /** the reference pose at {@code nowS} in {@code out3}; false while the auto is not driving. */
    boolean expectedPoseInto(double nowS, double[] out3) {
        return nativeRt != null && nativeRt.expectedPoseInto(nowS, out3);
    }

    /**
     * the polyline of every pre-generated UPCOMING planning unit, concatenated in drive
     * order: the look-ahead the planner has already computed <em>past</em> the current
     * segment (and past any STOP/wait boundaries), thanks to {@link #preplanAhead()}.
     * empty when pre-generation is off or nothing is cached yet (e.g. a single merged
     * group, where {@link #plannedPoses} already shows the whole thing). Each unit is
     * sampled at {@code countPerUnit} points. Purely for visualization: it does not
     * affect driving.
     */
    CorePose[] plannedPosesAhead(int countPerUnit) {
        return nativeRt != null ? nativeRt.plannedPosesAhead(countPerUnit) : new CorePose[0];
    }

    /** the authored start pose, in the frame the route was authored in. */
    public Pose2d startPose() { return startPose == null ? null : startPose.toWpi(); }

    CorePose coreStartPose() { return startPose; }
    /** the alliance frame this auto was authored in (not the runtime alliance). */
    public Alliance alliance() { return originAlliance; }
    /** the alliance the robot is actually playing as, or null if not yet resolved. */
    public Alliance runtimeAlliance() { return runtimeAlliance; }
    /** True if the auto is being mirrored for the opposite alliance. */
    public boolean isFlipped() { return flipped; }

    /** Package-private view for the serializer. */
    List<Composer.SegmentSpec> segmentsView() {
        return segments;
    }

    @Override
    public void close() {
        closed = true;
        if (nativeRt != null) {
            // Skipped-leg counts are read after the auto ends, so they must outlive the
            // native runtime that holds them. Copy what the core knows onto the host
            // fields the getters fall back to before the handle goes away; otherwise a
            // post-auto check reads 0 skipped legs off a run that skipped every one.
            skippedSegments.clear();
            for (int index : nativeRt.skippedSegments()) {
                skippedSegments.add(index);
            }
            missedSegments.clear();
            for (int index : nativeRt.missedSegments()) {
                missedSegments.add(index);
            }
            failedSegments.clear();
            for (int index : nativeRt.failedSegments()) {
                failedSegments.add(index);
            }
            // the force-chain outcome is read after the auto too, so the last leg's
            // reason has to outlive the runtime that latched it.
            double[] stats = nativeRt.replanStats();
            replansAtClose = (int) stats[0];
            lastReplanAtClose = stats[1];
            replanFailedAtClose = stats[2] != 0;
            phase = nativeRt.phase();
            currentSegmentIndex = nativeRt.currentSegment();
            CorePose startFromCore = nativeRt.runtimeStartPose();
            runtimeStartPoseAtClose =
                startFromCore != null ? startFromCore : runtimeFrameStartPose();
            try {
                nativeRt.close();
            } finally {
                // closing ends a controller too, and its end() may latch a reason.
                adoptCleanupFault();
                nativeRt = null;
            }
        }
    }

    private void resolveFlipState() {
        if (runtimeAllianceSupplier == null) {
            // NEUTRAL origin: no mirroring.
            runtimeAlliance = originAlliance;
            flipped = false;
            flipCenter = null;
            return;
        }
        applyRuntimeAlliance(warmupRoute ? Alliance.BLUE : runtimeAllianceSupplier.get());
    }

    private void applyRuntimeAlliance(Alliance alliance) {
        Mirroring.AllianceFrame frame = Mirroring.resolve(originAlliance, alliance);
        runtimeAlliance = frame.alliance();
        flipped = frame.flipped();
        flipCenter = frame.center();
        flipSymmetry = frame.symmetry();
    }

    public enum Phase {
        NOT_STARTED,
        PRE_BLOCKING,
        DRIVING,
        POST_BLOCKING,
        WAITING,
        DONE,
        CANCELLED,
        /**
         * the leg's {@code arriveWith} command drives the robot; Tempo commands nothing until
         * the command ends or the leg gives up.
         */
        HANDED_OFF,
    }

    /** how many samples {@link #plannedPath()} returns. */
    private static final int PLANNED_PATH_SAMPLES = 250;

    /** the remaining planned path, sampled densely enough to draw. */
    public Pose2d[] plannedPath() {
        return CorePose.toWpi(plannedPoses(PLANNED_PATH_SAMPLES));
    }

    /** where the routine is: which leg, of how many, and for how long. */
    public record Progress(int leg, int of, double elapsedS) {}

    /**
     * current leg, leg count and elapsed time in one record. {@code nowS} is the same
     * clock {@link #tick} takes.
     */
    public Progress progress(double nowS) {
        if (nativeRt != null) {
            Progress fromCore = nativeRt.progress(nowS);
            if (fromCore != null) {
                return fromCore;
            }
        }
        return new Progress(currentSegmentIndex, segmentCount(), autoElapsedS(nowS));
    }

    // the WPILib wrapper's coordination seam (hook commands, blocking waits, tolerance
    // checks, NT publication). Robot code never needs it, so it lives behind one
    // accessor returning a type in com.tempo.internal.
    private com.tempo.internal.AutoCoordination coordination;
    // the measured motion the next tick hands the core, robot-relative; null when none waits
    private double[] measuredMotion;

    /** {@code TempoCommand}'s internals, not an API. See {@code com.tempo.internal}. */
    public com.tempo.internal.AutoCoordination coordination() {
        if (coordination == null) {
            coordination = new CoordinationBridge();
        }
        return coordination;
    }

    private final class CoordinationBridge implements com.tempo.internal.AutoCoordination {
        @Override public List<Lifecycle> drainPendingBlockingCommands() {
            return TempoAuto.this.drainPendingBlockingCommands();
        }
        @Override public List<com.tempo.internal.AutoCoordination.HookEvent> drainHookEvents() {
            return nativeRt == null ? List.of() : nativeRt.drainFired();
        }
        @Override public List<Lifecycle> drainPendingScheduleCommands() {
            return TempoAuto.this.drainPendingScheduleCommands();
        }
        @Override public boolean isFailureFallback(Lifecycle command) {
            for (Composer.SegmentSpec spec : segments) {
                if (spec.failCaseFallback() == command) {
                    return true;
                }
            }
            return false;
        }
        @Override public void notifyBlockingDone(double nowS) {
            TempoAuto.this.notifyBlockingDone(nowS);
        }
        @Override public void setMeasuredMotion(double vxMps, double vyMps, double omegaRadPs) {
            TempoAuto.this.setMeasuredMotion(vxMps, vyMps, omegaRadPs);
        }
        @Override public void notifySegmentArrivedByTolerance(double nowS) {
            TempoAuto.this.notifySegmentArrivedByTolerance(nowS);
        }
        @Override public void notifySegmentFailed(double nowS) {
            TempoAuto.this.notifySegmentFailed(nowS);
        }
        @Override public boolean stoppedShortByFault() {
            return TempoAuto.this.stoppedShortByFault();
        }
        @Override public int drivingLeg() {
            return nativeRt == null ? -1 : nativeRt.drivingLeg();
        }
        @Override public Lifecycle legRecovery(int leg) {
            return leg < 0 || leg >= segments.size() ? null : segments.get(leg).failCaseFallback();
        }
        @Override public void sayFault() {
            TempoAuto.this.sayFault();
        }
        @Override public void notifyHandoffDone(double nowS) {
            TempoAuto.this.notifyHandoffDone(nowS);
        }
        @Override public void notifyHandoffRefused(double nowS) {
            if (nativeRt != null) {
                nativeRt.notifyHandoffRefused(nowS);
            }
        }
        @Override public Lifecycle takeArrival() {
            return nativeRt == null ? null : nativeRt.takeFiredArrival();
        }
        @Override public int currentSegment() { return TempoAuto.this.currentSegment(); }
        @Override public int segmentCount() { return TempoAuto.this.segmentCount(); }
        @Override public double currentSegmentElapsedS(double nowS) {
            return TempoAuto.this.currentSegmentElapsedS(nowS);
        }
        @Override public boolean hasCurrentLeg() {
            return TempoAuto.this.currentSegmentSpec() != null;
        }
        @Override public Double currentTranslationToleranceM() {
            Composer.SegmentSpec spec = TempoAuto.this.currentSegmentSpec();
            return spec == null ? null : spec.translationToleranceM();
        }
        @Override public Double currentRotationToleranceRad() {
            Composer.SegmentSpec spec = TempoAuto.this.currentSegmentSpec();
            return spec == null ? null : spec.rotationToleranceRad();
        }
        @Override public Double currentFailCaseTimeoutS() {
            Composer.SegmentSpec spec = TempoAuto.this.currentSegmentSpec();
            return spec == null ? null : spec.failCaseTimeoutS();
        }
        @Override public Lifecycle currentFailCaseFallback() {
            Composer.SegmentSpec spec = TempoAuto.this.currentSegmentSpec();
            return spec == null ? null : spec.failCaseFallback();
        }
        @Override public Point2d segmentTarget(int index) {
            return TempoAuto.this.segmentTarget(index);
        }
        @Override public String skippedLegMessage(int index) {
            return TempoAuto.this.skippedLegMessage(index);
        }
        @Override public Point2d currentSegmentTarget() {
            return TempoAuto.this.currentSegmentTarget();
        }
        @Override public java.util.OptionalDouble currentTargetHeadingRad() {
            return TempoAuto.this.currentTargetHeadingRad();
        }
        @Override public boolean arrivedByTolerance(CorePose robotPose,
                double translationToleranceM, double rotationToleranceRad) {
            return TempoAuto.this.arrivedByTolerance(
                robotPose, translationToleranceM, rotationToleranceRad);
        }
        @Override public CorePose[] plannedPoses(int count) {
            return TempoAuto.this.plannedPoses(count);
        }
        @Override public double[] plannedSamples(int count) {
            return TempoAuto.this.plannedSamples(count);
        }
        @Override public double[] plannedSamplesAhead(int countPerUnit) {
            return TempoAuto.this.plannedSamplesAhead(countPerUnit);
        }
        @Override public boolean warmStep() { return TempoAuto.this.warmStep(); }
        @Override public boolean warmLaterStep() { return TempoAuto.this.warmLaterStep(); }
        @Override public boolean warmFromStep(
                double xM, double yM, double headingRad, double nowS) {
            return TempoAuto.this.warmFromStep(xM, yM, headingRad, nowS);
        }
        @Override public int livePlansAsked() { return livePlansAsked; }
        @Override public int livePosesReported() { return livePosesReported; }
        @Override public boolean poseDue() {
            if (!poseSettled) {
                return true;
            }
            settledLoops++;
            return settledLoops % SETTLED_READ_EVERY_LOOPS == 0;
        }
        @Override public boolean warmProgress(int[] out) {
            return TempoAuto.this.warmProgress(out);
        }
        @Override public List<String> noRouteLines(String autoName) {
            return TempoAuto.this.noRouteLines(autoName);
        }
        @Override public int firstPlanSource() { return TempoAuto.this.firstPlanSource(); }
        @Override public void presetRuntimeAlliance(Alliance alliance) {
            TempoAuto.this.presetRuntimeAlliance(alliance);
        }
        @Override public void clockStartsAt(double robotClockS) {
            clockStartS = robotClockS;
        }
        @Override public void publishLive() {
            if (livePublisher != null) {
                livePublisher.accept(TempoAuto.this);
            }
        }
        @Override public long planKey() { return TempoAuto.this.planKey(); }
        @Override public long aheadKey() { return TempoAuto.this.aheadKey(); }
        @Override public boolean expectedPoseInto(double nowS, double[] out3) {
            return TempoAuto.this.expectedPoseInto(nowS, out3);
        }
        @Override public CorePose[] plannedPosesAhead(int countPerUnit) {
            return TempoAuto.this.plannedPosesAhead(countPerUnit);
        }
        @Override public boolean resetOdometry() { return TempoAuto.this.resetOdometry(); }
        @Override public boolean startsAtLivePose() { return TempoAuto.this.startsAtLivePose(); }
        @Override public boolean awaitsLiveStart() { return TempoAuto.this.awaitsLiveStart(); }
        @Override public void startFrom(CorePose live) { TempoAuto.this.startFrom(live); }
        @Override public boolean readsTargetsAtStart() {
            return TempoAuto.this.readsTargetsAtStart();
        }
        @Override public TargetFailure readTargets() { return TempoAuto.this.readTargets(); }
        @Override public com.tempo.config.TempoConfig builtConfig() { return builtConfig; }
        @Override public boolean builds(com.tempo.internal.RouteKey now) {
            com.tempo.internal.RouteKey built = builtRoute();
            return built != null && Tempo.isReady()
                && built.sameRoute(now, Tempo.pack().nativeHandle());
        }
        @Override public boolean comparesNow(com.tempo.internal.RouteKey now) {
            com.tempo.internal.RouteKey built = builtRoute();
            return built == null || built.comparesNow(now);
        }
        @Override public Object builtPack() { return builtPack; }
        @Override public Lifecycle firstLegRecovery() {
            return segments.isEmpty() ? null : segments.get(0).failCaseFallback();
        }
        @Override public CorePose runtimeStartPose() { return TempoAuto.this.runtimeStartPose(); }
        @Override public CoreSpeeds tick(CorePose pose, double nowS) {
            return TempoAuto.this.tick(pose, nowS);
        }
        @Override public CorePose expectedPose(double nowS) {
            return TempoAuto.this.coreExpectedPose(nowS);
        }
        @Override public CorePose authoredStartPose() { return startPose; }
        @Override public int[] failedSegments() {
            if (nativeRt != null) return nativeRt.failedSegments();
            int[] out = new int[failedSegments.size()];
            for (int i = 0; i < out.length; i++) out[i] = failedSegments.get(i);
            return out;
        }
        @Override public void anchorAutoClock(double autoStartS) {
            TempoAuto.this.anchorAutoClock(autoStartS);
        }
        @Override public void awaitStartReset(CorePose before) {
            TempoAuto.this.awaitStartReset(before);
        }
        @Override public void setLogMask(int mask) {
            TempoAuto.this.setLogMask(mask);
        }
        @Override public int readLog(double nowS, double[] frame, double[] events, byte[] text) {
            return TempoAuto.this.readLog(nowS, frame, events, text);
        }
        @Override public int logZones(double[] points, byte[] names, int[] sizes) {
            return TempoAuto.this.logZones(points, names, sizes);
        }
        @Override public void flowRequest(
                java.util.function.Supplier<com.tempo.internal.ComposerAccess.FlowRequest> request) {
            TempoAuto.this.flowRequest = request;
        }
        @Override public boolean flowIn(double vxMps, double vyMps, double omegaRadS) {
            if (closed) return false;
            ensureNativeRuntime();
            return nativeRt.flowIn(vxMps, vyMps, omegaRadS);
        }
        @Override public boolean expectEntry(double[] state) {
            if (closed) return false;
            ensureNativeRuntime();
            return nativeRt.expectEntry(state);
        }
        @Override public double[] plannedExit() {
            return closed || nativeRt == null ? null : nativeRt.plannedExit();
        }
        @Override public double[] flowedOut() {
            return closed || nativeRt == null ? null : nativeRt.flowedOut();
        }
    }

    // replanning observability, snapshotted at close for the same reason the skipped
    // and missed leg lists are: the questions are asked after the run.
    private int replansAtClose;
    private double lastReplanAtClose = Double.NaN;
    private boolean replanFailedAtClose;

    // live gains override: applied to the running runtime immediately, and carried into one
    // built later if it does not exist yet.
    private FollowerGains liveGains;
    // the config this runtime's route was built against; null when Tempo was not configured.
    private final com.tempo.config.TempoConfig builtConfig;
    // the game pack the core runtime was built on; null until it is built.
    private volatile GamePack builtPack;

    /**
     * replace the follower PID gains live: the running leg immediately, every
     * later leg as it starts, and across replans. Route commands call it when a live
     * {@code TempoConfig}'s gain suppliers answer new values.
     */
    public void applyGains(FollowerGains gains) {
        liveGains = java.util.Objects.requireNonNull(gains, "gains");
        if (nativeRt != null) {
            nativeRt.applyGains(gains);
        }
    }

    /** how many replans have installed a new trajectory so far, across all legs. */
    public int replans() {
        return nativeRt != null ? (int) nativeRt.replanStats()[0] : replansAtClose;
    }

    /** when the last replan installed (the tick clock), empty if none has. */
    public java.util.OptionalDouble lastReplanAt() {
        double at = nativeRt != null ? nativeRt.replanStats()[1] : lastReplanAtClose;
        return Double.isNaN(at)
            ? java.util.OptionalDouble.empty()
            : java.util.OptionalDouble.of(at);
    }

    /**
     * True once any replan attempt failed outright (no route existed, or the pose
     * was inside an obstacle). The auto keeps driving the old trajectory, so this flag
     * is what separates a robot running a stale plan from one tracking well. Latched
     * for the routine.
     */
    public boolean replanFailed() {
        return nativeRt != null ? nativeRt.replanStats()[2] != 0 : replanFailedAtClose;
    }

    /**
     * how many legs were dropped because the planner found no route to their
     * target. Zero on a healthy run.
     *
     * <p>Dropping the leg keeps a doomed one from hanging the auto. A route that
     * skipped every leg finishes exactly like one that drove them all, so this count
     * is what tells the two apart, alongside {@link #replanFailed()}.
     */
    public int skippedSegments() {
        return nativeRt != null ? nativeRt.skippedCount() : skippedSegments.size();
    }

    /**
     * which legs were dropped for want of a route, in drive order (0-based,
     * matching the order of the {@code .to(...)} calls that authored them).
     */
    public int[] skippedSegmentIndices() {
        if (nativeRt != null) {
            return nativeRt.skippedSegments();
        }
        int[] out = new int[skippedSegments.size()];
        for (int i = 0; i < out.length; i++) {
            out[i] = skippedSegments.get(i);
        }
        return out;
    }

    /**
     * how many legs drove but ended out of tolerance. Zero on a healthy run.
     *
     * <p>the other half of "the auto finished but nothing happened":
     * {@link #skippedSegments()} counts legs that never ran, this counts legs that ran
     * and missed. A leg is held until everything attached to it is done, so a leg lands
     * here only once it has run out of ways to arrive: its {@code giveUpAfter} deadline
     * expired, the fail-case watchdog gave up on a wedged robot, or it stopped closing
     * on its target and the settle bound ended it. Ending a leg on its trajectory clock
     * alone would instead report done wherever the robot happened to be.
     *
     * <p>one exception: a leg ended by its {@code until} condition was authored to stop
     * on a sensor, so its target was not a promise and it is not counted.
     */
    public int missedSegments() {
        return nativeRt != null ? nativeRt.missedCount() : missedSegments.size();
    }

    /**
     * which legs ended out of tolerance, in drive order (0-based, matching the order of
     * the {@code .to(...)} calls that authored them). For a merged flow-through group
     * this is the group's final leg; the interior vias are passed in flight and have
     * no arrival of their own.
     */
    public int[] missedSegmentIndices() {
        if (nativeRt != null) {
            return nativeRt.missedSegments();
        }
        int[] out = new int[missedSegments.size()];
        for (int i = 0; i < out.length; i++) {
            out[i] = missedSegments.get(i);
        }
        return out;
    }

}
