package com.tempo.wpi;

import com.tempo.internal.CoreSpeeds;

import com.tempo.internal.CorePose;

import com.tempo.Composer;
import com.tempo.TempoAuto;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.Timer;
import com.tempo.internal.Background;
import com.tempo.internal.ConsoleSettings;
import com.tempo.logging.TempoWarning;
import com.tempo.internal.SchedulerPort;
import com.tempo.internal.TempoConsole;
import com.tempo.internal.commands.Lifecycle;
import java.util.ArrayList;
import java.util.List;
import java.util.Objects;
import java.util.function.BooleanSupplier;
import java.util.function.Consumer;
import java.util.function.DoubleConsumer;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import com.tempo.internal.HeadingSpec;

/**
 * Scheduler-neutral lifecycle for a {@link TempoAuto}. {@link #command()} returns the
 * installed framework's command, and {@link #schedule()} schedules it. Handles
 * Tempo's phase state machine, the route's hook commands, blocking waits
 * for runBefore/runAfter, tolerance-based segment completion, and fail-case
 * fallbacks.
 *
 * <p>A command built by {@link Setlist} or {@code Composer} runs its hook commands as part of
 * itself, the way a command group runs its members: it owns their lifecycle and requires
 * every hook command's subsystems as well
 * as the drivetrain, so a hook cannot interrupt the route or the auto around it. A
 * {@code runOnFailure} recovery outlives its route and runs in the auto; when the auto's
 * steps finish with a recovery still running, v2 schedules a recovery tail holding only
 * its subsystems. V3 runs hook descendants on private schedulers and keeps the auto alive
 * until its recovery children end.
 *
 * <p>A command built through the public constructors cannot see its route's hooks until it
 * runs, so it requires the drivetrain alone and schedules its hooks on their own, as a
 * command that does not require their subsystems can do safely.
 *
 * <p>A route command publishes nothing on its own. What it logs, and where, is what
 * {@link com.tempo.logging.TempoLogging} was given: each run reads the installed consumers as it
 * starts and hands them the items they asked for on the loop.
 */
public class RouteCommand extends Lifecycle implements Warmable {
    public enum ResetPolicy { AUTHORED, FORCE_RESET, FORCE_NO_RESET }

    /** Per-occurrence localization policy; never mutates a frozen Composer definition. */

    // Drive interface: stored as functional references, so a drivetrain's own
    // method names bind directly instead of getPose/setPose/runVelocity.
    private final Supplier<Pose2d> poseGetter;
    // the drivetrain's measured robot-relative speeds, read before each tick; null for none
    private Supplier<ChassisSpeeds> measuredSpeeds;
    private final Consumer<Pose2d> poseSetter;
    private final DriveOutput velocityRunner;
    private Supplier<com.tempo.TrajectoryConstraints> holdConstraints =
        () -> com.tempo.Tempo.config().constraints();
    private DoubleSupplier holdTrackWidth = () -> com.tempo.Tempo.config().isDifferential()
        ? com.tempo.Tempo.config().trackWidthM() : 0.0;
    private final double[] brakeHistory = new double[10];
    private final double[] brakeOutput = new double[3];
    private boolean braking;

    private Supplier<TempoAuto> autoFactory;
    private volatile ResetPolicy resetPolicy;
    private final DoubleSupplier nowSSource;
    private final SchedulerPort scheduler;
    private final Object driveSubsystem;
    // true once Tempo declared the route's hooks, which then run as part of this command;
    // false for a command built through the public constructors, which schedules them.
    private boolean inlineHooks;
    private final Runnable dropWarmupCallback = this::dropWarmup;
    private final int[] warmCounts = new int[2];
    private WarmProgress lastWarmProgress = WarmProgress.NOT_WARMED;
    // hooks this command scheduled on their own and ends with the route.
    private final List<Lifecycle> scheduledHooks = new ArrayList<>();
    // hooks and recoveries requested this tick, in order, scheduled once the tick is over so
    // no schedule lands in the middle of it.
    private final List<Lifecycle> requestedSchedules = new ArrayList<>();
    private final List<Lifecycle> requestedHooks = new ArrayList<>();
    // every hook and recovery a command built through the public constructors scheduled on
    // its own, from the scheduler starting it until it ends. They take over from one another
    // as WPILib would, across routes too, so the held-subsystem check lets them through; the
    // same command run later by anything else is held like any other.
    private static final java.util.Set<Lifecycle> SCHEDULED_BY_ROUTES =
        java.util.Collections.synchronizedSet(
            java.util.Collections.newSetFromMap(new java.util.IdentityHashMap<>()));
    // requested by such a command and not started yet. The scheduler starts what it takes by
    // the end of the loop it was requested in, so what is left when the next loop starts was
    // refused, and a later start of the same command is not Tempo's.
    private static final java.util.Set<Lifecycle> PENDING_BY_ROUTES =
        java.util.Collections.synchronizedSet(
            java.util.Collections.newSetFromMap(new java.util.IdentityHashMap<>()));
    private static final Runnable DROP_PENDING = PENDING_BY_ROUTES::clear;
    // the schedulers that report to the two sets above, each registered once.
    private static final java.util.Set<Object> WATCHED_SCHEDULERS =
        java.util.Collections.synchronizedSet(
            java.util.Collections.newSetFromMap(new java.util.WeakHashMap<>()));
    // the runtime built ahead of a run, and the build or warm-up of one still in flight on a
    // helper thread, whose result becomes warmedAuto when the loop collects it. A runtime handed
    // to a warm-up belongs to it until it lands.
    private TempoAuto warmedAuto;
    private RouteBuild build;
    // the route has no start pose and starts wherever the robot is: each runtime starts from
    // the robot's pose the loop reads, the warmed one from the pose read as its build began.
    private boolean startsAtLivePose;
    // a leg reads its target from a supplier as each run starts, on the loop: the runtime is
    // built then, never ahead.
    private boolean readsTargetsAtStart;
    private static final WarmProgress READY_WITH_NOTHING_AHEAD = new WarmProgress(0, 0, true);
    private CorePose warmedLiveStart;
    private CorePose buildLiveStart;
    // planning values that differ from the warmed runtime's, and the poll they were first seen
    // on; null while they match.
    private com.tempo.config.TempoConfig settlingConfig;
    private long settlingSincePoll;
    // whether the warmed runtime's plans are asked for (its first plan cached, for a route from
    // its authored start, and its later legs' asked for), and when the last warm-up attempt that
    // had not done so finished, so the loop asks again about every second.
    private boolean warmPlanned;
    // whether every plan asked for had landed when a warm-up last read the progress
    private boolean warmLanded;
    // whether the warm-up reports the robot's pose for the warmed runtime (warmsFromLivePose),
    // and the runtime and reset policy that was decided for, so a route that reports none
    // decides once a runtime and not on every loop
    private boolean poseWarm;
    private TempoAuto poseWarmFor;
    private ResetPolicy poseWarmPolicy;
    // whether the warm-up is still to read which of the warmed runtime's plans found no
    // route: one has landed unplanned since it last read, or the last plan landed while a run
    // asked ahead of this route's start
    private boolean noRouteCheckDue;
    // whether this warm-up is a running auto's, asking ahead of this route's start on an
    // enabled loop, where nothing is read or printed
    private boolean planningAheadOfStart;
    private long warmAttemptEndedNs;
    // the last failure a background build reported, so a route that cannot be built is said once.
    private String warmFailure;
    // from initialize to end, whether the scheduler runs this command or a larger command does.
    private boolean running;
    // a run of this command has started: its auto plans nothing more ahead of it.
    private boolean startedInRun;
    // initialize found the runtime's build in flight: the run starts on the first execute
    // after it lands.
    private boolean startPending;
    // whether the loop waits for a build in flight rather than start the run when it lands, in
    // place of what the planning mode decides (waitsForBuilds()); null for the planning mode's.
    private Boolean waitsForBuildsOverride;
    // the alliance source a build resolves its frame against, read on the loop; null for
    // Tempo's.
    private Supplier<com.tempo.Alliance> allianceSource;
    // the alliance a mixed blue and red Setlist resolves when the source answers neutral, as
    // its runtimes resolve it; null, or a null answer, where there is none.
    private Supplier<com.tempo.Alliance> allianceFallback;
    // the start under way has built its runtime again after a build in flight failed.
    // the start builds this start asked for that failed or could not be adopted.
    private int startMisses;
    // the build in flight is the one a start asked for, and the runtime it lands is the one
    // that start runs, built cold.
    private boolean buildForStart;
    private boolean warmedForStart;
    // a start whose second build failed: the drive fails on its next start attempt, and the
    // first leg's runOnFailure recovery its failed build left, or null.
    private Throwable startFailure;
    private Lifecycle startFailureRecovery;
    // the team callback that threw startFailure, null for a failed build.
    private String failedCallback;
    // the team callback a start is calling, left set by one that throws.
    private String startCallback;
    // startRun holds a runtime in auto that has not driven.
    private boolean startingRun;
    // when the pending start began holding, and whether it has said it waited long.
    private long startHeldSinceNs;
    // a Setlist join holds at rest for this route's runtime (holdAtRestForStart).
    private boolean joinHolding;
    private boolean startHeldSaid;

    /** how long a pending start holds at rest before it says so once: 1 s. */
    static final long START_HELD_SAY_NS = 1_000_000_000L;
    /** the line a start that has held for {@link #START_HELD_SAY_NS} prints once. */
    static final String START_HELD = "[Tempo] the route's start has waited 1 s for its runtime"
        + " to be built; the robot holds at rest until it lands";
    /** a start build that landed and could not be adopted. */
    private static final class StartRejected extends RuntimeException {
        StartRejected() {
            super(START_REJECTED, null, false, false);
        }
    }

    /** why a start fails whose runtime, built for it twice, could not be adopted. */
    static final String START_REJECTED =
        "the runtime built for the start no longer matched the route, its game pack or its"
            + " alliance";

    /** the line a start whose runtime could not be built prints; {error} is the failure. */
    private static final String POSE_CALLBACK = "pose callback";
    private static final String HOLD_AT_REST = "hold at rest";
    static final String BUILD_FAILED =
        "[Tempo] the route's runtime could not be built ({error}); the drive fails";
    // what the factory's runtime would be built from now, under the active config; null for a
    // command built through the public constructors.
    private Supplier<com.tempo.internal.RouteKey> routeKey;

    private TempoAuto auto;
    private boolean ended;
    // the route itself is over (completed, cancelled or interrupted); a standalone
    // command can still be running the recoveries it started.
    private boolean routeDone;
    private LiveGains liveGains = new LiveGains();
    private double startTimeS;

    // the run of the auto this route is a step of, and whether this route's last leg ends
    // on a static heading. Null when the command runs on its own, in which case it keeps
    // its own run for the recoveries it starts.
    private AutoRun sharedRun;
    private boolean staticExitHeading = true;
    // the last leg's arriveWithin, null where it keeps the configured default.
    private Double exitTranslationToleranceM;
    private Double exitRotationToleranceRad;
    private AutoRun ownRun;
    // told when a leg of this run fails; null when nothing listens.
    private Runnable legFailureListener;
    // skipped plus missed legs seen so far this run, for the listener.
    private int legFailuresSeen;
    // whether the run's last leg was skipped or missed, read as the route ends.
    private boolean lastLegFailed;
    // a fault stopped the latest run short of the end of its last leg.
    private boolean tickFaulted;
    // whether the latest run ended as it started, with no runtime to drive.
    private boolean failedAtStart;

    // hook commands this route is running, and those started this tick, whose first
    // execute is the next tick, as it would be for a scheduled command.
    private final List<Lifecycle> runningHooks = new ArrayList<>();
    private final List<Lifecycle> startedHooks = new ArrayList<>();
    // the runBefore/runAfter hook the current blocking phase waits for, and those written
    // after it, which start one at a time in written order as each before them ends.
    private final List<Lifecycle> activeBlockingCommands = new ArrayList<>();
    private final List<Lifecycle> queuedBlockingCommands = new ArrayList<>();
    // the arriveWith command driving the leg handed to it.
    private Lifecycle arrival;
    // the leg the arrival was handed, and whether it has initialized: it starts on the first
    // loop the route sends the drivetrain nothing, so the two never drive on one loop.
    private int arrivalSegment = -1;
    private boolean arrivalInitialized;
    // whether the route sent the drivetrain its command this loop.
    private boolean routeWrote;

    // Per-segment fail-case bookkeeping.
    private final FailureWatchdog failureWatchdog = new FailureWatchdog();

    private int tickCount;
    // what this run hands the logging consumers; null when nothing consumes.
    private RouteLog routeLog;
    // set while endEarly() ends the run.
    private boolean endingEarly;
    // a route the warm-up drives for itself: it logs nothing and prints no route line.
    private boolean quiet;
    // a slow tick says so at most every few seconds, so a slow loop does not fill the console
    private static final java.util.concurrent.atomic.AtomicLong SLOW_TICK_SAID =
        new java.util.concurrent.atomic.AtomicLong(Long.MIN_VALUE);
    // which of its auto's routes this one is, counting from 0, for the logged state.
    private int step;
    // how many skipped legs have already been announced on the console, so the
    // report is one line per leg rather than one line per tick.
    private int reportedSkippedLegs;
    // the motion the route before this one in a Setlist left the robot with, field-frame vx,
    // vy and turn rate, which the next run starts from; null to start at rest.
    private double[] flowEntry;
    // what the latest run left the robot doing as it ended moving into the next drive, vx,
    // vy, turn rate and the moving handover distance; null where it ended at rest or runs.
    private double[] flowLeft;
    // the handoff the latest plan made ahead of a run was asked from; null before any.
    private double[] expectedEntry;
    // Enable-to-motion report: one console line stating how long this occurrence
    // took to get moving and where its plan came from. One line per RouteCommand,
    // which for a single Composer route is the whole auto; a Setlist that
    // stitches N Composer legs compiles N of these and so prints N lines, of
    // which only the first is a start-latency number.
    // microseconds, not milliseconds: on a warm x86 all three of these round to
    // zero in whole ms, and a plan can finish in tens of microseconds. NaN until
    // the run has reached the point each one measures.
    private double initUs = Double.NaN;
    private double poseResetUs = Double.NaN;
    private double firstTickUs = Double.NaN;
    private String planSourceLabel;

    /**
     * create a {@code TempoCommand} by passing explicit method references for
     * the three drive operations Tempo needs. This lets teams use whatever
     * method names their drivetrain subsystem already has.
     *
     * <pre>{@code
     * new TempoCommand(
     *     drive,
     *     drive::getEstimatedPose,    // any Supplier<Pose2d>
     *     drive::resetOdometry,       // any Consumer<Pose2d>
     *     drive::driveRobotRelative,  // any Consumer<ChassisSpeeds>
     *     () -> internalFreshRuntime
     * )
     * }</pre>
     *
     * <p>the factory's route is only known once it runs, so a command built this way
     * requires the drivetrain alone and schedules its hook commands on their own; they end
     * when the route ends, and a {@code runOnFailure} recovery outlives it. A hook that
     * requires a subsystem this command holds is skipped with a console line.
     *
     * @param driveSubsystem the subsystem to require (for WPILib command scheduling)
     * @param poseGetter     returns the robot's current field-frame pose each tick
     * @param poseSetter     resets the robot's pose estimator (called once at auto start)
     * @param velocityRunner applies a robot-frame {@link ChassisSpeeds} command
     * @param autoFactory    builds the {@link TempoAuto} when the command initializes
     */
    public RouteCommand(
            Object driveSubsystem,
            Supplier<Pose2d> poseGetter,
            Consumer<Pose2d> poseSetter,
            Consumer<ChassisSpeeds> velocityRunner,
            Supplier<TempoAuto> autoFactory) {
        this(driveSubsystem, poseGetter, poseSetter, velocityRunner, autoFactory,
                ResetPolicy.AUTHORED);
    }

    /** create an occurrence with an explicit localization override. */
    public RouteCommand(
            Object driveSubsystem,
            Supplier<Pose2d> poseGetter,
            Consumer<Pose2d> poseSetter,
            Consumer<ChassisSpeeds> velocityRunner,
            Supplier<TempoAuto> autoFactory,
            ResetPolicy resetPolicy) {
        // the robot clock AdvantageKit replays (RobotController.getTime), as Setlist's
        this(driveSubsystem, poseGetter, poseSetter, velocityRunner, autoFactory, resetPolicy,
                Timer::getTimestamp, SchedulerPort.REAL);
    }

    RouteCommand(
            Object driveSubsystem,
            Supplier<Pose2d> poseGetter,
            Consumer<Pose2d> poseSetter,
            Consumer<ChassisSpeeds> velocityRunner,
            Supplier<TempoAuto> autoFactory,
            ResetPolicy resetPolicy,
            DoubleSupplier nowSSource,
            SchedulerPort scheduler) {
        com.tempo.internal.WpilibVersionGuard.require();
        this.poseGetter = Objects.requireNonNull(poseGetter, "poseGetter");
        this.poseSetter = Objects.requireNonNull(poseSetter, "poseSetter");
        this.velocityRunner = DriveOutput.wrap(velocityRunner);
        this.autoFactory = Objects.requireNonNull(autoFactory, "autoFactory");
        this.resetPolicy = Objects.requireNonNull(resetPolicy, "resetPolicy");
        this.nowSSource = Objects.requireNonNull(nowSSource, "nowSSource");
        this.scheduler = Objects.requireNonNull(scheduler, "scheduler");
        this.driveSubsystem = Objects.requireNonNull(driveSubsystem, "driveSubsystem");
        setName("TempoCommand");
        addRequirements(driveSubsystem);
    }

    /**
     * run the route's hooks as part of this command and require the subsystems of every one
     * of them, so the scheduler and any group this command joins treat them as its own.
     */
    RouteCommand requireHooks(List<Lifecycle> hooks) {
        inlineHooks = true;
        for (Lifecycle hook : hooks) {
            addRequirements(hook.getRequirements());
        }
        return this;
    }

    /**
     * run as a step of {@code run}: count {@code Condition.matchTime} from the moment
     * that auto started, hand recoveries that outlive this route to it, and when the route
     * ends report whether its last leg ends on a static heading and the arrival tolerance
     * that leg accepts, null where it keeps the configured default.
     */
    RouteCommand inRun(AutoRun run, boolean staticExitHeading, Double exitTranslationToleranceM,
            Double exitRotationToleranceRad) {
        this.sharedRun = Objects.requireNonNull(run, "run");
        this.staticExitHeading = staticExitHeading;
        this.exitTranslationToleranceM = exitTranslationToleranceM;
        this.exitRotationToleranceRad = exitRotationToleranceRad;
        return this;
    }

    /** log nothing and print no route line: a route the warm-up drives for itself. */
    RouteCommand quiet() {
        this.quiet = true;
        return this;
    }

    /** whether this route logs: false for a route the warm-up drives for itself. */
    boolean logs() {
        return !quiet;
    }

    /** this route is step {@code step} of its auto, counting from 0, for the logged state. */
    void step(int step) {
        this.step = step;
    }

    /** the name of the auto this route runs in: its run's, else its own. */
    private String autoName() {
        String name = sharedRun != null ? sharedRun.autoName() : null;
        return name != null ? name : getName();
    }

    /**
     * how the next run treats odometry: a Setlist route step decides as its drive starts
     * whether it is the first route of its auto to start.
     */
    void resetPolicy(ResetPolicy policy) {
        resetPolicy = Objects.requireNonNull(policy, "policy");
    }

    ResetPolicy resetPolicy() {
        return resetPolicy;
    }

    /** the scheduler this command asks about itself and schedules through. */
    SchedulerPort schedulerPort() {
        return scheduler;
    }

    /**
     * call {@code listener} each time a leg of a run fails: the stall-or-deadline watchdog
     * fires, the core fires a leg's fail case, or a leg is skipped or ends outside its
     * arrival tolerance.
     */
    void onLegFailure(Runnable listener) {
        legFailureListener = listener;
    }

    /** a start or an end the core decided for a command another step runs. */
    interface StepHookSink {
        void fired(Lifecycle command, boolean end);
    }

    // the commands a Setlist run's step runs itself, and where their starts and ends go.
    private java.util.Set<Lifecycle> stepOwned = java.util.Set.of();
    private StepHookSink stepSink;

    /**
     * hand the core's starts and ends of {@code owned}, a Setlist run's own state triggers and
     * runWhile commands, to {@code sink}: the run's step runs them across its connecting drive
     * and its route.
     */
    RouteCommand stepHooks(java.util.Set<Lifecycle> owned, StepHookSink sink) {
        stepOwned = owned;
        stepSink = sink;
        return this;
    }

    /** whether {@code command} runs as one of this route's hooks, here or in its run. */
    boolean runsHook(Lifecycle command) {
        return hookRunning(command);
    }

    /** the running hook of this route that refuses to give way to {@code incoming}, or null. */
    Lifecycle hookBlockerFor(Lifecycle incoming) {
        return inlineHooks ? hookBlocker(incoming) : null;
    }

    /** interrupt this route's hooks that are {@code incoming} or share a subsystem with it. */
    void claimHooksFor(Lifecycle incoming) {
        if (inlineHooks) {
            claimHooks(incoming);
        }
    }

    /**
     * the runtime-frame start of the route this command will run next, building its
     * runtime ahead of {@link #initialize()} when none is waiting. The next initialize adopts
     * that runtime. Null while a build is in flight in the robot planning mode: the urgent helper
     * builds it, and the caller asks again on a later loop.
     */
    CorePose upcomingStart() {
        startCallback = null;
        try {
            return readUpcomingStart();
        } catch (RuntimeException failure) {
            if (startCallback == null) throw failure;
            keepStartFailure(failure);
            return null;
        }
    }

    /**
     * {@link #upcomingStart()}, asked ahead of this route's turn: a team callback that throws
     * answers null, and the join asks again when the route's turn comes.
     */
    CorePose upcomingStartAhead() {
        startCallback = null;
        try {
            return readUpcomingStart();
        } catch (RuntimeException failure) {
            if (startCallback == null) throw failure;
            startCallback = null;
            return null;
        }
    }

    private CorePose readUpcomingStart() {
        if (!readyToStart()) {
            return null;
        }
        if (warmedAuto == null) {
            // the replay planning mode, where a loop waits for what it needs: the runtime is
            // built here.
            warmedAuto = autoFactory.get();
            warmPlanned = false;
            if (warmedAuto.coordination().awaitsLiveStart()) {
                warmedLiveStart = livePose();
                warmedAuto.coordination().startFrom(warmedLiveStart);
            }
        }
        return warmedAuto.coordination().runtimeStartPose();
    }

    /**
     * the robot's pose for a Setlist join deciding this route's start. A pose callback that
     * throws fails the start: this answers null and {@link #startFailed()} true.
     */
    CorePose joinPose() {
        startCallback = POSE_CALLBACK;
        Pose2d pose;
        try {
            pose = poseGetter.get();
        } catch (RuntimeException failure) {
            keepStartFailure(failure);
            return null;
        }
        startCallback = null;
        return toTempo(pose);
    }

    /**
     * keep {@code failure}, which the team callback in {@link #startCallback} threw, for this
     * route's start, which fails the drive, and let go of what was made for that start.
     */
    private void keepStartFailure(RuntimeException failure) {
        String callback = startCallback;
        startCallback = null;
        TempoAuto made = startingRun ? auto : failedStart;
        startingRun = false;
        failedStart = null;
        Lifecycle recovery = made != null ? made.coordination().firstLegRecovery()
            : warmedAuto != null ? warmedAuto.coordination().firstLegRecovery()
            : startFailureRecovery;
        discardUpcoming();
        if (made != null) {
            made.close();
        }
        startFailure = failure;
        failedCallback = callback;
        startFailureRecovery = recovery;
    }

    /**
     * collect the build this command started, and say whether a start can go ahead now: false
     * while a build is in flight in the robot planning mode, which then moves to the urgent
     * helper, and true once {@link #warmedAuto} holds a runtime the start can adopt. A runtime
     * built ahead of the start is adopted only for the live alliance, the same game pack and
     * the same serialized route; any other is closed. Where nothing is left to adopt, the urgent
     * helper builds the runtime when the loop does not wait, and the loop builds it in the
     * replay planning mode.
     */
    private boolean readyToStart() {
        if (startFailure != null) {
            // the start's runtime could not be built; the drive fails as it starts.
            return false;
        }
        while (build != null) {
            RouteBuild.Warmed result;
            if (build.landed()) {
                result = build.take();
            } else if (waitsForBuilds()) {
                result = build.join();
            } else {
                build.hurry();
                return false;
            }
            if (land(result)) {
                break;
            }
            if (Lifecycle.stoppedForLoop(result.failure())) {
                makeRuntimeForStart();
                return false;
            }
            // the start builds its runtime once more on the urgent helper, and a second miss
            // fails the drive (failStart), never the loop.
            if (!missedStartBuild(result.failure())) {
                return false;
            }
            rebuildForStart();
            return false;
        }
        if (warmedAuto != null) {
            boolean replan = !adoptable(warmedAuto, true);
            if (replan) {
                // a limit, tolerance, gap or the game pack changed after the warm-up and before
                // the start, too late for the warm-up's debounce: the run starts on the new
                // values.
                TempoConsole.err(
                    "[Tempo] limits changed since the auto was prepared; preparing it again");
                settlingConfig = null;
            }
            if (replan || !warmedAuto.warmConsistent()) {
                TempoAuto stale = warmedAuto;
                boolean builtForStart = warmedForStart;
                warmedAuto = null;
                warmPlanned = false;
                warmedForStart = false;
                if (builtForStart) {
                    startFailureRecovery = stale.coordination().firstLegRecovery();
                }
                stale.close();
                // a runtime the start itself asked for that no longer fits is a miss: the second
                // fails the drive.
                if (builtForStart) {
                    if (!missedStartBuild(new StartRejected())) {
                        return false;
                    }
                    rebuildForStart();
                    return false;
                }
            }
        }
        // a route that reads a supplied target as it starts has its runtime readied by the
        // start itself (prepareLiveStart), from what it reads on the loop.
        if (warmedAuto == null && !waitsForBuilds() && (!readsTargetsAtStart || livePrepared)) {
            // the loop never builds a route: the urgent helper does, and the start goes ahead on
            // the first loop after it lands.
            buildForStart();
            return false;
        }
        return true;
    }

    /**
     * whether this route's start found its runtime could not be built: a Setlist join starts the
     * route, which fails the drive as it starts.
     */
    boolean startFailed() {
        return startFailure != null;
    }

    /**
     * count a start build that failed, or landed and could not be adopted. The first is built
     * again; the second is the start's own failure, which fails the drive. Returns whether the
     * start builds again.
     */
    private boolean missedStartBuild(Throwable why) {
        startMisses++;
        if (startMisses < 2) {
            return true;
        }
        startFailure = why;
        return false;
    }

    /**
     * build the start's runtime again on the urgent helper. A route that reads its targets as it
     * starts reads them again on the loop first (prepareLiveStart), so the runtime it builds is
     * built on the active pack from what it read.
     */
    private void rebuildForStart() {
        if (readsTargetsAtStart) {
            livePrepared = false;
            return;
        }
        buildForStart();
    }

    /** build the runtime the start under way runs on the urgent helper. */
    private void buildForStart() {
        build = RouteBuild.urgent(autoFactory, liveAlliance(), resetPolicy,
            buildLiveStart = liveStart());
        buildForStart = true;
    }

    /**
     * the helper stopped at a team command of this route the loop has not read. The loop makes
     * the runtime here, which reads this route's own commands on this tick, and the urgent
     * helper builds it.
     */
    private void makeRuntimeForStart() {
        CorePose live = liveStart();
        com.tempo.Alliance alliance = liveAlliance();
        TempoAuto fresh;
        try {
            fresh = autoFactory.get();
        } catch (RuntimeException failure) {
            startFailure = failure;
            return;
        }
        fresh.coordination().presetRuntimeAlliance(alliance);
        if (live != null && fresh.coordination().awaitsLiveStart()) {
            fresh.coordination().startFrom(live);
        }
        buildLiveStart = live;
        build = RouteBuild.urgent(fresh, autoFactory, alliance, resetPolicy);
        buildForStart = true;
    }

    // held here: the live config keeps this weakly, for as long as this command lasts
    private final com.tempo.internal.LiveConfig.WarmedRoute warmedComparison =
        new WarmedComparison();

    /** reads on the loop what a helper prepares this route from under a new config. */
    private final class WarmedComparison implements com.tempo.internal.LiveConfig.WarmedRoute {
        @Override public Runnable comparison() {
            Supplier<com.tempo.internal.RouteKey> key = routeKey;
            if (key == null || readsTargetsAtStart) {
                return null;
            }
            TempoAuto warmed = warmedAuto;
            return new CompareWarmed(warmed == null ? null : warmed.coordination(), key);
        }
    }

    /**
     * on a helper thread, under a config being built: read the route that config builds, and
     * compare a warmed runtime with it, so what the loop compares is kept.
     */
    private record CompareWarmed(com.tempo.internal.AutoCoordination built,
            Supplier<com.tempo.internal.RouteKey> key) implements Runnable {
        @Override public void run() {
            com.tempo.internal.RouteKey now = key.get();
            if (now != null && built != null) {
                built.builds(now);
            }
        }
    }

    // the comparison a helper is making, and the runtime and config it compares
    private Background.Task<Boolean> comparing;
    private TempoAuto comparingWarmed;
    private com.tempo.config.TempoConfig comparingUnder;

    private void forgetComparison() {
        comparing = null;
        comparingWarmed = null;
        comparingUnder = null;
    }

    /** the route's key under the active config where nothing has to be written to read it. */
    private com.tempo.internal.RouteKey keyIfMade() {
        return routeKey instanceof com.tempo.internal.RouteKeys keys
            ? keys.ifMade() : routeKey.get();
    }

    /** whether the route has a key: false for one a run writes as it starts. */
    private boolean routeIsKeyed() {
        return !(routeKey instanceof com.tempo.internal.RouteKeys keys) || keys.keyed();
    }

    /**
     * whether a disabled loop can ask {@link #adoptable} without serializing a route. Where a
     * runtime was built under another config and nothing has compared the two, the urgent
     * helper does, and a later loop answers. A comparison the helper could not finish is made
     * by the caller, which reports why.
     */
    private boolean comparedOffLoop(TempoAuto warmed) {
        com.tempo.internal.AutoCoordination built = warmed.coordination();
        com.tempo.config.TempoConfig current = currentConfig();
        if (routeKey == null || readsTargetsAtStart || current == null || waitsForBuilds()
                || built.builtConfig() == current
                || built.builtPack() != com.tempo.Tempo.pack() || !routeIsKeyed()) {
            return true;
        }
        com.tempo.internal.RouteKey now = keyIfMade();
        if (now != null && built.comparesNow(now)) {
            forgetComparison();
            return true;
        }
        if (comparing != null && comparingWarmed == warmed && comparingUnder == current) {
            if (!comparing.isDone()) {
                return false;
            }
            forgetComparison();
            return true;
        }
        comparingWarmed = warmed;
        comparingUnder = current;
        comparing = Background.submitUrgent(
            new CompareOffLoop(built, routeKey, com.tempo.internal.BuildInputs.capture()));
        return false;
    }

    /** a comparison the urgent helper makes, a named class so the loop links no lambda. */
    private record CompareOffLoop(com.tempo.internal.AutoCoordination built,
            Supplier<com.tempo.internal.RouteKey> key, com.tempo.internal.BuildInputs inputs)
            implements Supplier<Boolean> {
        @Override public Boolean get() {
            return inputs.run(this::compare);
        }

        private Boolean compare() {
            com.tempo.internal.RouteKey now = key.get();
            return now == null || built.builds(now);
        }
    }

    /**
     * whether a start can adopt {@code warmed}, a runtime built ahead of it: built on the active
     * game pack, under the background planning the active config states, from the route the
     * factory would build now. A command built through
     * the public constructors has no route to compare; its runtime is compared by
     * the planning values of the config it was built under.
     */
    private boolean adoptable(TempoAuto warmed) {
        return adoptable(warmed, false);
    }

    /**
     * {@link #adoptable(TempoAuto)}, for a run starting now when {@code starting}. A robot loop
     * never holds a start for a comparison or serializes a route for one: a runtime nothing has
     * compared with the active config yet starts as built, and the new values reach the next
     * route built.
     */
    private boolean adoptable(TempoAuto warmed, boolean starting) {
        com.tempo.internal.AutoCoordination built = warmed.coordination();
        boolean ready = com.tempo.Tempo.isReady();
        if (built.builtPack() != (ready ? com.tempo.Tempo.pack() : null)) {
            return false;
        }
        // the route compared leaves out the planning mode, which a stated background
        // planning setting decides.
        if (!com.tempo.internal.PlanningSettings.adopts(
                com.tempo.internal.PlanningSettings.stated(built.builtConfig()),
                com.tempo.internal.PlanningSettings.stated(currentConfig()))) {
            return false;
        }
        // a route that reads its targets as it starts is written from what it read, so it
        // is compared by the config it was built under.
        if (routeKey == null || !ready || readsTargetsAtStart) {
            return com.tempo.internal.LiveConfig.sameRouteInputs(
                built.builtConfig(), currentConfig());
        }
        if (starting && !waitsForBuilds() && routeIsKeyed()) {
            com.tempo.internal.RouteKey made = keyIfMade();
            if (made == null || !built.comparesNow(made)) {
                return true;
            }
            return built.builds(made);
        }
        com.tempo.internal.RouteKey now = routeKey.get();
        if (now == null) {
            // a route with no start pose is written only as a run names the robot's pose;
            // the start compares that pose itself (prepareLiveStart).
            return com.tempo.internal.LiveConfig.sameRouteInputs(
                built.builtConfig(), currentConfig());
        }
        return built.builds(now);
    }

    /**
     * compare a runtime built ahead of a run with what {@code key} says the factory builds under
     * the active config, before a start adopts it.
     */
    RouteCommand routeKey(Supplier<com.tempo.internal.RouteKey> key) {
        routeKey = Objects.requireNonNull(key, "key");
        return this;
    }

    /**
     * build the runtime of the next run on the background helper, with no plans, when nothing
     * is built or being built for it: a registered auto's routes as Tempo is configured, so a
     * start nobody warmed adopts a runtime instead of waiting for one. Only where the loop does
     * not wait for builds, since a replay loop builds what it needs as it starts.
     */
    void prebuild() {
        // a route that starts at the robot's pose or reads its targets as it starts is built as
        // it starts, from what the loop reads then.
        if (running || build != null || warmedAuto != null || waitsForBuilds()
                || startsAtLivePose || readsTargetsAtStart || !com.tempo.Tempo.isReady()) {
            return;
        }
        // with team commands still to read, the warm-up or the start builds this runtime
        if (!Lifecycle.readNewInputsOnLoop()) {
            return;
        }
        build = RouteBuild.unplanned(autoFactory, liveAlliance(), resetPolicy);
    }

    /**
     * take in a build that landed: its runtime becomes the warmed one. A failure closes what
     * the build made, is said once, and returns false.
     */
    private boolean land(RouteBuild.Warmed result) {
        boolean forStart = buildForStart;
        // a runtime built with no plans asks for them on the next warm-up, without the pause
        // between attempts that did ask.
        boolean unplanned = build != null && !build.asksForPlans();
        build = null;
        warmLanded = false;
        buildForStart = false;
        warmAttemptEndedNs = unplanned
            ? System.nanoTime() - 1_000_000_000L : System.nanoTime();
        if (result.failure() != null) {
            if (result.auto() != null) {
                startFailureRecovery = result.auto().coordination().firstLegRecovery();
                result.auto().close();
            }
            warmedAuto = null;
            warmPlanned = false;
            String text = result.failure().toString();
            // a freeze left to the loop is no failure of the route: a later warm-up asks again
            if (Lifecycle.stoppedForLoop(result.failure())) {
                warmFailure = text;
                return false;
            }
            if (!text.equals(warmFailure)) {
                warmFailure = text;
                TempoConsole.err("[Tempo] warm-up of a route failed: " + text);
            }
            return false;
        }
        warmFailure = null;
        if (result.auto() != null) {
            warmedAuto = result.auto();
            if (!quiet) {
                com.tempo.internal.LiveConfig.track(warmedComparison);
            }
            warmedLiveStart = buildLiveStart;
            warmPlanned = result.planned();
            warmedForStart = forStart;
            noRouteCheckDue = !result.planned();
        }
        return true;
    }

    /**
     * print, once each, the warmed runtime's plans that found no route
     * ({@code tests/fixtures/api/noRouteWarning.json}).
     */
    private void reportNoRoute() {
        if (warmedAuto == null) {
            return;
        }
        for (String line : warmedAuto.coordination().noRouteLines(autoName())) {
            TempoConsole.err(line);
        }
    }

    /** whether the route {@link #upcomingStart()} prepared runs mirrored. */
    boolean upcomingFlipped() {
        return warmedAuto != null && warmedAuto.isFlipped();
    }

    /**
     * have every runtime this command builds end moving into the next drive the flow request
     * {@code request} answers as the runtime is built ({@code TempoAuto}'s flow request).
     */
    void flowInto(Supplier<com.tempo.internal.ComposerAccess.FlowRequest> request) {
        Supplier<TempoAuto> build = autoFactory;
        autoFactory = () -> {
            TempoAuto runtime = build.get();
            runtime.coordination().flowRequest(request);
            return runtime;
        };
    }

    /** start the next run from the motion {@code entry} names, or at rest where it is null. */
    void flowEntry(double[] entry) {
        flowEntry = entry;
    }

    /**
     * what the latest run left the robot doing as it ended moving into the next drive, or null
     * where it ended at rest.
     */
    double[] flowLeft() {
        return flowLeft;
    }

    /**
     * where the running route's last plan hands the robot to the next drive, x, y, heading,
     * vx, vy and turn rate in the runtime frame, or null.
     */
    double[] plannedExit() {
        if (auto == null || routeDone) {
            return null;
        }
        return auto.coordination().plannedExit();
    }

    /**
     * have the runtime the next run starts on plan its first leg ahead from {@code state},
     * where the drive before it plans to hand the robot over. False while that runtime is
     * still being built, so a later loop asks again.
     */
    boolean expectEntry(double[] state) {
        if (running || startsAtLivePose || readsTargetsAtStart) {
            return false;
        }
        if (upcomingStartAhead() == null || warmedAuto == null) {
            return false;
        }
        boolean asked = warmedAuto.coordination().expectEntry(state);
        if (asked) {
            expectedEntry = state.clone();
        }
        return asked;
    }

    /** the handoff the latest plan made ahead was asked from, or null. */
    double[] expectedEntryForTesting() {
        return expectedEntry;
    }

    /** close a runtime built ahead of a run that will not come, releasing its handle. */
    void discardUpcoming() {
        startFailure = null;
        startFailureRecovery = null;
        failedCallback = null;
        braking = false;
        joinHolding = false;
        buildForStart = false;
        warmedForStart = false;
        if (build != null) {
            // queued work never runs; running work closes what it built on its own thread.
            RouteBuild dropped = build;
            build = null;
            dropped.discard();
        }
        if (warmedAuto != null) {
            TempoAuto discarded = warmedAuto;
            warmedAuto = null;
            discarded.close();
        }
    }

    // a leg's acceleration limit lowers the drivetrain's Speed.FULL and never raises it,
    // as the core plans it; a drive that gives no FULL lowers nothing
    private static double fullAcceleration(com.tempo.config.TempoConfig config, double leg) {
        try {
            return Math.min(leg, com.tempo.Speed.FULL.of(config).maxAccelerationMps2());
        } catch (IllegalArgumentException | IllegalStateException noFull) {
            return leg;
        }
    }

    RouteCommand holdLimits(Supplier<com.tempo.TrajectoryConstraints> constraints,
            DoubleSupplier trackWidth) {
        holdConstraints = constraints;
        holdTrackWidth = trackWidth;
        return this;
    }

    /** Release the drivetrain with a zero command when a pending step ends. */
    void stopOutput() {
        braking = false;
        velocityRunner.accept(new ChassisSpeeds());
    }

    /** Slow the chassis within the upcoming leg's limits while its runtime builds. */
    void holdAtRest() {
        holdAtRest(null);
    }

    /**
     * {@link #holdAtRest()}, from {@code flow} (field vx, vy and turn rate) where nothing
     * measured or sent gives the chassis's motion. Returns the field vx, vy and turn rate
     * it commanded.
     */
    private double[] holdAtRest(double[] flow) {
        if (!braking) {
            java.util.Arrays.fill(brakeHistory, Double.NaN);
            braking = true;
        }
        ChassisSpeeds measured = velocityRunner.last();
        if (measured == null && measuredSpeeds != null) {
            startCallback = "measured speeds callback";
            measured = measuredSpeeds.get();
            startCallback = null;
        }
        if (measured != null && (!Double.isFinite(measured.vxMetersPerSecond)
                || !Double.isFinite(measured.vyMetersPerSecond)
                || !Double.isFinite(measured.omegaRadiansPerSecond))) {
            measured = null;
        }
        startCallback = POSE_CALLBACK;
        Pose2d pose = poseGetter.get();
        startCallback = null;
        CoreSpeeds motion = measured != null ? CoreSpeeds.of(measured)
            : robotRelative(flow, pose == null ? Double.NaN : pose.getRotation().getRadians());
        com.tempo.config.TempoConfig config = com.tempo.Tempo.config();
        com.tempo.TrajectoryConstraints constraints = holdConstraints.get();
        double alpha = com.tempo.internal.AngularDefaults.accelerationRadps2(config);
        if (constraints.maxAngularAccelerationRadS2() > 0.0) {
            // the leg's limit and the stated cap, each within the drivetrain's ceiling; the cap
            // routes run under already is
            double leg = Math.min(constraints.maxAngularAccelerationRadS2(),
                com.tempo.internal.ConfigHandle.of(config).angularCeilings()[1]);
            double stated = config.maxAngularAccelerationRadps2();
            alpha = stated > 0.0 && Double.isFinite(stated) ? Math.min(alpha, leg) : leg;
        }
        double trackWidth = holdTrackWidth.getAsDouble();
        boolean mecanum = trackWidth == 0.0 && config.drivetrainType()
            == com.tempo.config.TempoConfig.DrivetrainType.MECANUM;
        if (trackWidth > 0.0) alpha = 0.0;
        double[] limits = {fullAcceleration(config, constraints.maxAccelerationMps2()), alpha,
            mecanum ? (config.mecanum() == null ? 0.8 : config.mecanum().strafeEfficiency()) : 0.0,
            mecanum ? com.tempo.internal.AngularDefaults.driveRadiusM(config) : 0.0,
            trackWidth};
        if (com.tempo.internal.TempoNative.INSTANCE.tempo_brake_output_v1(
                nowSSource.getAsDouble(), pose == null ? Double.NaN : pose.getRotation().getRadians(),
                new double[] {motion.vxMps(), motion.vyMps(), motion.omegaRadPs()},
                limits, brakeHistory, brakeOutput) < 0) {
            throw new IllegalStateException(com.tempo.internal.TempoNative.INSTANCE.tempo_last_error());
        }
        startCallback = "drive output callback";
        velocityRunner.accept(new ChassisSpeeds(brakeOutput[0], brakeOutput[1], brakeOutput[2]));
        startCallback = null;
        if (pose == null || !Double.isFinite(pose.getRotation().getRadians())) {
            return new double[] {0.0, 0.0, 0.0};
        }
        double heading = pose.getRotation().getRadians();
        double cos = Math.cos(heading);
        double sin = Math.sin(heading);
        return new double[] {brakeOutput[0] * cos - brakeOutput[1] * sin,
            brakeOutput[0] * sin + brakeOutput[1] * cos, brakeOutput[2]};
    }

    /** {@code flow}'s field motion robot-relative at {@code headingRad}; rest for none. */
    private static CoreSpeeds robotRelative(double[] flow, double headingRad) {
        if (flow == null || !Double.isFinite(headingRad) || !Double.isFinite(flow[0])
                || !Double.isFinite(flow[1]) || !Double.isFinite(flow[2])) {
            return CoreSpeeds.ZERO;
        }
        double cos = Math.cos(headingRad);
        double sin = Math.sin(headingRad);
        return new CoreSpeeds(flow[0] * cos + flow[1] * sin, -flow[0] * sin + flow[1] * cos,
            flow[2]);
    }

    /**
     * slow to rest while a Setlist join waits for this route's runtime, saying once, as a
     * pending start does, when the join has held for {@link #START_HELD_SAY_NS}.
     */
    void holdAtRestForStart() {
        holdAtRestForStart(null);
    }

    /**
     * {@link #holdAtRestForStart()}, from the motion {@code flow} names (field vx, vy and turn
     * rate) where the route before ended moving into this one and nothing measured or sent
     * gives the chassis's motion. Returns the field vx, vy and turn rate it commanded.
     */
    double[] holdAtRestForStart(double[] flow) {
        startCallback = null;
        double[] braked;
        try {
            braked = holdAtRest(flow);
        } catch (RuntimeException failure) {
            if (startCallback == null) startCallback = HOLD_AT_REST;
            keepStartFailure(failure);
            return new double[] {0.0, 0.0, 0.0};
        }
        long now = System.nanoTime();
        if (!joinHolding) {
            joinHolding = true;
            startHeldSinceNs = now;
            startHeldSaid = false;
        }
        sayIfHeldLong(now);
        return braked;
    }

    /** print {@link #START_HELD} once a start has held for {@link #START_HELD_SAY_NS}. */
    private void sayIfHeldLong(long now) {
        if (!startHeldSaid && now - startHeldSinceNs >= START_HELD_SAY_NS) {
            startHeldSaid = true;
            TempoConsole.err(START_HELD);
        }
    }

    /**
     * the run of the auto this route belongs to has started: a build still in flight for it
     * moves to the urgent helper.
     */
    void hurryBuild() {
        if (build != null && !build.landed()) {
            build.hurry();
        }
    }

    /** the reference pose the route is tracking now, or null when it is not driving. */
    CorePose referenceNow() {
        return auto == null || routeDone ? null
            : auto.coordination().expectedPose(nowSSource.getAsDouble() - startTimeS);
    }

    /**
     * runtime for the current run, or {@code null} before the run starts: before
     * {@link #initialize()}, and on a robot until the build a warm-up started for it lands.
     * after {@link #end(boolean)} releases the core handle, the runtime remains readable
     * from its final snapshot for post-match reporting.
     *
     * <p><strong>Observability only.</strong> Reading state ({@code phase()},
     * {@code progress(nowS)}, {@code expectedPose(nowS)}, {@code wedged()},
     * {@code plannedPath()}) is supported. The command owns ticks and lifecycle changes;
     * callers must not drive or mutate this runtime.
     *
     * <p>available through the public {@code TempoCommand} facade.
     */
    public TempoAuto auto() {
        return auto;
    }

    /**
     * how long the whole first {@code execute()} of this run took, in microseconds, or empty
     * before that tick has happened.
     *
     * <p>the number the {@code [Tempo] first tick} console line prints, available to a CI
     * gate without scraping stdout.
     */
    public java.util.OptionalDouble firstTickMicros() {
        return Double.isNaN(firstTickUs)
                ? java.util.OptionalDouble.empty()
                : java.util.OptionalDouble.of(firstTickUs);
    }

    /**
     * how long the whole of {@link #initialize()} took, in microseconds, or empty until it
     * has finished.
     *
     * <p>WPILib runs {@code initialize()} inline inside {@code CommandScheduler.schedule()},
     * so this is CPU charged to the schedule call, not to a tick: add it to
     * {@link #firstTickMicros()} for enable-to-motion rather than timing a wall clock
     * across the two, since a whole idle loop period sits between them.
     */
    public java.util.OptionalDouble initMicros() {
        return Double.isNaN(initUs)
                ? java.util.OptionalDouble.empty()
                : java.util.OptionalDouble.of(initUs);
    }

    /**
     * how much of {@link #initMicros()} was the team's own pose-reset callback, in
     * microseconds; empty until {@code initialize()} has finished, and zero on a run that
     * did not reset odometry.
     *
     * <p>Reported separately to distinguish robot-code reset time from Tempo's startup work.
     */
    public java.util.OptionalDouble poseResetMicros() {
        return Double.isNaN(poseResetUs)
                ? java.util.OptionalDouble.empty()
                : java.util.OptionalDouble.of(poseResetUs);
    }

    /**
     * what the run's first leg drove, in the words the {@code [Tempo] first tick} console line
     * prints: {@code warm-adopted plan} where the core drove the warm-up's plan, or
     * {@code live plan (...)} naming why it planned from the robot's pose instead (no warmed
     * plan, start offset beyond tolerance, clearance check failed, heading beyond tolerance,
     * or a plan that did not fit the robot's motion). Until the core has decided, the first
     * tick's {@code live plan}, {@code plan pending} or {@code no plan}. Empty until the first
     * tick has run. This accessor exists so a logging framework can record the whole console
     * line's facts without scraping stdout.
     */
    public java.util.Optional<String> planSource() {
        if (planSourceLabel != null && auto != null) {
            String decided =
                com.tempo.internal.FirstPlanSources.label(auto.coordination().firstPlanSource());
            if (decided != null) {
                planSourceLabel = decided;
            }
        }
        return java.util.Optional.ofNullable(planSourceLabel);
    }

    /**
     * Build the runtime and its plans while disabled. Does nothing when already warm
     * and the alliance has not changed, or while running, whether scheduled or inside
     * a larger command. Only a routine that drives from its authored start
     * plans its first leg here; a first leg from the live pose cannot be precomputed. Every
     * later leg whose start the route fixes is planned too, so a run driven as authored plans
     * none of them ({@link #warmProgress()}).
     *
     * <p>the runtime is built, and its plan made, on a helper thread; a call only starts that
     * work, or takes in what it finished, so the loop that calls it pays a field read and at most
     * a hand-off. The alliance the runtime resolves its frame against is read here, on the loop.
     * The first {@code initialize()} after the work finished adopts the runtime. One that comes
     * sooner never waits for it on a robot: the build moves to the urgent helper and the run
     * starts on the first loop after it lands. Where the loop waits for the work it needs
     * ({@link Background#loopWaits()}), it waits, as a replay tick waits for each plan, and so
     * does this warm-up: it builds and plans on the calling loop.
     */
    @Override
    public void warmup() {
        // a live run holds its own runtime; one built now would wait behind it.
        if (running || scheduler.isScheduled(this)) {
            return;
        }
        com.tempo.internal.LoopPriority.checkOnce();
        WarmSelection.warming(this, dropWarmupCallback);
        com.tempo.internal.LiveConfig.poll(nowSSource.getAsDouble());
        warmupHere();
        RouteLog.prePlan(getName(), this);
    }

    /**
     * {@link #warmup()} without counting as a command robot code warms ({@link WarmSelection}):
     * a Setlist's warm-up of its own routes, and the warm-up's throwaway routes.
     */
    void warmupHere() {
        if (running || scheduler.isScheduled(this) || readsTargetsAtStart) {
            return;
        }
        // where the loop waits for what it needs, the warm-up builds and plans on this loop.
        boolean waits = waitsForBuilds();
        if (build != null) {
            if (build.landed()) {
                land(build.take());
            } else if (waits) {
                land(build.settle());
            } else {
                // a build ahead of the run with no plans, a registered auto's, asks for them
                // now, so they land with the runtime rather than a loop after it.
                build.askForPlans();
                return;
            }
        }
        if (warmedAuto == null && warmFailure != null && !warmRetryDue()) {
            return;
        }
        if (warmedAuto != null && planningSettled(warmedAuto)) {
            // a limit, tolerance or gap changed while disabled and has held: plan again with it.
            TempoConsole.err("[Tempo] limits changed while disabled; preparing the auto again");
            discardWarmed();
        }
        if (warmedAuto != null) {
            if (warmedAuto.warmConsistent()) {
                // a first plan that found no route never counts as planned, so it is read as
                // each attempt that leaves the runtime unplanned lands
                if (noRouteCheckDue && !planningAheadOfStart) {
                    noRouteCheckDue = false;
                    reportNoRoute();
                }
                // a runtime whose junctions a worker is still negotiating takes its plans on a
                // later warmup; a warmed one needs nothing
                if (!warmPlanned && warmRetryDue()) {
                    TempoAuto target = warmedAuto;
                    warmedAuto = null;
                    buildLiveStart = warmedLiveStart;
                    build = RouteBuild.plan(target, autoFactory, liveAlliance(), resetPolicy);
                    if (waits) {
                        land(build.settle());
                    }
                    return;
                }
                // a route that may start its run and keeps the robot's own pose has its first
                // leg planned from where the robot rests too, whether or not its authored
                // start has a route: on every loop this command holds the runtime, which a
                // helper asking again for the authored plan holds meanwhile. Where the loop
                // waits for its plans the core plans nothing from the pose, and a runtime with
                // no first plan would plan in place.
                if (warmedAuto != poseWarmFor || resetPolicy != poseWarmPolicy) {
                    poseWarmFor = warmedAuto;
                    poseWarmPolicy = resetPolicy;
                    poseWarm = warmsFromLivePose(resetPolicy, warmedAuto);
                }
                if (poseWarm && (warmPlanned || !waits) && !planningAheadOfStart
                        && warmedAuto.coordination().poseDue()) {
                    // a getter with no pose to give yet plans nothing from it
                    Pose2d reported = poseGetter.get();
                    if (reported != null) {
                        warmedAuto.coordination().warmFromStep(reported.getX(), reported.getY(),
                            reported.getRotation().getRadians(), nowSSource.getAsDouble());
                    }
                }
                if (warmPlanned) {
                    // a later leg that starts from where the leg before it ends is asked for
                    // once that leg's plan lands, which reading the progress takes in
                    boolean landed = warmedAuto.coordination().warmProgress(warmCounts)
                        && warmCounts[0] == warmCounts[1];
                    // the later legs' plans are read once, as the last one lands; a run
                    // asking ahead of this route's start leaves the read to the next
                    // warm-up of a robot that is disabled again
                    if (landed && !warmLanded) {
                        if (planningAheadOfStart) {
                            noRouteCheckDue = true;
                        } else {
                            reportNoRoute();
                        }
                    }
                    warmLanded = landed;
                }
                return;
            }
            // a rebuild costs seconds on the RIO. Repeated prints with the same
            // alliances mean the consistency check is flapping, which shows up as
            // re-warm churn while disabled.
            TempoConsole.err("[Tempo] warm runtime discarded: resolved alliance changed");
            discardWarmed();
        }
        // with team commands still to read, a later warm-up builds this runtime
        if (!Lifecycle.readNewInputsOnLoop()) {
            return;
        }
        build = RouteBuild.ahead(autoFactory, liveAlliance(), resetPolicy,
            buildLiveStart = liveStart());
        if (waits) {
            land(build.settle());
        }
    }

    /**
     * mark this command's route as one with no start pose, which starts wherever the robot is:
     * every runtime it builds starts from the robot's pose, read on the loop.
     */
    RouteCommand startsAtLivePose(boolean live) {
        startsAtLivePose = live;
        return this;
    }

    /**
     * mark this command's route as one that reads a target from a supplier as each run starts:
     * its runtime is built on the loop as the run starts, and the warm-up builds nothing ahead.
     */
    RouteCommand readsTargetsAtStart(boolean reads) {
        readsTargetsAtStart = reads;
        return this;
    }

    /**
     * read the drivetrain's measured robot-relative speeds from {@code speeds} before each
     * tick and hand them to the route; null reports nothing.
     */
    RouteCommand measuredSpeeds(Supplier<ChassisSpeeds> speeds) {
        measuredSpeeds = speeds;
        return this;
    }

    /** the robot's pose where the route starts at it, else null. */
    private CorePose liveStart() {
        return startsAtLivePose ? livePose() : null;
    }

    private CorePose livePose() {
        startCallback = POSE_CALLBACK;
        Pose2d pose = poseGetter.get();
        startCallback = null;
        return toTempo(pose);
    }

    private static com.tempo.config.TempoConfig currentConfig() {
        return com.tempo.Tempo.isReady() ? com.tempo.Tempo.config() : null;
    }

    /**
     * whether the active config plans differently from the one {@code warmed} was built with,
     * and those planning values have held for {@link com.tempo.internal.LiveConfig#SETTLE_POLLS}
     * polls. A supplier that keeps moving never settles, so the warmed route is not rebuilt on
     * every poll.
     */
    private boolean planningSettled(TempoAuto warmed) {
        // answers on their way into the config have moved, so nothing has held yet
        if (com.tempo.internal.LiveConfig.rebuilding() || !comparedOffLoop(warmed)) {
            return false;
        }
        com.tempo.config.TempoConfig current = currentConfig();
        if (adoptable(warmed)) {
            settlingConfig = null;
            return false;
        }
        long polls = com.tempo.internal.LiveConfig.polls();
        if (settlingConfig == null
                || !com.tempo.internal.LiveConfig.samePlanning(settlingConfig, current)) {
            settlingConfig = current;
            settlingSincePoll = polls;
            return false;
        }
        if (polls - settlingSincePoll < com.tempo.internal.LiveConfig.SETTLE_POLLS) {
            return false;
        }
        settlingConfig = null;
        return true;
    }

    /**
     * the alliance a runtime of this occurrence resolves now, read on the loop for a build to
     * resolve its frame against: what the alliance source answers, or the occurrence's
     * fallback where the answer is neutral, so a build presets the alliance its runtime's
     * consistency check expects.
     */
    private com.tempo.Alliance liveAlliance() {
        startCallback = "alliance callback";
        com.tempo.Alliance live = allianceSource != null ? allianceSource.get()
            : com.tempo.internal.LiveAlliance.read();
        if ((live == null || live == com.tempo.Alliance.NEUTRAL) && allianceFallback != null) {
            com.tempo.Alliance fallback = allianceFallback.get();
            if (fallback != null) {
                startCallback = null;
                return fallback;
            }
        }
        startCallback = null;
        return live;
    }

    /**
     * resolve {@code fallback}'s answer where the alliance source answers neutral, as the
     * runtimes of a Setlist that mixes blue and red routes do.
     */
    RouteCommand allianceFallback(Supplier<com.tempo.Alliance> fallback) {
        allianceFallback = Objects.requireNonNull(fallback, "fallback");
        return this;
    }

    /**
     * resolve the frame of every runtime this command builds against {@code source} instead of
     * the robot's alliance: the warm-up's throwaway routes, which never ask it.
     */
    RouteCommand allianceFrom(Supplier<com.tempo.Alliance> source) {
        allianceSource = Objects.requireNonNull(source, "source");
        return this;
    }

    /**
     * keep the runtime on the gains {@code source} answers instead of the robot's configured
     * ones: the warm-up's throwaway routes, which never sample the robot's live config.
     */
    RouteCommand gainsFrom(Supplier<com.tempo.FollowerGains> source) {
        liveGains = new LiveGains(Objects.requireNonNull(source, "source"));
        return this;
    }

    /**
     * whether a start waits for a build in flight ({@code true}) or starts the run on the first
     * loop after it lands ({@code false}); the planning mode decides by default. A test seam.
     */
    RouteCommand waitsForBuildsForTesting(boolean waits) {
        waitsForBuildsOverride = waits;
        return this;
    }

    /**
     * whether the loop waits for a build in flight: where the planning mode has a tick wait for
     * each plan it needs ({@link Background#loopWaits()}), read as the active config says now.
     */
    private boolean waitsForBuilds() {
        Boolean forced = waitsForBuildsOverride;
        return forced != null ? forced : Background.loopWaits();
    }

    /** whether the run waits for its runtime's build to land before it starts. */
    boolean startPendingForTesting() {
        return startPending;
    }

    /** the runtime the warm-up built and the next run adopts, or null: a test seam. */
    TempoAuto warmedAutoForTesting() {
        return warmedAuto;
    }

    /** the build or warm-up in flight, or null: a test seam. */
    RouteBuild buildForTesting() {
        return build;
    }

    /**
     * wait for the build or warm-up in flight and take it in, without hurrying it: a test seam,
     * and the warm-up's own throwaway routes, which have no loop to keep short.
     */
    void settleWarmupForTesting() {
        if (build != null) {
            land(build.settle());
        }
    }

    /**
     * how this route's pre-planning stands: the plans its warm-up asked for, the first leg's
     * where the route drives from its authored start and each later leg's whose start the route
     * fixes, and how many have landed. Not ready while the runtime is still being built, while
     * the plans are still to be asked for, or while the command runs.
     */
    @Override
    public WarmProgress warmProgress() {
        if (readsTargetsAtStart && !running) {
            // nothing is planned ahead of a route that reads its targets as it starts
            return READY_WITH_NOTHING_AHEAD;
        }
        if (running || build != null || warmedAuto == null) {
            return WarmProgress.NOT_WARMED;
        }
        if (!warmedAuto.coordination().warmProgress(warmCounts)) {
            return WarmProgress.NOT_WARMED;
        }
        lastWarmProgress = WarmProgress.reuse(lastWarmProgress, warmCounts[0], warmCounts[1],
            warmPlanned && warmCounts[0] == warmCounts[1]);
        return lastWarmProgress;
    }

    /**
     * whether this route, which its running auto has yet to reach, still has plans to ask for:
     * its runtime is being built, was built with its plans unasked, or holds plans that have
     * yet to land, as when the robot is enabled before the warm-up has landed. A later leg that
     * starts where the leg before it ends is asked for only once that leg's plan lands, which
     * reading the progress takes in, so the route is asked until every plan has landed. Reads no
     * native state: the last warm-up's reading stands.
     */
    boolean plansDueAhead() {
        if (startedInRun || readsTargetsAtStart || waitsForBuilds()) {
            return false;
        }
        return build != null || warmedAuto == null || !warmPlanned || !warmLanded;
    }

    /**
     * ask for those plans as the warm-up would have, while the auto drives the routes before
     * this one: take in a build that landed, and hand the helper below the loop the plan
     * requests the start stopped. Returns whether more is left to ask for.
     */
    boolean planAheadOfStart() {
        if (!plansDueAhead()) {
            return false;
        }
        // the robot is driving the routes before this one: where it stands now is not where
        // this route starts
        planningAheadOfStart = true;
        try {
            warmupHere();
        } finally {
            planningAheadOfStart = false;
        }
        return plansDueAhead();
    }

    /** whether a warm-up left a runtime, or a build of one, for the next run. */
    boolean holdsWarmup() {
        return build != null || warmedAuto != null;
    }

    /**
     * take over the runtime, or the build of one, that the warm-up of {@code other} left for its
     * next run, where this command holds none: {@code other} is the same route of the same auto
     * compiled for another root, so what it built is what this command would have.
     */
    void takeWarmup(RouteCommand other) {
        if (running || other.running || holdsWarmup() || !other.holdsWarmup()) {
            return;
        }
        warmedAuto = other.warmedAuto;
        build = other.build;
        warmedLiveStart = other.warmedLiveStart;
        buildLiveStart = other.buildLiveStart;
        warmPlanned = other.warmPlanned;
        warmLanded = other.warmLanded;
        other.warmLanded = false;
        warmAttemptEndedNs = other.warmAttemptEndedNs;
        warmedForStart = other.warmedForStart;
        buildForStart = other.buildForStart;
        other.warmedAuto = null;
        other.build = null;
        other.warmedLiveStart = null;
        other.buildLiveStart = null;
        other.warmPlanned = false;
        other.warmedForStart = false;
        other.buildForStart = false;
    }

    /** drop the runtime and plans the warm-up built, unless this command runs. */
    void dropWarmup() {
        if (running || scheduler.isScheduled(this)) {
            return;
        }
        discardUpcoming();
    }

    /** close the warmed runtime on the background helper. */
    private void discardWarmed() {
        TempoAuto stale = warmedAuto;
        warmedAuto = null;
        warmPlanned = false;
        warmLanded = false;
        warmedForStart = false;
        if (stale != null) {
            Background.submit(new CloseRuntime(stale));
        }
    }

    /**
     * closes a warmed runtime on the background helper, a named class: the first lambda a call
     * site makes links on the loop that makes it, which on a roboRIO costs milliseconds of the
     * first rebuild after a tunable change.
     */
    private record CloseRuntime(TempoAuto runtime) implements Supplier<Void> {
        @Override public Void get() {
            runtime.close();
            return null;
        }
    }

    private boolean warmRetryDue() {
        return System.nanoTime() - warmAttemptEndedNs >= 1_000_000_000L;
    }

    /**
     * whether the core plans {@code auto}'s first leg from its authored start under
     * {@code policy}, so the warm-up plans it ahead: a route with a start pose, whether or not it
     * resets odometry and whether or not a run reaches it after another. A route that starts at
     * the robot's pose plans its first leg from the live pose.
     */
    static boolean plansFirstLegAhead(ResetPolicy policy, TempoAuto auto) {
        return !auto.coordination().startsAtLivePose();
    }

    /**
     * whether the warm-up also plans {@code auto}'s first leg from where the disabled robot
     * rests: a route with a start pose that may start its run ({@code AUTHORED}) and does not
     * reset odometry to that start, so it begins wherever the robot's pose says it is.
     */
    static boolean warmsFromLivePose(ResetPolicy policy, TempoAuto auto) {
        return policy == ResetPolicy.AUTHORED && plansFirstLegAhead(policy, auto)
            && !resets(policy, auto);
    }

    /** whether {@code auto} drives from its authored start under {@code policy}. */
    static boolean resets(ResetPolicy policy, TempoAuto auto) {
        if (auto.coordination().startsAtLivePose()) {
            return false;
        }
        return switch (policy) {
            case AUTHORED -> auto.coordination().resetOdometry();
            case FORCE_RESET -> true;
            case FORCE_NO_RESET -> false;
        };
    }


    @Override
    public void initialize() {
        com.tempo.internal.WpilibVersionGuard.require();
        initialize(nowSSource.getAsDouble());
    }

    /**
     * {@link #initialize()} with the robot clock read hoisted out, so the plain-JUnit host
     * module, which has no HAL native behind {@code Timer}, can run a real initialize and
     * pin what the init span covers.
     */
    void initialize(double nowS) {
        com.tempo.internal.WpilibVersionGuard.require();
        long initStartNs = System.nanoTime();
        // the plans other autos make ahead stop as this one starts. A route the warm-up drives
        // for itself runs on the warm-up thread and leaves the robot's plans alone: dropping
        // them there would discard a build the robot loop may be waiting for. That thread is
        // not the robot loop either, so the once-only priority check is left for the loop.
        if (!quiet) {
            com.tempo.internal.LoopPriority.checkOnce();
            WarmSelection.starting(this);
        }
        // reinitialization ends the previous occurrence and its owned commands.
        if (running) {
            end(true);
        }
        running = true;
        startedInRun = true;
        ended = false;
        routeDone = false;
        startMisses = 0;
        // nothing this run is measured yet; the spans close where they close.
        initUs = Double.NaN;
        poseResetUs = Double.NaN;
        firstTickUs = Double.NaN;
        planSourceLabel = null;
        // a build in flight never holds the loop: the run starts on the first execute after it
        // lands, and until then this command holds the chassis at rest.
        livePrepared = false;
        // a start a Setlist join held keeps the time it has held
        if (!joinHolding) {
            startHeldSaid = false;
            startHeldSinceNs = System.nanoTime();
        }
        joinHolding = false;
        startPending = !startNow(nowS, initStartNs) && !routeDone;
        if (startPending) {
            auto = null;
            // a command started while the robot moves rests until its run starts.
            holdOrFail(false, nowS);
        }
    }

    /**
     * start the run if it can start now; false while it cannot. A team callback that throws
     * here fails the drive and ends the run, which answers true, and nothing reaches the loop.
     */
    private boolean startNow(double nowS, long initStartNs) {
        startCallback = null;
        try {
            if (!canStart(nowS)) {
                return false;
            }
            startPending = false;
            startRun(nowS, initStartNs);
        } catch (RuntimeException failure) {
            if (startCallback == null) {
                startingRun = false;
                failedStart = null;
                throw failure;
            }
            failAtStart(failure, nowS);
        }
        return true;
    }

    /** hold the chassis at rest for the start under way; a hold that throws fails the drive. */
    private void holdOrFail(boolean sayLongHold, double nowS) {
        try {
            holdAtRest();
            if (sayLongHold) {
                sayIfHeldLong(System.nanoTime());
            }
        } catch (RuntimeException failure) {
            if (startCallback == null) startCallback = HOLD_AT_REST;
            failAtStart(failure, nowS);
        }
    }

    /** end the start under way as failed, naming the team callback that threw. */
    private void failAtStart(RuntimeException failure, double nowS) {
        startPending = false;
        try {
            keepStartFailure(failure);
            failStart(nowS);
        } catch (RuntimeException ending) {
            routeDone = true;
            TempoConsole.fatal("[Tempo] ending the failed route start also failed ("
                + messageOf(ending) + ")");
        }
    }

    private static String messageOf(Throwable failure) {
        String message = failure.getMessage();
        return message != null ? message : failure.toString();
    }

    /**
     * whether the run can start now: {@link #readyToStart()}, and for a route that starts from the
     * robot's pose or reads a supplied target, its runtime readied once by
     * {@link #prepareLiveStart()}. False while a build is in flight, and once a supplier failure
     * has ended the run.
     */
    private boolean canStart(double nowS) {
        if (!readyToStart()) {
            if (startFailure != null) {
                failStart(nowS);
            }
            return false;
        }
        if ((!startsAtLivePose && !readsTargetsAtStart) || livePrepared) {
            return true;
        }
        livePrepared = true;
        TempoAuto.TargetFailure failure = prepareLiveStart();
        if (failure != null) {
            failRun(failure, nowS);
            return false;
        }
        return readyToStart();
    }

    // the runtime the loop made as a start began, kept when its supplier failed.
    private TempoAuto failedStart;
    // this start has readied its live runtime, once.
    private boolean livePrepared;

    /**
     * ready the runtime of a route that starts from the robot's pose or reads a supplied target,
     * on the loop as the run starts, without building it here: a warmed runtime started within
     * the arrival tolerance of where the robot is now is taken as it is; otherwise a runtime
     * started from the robot's pose, its targets read, is built on the urgent helper and the run
     * holds the chassis at rest until it lands. Returns the failure of a supplier that answered
     * no target or threw, with nothing built.
     */
    private TempoAuto.TargetFailure prepareLiveStart() {
        CorePose live = startsAtLivePose ? livePose() : null;
        if (warmedAuto != null && !readsTargetsAtStart && live != null && warmedLiveStart != null
                && !RouteJoin.needsConnector(live, warmedLiveStart, true,
                    com.tempo.Tempo.config().isDifferential(),
                    com.tempo.Tempo.config().defaultTranslationToleranceM(),
                    com.tempo.Tempo.config().defaultRotationToleranceRad())) {
            return null;
        }
        if (warmedAuto != null) {
            discardWarmed();
        }
        TempoAuto fresh = autoFactory.get();
        failedStart = fresh;
        if (fresh.coordination().awaitsLiveStart()) {
            fresh.coordination().startFrom(live != null ? live : livePose());
        }
        if (fresh.coordination().readsTargetsAtStart()) {
            TempoAuto.TargetFailure failure = fresh.coordination().readTargets();
            if (failure != null) {
                return failure;
            }
        }
        buildLiveStart = live;
        com.tempo.Alliance alliance = liveAlliance();
        failedStart = null;
        build = RouteBuild.urgent(fresh, autoFactory, alliance, resetPolicy);
        buildForStart = true;
        return null;
    }

    /**
     * end the run that starts now as failed, before it drives: its runtime could not be built
     * twice. As a supplied target's failure does, it says why, runs the first leg's
     * runOnFailure recovery where the failed build left a route to read it from, and tells the
     * run's leg-failure listener.
     */
    private void failStart(double nowS) {
        Throwable failure = startFailure;
        Lifecycle recovery = startFailureRecovery;
        String callback = failedCallback;
        startFailure = null;
        startFailureRecovery = null;
        failedCallback = null;
        failedStart = null;
        String line = callback != null
            ? "[Tempo] the route's start failed: the " + callback + " threw ("
                + messageOf(failure) + "); the drive fails"
            : BUILD_FAILED.replace("{error}", failure instanceof StartRejected ? START_REJECTED
                : String.valueOf(failure));
        failRun(new TempoAuto.TargetFailure(0, line, recovery), nowS);
    }

    /**
     * end the run that starts now as failed, before it drives: a supplied target could not be
     * read. The console says why, the leg's runOnFailure recovery runs as a failed leg's does,
     * the run's leg-failure listener hears of it, and the command finishes with the chassis at
     * rest.
     */
    private void failRun(TempoAuto.TargetFailure failure, double nowS) {
        failedAtStart = true;
        auto = failedStart;
        failedStart = null;
        startTimeS = nowS;
        if (auto != null) {
            auto.coordination().clockStartsAt(nowS);
        }
        activeBlockingCommands.clear();
        queuedBlockingCommands.clear();
        runningHooks.clear();
        startedHooks.clear();
        arrival = null;
        scheduledHooks.clear();
        requestedSchedules.clear();
        requestedHooks.clear();
        ownRun = sharedRun == null ? new AutoRun() : null;
        failureWatchdog.reset();
        legFailuresSeen = 0;
        tickCount = 0;
        reportedSkippedLegs = 0;
        routeLog = null;
        TempoConsole.fatal(failure.line());
        if (failure.lifecycle() != null) {
            adoptRecovery(failure.lifecycle());
        }
        scheduleRequested();
        legFailed();
        finishRoute();
    }

    /**
     * start the run on the runtime {@link #readyToStart()} left: one built ahead of the start is
     * adopted. Its clock is anchored at t=0 and the time base restarts right here, so a warmed
     * runtime is indistinguishable from a cold one, minus the RIO's first plan stalling the first
     * enabled tick. With none, in the replay planning mode, the runtime is built here.
     */
    private void startRun(double nowS, long initStartNs) {
        forgetComparison();
        failedAtStart = false;
        if (warmedAuto != null) {
            auto = warmedAuto;
            warmedAuto = null;
            warmedForStart = false;
        } else {
            auto = autoFactory.get();
        }
        startingRun = true;
        if (auto.coordination().awaitsLiveStart()) {
            auto.coordination().startFrom(livePose());
        }
        flowLeft = null;
        double[] entry = flowEntry;
        flowEntry = null;
        if (entry != null) {
            auto.coordination().flowIn(entry[0], entry[1], entry[2]);
        }
        if (auto.coordination().readsTargetsAtStart()) {
            // a runtime built again after its start's build failed reads here
            TempoAuto.TargetFailure failure = auto.coordination().readTargets();
            if (failure != null) {
                startingRun = false;
                failedStart = auto;
                failRun(failure, nowS);
                return;
            }
        }
        // a runtime built on a helper reaches its route's handle only now, so a rescue build
        // that lost the race never stands in for the one that drives.
        auto.coordination().publishLive();
        liveGains.reset(auto);
        startTimeS = nowS;
        auto.coordination().clockStartsAt(nowS);
        activeBlockingCommands.clear();
        queuedBlockingCommands.clear();
        runningHooks.clear();
        startedHooks.clear();
        arrival = null;
        arrivalSegment = -1;
        arrivalInitialized = false;
        scheduledHooks.clear();
        requestedSchedules.clear();
        requestedHooks.clear();
        ownRun = sharedRun == null ? new AutoRun() : null;
        failureWatchdog.reset();
        legFailuresSeen = 0;
        tickCount = 0;
        reportedSkippedLegs = 0;
        routeLog = quiet ? null : RouteLog.begin(auto, autoName(), step);

        // seed odometry to the runtime-frame start (mirrored on the opposite alliance);
        // that's where the robot physically sits. Using the authored start would offset the
        // whole auto by the field mirror on red.
        Pose2d wpiStart = toWpi(auto.coordination().runtimeStartPose());
        boolean shouldReset = resets(resetPolicy, auto);
        long poseResetNs = 0L;
        if (shouldReset) {
            // a getter that reads a once-per-loop snapshot shows the reset a loop or more
            // later; the route rests until its pose leaves this reading or reaches the start.
            startCallback = POSE_CALLBACK;
            Pose2d raw = poseGetter.get();
            CorePose before = raw == null
                ? new CorePose(Double.NaN, Double.NaN, Double.NaN)
                : toTempo(raw);
            long resetStartNs = System.nanoTime();
            startCallback = "pose reset callback";
            poseSetter.accept(wpiStart);
            startCallback = null;
            poseResetNs = System.nanoTime() - resetStartNs;
            auto.coordination().awaitStartReset(before);
        }
        // Initialization timing includes runtime creation, alliance resolution and the
        // robot's odometry reset.
        poseResetUs = poseResetNs / 1_000.0;
        initUs = (System.nanoTime() - initStartNs) / 1_000.0;
        startingRun = false;
    }

    @Override
    public void execute() {
        try {
            if (startPending) {
                double nowS = nowSSource.getAsDouble();
                if (!startNow(nowS, System.nanoTime())) {
                    if (!routeDone) {
                        holdOrFail(true, nowS);
                        return;
                    }
                    // a supplier failed as the run started: the run has ended
                    startPending = false;
                }
            }
            if (!routeDone) {
                executeTick();
                if (ownRun != null && auto.isComplete(nowSSource.getAsDouble() - startTimeS)) {
                    finishRoute();
                }
            }
            if (ownRun != null && !ownRun.idle()) {
                ownRun.execute();
            }
        } catch (RuntimeException | Error failure) {
            try {
                end(true);
            } catch (RuntimeException | Error cleanup) {
                if (cleanup != failure) failure.addSuppressed(cleanup);
            }
            throw failure;
        }
    }

    private void executeTick() {
        // Whole-tick stamp for the enable-to-motion report, taken before anything else
        // happens this tick. auto.tick() alone is the fast part; the pose read, the first
        // NT publishes and the 250-pose planned-path payload are the costs the report
        // exists to catch, and they sit outside it. Two nanoTime() reads on tick 1 only.
        long tick1StartNs = tickCount == 0 || (routeLog != null && routeLog.timesLoops())
            ? System.nanoTime() : 0L;
        double clockS = nowSSource.getAsDouble();
        double now = clockS - startTimeS;
        tickCount++;
        // one pose read per tick: pose-estimator getters are typically
        // synchronized against the odometry thread and allocate a fresh Pose2d.
        Pose2d robotPose = poseGetter.get();

        // Drive the auto
        // timed with warnings: a stall inside execute() holds the main loop with no
        // output of its own and nothing naming the stuck call, so every stage that can
        // plausibly block reports itself when it overruns a loop period by a wide
        // margin.
        long tickStart = System.nanoTime();
        // converted once: the arrival check below wants the same Tempo-frame pose, and
        // this runs at 50 Hz.
        CorePose tempoPose = toTempo(robotPose);
        if (tickCount == 1 && sharedRun != null && !Double.isNaN(sharedRun.startS())) {
            // matchTime counts from the start of the auto this route is a step of, in
            // this command's time base, which starts at its own initialize.
            auto.coordination().anchorAutoClock(sharedRun.startS() - startTimeS);
        }
        {
            ChassisSpeeds measured = measuredSpeeds == null ? null : measuredSpeeds.get();
            if (measured == null && tickCount == 1) measured = velocityRunner.last();
            if (measured != null) {
                CoreSpeeds motion = CoreSpeeds.of(measured);
                auto.coordination().setMeasuredMotion(
                    motion.vxMps(), motion.vyMps(), motion.omegaRadPs());
            }
        }
        braking = false;
        CoreSpeeds cmd = auto.coordination().tick(tempoPose, now);
        long tickNs = System.nanoTime() - tickStart;
        long tickMs = tickNs / 1_000_000;
        if (tickMs > 250 && TempoConsole.due(SLOW_TICK_SAID)) {
            TempoConsole.err(
                    "[Tempo] SLOW TICK: auto.tick() took " + tickMs + " ms (leg "
                            + (auto.coordination().currentSegment() + 1) + ", phase " + auto.phase()
                            + ")");
        }
        ChassisSpeeds wpiCmd = toWpi(cmd);
        // a leg handed to its arriveWith command is that command's to drive. A command whose
        // leg the tick took back, on its give-up time or its endWhen check, or moved past into
        // the next leg's handoff, ends before anything else drives this loop.
        routeWrote = false;
        if (auto.phase() == TempoAuto.Phase.DONE) {
            // a route that ended moving into the next drive hands it the drivetrain on this
            // loop: that drive sends this loop's command
            flowLeft = auto.coordination().flowedOut();
        }
        if (arrival != null && (auto.phase() != TempoAuto.Phase.HANDED_OFF
                || auto.coordination().currentSegment() != arrivalSegment)) {
            endArrivalCutShort();
        }
        if (auto.phase() != TempoAuto.Phase.HANDED_OFF && flowLeft == null) {
            velocityRunner.accept(wpiCmd);
            routeWrote = true;
        }

        // start the hooks that fired this tick (runDuring and run); a recovery the core
        // fired for a skipped leg goes to the run that outlives the route.
        startFired();
        Lifecycle handedTo = auto.coordination().takeArrival();
        if (handedTo != null) {
            startArrival(handedTo, now);
        }
        checkLegFailures();
        runArrival(now);

        // blocking phases: start the first hook on entry, advance once the last has ended
        TempoAuto.Phase phase = auto.phase();
        if (phase == TempoAuto.Phase.PRE_BLOCKING || phase == TempoAuto.Phase.POST_BLOCKING) {
            // first tick in this blocking phase: pick up the commands and start the first. The
            // rest start in written order, each once the one before it has ended.
            List<Lifecycle> pending = auto.coordination().drainPendingBlockingCommands();
            boolean startedThisTick = !pending.isEmpty();
            if (startedThisTick) {
                activeBlockingCommands.clear();
                queuedBlockingCommands.clear();
                queuedBlockingCommands.addAll(pending);
                advanceBlocking();
            }
            // a hook started this tick has its first execute on the next one, so completion
            // is not polled until then.
            if (!startedThisTick && !advanceBlocking()) {
                auto.coordination().notifyBlockingDone(now);
            }
        }

        // DRIVING-phase tolerance + fail-case checks
        if (phase == TempoAuto.Phase.DRIVING) {
            com.tempo.internal.AutoCoordination leg = auto.coordination();
            if (leg.hasCurrentLeg()) {
                // Tolerance-based completion: if within distance/heading of target, advance.
                double translationToleranceM = resolveTranslationToleranceM(leg);
                double rotationToleranceRad = resolveRotationToleranceRad(leg);
                // the predicate itself lives on TempoAuto, which compares against the
                // runtime-frame target/heading (mirrored on the opposite alliance) so arrival
                // converges on red, and which knows when a leg has no determinate heading to
                // be within. SimRun calls the same method, so sim and robot agree.
                boolean arrived = auto.coordination().arrivedByTolerance(
                        tempoPose, translationToleranceM, rotationToleranceRad);

                completeDrivingTick(arrived, leg.currentSegment(), leg.currentFailCaseTimeoutS(),
                    leg.currentFailCaseFallback(), now);
                if (arrived) {
                    // the arrival fires run(passed(...)) on every element the robot has
                    // not reached. Those hooks start on this loop, the one the arrival
                    // happened on, as the recorded traces and SimRun have them, and before
                    // the leg's runAfter, which starts on the next. The windows the arrival
                    // ends end here too.
                    startFired();
                    Lifecycle arrivedTo = auto.coordination().takeArrival();
                    if (arrivedTo != null) {
                        startArrival(arrivedTo, now);
                    }
                }
            }
        }

        executeHooks();
        scheduleRequested();

        publishTick(robotPose, wpiCmd, clockS, now, phase, tick1StartNs);
    }

    /**
     * the end of a tick: report newly skipped legs, hand the logging consumers this loop's items,
     * read dashboard gain edits on their slow refresh, and on the run's first tick make the
     * first-tick line.
     */
    private void publishTick(Pose2d robotPose, ChassisSpeeds commanded, double clockS,
            double now, TempoAuto.Phase phase, long tick1StartNs) {
        int skipped = auto.skippedSegments();
        if (skipped != reportedSkippedLegs) {
            // Legs the planner could not route. The auto skips them and keeps going,
            // so without this line the only evidence is a robot that did less than it
            // was told. Reported once per leg, named by index and target.
            reportSkippedLegs();
        }
        if (routeLog != null) {
            double routeTickS = routeLog.timesLoops()
                ? (System.nanoTime() - tick1StartNs) * 1e-9 : Double.NaN;
            routeLog.tick(auto, robotPose, commanded, now, routeTickS);
        }
        // the live config is sampled at most every 200 ms; a tick in between compares one
        // reference.
        liveGains.update(auto, clockS);

        if (tickCount == 1) {
            // Last thing in the tick: the drive command is already applied and the
            // logging already handed over, so no formatting work sits between the plan
            // and the actuator, and the console line is made and printed off this thread.
            // Clock read first so the instrument stays outside what it measures.
            firstTickUs = (System.nanoTime() - tick1StartNs) / 1_000.0;
            int plannedPoseCount = auto.coordination().planKey() != 0L ? 2 : 0;
            int firstPlan = auto.coordination().firstPlanSource();
            planSourceLabel = planSource(firstPlan, plannedPoseCount, phase);
            if (!ConsoleSettings.silenced(TempoWarning.Code.PLAN_WAIT)) {
                // Link the timing formatter during warm-up without printing from the throwaway route.
                double init = initUs;
                double reset = poseResetUs;
                double first = firstTickUs;
                Supplier<String> line = () -> firstTickLine(init, reset, first, firstPlan,
                    plannedPoseCount, phase);
                if (!quiet) TempoConsole.out(line);
            }
        }
    }

    /**
     * pure enable-to-motion formatter, testable without HAL.
     */
    static String firstTickLine(
            double initUs,
            double poseResetUs,
            double firstTickUs,
            int firstPlanSource,
            int plannedPoseCount,
            TempoAuto.Phase phase) {
        return "[Tempo] first tick " + millis(firstTickUs) + " ms (init "
                + millis(initUs) + " ms, odometry reset " + millis(poseResetUs) + " ms, "
                + planSource(firstPlanSource, plannedPoseCount, phase) + ", phase " + phase + ")";
    }

    /**
     * format microseconds as milliseconds for comparison with the 20 ms loop budget.
     * precision varies with magnitude: {@code 25532 us} becomes {@code 25.5 ms},
     * and {@code 812 us} becomes {@code 0.812 ms}. {@code Locale.ROOT} keeps decimal
     * points stable across driver-station locales.
     */
    private static String millis(double us) {
        double ms = us / 1_000.0;
        double magnitude = Math.abs(ms);
        String format = magnitude >= 100.0
                ? "%.0f"
                : magnitude >= 10.0 ? "%.1f" : magnitude >= 1.0 ? "%.2f" : "%.3f";
        return String.format(java.util.Locale.ROOT, format, ms);
    }

    /**
     * Report what the first leg drove, as the core decided it ({@code firstPlanSource}, a
     * {@code tempo_auto_first_plan_source_v1} code): the warm-up's plan, or a live plan and
     * why the warmed one was not taken, in the words of
     * {@code tests/fixtures/api/firstPlanSource.json}. Before the core has decided, an active
     * sampled plan reads "live plan", and a blocking or waiting phase without samples reads
     * "plan pending": a runBefore hook may hold its plan on the preflight probe until driving
     * begins.
     */
    static String planSource(int firstPlanSource, int plannedPoseCount, TempoAuto.Phase phase) {
        String decided = com.tempo.internal.FirstPlanSources.label(firstPlanSource);
        if (decided != null) {
            return decided;
        }
        if (plannedPoseCount > 1) {
            return "live plan";
        }
        return switch (phase) {
            case NOT_STARTED, PRE_BLOCKING, POST_BLOCKING, WAITING -> "plan pending";
            default -> "no plan";
        };
    }

    @Override
    public boolean isFinished() {
        if (auto == null) {
            // a run whose start failed has ended without a runtime; one not started has not.
            if (!routeDone) {
                return false;
            }
            return ownRun == null || ownRun.idle() || scheduler.isScheduled(this);
        }
        if (ownRun != null) {
            // a command the scheduler runs directly ends with its route and hands running
            // recoveries to a tail; one inside a larger command runs them to the end.
            return routeDone && (ownRun.idle() || scheduler.isScheduled(this));
        }
        return routeDone || auto.isComplete(nowSSource.getAsDouble() - startTimeS);
    }

    /**
     * end the run before its route finishes, as a Setlist run's endWhen or giveUpAfter does:
     * interrupted, with the route's state left at done rather than cancelled.
     */
    void endEarly() {
        endingEarly = true;
        try {
            end(true);
        } finally {
            endingEarly = false;
        }
    }

    @Override
    public void end(boolean interrupted) {
        if (interrupted) {
            // an interrupted route hands the drivetrain to nothing: it stops
            flowLeft = null;
        }
        braking = false;
        ended = true;
        running = false;
        startFailure = null;
        startFailureRecovery = null;
        failedCallback = null;
        startingRun = false;
        CommandCleanup cleanup = new CommandCleanup();
        if (startPending) {
            // the run never started: its build is dropped without waiting for it.
            startPending = false;
            cleanup.run(this::discardUpcoming);
        }
        if (!routeDone) {
            if (interrupted && routeLog != null && auto != null) {
                RouteLog log = routeLog;
                TempoAuto route = auto;
                TempoAuto.Phase phase = endingEarly ? TempoAuto.Phase.DONE
                    : TempoAuto.Phase.CANCELLED;
                cleanup.run(() -> log.ended(route, phase));
            }
            cleanup.run(() -> finishRoute(interrupted));
        }
        if (ownRun != null && !ownRun.idle()) {
            AutoRun recoveries = ownRun;
            if (interrupted) {
                // an interrupted auto ends everything it started.
                cleanup.run(recoveries::end);
            } else {
                for (Lifecycle tail : recoveries.handOff()) {
                    cleanup.run(() -> scheduler.schedule(tail));
                }
            }
        }
        cleanup.finish();
    }

    /**
     * the route is over: release its runtime, end every hook still running, and stop the
     * chassis. Recoveries it started keep running in its auto.
     */
    private void finishRoute() {
        finishRoute(false);
    }

    /** {@link #finishRoute()}. A route {@code interrupted} after a fault starts no recovery. */
    private void finishRoute(boolean interrupted) {
        routeDone = true;
        CommandCleanup cleanup = new CommandCleanup();
        if (auto != null) {
            // a leg skipped on the route's last ticks has not reached the paced report yet.
            cleanup.run(this::reportSkippedLegs);
            cleanup.run(this::checkLegFailures);
            cleanup.run(this::noteLastLeg);
            cleanup.run(() -> reportFault(interrupted));
            cleanup.run(auto::cancel);
            // every scheduled run builds its own core runtime (replanner cache,
            // trajectories, a strong count on the game pack), and this is the only
            // place that knows the run is over. close() snapshots everything auto()
            // still answers afterwards, then frees the handle.
            cleanup.run(auto::close);
        }
        // an arriveWith command still driving ends with its route.
        cleanup.run(this::endArrivalCutShort);
        // hooks belong to the route: an intake spun up by a run hook stops when the
        // route ends, however it ends.
        activeBlockingCommands.clear();
        queuedBlockingCommands.clear();
        List<Lifecycle> hooks = new ArrayList<>(runningHooks);
        hooks.addAll(startedHooks);
        runningHooks.clear();
        startedHooks.clear();
        for (Lifecycle hook : hooks) {
            cleanup.run(() -> hook.end(true));
        }
        // cancelled whether or not the scheduler has taken it up yet: inside its loop it
        // queues the cancel behind a schedule made on this tick, so a hook fired on the loop
        // the route ends still starts, and ends with the route.
        for (Lifecycle hook : scheduledHooks) {
            cleanup.run(() -> scheduler.cancel(hook));
        }
        scheduledHooks.clear();
        requestedSchedules.clear();
        requestedHooks.clear();
        // a hook that failed to end leaves no next drive to take the motion on: the chassis
        // stops
        if (cleanup.failed()) {
            flowLeft = null;
        }
        if (flowLeft == null) {
            cleanup.run(() -> velocityRunner.accept(new ChassisSpeeds()));
        }
        if (sharedRun != null) {
            sharedRun.routeEnded(staticExitHeading,
                exitTranslationToleranceM != null ? exitTranslationToleranceM
                    : runConfig().defaultTranslationToleranceM(),
                exitRotationToleranceRad != null ? exitRotationToleranceRad
                    : runConfig().defaultRotationToleranceRad(),
                flowLeft);
        }
        cleanup.finish();
    }

    /** whether a fault stopped the route short of its end, or its last leg failed. */
    private void noteLastLeg() {
        tickFaulted = auto.coordination().stoppedShortByFault();
        int last = auto.coordination().segmentCount() - 1;
        lastLegFailed = false;
        for (int index : auto.coordination().failedSegments()) lastLegFailed |= index == last;
    }

    /**
     * print a latched fault's line. A run the fault stopped short of its end has failed, unless
     * it was {@code interrupted}: the recovery of the leg still driving as it hit starts, unless
     * that leg's own failure started it, and the leg-failure listener hears of it, which starts
     * a whole run's recovery once.
     */
    private void reportFault(boolean interrupted) {
        if (failedAtStart) {
            return;
        }
        com.tempo.internal.AutoCoordination run = auto.coordination();
        run.sayFault();
        if (interrupted || !tickFaulted) {
            return;
        }
        // a leg's failure the core fired on the faulted tick was never drained
        for (var event : run.drainHookEvents()) {
            if (!event.windowEnd() && run.isFailureFallback(event.command())) {
                adoptRecovery(event.command());
            }
        }
        // only a leg still driving as the fault hit starts its own recovery: one that arrived
        // or failed has ended, and one that never drove has nothing to recover
        int leg = run.drivingLeg();
        boolean started = failureWatchdog.firedOn(leg);
        for (int index : run.failedSegments()) started |= index == leg;
        Lifecycle recovery = run.legRecovery(leg);
        if (recovery != null && !started) {
            adoptRecovery(recovery);
        }
        scheduleRequested();
        legFailed();
    }

    /**
     * whether the latest run failed: it never drove, since its runtime could not be built or a
     * supplied target could not be read, a fault stopped it short of its end, or its last leg
     * gave up on its time, stalled, owed a required crossing or had no route. A leg that ended
     * outside its tolerance has not failed, nor has a route whose controller's end() threw once
     * its last leg had ended. A Setlist run skips its runAfter commands and starts its
     * runOnFailure after a failed route, and a connecting drive that ended so fails its run.
     */
    boolean driveFailed() {
        return failedAtStart || tickFaulted || lastLegFailed;
    }

    /** tell the leg-failure listener, if any, that a leg failed. */
    private void legFailed() {
        if (legFailureListener != null) {
            legFailureListener.run();
        }
    }

    /**
     * with a leg-failure listener, tell it about each leg the core has skipped or ended
     * outside its arrival tolerance since the last look.
     */
    private void checkLegFailures() {
        if (legFailureListener == null || auto == null) {
            return;
        }
        int failures = auto.skippedSegments() + auto.missedSegments();
        if (failures > legFailuresSeen) {
            legFailuresSeen = failures;
            legFailed();
        }
    }

    /**
     * print the console line for every skipped leg not yet reported, one per leg. Returns
     * whether any was new.
     */
    private boolean reportSkippedLegs() {
        int[] skipped = auto.skippedSegmentIndices();
        if (skipped.length == reportedSkippedLegs) {
            return false;
        }
        for (int i = reportedSkippedLegs; i < skipped.length; i++) {
            TempoConsole.err(auto.coordination().skippedLegMessage(skipped[i]));
        }
        reportedSkippedLegs = skipped.length;
        return true;
    }

    /**
     * start hook {@code hook}. A hook already running keeps running. Run as part of this
     * command, it takes over from a running hook or recovery that is the same command or
     * shares a subsystem with it, as WPILib would, unless that one does not allow
     * interruption. Scheduled on its own, the scheduler decides. Returns whether it runs.
     */
    private boolean startHook(Lifecycle hook) {
        if (!inlineHooks) {
            if (hookRunning(hook)) {
                return true;
            }
            if (!schedulable(hook, "hook")) {
                return false;
            }
            requestedHooks.add(hook);
            requestedSchedules.add(hook);
            logCommand(hook);
            return true;
        }
        if (hookRunning(hook)) {
            return true;
        }
        if (!held(hook, "hook")) {
            return false;
        }
        Lifecycle blocker = hookBlocker(hook);
        if (blocker == null) {
            blocker = run().blocker(hook);
        }
        if (blocker != null) {
            if (!com.tempo.internal.TempoConsole.quiet()) System.err.println(AutoRun.Claims.refused(hook, blocker));
            return false;
        }
        claimHooks(hook);
        run().claim(hook);
        if (hook instanceof AutoRun.Bound bound) {
            bound.bindRun(run());
        }
        // held before it starts, so one whose start throws still ends with the route.
        startedHooks.add(hook);
        hook.initializeHook();
        logCommand(hook);
        return true;
    }

    /** hand {@code command}, which this route just started, to the commands consumer. */
    private void logCommand(Lifecycle command) {
        if (routeLog != null) {
            routeLog.command(command.getName(), auto.coordination().currentSegment());
        }
    }

    /**
     * hand the leg to its arriveWith command: it runs as part of this command, which holds the
     * drivetrain, so no scheduler takes the drivetrain from the route. It takes over from a
     * running hook or recovery that shares a subsystem with it, as a hook does. One that does
     * not allow interruption refuses it with a console line, and the leg goes back to Tempo,
     * which drives the arrival itself. The command starts on the first loop the route sends the
     * drivetrain nothing.
     */
    private void startArrival(Lifecycle command, double now) {
        if (arrival != null) {
            endArrivalCutShort();
        }
        if (!inlineHooks) {
            String outside = outsideTheRoute(command);
            if (outside != null) {
                if (!com.tempo.internal.TempoConsole.quiet()) System.err.println(outside);
                auto.coordination().notifyHandoffRefused(now);
                return;
            }
        }
        Lifecycle blocker = hookBlocker(command);
        if (blocker == null) {
            blocker = run().blocker(command);
        }
        if (blocker != null) {
            if (!com.tempo.internal.TempoConsole.quiet()) System.err.println(AutoRun.Claims.refused(command, blocker));
            auto.coordination().notifyHandoffRefused(now);
            return;
        }
        claimHooks(command);
        run().claim(command);
        arrival = command;
        arrivalSegment = auto.coordination().currentSegment();
        arrivalInitialized = false;
    }

    /**
     * end {@code command}, interrupted, as its run window closes: inline when the route runs
     * its hooks itself, else by cancelling it on the scheduler.
     */
    private void endWindow(Lifecycle command) {
        if (inlineHooks) {
            boolean running = runningHooks.remove(command);
            running |= startedHooks.remove(command);
            if (running) command.end(true);
        } else {
            scheduleRequested();
            if (scheduledHooks.remove(command)) scheduler.cancel(command);
        }
    }

    /**
     * start the hooks the core fired since the last drain (runDuring and run), and end the
     * windows it closed; a recovery the core fired for a failed leg goes to the run that
     * outlives the route.
     */
    private void startFired() {
        for (var event : auto.coordination().drainHookEvents()) {
            Lifecycle c = event.command();
            if (stepSink != null && stepOwned.contains(c)) {
                stepSink.fired(c, event.windowEnd());
            } else if (event.windowEnd()) {
                endWindow(c);
            } else if (auto.coordination().isFailureFallback(c)) {
                adoptRecovery(c);
                legFailed();
            } else {
                startHook(c);
            }
        }
    }

    /**
     * the line refusing {@code command} on a route command built through the public
     * constructors, which holds the drivetrain alone, when the command requires anything else;
     * null when it requires the drivetrain at most.
     */
    private String outsideTheRoute(Lifecycle command) {
        List<String> others = new ArrayList<>();
        for (Object requirement : command.getRequirements()) {
            if (requirement != driveSubsystem) {
                others.add(com.tempo.internal.commands.Frameworks.requirementName(requirement));
            }
        }
        if (others.isEmpty()) {
            return null;
        }
        java.util.Collections.sort(others);
        return "[Tempo] arriveWith command '" + command.getName() + "' requires "
            + String.join(", ", others) + " besides the drivetrain, which a route command built"
            + " through the public TempoCommand constructor does not hold; Tempo drives the"
            + " arrival";
    }

    /** end an arriveWith command whose leg the core took back this tick, before Tempo drives. */
    private void endArrivalCutShort() {
        if (arrival == null) {
            return;
        }
        Lifecycle driving = arrival;
        boolean started = arrivalInitialized;
        arrival = null;
        arrivalSegment = -1;
        arrivalInitialized = false;
        if (started) {
            driving.end(true);
        }
    }

    /**
     * one loop of the arriveWith command. Its end is the leg's arrival. The leg leaving
     * HANDED_OFF without it, on its give-up time or its endWhen check, ends it interrupted.
     */
    private void runArrival(double now) {
        if (arrival == null) {
            return;
        }
        if (auto.phase() != TempoAuto.Phase.HANDED_OFF
                || auto.coordination().currentSegment() != arrivalSegment) {
            endArrivalCutShort();
            return;
        }
        if (routeWrote) {
            return;
        }
        if (!arrivalInitialized) {
            arrivalInitialized = true;
            arrival.initialize();
        }
        arrival.execute();
        if (arrival.isFinished()) {
            Lifecycle done = arrival;
            arrival = null;
            arrivalSegment = -1;
            arrivalInitialized = false;
            done.end(false);
            auto.coordination().notifyHandoffDone(now);
            // the end fires the leg's passed triggers, and its fail case when it owes a
            // required crossing or trigger, on this loop
            startFired();
        }
    }

    /**
     * start {@code recovery}, which outlives this route: in the run of this command's auto,
     * or scheduled on its own for a command built through the public constructors.
     */
    private void adoptRecovery(Lifecycle recovery) {
        if (recovery instanceof com.tempo.internal.Recoveries pair) {
            // the path's recovery and the run's, on one leg: each runs.
            pair.members().forEach(this::adoptRecovery);
            return;
        }
        if (!inlineHooks) {
            if (!requestedSchedules.contains(recovery) && !scheduler.isScheduled(recovery)
                    && schedulable(recovery, "recovery")) {
                requestedSchedules.add(recovery);
                logCommand(recovery);
            }
            return;
        }
        if (!held(recovery, "recovery")) {
            return;
        }
        Lifecycle blocker = hookBlocker(recovery);
        if (blocker == null) {
            blocker = run().blocker(recovery);
        }
        if (blocker != null) {
            if (!com.tempo.internal.TempoConsole.quiet()) System.err.println(AutoRun.Claims.refused(recovery, blocker));
            return;
        }
        claimHooks(recovery);
        run().adopt(recovery);
        logCommand(recovery);
    }

    /**
     * whether {@code command} stays off the drivetrain this route drives; one that needs it
     * is skipped with a console line.
     */
    private boolean held(Lifecycle command, String what) {
        if (command.getRequirements().contains(driveSubsystem)) {
            if (!com.tempo.internal.TempoConsole.quiet()) System.err.println(heldLine(command, what, driveSubsystem));
            return false;
        }
        return true;
    }

    /**
     * whether {@code command} can be scheduled beside this one without taking a subsystem
     * this command holds, or one another scheduled command holds: that one may be an auto
     * this command runs in. Taking over from a subsystem's default command, or from a hook or
     * recovery a route command like this one scheduled, is fine. A command that would take a
     * held subsystem is skipped with a console line.
     */
    private boolean schedulable(Lifecycle command, String what) {
        Object shared = null;
        Object taken = null;
        Lifecycle holder = null;
        for (Object requirement : command.getRequirements()) {
            if (getRequirements().contains(requirement)) {
                if (shared == null || com.tempo.internal.commands.Frameworks.requirementName(requirement).compareTo(com.tempo.internal.commands.Frameworks.requirementName(shared)) < 0) {
                    shared = requirement;
                }
                continue;
            }
            Lifecycle owner = scheduler.requiring(requirement);
            if (owner != null && owner != this && owner != scheduler.defaultCommand(requirement)
                    && !SCHEDULED_BY_ROUTES.contains(owner)
                    && (taken == null || com.tempo.internal.commands.Frameworks.requirementName(requirement).compareTo(com.tempo.internal.commands.Frameworks.requirementName(taken)) < 0)) {
                taken = requirement;
                holder = owner;
            }
        }
        if (shared != null) {
            if (!com.tempo.internal.TempoConsole.quiet()) System.err.println(heldLine(command, what, shared));
            return false;
        }
        if (taken != null) {
            if (!com.tempo.internal.TempoConsole.quiet()) System.err.println("[Tempo] " + what + " command '" + command.getName()
                + "' requires " + com.tempo.internal.commands.Frameworks.requirementName(taken) + ", which '" + holder.getName()
                + "' holds; skipped");
            return false;
        }
        return true;
    }

    private static String heldLine(Lifecycle command, String what, Object subsystem) {
        return "[Tempo] " + what + " command '" + command.getName() + "' requires "
            + com.tempo.internal.commands.Frameworks.requirementName(subsystem) + ", which its route command holds; skipped";
    }

    private AutoRun run() {
        return sharedRun != null ? sharedRun : ownRun;
    }

    /**
     * whether {@code hook} runs: as one of this route's hooks, or, inside an auto, as a
     * whole-run command of the route step this route belongs to.
     */
    private boolean hookRunning(Lifecycle hook) {
        return inlineHooks
            ? runningHooks.contains(hook) || startedHooks.contains(hook)
                || (sharedRun != null && sharedRun.runsStepHook(hook))
            : requestedHooks.contains(hook) || scheduler.isScheduled(hook);
    }

    /**
     * note that a route command like this one is about to schedule {@code command}: it counts
     * as the route's once the scheduler starts it, until it ends.
     */
    private void recordScheduledByRoute(Lifecycle command) {
        if (WATCHED_SCHEDULERS.add(scheduler.identity())) {
            scheduler.onCommandInitialize(RouteCommand::startedByScheduler);
            scheduler.onCommandEnd(SCHEDULED_BY_ROUTES::remove);
        }
        // asked for with every schedule: a scheduler told to unregister its subsystems drops
        // the loop-start marker too.
        scheduler.onLoopStart(DROP_PENDING);
        PENDING_BY_ROUTES.add(command);
    }

    private static void startedByScheduler(Lifecycle command) {
        if (PENDING_BY_ROUTES.remove(command)) {
            SCHEDULED_BY_ROUTES.add(command);
        }
    }

    /** drop what a throwaway route's hook left in the sets that track scheduled hooks. */
    static void forgetScheduled(Lifecycle command) {
        PENDING_BY_ROUTES.remove(command);
        SCHEDULED_BY_ROUTES.remove(command);
    }

    /** whether {@code command} runs as a hook or recovery a route command like this one scheduled. */
    static boolean scheduledByRouteForTesting(Lifecycle command) {
        return SCHEDULED_BY_ROUTES.contains(command);
    }

    /**
     * schedule what this tick requested, hooks and recoveries in the order the route fired
     * them.
     */
    private void scheduleRequested() {
        if (requestedSchedules.isEmpty()) {
            return;
        }
        List<Lifecycle> requested = new ArrayList<>(requestedSchedules);
        List<Lifecycle> hooks = new ArrayList<>(requestedHooks);
        requestedSchedules.clear();
        requestedHooks.clear();
        for (Lifecycle command : requested) {
            if (hooks.contains(command)) {
                scheduledHooks.add(command);
            }
            recordScheduledByRoute(command);
            scheduler.schedule(command);
        }
    }

    /** the running hook of this route that refuses to give way to {@code incoming}. */
    private Lifecycle hookBlocker(Lifecycle incoming) {
        Lifecycle blocker = AutoRun.Claims.blocker(runningHooks, incoming);
        return blocker != null ? blocker : AutoRun.Claims.blocker(startedHooks, incoming);
    }

    /** interrupt this route's hooks that are {@code incoming} or share a subsystem with it. */
    private void claimHooks(Lifecycle incoming) {
        AutoRun.Claims.interrupt(runningHooks, incoming);
        AutoRun.Claims.interrupt(startedHooks, incoming);
    }

    /**
     * drop the blocking hook that has ended and start the next one written, skipping any a
     * running hook refuses. Returns whether a blocking hook is still running or now started.
     */
    private boolean advanceBlocking() {
        for (int i = activeBlockingCommands.size() - 1; i >= 0; i--) {
            if (!hookRunning(activeBlockingCommands.get(i))) {
                activeBlockingCommands.remove(i);
            }
        }
        while (activeBlockingCommands.isEmpty() && !queuedBlockingCommands.isEmpty()) {
            Lifecycle next = queuedBlockingCommands.remove(0);
            if (startHook(next)) {
                activeBlockingCommands.add(next);
            }
        }
        return !activeBlockingCommands.isEmpty();
    }

    /**
     * one loop of every hook started before this tick; finished ones end. Hooks started
     * this tick run from the next.
     */
    private void executeHooks() {
        for (int i = 0; i < runningHooks.size(); ) {
            Lifecycle hook = runningHooks.get(i);
            hook.executeHook();
            if (hook.isFinished()) {
                runningHooks.remove(i);
                hook.end(false);
            } else {
                i++;
            }
        }
        // the next blocking hook starts on the loop the one before it ended, as a WPILib
        // sequence starts its next member, and executes from the next loop.
        if (inlineHooks && !activeBlockingCommands.isEmpty()) {
            advanceBlocking();
        }
        if (!startedHooks.isEmpty()) {
            runningHooks.addAll(startedHooks);
            startedHooks.clear();
        }
    }

    private double resolveTranslationToleranceM(com.tempo.internal.AutoCoordination leg) {
        Double own = leg.currentTranslationToleranceM();
        if (own != null) {
            return own;
        }
        return runConfig().defaultTranslationToleranceM();
    }

    private double resolveRotationToleranceRad(com.tempo.internal.AutoCoordination leg) {
        Double own = leg.currentRotationToleranceRad();
        if (own != null) {
            return own;
        }
        return runConfig().defaultRotationToleranceRad();
    }

    /**
     * the config this run was built under. The core holds a running route to that config's
     * arrival tolerances, so the arrival checks here read the same ones; of the live values,
     * only the follower gains reach a running route.
     */
    com.tempo.config.TempoConfig runConfig() {
        com.tempo.config.TempoConfig built =
            auto == null ? null : auto.coordination().builtConfig();
        return built != null ? built : com.tempo.Tempo.config();
    }

    /**
     * the DRIVING tick's arrival-or-failure step for the leg with this give-up time and fallback, on
     * the runtime this command is driving. Package-private so a host test can drive the
     * production path without {@code execute()}'s NT publishers.
     */
    void completeDrivingTick(
            boolean arrived, int segmentIndex, Double failCaseTimeoutS, Lifecycle failCaseFallback,
            double nowS) {
        // the hooks read the runtime and the tick clock off this command, so binding them
        // costs nothing per tick; the only per-tick state they need is the clock.
        tickNowS = nowS;
        handleDrivingCompletion(
                arrived,
                segmentIndex,
                drivingHooks,
                failCaseTimeoutS,
                drivingHooks,
                failCaseFallback,
                nowS,
                drivingHooks,
                drivingHooks,
                drivingHooks);
    }

    // the tick clock the driving hooks answer for: set at the top of each DRIVING step.
    private double tickNowS;
    private final DrivingHooks drivingHooks = new DrivingHooks();

    /**
     * the lazily-polled inputs and the outputs of {@link #handleDrivingCompletion}, bound
     * to this command's runtime once instead of captured afresh every tick. One object
     * plays every role because each role is a single method on a distinct interface, and
     * the policy polls them in an order the parity contract pins (arrival never polls the
     * watchdog inputs), which stays true whether the roles are five lambdas or one field.
     */
    private final class DrivingHooks
            implements BooleanSupplier, DoubleSupplier, Runnable, Consumer<Lifecycle>, DoubleConsumer {
        /** stalled. */
        @Override public boolean getAsBoolean() {
            return auto.wedged();
        }

        /** elapsed seconds in the current DRIVING phase. */
        @Override public double getAsDouble() {
            return auto.coordination().currentSegmentElapsedS(tickNowS);
        }

        /** Arrived by tolerance. */
        @Override public void run() {
            auto.coordination().notifySegmentArrivedByTolerance(tickNowS);
        }

        /** start the fail-case fallback in the run that outlives this route. */
        @Override public void accept(Lifecycle fallback) {
            adoptRecovery(fallback);
        }

        /** the segment failed at {@code nowS}. */
        @Override public void accept(double nowS) {
            auto.coordination().notifySegmentFailed(nowS);
            legFailed();
        }
    }

    /**
     * apply arrival precedence and the one-shot stalled-or-timeout failure policy.
     * Package-private so the parity contract can drive the real event ordering without a native
     * replanner or WPILib scheduler loop.
     */
    void handleDrivingCompletion(
            boolean arrived,
            int segmentIndex,
            BooleanSupplier stalled,
            Double failTimeoutS,
            DoubleSupplier elapsedS,
            Lifecycle fallback,
            double nowS,
            Runnable notifyArrived,
            Consumer<Lifecycle> scheduleFallback,
            DoubleConsumer notifyFailed) {
        if (arrived) {
            notifyArrived.run();
            return;
        }

        double elapsed = failTimeoutS == null ? Double.NaN : elapsedS.getAsDouble();
        if (!failureWatchdog.shouldFire(
                segmentIndex, stalled.getAsBoolean(), failTimeoutS, elapsed)) {
            return;
        }
        if (fallback != null) {
            scheduleFallback.accept(fallback);
        }
        notifyFailed.accept(nowS);
    }

    /** State-only universal watchdog decision; all side effects remain in RouteCommand. */
    static final class FailureWatchdog {
        private int segmentIndex = -1;
        private boolean fired;

        void reset() {
            segmentIndex = -1;
            fired = false;
        }

        /** whether this watchdog has fired for leg {@code index}. */
        boolean firedOn(int index) {
            return fired && segmentIndex == index;
        }

        boolean shouldFire(
                int currentSegmentIndex, boolean stalled, Double failTimeoutS, double elapsedS) {
            if (currentSegmentIndex != segmentIndex) {
                segmentIndex = currentSegmentIndex;
                fired = false;
            }
            boolean timedOut = failTimeoutS != null && elapsedS >= failTimeoutS;
            if (fired || (!stalled && !timedOut)) {
                return false;
            }
            fired = true;
            return true;
        }
    }

    // conversions between the WPILib values robot code exchanges and the internal ones

    private static Pose2d toWpi(CorePose p) {
        return p.toWpi();
    }

    private static CorePose toTempo(Pose2d p) {
        return CorePose.of(p);
    }

    private static ChassisSpeeds toWpi(CoreSpeeds c) {
        return c.toWpi();
    }

    private static Pose2d[] toWpi(CorePose[] poses) {
        return CorePose.toWpi(poses);
    }
}
