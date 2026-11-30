package com.tempo.internal;

import com.tempo.Composer;
import com.tempo.internal.Point2d;
import com.tempo.internal.commands.Lifecycle;
import java.util.List;
import java.util.OptionalDouble;

/**
 * the WPILib wrapper's coordination seam on a running {@code TempoAuto}: command draining,
 * blocking-phase advancement, tolerance/arrival checks, and NT-publication sampling. These are
 * {@code TempoCommand}'s internals, not an API; robot code reads the auto through
 * {@code TempoAuto}'s own public surface ({@code tick}/{@code progress}/{@code plannedPath}/
 * {@code expectedPose}/{@code wedged}).
 *
 * <p>Obtained via {@code TempoAuto.coordination()}. Lives in {@code com.tempo.internal}, which
 * the API-surface fixtures exclude by convention.
 */
public interface AutoCoordination {

    List<Lifecycle> drainPendingBlockingCommands();

    List<Lifecycle> drainPendingScheduleCommands();

    /** Ordered starts and window ends from the core. */
    record HookEvent(Lifecycle command, boolean windowEnd) {}

    List<HookEvent> drainHookEvents();

    /**
     * the legs that failed, in drive order: gave up on their time, stalled, owed a required
     * crossing or had no route. Read after the run ends too.
     */
    int[] failedSegments();


    /**
     * True when {@code command} is one of this auto's authored onFailure
     * fallbacks. The wrapper uses this to decide ownership: runDuring and run
     * commands end with the route, while a failure fallback is a recovery action
     * that outlives it.
     */
    boolean isFailureFallback(Lifecycle command);

    void notifyBlockingDone(double nowS);

    /**
     * the drivetrain's measured robot-relative motion for the next tick: the route's first
     * command, and the first after an arriveWith hand-off, steps from it within the leg's
     * limits. A non-finite component reports nothing.
     */
    void setMeasuredMotion(double vxMps, double vyMps, double omegaRadPs);

    void notifySegmentArrivedByTolerance(double nowS);

    void notifySegmentFailed(double nowS);

    /**
     * whether a fault stopped the run short of the end of its last leg. A controller's end()
     * that threw once the last leg had ended has not.
     */
    boolean stoppedShortByFault();

    /** print the latched fault's console line, once a run. */
    void sayFault();

    /**
     * the leg driving as of the latest successful tick and not ended since, or -1.
     * {@link #currentSegment()} already names the next leg while the run waits ahead of it or
     * runs its {@code runBefore}.
     */
    int drivingLeg();

    /** leg {@code leg}'s {@code runOnFailure} recovery, or null. */
    com.tempo.internal.commands.Lifecycle legRecovery(int leg);

    /** the current leg's arriveWith command ended; the leg counts as arrived. */
    void notifyHandoffDone(double nowS);

    /** the leg's arriveWith command could not start; Tempo drives the arrival itself. */
    void notifyHandoffRefused(double nowS);

    /** the arriveWith command the core handed the current leg to since the last call, or null. */
    Lifecycle takeArrival();

    int currentSegment();

    int segmentCount();

    double currentSegmentElapsedS(double nowS);

    /** whether a leg is driving, so the leg accessors below describe it. */
    boolean hasCurrentLeg();

    /** the driving leg's own translation tolerance, or null for the config default. */
    Double currentTranslationToleranceM();

    /** the driving leg's own rotation tolerance, or null for the config default. */
    Double currentRotationToleranceRad();

    /** the driving leg's give-up time, or null for none. */
    Double currentFailCaseTimeoutS();

    /** the command the driving leg runs when it gives up, or null for none. */
    Lifecycle currentFailCaseFallback();

    Point2d currentSegmentTarget();

    /** the console line for a leg with no plannable route. */
    String skippedLegMessage(int index);

    /** Runtime-frame target of any leg by index; null when the index is out of range. */
    Point2d segmentTarget(int index);

    OptionalDouble currentTargetHeadingRad();

    /**
     * the shared arrival test: translation tolerance always, rotation tolerance only
     * when the active leg has a determinate end heading. Shared so the WPILib adapter
     * and the headless {@code SimRun} harness cannot judge the same route differently.
     */
    boolean arrivedByTolerance(CorePose robotPose, double translationToleranceM,
        double rotationToleranceRad);

    CorePose[] plannedPoses(int count);

    /** one tick of the route on the internal pose, returning the internal command. */
    CoreSpeeds tick(CorePose pose, double nowS);

    /** the active leg's time-indexed reference pose, or null while not driving. */
    CorePose expectedPose(double nowS);

    /** the authored start pose, in the frame the route was authored in. */
    CorePose authoredStartPose();

    CorePose[] plannedPosesAhead(int countPerUnit);

    /**
     * the plan's polyline sampled at up to {@code count} poses as x, y, heading triples,
     * empty when none stands. The telemetry thread converts them, so a loop makes no
     * per-pose object.
     */
    double[] plannedSamples(int count);

    /** the look-ahead polyline, {@code countPerUnit} poses per unit, as x, y, heading triples. */
    double[] plannedSamplesAhead(int countPerUnit);

    /**
     * identifies the plan {@link #plannedSamples} reads, 0 for none. While it stands, that
     * polyline stands: a host publishes it again only when the key moves.
     */
    long planKey();

    /**
     * ask the core to cache the first plan while disabled: true once it is cached, false
     * while a worker negotiates the route's junctions, with no first route, or once the auto
     * runs. The binding's warm-up asks again.
     */
    boolean warmStep();

    /**
     * ask the core for the look-ahead plans of the route's later legs while disabled, with no
     * plan of the first leg, for a route whose first leg plans from the live pose: true once
     * asked, false while a worker negotiates the route's junctions or once the auto runs. The
     * binding's warm-up asks again.
     */
    boolean warmLaterStep();

    /**
     * {@link #warmStep()} for a disabled robot that reports the pose given, in the frame the
     * tick takes, at {@code nowS}: the core also plans the first leg from where the robot
     * rests, and again when it comes to rest somewhere else, and the first leg starts on the
     * plan made from nearer the robot. The binding calls it on every disabled loop for a route
     * that may start its run and does not reset odometry. Once the core says nothing is left
     * to plan at a pose, a pose within {@link #SETTLED_WITHIN_M} and
     * {@link #SETTLED_WITHIN_RAD} of it is not passed on, except one every
     * {@link #SETTLED_EVERY_LOOPS} loops ({@code tests/fixtures/api/firstPlanSource.json},
     * {@code settled}). A pose that is not finite is passed on, and the core plans nothing
     * from it.
     */
    boolean warmFromStep(double xM, double yM, double headingRad, double nowS);

    /** how far a pose may stand from a settled one, per axis, and still not be passed on. */
    double SETTLED_WITHIN_M = 0.001;
    /** how far a heading may stand from a settled one and still not be passed on. */
    double SETTLED_WITHIN_RAD = 0.001;
    /** a settled pose is passed on once in this many warm-up loops. */
    int SETTLED_EVERY_LOOPS = 50;
    /** while a pose is settled the drivetrain's pose is read once in this many loops. */
    int SETTLED_READ_EVERY_LOOPS = 5;

    /**
     * whether this warm-up loop reads the drivetrain's pose for {@link #warmFromStep}: every
     * loop, and once in {@link #SETTLED_READ_EVERY_LOOPS} while the core calls the pose
     * settled, so a robot that is moved is seen within that many loops.
     */
    boolean poseDue();

    /** how many plans of the first leg {@link #warmFromStep} asked for from the robot's pose. */
    int livePlansAsked();

    /** how many poses {@link #warmFromStep} has passed to the core. */
    int livePosesReported();

    /**
     * the plans the warm-up asked for that have landed, into {@code out[0]}, and the count it
     * asked for, into {@code out[1]}: the first leg's and the later legs'. False, with
     * {@code out} untouched, before the runtime is built or once it is closed.
     */
    boolean warmProgress(int[] out);

    /**
     * the console lines for the planning groups whose warm-up plan found no route, in the
     * words of {@code tests/fixtures/api/noRouteWarning.json}, with {@code autoName} as the
     * auto. Each group is given once for this runtime. Empty before the runtime is built,
     * for a connecting drive, or once the auto runs.
     */
    java.util.List<String> noRouteLines(String autoName);

    /**
     * what the route's first leg drove, as {@code tempo_auto_first_plan_source_v1} codes it:
     * 0 not yet decided, 1 the warm-up's plan, 2 to 6 a plan made as the auto started and why
     * ({@link com.tempo.wpi.RouteCommand#planSource()}).
     */
    int firstPlanSource();

    /**
     * resolve the runtime alliance as {@code alliance}, read from the alliance source on the
     * robot loop, so a build on a helper thread never calls the source. Before the runtime is
     * built; a route with no source ignores it.
     */
    void presetRuntimeAlliance(com.tempo.Alliance alliance);

    /**
     * make this runtime the one its route's {@code RouteHandle} reads: a route command calls it
     * as a run adopts the runtime, which a build on a helper thread does not publish as it
     * constructs it.
     */
    void publishLive();

    /**
     * the robot clock read {@code robotClockS} at this runtime's t=0: a route command calls it
     * as a run starts, so the route's {@code RouteHandle} can answer on the robot clock.
     */
    void clockStartsAt(double robotClockS);

    /** identifies the look-ahead {@link #plannedSamplesAhead} reads, 0 for none. */
    long aheadKey();

    /**
     * the reference pose the route is tracking at {@code nowS} in {@code out3} (x, y,
     * heading); false, and {@code out3} untouched, while it is not driving.
     */
    boolean expectedPoseInto(double nowS, double[] out3);

    boolean resetOdometry();

    /** whether the route starts wherever the robot is: it has no start pose of its own. */
    boolean startsAtLivePose();

    /** whether the route still waits for {@link #startFrom} to name its start. */
    boolean awaitsLiveStart();

    /**
     * start a route with no start pose from {@code live}, the robot's field-frame pose read on
     * the robot loop. Only before the core runtime is built.
     */
    void startFrom(CorePose live);

    /** whether a leg's target is still to be read from its supplier. */
    boolean readsTargetsAtStart();

    /**
     * read each leg's target supplier once, on the robot loop as the run starts: null, or the
     * leg whose supplier answered no target or threw and its console line. Only before the core
     * runtime is built.
     */
    com.tempo.TempoAuto.TargetFailure readTargets();

    CorePose runtimeStartPose();

    /**
     * start the auto clock {@code Condition.matchTime} counts from at {@code autoStartS},
     * in the tick time base, instead of at the first tick. Ignored once the route has ticked.
     */
    void anchorAutoClock(double autoStartS);

    /**
     * the robot code has just reset odometry to {@link #runtimeStartPose}, the pose getter
     * having reported {@code before} just before it; the route rests until the getter shows
     * the reset, for up to 0.5 s. Ignored once the route has ticked.
     */
    void awaitStartReset(CorePose before);

    /** the config the route was built against, or null when Tempo was not configured. */
    com.tempo.config.TempoConfig builtConfig();

    /**
     * whether the core runtime is built from the route {@code now} names: compared before a
     * start adopts it, with what it was built from once built, else with what it will be built
     * from where that is fixed already; false where neither is.
     */
    boolean builds(RouteKey now);

    /** whether {@link #builds} can answer for {@code now} without serializing a route. */
    boolean comparesNow(RouteKey now);

    /** the game pack the core runtime was built on, or null until it is built. */
    Object builtPack();

    /** the first leg's runOnFailure recovery, or null. */
    com.tempo.internal.commands.Lifecycle firstLegRecovery();
    /**
     * ask the core for exactly the logging items in {@code mask}, one bit per item in the order
     * of {@link LogWiring}; carried into a runtime built later.
     */
    void setLogMask(int mask);

    /**
     * the core's logging frame at {@code nowS} into {@code frame}, and its queued events, oldest
     * first, into {@code events} with their text in {@code text}, as {@code tempo_auto_log_v1}
     * writes them; returns the events written.
     */
    int readLog(double nowS, double[] frame, double[] events, byte[] text);

    /**
     * the zones the current leg plans around into {@code points} and {@code names}, as
     * {@code tempo_auto_log_zones_v1} writes them, with the sizes they take in {@code sizes};
     * returns the zone count, or -1 with no runtime.
     */
    int logZones(double[] points, byte[] names, int[] sizes);

    /**
     * have the core runtime, once it is built, end the route moving into the next drive the
     * flow request {@code request} answers ({@link ComposerAccess#flowRequest}); a null answer
     * ends it at rest.
     */
    void flowRequest(java.util.function.Supplier<ComposerAccess.FlowRequest> request);

    /**
     * start the first leg from the robot moving at the field-frame velocity and turn rate the
     * route before it left, before the first tick: whether the route flows in.
     */
    boolean flowIn(double vxMps, double vyMps, double omegaRadS);

    /**
     * plan the first leg ahead from {@code state}, x, y, heading, vx, vy and turn rate in the
     * runtime frame: whether it was asked for.
     */
    boolean expectEntry(double[] state);

    /**
     * where the route's last plan hands the robot to the next drive, or null: x, y, heading,
     * vx, vy, turn rate, the last leg's moving handover distance, and 1 where the next drive
     * is the next route itself or 0 where it is a drive to that route's start.
     */
    double[] plannedExit();

    /**
     * vx, vy, turn rate and the moving handover distance the route left as it ended moving
     * into the next drive, then 1 where the core flowed it into the next route itself or 0
     * where into a drive to that route's start; null where it ended at rest or still runs.
     */
    double[] flowedOut();
}
