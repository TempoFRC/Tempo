package com.tempo;

import com.tempo.internal.CorePose;

import com.tempo.internal.Point2d;
import com.tempo.internal.TempoNativeFast;

import java.nio.charset.StandardCharsets;
import java.util.List;
import java.util.OptionalDouble;

/**
 * Per-tick evaluator for a segment's reactive {@link Aim}s. Owned by the
 * {@link Replanner} for the active segment; called every tick with the live robot
 * pose to produce the {@code heading_override_rad} value fed to the native follower.
 *
 * <p>each tick it checks every aim's activation. Once armed, an aim stays armed for
 * the rest of the segment, until the progress reaches the end of its window
 * ({@link Aim#untilFraction()}), after which it never arms again, or, for an aim on a
 * state condition ({@code inside}, {@code when}, {@code always}), until the condition
 * stops holding, after which it arms again when the condition holds again. The active
 * aim is the most recently armed one, tracked by activation order. Its heading is
 * resolved via {@link Aim#resolveHeadingRad(CorePose)}; if a {@link Aim#turnRateRadS()}
 * cap is set the commanded override is slewed toward that resolved value at no more
 * than the cap. A change of steering slews as the core's {@code AimState::command}
 * does: see {@link #overrideRad(CorePose, double)}. On a mecanum robot the wheels bound
 * the turn: the heading then follows that command one limited step at a time, as the
 * core's {@code AimState::command_limited} does.
 *
 * <p>if no aim is armed, {@link #overrideRad(CorePose, double)} returns
 * {@link Double#NaN}: the sentinel telling the native side to use the baked
 * deterministic heading profile.
 *
 * <h2>Activation semantics</h2>
 * <ul>
 *   <li>{@link Aim#from(double)}: segment progress &ge; the fraction. Progress is
 *       the fraction of distance along the planned path the robot has covered, 0
 *       leaving the previous waypoint and 1 arriving, measured by the core from the
 *       robot's foot point on the active plan. After a replan it reads against the
 *       new plan; an armed aim stays armed. The auto runtime arms {@code from} on the
 *       same measure, read from the same function.</li>
 *   <li>{@code Condition.when(predicate)}: armed while the predicate returns true.</li>
 *   <li>{@code Condition.inside(id)}: armed while the pose is inside the named zone.</li>
 *   <li>{@code Condition.always()}: armed immediately.</li>
 *   <li>{@code Condition.passed(id)}: the robot's projection onto the start->end
 *       axis, 0 at the start and 1 at the end, reaches the projection of the named
 *       pack element's center, the measure a route's {@code run(passed(...))} uses
 *       (latched). A route also arms it when its leg arrives. This evaluator sees no
 *       arrival, so it stands in the point where the robot's projection comes within
 *       {@code endToleranceM} of the end: an element at or past the end, or closer to
 *       it than {@code endToleranceM}, arms there. {@link Replanner} passes the
 *       config's default translation tolerance.</li>
 *   <li>{@code Condition.entered(id)}: the pose is inside the named zone (rising edge).</li>
 *   <li>{@code Condition.exited(id)}: the pose has left the named zone after having
 *       been inside it (falling edge).</li>
 * </ul>
 * other {@link Condition} kinds are rejected at authoring time by
 * {@code Composer.aimTarget(Condition, ...)}, so they never reach here. A near and a
 * combination are tested by the auto runtime's core inside a route; this evaluator has no
 * core to ask and never arms on them.
 *
 * <p>Field-event conditions ({@code passed/entered/exited}) consult the active
 * {@link GamePack}. Pack geometry (zones, element bounds) lives in the authored
 * (pack) frame, but the runtime robot pose and the segment endpoints are in the
 * runtime frame when the auto is mirrored for the opposite alliance. When
 * {@code flipCenter} is non-null (mirrored run) the query inputs are mirrored
 * back to the pack frame before consulting the pack (the same bridge
 * {@code TempoAuto.flipKeepIn} uses for keep-in regions), so {@code entered /
 * exited / passed(id)} fire correctly on both alliances.
 */
final class AimEvaluator {

    private boolean plannedAims = false;
    private boolean fixedAimsPlanned = true;
    private boolean followingPlan = true;
    private double rotationToleranceRad = Math.toRadians(3.0);
    private PlannedHeading plannedRate = nowS -> 0.0;

    void rejoinFrom(PlannedHeading rate, double toleranceRad) {
        plannedRate = rate;
        rotationToleranceRad = toleranceRad;
    }

    static boolean isPlanned(Aim aim) {
        return (aim.condition() == null || aim.condition().kind() == Condition.Kind.ALWAYS) && (aim.kind() == Aim.Kind.HEADING
            || aim.kind() == Aim.Kind.TOWARD_POINT || aim.kind() == Aim.Kind.TOWARD_POSE);
    }

    void planFixedAims() { planFixedAims(true); }
    void planFixedAims(boolean fixed) { plannedAims = true; fixedAimsPlanned = fixed; }

    private final List<Aim> aims;
    private final GamePack pack;
    private final Point2d segStart;
    private final Point2d segEnd;
    private final double segLenM;
    // where the robot stands along the drive's planned path, as a fraction of its
    // distance. Read only while an aim waits on from(fraction).
    private Progress progress = (pose, nowS) -> 0.0;
    // Non-null only when the auto is mirrored (opposite alliance). Pack queries
    // mirror their inputs back through this center to reach the authored frame.
    private final Point2d flipCenter;
    private final int flipSymmetry; // pack symmetry code (C5); 0 when not flipped

    // the order in which each aim armed, 0 while it is not armed. The most recent steers.
    private final int[] armedOrder;
    // an aim whose window has ended; it never arms again on this plan.
    private final boolean[] retired;
    // this tick's answer for an aim on a state condition (inside, when, always), read
    // once and used both to arm the aim and to release it.
    private final boolean[] holds;
    private int nextOrder = 1;

    // entered/exited edge tracking: was the pose inside the zone last tick? Seeded
    // in the constructor from the pose the plan starts at, so an aim armed on
    // entered(zone) arms on the crossing and not on the leg merely beginning inside
    // the zone. Condition.inside(zone) is the leaf for that, and it keeps no state.
    private final boolean[] wasInsideZone;

    // Slew state for the currently-commanded override (NaN = none yet). lastCapRadS
    // and handoffRateRadS are NaN for none; a handoff rate is set while a change of
    // steering is still slewing toward its new heading.
    private double lastCommandedRad = Double.NaN;
    private int lastActiveIdx = -1;
    private double lastCapRadS = Double.NaN;
    private double handoffRateRadS = Double.NaN;
    private double lastTickS = Double.NaN;
    // the robot's angular-velocity limit for handoffs; +infinity for none.
    private final double maxRateRadS;
    // the plan's own heading at a time, without any override; NaN when unknown.
    private PlannedHeading planned = nowS -> Double.NaN;
    // the wheels' bound on the turn at a time; none until a mecanum replanner sets it.
    private TurnLimit turnLimit = (nowS, out) -> false;
    // the turn rate (rad/s) of the last limited command.
    private double lastRateRadS = 0.0;
    // this tick's turn limit [rate rad/s, acceleration rad/s^2] and limited step
    // [heading rad, rate rad/s], reused every tick.
    private final double[] limit = new double[2];
    private final double[] step = new double[2];

    // Pack queries, resolved once for the segment. An aim is evaluated on every tick
    // until it arms, so an aim waiting on a zone it has not reached asks the pack for
    // the whole leg: the id bytes, the query point and the element projection below
    // are what that ask costs after the first tick.
    private final byte[][] eventIdBytes;
    // The robot's projection onto the segment at which each passed(id) aim fires, NaN
    // where it never can (no pack, a zero-length segment, or an id the pack does not
    // answer to).
    private final double[] passedThreshold;
    private final com.tempo.internal.CPoint2d.ByValue queryPoint =
        new com.tempo.internal.CPoint2d.ByValue();
    // the query point's memory (x_m, y_m), written directly: see insideZone.
    private final java.nio.ByteBuffer queryPointBytes = queryPoint.getPointer()
        .getByteBuffer(0, queryPoint.size()).order(java.nio.ByteOrder.nativeOrder());

    AimEvaluator(
            List<Aim> aims, GamePack pack,
            Point2d segStart, Point2d segEnd, Point2d flipCenter, double endToleranceM) {
        this(aims, pack, segStart, segEnd, flipCenter, endToleranceM, Double.POSITIVE_INFINITY);
    }

    /**
     * @param maxRateRadS the robot's angular-velocity limit, which a handoff between
     *     aims slews at when neither aim carries a cap; not positive or not finite for none
     */
    AimEvaluator(
            List<Aim> aims, GamePack pack,
            Point2d segStart, Point2d segEnd, Point2d flipCenter, double endToleranceM,
            double maxRateRadS) {
        this.maxRateRadS = maxRateRadS > 0.0 && Double.isFinite(maxRateRadS)
            ? maxRateRadS : Double.POSITIVE_INFINITY;
        this.aims = aims;
        this.pack = pack;
        this.segStart = segStart;
        this.segEnd = segEnd;
        this.flipCenter = flipCenter;
        this.flipSymmetry = flipCenter != null ? pack.symmetryCode() : 0;
        // insideZone(...) writes the query point's memory itself, as the replanner does
        // its tick pose, so JNA's reflective write of the argument stays off.
        queryPoint.setAutoWrite(false);
        this.segLenM = segStart.distanceTo(segEnd);
        int n = aims.size();
        this.armedOrder = new int[n];
        this.retired = new boolean[n];
        this.holds = new boolean[n];
        this.wasInsideZone = new boolean[n];
        this.eventIdBytes = new byte[n][];
        this.passedThreshold = new double[n];
        java.util.Arrays.fill(this.passedThreshold, Double.NaN);
        for (int i = 0; i < n; i++) {
            Condition c = aims.get(i).condition();
            if (pack == null || c == null || c.eventName() == null) {
                continue;
            }
            switch (c.kind()) {
                case ENTERED, EXITED, INSIDE ->
                    eventIdBytes[i] = c.eventName().getBytes(StandardCharsets.UTF_8);
                case PASSED -> passedThreshold[i] = passedThreshold(c.eventName(), endToleranceM);
                default -> { }
            }
        }
        if (pack != null) {
            for (int i = 0; i < n; i++) {
                Condition c = aims.get(i).condition();
                if (eventIdBytes[i] == null || c.kind() == Condition.Kind.INSIDE) {
                    continue;
                }
                this.wasInsideZone[i] = insideZone(i, segStart.xM(), segStart.yM());
            }
        }
    }

    /**
     * the robot's projection onto the segment axis at which a passed(id) aim fires: the
     * named element's center projected onto the axis, no later than the point
     * {@code endToleranceM} short of the end. Both the element and the segment are fixed
     * for the life of the evaluator, so the threshold is too.
     */
    private double passedThreshold(String id, double endToleranceM) {
        if (segLenM < 1e-9) {
            return Double.NaN;
        }
        double[] b = pack.elementBounds(id);
        if (b == null) {
            return Double.NaN;
        }
        // Element bounds are in the authored (pack) frame; mirror the segment axis
        // back to that frame so the projection mixes a single coordinate frame.
        Point2d start = packFramePoint(segStart);
        Point2d end = packFramePoint(segEnd);
        double cx = (b[0] + b[2]) / 2.0;
        double cy = (b[1] + b[3]) / 2.0;
        double dx = end.xM() - start.xM();
        double dy = end.yM() - start.yM();
        double t = ((cx - start.xM()) * dx + (cy - start.yM()) * dy)
            / (segLenM * segLenM);
        return Math.min(Math.max(t, 0.0), 1.0 - endToleranceM / segLenM);
    }

    /**
     * the robot's projection onto the segment axis, 0 at the start and 1 at the end. A
     * mirror is an isometry, so the runtime-frame projection equals the pack-frame one.
     */
    private double robotProjection(CorePose pose) {
        double dx = segEnd.xM() - segStart.xM();
        double dy = segEnd.yM() - segStart.yM();
        return ((pose.xM() - segStart.xM()) * dx + (pose.yM() - segStart.yM()) * dy)
            / (segLenM * segLenM);
    }

    /** the pack's answer for aim {@code idx}'s zone at a runtime-frame position. */
    private boolean insideZone(int idx, double xM, double yM) {
        double x = xM;
        double y = yM;
        if (flipCenter != null) {
            Point2d authored = Mirroring.flip(new Point2d(x, y), flipCenter, flipSymmetry);
            x = authored.xM();
            y = authored.yM();
        }
        queryPointBytes.putDouble(0, x);
        queryPointBytes.putDouble(8, y);
        return pack.pointInZone(queryPoint, eventIdBytes[idx]);
    }

    /**
     * The fraction of a drive's path distance the robot at {@code pose} has covered,
     * in [0, 1], or NaN when it cannot be read.
     */
    @FunctionalInterface
    interface Progress {
        double fraction(CorePose pose, double nowS);
    }

    /**
     * Read {@code from(fraction)} progress from {@code source}, the replanner driving
     * this segment. Until set, the robot stands at the start of the drive.
     */
    void progressFrom(Progress source) {
        this.progress = java.util.Objects.requireNonNull(source, "source");
    }

    /** the plan's own heading at {@code nowS} without any override, NaN when unknown. */
    @FunctionalInterface
    interface PlannedHeading {
        double headingRad(double nowS);
    }

    /**
     * read the planned heading a released or retired aim slews back to from
     * {@code source}, the replanner driving this segment. Until set it is unknown, and
     * the plan takes over at once when the last aim stops steering.
     */
    void plannedFrom(PlannedHeading source) {
        this.planned = java.util.Objects.requireNonNull(source, "source");
    }

    /**
     * the bound a mecanum robot's wheels leave an aim's turn over the loop that starts at
     * {@code nowS}.
     */
    @FunctionalInterface
    interface TurnLimit {
        /**
         * write [rate rad/s, acceleration rad/s^2] to {@code out} and return true, or
         * return false when the turn has no such bound.
         */
        boolean at(double nowS, double[] out);
    }

    /**
     * read the turn limit from {@code source}, the replanner driving this segment. Until
     * set the turn has no bound beyond the aims' caps and the robot's limit.
     */
    void turnLimitFrom(TurnLimit source) {
        this.turnLimit = java.util.Objects.requireNonNull(source, "source");
    }

    /** True if there is at least one reactive aim to evaluate. */
    boolean isEmpty() {
        return aims.isEmpty();
    }

    /**
     * the heading override (radians) for this tick, or {@link Double#NaN} when no
     * aim steers (use the baked deterministic heading). When the last aim stops
     * steering the override slews back to the planned heading before it returns NaN.
     *
     * @param pose the live robot pose (runtime frame)
     * @param nowS wall-clock seconds, for turn-rate slewing
     */
    double overrideRad(CorePose pose, double nowS) {
        if (aims.isEmpty()) {
            return Double.NaN;
        }
        double covered = Double.NaN;
        for (int i = 0; i < aims.size(); i++) {
            Aim aim = aims.get(i);
            if (!retired[i] && (aim.untilFraction() != null
                    || armedOrder[i] == 0 && aim.atFraction() != null)) {
                covered = progress.fraction(pose, nowS);
                break;
            }
        }
        for (int i = 0; i < aims.size(); i++) {
            if (isState(aims.get(i))) {
                holds[i] = stateHolds(aims.get(i), i, pose);
            }
        }

        // arm any newly-firing activations, the latest taking precedence.
        for (int i = 0; i < aims.size(); i++) {
            if (armedOrder[i] > 0 || retired[i]) {
                continue;
            }
            if (isState(aims.get(i)) ? holds[i] : fires(aims.get(i), i, pose, covered)) {
                armedOrder[i] = nextOrder++;
            }
        }

        // retire armed aims whose window has ended, and release state-condition aims
        // whose condition stopped holding; a released aim arms again when it holds.
        for (int i = 0; i < aims.size(); i++) {
            Double until = aims.get(i).untilFraction();
            if (armedOrder[i] > 0 && until != null && covered >= until) {
                armedOrder[i] = 0;
                retired[i] = true;
            }
        }
        for (int i = 0; i < aims.size(); i++) {
            if (armedOrder[i] > 0 && isState(aims.get(i)) && !holds[i]) {
                armedOrder[i] = 0;
            }
        }

        int active = -1;
        int bestOrder = 0;
        for (int i = 0; i < aims.size(); i++) {
            if (armedOrder[i] > bestOrder) {
                bestOrder = armedOrder[i];
                active = i;
            }
        }
        if (plannedAims) {
            double heading = planned.headingRad(nowS);
            double rate = plannedRate.headingRad(nowS);
            double dt = Double.isNaN(lastTickS) ? 0.0 : Math.max(0.0, nowS - lastTickS);
            double rateTolerance = turnLimit.at(nowS, limit) ? limit[1] * dt : Double.POSITIVE_INFINITY;
            if ((active < 0 || fixedAimsPlanned && isPlanned(aims.get(active))) && (followingPlan
                    || Math.abs(wrapPi(lastCommandedRad - heading)) <= rotationToleranceRad
                    && Math.abs(lastRateRadS - rate) <= rateTolerance + 1e-9)) {
                followingPlan = true;
                lastCommandedRad = heading;
                lastRateRadS = rate;
                lastTickS = nowS;
                lastActiveIdx = active;
                lastCapRadS = active < 0 || aims.get(active).turnRateRadS() == null
                    ? Double.NaN : aims.get(active).turnRateRadS();
                handoffRateRadS = Double.NaN;
                return Double.NaN;
            }
            followingPlan = false;
        }
        return commandLimited(active, pose, nowS);
    }

    /**
     * the core's {@code AimState::command_limited}: {@link #command} when the turn has no
     * limit this tick. Under a limit the heading follows the command one limited step at
     * a time ({@code tempo_aim_limited_step_v1}, the core's own arithmetic), from the
     * heading last commanded or, when the plan was steering, from the planned heading at
     * rest. While a limited heading has not yet returned to the planned heading it keeps
     * steering there.
     */
    private double commandLimited(int active, CorePose pose, double nowS) {
        if (!turnLimit.at(nowS, limit)) {
            return command(active, pose, nowS);
        }
        double previous = lastCommandedRad;
        double dt = Double.isNaN(lastTickS) ? 0.0 : Math.max(0.0, nowS - lastTickS);
        double commanded = command(active, pose, nowS);
        double plannedRad = Double.isNaN(previous) || Double.isNaN(commanded)
            ? planned.headingRad(nowS) : Double.NaN;
        double from = Double.isNaN(previous) ? plannedRad : previous;
        double lastRate = Double.isNaN(previous) ? 0.0 : lastRateRadS;
        double target = commanded;
        if (Double.isNaN(commanded)) {
            // the plan steers again once the limited heading reaches it.
            if (Double.isNaN(from) || Double.isNaN(plannedRad)
                    || Math.abs(wrapPi(plannedRad - from)) <= 1e-9 && Math.abs(lastRate) <= 1e-9) {
                lastRateRadS = 0.0;
                return Double.NaN;
            }
            target = plannedRad;
        }
        if (Double.isNaN(from)) {
            lastRateRadS = 0.0;
            return commanded;
        }
        TempoNativeFast.tempo_aim_limited_step_v1(
            from, target, lastRate, dt, limit[0], limit[1], step);
        lastCommandedRad = step[0];
        lastRateRadS = step[1];
        lastTickS = nowS;
        return step[0];
    }

    /**
     * the heading command for this tick, the core's {@code AimState::command}: a change
     * of steering never steps the heading. A handoff between aims slews at the incoming
     * aim's cap, else the outgoing aim's cap, else the robot's limit; when the last aim
     * stops steering the heading slews back to the planned heading at the outgoing cap
     * or that limit, and the plan takes over once it is reached. An aim that starts
     * while the plan steers, arms again, or has its live value return slews from the
     * planned heading at its cap or the limit; with no limit and no cap, or no known
     * planned heading, it takes its heading at once. A live aim with no value this tick
     * slews back to the planned heading and stays armed.
     */
    private double command(int active, CorePose pose, double nowS) {
        double dt = Double.isNaN(lastTickS) ? 0.0 : Math.max(0.0, nowS - lastTickS);
        double previous = lastCommandedRad;
        if (active < 0) {
            if (Double.isNaN(previous)) {
                handBack(nowS);
                return Double.NaN;
            }
            double plannedRad = planned.headingRad(nowS);
            if (Double.isNaN(plannedRad)) {
                handBack(nowS);
                return Double.NaN;
            }
            if (lastActiveIdx >= 0) {
                handoffRateRadS = Double.isNaN(lastCapRadS) ? maxRateRadS : lastCapRadS;
                lastActiveIdx = -1;
                lastCapRadS = Double.NaN;
            }
            double rate = Double.isNaN(handoffRateRadS) ? maxRateRadS : handoffRateRadS;
            double commanded = slew(previous, plannedRad, rate, dt);
            if (commanded == plannedRad) {
                handBack(nowS);
                return Double.NaN;
            }
            lastCommandedRad = commanded;
            lastTickS = nowS;
            return commanded;
        }
        Aim aim = aims.get(active);
        Double capped = aim.turnRateRadS();
        double cap = capped != null && capped > 0.0 ? capped : Double.NaN;
        OptionalDouble resolved = plannedAims && fixedAimsPlanned && isPlanned(aim)
            ? OptionalDouble.of(planned.headingRad(nowS)) : aim.resolveHeadingRad(pose);
        if (resolved.isEmpty()) {
            // no value this tick: slew back to the plan's heading as a retiring aim
            // does, keeping the aim armed for when its value returns.
            double plannedRad = Double.isNaN(previous) ? Double.NaN : planned.headingRad(nowS);
            if (Double.isNaN(previous) || Double.isNaN(plannedRad)) {
                lastTickS = nowS;
                return Double.NaN;
            }
            lastActiveIdx = active;
            lastCapRadS = cap;
            double rate = Double.isNaN(cap) ? maxRateRadS : cap;
            handoffRateRadS = rate;
            double commanded = slew(previous, plannedRad, rate, dt);
            lastTickS = nowS;
            if (commanded == plannedRad) {
                lastCommandedRad = Double.NaN;
                return Double.NaN;
            }
            lastCommandedRad = commanded;
            return commanded;
        }
        double target = resolved.getAsDouble();
        double start;
        if (Double.isNaN(previous)) {
            // the plan was steering: start from its heading, at the aim's cap or the
            // robot's limit.
            double plannedRad = planned.headingRad(nowS);
            if (Double.isNaN(plannedRad)) {
                handoffRateRadS = Double.NaN;
                start = target;
            } else {
                handoffRateRadS = Double.isNaN(cap) ? maxRateRadS : cap;
                start = plannedRad;
            }
        } else {
            if (lastActiveIdx != active) {
                handoffRateRadS = !Double.isNaN(cap) ? cap
                    : !Double.isNaN(lastCapRadS) ? lastCapRadS
                    : maxRateRadS;
            }
            start = previous;
        }
        double rate = !Double.isNaN(handoffRateRadS) ? handoffRateRadS
            : !Double.isNaN(cap) ? cap : Double.POSITIVE_INFINITY;
        double commanded = slew(start, target, rate, dt);
        if (commanded == target) {
            handoffRateRadS = Double.NaN;
        }
        lastActiveIdx = active;
        lastCapRadS = cap;
        lastCommandedRad = commanded;
        lastTickS = nowS;
        return commanded;
    }

    /**
     * {@code from} moved toward {@code target} by at most {@code rate * dt}: exactly
     * {@code target} once within reach. A rate that is not positive and finite is no limit.
     */
    private static double slew(double from, double target, double rate, double dt) {
        if (!(rate > 0.0 && Double.isFinite(rate))) {
            return target;
        }
        double maxStep = rate * dt;
        double error = wrapPi(target - from);
        if (Math.abs(error) <= maxStep) {
            return target;
        }
        return wrapPi(from + Math.max(-maxStep, Math.min(maxStep, error)));
    }

    private void handBack(double nowS) {
        lastActiveIdx = -1;
        lastCapRadS = Double.NaN;
        handoffRateRadS = Double.NaN;
        lastCommandedRad = Double.NaN;
        lastTickS = nowS;
    }

    /** true for an aim that steers only while its condition holds. */
    private static boolean isState(Aim aim) {
        Condition c = aim.condition();
        if (c == null || aim.atFraction() != null) {
            return false;
        }
        return switch (c.kind()) {
            case ALWAYS, PREDICATE, INSIDE -> true;
            default -> false;
        };
    }

    private boolean stateHolds(Aim aim, int idx, CorePose pose) {
        Condition c = aim.condition();
        return switch (c.kind()) {
            case ALWAYS -> true;
            case PREDICATE -> c.predicate() != null && c.predicate().getAsBoolean();
            case INSIDE -> eventIdBytes[idx] != null && insideZone(idx, pose.xM(), pose.yM());
            default -> false;
        };
    }

    private boolean fires(Aim aim, int idx, CorePose pose, double progress) {
        Double at = aim.atFraction();
        if (at != null) {
            return progress >= at;
        }
        Condition c = aim.condition();
        if (c == null) {
            return true;
        }
        switch (c.kind()) {
            case ALWAYS:
                return true;
            case PREDICATE:
                return c.predicate() != null && c.predicate().getAsBoolean();
            case ENTERED: {
                if (eventIdBytes[idx] == null) {
                    return false;
                }
                boolean inside = insideZone(idx, pose.xM(), pose.yM());
                boolean rose = !wasInsideZone[idx] && inside;
                wasInsideZone[idx] = inside;
                return rose;
            }
            case INSIDE:
                return eventIdBytes[idx] != null && insideZone(idx, pose.xM(), pose.yM());
            case EXITED: {
                if (eventIdBytes[idx] == null) {
                    return false;
                }
                boolean inside = insideZone(idx, pose.xM(), pose.yM());
                boolean fell = wasInsideZone[idx] && !inside;
                wasInsideZone[idx] = inside;
                return fell;
            }
            case PASSED:
                return robotProjection(pose) >= passedThreshold[idx];
            default:
                return false;
        }
    }

    /** a runtime-frame point mirrored back into the pack (authored) frame when flipped. */
    private Point2d packFramePoint(Point2d p) {
        return flipCenter != null ? Mirroring.flip(p, flipCenter, flipSymmetry) : p;
    }

    private static double wrapPi(double a) {
        return Mirroring.wrapPi(a);
    }
}
