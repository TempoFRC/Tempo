package com.tempo;

import com.tempo.internal.CorePose;
import edu.wpi.first.math.geometry.Pose2d;

import com.tempo.internal.Point2d;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Time;
import com.tempo.internal.NativeHooks;
import com.tempo.internal.commands.Lifecycle;
import com.tempo.internal.ComposerAccess;
import com.tempo.internal.AutoPoses;
import com.tempo.internal.FreezeTransaction;
import com.tempo.internal.SetlistAccess;
import com.tempo.wpi.Setlist;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.IdentityHashMap;
import java.util.List;
import java.util.Map;
import java.util.Objects;
import java.util.OptionalDouble;
import java.util.Optional;
import java.util.concurrent.atomic.AtomicLong;
import java.util.function.Function;
import java.util.function.BooleanSupplier;
import java.util.function.LongUnaryOperator;
import java.util.function.Supplier;
import com.tempo.internal.HeadingSpec;

/**
 * reusable route-section definition for multi-segment autonomous routines.
 *
 * <p>{@link #startAt(Pose2d)} names the start, or {@link Tempo#to(Pose2d)} starts wherever the
 * robot is, and {@link #to(Point2d)} opens a leg.
 * {@code speed(...)} and {@code limits(...)} set defaults for the next leg and later legs.
 * Other leg options follow their {@code to(...)}. First use validates and freezes the definition;
 * every occurrence lowers fresh runtime state.
 */
public final class Composer implements com.tempo.wpi.Step, Auto, com.tempo.wpi.CommandResults.Value {
    private static final AtomicLong NEXT_DEFINITION_ID = new AtomicLong(1);

    static {
        ComposerAccess.installAutoAccess(Composer::directAuto, Composer::fingerprint,
            Composer::freeze);
        ComposerAccess.installAuthorState(route -> route.authorState);
        ComposerAccess.installPoseAccess(Composer::startPoseAt, Composer::endPoseAt,
            route -> route.originAlliance);
        ComposerAccess.installMirror(Field::mirror);
    }
    // Setlist connectors are internal routes; identity 0 is never allocated to an
    // authored Composer, so building one leaves every later authored id unchanged.
    private static final long CONNECTOR_DEFINITION_ID = 0L;
    private static final Object DRIVER_STATION_FRAME = new Object();
    // tests/fixtures/api/pointToPoint.json, messages.resetWithoutStart
    static final String RESET_WITHOUT_START = "[Tempo] a Composer with no start pose starts"
        + " wherever the robot is and has no pose to reset odometry to; give it a start pose or"
        + " stop resetting odometry";
    private static final Object NO_FLIP_FRAME = new Object();
    // the runtime alliance of a mirroring route: whatever Tempo's alliance source answers
    // when the route resolves its frame, never the source installed when it was composed.
    private static final Supplier<Alliance> LIVE_ALLIANCE = Tempo::liveAlliance;

    private volatile AutoPoses.Cached cachedPoses;

    /** the authored start in the current alliance's frame, empty for a live-pose start. */
    @Override
    public Optional<Pose2d> getStartPose() { return poses().start(); }

    /** the last target in the current alliance's frame, empty when its pose is not fixed. */
    @Override
    public Optional<Pose2d> getEndPose() { return poses().end(); }

    private AutoPoses.Cached poses() {
        var config = Tempo.config();
        var pack = Tempo.pack();
        Alliance alliance = Tempo.liveAlliance();
        long revision = AutoPoses.revision();
        AutoPoses.Cached cached = cachedPoses;
        if (cached != null && cached.matches(config, pack, alliance, revision)) return cached;
        cached = new AutoPoses.Cached(config, pack, alliance, revision,
            AutoPoses.answer(startPoseAt(alliance)), AutoPoses.answer(endPoseAt(alliance, true)));
        cachedPoses = cached;
        return cached;
    }

    private CorePose startPoseAt(Alliance current) {
        return Mirroring.resolve(originAlliance,
            runtimeAllianceSupplier == null ? originAlliance : current).pose(startPose);
    }

    private CorePose endPoseAt(Alliance current, boolean firstRoute) {
        List<SegmentSpec> authored = new ArrayList<>(segments);
        if (openLeg != null) authored.add(snapshot(openLeg));
        if (authored.isEmpty()) return null;
        SegmentSpec last = authored.get(authored.size() - 1);
        if (last.targetSupplier() != null || last.arriveWith() != null || last.until() != null
                || !last.aims().isEmpty()
                || (last.rotation().keyframes.isEmpty()
                    && last.followMode().resolvedBase(Tempo.config().isDifferential())
                        == Control.Base.DIFFERENTIAL)) return null;
        OptionalDouble heading = CoreAuthoring.endpointHeading(authored, firstRoute && resetOdometry);
        if (heading.isEmpty()) return null;
        CorePose pose = new CorePose(last.target().xM(), last.target().yM(), heading.getAsDouble());
        return Mirroring.resolve(originAlliance,
            runtimeAllianceSupplier == null ? originAlliance : current).pose(pose);
    }

    private SegmentDefaults defaults = SegmentDefaults.initial();
    private double rotationChainHeadingRad;

    private CorePose startPose;
    // the direction the first leg leaves the start pose in from rest, or null for none.
    private Bias startBias;
    // Tempo.to(...): the route starts wherever the robot is as it runs.
    private boolean startsAtLivePose;
    // a startless route's first to(...) opens the leg its starter drives; until the next to(...),
    // speed(...) and limits(...) reach that open leg as well as the legs after it.
    private boolean starterLegPending;
    private boolean starterLegOpen;
    // whether freezing has compared the legs' limits with Speed.FULL, which it does once
    private boolean limitsChecked;
    private Alliance originAlliance = Alliance.BLUE;
    private Supplier<Alliance> runtimeAllianceSupplier = LIVE_ALLIANCE;
    private boolean resetOdometry;
    // null = not stated: resolved to the config default (Builder.preplanAhead) at freeze.
    private Integer preplanAhead;
    private final List<SegmentSpec> segments = new ArrayList<>();
    // Per-leg authored replanning config, one entry per committed segment (null where
    // the leg took raw ReplanSettings or inherited the global policy). Kept beside the
    // specs rather than inside them because it is authoring input, not runtime state:
    // it is folded into the spec's ReplanSettings at freeze, once Tempo.config() exists.
    private final List<com.tempo.config.ReplanningConfigs> replanConfigs = new ArrayList<>();
    // the replanning configs given to this route that hold a supplier
    private final List<com.tempo.config.ReplanningConfigs> suppliedReplanning =
        new java.util.concurrent.CopyOnWriteArrayList<>();
    private final com.tempo.internal.LegSuppliers.Legs legSuppliers =
        new com.tempo.internal.LegSuppliers.Legs() {
            @Override public boolean frozen() {
                return isFrozen();
            }

            @Override public void readOnLoop() {
                suppliedReplanning.forEach(com.tempo.internal.ConfigAccess::readOnLoop);
            }
        };
    // the Speed each leg's limits came from, null for explicit limits: a level is resolved
    // again against the config each runtime is built from, so live limits reach the route.
    private final List<Speed> speedLevels = new ArrayList<>();
    // per committed leg: whether it carries rotationTarget calls, and aimTarget calls.
    private final List<boolean[]> legRotationRequests = new ArrayList<>();

    private LongUnaryOperator pendingAvoidMaskOp;
    private final List<AvoidZone> customAvoidZones = new ArrayList<>();
    // the leg named by the most recent to(...), still open so that the options
    // written after it bind to it. Committed by the next to(...) or by
    // freezing. Null before the first to(...).
    private SegmentDraft openLeg;
    // a junction authored with stopAtEnd()/waitAtEnd() on the open
    // leg. It describes leaving that leg, so it is carried onto the NEXT segment,
    // whose spec records the junction it was entered through.
    private Junction openLegExitJunction;
    private final FreezeTransaction.ComposerAuthorState authorState;
    // the name named(...) gave, or null for a route that is not a named auto.
    private String autoName;
    // the actions finallyDo added, run in written order however the route ends.
    private final List<Runnable> finallyActions = new ArrayList<>();

    /** Package-private for validation tests; normal code starts with {@link #startAt(Pose2d)}. */
    Composer() {
        this(NEXT_DEFINITION_ID.getAndIncrement());
    }

    private Composer(long definitionIdentity) {
        authorState = new FreezeTransaction.ComposerAuthorState(definitionIdentity);
        authorState.hooks.restore = this::restoreBeforeAhead;
    }

    /** start a Composer at an internal pose, in the authored field frame. */
    static Composer startAt(CorePose pose) {
        if (!Tempo.isReady()) {
            throw new IllegalStateException(
                "[Tempo] no config is applied yet; call Tempo.configure(...) first");
        }
        Composer composer = new Composer();
        composer.setStart(Objects.requireNonNull(pose, "pose"));
        return composer;
    }

    /**
     * start a Composer in the authored field frame.
     *
     * @param pose the start pose, in the authored field frame
     * @return a new Composer starting at that pose
     */
    public static Composer startAt(Pose2d pose) {
        Objects.requireNonNull(pose, "pose");
        return startAt(CorePose.of(pose));
    }

    /**
     * start a Composer at {@code pose} in the authored field frame, leaving it in the
     * direction {@code bias} names. The start bias shapes the first leg as a waypoint's bias
     * does on the leaving side, and applies when the robot starts the route from rest; a
     * moving robot leaves along its velocity. A differential drive leaves along its heading,
     * so its start bias points along the start heading or straight back from it, and any
     * other direction fails the freeze.
     *
     * @param pose the start pose, in the authored field frame
     * @param bias the direction the first leg leaves the start in, from rest
     * @return a new Composer starting at that pose
     */
    public static Composer startAt(Pose2d pose, Bias bias) {
        Objects.requireNonNull(pose, "pose");
        Objects.requireNonNull(bias, "bias");
        Composer composer = startAt(CorePose.of(pose));
        composer.startBias = bias;
        return composer;
    }

    /**
     * start a Composer at ({@code x}, {@code y}) meters facing {@code heading}, leaving it in
     * the direction {@code bias} names, as {@link #startAt(Pose2d, Bias)} does.
     *
     * @param x the start x coordinate, in meters
     * @param y the start y coordinate, in meters
     * @param heading the start heading
     * @param bias the direction the first leg leaves the start in, from rest
     * @return a new Composer starting at that pose
     */
    public static Composer startAt(double x, double y, Rotation2d heading, Bias bias) {
        Objects.requireNonNull(heading, "heading");
        Objects.requireNonNull(bias, "bias");
        Composer composer = startAt(new CorePose(x, y, heading.getRadians()));
        composer.startBias = bias;
        return composer;
    }

    /**
     * start a Composer at ({@code x}, {@code y}) meters facing {@code headingRad} radians,
     * leaving it in the direction {@code bias} names, as {@link #startAt(Pose2d, Bias)} does.
     *
     * @param x the start x coordinate, in meters
     * @param y the start y coordinate, in meters
     * @param headingRad the start heading, in radians
     * @param bias the direction the first leg leaves the start in, from rest
     * @return a new Composer starting at that pose
     */
    public static Composer startAt(double x, double y, double headingRad, Bias bias) {
        Objects.requireNonNull(bias, "bias");
        Composer composer = startAt(new CorePose(x, y, headingRad));
        composer.startBias = bias;
        return composer;
    }

    /**
     * a Composer that starts wherever the robot is when it runs, with no leg yet: what each
     * {@link Tempo#to(Pose2d)} starter opens its first leg on.
     */
    static Composer startless() {
        if (!Tempo.isReady()) {
            throw new IllegalStateException(
                "[Tempo] no config is applied yet; call Tempo.configure(...) first");
        }
        Composer composer = new Composer();
        composer.ensureAuthorable();
        composer.startsAtLivePose = true;
        composer.starterLegPending = true;
        // the heading a holding leg keeps is the robot's as the run starts, filled in then.
        composer.rotationChainHeadingRad = Double.NaN;
        return composer;
    }

    private void setStart(CorePose pose) {
        ensureAuthorable();
        requireOnField(pose.xM(), pose.yM(), "start pose");
        startPose = pose;
        rotationChainHeadingRad = pose.headingRad();
    }

    /**
     * declare the alliance frame in which this routine was authored; the frame
     * its coordinates are read in, and the only thing mirroring needs to know.
     *
     * <p>{@link Alliance#BLUE} or {@link Alliance#RED} marks the routine as authored for
     * that alliance and mirrors its coordinates when the runtime alliance is the other
     * one. The runtime alliance is read when the route is built: on the robot loop while
     * disabled, as the selected auto is planned ahead, or else as the route starts. A route
     * planned ahead for one alliance is planned again if the answer changes before it starts.
     * The answer comes from the {@code isRedAlliance} check given to {@link Tempo#configure},
     * or the Driver Station without one. {@link Alliance#NEUTRAL}
     * marks the routine frame-agnostic, and its coordinates are never mirrored.
     *
     * @param origin the alliance the coordinates are authored for, or {@link Alliance#NEUTRAL} to
     *     never mirror
     * @return this Composer, for chaining
     */
    public Composer originAlliance(Alliance origin) {
        ensureAuthorable();
        originAlliance = Objects.requireNonNull(origin, "origin");
        runtimeAllianceSupplier =
            (origin == Alliance.BLUE || origin == Alliance.RED) ? LIVE_ALLIANCE : null;
        return this;
    }

    /**
     * name an auto before choosing its start: {@code Composer.named("Taxi").startAt(START)}.
     * The builder's start methods register the route with {@link TempoAutos}; its command
     * carries the name. Blank and null names are refused. Another auto under the same name
     * is compared once both definitions are complete, as {@link TempoAutos} describes.
     *
     * @param name the auto's name; not blank
     * @return a builder that takes the route's start pose or first target
     */
    public static NamedBuilder named(String name) {
        return new NamedBuilder(name);
    }

    /** A name awaiting a start pose or a point-to-point target. Each call creates a fresh route. */
    public static final class NamedBuilder {
        private final String name;

        private NamedBuilder(String name) {
            this.name = com.tempo.internal.AutoRegistry.requireName(name);
        }

        private Composer register(Composer composer) {
            com.tempo.internal.AutoRegistry.declared(name, composer);
            composer.autoName = name;
            return composer;
        }

        /**
         * Start the named route at {@code pose} in the authored field frame.
         *
         * @param pose the start pose, in the authored field frame
         * @return the new named route
         */
        public Composer startAt(Pose2d pose) {
            return register(Composer.startAt(pose));
        }

        /**
         * Start the named route at {@code pose}, leaving it along {@code bias}.
         *
         * @param pose the start pose, in the authored field frame
         * @param bias the direction the first leg leaves the start in, from rest
         * @return the new named route
         */
        public Composer startAt(Pose2d pose, Bias bias) {
            return register(Composer.startAt(pose, bias));
        }

        /**
         * Start the named route at ({@code x}, {@code y}) facing {@code heading}, along
         * {@code bias}.
         *
         * @param x the start x coordinate, in meters
         * @param y the start y coordinate, in meters
         * @param heading the start heading
         * @param bias the direction the first leg leaves the start in, from rest
         * @return the new named route
         */
        public Composer startAt(double x, double y, Rotation2d heading, Bias bias) {
            return register(Composer.startAt(x, y, heading, bias));
        }

        /**
         * Start the named route at ({@code x}, {@code y}) facing {@code headingRad} radians, along
         * {@code bias}.
         *
         * @param x the start x coordinate, in meters
         * @param y the start y coordinate, in meters
         * @param headingRad the start heading, in radians
         * @param bias the direction the first leg leaves the start in, from rest
         * @return the new named route
         */
        public Composer startAt(double x, double y, double headingRad, Bias bias) {
            return register(Composer.startAt(x, y, headingRad, bias));
        }

        /**
         * Drive from the live pose to {@code target}, as {@link Tempo#to(Pose2d)} does.
         *
         * @param target the pose to drive to, arriving facing its heading
         * @return the new named route
         */
        public Composer to(Pose2d target) {
            return register(Tempo.to(target));
        }

        /**
         * Drive from the live pose to a point with no required heading.
         *
         * @param target the point to drive to, with no heading required there
         * @return the new named route
         */
        public Composer to(edu.wpi.first.math.geometry.Translation2d target) {
            return register(Tempo.to(target));
        }

        /**
         * Drive from the live pose to ({@code x}, {@code y}) in meters.
         *
         * @param x the waypoint's x coordinate, in meters
         * @param y the waypoint's y coordinate, in meters
         * @return the new named route
         */
        public Composer to(double x, double y) {
            return register(Tempo.to(x, y));
        }

        /**
         * Drive from the live pose to ({@code x}, {@code y}), arriving facing {@code heading}.
         *
         * @param x the waypoint's x coordinate, in meters
         * @param y the waypoint's y coordinate, in meters
         * @param heading the heading to arrive facing
         * @return the new named route
         */
        public Composer to(double x, double y, Rotation2d heading) {
            return register(Tempo.to(x, y, heading));
        }

        /**
         * Drive from the live pose to {@code target}, shaping the curve with {@code bias}.
         *
         * @param target the pose to drive to, arriving facing its heading
         * @param bias the curve shape through the waypoint
         * @return the new named route
         */
        public Composer to(Pose2d target, Bias bias) {
            return register(Tempo.to(target, bias));
        }

        /**
         * Drive from the live pose to a point, shaping the curve with {@code bias}.
         *
         * @param target the point to drive to, with no heading required there
         * @param bias the curve shape through the waypoint
         * @return the new named route
         */
        public Composer to(edu.wpi.first.math.geometry.Translation2d target, Bias bias) {
            return register(Tempo.to(target, bias));
        }

        /**
         * Drive from the live pose to ({@code x}, {@code y}), shaping the curve with {@code bias}.
         *
         * @param x the waypoint's x coordinate, in meters
         * @param y the waypoint's y coordinate, in meters
         * @param bias the curve shape through the waypoint
         * @return the new named route
         */
        public Composer to(double x, double y, Bias bias) {
            return register(Tempo.to(x, y, bias));
        }

        /**
         * Drive from the live pose to a heading at ({@code x}, {@code y}) with {@code bias}.
         *
         * @param x the waypoint's x coordinate, in meters
         * @param y the waypoint's y coordinate, in meters
         * @param heading the heading to arrive facing
         * @param bias the curve shape through the waypoint
         * @return the new named route
         */
        public Composer to(double x, double y, Rotation2d heading, Bias bias) {
            return register(Tempo.to(x, y, heading, bias));
        }

        /**
         * Drive to the field-frame pose supplied once as the command starts.
         *
         * @param target answers the field-frame pose to drive to, read once as the command starts
         * @return the new named route
         */
        public Composer to(PoseSupplier target) {
            return register(Tempo.to(target));
        }

        /**
         * Drive to the field-frame point supplied once as the command starts.
         *
         * @param target answers the field-frame point to drive to, read once as the command starts
         * @return the new named route
         */
        public Composer to(Supplier<edu.wpi.first.math.geometry.Translation2d> target) {
            return register(Tempo.to(target));
        }
    }

    /**
     * run {@code action} once as this route ends, however it ends: it arrived, it was
     * interrupted, a leg gave up and the route ran out, or the auto holding it ended. Several
     * run in the order written, after the route's last {@code runAfter}. It belongs to the
     * whole route, wherever it is written.
     *
     * @param action the action to run once as the route ends
     * @return this Composer, for chaining
     */
    public Composer finallyDo(Runnable action) {
        ensureAuthorable();
        finallyActions.add(Objects.requireNonNull(action, "action"));
        return this;
    }

    /** the actions {@link #finallyDo} added, in written order. */
    List<Runnable> finallyActions() {
        return List.copyOf(finallyActions);
    }

    /**
     * configure whether the runtime resets odometry to the authored start.
     *
     * @param reset whether to reset odometry to the authored start pose as the route starts; a
     *     route does not reset it unless set
     * @return this Composer, for chaining
     */
    public Composer resetOdometry(boolean reset) {
        ensureAuthorable();
        resetOdometry = reset;
        return this;
    }

    /**
     * keep up to {@code n} future planning units ready while driving, for this route only,
     * an inline override of the config-level default
     * ({@code TempoConfig...preplanAhead(n)}, which itself defaults to 2). Negative values
     * clamp to zero.
     *
     * @param n how many future planning units to keep ready; negative values clamp to zero
     * @return this Composer, for chaining
     */
    public Composer preplanAhead(int n) {
        ensureAuthorable();
        preplanAhead = Math.max(0, n);
        return this;
    }

    // Speed and limits apply to the next leg and persist until changed; on a route a
    // Tempo.to(...) starter began, they also reach the leg it opened until the next to(...).
    // Control, gains, replanning, curve and extension also update the open leg. Hooks,
    // facing and routing apply to the open leg only.

    /**
     * Hardware-derived limits for the next {@code to(...)} and every later leg,
     * until changed. The open leg keeps its limits, except the leg a
     * {@link Tempo#to(Pose2d)} starter opened, which takes them until the route's next
     * {@code to(...)}: {@code Tempo.to(HUB).speed(Speed.HALF)} drives to the hub at half speed.
     * See {@link Speed}. The level is resolved again each time Tempo builds the route, so a
     * live speed limit in the config reaches it.
     *
     * <pre>{@code
     * Composer.startAt(START)
     *     .speed(Speed.FULL)
     *     .to(A)
     *     .speed(Speed.CAREFUL)
     *     .to(B)
     * }</pre>
     *
     * @param level the named speed level
     * @return this Composer, for chaining
     */
    public Composer speed(Speed level) {
        ensureAuthorable();
        Objects.requireNonNull(level, "level");
        limits(level.constraints());
        defaults.speedLevel = level;
        if (starterLegOpen && openLeg != null) {
            openLeg.values.speedLevel = level;
        }
        return this;
    }

    /**
     * SI limits for the next {@code to(...)} and every later leg, until changed, and for the
     * leg a {@link Tempo#to(Pose2d)} starter opened until the route's next {@code to(...)}.
     * Velocity is m/s; acceleration and centripetal acceleration are m/s^2.
     * All three values must be finite and positive. Boundary velocities default
     * to zero and the optional steering-rate cap is disabled. The leg's plan keeps within them,
     * and the speed Tempo commands stays within the velocity. Feedback that makes up a lag or
     * a push may ask for more acceleration than these, up to the drivetrain's ceilings: its
     * wheel free speed, the motor force at the current limit and wheel grip. A value above the
     * robot's {@code Speed.FULL} is lowered to it.
     *
     * @param maxVelocityMps the maximum velocity, in meters per second; finite and positive
     * @param maxAccelerationMps2 the maximum acceleration, in meters per second squared; finite and
     *     positive
     * @param maxCentripetalMps2 the maximum centripetal acceleration, in meters per second squared;
     *     finite and positive
     * @return this Composer, for chaining
     */
    public Composer limits(double maxVelocityMps, double maxAccelerationMps2,
                           double maxCentripetalMps2) {
        ensureAuthorable();
        return limits(new TrajectoryConstraints(
            maxVelocityMps, maxAccelerationMps2, maxCentripetalMps2, 0.0, 0.0));
    }

    /** Sticky SI limits including chassis rotation in rad/s and rad/s^2.
     * Zero angular limits inherit the robot configuration; positive values can lower its caps.
     *
     * @param maxVelocityMps the maximum velocity, in meters per second; finite and positive
     * @param maxAccelerationMps2 the maximum acceleration, in meters per second squared; finite and
     *     positive
     * @param maxCentripetalMps2 the maximum centripetal acceleration, in meters per second squared;
     *     finite and positive
     * @param maxAngularVelocityRadS the maximum chassis angular velocity, in radians per second;
     *     zero inherits the robot's cap
     * @param maxAngularAccelerationRadS2 the maximum chassis angular acceleration, in radians per
     *     second squared; zero inherits the robot's cap
     * @return this Composer, for chaining
     */
    public Composer limits(double maxVelocityMps, double maxAccelerationMps2,
                           double maxCentripetalMps2, double maxAngularVelocityRadS,
                           double maxAngularAccelerationRadS2) {
        return limits(new TrajectoryConstraints(maxVelocityMps, maxAccelerationMps2,
            maxCentripetalMps2, 0.0, 0.0, 0.0, maxAngularVelocityRadS,
            maxAngularAccelerationRadS2));
    }

    /**
     * Full constraints for the next {@code to(...)} and every later leg, until changed.
     * Includes boundary velocities and the optional steering-rate cap.
     * The open leg keeps its limits, except the leg a {@link Tempo#to(Pose2d)} starter opened,
     * which takes them until the route's next {@code to(...)}.
     *
     * @param constraints the full set of limits
     * @return this Composer, for chaining
     */
    public Composer limits(TrajectoryConstraints constraints) {
        ensureAuthorable();
        Objects.requireNonNull(constraints, "constraints");
        defaults.constraints = constraints;
        defaults.speedLevel = null;
        if (starterLegOpen && openLeg != null) {
            openLeg.values.constraints = constraints;
            openLeg.values.speedLevel = null;
        }
        return this;
    }

    /**
     * what happens on arrival at leg targets, one option, named values, used like
     * {@link Speed}. Sticky: applies to the leg it follows and every leg after, until changed.
     *
     * <pre>{@code
     * .to(PICKUP).arrival(Arrival.STOP)        // stop at PICKUP (and each later target)
     * .to(HUB).arrival(Arrival.THROUGH)        // back to driving through
     * .arrival(Arrival.through(0.9))           // explicit carry fraction
     * .arrival(Arrival.pause(Seconds.of(1)))   // stop and hold
     * }</pre>
     *
     * @param arrival what the robot does at each target
     * @return this Composer, for chaining
     */
    public Composer arrival(Arrival arrival) {
        ensureAuthorable();
        Objects.requireNonNull(arrival, "arrival");
        defaults.junction = arrival.junction();
        if (openLeg != null) {
            openLegExitJunction = arrival.junction();
        }
        return this;
    }

    /** Package-private: raw junction override (merged-group tests). */
    Composer junction(Junction junction) {
        ensureAuthorable();
        Objects.requireNonNull(junction, "junction");
        defaults.junction = junction;
        if (openLeg != null) {
            openLeg.values.junction = junction;
        }
        return this;
    }

    private Composer exitJunction(Junction junction) {
        directDraft();  // an exit junction needs a leg to be leaving
        openLegExitJunction = junction;
        return this;
    }

    /**
     * which control law drives the path; sticky: applies from here until changed.
     *
     * @param control the control law that drives the path
     * @return this Composer, for chaining
     */
    public Composer control(Control control) {
        ensureAuthorable();
        Objects.requireNonNull(control, "control");
        defaults.follow = control;
        if (openLeg != null) {
            openLeg.values.follow = control;
        }
        return this;
    }

    /**
     * tracking gains; sticky: apply from here until changed. Null returns to the global gains.
     *
     * @param gains the tracking gains, or {@code null} for the global gains
     * @return this Composer, for chaining
     */
    public Composer gains(FollowerGains gains) {
        ensureAuthorable();
        defaults.gains = gains;
        if (openLeg != null) {
            openLeg.values.gains = gains;
        }
        return this;
    }

    /**
     * tracking gains from a translation and rotation {@link PIDConstants}; sticky.
     *
     * @param translation the translation PID gains
     * @param rotation the rotation PID gains
     * @return this Composer, for chaining
     */
    public Composer gains(PIDConstants translation, PIDConstants rotation) {
        return gains(new FollowerGains(translation, rotation));
    }

    /**
     * replanning policy; sticky: applies from here until changed. A supplier in {@code config}
     * is read when this route is built, and the built route keeps that value. A setting
     * {@code config} does not state follows the robot's config each time the route is built.
     *
     * @param config the replanning config
     * @return this Composer, for chaining
     */
    public Composer replanning(com.tempo.config.ReplanningConfigs config) {
        Objects.requireNonNull(config, "config");
        ensureAuthorable();
        // a copy is kept, not flattened: its Sensitivity scale and its unnamed knobs only mean
        // something against the robot's resolved config, which may not exist yet at authoring
        // time. Resolved at freeze (prepareDefinition).
        com.tempo.config.ReplanningConfigs kept = com.tempo.internal.ConfigAccess.copyOf(config);
        if (com.tempo.internal.ConfigAccess.hasSuppliers(kept)) {
            suppliedReplanning.add(kept);
            com.tempo.internal.LegSuppliers.track(legSuppliers);
        }
        ReplanSettings seed = com.tempo.internal.ConfigAccess.seedOf(kept);
        defaults.replan = seed;
        defaults.replanConfig = kept;
        if (openLeg != null) {
            openLeg.values.replan = seed;
            openLeg.values.replanConfig = kept;
        }
        return this;
    }

    /**
     * replanning policy from raw runtime settings; sticky.
     *
     * @param settings the raw replanning settings, or {@code null} for the global policy
     * @return this Composer, for chaining
     */
    public Composer replanning(ReplanSettings settings) {
        ensureAuthorable();
        defaults.replan = settings;
        defaults.replanConfig = null;
        if (openLeg != null) {
            openLeg.values.replan = settings;
            openLeg.values.replanConfig = null;
        }
        return this;
    }

    /**
     * disable rerouting from here on, so a blocked leg falls behind instead of detouring. Sticky.
     *
     * @return this Composer, for chaining
     */
    public Composer noReplanning() {
        return replanning(ReplanSettings.defaults().disabled());
    }

    /**
     * how the path through targets is smoothed; sticky: applies from here until changed.
     *
     * @param curve how the path through targets is shaped
     * @return this Composer, for chaining
     */
    public Composer curve(CurveStyle curve) {
        ensureAuthorable();
        Objects.requireNonNull(curve, "curve");
        defaults.curve = curve;
        if (openLeg != null) {
            openLeg.values.curve = curve;
        }
        return this;
    }

    /**
     * what the robot sticks out past its frame; sticky: applies from here until changed.
     *
     * @param extension what the robot sticks out past its frame
     * @return this Composer, for chaining
     */
    public Composer extension(RobotExtension extension) {
        ensureAuthorable();
        Objects.requireNonNull(extension, "extension");
        defaults.extension = extension;
        if (openLeg != null) {
            openLeg.values.extension = extension;
        }
        return this;
    }

    /**
     * Give up on this leg after {@code duration} and move on.
     *
     * @param duration how long the leg may drive before it gives up; positive
     * @return this Composer, for chaining
     */
    public Composer giveUpAfter(edu.wpi.first.units.measure.Time duration) {
        Objects.requireNonNull(duration, "duration");
        double seconds = duration.in(edu.wpi.first.units.Units.Seconds);
        requirePositive(seconds, "giveUpAfter");
        directDraft().timeoutS = seconds;
        return this;
    }

    /**
     * end this leg early when {@code trigger} goes true, however far along it is.
     *
     * @param trigger polled each loop; the leg ends when it returns true
     * @return this Composer, for chaining
     */
    public Composer endWhen(BooleanSupplier trigger) {
        Objects.requireNonNull(trigger, "trigger");
        directDraft().until = trigger;
        return this;
    }

    /**
     * run {@code fallback} when this leg fails: the robot stalls, the leg outlives a
     * {@link #giveUpAfter} deadline set on it, the planner finds no route for it, or it ends
     * without driving a crossing it requires. A stall is a robot commanded above 0.15 m/s
     * that closes less than 5 cm on its path for 0.75 s: pinned on a wall, hung on a bump,
     * or caught on another robot. The route continues with the next leg once the fallback
     * starts. The fallback outlives the route: the auto that runs the route keeps running it
     * until it finishes.
     *
     * @param fallbackValue the fallback command, a WPILib {@code Command}
     * @return this Composer, for chaining
     */
    public Composer runOnFailure(Object fallbackValue) {
        Lifecycle fallback = Lifecycle.from(fallbackValue);
        ensureAuthorable();
        Objects.requireNonNull(fallback, "fallback");
        SegmentDraft draft = directDraft();
        // giveUpAfter is the single source of the deadline; the fail case reuses it
        // so the two cannot disagree. Without one, only a stall fires it.
        draft.failCaseTimeoutS = draft.timeoutS;
        draft.failCaseFallback = fallback;
        return this;
    }

    /**
     * how close counts as arrived, for this leg only.
     *
     * <p>the tolerance both ends the leg sooner when the robot arrives ahead of its
     * trajectory clock <em>and</em> holds the leg open when it has not: a leg does not
     * finish on that clock while the robot is outside this tolerance. Widening it
     * therefore lets a leg finish further out; narrowing it makes the leg work harder to
     * close the gap, bounded by {@code giveUpAfter} and by the point where the leg stops
     * closing at all (which reports through {@code RouteHandle.missedSegments()}).
     *
     * @param translation distance from the waypoint that counts as arrived; non-negative
     * @param heading heading error that counts as arrived; non-negative
     * @return this Composer, for chaining
     */
    public Composer arriveWithin(
            edu.wpi.first.units.measure.Distance translation,
            edu.wpi.first.units.measure.Angle heading) {
        Objects.requireNonNull(translation, "translation");
        Objects.requireNonNull(heading, "heading");
        double translationM = translation.in(edu.wpi.first.units.Units.Meters);
        double headingRad = heading.in(edu.wpi.first.units.Units.Radians);
        if (translationM < 0.0 || headingRad < 0.0) {
            throw new IllegalArgumentException("tolerances must be non-negative");
        }
        SegmentDraft draft = directDraft();
        draft.translationToleranceM = translationM;
        draft.rotationToleranceRad = headingRad;
        return this;
    }

    /**
     * hand this waypoint's arrival to {@code command}, the team's own drivetrain command such as
     * a vision align. Tempo drives the leg until it would arrive, then stops commanding the
     * drivetrain and runs {@code command}; when it ends, the robot has arrived. The waypoint's
     * {@code runAfter} commands run next, and the next leg starts from wherever the command
     * left the robot: on the leg Tempo planned from this waypoint when the robot stands near
     * it, and planned afresh otherwise.
     *
     * <p>After the command ends, Tempo steps from the drivetrain's measured speeds within
     * the leg's limits. Without a measured-speed supplier it steps from rest; a final leg
     * with no remaining hooks completes after one zero tick. Braking from motion left by
     * the arrival command requires a finite measured-speed reading.
     *
     * <p>{@code command} may require the drivetrain; it is the one hook that can.
     * {@link #giveUpAfter} still ends the leg, interrupting {@code command} and running
     * {@link #runOnFailure}, and {@link #endWhen} ends it too. Tempo's stall check does not
     * judge the leg while {@code command} drives.
     *
     * @param commandValue the drivetrain command that performs the arrival, a WPILib
     *     {@code Command}
     * @return this Composer, for chaining
     */
    public Composer arriveWith(Object commandValue) {
        Lifecycle command = Lifecycle.from(commandValue);
        return arriveWithAt(null, command);
    }

    /**
     * hand this waypoint's arrival to {@code command} from {@code fraction} of the way here:
     * {@code .to(BRANCH_G).arriveWith(0.85, drive.visionAlign(BRANCH_G))}. {@code fraction} is
     * between 0 (leaving the previous waypoint) and 1 (arriving), measured as
     * {@link Condition#progress(double)} measures it. Otherwise as {@link #arriveWith(Object)}.
     *
     * @param fraction how far along the leg the command takes over, 0 (leaving the previous
     *     waypoint) to 1 (arriving)
     * @param commandValue the drivetrain command that performs the arrival, a WPILib
     *     {@code Command}
     * @return this Composer, for chaining
     */
    public Composer arriveWith(double fraction, Object commandValue) {
        Lifecycle command = Lifecycle.from(commandValue);
        return arriveWithAt(fraction, command);
    }

    /**
     * make a command with {@code factory} as the leg hands over, and let it arrive.
     *
     * <p>An arrival is driven by a command: a {@code factory} that returns anything else is
     * refused as the leg hands over, which ends the auto.
     *
     * @param factory called as the leg hands over, to make the arrival command
     * @return this Composer, for chaining
     */
    public Composer arriveWith(Supplier<?> factory) {
        return arriveWithAt(null, NativeHooks.factory("arriveWith", factory));
    }

    /**
     * make a command with {@code factory} as the leg hands over, and let it arrive.
     *
     * <p>{@code requirements} are the subsystems the command made requires besides the
     * drivetrain; the auto holds them from its freeze.
     *
     * @param factory called as the leg hands over, to make the arrival command
     * @param requirements the subsystems the made command requires besides the drivetrain
     * @return this Composer, for chaining
     */
    public Composer arriveWith(Supplier<?> factory,
            Object... requirements) {
        return arriveWithAt(null, NativeHooks.factory("arriveWith", factory, requirements));
    }

    /**
     * make a command with {@code factory} from {@code fraction} of the way here, and let it arrive.
     *
     * <p>An arrival is driven by a command: a {@code factory} that returns anything else is
     * refused as the leg hands over, which ends the auto.
     *
     * @param fraction how far along the leg the command takes over, 0 (leaving the previous
     *     waypoint) to 1 (arriving)
     * @param factory called as the leg hands over, to make the arrival command
     * @return this Composer, for chaining
     */
    public Composer arriveWith(double fraction, Supplier<?> factory) {
        return arriveWithAt(fraction, NativeHooks.factory("arriveWith", factory));
    }

    /**
     * make a command with {@code factory} from {@code fraction} of the way here, and let it
     * arrive. {@code requirements} are the subsystems the command made requires besides the
     * drivetrain.
     *
     * @param fraction how far along the leg the command takes over, 0 (leaving the previous
     *     waypoint) to 1 (arriving)
     * @param factory called as the leg hands over, to make the arrival command
     * @param requirements the subsystems the made command requires besides the drivetrain
     * @return this Composer, for chaining
     */
    public Composer arriveWith(double fraction, Supplier<?> factory,
            Object... requirements) {
        return arriveWithAt(fraction, NativeHooks.factory("arriveWith", factory, requirements));
    }

    private Composer arriveWithAt(Double fraction, Lifecycle command) {
        SegmentDraft draft = directDraft();
        if (fraction != null && !(fraction >= 0.0 && fraction <= 1.0)) {
            throw new IllegalArgumentException(ArriveWithMessages.fraction(fraction));
        }
        Objects.requireNonNull(command, ArriveWithMessages.COMMAND_MISSING);
        if (draft.arriveWith != null) {
            throw new IllegalStateException(ArriveWithMessages.TWICE);
        }
        draft.arriveWith = command;
        draft.arriveWithFraction = fraction;
        return this;
    }

    /**
     * run {@code command} before this leg starts driving, and wait for it. Several
     * {@code runBefore} hooks on one waypoint run one after another in the order written, each
     * starting as the one before it ends.
     *
     * @param commandValue the command to run, a WPILib {@code Command}
     * @return this Composer, for chaining
     */
    public Composer runBefore(Object commandValue) {
        Lifecycle command = Lifecycle.from(commandValue);
        Objects.requireNonNull(command, "command");
        directDraft().runBefore.add(command);
        return this;
    }

    /**
     * run {@code command} over a window of this leg: start it once the robot has covered
     * {@code from} of the leg's path distance and end it, interrupted, at {@code to}, both
     * fractions in {@code [0, 1]} with {@code from <= to}. A window also ends when the leg ends
     * any other way: by arriving, {@code giveUpAfter}, {@code endWhen} or a timeout.
     * {@code run(0, 1, command)} runs it for the whole drive to this waypoint.
     *
     * @param from where the window starts, as a fraction of distance along the leg's path, 0 to 1
     * @param to where the window ends, as a fraction of distance along the leg's path, 0 to 1, no
     *     less than {@code from}
     * @param commandValue the command to run, a WPILib {@code Command}
     * @return this Composer, for chaining
     */
    public Composer run(double from, double to, Object commandValue) {
        Lifecycle command = Lifecycle.from(commandValue);
        ensureAuthorable();
        Objects.requireNonNull(command, "command");
        validateRunWindow(from, to);
        SegmentDraft draft = directDraft();
        draft.timedTriggers.add(new TimedTrigger(command, from,
            TimedTrigger.TimingMode.PATH_PROGRESS, draft.timedTriggers.size() + 1, to, null));
        return this;
    }

    /**
     * run {@code command} once this leg reaches its target, and wait for it before the next
     * leg drives. Several {@code runAfter} hooks and {@link #waitUntil} waits on one waypoint
     * run one after another in the order written, each starting as the one before it ends:
     * {@code .runAfter(shooter.spinUp()).waitUntil(shooter::atGoal).runAfter(feeder.feed())}.
     * A leg that fails, by {@link #giveUpAfter} or a stall, skips its {@code runAfter} hooks;
     * {@link #runOnFailure} covers that ending. A leg ended by {@link #endWhen} runs them.
     *
     * @param commandValue the command to run, a WPILib {@code Command}
     * @return this Composer, for chaining
     */
    public Composer runAfter(Object commandValue) {
        Lifecycle command = Lifecycle.from(commandValue);
        Objects.requireNonNull(command, "command");
        directDraft().runAfter.add(command);
        return this;
    }

    /**
     * run {@code action} once, before this leg starts driving.
     *
     * <p>A lambda or method reference that returns a {@code boolean} reaches the check
     * overload, which waits; one that returns a command reaches the factory overload.
     *
     * @param action the action to run once
     * @return this Composer, for chaining
     */
    public Composer runBefore(Runnable action) {
        return runBefore(NativeHooks.once(action));
    }

    /**
     * before this leg starts driving, hold the robot still until {@code check} returns true:
     * {@code .runBefore(intake::hasPiece)}.
     *
     * <p>A lambda or method reference that returns a {@code boolean} reaches this overload and
     * waits; one that returns nothing is an action and runs once.
     *
     * @param check polled each loop; the robot holds still until it returns true
     * @return this Composer, for chaining
     */
    public Composer runBefore(BooleanSupplier check) {
        return runBefore(NativeHooks.until(check));
    }

    /**
     * run {@code action} once, as the window from {@code from} to {@code to} of this leg's path
     * distance starts, as {@link #run(double, double, Object)}.
     *
     * <p>A lambda or method reference that returns a {@code boolean} runs here once as an
     * action, and its result is dropped; {@code waitUntil} waits on a check.
     *
     * @param from where the window starts, as a fraction of distance along the leg's path, 0 to 1
     * @param to where the window ends, as a fraction of distance along the leg's path, 0 to 1, no
     *     less than {@code from}
     * @param action the action to run once
     * @return this Composer, for chaining
     */
    public Composer run(double from, double to, Runnable action) {
        return run(from, to, NativeHooks.once(action));
    }

    /**
     * run {@code onStart} as the window from {@code from} to {@code to} of this leg's path
     * distance starts and {@code onEnd} when it ends, as {@link #run(double, double, Object)}
     * ends its command: at {@code to}, when the leg ends, or when a hook that needs the same
     * subsystem takes over.
     *
     * <p>A lambda or method reference that returns a {@code boolean} runs here once as an
     * action, and its result is dropped; {@code waitUntil} waits on a check.
     *
     * @param from where the window starts, as a fraction of distance along the leg's path, 0 to 1
     * @param to where the window ends, as a fraction of distance along the leg's path, 0 to 1, no
     *     less than {@code from}
     * @param onStart the action to run once as the window starts
     * @param onEnd the action to run once as the window ends
     * @return this Composer, for chaining
     */
    public Composer run(double from, double to, Runnable onStart, Runnable onEnd) {
        return run(from, to, NativeHooks.window(onStart, onEnd));
    }

    /**
     * run {@code action} once, when this leg reaches its target.
     *
     * <p>A lambda or method reference that returns a {@code boolean} reaches the check
     * overload, which waits; one that returns a command reaches the factory overload.
     *
     * @param action the action to run once
     * @return this Composer, for chaining
     */
    public Composer runAfter(Runnable action) {
        return runAfter(NativeHooks.once(action));
    }

    /**
     * once this leg reaches its target, hold the robot still until {@code check} returns
     * true: {@code .runAfter(shooter::atGoal)}.
     *
     * <p>A lambda or method reference that returns a {@code boolean} reaches this overload and
     * waits; one that returns nothing is an action and runs once.
     *
     * @param check polled each loop; the robot holds still until it returns true
     * @return this Composer, for chaining
     */
    public Composer runAfter(BooleanSupplier check) {
        return runAfter(NativeHooks.until(check));
    }

    /**
     * run {@code action} once, when {@code when} fires along this leg.
     *
     * <p>A lambda or method reference that returns a {@code boolean} runs here once as an
     * action, and its result is dropped; {@code waitUntil} waits on a check.
     *
     * @param when the condition that fires the trigger
     * @param action the action to run once
     * @return this Composer, for chaining
     */
    public Composer run(Condition when, Runnable action) {
        Objects.requireNonNull(when, "when");
        return run(when, NativeHooks.once(action));
    }

    /**
     * end this leg and run {@code action} once if the leg fails, as {@link #runOnFailure(Object)}.
     *
     * <p>A lambda or method reference that returns a {@code boolean} runs here once as an
     * action, and its result is dropped; {@code waitUntil} waits on a check.
     *
     * @param action the action to run once if the leg fails
     * @return this Composer, for chaining
     */
    public Composer runOnFailure(Runnable action) {
        return runOnFailure(NativeHooks.once(action));
    }

    /**
     * before this leg starts driving, hold the robot still and run {@code setlist}'s steps in
     * place, in order with this leg's other {@code runBefore} hooks. The Setlist must not
     * drive: one with a drive or a drivetrain command fails the freeze. Its
     * {@code finallyDo} actions run as it ends.
     *
     * @param setlist the steps to run; the Setlist must not drive
     * @return this Composer, for chaining
     */
    public Composer runBefore(Setlist setlist) {
        return runBefore(SetlistAccess.setlistHook("runBefore", setlist));
    }

    /**
     * once this leg reaches its target, hold the robot still and run {@code setlist}'s steps
     * in place, in order with this leg's other {@code runAfter} hooks:
     * {@code .to(HUB).runAfter(SHOT)}. The Setlist must not drive, as for
     * {@link #runBefore(Setlist)}.
     *
     * @param setlist the steps to run; the Setlist must not drive
     * @return this Composer, for chaining
     */
    public Composer runAfter(Setlist setlist) {
        return runAfter(SetlistAccess.setlistHook("runAfter", setlist));
    }

    /**
     * run {@code setlist}'s steps once the robot has covered {@code fraction} of this leg's
     * path distance, while it keeps driving: {@code .run(0.8, SHOT)}. They run until they
     * finish or the route ends, as {@link #run(double, Object)}. The Setlist must not drive.
     *
     * @param fraction where the trigger fires, as a fraction of distance along the leg's path, 0 to
     *     1
     * @param setlist the steps to run; the Setlist must not drive
     * @return this Composer, for chaining
     */
    public Composer run(double fraction, Setlist setlist) {
        return run(fraction, SetlistAccess.setlistHook("run", setlist));
    }

    /**
     * run {@code setlist}'s steps over the window from {@code from} to {@code to} of this
     * leg's path distance, ending them, interrupted, at {@code to}, as
     * {@link #run(double, double, Object)}. The Setlist must not drive.
     *
     * @param from where the window starts, as a fraction of distance along the leg's path, 0 to 1
     * @param to where the window ends, as a fraction of distance along the leg's path, 0 to 1, no
     *     less than {@code from}
     * @param setlist the steps to run; the Setlist must not drive
     * @return this Composer, for chaining
     */
    public Composer run(double from, double to, Setlist setlist) {
        return run(from, to, SetlistAccess.setlistHook("run", setlist));
    }

    /**
     * run {@code setlist}'s steps when {@code when} fires along this leg, as
     * {@link #run(Condition, Object)}. The Setlist must not drive.
     *
     * @param when the condition that fires the trigger
     * @param setlist the steps to run; the Setlist must not drive
     * @return this Composer, for chaining
     */
    public Composer run(Condition when, Setlist setlist) {
        Objects.requireNonNull(when, "when");
        return run(when, SetlistAccess.setlistHook("run", setlist));
    }

    /**
     * once this leg reaches its target, hold the robot still until {@code check} returns true,
     * in order with this leg's {@code runAfter} hooks:
     * {@code .to(HUB).runAfter(() -> ss.setGoal(SHOOT)).waitUntil(ss::isShooting)}. A check
     * that never comes true holds the robot here; {@link #waitUntil(BooleanSupplier, Time)}
     * bounds the wait.
     *
     * @param check polled each loop; the robot holds still until it returns true
     * @return this Composer, for chaining
     */
    public Composer waitUntil(BooleanSupplier check) {
        return runAfter(NativeHooks.until(Objects.requireNonNull(check, "check")));
    }

    /**
     * once this leg reaches its target, hold the robot still until {@code check} returns true
     * or {@code timeout} has passed, whichever comes first, in order with this leg's
     * {@code runAfter} hooks. Running out of time is not a failure: the route goes on.
     *
     * @param check polled each loop; the robot holds still until it returns true
     * @param timeout the longest to wait
     * @return this Composer, for chaining
     */
    public Composer waitUntil(BooleanSupplier check, Time timeout) {
        Objects.requireNonNull(timeout, "timeout");
        return runAfter(NativeHooks.until(Objects.requireNonNull(check, "check"),
            timeout.in(edu.wpi.first.units.Units.Seconds)));
    }

    /**
     * run {@code command} while {@code condition} holds, from the start of the drive to this
     * waypoint until the route ends:
     * {@code .runWhile(Condition.near(HUB, Meters.of(2)), shooter.spinUp())}. The command
     * starts on the loop the condition comes to hold and is interrupted on the loop it stops
     * holding or when the route ends, however it ends; it starts again each time the condition
     * comes to hold again. One that finishes on its own waits for the next time. The condition
     * is a state: {@link Condition#near}, {@link Condition#inside},
     * {@link Condition#matchTime}, {@link Condition#when} or a combination of them.
     *
     * @param condition the state to watch, from the start of this leg to the end of the route
     * @param commandValue the command to run, a WPILib {@code Command}
     * @return this Composer, for chaining
     */
    public Composer runWhile(Condition condition, Object commandValue) {
        Lifecycle command = Lifecycle.from(commandValue);
        ensureAuthorable();
        Objects.requireNonNull(condition, "condition");
        Objects.requireNonNull(command, "command");
        Condition watched = Condition.whileHolds(condition);
        requireKnownTriggerElement(condition);
        directDraft().timedTriggers.add(new TimedTrigger(
            command, 0.0, TimedTrigger.TimingMode.CONDITION, 0, null, watched));
        return this;
    }

    /**
     * run {@code onStart} each time {@code condition} comes to hold, as
     * {@link #runWhile(Condition, Object)} starts its command.
     *
     * @param condition the state to watch, from the start of this leg to the end of the route
     * @param onStart the action to run each time {@code condition} comes to hold
     * @return this Composer, for chaining
     */
    public Composer runWhile(Condition condition, Runnable onStart) {
        return runWhile(condition, NativeHooks.window(onStart, null));
    }

    /**
     * run {@code onStart} each time {@code condition} comes to hold and {@code onEnd} each
     * time it stops holding, as {@link #runWhile(Condition, Object)}: {@code onEnd} also runs
     * when the route ends while the condition holds, however the route ends.
     *
     * @param condition the state to watch, from the start of this leg to the end of the route
     * @param onStart the action to run each time {@code condition} comes to hold
     * @param onEnd the action to run each time {@code condition} stops holding, and as the route
     *     ends while it holds
     * @return this Composer, for chaining
     */
    public Composer runWhile(Condition condition, Runnable onStart, Runnable onEnd) {
        return runWhile(condition, NativeHooks.window(onStart, onEnd));
    }

    /**
     * run {@code setlist}'s steps each time {@code condition} comes to hold, and end them,
     * interrupted, when it stops holding, as {@link #runWhile(Condition, Object)}. The Setlist
     * must not drive.
     *
     * @param condition the state to watch, from the start of this leg to the end of the route
     * @param setlist the steps to run; the Setlist must not drive
     * @return this Composer, for chaining
     */
    public Composer runWhile(Condition condition, Setlist setlist) {
        return runWhile(condition, SetlistAccess.setlistHook("runWhile", setlist));
    }

    /**
     * make a command with {@code factory} and run it before this leg drives, and wait for it.
     *
     * <p>A lambda or method reference whose call returns a value, such as
     * {@code () -> motor.setControl(request)}, also reaches this overload. Its call is the
     * action: it runs once as the hook starts, and a value that is not a command is dropped.
     *
     * @param factory called as the hook starts, to make the command it runs
     * @return this Composer, for chaining
     */
    public Composer runBefore(Supplier<?> factory) {
        return runBefore(NativeHooks.factory("runBefore", factory));
    }

    /**
     * make a command with {@code factory} and run it before this leg drives, and wait for it.
     *
     * <p>{@code requirements} are the subsystems the command made requires; the auto holds
     * them from its freeze. A command made that requires another is refused as it is made,
     * which ends the auto.
     *
     * @param factory called as the hook starts, to make the command it runs
     * @param requirements the subsystems the made command requires
     * @return this Composer, for chaining
     */
    public Composer runBefore(Supplier<?> factory,
            Object... requirements) {
        return runBefore(NativeHooks.factory("runBefore", factory, requirements));
    }

    /**
     * make a command with {@code factory} and run it over the window from {@code from} to
     * {@code to} of this leg's path distance, as {@link #run(double, double, Object)}.
     *
     * <p>A lambda or method reference whose call returns a value, such as
     * {@code () -> motor.setControl(request)}, also reaches this overload. Its call is the
     * action: it runs once as the hook starts, and a value that is not a command is dropped.
     *
     * @param from where the window starts, as a fraction of distance along the leg's path, 0 to 1
     * @param to where the window ends, as a fraction of distance along the leg's path, 0 to 1, no
     *     less than {@code from}
     * @param factory called as the hook starts, to make the command it runs
     * @return this Composer, for chaining
     */
    public Composer run(double from, double to, Supplier<?> factory) {
        return run(from, to, NativeHooks.factory("run", factory));
    }

    /**
     * make a command with {@code factory} and run it over the window from {@code from} to
     * {@code to} of this leg's path distance, as {@link #run(double, double, Object)}.
     *
     * <p>{@code requirements} are the subsystems the command made requires; the auto holds
     * them from its freeze. A command made that requires another is refused as it is made,
     * which ends the auto.
     *
     * @param from where the window starts, as a fraction of distance along the leg's path, 0 to 1
     * @param to where the window ends, as a fraction of distance along the leg's path, 0 to 1, no
     *     less than {@code from}
     * @param factory called as the hook starts, to make the command it runs
     * @param requirements the subsystems the made command requires
     * @return this Composer, for chaining
     */
    public Composer run(double from, double to, Supplier<?> factory,
            Object... requirements) {
        return run(from, to, NativeHooks.factory("run", factory, requirements));
    }

    /**
     * make a command with {@code factory} and run it once the robot has covered {@code fraction}
     * of this leg's path distance, as {@link #run(double, Object)}.
     *
     * <p>A lambda or method reference whose call returns a value, such as
     * {@code () -> motor.setControl(request)}, also reaches this overload. Its call is the
     * action: it runs once as the hook starts, and a value that is not a command is dropped.
     *
     * @param fraction where the trigger fires, as a fraction of distance along the leg's path, 0 to
     *     1
     * @param factory called as the hook starts, to make the command it runs
     * @return this Composer, for chaining
     */
    public Composer run(double fraction, Supplier<?> factory) {
        return run(fraction, NativeHooks.factory("run", factory));
    }

    /**
     * make a command with {@code factory} and run it once the robot has covered {@code fraction}
     * of this leg's path distance, as {@link #run(double, Object)}.
     *
     * <p>{@code requirements} are the subsystems the command made requires; the auto holds
     * them from its freeze. A command made that requires another is refused as it is made,
     * which ends the auto.
     *
     * @param fraction where the trigger fires, as a fraction of distance along the leg's path, 0 to
     *     1
     * @param factory called as the hook starts, to make the command it runs
     * @param requirements the subsystems the made command requires
     * @return this Composer, for chaining
     */
    public Composer run(double fraction, Supplier<?> factory,
            Object... requirements) {
        return run(fraction, NativeHooks.factory("run", factory, requirements));
    }

    /**
     * make a command with {@code factory} and run it once this leg arrives, and wait for it.
     *
     * <p>A lambda or method reference whose call returns a value, such as
     * {@code () -> motor.setControl(request)}, also reaches this overload. Its call is the
     * action: it runs once as the hook starts, and a value that is not a command is dropped.
     *
     * @param factory called as the hook starts, to make the command it runs
     * @return this Composer, for chaining
     */
    public Composer runAfter(Supplier<?> factory) {
        return runAfter(NativeHooks.factory("runAfter", factory));
    }

    /**
     * make a command with {@code factory} and run it once this leg arrives, and wait for it.
     *
     * <p>{@code requirements} are the subsystems the command made requires; the auto holds
     * them from its freeze. A command made that requires another is refused as it is made,
     * which ends the auto.
     *
     * @param factory called as the hook starts, to make the command it runs
     * @param requirements the subsystems the made command requires
     * @return this Composer, for chaining
     */
    public Composer runAfter(Supplier<?> factory,
            Object... requirements) {
        return runAfter(NativeHooks.factory("runAfter", factory, requirements));
    }

    /**
     * make a command with {@code factory} and run it when {@code when} holds.
     *
     * <p>A lambda or method reference whose call returns a value, such as
     * {@code () -> motor.setControl(request)}, also reaches this overload. Its call is the
     * action: it runs once as the hook starts, and a value that is not a command is dropped.
     *
     * @param when the condition that fires the trigger
     * @param factory called as the hook starts, to make the command it runs
     * @return this Composer, for chaining
     */
    public Composer run(Condition when, Supplier<?> factory) {
        Objects.requireNonNull(when, "when");
        return run(when, NativeHooks.factory("run", factory));
    }

    /**
     * make a command with {@code factory} and run it when {@code when} holds.
     *
     * <p>{@code requirements} are the subsystems the command made requires; the auto holds
     * them from its freeze. A command made that requires another is refused as it is made,
     * which ends the auto.
     *
     * @param when the condition that fires the trigger
     * @param factory called as the hook starts, to make the command it runs
     * @param requirements the subsystems the made command requires
     * @return this Composer, for chaining
     */
    public Composer run(Condition when, Supplier<?> factory,
            Object... requirements) {
        Objects.requireNonNull(when, "when");
        return run(when, NativeHooks.factory("run", factory, requirements));
    }

    /**
     * make a command with {@code factory} and run it if this leg fails.
     *
     * <p>A lambda or method reference whose call returns a value, such as
     * {@code () -> motor.setControl(request)}, also reaches this overload. Its call is the
     * action: it runs once as the hook starts, and a value that is not a command is dropped.
     *
     * @param factory called as the hook starts, to make the command it runs
     * @return this Composer, for chaining
     */
    public Composer runOnFailure(Supplier<?> factory) {
        return runOnFailure(NativeHooks.factory("runOnFailure", factory));
    }

    /**
     * make a command with {@code factory} and run it if this leg fails.
     *
     * <p>{@code requirements} are the subsystems the command made requires; the auto holds
     * them from its freeze. A command made that requires another is refused as it is made,
     * which ends the auto.
     *
     * @param factory called as the hook starts, to make the command it runs
     * @param requirements the subsystems the made command requires
     * @return this Composer, for chaining
     */
    public Composer runOnFailure(Supplier<?> factory,
            Object... requirements) {
        return runOnFailure(NativeHooks.factory("runOnFailure", factory, requirements));
    }

    /**
     * Run {@code command} when a {@link Condition} fires along this leg:
     *
     * <pre>{@code
     * .run(Condition.progress(0.75), deployIntake)          // 75% of the path's distance
     * .run(Condition.remaining(Meters.of(1)), raiseArm)     // a meter of path left
     * .run(Condition.matchTime(Seconds.of(5)), spinUp)      // the auto's clock
     * .run(Condition.passed("centerLine"), shoot())         // a named pack element
     * .run(Condition.entered("shootingZone"), aimCmd)       // a named zone
     * .run(Condition.when(() -> intake.hasPiece()), index)  // any robot-side predicate
     * .run(Condition.near(HUB, Meters.of(2))                // within 2 m of a point, and
     *          .and(Condition.inside("allianceZone")), spinUp)  // in a zone at once
     * }</pre>
     *
     * <p>The trigger belongs to the drive to this waypoint: it fires at most once, the first
     * loop its condition holds while the robot drives here, and a leg that ends first never
     * fires it. {@link #runWhile(Condition, Object)} watches a state from this drive to the
     * end of the route. {@link Condition#always()} gates aims only and is rejected here.
     *
     * @param when the condition that fires the trigger
     * @param commandValue the command to run, a WPILib {@code Command}
     * @return this Composer, for chaining
     */
    public Composer run(Condition when, Object commandValue) {
        Lifecycle command = Lifecycle.from(commandValue);
        ensureAuthorable();
        Objects.requireNonNull(when, "when");
        Objects.requireNonNull(command, "command");
        return switch (when.kind()) {
            case PROGRESS -> addExplicitTrigger(
                command, when.progressFraction(), TimedTrigger.TimingMode.PATH_PROGRESS, null);
            // AUTO_SECONDS is a legacy (non-explicit) mode on the wire, so it carries no
            // declaration id; the engine orders it by the auto clock, not by declaration.
            case MATCH_TIME -> {
                directDraft().timedTriggers.add(new TimedTrigger(
                    command, when.matchTimeSeconds(), TimedTrigger.TimingMode.AUTO_SECONDS));
                yield this;
            }
        // The core evaluates the distance against the live plan. It is stored in
        // the trigger's value field, which also holds fraction and time thresholds.
            case REMAINING -> {
                directDraft().timedTriggers.add(new TimedTrigger(
                    command, when.remainingMeters(), TimedTrigger.TimingMode.CONDITION, 0,
                    null, when));
                yield this;
            }
            case PASSED, ENTERED, EXITED, INSIDE, PREDICATE, NEAR, AND, OR, NOT -> {
                requireKnownTriggerElement(when);
                directDraft().timedTriggers.add(new TimedTrigger(
                    command, 0.0, TimedTrigger.TimingMode.CONDITION, 0, null, when));
                yield this;
            }
            default -> throw new IllegalArgumentException(
                "Condition." + when.kind() + " cannot fire a command mid-leg; use"
                    + " Condition.progress/remaining/matchTime/passed/entered/exited/inside/near"
                    + "/when or a combination here, or run(0, 1, ...) for a command that runs"
                    + " while the leg drives");
        };
    }

    /**
     * run {@code command} once the robot has covered {@code fraction} of this leg's path
     * distance, as {@code run(Condition.progress(fraction), command)}. The command runs until it
     * finishes or the route ends. The trigger fires before the waypoint counts as reached: an
     * arrival within tolerance short of {@code fraction} fires it then. A leg that ends without
     * arriving ({@code giveUpAfter}, {@code endWhen}, a timeout) does not fire it.
     *
     * @param fraction where the trigger fires, as a fraction of distance along the leg's path, 0 to
     *     1
     * @param commandValue the command to run, a WPILib {@code Command}
     * @return this Composer, for chaining
     */
    public Composer run(double fraction, Object commandValue) {
        Lifecycle command = Lifecycle.from(commandValue);
        return run(Condition.progress(fraction), command);
    }

    /**
     * run {@code action} once the robot has covered {@code fraction} of this leg's path
     * distance, as {@link #run(double, Object)}.
     *
     * <p>A lambda or method reference that returns a {@code boolean} runs here once as an
     * action, and its result is dropped; {@code waitUntil} waits on a check.
     *
     * @param fraction where the trigger fires, as a fraction of distance along the leg's path, 0 to
     *     1
     * @param action the action to run once
     * @return this Composer, for chaining
     */
    public Composer run(double fraction, Runnable action) {
        return run(fraction, NativeHooks.once(action));
    }

    static void validateRunWindow(double from, double to) {
        if (!Double.isFinite(from) || !Double.isFinite(to)
                || from < 0.0 || to < from || to > 1.0) {
            throw new IllegalArgumentException("[Tempo] a run window must satisfy 0 <= from <= to <= 1");
        }
    }

    /**
     * explicit (Rust-owned) markers carry a stable non-zero declaration identity. It is the
     * 1-based position of this trigger among <em>all</em> triggers on the segment, so adding a
     * legacy trigger ahead of an explicit one still shifts the explicit one's identity; the
     * identity describes authoring order, which is exactly what the Rust side replays.
     */
    private Composer addExplicitTrigger(
            Lifecycle command, double value, TimedTrigger.TimingMode mode, Double endFraction) {
        SegmentDraft draft = directDraft();
        int declarationId = draft.timedTriggers.size() + 1;
        draft.timedTriggers.add(new TimedTrigger(command, value, mode, declarationId, endFraction));
        return this;
    }

    /**
     * be facing {@code headingRad} (radians, field frame) by {@code fraction} of the way
     * along this leg: the fraction of distance along the planned path, 0 leaving the
     * previous waypoint and 1 arriving. The planned heading turns to reach it there.
     * Several targets on one leg are reached in order of their positions.
     *
     * <pre>{@code
     * .to(4.2, 3.1)
     *     .rotationTarget(0.3, Degrees.of(45))
     *     .rotationTarget(0.8, Degrees.of(90), DegreesPerSecond.of(180))
     * }</pre>
     *
     * <p>a differential drivetrain faces along its path, so a leg it drives refuses
     * rotation targets when the route is built.
     *
     * @param fraction where the heading is reached, as a fraction of distance along the leg's path,
     *     0 to 1
     * @param headingRad the field-frame heading to face, in radians
     * @return this Composer, for chaining
     */
    public Composer rotationTarget(double fraction, double headingRad) {
        return addRotationTarget(fraction, () -> headingRad, null);
    }

    /**
     * {@link #rotationTarget(double, double)} with a {@link Rotation2d} heading.
     *
     * @param fraction where the heading is reached, as a fraction of distance along the leg's path,
     *     0 to 1
     * @param heading the field-frame heading to face
     * @return this Composer, for chaining
     */
    public Composer rotationTarget(double fraction, Rotation2d heading) {
        return addRotationTarget(fraction, () -> Objects.requireNonNull(heading, "heading").getRadians(), null);
    }

    /**
     * {@link #rotationTarget(double, double)} with an {@code Angle} heading.
     *
     * @param fraction where the heading is reached, as a fraction of distance along the leg's path,
     *     0 to 1
     * @param heading the field-frame heading to face
     * @return this Composer, for chaining
     */
    public Composer rotationTarget(double fraction, edu.wpi.first.units.measure.Angle heading) {
        return addRotationTarget(fraction, () -> radians(heading), null);
    }

    /**
     * {@link #rotationTarget(double, double)} turning no faster than
     * {@code turnRateRadPerSec}. The target is reached late when the cap prevents
     * reaching it by its position.
     *
     * @param fraction where the heading is reached, as a fraction of distance along the leg's path,
     *     0 to 1
     * @param headingRad the field-frame heading to face, in radians
     * @param turnRateRadPerSec the turn-rate cap, in radians per second; positive
     * @return this Composer, for chaining
     */
    public Composer rotationTarget(double fraction, double headingRad, double turnRateRadPerSec) {
        return addRotationTarget(fraction, () -> headingRad, turnRate(turnRateRadPerSec));
    }

    /**
     * {@link #rotationTarget(double, double, double)} with a {@link Rotation2d} heading.
     *
     * @param fraction where the heading is reached, as a fraction of distance along the leg's path,
     *     0 to 1
     * @param heading the field-frame heading to face
     * @param turnRateRadPerSec the turn-rate cap, in radians per second; positive
     * @return this Composer, for chaining
     */
    public Composer rotationTarget(double fraction, Rotation2d heading, double turnRateRadPerSec) {
        return addRotationTarget(
            fraction, () -> Objects.requireNonNull(heading, "heading").getRadians(), turnRate(turnRateRadPerSec));
    }

    /**
     * {@link #rotationTarget(double, double, double)} with an {@code Angle} heading.
     *
     * @param fraction where the heading is reached, as a fraction of distance along the leg's path,
     *     0 to 1
     * @param heading the field-frame heading to face
     * @param turnRateRadPerSec the turn-rate cap, in radians per second; positive
     * @return this Composer, for chaining
     */
    public Composer rotationTarget(
            double fraction, edu.wpi.first.units.measure.Angle heading, double turnRateRadPerSec) {
        return addRotationTarget(fraction, () -> radians(heading), turnRate(turnRateRadPerSec));
    }

    /**
     * {@link #rotationTarget(double, double, double)} with a typed turn rate.
     *
     * @param fraction where the heading is reached, as a fraction of distance along the leg's path,
     *     0 to 1
     * @param headingRad the field-frame heading to face, in radians
     * @param turnRate the turn-rate cap; positive
     * @return this Composer, for chaining
     */
    public Composer rotationTarget(double fraction, double headingRad, AngularVelocity turnRate) {
        return addRotationTarget(fraction, () -> headingRad, turnRate(turnRate));
    }

    /**
     * {@link #rotationTarget(double, double, double)} with typed heading and turn rate.
     *
     * @param fraction where the heading is reached, as a fraction of distance along the leg's path,
     *     0 to 1
     * @param heading the field-frame heading to face
     * @param turnRate the turn-rate cap; positive
     * @return this Composer, for chaining
     */
    public Composer rotationTarget(double fraction, Rotation2d heading, AngularVelocity turnRate) {
        return addRotationTarget(
            fraction, () -> Objects.requireNonNull(heading, "heading").getRadians(), turnRate(turnRate));
    }

    /**
     * {@link #rotationTarget(double, double, double)} with typed heading and turn rate.
     *
     * @param fraction where the heading is reached, as a fraction of distance along the leg's path,
     *     0 to 1
     * @param heading the field-frame heading to face
     * @param turnRate the turn-rate cap; positive
     * @return this Composer, for chaining
     */
    public Composer rotationTarget(
            double fraction, edu.wpi.first.units.measure.Angle heading, AngularVelocity turnRate) {
        return addRotationTarget(fraction, () -> radians(heading), turnRate(turnRate));
    }

    // the heading is read after the position is checked, so a call with a bad position
    // and a null heading names the position.
    private Composer addRotationTarget(
            double fraction, java.util.function.DoubleSupplier heading, Double turnRateRadS) {
        ensureAuthorable();
        SegmentDraft draft = directDraft();
        if (!Double.isFinite(fraction) || fraction < 0.0 || fraction > 1.0) {
            throw new IllegalArgumentException("[Tempo] a rotation target's position is a fraction of"
                + " the way along the leg, in [0, 1]; got " + fraction);
        }
        double headingRad = heading.getAsDouble();
        if (!Double.isFinite(headingRad)) {
            throw new IllegalArgumentException(
                "[Tempo] a rotation target's heading must be a finite angle; got " + headingRad);
        }
        requireTurnRate(turnRateRadS);
        draft.rotationTargets++;
        draft.aim(Aim.heading(headingRad).from(fraction).withTurnRate(turnRateRadS));
        return this;
    }

    // aim targets: what the robot keeps pointing at while the leg drives.

    /**
     * keep pointing at {@code point} for the whole leg. The heading follows the bearing
     * from the robot to the point every loop; on the other alliance the point mirrors
     * with the route. Replaces an earlier whole-leg aim and the leg's waypoint heading.
     *
     * <pre>{@code
     * .to(5.0, 2.0).aimTarget(HUB)                       // the whole drive
     * .to(5.0, 2.0).aimTarget(0.5, HUB)                  // from halfway to the end
     * .to(5.0, 2.0).aimTarget(0.2, 0.8, () -> leadPoint())   // a window, live point
     * .to(5.0, 2.0).aimTarget(Condition.entered("shootingZone"), HUB)
     * }</pre>
     *
     * <p>a leg can carry several aims; the most recently armed one steers until its
     * window ends. Positions are fractions of distance along the planned path. A live
     * aim plans with the robot's full turning circle, since its future headings are
     * unknown. A differential drivetrain refuses aims when the route is built.
     *
     * @param point the field point to face, in the authored frame
     * @return this Composer, for chaining
     */
    public Composer aimTarget(edu.wpi.first.math.geometry.Translation2d point) {
        return addAim(AimStart.WHOLE, 0.0, 1.0, null, () -> towardPoint(point), null);
    }

    /**
     * {@link #aimTarget(edu.wpi.first.math.geometry.Translation2d)} at a pose's position.
     *
     * @param point the pose whose position to face; its rotation is not used
     * @return this Composer, for chaining
     */
    public Composer aimTarget(Pose2d point) {
        return addAim(AimStart.WHOLE, 0.0, 1.0, null, () -> towardPose(point), null);
    }

    /**
     * point at a field point read fresh every loop, such as a moving shot's lead point.
     *
     * @param point answers the field point to face, read every loop
     * @return this Composer, for chaining
     */
    public Composer aimTarget(Supplier<edu.wpi.first.math.geometry.Translation2d> point) {
        return addAim(AimStart.WHOLE, 0.0, 1.0, null, () -> towardSupplier(point), null);
    }

    /**
     * hold a field-frame heading read fresh every loop, such as a shot solver's. A
     * lambda returning a {@link Rotation2d} converts directly; an existing
     * {@code Supplier<Rotation2d>} passes as a method reference,
     * {@code .aimTarget(solver::get)}.
     *
     * @param heading answers the field-frame heading to hold, read every loop; {@code null} leaves
     *     the planned heading in charge that loop
     * @return this Composer, for chaining
     */
    public Composer aimTarget(HeadingSupplier heading) {
        return addAim(AimStart.WHOLE, 0.0, 1.0, null, () -> suppliedHeading(heading), null);
    }

    /**
     * aim from {@code fraction} of the way along the leg to its end.
     *
     * @param fraction where the aim starts, as a fraction of distance along the leg's path, 0 to 1
     * @param point the field point to face, in the authored frame
     * @return this Composer, for chaining
     */
    public Composer aimTarget(double fraction, edu.wpi.first.math.geometry.Translation2d point) {
        return addAim(AimStart.AT, fraction, 1.0, null, () -> towardPoint(point), null);
    }

    /**
     * aim from {@code fraction} of the way along the leg to its end.
     *
     * @param fraction where the aim starts, as a fraction of distance along the leg's path, 0 to 1
     * @param point the pose whose position to face; its rotation is not used
     * @return this Composer, for chaining
     */
    public Composer aimTarget(double fraction, Pose2d point) {
        return addAim(AimStart.AT, fraction, 1.0, null, () -> towardPose(point), null);
    }

    /**
     * aim from {@code fraction} of the way along the leg to its end.
     *
     * @param fraction where the aim starts, as a fraction of distance along the leg's path, 0 to 1
     * @param point answers the field point to face, read every loop
     * @return this Composer, for chaining
     */
    public Composer aimTarget(double fraction, Supplier<edu.wpi.first.math.geometry.Translation2d> point) {
        return addAim(AimStart.AT, fraction, 1.0, null, () -> towardSupplier(point), null);
    }

    /**
     * aim from {@code fraction} of the way along the leg to its end.
     *
     * @param fraction where the aim starts, as a fraction of distance along the leg's path, 0 to 1
     * @param heading answers the field-frame heading to hold, read every loop; {@code null} leaves
     *     the planned heading in charge that loop
     * @return this Composer, for chaining
     */
    public Composer aimTarget(double fraction, HeadingSupplier heading) {
        return addAim(AimStart.AT, fraction, 1.0, null, () -> suppliedHeading(heading), null);
    }

    /**
     * aim only between {@code from} and {@code to} of the way along the leg. At
     * {@code to} the aim ends and the leg's planned heading, or an aim armed before
     * this one, takes over again.
     *
     * @param from where the aim starts, as a fraction of distance along the leg's path, 0 to 1
     * @param to where the aim ends, as a fraction of distance along the leg's path, 0 to 1, after
     *     {@code from}
     * @param point the field point to face, in the authored frame
     * @return this Composer, for chaining
     */
    public Composer aimTarget(double from, double to, edu.wpi.first.math.geometry.Translation2d point) {
        return addAim(AimStart.WINDOW, from, to, null, () -> towardPoint(point), null);
    }

    /**
     * {@link #aimTarget(double, double, edu.wpi.first.math.geometry.Translation2d)} at a pose.
     *
     * @param from where the aim starts, as a fraction of distance along the leg's path, 0 to 1
     * @param to where the aim ends, as a fraction of distance along the leg's path, 0 to 1, after
     *     {@code from}
     * @param point the pose whose position to face; its rotation is not used
     * @return this Composer, for chaining
     */
    public Composer aimTarget(double from, double to, Pose2d point) {
        return addAim(AimStart.WINDOW, from, to, null, () -> towardPose(point), null);
    }

    /**
     * {@link #aimTarget(double, double, edu.wpi.first.math.geometry.Translation2d)}, live point.
     *
     * @param from where the aim starts, as a fraction of distance along the leg's path, 0 to 1
     * @param to where the aim ends, as a fraction of distance along the leg's path, 0 to 1, after
     *     {@code from}
     * @param point answers the field point to face, read every loop
     * @return this Composer, for chaining
     */
    public Composer aimTarget(
            double from, double to, Supplier<edu.wpi.first.math.geometry.Translation2d> point) {
        return addAim(AimStart.WINDOW, from, to, null, () -> towardSupplier(point), null);
    }

    /**
     * {@link #aimTarget(double, double, edu.wpi.first.math.geometry.Translation2d)}, live heading.
     *
     * @param from where the aim starts, as a fraction of distance along the leg's path, 0 to 1
     * @param to where the aim ends, as a fraction of distance along the leg's path, 0 to 1, after
     *     {@code from}
     * @param heading answers the field-frame heading to hold, read every loop; {@code null} leaves
     *     the planned heading in charge that loop
     * @return this Composer, for chaining
     */
    public Composer aimTarget(double from, double to, HeadingSupplier heading) {
        return addAim(AimStart.WINDOW, from, to, null, () -> suppliedHeading(heading), null);
    }

    /**
     * aim while {@code condition} calls for it. Takes {@link Condition#passed},
     * {@link Condition#entered}, {@link Condition#exited}, {@link Condition#inside},
     * {@link Condition#when} and {@link Condition#always}.
     *
     * <p>an event condition ({@code passed}, {@code entered}, {@code exited}) starts the
     * aim when the event happens, and the aim then lasts to the end of the leg. A state
     * condition ({@code inside}, {@code when}, {@code always}) steers only while it
     * holds: the aim lets go when the condition stops holding, the heading slews back
     * to the earlier aim or the planned heading, and the aim takes over again, as the
     * most recent, each time the condition holds again.
     *
     * @param condition when the aim steers: an event starts it, a state holds it while true
     * @param point the field point to face, in the authored frame
     * @return this Composer, for chaining
     */
    public Composer aimTarget(Condition condition, edu.wpi.first.math.geometry.Translation2d point) {
        return addAim(AimStart.CONDITION, 0.0, 1.0, condition, () -> towardPoint(point), null);
    }

    /**
     * {@link #aimTarget(Condition, edu.wpi.first.math.geometry.Translation2d)} at a pose.
     *
     * @param condition when the aim steers: an event starts it, a state holds it while true
     * @param point the pose whose position to face; its rotation is not used
     * @return this Composer, for chaining
     */
    public Composer aimTarget(Condition condition, Pose2d point) {
        return addAim(AimStart.CONDITION, 0.0, 1.0, condition, () -> towardPose(point), null);
    }

    /**
     * {@link #aimTarget(Condition, edu.wpi.first.math.geometry.Translation2d)}, live point.
     *
     * @param condition when the aim steers: an event starts it, a state holds it while true
     * @param point answers the field point to face, read every loop
     * @return this Composer, for chaining
     */
    public Composer aimTarget(
            Condition condition, Supplier<edu.wpi.first.math.geometry.Translation2d> point) {
        return addAim(AimStart.CONDITION, 0.0, 1.0, condition, () -> towardSupplier(point), null);
    }

    /**
     * {@link #aimTarget(Condition, edu.wpi.first.math.geometry.Translation2d)}, live heading.
     *
     * @param condition when the aim steers: an event starts it, a state holds it while true
     * @param heading answers the field-frame heading to hold, read every loop; {@code null} leaves
     *     the planned heading in charge that loop
     * @return this Composer, for chaining
     */
    public Composer aimTarget(Condition condition, HeadingSupplier heading) {
        return addAim(AimStart.CONDITION, 0.0, 1.0, condition, () -> suppliedHeading(heading), null);
    }

    // the same forms, each with a turn-rate cap last (rad/s or a typed rate). The
    // heading snaps to the aim when it arms and slews at most this fast after.

    /**
     * {@link #aimTarget(edu.wpi.first.math.geometry.Translation2d)}, turning no faster than the
     * cap.
     *
     * @param point the field point to face, in the authored frame
     * @param turnRateRadPerSec the turn-rate cap, in radians per second; positive
     * @return this Composer, for chaining
     */
    public Composer aimTarget(edu.wpi.first.math.geometry.Translation2d point, double turnRateRadPerSec) {
        return addAim(AimStart.WHOLE, 0.0, 1.0, null, () -> towardPoint(point), turnRate(turnRateRadPerSec));
    }

    /**
     * {@link #aimTarget(edu.wpi.first.math.geometry.Translation2d)}, turning no faster than the
     * cap.
     *
     * @param point the field point to face, in the authored frame
     * @param turnRate the turn-rate cap; positive
     * @return this Composer, for chaining
     */
    public Composer aimTarget(edu.wpi.first.math.geometry.Translation2d point, AngularVelocity turnRate) {
        return addAim(AimStart.WHOLE, 0.0, 1.0, null, () -> towardPoint(point), turnRate(turnRate));
    }

    /**
     * {@link #aimTarget(Pose2d)}, turning no faster than the cap.
     *
     * @param point the pose whose position to face; its rotation is not used
     * @param turnRateRadPerSec the turn-rate cap, in radians per second; positive
     * @return this Composer, for chaining
     */
    public Composer aimTarget(Pose2d point, double turnRateRadPerSec) {
        return addAim(AimStart.WHOLE, 0.0, 1.0, null, () -> towardPose(point), turnRate(turnRateRadPerSec));
    }

    /**
     * {@link #aimTarget(Pose2d)}, turning no faster than the cap.
     *
     * @param point the pose whose position to face; its rotation is not used
     * @param turnRate the turn-rate cap; positive
     * @return this Composer, for chaining
     */
    public Composer aimTarget(Pose2d point, AngularVelocity turnRate) {
        return addAim(AimStart.WHOLE, 0.0, 1.0, null, () -> towardPose(point), turnRate(turnRate));
    }

    /**
     * {@link #aimTarget(Supplier)}, turning no faster than the cap.
     *
     * @param point answers the field point to face, read every loop
     * @param turnRateRadPerSec the turn-rate cap, in radians per second; positive
     * @return this Composer, for chaining
     */
    public Composer aimTarget(
            Supplier<edu.wpi.first.math.geometry.Translation2d> point, double turnRateRadPerSec) {
        return addAim(AimStart.WHOLE, 0.0, 1.0, null, () -> towardSupplier(point), turnRate(turnRateRadPerSec));
    }

    /**
     * {@link #aimTarget(Supplier)}, turning no faster than the cap.
     *
     * @param point answers the field point to face, read every loop
     * @param turnRate the turn-rate cap; positive
     * @return this Composer, for chaining
     */
    public Composer aimTarget(
            Supplier<edu.wpi.first.math.geometry.Translation2d> point, AngularVelocity turnRate) {
        return addAim(AimStart.WHOLE, 0.0, 1.0, null, () -> towardSupplier(point), turnRate(turnRate));
    }

    /**
     * {@link #aimTarget(HeadingSupplier)}, turning no faster than the cap.
     *
     * @param heading answers the field-frame heading to hold, read every loop; {@code null} leaves
     *     the planned heading in charge that loop
     * @param turnRateRadPerSec the turn-rate cap, in radians per second; positive
     * @return this Composer, for chaining
     */
    public Composer aimTarget(HeadingSupplier heading, double turnRateRadPerSec) {
        return addAim(AimStart.WHOLE, 0.0, 1.0, null, () -> suppliedHeading(heading), turnRate(turnRateRadPerSec));
    }

    /**
     * {@link #aimTarget(HeadingSupplier)}, turning no faster than the cap.
     *
     * @param heading answers the field-frame heading to hold, read every loop; {@code null} leaves
     *     the planned heading in charge that loop
     * @param turnRate the turn-rate cap; positive
     * @return this Composer, for chaining
     */
    public Composer aimTarget(HeadingSupplier heading, AngularVelocity turnRate) {
        return addAim(AimStart.WHOLE, 0.0, 1.0, null, () -> suppliedHeading(heading), turnRate(turnRate));
    }

    /**
     * {@link #aimTarget(double, edu.wpi.first.math.geometry.Translation2d)}, capped.
     *
     * @param fraction where the aim starts, as a fraction of distance along the leg's path, 0 to 1
     * @param point the field point to face, in the authored frame
     * @param turnRateRadPerSec the turn-rate cap, in radians per second; positive
     * @return this Composer, for chaining
     */
    public Composer aimTarget(
            double fraction, edu.wpi.first.math.geometry.Translation2d point, double turnRateRadPerSec) {
        return addAim(AimStart.AT, fraction, 1.0, null, () -> towardPoint(point), turnRate(turnRateRadPerSec));
    }

    /**
     * {@link #aimTarget(double, edu.wpi.first.math.geometry.Translation2d)}, capped.
     *
     * @param fraction where the aim starts, as a fraction of distance along the leg's path, 0 to 1
     * @param point the field point to face, in the authored frame
     * @param turnRate the turn-rate cap; positive
     * @return this Composer, for chaining
     */
    public Composer aimTarget(
            double fraction, edu.wpi.first.math.geometry.Translation2d point, AngularVelocity turnRate) {
        return addAim(AimStart.AT, fraction, 1.0, null, () -> towardPoint(point), turnRate(turnRate));
    }

    /**
     * {@link #aimTarget(double, Pose2d)}, capped.
     *
     * @param fraction where the aim starts, as a fraction of distance along the leg's path, 0 to 1
     * @param point the pose whose position to face; its rotation is not used
     * @param turnRateRadPerSec the turn-rate cap, in radians per second; positive
     * @return this Composer, for chaining
     */
    public Composer aimTarget(
            double fraction, Pose2d point, double turnRateRadPerSec) {
        return addAim(AimStart.AT, fraction, 1.0, null, () -> towardPose(point), turnRate(turnRateRadPerSec));
    }

    /**
     * {@link #aimTarget(double, Pose2d)}, capped.
     *
     * @param fraction where the aim starts, as a fraction of distance along the leg's path, 0 to 1
     * @param point the pose whose position to face; its rotation is not used
     * @param turnRate the turn-rate cap; positive
     * @return this Composer, for chaining
     */
    public Composer aimTarget(
            double fraction, Pose2d point, AngularVelocity turnRate) {
        return addAim(AimStart.AT, fraction, 1.0, null, () -> towardPose(point), turnRate(turnRate));
    }

    /**
     * {@link #aimTarget(double, Supplier)}, capped.
     *
     * @param fraction where the aim starts, as a fraction of distance along the leg's path, 0 to 1
     * @param point answers the field point to face, read every loop
     * @param turnRateRadPerSec the turn-rate cap, in radians per second; positive
     * @return this Composer, for chaining
     */
    public Composer aimTarget(double fraction,
            Supplier<edu.wpi.first.math.geometry.Translation2d> point, double turnRateRadPerSec) {
        return addAim(AimStart.AT, fraction, 1.0, null, () -> towardSupplier(point), turnRate(turnRateRadPerSec));
    }

    /**
     * {@link #aimTarget(double, Supplier)}, capped.
     *
     * @param fraction where the aim starts, as a fraction of distance along the leg's path, 0 to 1
     * @param point answers the field point to face, read every loop
     * @param turnRate the turn-rate cap; positive
     * @return this Composer, for chaining
     */
    public Composer aimTarget(double fraction,
            Supplier<edu.wpi.first.math.geometry.Translation2d> point, AngularVelocity turnRate) {
        return addAim(AimStart.AT, fraction, 1.0, null, () -> towardSupplier(point), turnRate(turnRate));
    }

    /**
     * {@link #aimTarget(double, HeadingSupplier)}, capped.
     *
     * @param fraction where the aim starts, as a fraction of distance along the leg's path, 0 to 1
     * @param heading answers the field-frame heading to hold, read every loop; {@code null} leaves
     *     the planned heading in charge that loop
     * @param turnRateRadPerSec the turn-rate cap, in radians per second; positive
     * @return this Composer, for chaining
     */
    public Composer aimTarget(double fraction, HeadingSupplier heading, double turnRateRadPerSec) {
        return addAim(AimStart.AT, fraction, 1.0, null, () -> suppliedHeading(heading), turnRate(turnRateRadPerSec));
    }

    /**
     * {@link #aimTarget(double, HeadingSupplier)}, capped.
     *
     * @param fraction where the aim starts, as a fraction of distance along the leg's path, 0 to 1
     * @param heading answers the field-frame heading to hold, read every loop; {@code null} leaves
     *     the planned heading in charge that loop
     * @param turnRate the turn-rate cap; positive
     * @return this Composer, for chaining
     */
    public Composer aimTarget(double fraction, HeadingSupplier heading, AngularVelocity turnRate) {
        return addAim(AimStart.AT, fraction, 1.0, null, () -> suppliedHeading(heading), turnRate(turnRate));
    }

    /**
     * {@link #aimTarget(double, double, edu.wpi.first.math.geometry.Translation2d)}, capped.
     *
     * @param from where the aim starts, as a fraction of distance along the leg's path, 0 to 1
     * @param to where the aim ends, as a fraction of distance along the leg's path, 0 to 1, after
     *     {@code from}
     * @param point the field point to face, in the authored frame
     * @param turnRateRadPerSec the turn-rate cap, in radians per second; positive
     * @return this Composer, for chaining
     */
    public Composer aimTarget(double from, double to,
            edu.wpi.first.math.geometry.Translation2d point, double turnRateRadPerSec) {
        return addAim(AimStart.WINDOW, from, to, null, () -> towardPoint(point), turnRate(turnRateRadPerSec));
    }

    /**
     * {@link #aimTarget(double, double, edu.wpi.first.math.geometry.Translation2d)}, capped.
     *
     * @param from where the aim starts, as a fraction of distance along the leg's path, 0 to 1
     * @param to where the aim ends, as a fraction of distance along the leg's path, 0 to 1, after
     *     {@code from}
     * @param point the field point to face, in the authored frame
     * @param turnRate the turn-rate cap; positive
     * @return this Composer, for chaining
     */
    public Composer aimTarget(double from, double to,
            edu.wpi.first.math.geometry.Translation2d point, AngularVelocity turnRate) {
        return addAim(AimStart.WINDOW, from, to, null, () -> towardPoint(point), turnRate(turnRate));
    }

    /**
     * {@link #aimTarget(double, double, Pose2d)}, capped.
     *
     * @param from where the aim starts, as a fraction of distance along the leg's path, 0 to 1
     * @param to where the aim ends, as a fraction of distance along the leg's path, 0 to 1, after
     *     {@code from}
     * @param point the pose whose position to face; its rotation is not used
     * @param turnRateRadPerSec the turn-rate cap, in radians per second; positive
     * @return this Composer, for chaining
     */
    public Composer aimTarget(double from, double to,
            Pose2d point, double turnRateRadPerSec) {
        return addAim(AimStart.WINDOW, from, to, null, () -> towardPose(point), turnRate(turnRateRadPerSec));
    }

    /**
     * {@link #aimTarget(double, double, Pose2d)}, capped.
     *
     * @param from where the aim starts, as a fraction of distance along the leg's path, 0 to 1
     * @param to where the aim ends, as a fraction of distance along the leg's path, 0 to 1, after
     *     {@code from}
     * @param point the pose whose position to face; its rotation is not used
     * @param turnRate the turn-rate cap; positive
     * @return this Composer, for chaining
     */
    public Composer aimTarget(double from, double to,
            Pose2d point, AngularVelocity turnRate) {
        return addAim(AimStart.WINDOW, from, to, null, () -> towardPose(point), turnRate(turnRate));
    }

    /**
     * {@link #aimTarget(double, double, Supplier)}, capped.
     *
     * @param from where the aim starts, as a fraction of distance along the leg's path, 0 to 1
     * @param to where the aim ends, as a fraction of distance along the leg's path, 0 to 1, after
     *     {@code from}
     * @param point answers the field point to face, read every loop
     * @param turnRateRadPerSec the turn-rate cap, in radians per second; positive
     * @return this Composer, for chaining
     */
    public Composer aimTarget(double from, double to,
            Supplier<edu.wpi.first.math.geometry.Translation2d> point, double turnRateRadPerSec) {
        return addAim(AimStart.WINDOW, from, to, null, () -> towardSupplier(point), turnRate(turnRateRadPerSec));
    }

    /**
     * {@link #aimTarget(double, double, Supplier)}, capped.
     *
     * @param from where the aim starts, as a fraction of distance along the leg's path, 0 to 1
     * @param to where the aim ends, as a fraction of distance along the leg's path, 0 to 1, after
     *     {@code from}
     * @param point answers the field point to face, read every loop
     * @param turnRate the turn-rate cap; positive
     * @return this Composer, for chaining
     */
    public Composer aimTarget(double from, double to,
            Supplier<edu.wpi.first.math.geometry.Translation2d> point, AngularVelocity turnRate) {
        return addAim(AimStart.WINDOW, from, to, null, () -> towardSupplier(point), turnRate(turnRate));
    }

    /**
     * {@link #aimTarget(double, double, HeadingSupplier)}, capped.
     *
     * @param from where the aim starts, as a fraction of distance along the leg's path, 0 to 1
     * @param to where the aim ends, as a fraction of distance along the leg's path, 0 to 1, after
     *     {@code from}
     * @param heading answers the field-frame heading to hold, read every loop; {@code null} leaves
     *     the planned heading in charge that loop
     * @param turnRateRadPerSec the turn-rate cap, in radians per second; positive
     * @return this Composer, for chaining
     */
    public Composer aimTarget(double from, double to, HeadingSupplier heading, double turnRateRadPerSec) {
        return addAim(AimStart.WINDOW, from, to, null, () -> suppliedHeading(heading), turnRate(turnRateRadPerSec));
    }

    /**
     * {@link #aimTarget(double, double, HeadingSupplier)}, capped.
     *
     * @param from where the aim starts, as a fraction of distance along the leg's path, 0 to 1
     * @param to where the aim ends, as a fraction of distance along the leg's path, 0 to 1, after
     *     {@code from}
     * @param heading answers the field-frame heading to hold, read every loop; {@code null} leaves
     *     the planned heading in charge that loop
     * @param turnRate the turn-rate cap; positive
     * @return this Composer, for chaining
     */
    public Composer aimTarget(double from, double to, HeadingSupplier heading, AngularVelocity turnRate) {
        return addAim(AimStart.WINDOW, from, to, null, () -> suppliedHeading(heading), turnRate(turnRate));
    }

    /**
     * {@link #aimTarget(Condition, edu.wpi.first.math.geometry.Translation2d)}, capped.
     *
     * @param condition when the aim steers: an event starts it, a state holds it while true
     * @param point the field point to face, in the authored frame
     * @param turnRateRadPerSec the turn-rate cap, in radians per second; positive
     * @return this Composer, for chaining
     */
    public Composer aimTarget(Condition condition,
            edu.wpi.first.math.geometry.Translation2d point, double turnRateRadPerSec) {
        return addAim(AimStart.CONDITION, 0.0, 1.0, condition, () -> towardPoint(point), turnRate(turnRateRadPerSec));
    }

    /**
     * {@link #aimTarget(Condition, edu.wpi.first.math.geometry.Translation2d)}, capped.
     *
     * @param condition when the aim steers: an event starts it, a state holds it while true
     * @param point the field point to face, in the authored frame
     * @param turnRate the turn-rate cap; positive
     * @return this Composer, for chaining
     */
    public Composer aimTarget(Condition condition,
            edu.wpi.first.math.geometry.Translation2d point, AngularVelocity turnRate) {
        return addAim(AimStart.CONDITION, 0.0, 1.0, condition, () -> towardPoint(point), turnRate(turnRate));
    }

    /**
     * {@link #aimTarget(Condition, Pose2d)}, capped.
     *
     * @param condition when the aim steers: an event starts it, a state holds it while true
     * @param point the pose whose position to face; its rotation is not used
     * @param turnRateRadPerSec the turn-rate cap, in radians per second; positive
     * @return this Composer, for chaining
     */
    public Composer aimTarget(Condition condition,
            Pose2d point, double turnRateRadPerSec) {
        return addAim(AimStart.CONDITION, 0.0, 1.0, condition, () -> towardPose(point), turnRate(turnRateRadPerSec));
    }

    /**
     * {@link #aimTarget(Condition, Pose2d)}, capped.
     *
     * @param condition when the aim steers: an event starts it, a state holds it while true
     * @param point the pose whose position to face; its rotation is not used
     * @param turnRate the turn-rate cap; positive
     * @return this Composer, for chaining
     */
    public Composer aimTarget(Condition condition,
            Pose2d point, AngularVelocity turnRate) {
        return addAim(AimStart.CONDITION, 0.0, 1.0, condition, () -> towardPose(point), turnRate(turnRate));
    }

    /**
     * {@link #aimTarget(Condition, Supplier)}, capped.
     *
     * @param condition when the aim steers: an event starts it, a state holds it while true
     * @param point answers the field point to face, read every loop
     * @param turnRateRadPerSec the turn-rate cap, in radians per second; positive
     * @return this Composer, for chaining
     */
    public Composer aimTarget(Condition condition,
            Supplier<edu.wpi.first.math.geometry.Translation2d> point, double turnRateRadPerSec) {
        return addAim(AimStart.CONDITION, 0.0, 1.0, condition, () -> towardSupplier(point),
            turnRate(turnRateRadPerSec));
    }

    /**
     * {@link #aimTarget(Condition, Supplier)}, capped.
     *
     * @param condition when the aim steers: an event starts it, a state holds it while true
     * @param point answers the field point to face, read every loop
     * @param turnRate the turn-rate cap; positive
     * @return this Composer, for chaining
     */
    public Composer aimTarget(Condition condition,
            Supplier<edu.wpi.first.math.geometry.Translation2d> point, AngularVelocity turnRate) {
        return addAim(AimStart.CONDITION, 0.0, 1.0, condition, () -> towardSupplier(point), turnRate(turnRate));
    }

    /**
     * {@link #aimTarget(Condition, HeadingSupplier)}, capped.
     *
     * @param condition when the aim steers: an event starts it, a state holds it while true
     * @param heading answers the field-frame heading to hold, read every loop; {@code null} leaves
     *     the planned heading in charge that loop
     * @param turnRateRadPerSec the turn-rate cap, in radians per second; positive
     * @return this Composer, for chaining
     */
    public Composer aimTarget(Condition condition, HeadingSupplier heading, double turnRateRadPerSec) {
        return addAim(AimStart.CONDITION, 0.0, 1.0, condition, () -> suppliedHeading(heading),
            turnRate(turnRateRadPerSec));
    }

    /**
     * {@link #aimTarget(Condition, HeadingSupplier)}, capped.
     *
     * @param condition when the aim steers: an event starts it, a state holds it while true
     * @param heading answers the field-frame heading to hold, read every loop; {@code null} leaves
     *     the planned heading in charge that loop
     * @param turnRate the turn-rate cap; positive
     * @return this Composer, for chaining
     */
    public Composer aimTarget(Condition condition, HeadingSupplier heading, AngularVelocity turnRate) {
        return addAim(AimStart.CONDITION, 0.0, 1.0, condition, () -> suppliedHeading(heading), turnRate(turnRate));
    }

    /** how an aim target starts: with the leg, at a fraction, over a window, or on a condition. */
    private enum AimStart { WHOLE, AT, WINDOW, CONDITION }

    private Composer addAim(
            AimStart start, double from, double to, Condition condition, Supplier<Aim> target,
            Double turnRateRadS) {
        ensureAuthorable();
        SegmentDraft draft = directDraft();
        // where the aim starts is checked before the target is read, so a call with a
        // bad position and a null point names the position.
        switch (start) {
            case WHOLE -> { }
            case AT -> aimPosition(from);
            case WINDOW -> {
                aimPosition(from);
                aimPosition(to);
                if (!(from < to)) {
                    throw new IllegalArgumentException(
                        "[Tempo] an aim target's window must start before it ends; got " + from + " to " + to);
                }
            }
            case CONDITION -> requireAimCondition(condition);
        }
        Aim aim = target.get();
        aim = switch (start) {
            case WHOLE -> aim;
            case AT -> aim.from(from);
            case WINDOW -> aim.window(from, to);
            case CONDITION -> aim.when(condition);
        };
        aim = aim.withTurnRate(requireTurnRate(turnRateRadS));
        draft.aimTargets++;
        draft.aim(aim);
        return this;
    }

    private static double aimPosition(double fraction) {
        if (!Double.isFinite(fraction) || fraction < 0.0 || fraction > 1.0) {
            throw new IllegalArgumentException("[Tempo] an aim target's position is a fraction of the"
                + " way along the leg, in [0, 1]; got " + fraction);
        }
        return fraction;
    }

    private static Aim towardPoint(edu.wpi.first.math.geometry.Translation2d point) {
        Objects.requireNonNull(point, "point");
        return Aim.toward(new Point2d(point.getX(), point.getY()));
    }

    private static Aim towardPose(Pose2d pose) {
        Objects.requireNonNull(pose, "point");
        return Aim.toward(new Point2d(pose.getX(), pose.getY()));
    }
    private static Aim towardSupplier(Supplier<edu.wpi.first.math.geometry.Translation2d> point) {
        return Aim.toward(Objects.requireNonNull(point, "point"));
    }

    private static Aim suppliedHeading(HeadingSupplier heading) {
        return Aim.heading(Objects.requireNonNull(heading, "heading"));
    }

    private static double radians(edu.wpi.first.units.measure.Angle heading) {
        return Objects.requireNonNull(heading, "heading").in(edu.wpi.first.units.Units.Radians);
    }

    // turn rates convert here and are checked by requireTurnRate after the position and
    // the heading, so a call with several bad arguments names its position first.
    private static Double turnRate(AngularVelocity rate) {
        return Objects.requireNonNull(rate, "turnRate").in(edu.wpi.first.units.Units.RadiansPerSecond);
    }

    private static Double turnRate(double radPerSec) {
        return radPerSec;
    }

    /** {@code radPerSec} when it is a usable cap, {@code null} for none. */
    private static Double requireTurnRate(Double radPerSec) {
        if (radPerSec != null && (!Double.isFinite(radPerSec) || radPerSec <= 0.0)) {
            throw new IllegalArgumentException(
                "[Tempo] a turn rate cap must be positive and finite; got " + radPerSec);
        }
        return radPerSec;
    }

    /**
     * Hold whatever heading the robot has from {@code position} on this leg, a fraction
     * of the leg's path distance from 0 (leaving the previous waypoint) to 1 (arriving).
     * The hold lasts across waypoints until a {@link #rotationKey(double)}. Inside it a
     * rotation target, waypoint heading or aim is ignored, with a warning; a Lock no Key
     * releases is also reported. While locked the planner uses the robot's real footprint,
     * so a stretch too narrow to turn in can still be passed.
     *
     * <pre>{@code
     * .to(4.2, 3.1)
     *     .rotationLock(0.4)   // hold heading from 40% of the way here
     *     .rotationKey(0.7)    // may turn again from 70%
     * }</pre>
     *
     * @param position where the hold starts, as a fraction of distance along the leg's path, 0 to 1
     * @return this Composer, for chaining
     */
    public Composer rotationLock(double position) {
        directDraft().rotationLocks.add(new HeadingSpec.LockMarker(lockPosition(position), false));
        return this;
    }

    /**
     * Let the robot turn again from {@code position} on this leg, a fraction of the leg's
     * path distance, releasing the {@link #rotationLock(double) Rotation Lock} in force
     * there. A Key with no Lock before it changes nothing.
     *
     * @param position where the robot may turn again, as a fraction of distance along the leg's
     *     path, 0 to 1
     * @return this Composer, for chaining
     */
    public Composer rotationKey(double position) {
        directDraft().rotationLocks.add(new HeadingSpec.LockMarker(lockPosition(position), true));
        return this;
    }

    private static double lockPosition(double position) {
        if (!(position >= 0.0 && position <= 1.0)) {
            throw new IllegalArgumentException(
                "[Tempo] a Rotation Lock or Key position must be a fraction from 0 to 1; got "
                    + position);
        }
        return position;
    }

    /**
     * Couple heading to the path tangent, as a differential drive always does. A
     * rotation target or waypoint heading on this leg takes priority: the leg faces its
     * travel until the first one, turns to each by its fraction and holds the last.
     *
     * @return this Composer, for chaining
     */
    public Composer facingTravel() {
        ensureAuthorable();
        directDraft().faceTravel = true;
        return this;
    }


    /**
     * Cross {@code terrain} on this leg using its automatic depth or required target.
     * the terrain id is resolved against the loaded game pack
     * <em>here</em>, so a typo throws at authoring time instead of out of
     * {@code robotPeriodic} on the first tick of the auto.
     *
     * @param terrain the pack terrain to cross
     * @return this Composer, for chaining
     */
    public Composer cross(Terrain terrain) {
        Objects.requireNonNull(terrain, "terrain");
        String id = terrain.id();

        ensureAuthorable();
        requireCrossableTerrain(id);
        // the native allowance field encodes twice the physical crossing depth.
        directDraft().crossings.add(new Crossing(
            id, 2.0 * terrain.crossingDepthM(),
            terrain.targetPoint(), terrain.headingRad()));
        return this;
    }

    /**
     * warn when {@code ignore}/{@code allow} is handed an id no avoid zone owns.
     *
     * <p>an unknown id remains a no-op rather than a throw, because a zone that exists on
     * only one alliance's pack is a legitimate target for a portable route. The same id is
     * fatal in {@code stayWithin}, so the mismatch is reported here instead of passing
     * silently.
     *
     * <p>the warning is emitted at the call site rather than at freeze, where the deferred
     * mask lambda runs and the stack does not name the authoring line.
     */
    private static void warnUnknownAvoidZone(String id, String verb) {
        if (!Tempo.isReady() || Tempo.pack().avoidZoneIndex(id) >= 0) {
            return;
        }
        GamePack pack = Tempo.pack();
        StringBuilder declared = new StringBuilder();
        for (int i = 0; i < pack.avoidZoneCount(); i++) {
            if (declared.length() > 0) {
                declared.append(", ");
            }
            declared.append(pack.avoidZoneId(i));
        }
        String where = pack.sourcePath() != null ? pack.sourcePath().toString() : "in-memory pack";
        String message =
            "[Tempo] " + verb + "(Zone.named(\"" + id + "\")) does nothing: the loaded"
                + " game pack (" + where + ") declares no avoid zone \"" + id + "\"."
                + (declared.length() > 0
                    ? " Declared avoid zones: " + declared + "."
                    : " The pack declares no avoid zones at all.")
                + " The route still runs; fix the id, or gate the call with"
                + " GamePack.hasElement(id) if it is meant to be portable across packs";
        if (!com.tempo.internal.TempoConsole.quiet()) ErrorReport.error(message);
    }

    /**
     * resolve a {@code .cross()} id at authoring time.
     *
     * <p>the lookup is a pure string query against a pack that is already loaded by the
     * time {@code cross()} can be called. Resolving it inside {@code computePlanParams}
     * instead would surface the typo out of {@code CommandScheduler.run()} mid-match.
     *
     * <p>a wrong-<em>bucket</em> id gets its own message. {@code Terrain.named("hub")} for a
     * pack whose {@code hub} is an {@code [[obstacles]]} entry names no terrain: without
     * this check the crossing is dropped and the route drives around the element.
     */
    private static void requireCrossableTerrain(String id) {
        if (!Tempo.isReady()) return;
        var request = new com.google.gson.JsonObject();
        request.addProperty("op", "cross");
        request.addProperty("id", id);
        CoreAuthoring.check(request);
    }

    /**
     * resolve a trigger's pack id at authoring time.
     *
     * <p>the runtime lookup reports "not there yet" and "no such element" as the same
     * {@code false}, so {@code run(Condition.passed("centerLine"), shoot)} against an
     * unknown id would never fire, with nothing in the log to explain it.
     * {@code entered} and {@code exited} share that lookup.
     *
     * <p>Resolved here rather than at {@code build()} so the throw names the line holding
     * the typo. The pack is loaded before any route can be authored; a route authored
     * without one (the package-private testing seam) skips the check.
     *
     * <p>the bucket check uses {@link GamePack#elementKind}:
     * {@code entered}/{@code exited}/{@code inside} resolve against {@code [[regions]]} and
     * nothing else, so {@code entered("hub")} on a pack whose {@code hub} is an
     * {@code [[obstacles]]} entry names no region, and the message reports which bucket the
     * id was found in. {@code passed} accepts any of the four, because it projects a
     * bounding box and every bucket has one.
     */
    private static void requireKnownTriggerElement(Condition condition) {
        if (condition == null || !Tempo.isReady()) {
            return;
        }
        for (Condition when : condition.leaves()) {
            requireKnownLeafElement(when);
        }
    }

    private static void requireKnownLeafElement(Condition when) {
        String id = when.eventName();
        if (id == null) {
            return;
        }
        GamePack.ElementKind found = Tempo.pack().elementKind(id);
        String leaf = switch (when.kind()) {
            case PASSED -> "passed";
            case ENTERED -> "entered";
            case EXITED -> "exited";
            default -> "inside";
        };
        if (found == null) {
            throw new TempoException(
                "Condition." + leaf + "(\"" + id + "\") can never fire; no element in"
                    + " the loaded game pack has that id. A trigger id must name an"
                    + " [[obstacles]], [[terrain]] or [[regions]] entry"
                    + " (entered/exited/inside resolve against [[regions]] entries with no"
                    + " effect only). Check it"
                    + " against the pack you load in Tempo.configure(...), or ask it with"
                    + " GamePack.elementKind(id)");
        }
        if (when.kind() != Condition.Kind.PASSED && found != GamePack.ElementKind.REGION) {
            throw new TempoException(
                "Condition." + leaf + "(\"" + id + "\") can never fire; the pack declares"
                    + " " + id + " as " + found.tomlTable() + ", and"
                    + " entered/exited/inside only ever see [[regions]] entries with no"
                    + " effect. Declare a region with that shape, or use"
                    + " Condition.passed(\"" + id + "\"), which takes any pack element");
        }
    }

    /**
     * keep the planned path inside {@code region} for this leg.
     *
     * @param region the area to keep the planned path inside
     * @return this Composer, for chaining
     */
    public Composer stayWithin(Region region) {
        Objects.requireNonNull(region, "region");
        return keepInside(region.asKeepIn());
    }

    /**
     * keep the planned path inside a game-pack element, for this leg.
     *
     * @param zone the pack element to keep the planned path inside
     * @return this Composer, for chaining
     */
    public Composer stayWithin(Zone zone) {
        Objects.requireNonNull(zone, "zone");
        return keepInside(elementRegion(zone.id(), 0.0));
    }

    /**
     * keep the planned path out of {@code region}, for the whole route.
     *
     * @param region the area to keep the planned path out of
     * @return this Composer, for chaining
     */
    public Composer avoid(Region region) {
        ensureAuthorable();
        Objects.requireNonNull(region, "region");
        customAvoidZones.add(region.asAvoidZone());
        return this;
    }

    /**
     * Re-enable a pack avoid zone this route had turned off.
     *
     * @param zone the pack avoid zone to turn back on
     * @return this Composer, for chaining
     */
    public Composer allow(Zone zone) {
        ensureAuthorable();
        Objects.requireNonNull(zone, "zone");
        warnUnknownAvoidZone(zone.id(), "allow");
        appendAvoidMaskOp(mask -> mask | Tempo.pack().avoidZoneMask(zone.id()));
        return this;
    }

    /**
     * Turn off a pack avoid zone for this route.
     *
     * @param zone the pack avoid zone to turn off
     * @return this Composer, for chaining
     */
    public Composer ignore(Zone zone) {
        ensureAuthorable();
        Objects.requireNonNull(zone, "zone");
        warnUnknownAvoidZone(zone.id(), "ignore");
        appendAvoidMaskOp(mask -> mask & ~Tempo.pack().avoidZoneMask(zone.id()));
        return this;
    }

    private Composer keepInside(KeepIn region) {
        directDraft().keepIn.add(region);
        return this;
    }

    /**
     * Drive to {@code target} using the current speed or limits defaults.
     * Other leg options follow this call; {@code .arrival(Arrival.STOP)} means
     * "stop at {@code target}". The leg is committed by the next {@code to(...)}
     * or by building the route.
     *
     * <p>the internal Point2d path; robot code uses the Translation2d overloads.
     */
    Composer to(Point2d target) {
        ensureAuthorable();
        Objects.requireNonNull(target, "target");
        // before the leg opens, so a rejected target leaves nothing half-authored.
        requireOnField(target.xM(), target.yM(), "target");
        closeOpenLeg();
        SegmentDraft draft = new SegmentDraft(target, defaults.copy());
        if (openLegExitJunction != null) {
            // the previous leg said how to leave it; this leg records how it was entered.
            draft.values.junction = openLegExitJunction;
            openLegExitJunction = null;
        }
        openLeg = draft;
        noteLegOpened();
        return this;
    }

    // the first leg a startless route opens is its starter's; any later one is not.
    private void noteLegOpened() {
        starterLegOpen = starterLegPending;
        starterLegPending = false;
    }

    /**
     * drive to ({@code x}, {@code y}) with no heading required there. Tempo picks the heading
     * that is fastest for the whole route: the robot keeps the heading it has when nothing
     * later requires one, and otherwise starts turning toward the next waypoint heading or
     * rotation target here. A Rotation Lock still holds its stretch. A differential drive
     * faces its travel, as on every leg; a mecanum drive turns to face its travel, where its
     * wheels are fastest.
     *
     * @param x the waypoint's x coordinate, in meters
     * @param y the waypoint's y coordinate, in meters
     * @return this Composer, for chaining
     */
    public Composer to(double x, double y) { return to(new Point2d(x, y)); }

    /**
     * drive to ({@code x}, {@code y}) and arrive facing {@code heading}: the leg's end
     * heading, reached as it arrives.
     *
     * @param x the waypoint's x coordinate, in meters
     * @param y the waypoint's y coordinate, in meters
     * @param heading the heading to arrive facing
     * @return this Composer, for chaining
     */
    public Composer to(double x, double y, Rotation2d heading) {
        // validated before the leg opens, so a rejected heading does not leave a
        // half-authored leg behind for the next to(...) to commit.
        Objects.requireNonNull(heading, "heading");
        requireWaypointHeading(heading.getRadians());
        return withEndHeading(to(x, y), heading.getRadians());
    }

    /**
     * drive to {@code pose}'s position and arrive facing its heading.
     *
     * @param pose the waypoint: its position, and the heading to arrive facing
     * @return this Composer, for chaining
     */
    public Composer to(Pose2d pose) {
        Objects.requireNonNull(pose, "pose");
        requireWaypointHeading(pose.getRotation().getRadians());
        return withEndHeading(to(new Point2d(pose.getX(), pose.getY())), pose.getRotation().getRadians());
    }

    /** drive to an internal pose's position and arrive facing its heading. */
    private Composer toPose(CorePose pose) {
        return withEndHeading(to(pose.toPoint()), pose.headingRad());
    }

    // tests/fixtures/api/setlistTo.json, messages.heading: a NaN heading would read as no
    // heading at all further on.
    private static void requireWaypointHeading(double headingRad) {
        if (!Double.isFinite(headingRad)) {
            throw new IllegalArgumentException(
                "[Tempo] a waypoint heading must be a finite angle; got " + headingRad);
        }
    }

    private Composer withEndHeading(Composer composer, double headingRad) {
        composer.directDraft().aim(Aim.heading(headingRad));
        return composer;
    }

    /**
     * drive to {@code target} with no heading required there, as {@link #to(double, double)}.
     *
     * @param target the point to drive to, in the authored field frame
     * @return this Composer, for chaining
     */
    public Composer to(edu.wpi.first.math.geometry.Translation2d target) {
        ensureAuthorable();
        Objects.requireNonNull(target, "target");
        return to(new Point2d(target.getX(), target.getY()));
    }

    /**
     * drive to the pose {@code target} answers as the route's command starts: its position,
     * arriving facing its heading. The supplier is read once, on the robot loop, and the leg then
     * drives to that pose as to any fixed waypoint, so the arrival tolerance ends it. The value is
     * in the field frame the robot drives in, computed from the robot's field-relative pose, so it
     * never mirrors. A supplier that answers {@code null} or throws fails the drive: the route
     * command prints one line, runs the leg's {@code runOnFailure} and ends.
     *
     * <pre>{@code
     * driver.a().whileTrue(Tempo.to(() -> Reef.nearestBranch(drive.getPose())).command());
     * }</pre>
     *
     * @param target answers the field-frame pose to drive to, read once as the command starts
     * @return this Composer, for chaining
     */
    public Composer to(PoseSupplier target) {
        return toSupplied(com.tempo.internal.TargetSupplier.pose(target));
    }

    /**
     * drive to the point {@code target} answers as the route's command starts, with no heading
     * required there. See {@link #to(PoseSupplier)}.
     *
     * @param target answers the field-frame point to drive to, read once as the command starts
     * @return this Composer, for chaining
     */
    public Composer to(Supplier<edu.wpi.first.math.geometry.Translation2d> target) {
        return toSupplied(com.tempo.internal.TargetSupplier.point(target));
    }

    private Composer toSupplied(com.tempo.internal.TargetSupplier supplier) {
        ensureAuthorable();
        closeOpenLeg();
        SegmentDraft draft = new SegmentDraft(new Point2d(Double.NaN, Double.NaN), defaults.copy());
        draft.targetSupplier = supplier;
        if (openLegExitJunction != null) {
            draft.values.junction = openLegExitJunction;
            openLegExitJunction = null;
        }
        openLeg = draft;
        noteLegOpened();
        return this;
    }

    /**
     * drive to ({@code x}, {@code y}) with the curve through it shaped by {@code bias}.
     * The waypoint stays where it is; on the last leg the bias is the arrival direction.
     *
     * @param x the waypoint's x coordinate, in meters
     * @param y the waypoint's y coordinate, in meters
     * @param bias the curve shape through the waypoint
     * @return this Composer, for chaining
     */
    public Composer to(double x, double y, Bias bias) {
        Objects.requireNonNull(bias, "bias");
        return withBias(to(x, y), bias);
    }

    /**
     * drive to ({@code x}, {@code y}) facing {@code heading}, with the curve shaped by
     * {@code bias}.
     *
     * @param x the waypoint's x coordinate, in meters
     * @param y the waypoint's y coordinate, in meters
     * @param heading the heading to arrive facing
     * @param bias the curve shape through the waypoint
     * @return this Composer, for chaining
     */
    public Composer to(double x, double y, Rotation2d heading, Bias bias) {
        Objects.requireNonNull(heading, "heading");
        Objects.requireNonNull(bias, "bias");
        requireWaypointHeading(heading.getRadians());
        return withBias(withEndHeading(to(x, y), heading.getRadians()), bias);
    }

    /**
     * drive to {@code pose}, facing its rotation, with the curve shaped by {@code bias}.
     *
     * @param pose the waypoint: its position, and the heading to arrive facing
     * @param bias the curve shape through the waypoint
     * @return this Composer, for chaining
     */
    public Composer to(Pose2d pose, Bias bias) {
        Objects.requireNonNull(pose, "pose");
        Objects.requireNonNull(bias, "bias");
        return withBias(to(pose), bias);
    }

    /**
     * drive to {@code target} with the curve through it shaped by {@code bias}.
     *
     * @param target the point to drive to, with no heading required there
     * @param bias the curve shape through the waypoint
     * @return this Composer, for chaining
     */
    public Composer to(edu.wpi.first.math.geometry.Translation2d target, Bias bias) {
        Objects.requireNonNull(target, "target");
        Objects.requireNonNull(bias, "bias");
        return withBias(to(target), bias);
    }

    private Composer withBias(Composer route, Bias bias) {
        directDraft().bias = bias;
        return route;
    }

    /**
     * the leg an option applies to: the one most recently named by {@code to(...)}.
     * Options are written after their target, so an option with no open leg is an
     * authoring mistake and throws.
     */
    private SegmentDraft directDraft() {
        ensureAuthorable();
        if (openLeg == null) {
            throw new IllegalStateException(
                "leg options follow the leg they apply to; write .to(target) first, then"
                    + " the options for that leg");
        }
        return openLeg;
    }

    /** Commit the open leg, if any. Called by the next to(...) and by freezing. */
    // the authoring a step ahead of a pick closed as it froze this route (FreezeAhead), kept so
    // dropping that freeze restores it
    private record BeforeAhead(SegmentDraft openLeg, int segments, int replanConfigs,
            int speedLevels, int legRotationRequests, double rotationChainHeadingRad) {}

    private BeforeAhead beforeAhead;

    /**
     * the authoring a step's freeze closed, as it stood: the open leg back open and its line
     * about limits not yet printed.
     */
    private void restoreBeforeAhead() {
        BeforeAhead before = beforeAhead;
        if (before == null) return;
        beforeAhead = null;
        openLeg = before.openLeg();
        segments.subList(before.segments(), segments.size()).clear();
        replanConfigs.subList(before.replanConfigs(), replanConfigs.size()).clear();
        speedLevels.subList(before.speedLevels(), speedLevels.size()).clear();
        legRotationRequests.subList(before.legRotationRequests(), legRotationRequests.size())
            .clear();
        rotationChainHeadingRad = before.rotationChainHeadingRad();
        limitsChecked = false;
    }

    private void closeOpenLeg() {
        if (openLeg == null) {
            return;
        }
        SegmentDraft draft = openLeg;
        openLeg = null;
        commit(draft);
    }

    /** Package-private runtime inspection seam for serializers and legacy-focused tests. */
    TempoAuto build() {
        return newRuntime();
    }

    /**
     * True after the first successful schedule, nesting preparation, or runtime snapshot.
     *
     * @return true once the route is frozen
     */
    public boolean isFrozen() {
        return authorState.lifecycle == FreezeTransaction.FROZEN;
    }

    /**
     * an ordinary WPILib command that runs this route, fresh on every initialize.
     *
     * <p>a one-route auto can schedule this command directly and needs no
     * {@link com.tempo.wpi.Setlist} declaration.
     *
     * @return a command that runs this route
     */
    public Lifecycle lifecycle() {
        return com.tempo.internal.SetlistAccess.anonymousRouteCommand(defaultCommandName(), this);
    }

    private String defaultCommandName() {
        return autoName != null ? autoName : "Route@" + authorState.definitionIdentity;
    }

    /**
     * schedule this route on the command scheduler, as a one-route auto. {@link #cancel()}
     * cancels it.
     */
    @Override
    public void schedule() {
        directAuto().schedule();
    }

    /**
     * start this route as a one-route auto: without the command scheduler, through
     * {@link Tempo#update()}, when the drivetrain was given without a subsystem, else by
     * scheduling it. See {@link Auto#start()}.
     */
    @Override
    public void start() {
        directAuto().start();
    }

    /**
     * whether the latest run, begun by {@link #start()} or {@link #schedule()}, has ended:
     * finished, cancelled or stopped.
     *
     * @return true once the latest run has ended
     */
    @Override
    public boolean isFinished() {
        Auto auto = directAuto;
        return auto != null && auto.isFinished();
    }

    /**
     * end the latest run, begun by {@link #start()} or {@link #schedule()}, and cancel the
     * command {@link #schedule()} scheduled.
     */
    @Override
    public void cancel() {
        Auto auto = directAuto;
        if (auto != null) auto.cancel();
    }

    // the one-route auto schedule() and start() run, built on first use.
    private Auto directAuto;

    /**
     * build the routes and plans of the run {@link #start()} will begin while the robot is
     * disabled; the next start adopts them. Does nothing while that run is live.
     */
    @Override
    public void warmup() {
        directAuto().warmup();
    }

    private Auto directAuto() {
        if (directAuto == null) {
            directAuto = SetlistAccess.anonymousAuto(defaultCommandName(), this);
        }
        return directAuto;
    }

    /** Package-private Setlist preparation seam. */
    void prepareForNesting() {
        setlistDriveOwnerIdentity();
        freeze();
    }

    private ComposerAccess.Preparation prepareSetlistOccurrence(FreezeTransaction transaction,
            List<ComposerAccess.LegHooks> legs, ComposerAccess.RunEffects effects) {
        setlistDriveOwnerIdentity();
        Definition existing = definition();
        com.tempo.internal.FreezeAhead.reached(authorState);
        if (existing != null) {
            return new ComposerAccess.Preparation(authorState, occurrence(existing, legs, effects));
        }
        Object transactionDefinition = transaction.composerDefinition(authorState);
        if (transactionDefinition != null) {
            return new ComposerAccess.Preparation(
                authorState, occurrence((Definition) transactionDefinition, legs, effects));
        }
        Definition prepared = com.tempo.internal.FreezeAhead.freezing(authorState,
            this::prepareDefinition);
        transaction.prepareComposer(authorState, prepared);
        return new ComposerAccess.Preparation(authorState, occurrence(prepared, legs, effects));
    }

    private ComposerAccess.Occurrence occurrence(Definition frozen) {
        return new ComposerAccess.Occurrence(
            frozen.routeSection(), fallback -> newRuntime(frozen, fallback),
            new ConnectorFactory(frozen, ComposerAccess.RunEffects.NONE,
                differential -> memo(frozen).route(differential)), hooks(frozen.segments()),
            () -> memo(frozen).json(), new FrozenKeys(frozen),
            () -> entryConstraints(frozen), () -> entryTrackWidth(frozen));
    }

    /**
     * an occurrence of {@code frozen} carrying one run's own commands: {@code legs} merge into
     * copies of their legs, and footprint inference runs again over the merged legs with
     * {@code effects} counted, so a command's footprint is planned for wherever it runs.
     * {@code frozen} and this Composer stay as they are; the occurrence writes its own
     * authored route once, on its first runtime.
     */
    private ComposerAccess.Occurrence occurrence(Definition frozen,
            List<ComposerAccess.LegHooks> legs, ComposerAccess.RunEffects effects) {
        if (legs.isEmpty() && effects.isEmpty()) {
            return occurrence(frozen);
        }
        Definition run = frozen.withSegments(RunMerge.prepare(
            frozen.authoredSegments(), legs, effects, Tempo.commands()));
        RouteMemo memo = new RouteMemo(run);
        return new ComposerAccess.Occurrence(run.routeSection(),
            fallback -> newRuntime(run, fallback, memo),
            new ConnectorFactory(frozen, effects, differential -> memo(frozen).route(differential)),
            hooks(run.segments()),
            memo::json, new MemoKeys(memo), () -> entryConstraints(run),
            () -> entryTrackWidth(run));
    }

    /** every hook command of {@code segments}, in leg order. */
    private static List<ComposerAccess.Hook> hooks(List<SegmentSpec> segments) {
        List<ComposerAccess.Hook> hooks = new ArrayList<>();
        for (int leg = 0; leg < segments.size(); leg++) {
            SegmentSpec spec = segments.get(leg);
            for (Lifecycle command : spec.runBefore()) {
                hooks.add(new ComposerAccess.Hook("runBefore", leg, command));
            }
            for (Lifecycle command : spec.runDuring()) {
                hooks.add(new ComposerAccess.Hook("runDuring", leg, command));
            }
            for (TimedTrigger trigger : spec.timedTriggers()) {
                // a whole-drive trigger is the run's own, which the run lists itself.
                if (trigger.mode() == TimedTrigger.TimingMode.DRIVE_PROGRESS) continue;
                hooks.add(new ComposerAccess.Hook("run", leg, trigger.lifecycle()));
            }
            for (Lifecycle command : spec.runAfter()) {
                hooks.add(new ComposerAccess.Hook("runAfter", leg, command));
            }
            if (spec.arriveWith() != null) {
                hooks.add(new ComposerAccess.Hook("arriveWith", leg, spec.arriveWith()));
            }
            if (spec.failCaseFallback() instanceof com.tempo.internal.Recoveries pair) {
                for (Lifecycle member : pair.members()) {
                    hooks.add(new ComposerAccess.Hook("runOnFailure", leg, member));
                }
            } else if (spec.failCaseFallback() != null) {
                hooks.add(new ComposerAccess.Hook("runOnFailure", leg, spec.failCaseFallback()));
            }
        }
        return hooks;
    }

    /**
     * a one-leg route from {@code start} to {@code next}'s authored start: the connecting
     * drive a Setlist runs when the robot is not at {@code next}'s start as it begins.
     * {@code start} is the robot's live pose in {@code next}'s frame, so the rotation
     * profile begins at the heading the robot has. Planning begins at the live pose.
     *
     * <p>it is authored in {@code next}'s origin alliance and frame and plans under the same
     * avoid mask and custom avoid zones, at the limits of a leg with no speed of its own
     * ({@code Speed.FULL}). Every other leg option keeps its default, and the leg ends at rest
     * facing the start heading; a differential drive whose {@code next} first waypoint names no
     * heading ends with none required. A heading-only gap is a zero-length leg, which the core
     * completes by turning in place. The connector has its own definition, so {@code next}'s
     * runtime, {@link RouteHandle} and segment indices are untouched.
     */
    private static final class ConnectorFactory implements Function<CorePose, ComposerAccess.Occurrence> {
        private final Definition next;
        private final ComposerAccess.RunEffects effects;
        // next's authored route for a differential drivetrain or any other; null where a run
        // makes the route its own.
        private final Function<Boolean, com.tempo.internal.AuthoredRoute> nextRoute;
        private volatile Inputs inputs;

        // A live config replacement invalidates the prepared connector limits and config.
        private record Inputs(com.tempo.config.TempoConfig config,
                com.tempo.internal.ConfigHandle handle, TrajectoryConstraints limits) {}

        ConnectorFactory(Definition next, ComposerAccess.RunEffects effects,
                Function<Boolean, com.tempo.internal.AuthoredRoute> nextRoute) {
            this(next, effects, nextRoute, null);
            if (Tempo.isReady() && next.startPose() != null) get();
        }

        ConnectorFactory(Definition next, ComposerAccess.RunEffects effects,
                Function<Boolean, com.tempo.internal.AuthoredRoute> nextRoute, Inputs inputs) {
            this.next = next;
            this.effects = effects;
            this.nextRoute = nextRoute;
            this.inputs = inputs;
        }

        private Inputs get() {
            var config = Tempo.config();
            Inputs held = inputs;
            if (held != null && held.config == config) return held;
            TrajectoryConstraints limits = Speed.FULL.of(config);
            com.tempo.internal.ConfigHandle handle = com.tempo.internal.ConfigHandle.of(config);
            // the angular caps every drive under the config runs at: a config whose caps
            // refuse refuses as the factory reads it, after Speed.FULL
            handle.angular();
            Inputs fresh = new Inputs(config, handle, limits);
            inputs = fresh;
            return fresh;
        }

        /**
         * next's authored route, which the core reads next's start, frame, zones and look-ahead
         * from: the one its runtimes share, else one with a single leg ending where it starts.
         */
        private com.tempo.internal.AuthoredRoute nextRoute(Inputs inputs) {
            boolean differential = inputs.config().isDifferential();
            com.tempo.internal.AuthoredRoute route =
                nextRoute == null ? null : nextRoute.apply(differential);
            if (route != null) return route;
            CorePose entry = next.startPose();
            SegmentSpec stay = CoreAuthoring.connectorLeg(new double[] {entry.xM(), entry.yM(),
                inputs.limits().maxVelocityMps(), inputs.limits().maxAccelerationMps2(),
                inputs.limits().maxCentripetalMps2(), 0.0, 0.0, 0.0, 0.0, 0.0,
                entry.headingRad(), entry.headingRad()});
            return com.tempo.internal.AuthoredRoute.read(RouteSerializer.authored(entry, null,
                next.originAlliance(), List.of(stay), null, next.avoidMask(),
                next.customAvoidZones(), next.preplanAhead(), differential));
        }

        @Override public ComposerAccess.Occurrence apply(CorePose start) {
            Inputs held = get();
            return connectorOccurrence(next, nextRoute(held), start, effects, held);
        }
    }

    /**
     * the connecting drive of a run carrying whole-run commands: its footprint is inferred with
     * them counted, runBefore's ahead of it and the rest during it, as the run's own legs are.
     * A whole-run {@code run} at a fraction of the drive measures the route's own path, so the
     * connector does not fire it.
     */
    private static ComposerAccess.Occurrence connectorOccurrence(Definition next,
            com.tempo.internal.AuthoredRoute nextRoute, CorePose start,
            ComposerAccess.RunEffects runEffects, ConnectorFactory.Inputs inputs) {
        ComposerAccess.RunEffects effects = new ComposerAccess.RunEffects(
            runEffects.before(), runEffects.during(), runEffects.after(),
            runEffects.connectorTriggers(), List.of());
        CorePose entry = next.startPose();
        boolean free = next.routeSection().entryHeadingFree();
        double[] leg = new double[12];
        com.tempo.internal.AuthoredRoute route = com.tempo.internal.AuthoredRoute.connector(
            nextRoute, inputs.handle(), Tempo.isReady() ? Tempo.pack().nativeHandle() : null,
            Tempo.config().footprint().circumradiusM(), start, free, leg);
        if (route == null) {
            // the connector query says why the start is off the field, in this binding's words
            CoreAuthoring.connector(start, entry, free, inputs.limits());
            throw com.tempo.internal.AuthoredRoute.coreRejected(
                "the connecting drive's start is off the field, which the connector query accepts");
        }
        SegmentSpec metadata = CoreAuthoring.connectorLeg(leg);
        RunMerge.Prepared prepared = effects.isEmpty()
            ? new RunMerge.Prepared(List.of(metadata), new TreeSlots.Layout(List.of(metadata)))
            : RunMerge.prepare(List.of(metadata), List.of(), effects, Tempo.commands());
        List<SegmentSpec> legs = prepared.segments();
        if (!effects.isEmpty()) {
            // the drive's one leg carries the run's commands: authored as any route is
            RouteSerializer.requireCrossingsInPack(List.of(legs.get(0)));
            RouteSerializer.requireTrackWidth(legs.get(0), Tempo.config());
            route = com.tempo.internal.AuthoredRoute.read(RouteSerializer.authored(start, null,
                next.originAlliance(), legs, null, next.avoidMask(), next.customAvoidZones(),
                next.preplanAhead(), inputs.config().isDifferential()));
        }
        com.tempo.internal.AuthoredRoute drive = route;
        // the drive as the serialized route the connector query and the config write, which
        // a runtime is built from where the core refuses the config's route settings: written
        // as the drive is made, under the config and pack it is made under
        String refusedText = inputs.handle().coreRefusal() == null ? null
            : RouteSerializer.connector(inputs.config(), next.originAlliance(),
                next.avoidMask(), next.customAvoidZones(), next.preplanAhead(),
                CoreAuthoring.connector(start, entry, free, inputs.limits()));
        Supplier<String> refusedRoute = refusedText == null ? null : () -> refusedText;
        ComposerAccess.RouteSection section = new ComposerAccess.RouteSection(start, metadata.target(),
            OptionalDouble.of(metadata.rotation().targetHeadingRad()), next.originAlliance(),
            next.runtimeAllianceSupplier() != null, next.routeSection().authoredFrameIdentity(),
            setlistDriveOwnerIdentity(), CONNECTOR_DEFINITION_ID, null, null, 1,
            metadata.rotation().freeHeading, false, false, 1.0);
        Definition built = new Definition(start, null, next.originAlliance(), next.runtimeAllianceSupplier(),
            false, next.preplanAhead(), legs, next.avoidMask(), next.customAvoidZones(), section,
            List.of(metadata), List.of(), prepared.layout(), List.of());
        return new ComposerAccess.Occurrence(section, fallback -> {
            Supplier<Alliance> source = next.runtimeAllianceSupplier();
            Supplier<Alliance> runtimeSource = source == null || fallback == null ? source : () -> {
                Alliance live = source.get();
                return live == null || live == Alliance.NEUTRAL ? fallback : live;
            };
            TempoAuto auto = new TempoAuto(start, next.originAlliance(), runtimeSource, false, legs,
                next.avoidMask(), next.customAvoidZones(), next.preplanAhead(), built.layout());
            auto.connectorRoute(drive, inputs.config(), inputs.handle(), refusedRoute);
            auto.markConnector();
            return auto;
        }, new ConnectorFactory(built, effects, differential -> drive, inputs), List.of(),
            () -> drive.text(inputs.handle(), Tempo.pack().nativeHandle()),
            () -> com.tempo.internal.RouteKey.of(drive, inputs.handle()),
            () -> entryConstraints(built), () -> entryTrackWidth(built));
    }

    private static double entryTrackWidth(Definition definition) {
        Control control = definition.segments().get(0).followMode();
        if (control == null) return Tempo.config().isDifferential() ? Tempo.config().trackWidthM() : 0.0;
        if (!control.isHeadingCoupled()) return 0.0;
        return control.trackM() > 0.0 ? control.trackM() : Tempo.config().trackWidthM();
    }

    private static TrajectoryConstraints entryConstraints(Definition definition) {
        return atConfiguredSpeeds(definition.segments().subList(0, 1),
            definition.speedLevels()).get(0).constraints();
    }

    // the runtime of the most recent occurrence, for RouteHandle to read. A route builds a
    // fresh one on every initialize, so the handle must resolve the CURRENT one rather than
    // capture the first; newRuntime(Definition) is the one place every occurrence (a
    // scheduled command, a nested Setlist run, a SimRun) passes through. A runtime built
    // there on a helper thread, ahead of a run or as a rescue of a slow build, is published
    // only as a run adopts it, since the build that loses a race is closed unused. Volatile
    // because a dashboard may poll the handle from a different thread than the one that ran it.
    private volatile TempoAuto liveRuntime;

    /** Package-private seam for {@link RouteHandle}; null until this route first runs. */
    TempoAuto liveRuntime() {
        return liveRuntime;
    }

    /**
     * a read-only view of this route while it runs, and after it ends.
     *
     * <p>{@link #command()} returns a WPILib {@code Command} that can finish without
     * driving. {@link RouteHandle#skippedSegments()}, {@link RouteHandle#phase()} and
     * {@link RouteHandle#replanFailed()} report the route's outcome. The handle follows
     * the route across runs and can be retained from robotInit.
     *
     * @return a read-only view of this route's runs
     */
    public RouteHandle handle() {
        return new RouteHandle(this);
    }

    private static Object setlistDriveOwnerIdentity() {
        Setlist.isConfigured(); // ensure Setlist installs its internal callbacks before access.
        return SetlistAccess.driveOwnerIdentity();
    }

    TempoAuto newRuntimeForTesting() {
        return newRuntime();
    }

    /**
     * add {@code command} to this leg's leg-entry hook list, the core's fired kind 0, which
     * recorded traces carry and no public verb authors; it starts as the leg starts driving.
     */
    Composer runDuringForTesting(Lifecycle command) {
        directDraft().runDuring.add(Objects.requireNonNull(command, "command"));
        return this;
    }

    ComposerAccess.Occurrence occurrenceForTesting() {
        setlistDriveOwnerIdentity();
        return occurrence(freeze());
    }

    ComposerAccess.RouteSection routeSectionForTesting() {
        setlistDriveOwnerIdentity();
        return freeze().routeSection();
    }

    private TempoAuto newRuntime() {
        return newRuntime(freeze());
    }

    // the route memo of the definition this Composer last built a runtime of.
    private volatile RouteMemo routeMemo;

    /** the memo of {@code frozen}, kept while this Composer builds runtimes of it. */
    private RouteMemo memo(Definition frozen) {
        RouteMemo memo = routeMemo;
        if (memo == null || memo.frozen != frozen) {
            memo = new RouteMemo(frozen);
            routeMemo = memo;
        }
        return memo;
    }

    /** the route keys of {@code frozen}, read through the memo this Composer holds for it. */
    private final class FrozenKeys implements com.tempo.internal.RouteKeys {
        private final Definition frozen;

        FrozenKeys(Definition frozen) {
            this.frozen = frozen;
        }

        @Override public com.tempo.internal.RouteKey get() {
            return memo(frozen).key();
        }

        @Override public boolean keyed() {
            return memo(frozen).shareable();
        }

        @Override public com.tempo.internal.RouteKey ifMade() {
            return memo(frozen).keyIfMade();
        }
    }

    /** the route keys of one run's own memo. */
    private record MemoKeys(RouteMemo memo) implements com.tempo.internal.RouteKeys {
        @Override public com.tempo.internal.RouteKey get() {
            return memo.key();
        }

        @Override public boolean keyed() {
            return memo.shareable();
        }

        @Override public com.tempo.internal.RouteKey ifMade() {
            return memo.keyIfMade();
        }
    }

    /**
     * a frozen definition's legs at the configured speeds, made once for each config it runs
     * under, and its authored route, which the core resolves under each config and every
     * runtime of the definition shares: a frozen definition is immutable, and a config rebuilt
     * from live suppliers resolves the same authored route again, unless a leg's replanning
     * inherits a robot value that moved, which the authored route carries. Reading never takes
     * a lock, so a loop comparing a route never waits on a helper reading it; two threads that
     * find the legs stale at once both make the same value.
     */
    static final class RouteMemo {
        private final Definition frozen;
        // the authored route of the legs as frozen.
        private final RouteSlot slot = new RouteSlot();
        // the two configs asked about last: a helper preparing a new config asks beside a loop
        // still on the one before it, and neither undoes what the other made.
        private volatile Written written;
        private volatile Written writtenBefore;
        private volatile Made made;
        private volatile Made madeBefore;
        // the key of the legs last asked about, so a loop comparing a route allocates nothing.
        private volatile Keyed keyed;

        private record Keyed(Made made, com.tempo.internal.RouteKey key) {}

        /**
         * what one config makes: its legs, and the core's reading of the config, null where
         * Tempo was not configured.
         */
        record Made(com.tempo.config.TempoConfig config,
                com.tempo.internal.ConfigHandle handle, List<SegmentSpec> legs, Written written) {}

        /** the legs one config's replanning writes into the authored route, and that route. */
        record Written(com.tempo.config.TempoConfig config, List<SegmentSpec> legs,
                RouteSlot slot) {}

        RouteMemo(Definition frozen) {
            this.frozen = frozen;
        }

        /** the legs under the active config. */
        Made get() {
            com.tempo.config.TempoConfig config = Tempo.isReady() ? Tempo.config() : null;
            Made held = made;
            if (held != null && held.config == config && config != null) {
                return held;
            }
            Made earlier = madeBefore;
            if (earlier != null && earlier.config == config && config != null) {
                return earlier;
            }
            Written authored = written();
            List<SegmentSpec> legs = atConfiguredSpeeds(authored.legs(), frozen.speedLevels());
            if (config != null && shareable()) {
                // a crossing whose terrain the pack lacks refuses where the route used to be
                // serialized for a new config: as a runtime of it is made
                RouteSerializer.requireCrossingsInPack(frozen.segments());
            }
            Made fresh = new Made(config,
                config == null ? null : com.tempo.internal.ConfigHandle.of(config), legs,
                authored);
            // legs made before Tempo is configured are never kept.
            if (config != null) {
                madeBefore = held;
                made = fresh;
            }
            return fresh;
        }

        /**
         * the authored route every runtime of the definition is built from, for a differential
         * drivetrain or any other; null for a route a run makes its own: one with no start pose,
         * which starts where a run names the robot's pose, and one that reads a target from a
         * supplier as a run starts.
         */
        com.tempo.internal.AuthoredRoute route(boolean differentialDrive) {
            return route(written(), differentialDrive);
        }

        /** {@link #route(boolean)} with the legs {@code authored} holds. */
        com.tempo.internal.AuthoredRoute route(Written authored, boolean differentialDrive) {
            if (!shareable()) {
                return null;
            }
            return authored.slot().get(differentialDrive, () -> RouteSerializer.authored(
                frozen.startPose(), frozen.startBias(), frozen.originAlliance(),
                authored.legs(), frozen.speedLevels(), frozen.avoidMask(),
                frozen.customAvoidZones(), frozen.preplanAhead(), differentialDrive));
        }

        /** the legs with their replanning under the active config. */
        private Written written() {
            com.tempo.config.TempoConfig config = Tempo.isReady() ? Tempo.config() : null;
            Written held = written;
            if (held != null && held.config == config && config != null) {
                return held;
            }
            Written earlier = writtenBefore;
            if (earlier != null && earlier.config == config && config != null) {
                return earlier;
            }
            List<SegmentSpec> legs = config == null ? frozen.segments()
                : replannedUnder(frozen.segments(), frozen.legReplanning(), config);
            RouteSlot kept = slotFor(legs, held);
            Written fresh = new Written(config, legs,
                kept != null ? kept : orNew(slotFor(legs, earlier)));
            if (config != null) {
                writtenBefore = held;
                written = fresh;
            }
            return fresh;
        }

        private static RouteSlot orNew(RouteSlot slot) {
            return slot != null ? slot : new RouteSlot();
        }

        // legs that replan alike share an authored route, so a config change they do not read
        // writes none. Null where {@code last} replans differently.
        private RouteSlot slotFor(List<SegmentSpec> legs, Written last) {
            if (legs == frozen.segments()) {
                return slot;
            }
            if (last != null && last.legs != frozen.segments()) {
                boolean same = true;
                for (int i = 0; i < legs.size() && same; i++) {
                    same = com.tempo.internal.LiveConfig.sameReplanning(
                        legs.get(i).replanSettings(), last.legs.get(i).replanSettings());
                }
                if (same) {
                    return last.slot;
                }
            }
            return null;
        }

        /**
         * the serialized route the core resolves the authored route to under the active config,
         * null where Tempo is not configured or a run makes the route its own.
         */
        String json() {
            Made held = get();
            com.tempo.internal.AuthoredRoute route = shared(held);
            return route == null ? null : route.text(held.handle, Tempo.pack().nativeHandle());
        }

        /**
         * what a runtime of the definition built now is built from, null where Tempo is not
         * configured or a run makes the route its own.
         */
        com.tempo.internal.RouteKey key() {
            Made held = get();
            Keyed known = keyed;
            if (known != null && known.made == held) {
                return known.key;
            }
            com.tempo.internal.AuthoredRoute route = shared(held);
            com.tempo.internal.RouteKey key =
                route == null ? null : com.tempo.internal.RouteKey.of(route, held.handle);
            if (held.config != null) {
                keyed = new Keyed(held, key);
            }
            return key;
        }

        /** {@link #key()} where it is made already, else null. Writes nothing. */
        com.tempo.internal.RouteKey keyIfMade() {
            com.tempo.config.TempoConfig config = Tempo.isReady() ? Tempo.config() : null;
            if (config == null) {
                return null;
            }
            Made held = made;
            if (held == null || held.config != config) {
                held = madeBefore;
                if (held == null || held.config != config) {
                    return null;
                }
            }
            Keyed known = keyed;
            if (known != null && known.made == held) {
                return known.key;
            }
            com.tempo.internal.AuthoredRoute route =
                held.written().slot().held(config.isDifferential());
            return route == null ? null : com.tempo.internal.RouteKey.of(route, held.handle);
        }

        /** whether a run keeps the definition's route: it has a start and reads no target. */
        private boolean shareable() {
            if (frozen.startPose() == null) {
                return false;
            }
            List<SegmentSpec> legs = frozen.segments();
            for (int i = 0; i < legs.size(); i++) {
                if (legs.get(i).targetSupplier() != null) return false;
            }
            return true;
        }

        private com.tempo.internal.AuthoredRoute shared(Made held) {
            if (held.config == null) {
                return null;
            }
            com.tempo.internal.AuthoredRoute route =
                route(held.written(), held.config.isDifferential());
            if (route != null) {
                RouteSerializer.requireCrossingsInPack(frozen.segments());
            }
            return route;
        }
    }

    private TempoAuto newRuntime(Definition frozen) {
        return newRuntime(frozen, null);
    }

    private TempoAuto newRuntime(Definition frozen, Alliance fallbackAlliance) {
        return newRuntime(frozen, fallbackAlliance, memo(frozen));
    }

    /**
     * {@code legs} with each leg authored at a {@link Speed} given that level's limits under the
     * active config. Legs whose limits already match keep their spec.
     */
    static List<SegmentSpec> atConfiguredSpeeds(List<SegmentSpec> legs, List<Speed> levels) {
        if (!Tempo.isReady() || levels == null) {
            return legs;
        }
        List<SegmentSpec> out = null;
        for (int i = 0; i < legs.size() && i < levels.size(); i++) {
            Speed level = levels.get(i);
            if (level == null) {
                continue;
            }
            SegmentSpec leg = legs.get(i);
            TrajectoryConstraints limits = level.constraints();
            if (limits.equals(leg.constraints())) {
                continue;
            }
            if (out == null) {
                out = new ArrayList<>(legs);
            }
            out.set(i, leg.withConstraints(limits));
        }
        return out == null ? legs : out;
    }

    /** a runtime of {@code frozen} from its legs under one config and its authored route. */
    private TempoAuto newRuntime(Definition frozen, Alliance fallbackAlliance, RouteMemo memo) {
        RouteMemo.Made route = memo.get();
        Supplier<Alliance> source = frozen.runtimeAllianceSupplier();
        Supplier<Alliance> occurrenceSource = source;
        if (source != null && fallbackAlliance != null) {
            occurrenceSource = () -> {
                Alliance live = source.get();
                return live == null || live == Alliance.NEUTRAL ? fallbackAlliance : live;
            };
        }
        TempoAuto auto = new TempoAuto(
            frozen.startPose(),
            frozen.originAlliance(),
            occurrenceSource,
            frozen.resetOdometry(),
            route.legs(),
            frozen.avoidMask(),
            frozen.customAvoidZones(),
            frozen.preplanAhead(),
            frozen.layout());
        auto.startBias(frozen.startBias());
        auto.routeFrom(differential -> memo.route(route.written(), differential),
            route.handle(), frozen.speedLevels());
        auto.publishLiveTo(runtime -> liveRuntime = runtime);
        if (com.tempo.internal.BuildInputs.active() == null) {
            liveRuntime = auto;
        }
        return auto;
    }

    private Definition freeze() {
        // frozen by robot code already: answered without the freeze lock, which a freeze on
        // another thread holds for as long as it prepares (FreezeAhead.settled)
        Definition frozen = definition();
        if (frozen != null && com.tempo.internal.FreezeAhead.settled(authorState)) {
            return frozen;
        }
        Definition prepared;
        synchronized (FreezeTransaction.MONITOR) {
            com.tempo.internal.FreezeAhead.reached(authorState);
            Definition existing = definition();
            if (existing != null) {
                return existing;
            }
            FreezeTransaction transaction = new FreezeTransaction();
            prepared = com.tempo.internal.FreezeAhead.freezing(authorState,
                this::prepareDefinition);
            transaction.prepareComposer(authorState, prepared);
            transaction.seal();
            transaction.committing();
            transaction.commit();
        }
        if (autoName != null) com.tempo.internal.AutoRegistry.frozen(this);
        return prepared;
    }

    /**
     * this route's content as text, freezing it: its serialized route, and each hook's kind,
     * leg and what it runs. Two routes with the same text run the same.
     */
    private String fingerprint() {
        Definition frozen = freeze();
        // a start or a target a run reads stands in as the origin; what reads it is keyed below
        List<SegmentSpec> legs = new ArrayList<>();
        List<SegmentSpec> underRobot = Tempo.isReady()
            ? replannedUnder(frozen.segments(), frozen.legReplanning(), Tempo.config())
            : frozen.segments();
        for (SegmentSpec leg : atConfiguredSpeeds(underRobot, frozen.speedLevels())) {
            legs.add(leg.targetSupplier() == null ? leg
                : leg.withSuppliedTarget(new Point2d(0.0, 0.0), leg.rotation()));
        }
        StringBuilder text = new StringBuilder(frozen.startPose() == null ? "startless\n" : "")
            .append(RouteSerializer.serialize(
                frozen.startPose() == null ? new CorePose(0.0, 0.0, 0.0) : frozen.startPose(),
                frozen.startBias(), frozen.originAlliance(), TempoAuto.startingAt(legs, 0.0), frozen.avoidMask(),
                frozen.customAvoidZones(), frozen.preplanAhead()));
        text.append("\nresetOdometry ").append(frozen.resetOdometry());
        for (Runnable action : finallyActions) {
            text.append("\nfinally ").append(com.tempo.internal.AutoRegistry.identity(action));
        }
        for (ComposerAccess.Hook hook : hooks(frozen.segments())) {
            text.append('\n').append(hook.kind()).append('@').append(hook.leg()).append(' ')
                .append(ComposerAccess.commandFingerprint(hook.command()));
        }
        List<SegmentSpec> segments = frozen.segments();
        for (int leg = 0; leg < segments.size(); leg++) {
            SegmentSpec spec = segments.get(leg);
            if (spec.until() != null) {
                text.append("\nendWhen@").append(leg + 1).append(' ')
                    .append(com.tempo.internal.AutoRegistry.identity(spec.until()));
            }
            if (spec.targetSupplier() != null) {
                text.append("\nto@").append(leg + 1).append(' ').append(
                    com.tempo.internal.AutoRegistry.identity(spec.targetSupplier().source()));
            }
            for (TimedTrigger trigger : spec.timedTriggers()) {
                if (trigger.condition() != null) {
                    text.append("\nrun@").append(leg + 1).append(' ')
                        .append(trigger.condition().fingerprint());
                }
            }
        }
        return text.toString();
    }

    private Definition definition() {
        return (Definition) authorState.definition;
    }

    // one console line, the first time this route freezes, when a leg asks for more than the
    // drivetrain's Speed.FULL (LimitsCheck)
    private void warnLimitsAboveFull(List<SegmentSpec> legs) {
        if (limitsChecked) {
            return;
        }
        limitsChecked = true;
        TrajectoryConstraints full = Speed.FULL.of(Tempo.config());
        List<double[]> limits = new ArrayList<>();
        for (SegmentSpec leg : atConfiguredSpeeds(legs, speedLevels)) {
            TrajectoryConstraints c = leg.constraints();
            limits.add(new double[] {
                c.maxVelocityMps(), c.maxAccelerationMps2(), c.maxCentripetalMps2()});
        }
        String line = com.tempo.internal.LimitsCheck.line(autoName,
            new double[] {full.maxVelocityMps(), full.maxAccelerationMps2(),
                full.maxCentripetalMps2()}, limits);
        if (line != null) {
            com.tempo.internal.TempoConsole.err(line);
        }
    }

    private Definition prepareDefinition() {
        beforeAhead = null;
        if (com.tempo.internal.FreezeAhead.inStep()) {
            // a step's freeze stays undoable, open leg and all
            beforeAhead = new BeforeAhead(openLeg, segments.size(), replanConfigs.size(),
                speedLevels.size(), legRotationRequests.size(), rotationChainHeadingRad);
            com.tempo.internal.FreezeAhead.preparing(authorState);
        }
        closeOpenLeg();
        OptionalDouble exitHeading = CoreAuthoring.validate(
            startPose, startBias, startsAtLivePose, resetOdometry, segments, legRotationRequests);
        long avoidMask = Tempo.pack().defaultAvoidMask();
        if (pendingAvoidMaskOp != null) {
            avoidMask = pendingAvoidMaskOp.applyAsLong(avoidMask);
        }
        TreeSlots.Layout layout = new TreeSlots.Layout(segments);
        for (SegmentSpec spec : segments) {
            prepareHooks(spec);
        }
        List<com.tempo.config.ReplanningConfigs> legReplanning = readLegReplanning();
        List<SegmentSpec> authored = List.copyOf(legReplanning.isEmpty()
            ? segments : replannedUnder(segments, legReplanning, Tempo.config()));
        List<SegmentSpec> copiedSegments = List.copyOf(
            ExtensionInference.inferSegmentExtensions(authored, Tempo.commands()));
        if (authorState.definitionIdentity != CONNECTOR_DEFINITION_ID) {
            warnLimitsAboveFull(copiedSegments);
        }
        Point2d finalTranslation = copiedSegments.get(copiedSegments.size() - 1).target();
        SegmentSpec finalSpec = copiedSegments.get(copiedSegments.size() - 1);
        ComposerAccess.RouteSection route = new ComposerAccess.RouteSection(
            startPose,
            finalTranslation,
            exitHeading,
            originAlliance,
            runtimeAllianceSupplier != null,
            authoredFrameIdentity(),
            SetlistAccess.boundDriveOwnerIdentity(),
            authorState.definitionIdentity,
            finalSpec.translationToleranceM(),
            finalSpec.rotationToleranceRad(),
            copiedSegments.size(),
            copiedSegments.get(0).rotation().freeHeading,
            startsAtLivePose,
            copiedSegments.stream().anyMatch(leg -> leg.targetSupplier() != null),
            defaults.junction instanceof Junction.Smooth smooth ? smooth.velocityFraction() : 0.0);
        return new Definition(
            startPose, startBias, originAlliance, runtimeAllianceSupplier, resetOdometry,
            preplanAhead != null ? preplanAhead : Tempo.config().preplanAhead(),
            copiedSegments, avoidMask, List.copyOf(customAvoidZones), route, authored,
            java.util.Collections.unmodifiableList(new ArrayList<>(speedLevels)), layout,
            legReplanning);
    }

    static OptionalDouble staticExitHeading(List<SegmentSpec> legs) {
        return CoreAuthoring.exitHeading(legs);
    }

    /**
     * each leg's replanning config as this freeze reads it, null for a leg without one, and
     * empty where no leg has one. Legs sharing one {@link #replanning} call read its suppliers
     * once, so they hold one value.
     */
    private List<com.tempo.config.ReplanningConfigs> readLegReplanning() {
        if (replanConfigs.stream().allMatch(java.util.Objects::isNull)) {
            return List.of();
        }
        Map<com.tempo.config.ReplanningConfigs, com.tempo.config.ReplanningConfigs> read =
            new IdentityHashMap<>();
        List<com.tempo.config.ReplanningConfigs> out = new ArrayList<>(replanConfigs.size());
        for (com.tempo.config.ReplanningConfigs authored : replanConfigs) {
            out.add(authored == null ? null : read.computeIfAbsent(authored,
                com.tempo.internal.ConfigAccess::readForRoute));
        }
        return java.util.Collections.unmodifiableList(out);
    }

    /**
     * {@code legs} with each leg's replanning resolved against {@code robot}.
     *
     * <p>a {@code Sensitivity} is a multiplier on that robot's derived threshold and a setting
     * the leg leaves out is the robot's, so what a leg runs with depends on the config it is
     * built under. Legs authored with raw {@link ReplanSettings} (including
     * {@link #noReplanning()}) are exact by construction and pass through. Returns {@code legs}
     * itself where nothing moves.
     */
    private static List<SegmentSpec> replannedUnder(List<SegmentSpec> legs,
            List<com.tempo.config.ReplanningConfigs> stated, com.tempo.config.TempoConfig robot) {
        if (stated.isEmpty()) {
            return legs;
        }
        Map<com.tempo.config.ReplanningConfigs, ReplanSettings> resolved = new IdentityHashMap<>();
        List<SegmentSpec> out = null;
        for (int i = 0; i < legs.size() && i < stated.size(); i++) {
            com.tempo.config.ReplanningConfigs leg = stated.get(i);
            if (leg == null) {
                continue;
            }
            ReplanSettings now =
                resolved.computeIfAbsent(leg, config -> config.resolveAgainst(robot));
            if (com.tempo.internal.LiveConfig.sameReplanning(now, legs.get(i).replanSettings())) {
                continue;
            }
            if (out == null) {
                out = new ArrayList<>(legs);
            }
            out.set(i, legs.get(i).withReplanSettings(now));
        }
        return out == null ? legs : out;
    }

    private Object authoredFrameIdentity() {
        return runtimeAllianceSupplier != null ? DRIVER_STATION_FRAME : NO_FLIP_FRAME;
    }

    private void ensureAuthorable() {
        AutoPoses.changed();
        // a freeze a step ahead of a pick made is undone: robot code never asked for it
        if (authorState.lifecycle != FreezeTransaction.AUTHORING
                && !com.tempo.internal.FreezeAhead.undo(authorState)) {
            throw new IllegalStateException("Composer definition is frozen and cannot be modified");
        }
    }

    private SegmentSpec snapshot(SegmentDraft draft) {
        HeadingSpec rotation = draft.rotation(rotationChainHeadingRad);
        Junction junction = segments.isEmpty() ? null : draft.values.junction;
        return new SegmentSpec(
            draft.target,
            draft.values.constraints,
            rotation,
            draft.timeoutS,
            List.copyOf(draft.runBefore),
            List.copyOf(draft.runDuring),
            List.copyOf(draft.runAfter),
            List.copyOf(draft.timedTriggers),
            draft.failCaseTimeoutS,
            draft.failCaseFallback,
            draft.translationToleranceM,
            draft.rotationToleranceRad,
            junction,
            List.copyOf(draft.keepIn),
            draft.values.follow,
            draft.values.gains,
            draft.until,
            draft.values.curve,
            List.copyOf(draft.aims),
            draft.values.extension,
            draft.values.replan,
            List.copyOf(draft.crossings),
            draft.arriveWith,
            draft.arriveWithFraction,
            draft.bias,
            draft.targetSupplier);
    }

    private void commit(SegmentDraft draft) {
        SegmentSpec spec = snapshot(draft);
        segments.add(spec);
        List<HeadingSpec.Keyframe> keyframes = spec.rotation().keyframes;
        replanConfigs.add(draft.values.replanConfig);
        speedLevels.add(draft.values.speedLevel);
        legRotationRequests.add(new boolean[] {draft.rotationTargets > 0, draft.aimTargets > 0});
        if (!keyframes.isEmpty()) {
            rotationChainHeadingRad = keyframes.get(keyframes.size() - 1).angleRad();
        }
    }

    /**
     * complete every hook of {@code spec} for the freeze, before anything reads what they
     * require: a command factory declared with no requirements is made once to read them, and
     * a Setlist hook freezes its Setlist and refuses one that drives.
     */
    static void prepareHooks(SegmentSpec spec) {
        spec.runBefore().forEach(NativeHooks::prepareAtFreeze);
        spec.runDuring().forEach(NativeHooks::prepareAtFreeze);
        for (TimedTrigger trigger : spec.timedTriggers()) {
            NativeHooks.prepareAtFreeze(trigger.lifecycle());
        }
        spec.runAfter().forEach(NativeHooks::prepareAtFreeze);
        if (spec.arriveWith() != null) {
            NativeHooks.prepareAtFreeze(spec.arriveWith());
        }
        if (spec.failCaseFallback() instanceof com.tempo.internal.Recoveries pair) {
            pair.members().forEach(NativeHooks::prepareAtFreeze);
        } else if (spec.failCaseFallback() != null) {
            NativeHooks.prepareAtFreeze(spec.failCaseFallback());
        }
    }

    private void appendAvoidMaskOp(LongUnaryOperator operation) {
        pendingAvoidMaskOp = pendingAvoidMaskOp == null
            ? operation
            : pendingAvoidMaskOp.andThen(operation);
    }

    /**
     * only the conditions {@link AimEvaluator} and the auto runtime can arm an aim on
     * are accepted. A rejected condition throws at authoring time and names the
     * alternatives; accepting it would leave the aim unarmed for the whole run.
     */
    private static Condition requireAimCondition(Condition c) {
        Objects.requireNonNull(c, "condition");
        if (!c.armsRotation()) {
            throw new IllegalArgumentException("[Tempo] a " + c.kindName() + " condition cannot"
                + " start an aim; use passed, entered, exited, inside, near, when or always, or a"
                + " fraction of the way along the leg");
        }
        // same id policy as run: an aim gated on an id that names no zone leaves the
        // rotation unarmed for the whole run.
        requireKnownTriggerElement(c);
        return c;
    }

    private static void requirePositive(double value, String label) {
        if (!Double.isFinite(value) || value <= 0.0) {
            throw new IllegalArgumentException(label + " must be positive; got " + value);
        }
    }

    /**
     * reject a route coordinate that is not on the field.
     *
     * <p>the pack bounds-checks the shapes it defines; route poses are checked here.
     * the field walls are a corner-node bound that leaves the start and the goal
     * connected, so a robot parked against a wall can still plan away and the planner
     * accepts an off-field target: it plans, drives into the wall and reports the leg
     * complete metres from the target.
     *
     * <p>the field is the pack's coordinate bounds: {@code [0, L] x [0, W]} for an
     * {@code alwaysBlue} pack and {@code [-L/2, L/2] x [-W/2, W/2]} for a {@code fieldCenter}
     * pack, as the core's planning fence reads them. Python and C++ decide the same cases;
     * the shared table is {@code tests/fixtures/api/routeBounds.json}.
     *
     * <p>the bound carries one robot circumradius of slack rather than being a strict box,
     * because a robot legitimately starts with its bumpers over the line and some packs
     * measure the playing surface rather than the carpet. Transposed x/y, centimetres and
     * inches all land far outside that slack.
     */
    private static void requireOnField(double x, double y, String what) {
        if (!Tempo.isReady()) return;
        var request = new com.google.gson.JsonObject();
        request.addProperty("op", "bounds");
        request.add("point", CoreAuthoring.numbers(x, y));
        request.addProperty("radius", Tempo.config().footprint().circumradiusM());
        request.addProperty("what", what);
        CoreAuthoring.check(request);
    }

    private static KeepIn elementRegion(String id, double margin) {
        double[] bounds = Tempo.pack().elementBounds(id);
        if (bounds == null) {
            throw new TempoException("no field element named '" + id + "' in the game pack");
        }
        return KeepIn.rectangle(
            bounds[0] - margin,
            bounds[1] - margin,
            bounds[2] + margin,
            bounds[3] + margin);
    }

    private static final class SegmentDefaults {
        private TrajectoryConstraints constraints;
        private Speed speedLevel;
        private Junction junction;
        private Control follow;
        private FollowerGains gains;
        private ReplanSettings replan;
        // the authored replanning config behind `replan`, when there was one: it
        // still holds the Sensitivity scale and which knobs were named, both of
        // which are resolved against the built config at freeze.
        private com.tempo.config.ReplanningConfigs replanConfig;
        private CurveStyle curve;
        private RobotExtension extension;

        private static SegmentDefaults initial() {
            SegmentDefaults values = new SegmentDefaults();
            values.constraints = Speed.FULL.constraints();
            values.speedLevel = Speed.FULL;
            values.junction = Arrival.THROUGH.junction();
            values.follow = Control.standard();
            values.curve = CurveStyle.SMOOTH;
            values.extension = RobotExtension.none();
            return values;
        }

        private SegmentDefaults copy() {
            SegmentDefaults copy = new SegmentDefaults();
            copy.constraints = constraints;
            copy.speedLevel = speedLevel;
            copy.junction = junction;
            copy.follow = follow;
            copy.gains = gains;
            copy.replan = replan;
            copy.replanConfig = replanConfig;
            copy.curve = curve;
            copy.extension = extension;
            return copy;
        }
    }

    private static final class SegmentDraft {
        private Point2d target;
        private final SegmentDefaults values;
        private final List<HeadingSpec.Keyframe> keyframes = new ArrayList<>();
        private Double endAngleRad;
        private Double endTurnRateRadS;
        private boolean faceTravel;
        private final List<HeadingSpec.LockMarker> rotationLocks = new ArrayList<>();
        private final List<Aim> aims = new ArrayList<>();
        private Aim reactiveEnd;
        // authored rotationTarget and aimTarget calls, which a differential leg refuses.
        private int rotationTargets;
        private int aimTargets;
        private Double timeoutS;
        private final List<Lifecycle> runBefore = new ArrayList<>();
        private final List<Lifecycle> runDuring = new ArrayList<>();
        private final List<Lifecycle> runAfter = new ArrayList<>();
        private final List<TimedTrigger> timedTriggers = new ArrayList<>();
        private Double failCaseTimeoutS;
        private Lifecycle failCaseFallback;
        private Double translationToleranceM;
        private Double rotationToleranceRad;
        private final List<KeepIn> keepIn = new ArrayList<>();
        private BooleanSupplier until;
        private final List<Crossing> crossings = new ArrayList<>();
        private Lifecycle arriveWith;
        private Double arriveWithFraction;
        private Bias bias;
        private com.tempo.internal.TargetSupplier targetSupplier;

        private SegmentDraft(Point2d target, SegmentDefaults values) {
            this.target = target;
            this.values = values;
        }

        private HeadingSpec rotation(double startHeadingRad) {
            List<HeadingSpec.Keyframe> frames = new ArrayList<>(keyframes);
            if (endAngleRad != null) {
                frames.add(new HeadingSpec.Keyframe(1.0, endAngleRad, endTurnRateRadS));
            }
            frames.sort(Comparator.comparingDouble(HeadingSpec.Keyframe::atFraction));
            // a waypoint that names no heading leaves the leg's heading to the core
            boolean free = frames.isEmpty() && reactiveEnd == null && !faceTravel;
            return new HeadingSpec(
                startHeadingRad, faceTravel, frames, rotationLocks, free);
        }

        /**
         * apply one aim to this segment. A fixed heading bakes: with no
         * {@link Aim#from(double)} it becomes the segment's end heading, with one
         * it becomes a keyframe there. Everything else is reactive and evaluated
         * per tick by {@link AimEvaluator}.
         */
        private void aim(Aim aim) {
            if (aim.isStatic()) {
                Double at = aim.atFraction();
                if (at == null) {
                    setStaticEnd(aim.headingRad(), aim.turnRateRadS());
                } else {
                    keyframes.add(new HeadingSpec.Keyframe(
                        at, aim.headingRad(), aim.turnRateRadS()));
                }
                return;
            }
            Aim armed = aim.armedByDefault();
            if (aim.atFraction() == null && aim.condition() == null) {
                // a whole-segment reactive aim replaces the previous one rather than
                // stacking, so `.aimTarget(a).aimTarget(b)` means b, same as a static end.
                clearReactiveEnd();
                endAngleRad = null;
                endTurnRateRadS = null;
                reactiveEnd = armed;
            }
            aims.add(armed);
        }

        private void setStaticEnd(double angleRad, Double turnRateRadS) {
            clearReactiveEnd();
            endAngleRad = angleRad;
            endTurnRateRadS = turnRateRadS;
        }

        private void clearReactiveEnd() {
            if (reactiveEnd == null) {
                return;
            }
            for (int i = 0; i < aims.size(); i++) {
                if (aims.get(i) == reactiveEnd) {
                    aims.remove(i);
                    break;
                }
            }
            reactiveEnd = null;
        }
    }

    // Package-private accessor for tests.
    List<SegmentSpec> segments() {
        Definition frozen = definition();
        return frozen == null ? List.copyOf(segments) : frozen.segments();
    }

    private record Definition(
        CorePose startPose,
        // the bias on the start pose, or null for none.
        Bias startBias,
        Alliance originAlliance,
        Supplier<Alliance> runtimeAllianceSupplier,
        boolean resetOdometry,
        int preplanAhead,
        List<SegmentSpec> segments,
        long avoidMask,
        List<AvoidZone> customAvoidZones,
        ComposerAccess.RouteSection routeSection,
        // the legs before footprint inference, which a run's own commands merge into.
        List<SegmentSpec> authoredSegments,
        // per leg, the Speed its limits came from, or null for explicit limits.
        List<Speed> speedLevels,
        TreeSlots.Layout layout,
        // per leg, its replanning config with its suppliers read, or null for a leg without one;
        // empty where no leg has one.
        List<com.tempo.config.ReplanningConfigs> legReplanning
    ) {
        /** this definition driving {@code run} in place of its own legs. */
        Definition withSegments(RunMerge.Prepared run) {
            return new Definition(startPose, startBias, originAlliance, runtimeAllianceSupplier,
                resetOdometry, preplanAhead, run.segments(), avoidMask,
                customAvoidZones, routeSection, authoredSegments, speedLevels, run.layout(),
                legReplanning);
        }
    }

    /**
     * immutable per-segment spec captured at segment commit time.
     * {@code junctionFromPrevious} is null for the first segment.
     */
    record SegmentSpec(
        Point2d target,
        TrajectoryConstraints constraints,
        HeadingSpec rotation,
        Double timeoutS,
        List<Lifecycle> runBefore,
        List<Lifecycle> runDuring,
        List<Lifecycle> runAfter,
        List<TimedTrigger> timedTriggers,
        Double failCaseTimeoutS,
        Lifecycle failCaseFallback,
        Double translationToleranceM,
        Double rotationToleranceRad,
        Junction junctionFromPrevious,
        List<KeepIn> keepIn,
        Control followMode,
        FollowerGains followerGains,
        java.util.function.BooleanSupplier until,
        CurveStyle curveStyle,
        List<Aim> aims,
        RobotExtension extension,
        ReplanSettings replanSettings,
        List<Crossing> crossings,
        Lifecycle arriveWith,
        Double arriveWithFraction,
        // the curve shape at this leg's target, or null for none.
        Bias bias,
        // the supplier the leg's target is read from as a run starts, or null for a fixed
        // target; the target is NaN until a run reads it.
        com.tempo.internal.TargetSupplier targetSupplier
    ) {
        /**
         * a leg with a fixed target.
         */
        public SegmentSpec(
                Point2d target, TrajectoryConstraints constraints, HeadingSpec rotation,
                Double timeoutS, List<Lifecycle> runBefore, List<Lifecycle> runDuring,
                List<Lifecycle> runAfter, List<TimedTrigger> timedTriggers, Double failCaseTimeoutS,
                Lifecycle failCaseFallback, Double translationToleranceM, Double rotationToleranceRad,
                Junction junctionFromPrevious, List<KeepIn> keepIn, Control followMode,
                FollowerGains followerGains, java.util.function.BooleanSupplier until,
                CurveStyle curveStyle, List<Aim> aims, RobotExtension extension,
                ReplanSettings replanSettings, List<Crossing> crossings, Lifecycle arriveWith,
                Double arriveWithFraction, Bias bias) {
            this(target, constraints, rotation, timeoutS, runBefore, runDuring, runAfter,
                timedTriggers, failCaseTimeoutS, failCaseFallback, translationToleranceM,
                rotationToleranceRad, junctionFromPrevious, keepIn, followMode, followerGains,
                until, curveStyle, aims, extension, replanSettings, crossings, arriveWith,
                arriveWithFraction, bias, null);
        }

        /**
         * a leg with no {@code arriveWith} command: Tempo drives the arrival itself.
         */
        public SegmentSpec(
                Point2d target, TrajectoryConstraints constraints, HeadingSpec rotation,
                Double timeoutS, List<Lifecycle> runBefore, List<Lifecycle> runDuring,
                List<Lifecycle> runAfter, List<TimedTrigger> timedTriggers, Double failCaseTimeoutS,
                Lifecycle failCaseFallback, Double translationToleranceM, Double rotationToleranceRad,
                Junction junctionFromPrevious, List<KeepIn> keepIn, Control followMode,
                FollowerGains followerGains, java.util.function.BooleanSupplier until,
                CurveStyle curveStyle, List<Aim> aims, RobotExtension extension,
                ReplanSettings replanSettings, List<Crossing> crossings) {
            this(target, constraints, rotation, timeoutS, runBefore, runDuring, runAfter,
                timedTriggers, failCaseTimeoutS, failCaseFallback, translationToleranceM,
                rotationToleranceRad, junctionFromPrevious, keepIn, followMode, followerGains,
                until, curveStyle, aims, extension, replanSettings, crossings, null, null, null);
        }

        /** a copy of this spec with the extension replaced (used by build-time inference). */
        public SegmentSpec withExtension(RobotExtension newExtension) {
            return new SegmentSpec(
                target, constraints, rotation, timeoutS,
                runBefore, runDuring, runAfter, timedTriggers,
                failCaseTimeoutS, failCaseFallback,
                translationToleranceM, rotationToleranceRad,
                junctionFromPrevious, keepIn, followMode, followerGains,
                until, curveStyle, aims, newExtension, replanSettings,
                crossings, arriveWith, arriveWithFraction, bias, targetSupplier);
        }

        /** a copy of this spec with its limits replaced (used when a route is built). */
        SegmentSpec withConstraints(TrajectoryConstraints newConstraints) {
            return new SegmentSpec(
                target, newConstraints, rotation, timeoutS,
                runBefore, runDuring, runAfter, timedTriggers,
                failCaseTimeoutS, failCaseFallback,
                translationToleranceM, rotationToleranceRad,
                junctionFromPrevious, keepIn, followMode, followerGains,
                until, curveStyle, aims, extension, replanSettings,
                crossings, arriveWith, arriveWithFraction, bias, targetSupplier);
        }

        /**
         * a copy of this spec driving to {@code newTarget} with {@code newRotation}, its supplier
         * read (used as a run starts).
         */
        SegmentSpec withSuppliedTarget(Point2d newTarget, HeadingSpec newRotation) {
            return new SegmentSpec(
                newTarget, constraints, newRotation, timeoutS,
                runBefore, runDuring, runAfter, timedTriggers,
                failCaseTimeoutS, failCaseFallback,
                translationToleranceM, rotationToleranceRad,
                junctionFromPrevious, keepIn, followMode, followerGains,
                until, curveStyle, aims, extension, replanSettings,
                crossings, arriveWith, arriveWithFraction, bias, null);
        }

        /** a copy of this spec with its heading profile replaced (used as a run starts). */
        SegmentSpec withRotation(HeadingSpec newRotation) {
            return new SegmentSpec(
                target, constraints, newRotation, timeoutS,
                runBefore, runDuring, runAfter, timedTriggers,
                failCaseTimeoutS, failCaseFallback,
                translationToleranceM, rotationToleranceRad,
                junctionFromPrevious, keepIn, followMode, followerGains,
                until, curveStyle, aims, extension, replanSettings,
                crossings, arriveWith, arriveWithFraction, bias, targetSupplier);
        }

        /** a copy of this spec with the replan settings replaced (used at freeze). */
        public SegmentSpec withReplanSettings(ReplanSettings newReplanSettings) {
            return new SegmentSpec(
                target, constraints, rotation, timeoutS,
                runBefore, runDuring, runAfter, timedTriggers,
                failCaseTimeoutS, failCaseFallback,
                translationToleranceM, rotationToleranceRad,
                junctionFromPrevious, keepIn, followMode, followerGains,
                until, curveStyle, aims, extension, newReplanSettings,
                crossings, arriveWith, arriveWithFraction, bias, targetSupplier);
        }
    }

    /** one ordered terrain crossing. The native allowance encodes twice its crossing depth. */
    record Crossing(String id, double allowanceM, Point2d target, Double headingRad) {
        public Crossing(String id, double allowanceM) {
            this(id, allowanceM, null, null);
        }

        public Crossing {
            if (target != null && (!Double.isFinite(target.xM()) || !Double.isFinite(target.yM()))) {
                throw new IllegalArgumentException("[Tempo] crossing target coordinates must be finite");
            }
            if (headingRad != null) {
                if (!Double.isFinite(headingRad)) {
                    throw new IllegalArgumentException("[Tempo] crossing heading must be finite");
                }
                if (target == null) {
                    throw new IllegalArgumentException("[Tempo] crossing heading requires a target");
                }
            }
        }
    }

}
