package com.tempo.wpi;

import com.tempo.internal.CorePose;

import com.tempo.Alliance;
import com.tempo.Bias;
import com.tempo.Composer;
import com.tempo.Condition;
import com.tempo.Field;
import com.tempo.PoseSupplier;
import com.tempo.Tempo;
import com.tempo.internal.ComposerAccess;
import com.tempo.internal.AutoPoses;
import com.tempo.internal.AuthoredAllianceFrame;
import com.tempo.internal.DirectRuns;
import com.tempo.internal.FreezeTransaction;
import com.tempo.internal.NativeHooks;
import com.tempo.internal.SchedulerPort;
import com.tempo.internal.SetlistAccess;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.wpilibj.Timer;
import com.tempo.internal.commands.Lifecycle;
import com.tempo.internal.commands.Frameworks;
import com.tempo.internal.commands.Lifecycles;
import java.util.Optional;
import java.util.ArrayList;
import java.util.Collections;
import java.util.IdentityHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Objects;
import java.util.Set;
import java.util.function.BooleanSupplier;
import java.util.function.Consumer;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

/**
 * an autonomous routine: paths, commands and groups run in the order written, compiled to a
 * fresh WPILib command tree on every run.
 *
 * <pre>{@code
 * Setlist.named("Ground intake")
 *     .drive(toReefIR).run(0, 1, superstructure.prepareL4())
 *     .then(superstructure.scoreL4())
 *     .drive(toCoralPickup)
 *         .run(0, 1, intake.intakeCommand())
 *         .endWhen(intake::hasPiece)
 *     .when(intake::hasPiece, scoreAtReefKR)
 *     .otherwise(retryPickup);
 * }</pre>
 *
 * <p>{@link #drive(Composer)} runs a path; the commands written after it belong to that run
 * alone, and merge with the path's own. {@link #at(int)} scopes the commands after it to the
 * drive to one waypoint of the path. {@link #then(Object)} runs a command as the next step,
 * and {@link #then(Setlist)} another Setlist in place; a step that drives the drivetrain has it
 * for as long as it runs, and the next path connects from wherever the robot then is.
 * {@link #wait(Time)} waits, and {@link #waitUntil(BooleanSupplier, Time)} waits for a check.
 * Groups take paths, commands, actions, Setlists, {@link Step#drive(Composer)} and
 * {@link Step#to(Pose2d)}.
 * {@link #when(BooleanSupplier, Object)} checks once, when the auto reaches it, and runs one
 * side. There are no loops or states. {@link #finallyDo(Runnable)} runs however the Setlist
 * ends.
 *
 * <p>A Setlist made with {@link #named(String)} is an auto: it registers with
 * {@code TempoAutos} and appears on {@code TempoAutos.chooser()}.
 * One made with {@code new Setlist()} is a reusable piece and
 * never registers. A piece with no drive runs as a hook of a route, in place of a command:
 *
 * <pre>{@code
 * Setlist SHOT = new Setlist()
 *     .then(() -> ss.setGoal(SHOOT))
 *     .waitUntil(ss::isShooting)
 *     .wait(Seconds.of(1.5))
 *     .then(() -> ss.setGoal(IDLE))
 *     .finallyDo(() -> ss.setGoal(IDLE));
 *
 * Composer.startAt(START).to(HUB).runAfter(SHOT).to(NEXT).run(0.8, SHOT);
 * }</pre>
 *
 * <p>Each run is one auto. Its clock starts on the root's first loop, and every route's
 * {@code Condition.matchTime} counts from it. The first route the auto starts resets odometry
 * by its own setting. Every later route compares the robot's live pose with its start as it
 * begins and drives there first when the robot is outside the arrival tolerance of the route
 * that just ended. Hook commands run as part of their route, so their subsystems belong to the
 * auto for its whole run, as a WPILib command group's members' do, and are checked with every
 * other step's when the Setlist freezes. When the auto's steps finish while a
 * {@code runOnFailure} recovery still runs, v2 schedules it as a tail holding its subsystems.
 * V3 keeps the root alive with its requirement union until its recovery children end.
 */
public final class Setlist implements Step, com.tempo.Auto, CommandResults.Value {
    private volatile AutoPoses.Cached cachedPoses;

    /**
     * the first route's start in the current alliance's frame, empty unless every path
     * reaches a route with the same fixed start.
     */
    @Override
    public Optional<Pose2d> getStartPose() { return poses().start(); }

    /**
     * the last route's end in the current alliance's frame, empty unless every path
     * finishes a route at the same fixed end.
     */
    @Override
    public Optional<Pose2d> getEndPose() { return poses().end(); }

    private AutoPoses.Cached poses() {
        var config = Tempo.config();
        var pack = Tempo.pack();
        Alliance alliance = com.tempo.internal.LiveAlliance.read();
        long revision = AutoPoses.revision();
        AutoPoses.Cached cached = cachedPoses;
        if (cached != null && cached.matches(config, pack, alliance, revision)) return cached;
        Node root = new SequenceNode(authoredChildren);
        Set<Node> preceded = identitySet();
        List<Node> routes = new ArrayList<>();
        collectRoutes(root, routes, identitySet(), RouteOrder.ALL, false, preceded, false);
        Alliance current = authoredAlliance(routes, alliance);
        cached = new AutoPoses.Cached(config, pack, alliance, revision,
            endpoint(root, current, RouteOrder.FIRST, preceded),
            endpoint(root, current, RouteOrder.LAST, preceded));
        cachedPoses = cached;
        return cached;
    }

    private static Alliance authoredAlliance(List<Node> routes, Alliance current) {
        if (current != null && current != Alliance.NEUTRAL) return current;
        AuthoredAllianceFrame frame = new AuthoredAllianceFrame();
        for (Node route : routes) {
            frame.addPath(ComposerAccess.originAlliance(((ComposerNode) route).composer));
        }
        Alliance fallback = frame.fallback();
        return fallback == null ? current : fallback;
    }

    private static Optional<Pose2d> endpoint(Node root, Alliance current, RouteOrder order,
            Set<Node> preceded) {
        List<Node> candidates = new ArrayList<>();
        if (!collectRoutes(root, candidates, identitySet(), order, false)) return Optional.empty();
        CorePose result = null;
        for (Node candidate : candidates) {
            if (candidate == null) return Optional.empty();
            Composer route = ((ComposerNode) candidate).composer;
            CorePose pose = order == RouteOrder.FIRST ? ComposerAccess.startPose(route, current)
                : ComposerAccess.endPose(route, current, !preceded.contains(candidate));
            if (pose == null || (result != null && (result.xM() != pose.xM()
                    || result.yM() != pose.yM() || result.headingRad() != pose.headingRad()))) {
                return Optional.empty();
            }
            result = pose;
        }
        return AutoPoses.answer(result);
    }

    private static final String MISSING_CHECK = "[Tempo] .when(...) needs a check; got none";
    static final String UNCONFIGURED = "[Tempo] Setlist.configure(...) must be called before use";
    private static Bindings bindings;
    private static Consumer<Lifecycle> scheduler =
        command -> Frameworks.get().schedule(command);
    // the robot clock: Timer.getTimestamp reads RobotController.getTime, the time source
    // AdvantageKit replaces with its log's timestamps, so a replay times every route as the
    // logged run did. getFPGATimestamp reads the hardware clock, which no replay controls.
    private static final DoubleSupplier ROBOT_CLOCK = Timer::getTimestamp;
    private static DoubleSupplier clock = ROBOT_CLOCK;
    // where recovery tails go, and how an auto learns whether the scheduler runs it directly.
    private static SchedulerPort schedulerPort = SchedulerPort.REAL;
    // set while a Setlist is built and run on this thread with a drivetrain, clock and
    // scheduler of its own (runPrivately).
    private static final ThreadLocal<Private> PRIVATE = new ThreadLocal<>();
    // every root compiles Tempo's own groups: a test seam for a host with no HAL, where making
    // a WPILib group fails as it creates the command scheduler.
    private static volatile boolean ownGroupsForTesting;

    static {
        SetlistAccess.install(Setlist::driveOwnerIdentityInternal,
            Setlist::scheduleComposerInternal,
            (name, route) -> new FreshRootCommand(new Setlist(name, false).drive(route).freeze())
                .warmFrom(() -> ((Setlist) ComposerAccess.directAuto(route)).warmedRoot()));
        SetlistAccess.installAnonymousAuto((name, route) -> new Setlist(name, false).drive(route));
        SetlistAccess.installBoundDriveOwner(Setlist::boundDriveOwner);
        SetlistAccess.installHooks(() -> clock().getAsDouble(), SetlistHook::new);
        com.tempo.internal.UnscheduledRuns.installScheduledAlone(
            command -> port().isScheduled(command) && !port().hasParent(command));
        com.tempo.internal.AutoRegistry.installWarmer(new com.tempo.internal.AutoRegistry.Warmer() {
            @Override public String fingerprint(com.tempo.Auto auto) {
                String calibration = com.tempo.internal.CalibrationAccess.fingerprint(auto);
                if (calibration != null) return calibration;
                if (auto instanceof Composer route) return ComposerAccess.fingerprint(route);
                if (auto instanceof Setlist setlist) return setlist.fingerprint();
                return null;
            }

            @Override public boolean frozen(com.tempo.Auto auto) {
                if (auto instanceof Composer route) return route.isFrozen();
                if (auto instanceof Setlist setlist) {
                    return setlist.authorState.lifecycle == FreezeTransaction.FROZEN;
                }
                return false;
            }

            @Override public boolean frozenAhead(com.tempo.Auto auto) {
                if (auto instanceof Composer route) {
                    return com.tempo.internal.FreezeAhead.isAhead(ComposerAccess.authorState(route));
                }
                if (auto instanceof Setlist setlist) {
                    return com.tempo.internal.FreezeAhead.isAhead(setlist.authorState);
                }
                return false;
            }

            @Override public boolean warm(com.tempo.Auto auto, boolean fromUpdate) {
                // an Auto robot code implements itself has nothing for Tempo to plan.
                if (auto instanceof Composer route) {
                    return ((Setlist) ComposerAccess.directAuto(route)).prePlan(fromUpdate);
                } else if (auto instanceof Setlist setlist) {
                    return setlist.prePlan(fromUpdate);
                }
                return false;
            }

            @Override public void freeze(com.tempo.Auto auto) {
                if (auto instanceof Composer route) {
                    ComposerAccess.freeze(route);
                } else if (auto instanceof Setlist setlist) {
                    setlist.freeze();
                }
            }

            @Override public boolean readyToWarm(com.tempo.Auto auto, boolean fromUpdate) {
                if (auto instanceof Composer route) {
                    return ((Setlist) ComposerAccess.directAuto(route)).readyToPrePlan(fromUpdate);
                }
                if (auto instanceof Setlist setlist) return setlist.readyToPrePlan(fromUpdate);
                return true;
            }

            @Override public void readyOffLoop(com.tempo.Auto auto, boolean fromUpdate) {
                if (auto instanceof Composer route) {
                    ((Setlist) ComposerAccess.directAuto(route)).prePlanOffLoop(fromUpdate);
                } else if (auto instanceof Setlist setlist) {
                    setlist.prePlanOffLoop(fromUpdate);
                }
            }

            @Override public void compile(com.tempo.Auto auto, boolean fromUpdate) {
                if (auto instanceof Composer route) {
                    ((Setlist) ComposerAccess.directAuto(route)).compileForPrePlan(fromUpdate);
                } else if (auto instanceof Setlist setlist) {
                    setlist.compileForPrePlan(fromUpdate);
                }
            }

            @Override public boolean prePlanned(com.tempo.Auto auto) {
                if (auto instanceof Composer route) {
                    return ((Setlist) ComposerAccess.directAuto(route)).startRoot()
                        .warmProgress().ready();
                }
                if (auto instanceof Setlist setlist) {
                    return setlist.startRoot().warmProgress().ready();
                }
                return false;
            }

            @Override public void unpinAll() {
                WarmSelection.unpinAll();
            }

            @Override public void onSchedulerLoop(Runnable action) {
                port().onLoopStart(action);
            }

            @Override public void prebuild(com.tempo.Auto auto) {
                if (auto instanceof Composer route) {
                    ((Setlist) ComposerAccess.directAuto(route)).prebuild();
                } else if (auto instanceof Setlist setlist) {
                    setlist.prebuild();
                }
            }

            @Override public Lifecycle option(String name, com.tempo.Auto auto) {
                if (auto instanceof Composer route) {
                    return new ChooserOption(name, auto,
                        () -> ((Setlist) ComposerAccess.directAuto(route)).scheduledRoot(),
                        () -> ((Setlist) ComposerAccess.directAuto(route)).warmedRoot());
                }
                if (auto instanceof Setlist setlist) {
                    return new ChooserOption(name, auto, setlist::scheduledRoot,
                        setlist::warmedRoot);
                }
                Supplier<Lifecycle> calibration = com.tempo.internal.CalibrationAccess.run(auto);
                return calibration == null ? null
                    : new ChooserOption(name, auto, calibration, () -> null);
            }
        });
    }

    private final String name;
    // whether this Setlist registered as an auto as it was made.
    private final boolean declared;
    // the actions finallyDo added, run in written order however the Setlist ends.
    private final List<Runnable> finallyActions = new ArrayList<>();
    private final List<Node> authoredChildren = new ArrayList<>();
    private final FreezeTransaction.SetlistAuthorState authorState =
        new FreezeTransaction.SetlistAuthorState();
    // the commands of the drive just written, which the per-run verbs add to; null once
    // another step follows it.
    private RunCommands openRun;
    // whether the step just written is a when(...) that otherwise(...) may complete.
    private boolean openWhen;
    // the root start() runs and the root schedule() schedules, each compiling a fresh tree on
    // every run, the root the latest start() or schedule() ran, and the command the latest
    // schedule() scheduled.
    private volatile FreshRootCommand directRoot;
    private volatile FreshRootCommand scheduledRoot;
    // held while either root is made: a helper thread readying a first pre-plan makes the root
    // Tempo.update() runs, and a start on the loop takes the one it made. Never held across a
    // freeze, which takes the freeze lock. A loop asking whether a root is made reads it without
    // the lock, which the helper holds for the whole compile.
    private final Object rootLock = new Object();
    private FreshRootCommand lastRun;
    // how many runs lastRun had started before the latest run, when the scheduler runs it: that
    // run has ended once lastRun has started more and is no longer running. A schedule made
    // inside the scheduler's loop starts on the next one, so the scheduler not holding the root
    // yet does not end the run.
    private int lastRunAfter;
    // when the latest run was scheduled (System.nanoTime()): a schedule the scheduler refuses,
    // for a robot disabled or a subsystem held by a command that will not yield, never starts,
    // so a root neither running nor held this long after it has ended.
    private long lastRunAtNs;
    private static final long REFUSED_AFTER_NS = 100_000_000L;
    private Lifecycle scheduled;

    /**
     * an empty routine named {@code name}; the name is the root command's name. The Setlist
     * registers itself with {@code TempoAutos} under it, so it appears on
     * {@code TempoAutos.chooser()}. Another auto under the same name is compared with this one
     * once both are complete, as {@code TempoAutos} describes.
     *
     * @param name the auto's name on the chooser and its root command's name; must not be blank
     * @return a new, empty Setlist
     */
    public static Setlist named(String name) {
        return new Setlist(name, true);
    }

    /**
     * an empty routine with no name: a reusable piece, never registered as an auto. It runs as
     * a step of another Setlist with {@link #then(Setlist)}, as a hook of a route when it does
     * not drive ({@code .runAfter(piece)}, {@code .run(0.8, piece)}), or on its own through
     * {@link #schedule()} and {@link #start()}. Its root command is named "Setlist".
     */
    public Setlist() {
        this(UNNAMED, false);
    }

    // the root command name of a Setlist made with no name.
    static final String UNNAMED = "Setlist";

    /** a routine that registers as an auto only when {@code declared}. */
    Setlist(String name, boolean declared) {
        if (name == null || name.isBlank()) {
            throw new IllegalArgumentException("Setlist name must be non-blank");
        }
        this.name = name;
        this.declared = declared;
        // a freeze a step ahead of a pick made, undone: the roots compiled from it go with the
        // runtimes built for them
        authorState.hooks.undone = this::dropRootsFrozenAhead;
        if (declared) com.tempo.internal.AutoRegistry.declared(name, this);
    }

    private void dropRootsFrozenAhead() {
        FreshRootCommand direct;
        FreshRootCommand scheduledOne;
        synchronized (rootLock) {
            direct = directRoot;
            scheduledOne = scheduledRoot;
            directRoot = null;
            scheduledRoot = null;
        }
        if (direct != null) direct.dropWarmup();
        if (scheduledOne != null) scheduledOne.dropWarmup();
    }

    /**
     * bind the drivetrain subsystem with its pose, odometry-reset and drive callbacks; no measured
     * speeds are reported.
     *
     * @param drive the drivetrain subsystem every route requires
     * @param poseGetter returns the robot's field-frame pose
     * @param poseSetter seeds odometry to a pose
     * @param velocityRunner drives the robot at robot-relative speeds, every loop while a route
     *     runs
     */
    public static synchronized void configure(
            Object drive,
            Supplier<Pose2d> poseGetter,
            Consumer<Pose2d> poseSetter,
            Consumer<ChassisSpeeds> velocityRunner) {
        configure(drive, poseGetter, poseSetter, velocityRunner, null);
    }

    /**
     * bind the drivetrain with its measured <b>robot-relative</b> speeds as well: a route's
     * first command, and the first after an arriveWith hand-off, steps from that motion within
     * the leg's limits instead of from rest. A null supplier, or one that answers null or a
     * non-finite component, reports nothing.
     *
     * @param drive the drivetrain subsystem every route requires
     * @param poseGetter returns the robot's field-frame pose
     * @param poseSetter seeds odometry to a pose
     * @param velocityRunner drives the robot at robot-relative speeds, every loop while a route
     *     runs
     * @param robotRelativeSpeeds returns the measured robot-relative speeds, or null for none
     */
    public static synchronized void configure(
            Object drive,
            Supplier<Pose2d> poseGetter,
            Consumer<Pose2d> poseSetter,
            Consumer<ChassisSpeeds> velocityRunner,
            Supplier<ChassisSpeeds> robotRelativeSpeeds) {
        com.tempo.internal.WpilibVersionGuard.require();
        Frameworks.validateRequirements(List.of(drive));
        bindings = new Bindings(
            Objects.requireNonNull(drive, "drive"),
            Objects.requireNonNull(poseGetter, "poseGetter"),
            Objects.requireNonNull(poseSetter, "poseSetter"),
            Objects.requireNonNull(velocityRunner, "velocityRunner"),
            robotRelativeSpeeds);
    }

    /**
     * bind the drivetrain's three methods with no subsystem, for a robot that does not run the
     * command scheduler, reporting no measured speeds.
     *
     * @param poseGetter returns the robot's field-frame pose
     * @param poseSetter seeds odometry to a pose
     * @param velocityRunner drives the robot at robot-relative speeds, every loop while a route
     *     runs
     */
    public static synchronized void configure(
            Supplier<Pose2d> poseGetter,
            Consumer<Pose2d> poseSetter,
            Consumer<ChassisSpeeds> velocityRunner) {
        com.tempo.internal.WpilibVersionGuard.require();
        configure(new UnscheduledDrive(), poseGetter, poseSetter, velocityRunner);
    }

    /**
     * the scheduler-free binding with the drivetrain's measured <b>robot-relative</b> speeds;
     * the binding {@code Tempo.configure(getPose, resetPose, getRobotRelativeSpeeds,
     * driveRobotRelative, config)} makes. A null supplier, or one that answers null or a
     * non-finite component, reports nothing.
     *
     * @param poseGetter returns the robot's field-frame pose
     * @param poseSetter seeds odometry to a pose
     * @param velocityRunner drives the robot at robot-relative speeds, every loop while a route
     *     runs
     * @param robotRelativeSpeeds returns the measured robot-relative speeds, or null for none
     */
    public static synchronized void configure(
            Supplier<Pose2d> poseGetter,
            Consumer<Pose2d> poseSetter,
            Consumer<ChassisSpeeds> velocityRunner,
            Supplier<ChassisSpeeds> robotRelativeSpeeds) {
        com.tempo.internal.WpilibVersionGuard.require();
        configure(new UnscheduledDrive(), poseGetter, poseSetter, velocityRunner,
            robotRelativeSpeeds);
    }

    /**
     * the requirement that stands for the drivetrain when it is bound with no subsystem. No
     * command can require it, so no hook can collide with the route it runs beside, and
     * {@link #start()} runs autos through {@code Tempo.update()}.
     */
    private static final class UnscheduledDrive implements com.tempo.internal.commands.LocalRequirement {
        @Override public String getName() { return "Drivetrain"; }
    }

    /**
     * whether the drivetrain has been bound.
     *
     * @return true once a {@code configure} call has bound the drivetrain
     */
    public static synchronized boolean isConfigured() { return bindings != null; }

    /**
     * the shared drivetrain binding, or null when Tempo has not been configured yet.
     *
     * @return the bound drivetrain wiring, or null
     */
    public static synchronized Bindings sharedBindings() { return bindings; }

    /**
     * drive {@code path}. The commands written after this, up to the next step, belong to
     * this run alone: they merge with the path's own commands and never change the path.
     *
     * @param path the path to drive
     * @return this Setlist, for chaining
     */
    public Setlist drive(Composer path) {
        Objects.requireNonNull(path, RunCommands.PATH_MISSING);
        RunCommands commands = new RunCommands();
        append(new ComposerNode(path, commands));
        openRun = commands;
        return this;
    }

    /**
     * drive from wherever the robot is to {@code target} and arrive facing its heading: one leg,
     * planned from the robot's pose as the step starts, as {@code drive(Tempo.to(target))}. The
     * step takes the commands {@link #drive(Composer)} takes, and {@code at(1)} is its one
     * waypoint. The target is authored for the blue alliance and mirrors like a Composer
     * waypoint. The leg runs under the config's defaults; a path with its own limits, arrival
     * or more waypoints is a {@link Composer}, driven with {@link #drive(Composer)}.
     *
     * <pre>{@code
     * Setlist.named("Score and park")
     *     .drive(toReef)
     *     .then(superstructure.scoreL4())
     *     .to(new Pose2d(2.0, 6.5, Rotation2d.kZero));
     * }</pre>
     *
     * @param target the pose to drive to
     * @return this Setlist, for chaining
     */
    public Setlist to(Pose2d target) {
        return drive(Tempo.to(target));
    }

    /**
     * drive from wherever the robot is to {@code target}, with no heading required there, as
     * {@link Composer#to(Translation2d)}. See {@link #to(Pose2d)}.
     *
     * @param target the point to drive to, in meters
     * @return this Setlist, for chaining
     */
    public Setlist to(Translation2d target) {
        return drive(Tempo.to(target));
    }

    /**
     * drive from wherever the robot is to ({@code x}, {@code y}), with no heading required
     * there, as {@link Composer#to(double, double)}. See {@link #to(Pose2d)}.
     *
     * @param x the target's x, in meters
     * @param y the target's y, in meters
     * @return this Setlist, for chaining
     */
    public Setlist to(double x, double y) {
        return drive(Tempo.to(x, y));
    }

    /**
     * drive from wherever the robot is to ({@code x}, {@code y}) and arrive facing
     * {@code heading}. See {@link #to(Pose2d)}.
     *
     * @param x the target's x, in meters
     * @param y the target's y, in meters
     * @param heading the heading to arrive facing
     * @return this Setlist, for chaining
     */
    public Setlist to(double x, double y, Rotation2d heading) {
        return drive(Tempo.to(x, y, heading));
    }

    /**
     * {@link #to(Pose2d)} with the curve shaped by {@code bias}.
     *
     * @param target the pose to drive to
     * @param bias the direction the robot arrives from, and its reach
     * @return this Setlist, for chaining
     */
    public Setlist to(Pose2d target, Bias bias) {
        return drive(Tempo.to(target, bias));
    }

    /**
     * {@link #to(Translation2d)} with the curve shaped by {@code bias}.
     *
     * @param target the point to drive to, in meters
     * @param bias the direction the robot arrives from, and its reach
     * @return this Setlist, for chaining
     */
    public Setlist to(Translation2d target, Bias bias) {
        return drive(Tempo.to(target, bias));
    }

    /**
     * {@link #to(double, double)} with the curve shaped by {@code bias}.
     *
     * @param x the target's x, in meters
     * @param y the target's y, in meters
     * @param bias the direction the robot arrives from, and its reach
     * @return this Setlist, for chaining
     */
    public Setlist to(double x, double y, Bias bias) {
        return drive(Tempo.to(x, y, bias));
    }

    /**
     * {@link #to(double, double, Rotation2d)} with the curve shaped by {@code bias}.
     *
     * @param x the target's x, in meters
     * @param y the target's y, in meters
     * @param heading the heading to arrive facing
     * @param bias the direction the robot arrives from, and its reach
     * @return this Setlist, for chaining
     */
    public Setlist to(double x, double y, Rotation2d heading, Bias bias) {
        return drive(Tempo.to(x, y, heading, bias));
    }

    /**
     * drive from wherever the robot is to the pose {@code target} answers as the step starts,
     * as {@link Composer#to(PoseSupplier)}: read once, in the field frame, never mirrored. A
     * supplier that answers {@code null} or throws fails the drive.
     *
     * @param target answers the field-frame pose to drive to, read once as the step starts
     * @return this Setlist, for chaining
     */
    public Setlist to(PoseSupplier target) {
        return drive(Tempo.to(target));
    }

    /**
     * drive from wherever the robot is to the point {@code target} answers as the step starts,
     * with no heading required there. See {@link #to(PoseSupplier)}.
     *
     * @param target answers the field-frame point to drive to, read once as the step starts
     * @return this Setlist, for chaining
     */
    public Setlist to(Supplier<Translation2d> target) {
        return drive(Tempo.to(target));
    }

    /**
     * scope the commands after this to the drive to waypoint {@code n} of the path just driven,
     * until the next {@code at} or the next step. Waypoints count from 1 as the path editor
     * numbers them; the start is not one, so waypoint n is where the path's n-th drive ends.
     *
     * @param n the waypoint, counted from 1; the start is not one
     * @return this Setlist, for chaining
     */
    public Setlist at(int n) {
        runCommands().at(n);
        return this;
    }

    /**
     * run {@code command} before the run and its connecting drive, and wait for it; after
     * {@code at(n)}, before the drive to waypoint n starts.
     *
     * @param commandValue the WPILib command to run
     * @return this Setlist, for chaining
     */
    public Setlist runBefore(Object commandValue) {
        Lifecycle command = Lifecycle.from(commandValue);
        runCommands().runBefore(command);
        return this;
    }

    /**
     * run {@code command} once the robot has covered {@code fraction} of the run's path
     * distance, across all its waypoints; after {@code at(n)}, of the drive to waypoint n. The
     * connecting drive does not count. The command runs until it finishes or the route ends. The
     * trigger fires before its waypoint counts as reached; a drive that ends without arriving
     * does not fire it.
     *
     * @param fraction fraction of distance along the run's path, 0 to 1
     * @param commandValue the WPILib command to run
     * @return this Setlist, for chaining
     */
    public Setlist run(double fraction, Object commandValue) {
        Lifecycle command = Lifecycle.from(commandValue);
        runCommands().run(fraction, command);
        return this;
    }

    /**
     * run {@code action} once at {@code fraction} of the path distance, as
     * {@link #run(double, Object)}.
     *
     * @param fraction fraction of distance along the run's path, 0 to 1
     * @param action the action to run once
     * @return this Setlist, for chaining
     */
    public Setlist run(double fraction, Runnable action) {
        return run(fraction, com.tempo.internal.NativeHooks.once(action));
    }

    /**
     * run {@code command} from {@code from} to {@code to} of the run's path distance (after
     * {@code at(n)}, of the drive to waypoint n), and end it, interrupted, at {@code to} or when
     * the drive ends first.
     *
     * @param from fraction of distance along the run's path where the window starts, 0 to 1
     * @param to fraction of distance along the run's path where the window ends, 0 to 1
     * @param commandValue the WPILib command to run
     * @return this Setlist, for chaining
     */
    public Setlist run(double from, double to, Object commandValue) {
        Lifecycle command = Lifecycle.from(commandValue);
        runCommands().run(from, to, command);
        return this;
    }

    /**
     * run {@code command} once {@code when} holds while the run drives. Before any
     * {@code at(n)}, {@code Condition.progress}, {@code Condition.matchTime},
     * {@code Condition.when}, {@code Condition.inside}, {@code Condition.near} and their
     * combinations apply; after {@code at(n)}, every condition {@code Composer.run} takes, on
     * the drive to waypoint n.
     *
     * @param when the condition that fires the hook
     * @param commandValue the WPILib command to run
     * @return this Setlist, for chaining
     */
    public Setlist run(Condition when, Object commandValue) {
        Lifecycle command = Lifecycle.from(commandValue);
        runCommands().run(when, command);
        return this;
    }

    /**
     * run {@code command} once the run has arrived, and wait for it; after {@code at(n)},
     * once the robot reaches waypoint n. Several run one after another in the order written. A
     * run that gives up, or whose last leg fails (it gives up on its time, stalls, owes a
     * required crossing or has no route), skips them. A last waypoint that is only missed,
     * ended outside its tolerance, still runs them. {@code runOnFailure} covers both endings.
     *
     * @param commandValue the WPILib command to run
     * @return this Setlist, for chaining
     */
    public Setlist runAfter(Object commandValue) {
        Lifecycle command = Lifecycle.from(commandValue);
        runCommands().runAfter(command);
        return this;
    }

    /**
     * end the run early once {@code check} is true; after {@code at(n)}, end the drive to
     * waypoint n and let
     * the path go on.
     *
     * @param check read every loop; the run ends once it returns true
     * @return this Setlist, for chaining
     */
    public Setlist endWhen(BooleanSupplier check) {
        runCommands().endWhen(check);
        return this;
    }

    /**
     * end the run once it has driven for {@code duration}, its connecting drive included;
     * after {@code at(n)}, give up on waypoint n. Either way it counts as a failure.
     *
     * @param duration how long the run may drive before it gives up
     * @return this Setlist, for chaining
     */
    public Setlist giveUpAfter(Time duration) {
        RunCommands open = runCommands();
        Objects.requireNonNull(duration, RunCommands.GIVE_UP_MISSING);
        open.giveUpAfter(duration.in(Units.Seconds));
        return this;
    }

    /**
     * run {@code command} once if the run fails: a leg fails, its route cannot be built or
     * started, a tick faults, or the run gives up; after {@code at(n)}, if the drive to waypoint
     * n fails. It outlives the run.
     *
     * @param commandValue the WPILib command to run
     * @return this Setlist, for chaining
     */
    public Setlist runOnFailure(Object commandValue) {
        Lifecycle command = Lifecycle.from(commandValue);
        runCommands().runOnFailure(command);
        return this;
    }

    /**
     * run {@code action} once before the run and its connecting drive; after {@code at(n)}, before
     * leg n.
     *
     * <p>A lambda or method reference that returns a {@code boolean} reaches the check
     * overload, which waits; one that returns a command reaches the factory overload.
     *
     * @param action the action to run once
     * @return this Setlist, for chaining
     */
    public Setlist runBefore(Runnable action) {
        RunCommands open = runCommands();
        open.runBefore(once(action));
        return this;
    }

    /**
     * hold the robot still before the run and its connecting drive until {@code check} returns
     * true; after {@code at(n)}, before the drive to waypoint n starts.
     *
     * <p>A lambda or method reference that returns a {@code boolean} reaches this overload and
     * waits; one that returns nothing is an action and runs once.
     *
     * @param check read every loop; the robot holds still until it returns true
     * @return this Setlist, for chaining
     */
    public Setlist runBefore(BooleanSupplier check) {
        RunCommands open = runCommands();
        open.runBefore(until(check));
        return this;
    }

    /**
     * run {@code action} once as the window from {@code from} to {@code to} starts, as
     * {@link #run(double, double, Object)}.
     *
     * <p>A lambda or method reference that returns a {@code boolean} runs here once as an
     * action, and its result is dropped; {@code waitUntil} waits on a check.
     *
     * @param from fraction of distance along the run's path where the window starts, 0 to 1
     * @param to fraction of distance along the run's path where the window ends, 0 to 1
     * @param action the action to run once
     * @return this Setlist, for chaining
     */
    public Setlist run(double from, double to, Runnable action) {
        RunCommands open = runCommands();
        open.run(from, to, once(action));
        return this;
    }

    /**
     * run {@code onStart} as the window from {@code from} to {@code to} starts and {@code onEnd}
     * as it ends, as {@link #run(double, double, Object)}; the window ends sooner when a hook
     * that needs the same subsystem takes over.
     *
     * <p>A lambda or method reference that returns a {@code boolean} runs here once as an
     * action, and its result is dropped; {@code waitUntil} waits on a check.
     *
     * @param from fraction of distance along the run's path where the window starts, 0 to 1
     * @param to fraction of distance along the run's path where the window ends, 0 to 1
     * @param onStart runs as the window starts
     * @param onEnd runs as the window ends
     * @return this Setlist, for chaining
     */
    public Setlist run(double from, double to, Runnable onStart, Runnable onEnd) {
        RunCommands open = runCommands();
        Objects.requireNonNull(onStart, RunCommands.COMMAND_MISSING);
        open.run(from, to, NativeHooks.window(onStart, onEnd));
        return this;
    }

    /**
     * run {@code action} once when {@code when} holds while the run drives, as {@link
     * #run(Condition, Object)}.
     *
     * <p>A lambda or method reference that returns a {@code boolean} runs here once as an
     * action, and its result is dropped; {@code waitUntil} waits on a check.
     *
     * @param when the condition that fires the hook
     * @param action the action to run once
     * @return this Setlist, for chaining
     */
    public Setlist run(Condition when, Runnable action) {
        RunCommands open = runCommands();
        Objects.requireNonNull(when, RunCommands.CONDITION_MISSING);
        open.run(when, once(action));
        return this;
    }

    /**
     * run {@code action} once the run has arrived; after {@code at(n)}, once the robot reaches
     * waypoint n.
     *
     * <p>A lambda or method reference that returns a {@code boolean} reaches the check
     * overload, which waits; one that returns a command reaches the factory overload.
     *
     * @param action the action to run once
     * @return this Setlist, for chaining
     */
    public Setlist runAfter(Runnable action) {
        RunCommands open = runCommands();
        open.runAfter(once(action));
        return this;
    }

    /**
     * once the run has arrived, hold the robot still until {@code check} returns true; after
     * {@code at(n)}, once the robot reaches waypoint n.
     *
     * <p>A lambda or method reference that returns a {@code boolean} reaches this overload and
     * waits; one that returns nothing is an action and runs once.
     *
     * @param check read every loop; the robot holds still until it returns true
     * @return this Setlist, for chaining
     */
    public Setlist runAfter(BooleanSupplier check) {
        RunCommands open = runCommands();
        open.runAfter(until(check));
        return this;
    }

    /**
     * run {@code action} once if the run fails: a leg fails, its route cannot be built or
     * started, a tick faults, or the run gives up; after {@code at(n)}, if the drive to waypoint
     * n fails.
     *
     * <p>A lambda or method reference that returns a {@code boolean} runs here once as an
     * action, and its result is dropped; {@code waitUntil} waits on a check.
     *
     * @param action the action to run once
     * @return this Setlist, for chaining
     */
    public Setlist runOnFailure(Runnable action) {
        RunCommands open = runCommands();
        open.runOnFailure(once(action));
        return this;
    }

    /**
     * run {@code action} once as the next step of the auto.
     *
     * <p>A lambda or method reference that returns a {@code boolean} reaches the check
     * overload, which waits; one that returns a command reaches the factory overload.
     *
     * @param action the action to run once
     * @return this Setlist, for chaining
     */
    public Setlist then(Runnable action) {
        return then(once(action));
    }

    /**
     * refused as the Setlist freezes: {@code .then(ss::isShooting)} reaches this overload, and
     * a step runs once rather than waiting. Waiting for a check is
     * {@link #waitUntil(BooleanSupplier)}.
     *
     * @param check a check, which this overload refuses at freeze
     * @return this Setlist, for chaining
     */
    public Setlist then(BooleanSupplier check) {
        Objects.requireNonNull(check, RunCommands.COMMAND_MISSING);
        return append(new RefusedCheckNode());
    }

    // tests/fixtures/api/commandWorkflow.json, messages.checkStep
    static final String CHECK_STEP = "[Tempo] a check given as a step would run once and not"
        + " wait; wait for it with .waitUntil(check)";

    /**
     * wait until {@code check} returns true, as the next step. A check that never comes true
     * holds the auto here; {@link #waitUntil(BooleanSupplier, Time)} bounds the wait.
     *
     * @param check read every loop; the wait ends once it returns true
     * @return this Setlist, for chaining
     */
    public Setlist waitUntil(BooleanSupplier check) {
        return then(until(check));
    }

    /**
     * wait until {@code check} returns true or {@code timeout} has passed, whichever comes
     * first, as the next step. Running out of time is not a failure: the next step runs either
     * way, and a {@code .when(check, ...)} after it can branch on what happened.
     *
     * @param check read every loop; the wait ends once it returns true
     * @param timeout the longest the wait lasts
     * @return this Setlist, for chaining
     */
    public Setlist waitUntil(BooleanSupplier check, Time timeout) {
        Objects.requireNonNull(timeout, RunCommands.WAIT_MISSING);
        return then(NativeHooks.until(Objects.requireNonNull(check, RunCommands.COMMAND_MISSING),
            timeout.in(Units.Seconds)));
    }

    /**
     * run {@code action} once as this Setlist ends, however it ends: its steps finished, it was
     * interrupted, or the auto holding it ended. Several run in the order written. As a hook of
     * a route, it runs as the hook ends, which is at the latest when the route ends. Write it
     * last; it belongs to the whole Setlist, not to the step above it.
     *
     * @param action runs once as the Setlist ends
     * @return this Setlist, for chaining
     */
    public Setlist finallyDo(Runnable action) {
        ensureAuthorable();
        finallyActions.add(Objects.requireNonNull(action, RunCommands.COMMAND_MISSING));
        openRun = null;
        openWhen = false;
        return this;
    }

    /**
     * run {@code setlist}'s steps before the run drives, and wait for them, in order with its
     * other {@code runBefore} hooks; after {@code at(n)}, before the drive to waypoint n. The
     * Setlist must not drive: one with a drive or a drivetrain command fails the freeze.
     *
     * @param setlist the Setlist to run; it must not drive
     * @return this Setlist, for chaining
     */
    public Setlist runBefore(Setlist setlist) {
        runCommands().runBefore(SetlistAccess.setlistHook("runBefore", setlist));
        return this;
    }

    /**
     * run {@code setlist}'s steps once the run has arrived, and wait for them, in order with its
     * other {@code runAfter} hooks; after {@code at(n)}, once the robot reaches waypoint n. The
     * Setlist must not drive.
     *
     * @param setlist the Setlist to run; it must not drive
     * @return this Setlist, for chaining
     */
    public Setlist runAfter(Setlist setlist) {
        runCommands().runAfter(SetlistAccess.setlistHook("runAfter", setlist));
        return this;
    }

    /**
     * run {@code setlist}'s steps at {@code fraction} of the path distance while the run keeps
     * driving, as {@link #run(double, Object)}. The Setlist must not drive.
     *
     * @param fraction fraction of distance along the run's path, 0 to 1
     * @param setlist the Setlist to run; it must not drive
     * @return this Setlist, for chaining
     */
    public Setlist run(double fraction, Setlist setlist) {
        return run(fraction, SetlistAccess.setlistHook("run", setlist));
    }

    /**
     * run {@code setlist}'s steps over the window from {@code from} to {@code to}, as
     * {@link #run(double, double, Object)}. The Setlist must not drive.
     *
     * @param from fraction of distance along the run's path where the window starts, 0 to 1
     * @param to fraction of distance along the run's path where the window ends, 0 to 1
     * @param setlist the Setlist to run; it must not drive
     * @return this Setlist, for chaining
     */
    public Setlist run(double from, double to, Setlist setlist) {
        return run(from, to, SetlistAccess.setlistHook("run", setlist));
    }

    /**
     * run {@code setlist}'s steps once {@code when} holds while the run drives, as
     * {@link #run(Condition, Object)}. The Setlist must not drive.
     *
     * @param when the condition that fires the hook
     * @param setlist the Setlist to run; it must not drive
     * @return this Setlist, for chaining
     */
    public Setlist run(Condition when, Setlist setlist) {
        return run(when, SetlistAccess.setlistHook("run", setlist));
    }

    /**
     * run {@code command} while {@code condition} holds, from the start of the run's drive
     * until the run ends; after {@code at(n)}, from the start of the drive to waypoint n until
     * the route ends. It starts each time the condition comes to hold and is interrupted each
     * time it stops holding, as {@code Composer.runWhile} runs it. The condition is a state:
     * {@code Condition.near}, {@code inside}, {@code matchTime}, {@code when} or a combination.
     *
     * @param condition the state that runs the hook while it holds
     * @param commandValue the WPILib command to run
     * @return this Setlist, for chaining
     */
    public Setlist runWhile(Condition condition, Object commandValue) {
        Lifecycle command = Lifecycle.from(commandValue);
        runCommands().runWhile(condition, command);
        return this;
    }

    /**
     * run {@code onStart} each time {@code condition} comes to hold, as {@link #runWhile(Condition, Object)}.
     *
     * @param condition the state that runs the hook while it holds
     * @param onStart runs each time the condition comes to hold
     * @return this Setlist, for chaining
     */
    public Setlist runWhile(Condition condition, Runnable onStart) {
        return runWhile(condition, NativeHooks.window(onStart, null));
    }

    /**
     * run {@code onStart} each time {@code condition} comes to hold and {@code onEnd} each time
     * it stops holding or the run ends while it holds, as {@link #runWhile(Condition, Object)}.
     *
     * @param condition the state that runs the hook while it holds
     * @param onStart runs each time the condition comes to hold
     * @param onEnd runs each time the condition stops holding, and when the run ends while it holds
     * @return this Setlist, for chaining
     */
    public Setlist runWhile(Condition condition, Runnable onStart, Runnable onEnd) {
        return runWhile(condition, NativeHooks.window(onStart, onEnd));
    }

    /**
     * run {@code setlist}'s steps each time {@code condition} comes to hold, and end them,
     * interrupted, each time it stops holding, as {@link #runWhile(Condition, Object)}. The
     * Setlist must not drive.
     *
     * @param condition the state that runs the hook while it holds
     * @param setlist the Setlist to run; it must not drive
     * @return this Setlist, for chaining
     */
    public Setlist runWhile(Condition condition, Setlist setlist) {
        return runWhile(condition, SetlistAccess.setlistHook("runWhile", setlist));
    }

    /**
     * make a command with {@code factory} and run it before the run (or waypoint n's drive) drives,
     * and wait for it.
     *
     * <p>A lambda or method reference whose call returns a value, such as
     * {@code () -> motor.setControl(request)}, also reaches this overload. Its call is the
     * action: it runs once as the hook starts, and a value that is not a command is dropped.
     *
     * @param factory makes the command each time the hook starts
     * @return this Setlist, for chaining
     */
    public Setlist runBefore(Supplier<?> factory) {
        RunCommands open = runCommands();
        open.runBefore(Setlist.factory("runBefore", factory));
        return this;
    }

    /**
     * make a command with {@code factory} and run it before the run (or waypoint n's drive) drives,
     * and wait for it.
     *
     * <p>{@code requirements} are the subsystems the command made requires; the auto holds them
     * from its freeze. A command made that requires another is refused as it is made, which ends
     * the auto.
     *
     * @param factory makes the command each time the hook starts
     * @param requirements the subsystems the command made requires
     * @return this Setlist, for chaining
     */
    public Setlist runBefore(Supplier<?> factory,
            Object... requirements) {
        RunCommands open = runCommands();
        open.runBefore(Setlist.factory("runBefore", factory, requirements));
        return this;
    }

    /**
     * make a command with {@code factory} and run it over the window from {@code from} to
     * {@code to}, as {@link #run(double, double, Object)}.
     *
     * <p>A lambda or method reference whose call returns a value, such as
     * {@code () -> motor.setControl(request)}, also reaches this overload. Its call is the
     * action: it runs once as the hook starts, and a value that is not a command is dropped.
     *
     * @param from fraction of distance along the run's path where the window starts, 0 to 1
     * @param to fraction of distance along the run's path where the window ends, 0 to 1
     * @param factory makes the command each time the hook starts
     * @return this Setlist, for chaining
     */
    public Setlist run(double from, double to, Supplier<?> factory) {
        RunCommands open = runCommands();
        open.run(from, to, Setlist.factory("run", factory));
        return this;
    }

    /**
     * make a command with {@code factory} and run it over the window from {@code from} to
     * {@code to}, as {@link #run(double, double, Object)}.
     *
     * <p>{@code requirements} are the subsystems the command made requires; the auto holds them
     * from its freeze. A command made that requires another is refused as it is made, which ends
     * the auto.
     *
     * @param from fraction of distance along the run's path where the window starts, 0 to 1
     * @param to fraction of distance along the run's path where the window ends, 0 to 1
     * @param factory makes the command each time the hook starts
     * @param requirements the subsystems the command made requires
     * @return this Setlist, for chaining
     */
    public Setlist run(double from, double to, Supplier<?> factory,
            Object... requirements) {
        RunCommands open = runCommands();
        open.run(from, to, Setlist.factory("run", factory, requirements));
        return this;
    }

    /**
     * make a command with {@code factory} and run it once the run (or waypoint n's drive) arrives,
     * and wait for it.
     *
     * <p>A lambda or method reference whose call returns a value, such as
     * {@code () -> motor.setControl(request)}, also reaches this overload. Its call is the
     * action: it runs once as the hook starts, and a value that is not a command is dropped.
     *
     * @param factory makes the command each time the hook starts
     * @return this Setlist, for chaining
     */
    public Setlist runAfter(Supplier<?> factory) {
        RunCommands open = runCommands();
        open.runAfter(Setlist.factory("runAfter", factory));
        return this;
    }

    /**
     * make a command with {@code factory} and run it once the run (or waypoint n's drive) arrives,
     * and wait for it.
     *
     * <p>{@code requirements} are the subsystems the command made requires; the auto holds them
     * from its freeze. A command made that requires another is refused as it is made, which ends
     * the auto.
     *
     * @param factory makes the command each time the hook starts
     * @param requirements the subsystems the command made requires
     * @return this Setlist, for chaining
     */
    public Setlist runAfter(Supplier<?> factory,
            Object... requirements) {
        RunCommands open = runCommands();
        open.runAfter(Setlist.factory("runAfter", factory, requirements));
        return this;
    }

    /**
     * make a command with {@code factory} and run it at {@code fraction} of the path distance,
     * as {@link #run(double, Object)}.
     *
     * <p>A lambda or method reference whose call returns a value, such as
     * {@code () -> motor.setControl(request)}, also reaches this overload. Its call is the
     * action: it runs once as the hook starts, and a value that is not a command is dropped.
     *
     * @param fraction fraction of distance along the run's path, 0 to 1
     * @param factory makes the command each time the hook starts
     * @return this Setlist, for chaining
     */
    public Setlist run(double fraction, Supplier<?> factory) {
        RunCommands open = runCommands();
        open.run(fraction, Setlist.factory("run", factory));
        return this;
    }

    /**
     * make a command with {@code factory} and run it at {@code fraction} of the path distance,
     * as {@link #run(double, Object)}.
     *
     * <p>{@code requirements} are the subsystems the command made requires; the auto holds them
     * from its freeze. A command made that requires another is refused as it is made, which ends
     * the auto.
     *
     * @param fraction fraction of distance along the run's path, 0 to 1
     * @param factory makes the command each time the hook starts
     * @param requirements the subsystems the command made requires
     * @return this Setlist, for chaining
     */
    public Setlist run(double fraction, Supplier<?> factory,
            Object... requirements) {
        RunCommands open = runCommands();
        open.run(fraction, Setlist.factory("run", factory, requirements));
        return this;
    }

    /**
     * make a command with {@code factory} and run it when {@code when} holds.
     *
     * <p>A lambda or method reference whose call returns a value, such as
     * {@code () -> motor.setControl(request)}, also reaches this overload. Its call is the
     * action: it runs once as the hook starts, and a value that is not a command is dropped.
     *
     * @param when the condition that fires the hook
     * @param factory makes the command each time the hook starts
     * @return this Setlist, for chaining
     */
    public Setlist run(Condition when, Supplier<?> factory) {
        RunCommands open = runCommands();
        Objects.requireNonNull(when, RunCommands.CONDITION_MISSING);
        open.run(when, Setlist.factory("run", factory));
        return this;
    }

    /**
     * make a command with {@code factory} and run it when {@code when} holds.
     *
     * <p>{@code requirements} are the subsystems the command made requires; the auto holds
     * them from its freeze. A command made that requires another is refused as it is made,
     * which ends the auto.
     *
     * @param when the condition that fires the hook
     * @param factory makes the command each time the hook starts
     * @param requirements the subsystems the command made requires
     * @return this Setlist, for chaining
     */
    public Setlist run(Condition when, Supplier<?> factory,
            Object... requirements) {
        RunCommands open = runCommands();
        Objects.requireNonNull(when, RunCommands.CONDITION_MISSING);
        open.run(when, Setlist.factory("run", factory, requirements));
        return this;
    }

    /**
     * make a command with {@code factory} and run it if the run (or waypoint n's drive) fails.
     *
     * <p>A lambda or method reference whose call returns a value, such as
     * {@code () -> motor.setControl(request)}, also reaches this overload. Its call is the
     * action: it runs once as the hook starts, and a value that is not a command is dropped.
     *
     * @param factory makes the command each time the hook starts
     * @return this Setlist, for chaining
     */
    public Setlist runOnFailure(Supplier<?> factory) {
        RunCommands open = runCommands();
        open.runOnFailure(Setlist.factory("runOnFailure", factory));
        return this;
    }

    /**
     * make a command with {@code factory} and run it if the run (or waypoint n's drive) fails.
     *
     * <p>{@code requirements} are the subsystems the command made requires; the auto holds
     * them from its freeze. A command made that requires another is refused as it is made,
     * which ends the auto.
     *
     * @param factory makes the command each time the hook starts
     * @param requirements the subsystems the command made requires
     * @return this Setlist, for chaining
     */
    public Setlist runOnFailure(Supplier<?> factory,
            Object... requirements) {
        RunCommands open = runCommands();
        open.runOnFailure(Setlist.factory("runOnFailure", factory, requirements));
        return this;
    }

    /**
     * make a command with {@code factory} as the auto reaches this step, and run it.
     *
     * <p>A lambda or method reference whose call returns a value, such as
     * {@code () -> motor.setControl(request)}, also reaches this overload. Its call is the
     * action: it runs once as the hook starts, and a value that is not a command is dropped.
     *
     * @param factory makes the command each time the auto reaches this step
     * @return this Setlist, for chaining
     */
    public Setlist then(Supplier<?> factory) {
        return then(factory("then", factory));
    }

    /**
     * make a command with {@code factory} as the auto reaches this step, and run it.
     *
     * <p>{@code requirements} are the subsystems the command made requires; the auto holds
     * them from its freeze. A command made that requires another is refused as it is made,
     * which ends the auto.
     *
     * @param factory makes the command each time the auto reaches this step
     * @param requirements the subsystems the command made requires
     * @return this Setlist, for chaining
     */
    public Setlist then(Supplier<?> factory,
            Object... requirements) {
        return then(factory("then", factory, requirements));
    }

    static Lifecycle factory(String hook, Supplier<?> factory,
            Object... requirements) {
        return NativeHooks.factory(hook,
            Objects.requireNonNull(factory, RunCommands.COMMAND_MISSING), requirements);
    }

    static Lifecycle once(Runnable action) {
        return NativeHooks.once(Objects.requireNonNull(action, RunCommands.COMMAND_MISSING));
    }

    static Lifecycle until(BooleanSupplier check) {
        return NativeHooks.until(Objects.requireNonNull(check, RunCommands.COMMAND_MISSING));
    }

    /**
     * run {@code command} as the next step; the auto waits for it. A command that requires the
     * drivetrain drives it for as long as it runs, and the next path starts from the robot's
     * live pose, driving to its start first when the robot is not there.
     *
     * @param commandValue the WPILib command to run
     * @return this Setlist, for chaining
     */
    public Setlist then(Object commandValue) {
        Lifecycle command = Lifecycle.from(commandValue);
        Objects.requireNonNull(command, RunCommands.RUN_MISSING);
        return append(new NativeCommandNode(command));
    }

    /**
     * run {@code setlist} in place as the next step, sharing this auto's clock and joins.
     *
     * @param setlist the Setlist to run in place
     * @return this Setlist, for chaining
     */
    public Setlist then(Setlist setlist) {
        Objects.requireNonNull(setlist, RunCommands.RUN_MISSING);
        return append(new SetlistNode(setlist));
    }

    /**
     * wait for {@code duration} as the next step, e.g. {@code .wait(Seconds.of(0.5))}.
     *
     * @param duration how long to wait
     * @return this Setlist, for chaining
     */
    public Setlist wait(Time duration) {
        Objects.requireNonNull(duration, RunCommands.WAIT_MISSING);
        return wait(duration.in(Units.Seconds));
    }

    /**
     * wait for {@code seconds} as the next step; a plain number is seconds, as in WPILib.
     * {@code .wait(0.5)} reaches this overload.
     *
     * <p>A {@code long} ({@code .wait(1L)} or a {@code long} variable) reaches
     * {@link Object#wait(long)} instead, which returns nothing and throws outside a
     * {@code synchronized} block; pass an {@code int}, a {@code double} or a {@code Time}.
     *
     * @param seconds how long to wait, in seconds; finite and not negative
     * @return this Setlist, for chaining
     * @throws IllegalArgumentException if {@code seconds} is negative or not finite
     */
    public Setlist wait(double seconds) {
        if (!Double.isFinite(seconds) || seconds < 0.0) {
            throw new IllegalArgumentException("wait duration must be finite and non-negative");
        }
        return append(new WaitNode(seconds));
    }

    /**
     * wait for {@code seconds} as the next step; {@code .wait(1)} reaches this overload rather
     * than {@link Object#wait(long)}. See {@link #wait(double)}.
     *
     * @param seconds how long to wait, in seconds
     * @return this Setlist, for chaining
     */
    public Setlist wait(int seconds) {
        return wait((double) seconds);
    }

    /**
     * run the steps one after another. A step is a {@link Composer} path, a
     * WPILib command, an action that runs once, a Setlist, or {@link Step#drive(Composer)}.
     * A step is an {@code Object}, so an action written in place takes a cast:
     * {@code (Runnable) intake::stop}, or a {@code Runnable} variable.
     *
     * @param first the first step: a Composer path, a WPILib command, a {@code Runnable}, a Setlist
     *     or a {@link Step#drive(Composer)}
     * @param second the second step
     * @param more any further steps, in order
     * @return this Setlist, for chaining
     */
    public Setlist sequence(Object first, Object second, Object... more) {
        append(new SequenceNode(members(first, second, more)));
        return taken(first, second, more);
    }

    /**
     * run the steps at the same time; the group ends when every step has ended.
     *
     * @param first a step: a Composer path, a WPILib command, a {@code Runnable}, a Setlist or a
     *     {@link Step#drive(Composer)}
     * @param second another step
     * @param more any further steps
     * @return this Setlist, for chaining
     */
    public Setlist parallel(Object first, Object second, Object... more) {
        append(new GroupNode(GroupKind.PARALLEL, members(first, second, more)));
        return taken(first, second, more);
    }

    /**
     * run the steps at the same time; the group ends when the first step ends.
     *
     * @param first a step: a Composer path, a WPILib command, a {@code Runnable}, a Setlist or a
     *     {@link Step#drive(Composer)}
     * @param second another step
     * @param more any further steps
     * @return this Setlist, for chaining
     */
    public Setlist race(Object first, Object second, Object... more) {
        append(new GroupNode(GroupKind.RACE, members(first, second, more)));
        return taken(first, second, more);
    }

    /**
     * run the steps at the same time; the group ends when {@code leader} ends, interrupting
     * the others.
     *
     * @param leader the step whose end ends the group: a Composer path, a WPILib command, a {@code
     *     Runnable}, a Setlist or a {@link Step#drive(Composer)}
     * @param companion a step that runs beside the leader until it ends
     * @param more any further companions
     * @return this Setlist, for chaining
     */
    public Setlist deadline(Object leader, Object companion, Object... more) {
        List<Node> companions = new ArrayList<>();
        companions.add(member(companion));
        for (Object step : Objects.requireNonNull(more, "steps")) companions.add(member(step));
        append(new DeadlineNode(member(leader), companions));
        return taken(leader, companion, more);
    }

    /**
     * the steps a verb has just taken: each {@link DriveStep} among them is fixed now that
     * the verb has succeeded, and one a refused call was given stays editable.
     */
    private Setlist taken(Object first, Object second, Object... more) {
        taken(first);
        taken(second);
        for (Object step : more) taken(step);
        return this;
    }

    private Setlist taken(Object step) {
        if (step instanceof DriveStep drive) drive.lock();
        return this;
    }

    /**
     * run {@code step} if {@code check} is true when the auto reaches it; follow with
     * {@link #otherwise(Object)} for what runs when it is false. The check is made once.
     *
     * @param check read once, when the auto reaches this step
     * @param step runs when {@code check} returns true: a Composer path, a WPILib command, a {@code
     *     Runnable}, a Setlist or a {@link Step#drive(Composer)}
     * @return this Setlist, for chaining
     */
    public Setlist when(BooleanSupplier check, Object step) {
        Objects.requireNonNull(check, MISSING_CHECK);
        return appendWhen(new Check(check, 0.0), step);
    }

    /**
     * run {@code step} if {@code check} holds when the auto reaches it:
     * {@code Condition.matchTime(t)} (the auto clock has reached t) or
     * {@code Condition.when(supplier)}. Other conditions, combinations among them, are tested
     * by a route and are refused; a check written as one lambda combines what it needs.
     *
     * @param check a {@code Condition.matchTime} or {@code Condition.when}, tested once when the
     *     auto reaches this step
     * @param step runs when {@code check} holds: a Composer path, a WPILib command, a {@code
     *     Runnable}, a Setlist or a {@link Step#drive(Composer)}
     * @return this Setlist, for chaining
     * @throws IllegalArgumentException if {@code check} is any other kind of condition
     */
    public Setlist when(Condition check, Object step) {
        Objects.requireNonNull(check, MISSING_CHECK);
        String kind = ComposerAccess.conditionKind(check);
        if (kind.equals("MATCH_TIME")) {
            return appendWhen(new Check(null, ComposerAccess.matchTimeSeconds(check)), step);
        }
        if (kind.equals("PREDICATE")) {
            return appendWhen(new Check(ComposerAccess.predicate(check), 0.0), step);
        }
        throw new IllegalArgumentException("[Tempo] .when(...) checks its condition once, off"
            + " any path, so it takes a match time or a when condition; got "
            + RunCommands.conditionWords(ComposerAccess.refusedKind(check)) + " condition");
    }

    /**
     * run {@code step} when the {@code when(...)} just written found its check false.
     *
     * @param step runs when the check was false: a Composer path, a WPILib command, a {@code
     *     Runnable}, a Setlist or a {@link Step#drive(Composer)}
     * @return this Setlist, for chaining
     * @throws IllegalStateException if the step written just before is not a {@code when(...)}
     */
    public Setlist otherwise(Object step) {
        ensureAuthorable();
        if (!openWhen) {
            throw new IllegalStateException("[Tempo] .otherwise(...) follows .when(...) directly");
        }
        Node otherwise = member(step);
        int last = authoredChildren.size() - 1;
        WhenNode when = (WhenNode) authoredChildren.get(last);
        authoredChildren.set(last, new WhenNode(when.check(), when.yes(), otherwise));
        openWhen = false;
        return taken(step);
    }

    /**
     * schedule this auto's root, which compiles a fresh tree as it starts. One already
     * scheduled is cancelled and scheduled again. {@link #isFinished()} reports this run and
     * {@link #cancel()} cancels it.
     */
    @Override public void schedule() {
        FreshRootCommand root = scheduledRoot();
        if (root.running) {
            if (root.option != null) root.option.letGo();
            else port().cancel(root);
        }
        scheduled = root;
        runs(root);
        scheduler.accept(root);
    }

    private FreshRootCommand scheduledRoot() {
        Definition frozen = freeze();
        FreshRootCommand made = scheduledRoot;
        if (made != null) return made;
        synchronized (rootLock) {
            if (scheduledRoot == null) {
                scheduledRoot = new FreshRootCommand(frozen).warmFrom(this::warmedDirectRoot);
                scheduledRoot.runsForItsAuto = true;
            }
            return scheduledRoot;
        }
    }

    /**
     * the root {@code Tempo.update()} runs, where it is made: what pre-planning warms for a
     * drivetrain bound without its subsystem, and what the scheduled root takes over as
     * {@link #schedule()} starts it.
     */
    private FreshRootCommand warmedDirectRoot() {
        return directRoot;
    }

    private FreshRootCommand directRoot() {
        Definition frozen = freeze();
        FreshRootCommand made = directRoot;
        if (made != null) return made;
        synchronized (rootLock) {
            if (directRoot == null) directRoot = new FreshRootCommand(frozen, true);
            return directRoot;
        }
    }

    /**
     * whether the root the loop ticking now pre-plans ({@link #prePlan}) is made, so warming it
     * freezes and compiles nothing; true where that loop does not run this Setlist.
     */
    boolean readyToPrePlan(boolean fromUpdate) {
        boolean direct = requireBindings().driveRequirement() instanceof UnscheduledDrive;
        if (direct != fromUpdate) return true;
        return (direct ? directRoot : scheduledRoot) != null;
    }

    /**
     * on a helper thread, the part of a first pre-plan no loop needs to make: the freeze, and
     * the root {@code Tempo.update()} runs, whose groups are Tempo's own. The root the scheduler
     * runs composes WPILib groups, which register with WPILib's command scheduler, so only the
     * loop makes it; here a throwaway root of Tempo's own groups compiles the same routes, and
     * the loop's compile finds their classes loaded and their call sites linked.
     */
    void prePlanOffLoop(boolean fromUpdate) {
        boolean direct = requireBindings().driveRequirement() instanceof UnscheduledDrive;
        if (direct != fromUpdate) return;
        Definition frozen = freeze();
        if (!direct) {
            if (scheduledRoot == null) new FreshRootCommand(frozen, true);
            return;
        }
        synchronized (rootLock) {
            if (directRoot == null) directRoot = new FreshRootCommand(frozen, true);
        }
    }

    /** make the root the loop ticking now pre-plans, on that loop. */
    void compileForPrePlan(boolean fromUpdate) {
        boolean direct = requireBindings().driveRequirement() instanceof UnscheduledDrive;
        if (direct == fromUpdate) startRoot();
    }

    /** the root {@link #start()} runs ({@code direct}) or {@link #schedule()} schedules. */
    Lifecycle rootForTesting(boolean direct) {
        return direct ? directRoot() : scheduledRoot();
    }

    /**
     * warm the root {@link #start()} runs and pin it in {@link WarmSelection}, so it stays warm
     * without robot code warming it on every loop. Only the loop that runs that root warms it:
     * {@code Tempo.update()} ({@code fromUpdate}) the root it runs, the scheduler's loop the
     * root the scheduler runs, which {@link #schedule()} schedules as well. Only that loop freezes
     * the Setlist. For a drivetrain bound without its subsystem {@link #schedule()} schedules a
     * root of its own, which starts on what the root {@link #start()} runs warmed. Returns
     * whether this loop warmed it.
     */
    boolean prePlan(boolean fromUpdate) {
        boolean direct = requireBindings().driveRequirement() instanceof UnscheduledDrive;
        if (direct != fromUpdate) {
            // the scheduler's loop of a drivetrain bound without its subsystem: schedule() runs
            // the scheduled root, which takes over what the other root warmed. On a robot that
            // never calls Tempo.update() an auto can only be scheduled, so that root is made
            // here, once the other is, and the schedule compiles nothing. Beside
            // Tempo.update() it is left to a schedule: making it composes the auto's commands
            // into WPILib groups, which a robot that starts its autos never asked for.
            if (direct && directRoot != null && scheduledRoot == null
                    && com.tempo.internal.AutoRegistry.schedulerStandsIn()) {
                exportAhead(scheduledRoot());
            }
            return false;
        }
        FreshRootCommand root = startRoot();
        root.warmup();
        WarmSelection.pin(root);
        if (!direct) exportAhead(root);
        return true;
    }

    /**
     * make the command the scheduler runs for {@code root} now, while disabled, rather than as
     * the auto is scheduled: the framework keeps the one it made.
     */
    private static void exportAhead(FreshRootCommand root) {
        com.tempo.internal.commands.Framework framework =
            Frameworks.get();
        if (framework.available() && root.exported() == null) framework.export(root);
    }

    /**
     * build the runtimes of the run {@link #start()} will begin on the background helper, with
     * no plans, and again after each run: a registered auto, so a start nobody warmed adopts
     * them.
     */
    void prebuild() {
        startRoot().prebuild();
    }

    /**
     * start this auto without the command scheduler. Any auto Tempo is running ends first.
     * {@code Tempo.update()}, called from {@code robotPeriodic()}, runs it one loop at a time
     * until it finishes; {@code Tempo.stop()} on disable ends it.
     */
    @Override public void start() {
        FreshRootCommand root = startRoot();
        runs(root);
        if (root.direct) {
            DirectRuns.start(root);
        } else {
            scheduler.accept(root);
        }
    }

    /**
     * whether the latest run, begun by {@link #start()} or {@link #schedule()}, has ended:
     * finished, cancelled or stopped. For a run on the command scheduler, whether its command
     * has stopped running.
     */
    @Override public boolean isFinished() {
        FreshRootCommand root = lastRun;
        if (root == null) return false;
        if (root.direct) return DirectRuns.isFinished(root);
        if (root.running) return false;
        if (root.starts > lastRunAfter) return true;
        return !port().isScheduled(root) && System.nanoTime() - lastRunAtNs > REFUSED_AFTER_NS;
    }

    /**
     * make {@code root} the run {@link #isFinished()} and {@link #cancel()} report on. A root
     * already running is that run, since scheduling it again starts no other.
     */
    private void runs(FreshRootCommand root) {
        lastRun = root;
        lastRunAfter = root.running ? root.starts - 1 : root.starts;
        lastRunAtNs = System.nanoTime();
    }

    /**
     * end the latest run, begun by {@link #start()} or {@link #schedule()}, and cancel the
     * command {@link #schedule()} scheduled.
     */
    @Override public void cancel() {
        FreshRootCommand started = lastRun;
        if (started != null) {
            if (started.direct) DirectRuns.cancel(started);
            else if (port().isScheduled(started)) port().cancel(started);
            // a cancelled run has ended, one the scheduler never started included
            lastRunAfter = -1;
        }
        Lifecycle root = scheduled;
        scheduled = null;
        if (root != null) port().cancel(root);
    }

    /**
     * build the routes and plans of the run {@link #start()} will begin, while the robot is
     * disabled; the next start adopts them. Call it from {@code disabledPeriodic()} for the
     * selected auto. Does nothing while that run is live.
     */
    @Override public void warmup() {
        startRoot().warmup();
    }

    /**
     * the root {@link #start()} runs for the drivetrain as bound now: one the scheduler runs
     * when the drivetrain was given with its subsystem, so the scheduler interrupts the
     * drivetrain's and the hooks' default commands, else one {@code Tempo.update()} runs.
     */
    private FreshRootCommand startRoot() {
        freeze();
        return requireBindings().driveRequirement() instanceof UnscheduledDrive ? directRoot() : scheduledRoot();
    }

    /**
     * an ordinary WPILib command, named after this Setlist, that compiles a fresh tree on
     * every initialize. The first call checks and freezes the Setlist.
     */
    public Lifecycle lifecycle() {
        return new FreshRootCommand(freeze()).warmFrom(this::warmedRoot);
    }

    /**
     * the root this Setlist's pre-planning warms for the scheduler ({@link #prePlan}), or null
     * while there is none: what a root robot code made with {@link #lifecycle()} takes over as
     * it starts.
     */
    private FreshRootCommand warmedRoot() {
        FreshRootCommand scheduled = scheduledRoot;
        if (scheduled != null && scheduled.warms()) return scheduled;
        FreshRootCommand direct = directRoot;
        return direct != null && direct.warms() ? direct : scheduled;
    }

    private Setlist appendWhen(Check check, Object step) {
        Node yes = member(step);
        append(new WhenNode(check, yes, null));
        openWhen = true;
        return taken(step);
    }

    private RunCommands runCommands() {
        ensureAuthorable();
        if (openRun == null) {
            throw new IllegalStateException(
                "[Tempo] a run's commands follow .drive(path); write .drive(path) first");
        }
        return openRun;
    }

    private static Lifecycle scheduleComposerInternal(ComposerAccess.Occurrence occurrence) {
        requireHooksOffTheDrivetrain(occurrence, List.of());
        Lifecycle command =
            newRouteCommand(occurrence, RouteCommand.ResetPolicy.AUTHORED, () -> null);
        scheduler.accept(command);
        return command;
    }

    private static Object driveOwnerIdentityInternal() { return requireBindings().driveRequirement(); }

    /**
     * link each member of a sequence that ends on a route step to the route step the member after
     * it starts on ({@link RouteStep#linkNext}), looking into nested Setlists and sequences
     * ({@link CompileContext#firstRoute}, {@link CompileContext#lastRoute}).
     */
    private static void linkRouteSteps(List<Lifecycle> steps, CompileContext context) {
        for (int i = 0; i + 1 < steps.size(); i++) {
            RouteStep step = context.lastRoute(steps.get(i));
            RouteStep following = context.firstRoute(steps.get(i + 1));
            if (step != null && following != null && step != following) {
                step.linkNext(following, context.startScopes(steps.get(i + 1)));
            }
        }
    }

    /**
     * have every runtime {@code command} builds end moving into the drive {@code next} runs,
     * joined at the through {@code fraction} of the arrival in force at its last waypoint, the
     * join tested with {@code previous}, the section of the route {@code command} drives: the
     * core reads the request as each runtime is built ({@code tempo_auto_flow_into_v2}). A
     * fraction that is not positive ends it at rest, as without a request.
     */
    private static void flowInto(RouteCommand command, double fraction,
            ComposerAccess.RouteSection previous, ComposerAccess.Occurrence next) {
        if (!(fraction > 0.0)) {
            return;
        }
        command.flowInto(() -> ComposerAccess.flowRequest(fraction, previous, next));
    }

    private static RouteCommand newRouteCommand(
            ComposerAccess.Occurrence occurrence, RouteCommand.ResetPolicy resetPolicy,
            Supplier<Alliance> fallbackAlliance) {
        return newRouteCommand(occurrence, resetPolicy, fallbackAlliance, port());
    }

    /** a route command asking {@code scheduler} about itself and anything it schedules. */
    private static RouteCommand newRouteCommand(
            ComposerAccess.Occurrence occurrence, RouteCommand.ResetPolicy resetPolicy,
            Supplier<Alliance> fallbackAlliance, SchedulerPort scheduler) {
        Bindings current = requireBindings();
        Objects.requireNonNull(occurrence, "occurrence");
        List<Lifecycle> hooks = new ArrayList<>();
        for (ComposerAccess.Hook hook : occurrence.hooks()) hooks.add(hook.command());
        Private own = PRIVATE.get();
        Supplier<com.tempo.TempoAuto> factory = own == null
            ? () -> occurrence.runtimeFactory().apply(fallbackAlliance.get())
            : () -> {
                com.tempo.TempoAuto throwaway =
                    occurrence.runtimeFactory().apply(fallbackAlliance.get());
                ComposerAccess.warmupRoute(throwaway);
                return throwaway;
            };
        RouteCommand command = new RouteCommand(current.driveRequirement(), current.poseGetter(),
            current.poseSetter(), current.velocityRunner(), factory,
            resetPolicy, clock(), scheduler).requireHooks(hooks).allianceFallback(fallbackAlliance)
            .startsAtLivePose(occurrence.routeSection().startsAtLivePose())
            .readsTargetsAtStart(occurrence.routeSection().readsTargetsAtStart())
            .routeKey(occurrence.routeKey())
            .holdLimits(occurrence.entryConstraints(), occurrence.entryTrackWidth())
            .measuredSpeeds(current.robotRelativeSpeeds());
        if (own != null) {
            command.quiet().allianceFrom(own.alliance()).gainsFrom(own.gains());
        }
        return command;
    }

    private Setlist append(Node node) {
        ensureAuthorable();
        authoredChildren.add(Objects.requireNonNull(node, "node"));
        openRun = null;
        openWhen = false;
        return this;
    }

    private Definition freeze() {
        requireBindings();
        // frozen by robot code already: answered without the freeze lock, which a freeze on
        // another thread holds for as long as it prepares (FreezeAhead.settled)
        Definition frozen = definition();
        if (frozen != null && com.tempo.internal.FreezeAhead.settled(authorState)) {
            return frozen;
        }
        Definition prepared;
        synchronized (FreezeTransaction.MONITOR) {
            Definition existing = definition();
            if (existing != null) {
                com.tempo.internal.FreezeAhead.reached(authorState);
                return existing;
            }
            FreezeTransaction transaction = new FreezeTransaction();
            prepared = prepare(transaction);
            transaction.seal();
            transaction.committing();
            transaction.commit();
        }
        if (declared) com.tempo.internal.AutoRegistry.frozen(this);
        return prepared;
    }

    /**
     * this Setlist's content as text, freezing it: its steps in order with their groups and
     * branches, each path's content with the run's own commands, and what each command, action
     * and check is. Two Setlists with the same text run the same.
     */
    String fingerprint() {
        StringBuilder text = new StringBuilder();
        Definition frozen = freeze();
        describe(frozen.root, text);
        describeFinally(frozen.finallyActions, text);
        return text.toString();
    }

    private static void describeFinally(List<Runnable> actions, StringBuilder text) {
        if (actions.isEmpty()) return;
        text.append(" finally(");
        for (Runnable action : actions) {
            text.append(com.tempo.internal.AutoRegistry.identity(action)).append(';');
        }
        text.append(')');
    }

    private static void describe(Node node, StringBuilder text) {
        if (node instanceof ComposerNode drive) {
            text.append("drive{").append(ComposerAccess.fingerprint(drive.composer()));
            describe("whole", drive.run().whole, text);
            drive.run().legs.forEach((leg, scope) -> describe("leg" + leg, scope, text));
            text.append('}');
        } else if (node instanceof NativeCommandNode leaf) {
            text.append("run{").append(ComposerAccess.commandFingerprint(leaf.command()))
                .append('}');
        } else if (node instanceof SetlistNode nested) {
            text.append("setlist{");
            describe(nested.nested().root, text);
            describeFinally(nested.nested().finallyActions, text);
            text.append('}');
        } else if (node instanceof WaitNode wait) {
            text.append("wait{").append(wait.seconds()).append('}');
        } else if (node instanceof SequenceNode sequence) {
            describeAll("sequence", sequence.children(), text);
        } else if (node instanceof GroupNode group) {
            describeAll(group.kind().toString(), group.children(), text);
        } else if (node instanceof DeadlineNode deadline) {
            text.append("deadline[");
            describe(deadline.deadline(), text);
            describeAll("", deadline.companions(), text);
            text.append(']');
        } else if (node instanceof WhenNode when) {
            Check check = when.check();
            text.append("when{").append(check.supplier() == null ? "matchTime:" + check.matchTimeS()
                : com.tempo.internal.AutoRegistry.identity(check.supplier())).append(' ');
            describe(when.yes(), text);
            text.append(' ');
            if (when.no() != null) describe(when.no(), text);
            text.append('}');
        } else {
            text.append(node.getClass().getName());
        }
    }

    private static void describeAll(String kind, List<Node> children, StringBuilder text) {
        text.append(kind).append('[');
        for (Node child : children) {
            describe(child, text);
            text.append(',');
        }
        text.append(']');
    }

    private static void describe(String scopeName, RunCommands.Scope scope, StringBuilder text) {
        if (scope.isEmpty()) return;
        text.append(' ').append(scopeName).append('(');
        for (Lifecycle command : scope.runBefore) {
            text.append("before ").append(ComposerAccess.commandFingerprint(command)).append(';');
        }
        for (ComposerAccess.RunTrigger trigger : scope.triggers) {
            text.append("at ").append(ComposerAccess.conditionFingerprint(trigger.condition()))
                .append(trigger.endFraction()).append(' ')
                .append(ComposerAccess.commandFingerprint(trigger.command())).append(';');
        }
        for (Lifecycle command : scope.runAfter) {
            text.append("after ").append(ComposerAccess.commandFingerprint(command)).append(';');
        }
        for (ComposerAccess.RunTrigger trigger : scope.whiles) {
            text.append("while ").append(ComposerAccess.conditionFingerprint(trigger.condition()))
                .append(' ').append(ComposerAccess.commandFingerprint(trigger.command()))
                .append(';');
        }
        if (scope.endWhen != null) {
            text.append("endWhen ").append(com.tempo.internal.AutoRegistry.identity(scope.endWhen));
        }
        if (scope.giveUpAfterS != null) text.append("giveUpAfter ").append(scope.giveUpAfterS);
        if (scope.runOnFailure != null) {
            text.append("onFailure ").append(ComposerAccess.commandFingerprint(scope.runOnFailure));
        }
        text.append(')');
    }

    private Definition prepare(FreezeTransaction transaction) {
        com.tempo.internal.FreezeAhead.reached(authorState);
        Definition existing = definition();
        if (existing != null) return existing;
        Object prior = transaction.enterSetlist(authorState);
        if (prior != null) return (Definition) prior;
        if (authoredChildren.isEmpty()) {
            throw new IllegalStateException("Setlist requires at least one step");
        }
        Node root = com.tempo.internal.FreezeAhead.freezing(authorState,
            () -> new SequenceNode(List.copyOf(authoredChildren)).prepare(transaction));
        requireOneFrame(root);
        Set<Node> firstCandidates = identitySet();
        collectFirstRoutes(root, firstCandidates);
        Definition prepared = new Definition(name, root, root.metadata(),
            Collections.unmodifiableSet(firstCandidates), List.copyOf(finallyActions));
        transaction.prepareSetlist(authorState, prepared);
        return prepared;
    }

    private Definition definition() { return (Definition) authorState.definition; }

    private void ensureAuthorable() {
        AutoPoses.changed();
        // a freeze a step ahead of a pick made is undone: robot code never asked for it
        if (authorState.lifecycle != FreezeTransaction.AUTHORING
                && !com.tempo.internal.FreezeAhead.undo(authorState)) {
            throw new IllegalStateException("Setlist definition is frozen and cannot be modified");
        }
    }

    /** a group or branch member, refused at the call when it is not a step. */
    private static Node member(Object step) {
        if (step instanceof Composer path) return new ComposerNode(path, new RunCommands());
        if (step instanceof DriveStep drive) {
            return new ComposerNode(drive.path(), drive.commands());
        }
        if (step instanceof Setlist setlist) return new SetlistNode(setlist);
        if (Frameworks.accepts(step)) return new NativeCommandNode(Lifecycle.from(step));
        if (step instanceof Runnable action) return new NativeCommandNode(NativeHooks.once(action));
        if (step instanceof BooleanSupplier) return new RefusedCheckNode();
        throw new IllegalArgumentException("[Tempo] a Setlist step is a Composer path, a command,"
            + " an action, a Setlist or Step.drive(path); got "
            + (step == null ? "null" : step.getClass().getName()));
    }

    private static List<Node> members(Object first, Object second, Object[] more) {
        List<Node> result = new ArrayList<>();
        result.add(member(first));
        result.add(member(second));
        for (Object step : Objects.requireNonNull(more, "steps")) result.add(member(step));
        return result;
    }

    private interface Node {
        Node prepare(FreezeTransaction transaction);
        Metadata metadata();
        Lifecycle compile(CompileContext context);
    }

    /**
     * a path run. {@code run} holds the run's own commands; once prepared,
     * {@code occurrence} carries the route with the run's leg commands merged in, and
     * {@code whole} the commands that span the whole run.
     */
    private record ComposerNode(Composer composer, RunCommands run,
            ComposerAccess.Occurrence occurrence, RunCommands.Scope whole) implements Node {
        ComposerNode(Composer composer, RunCommands run) {
            this(Objects.requireNonNull(composer, "composer"), run, null, null);
        }
        @Override public Node prepare(FreezeTransaction transaction) {
            if (occurrence != null) return this;
            run.prepareAtFreeze();
            ComposerAccess.RouteSection route =
                ComposerAccess.prepare(composer, transaction).occurrence().routeSection();
            for (int leg : run.legs.keySet()) {
                if (leg > route.legCount()) {
                    throw new IllegalArgumentException("[Tempo] .at(" + leg + ") is not a waypoint"
                        + " of " + routeName(route) + ", which has " + route.legCount()
                        + (route.legCount() == 1 ? " waypoint" : " waypoints"));
                }
            }
            ComposerAccess.Occurrence prepared = ComposerAccess.prepare(
                composer, transaction, run.legHooks(), run.effects()).occurrence();
            RunCommands.Scope whole = run.whole.copy();
            requireHooksOffTheDrivetrain(prepared, wholeHooks(whole));
            noteSharedRecovery(route, "the whole drive", whole);
            run.legs.forEach((leg, commands) ->
                noteSharedRecovery(route, "the way to waypoint " + leg, commands));
            return new ComposerNode(composer, run, prepared, whole);
        }
        @Override public Metadata metadata() {
            ComposerAccess.RouteSection route = occurrence.routeSection();
            Set<Object> requirements = identitySet(route.driveOwnerIdentity());
            Set<Object> identities = identitySet(route.definitionIdentity());
            Map<Object, String> owners = new IdentityHashMap<>();
            owners.put(route.driveOwnerIdentity(), routeName(route));
            List<NamedHook> hooks = new ArrayList<>();
            for (ComposerAccess.Hook hook : occurrence.hooks()) {
                hooks.add(new NamedHook(hook.command(), hookName(hook, route)));
            }
            for (ComposerAccess.Hook hook : wholeHooks(whole)) {
                hooks.add(new NamedHook(hook.command(), hookName(hook, route)));
            }
            for (NamedHook hook : hooks) {
                identities.add(hook.command());
                for (Object requirement : hook.command().getRequirements()) {
                    requirements.add(requirement);
                    owners.putIfAbsent(requirement, hook.name());
                }
            }
            return new Metadata(Collections.unmodifiableSet(requirements),
                Collections.unmodifiableSet(identities), Collections.unmodifiableMap(owners),
                true, false, Lifecycle.Interruption.CANCEL_SELF);
        }
        @Override public Lifecycle compile(CompileContext context) {
            // a route that may be the first of its run to start is built to reset odometry
            // by its own setting, so warmup can plan it ahead; as its drive starts, the step
            // learns whether it is first.
            RouteCommand.ResetPolicy policy = context.firstCandidates.contains(this)
                ? RouteCommand.ResetPolicy.AUTHORED : RouteCommand.ResetPolicy.FORCE_NO_RESET;
            ComposerAccess.RouteSection route = occurrence.routeSection();
            context.addPath(route.originAlliance());
            // a run Tempo.update() drives never asks the scheduler about its routes.
            RouteCommand command = newRouteCommand(occurrence, policy, context::allianceFallback,
                    context.direct ? SchedulerPort.NONE : port())
                .inRun(context.run, route.staticExitHeadingRad().isPresent(),
                    route.exitTranslationToleranceM(), route.exitRotationToleranceRad());
            context.tempoCommands.add(command);
            RouteStep step = new RouteStep(occurrence, command, whole, context.run,
                context::allianceFallback, ComposerAccess.finallyActions(composer));
            context.routeSteps.add(step);
            return step;
        }
    }

    private record NamedHook(Lifecycle command, String name) {}

    /**
     * a console line for each runAfter command of {@code commands} that shares a subsystem
     * with its runOnFailure recovery. A leg's recovery starts as the leg fails, and the leg's
     * runAfter, starting as the leg ends, takes the subsystem from it, as on a path's own leg.
     * The run's recovery starts at the first failure, which may be mid-run, and the run's
     * runAfter takes the subsystem from it only if it is still running when the drive ends.
     */
    private static void noteSharedRecovery(ComposerAccess.RouteSection route, String scope,
            RunCommands.Scope commands) {
        Lifecycle recovery = commands.runOnFailure;
        if (recovery == null) return;
        for (Lifecycle after : commands.runAfter) {
            List<String> shared = new ArrayList<>();
            for (Object requirement : recovery.getRequirements()) {
                if (after.getRequirements().contains(requirement)) {
                    shared.add(requirementName(requirement));
                }
            }
            if (shared.isEmpty()) continue;
            Collections.sort(shared);
            String when = scope.equals("the whole drive")
                ? "if the recovery is still running when the drive ends, the after command"
                    + " interrupts it"
                : "if " + scope + " fails, the after command interrupts the recovery as that"
                    + " part of the drive ends";
            String line = "[Tempo] the recovery '" + recovery.getName()
                + "' and the after command '" + after.getName() + "' on " + scope + " of "
                + routeName(route) + " both require " + String.join(", ", shared) + "; "
                + when;
            Runnable print = () -> {
                if (!com.tempo.internal.TempoConsole.quiet()) System.err.println(line);
            };
            // a step ahead of a pick holds it for robot code's first use (FreezeAhead)
            if (!com.tempo.internal.FreezeAhead.hold(print)) print.run();
        }
    }

    /** the whole-run commands as hooks, leg -1 standing for the whole run. */
    private static List<ComposerAccess.Hook> wholeHooks(RunCommands.Scope whole) {
        List<ComposerAccess.Hook> hooks = new ArrayList<>();
        for (Lifecycle command : whole.runBefore) hooks.add(new ComposerAccess.Hook("runBefore", -1, command));
        for (ComposerAccess.RunTrigger trigger : whole.triggers) {
            hooks.add(new ComposerAccess.Hook("run", -1, trigger.command()));
        }
        for (Lifecycle command : whole.runAfter) hooks.add(new ComposerAccess.Hook("runAfter", -1, command));
        for (ComposerAccess.RunTrigger trigger : whole.whiles) {
            hooks.add(new ComposerAccess.Hook("runWhile", -1, trigger.command()));
        }
        if (whole.runOnFailure != null) {
            hooks.add(new ComposerAccess.Hook("runOnFailure", -1, whole.runOnFailure));
        }
        return hooks;
    }

    private record NativeCommandNode(Lifecycle command) implements Node {
        NativeCommandNode { Objects.requireNonNull(command, "command"); }
        @Override public Node prepare(FreezeTransaction transaction) {
            NativeHooks.prepareAtFreeze(command);
            return this;
        }
        @Override public Metadata metadata() {
            Map<Object, String> owners = new IdentityHashMap<>();
            for (Object requirement : command.getRequirements()) {
                owners.put(requirement, "the command '" + command.getName() + "'");
            }
            return new Metadata(Set.copyOf(command.getRequirements()), identitySet(command),
                Collections.unmodifiableMap(owners), false, command.runsWhenDisabled(),
                command.getInterruptionBehavior());
        }
        @Override public Lifecycle compile(CompileContext context) {
            return new CommandLeaf(command, context.run,
                command.getRequirements().contains(requireBindings().driveRequirement()));
        }
    }

    /** a check written as a step, refused as the Setlist freezes: waiting is waitUntil. */
    private record RefusedCheckNode() implements Node {
        @Override public Node prepare(FreezeTransaction transaction) {
            throw new IllegalArgumentException(CHECK_STEP);
        }
        @Override public Metadata metadata() { throw new IllegalStateException(CHECK_STEP); }
        @Override public Lifecycle compile(CompileContext context) {
            throw new IllegalStateException(CHECK_STEP);
        }
    }

    /** a nested Setlist, compiled into its parent's run. */
    private record SetlistNode(Setlist setlist, Definition nested) implements Node {
        SetlistNode(Setlist setlist) { this(Objects.requireNonNull(setlist, "setlist"), null); }
        @Override public Node prepare(FreezeTransaction transaction) { return nested == null
            ? new SetlistNode(setlist, setlist.prepare(transaction)) : this; }
        @Override public Metadata metadata() { return nested.metadata; }
        @Override public Lifecycle compile(CompileContext context) {
            Lifecycle inner = nested.root.compile(context);
            Lifecycle compiled = Finally.wrap(inner, nested.finallyActions);
            // the actions run as the nested Setlist ends, so nothing flows out through them
            context.startsOn(compiled, context.firstRoute(inner));
            // a nested Setlist with no actions of its own compiles to its child, which may be
            // a nested Setlist's scope already counted
            if (compiled != inner && compiled instanceof Finally scope) {
                List<Finally> scopes = new ArrayList<>();
                scopes.add(scope);
                scopes.addAll(context.startScopes(inner));
                context.startScopes.put(compiled, List.copyOf(scopes));
            }
            return compiled;
        }
    }

    private record WaitNode(double seconds) implements Node {
        @Override public Node prepare(FreezeTransaction transaction) { return this; }
        @Override public Metadata metadata() { return Metadata.EMPTY; }
        @Override public Lifecycle compile(CompileContext context) {
            return context.direct ? new PrivateWait(seconds) : Lifecycles.waitSeconds(seconds);
        }
    }

    private record SequenceNode(List<Node> children) implements Node {
        SequenceNode { children = List.copyOf(children); }
        @Override public Node prepare(FreezeTransaction transaction) { return new SequenceNode(
            children.stream().map(child -> child.prepare(transaction)).toList()); }
        @Override public Metadata metadata() { return Metadata.union(children); }
        @Override public Lifecycle compile(CompileContext context) {
            if (children.size() == 1) return children.get(0).compile(context);
            Lifecycle[] compiled =
                children.stream().map(n -> n.compile(context)).toArray(Lifecycle[]::new);
            linkRouteSteps(List.of(compiled), context);
            Lifecycle sequence = context.ownGroups()
                ? new PrivateGroup(PrivateGroup.Kind.SEQUENCE, compiled)
                : Lifecycles.sequence(compiled);
            context.startsOn(sequence, context.firstRoute(compiled[0]));
            context.startScopes.put(sequence, context.startScopes(compiled[0]));
            context.endsOn(sequence, context.lastRoute(compiled[compiled.length - 1]));
            return sequence;
        }
    }

    private enum GroupKind { PARALLEL, RACE }

    private record GroupNode(GroupKind kind, List<Node> children) implements Node {
        GroupNode {
            if (children == null || children.size() < 2) {
                throw new IllegalArgumentException(kind + " requires at least two steps");
            }
            children = List.copyOf(children);
        }
        @Override public Node prepare(FreezeTransaction transaction) {
            List<Node> prepared = children.stream()
                .map(child -> child.prepare(transaction)).toList();
            validateConcurrent(prepared);
            return new GroupNode(kind, prepared);
        }
        @Override public Metadata metadata() { return Metadata.union(children); }
        @Override public Lifecycle compile(CompileContext context) {
            Lifecycle[] compiled = children.stream().map(n -> n.compile(context)).toArray(Lifecycle[]::new);
            if (context.ownGroups()) {
                return new PrivateGroup(kind == GroupKind.PARALLEL
                    ? PrivateGroup.Kind.PARALLEL : PrivateGroup.Kind.RACE, compiled);
            }
            return kind == GroupKind.PARALLEL ? Lifecycles.parallel(compiled) : Lifecycles.race(compiled);
        }
    }

    private record DeadlineNode(Node deadline, List<Node> companions) implements Node {
        @Override public Node prepare(FreezeTransaction transaction) {
            Node preparedDeadline = deadline.prepare(transaction);
            List<Node> preparedCompanions = companions.stream()
                .map(child -> child.prepare(transaction)).toList();
            List<Node> all = new ArrayList<>();
            all.add(preparedDeadline);
            all.addAll(preparedCompanions);
            validateConcurrent(all);
            return new DeadlineNode(preparedDeadline, preparedCompanions);
        }
        @Override public Metadata metadata() {
            List<Node> all = new ArrayList<>(); all.add(deadline); all.addAll(companions);
            return Metadata.union(all);
        }
        @Override public Lifecycle compile(CompileContext context) {
            Lifecycle leader = deadline.compile(context);
            Lifecycle[] others = companions.stream().map(n -> n.compile(context))
                .toArray(Lifecycle[]::new);
            if (context.ownGroups()) {
                Lifecycle[] members = new Lifecycle[others.length + 1];
                members[0] = leader;
                System.arraycopy(others, 0, members, 1, others.length);
                return new PrivateGroup(PrivateGroup.Kind.DEADLINE, members);
            }
            return Lifecycles.deadline(leader, others);
        }
    }

    /**
     * one branch: {@code yes} when the check holds as the auto reaches it, else {@code no},
     * which may be absent. Both sides are prepared and checked, and the branch holds the
     * requirements of both.
     */
    private record WhenNode(Check check, Node yes, Node no) implements Node {
        @Override public Node prepare(FreezeTransaction transaction) {
            return new WhenNode(check, yes.prepare(transaction),
                no == null ? null : no.prepare(transaction));
        }
        @Override public Metadata metadata() {
            return Metadata.union(no == null ? List.of(yes) : List.of(yes, no));
        }
        @Override public Lifecycle compile(CompileContext context) {
            return new Branch(check, yes.compile(context),
                no == null ? null : no.compile(context), context.run, metadata());
        }
    }

    /**
     * what a {@code when(...)} checks: a supplier, or the auto clock reaching
     * {@code matchTimeS} when {@code supplier} is null.
     */
    private record Check(BooleanSupplier supplier, double matchTimeS) {
        boolean test(AutoRun run) {
            if (supplier != null) return supplier.getAsBoolean();
            double start = run.startS();
            double elapsed = Double.isNaN(start) ? 0.0 : clock().getAsDouble() - start;
            return elapsed >= matchTimeS;
        }
    }

    private static void validateConcurrent(List<Node> children) {
        for (int i = 0; i < children.size(); i++) {
            Metadata left = children.get(i).metadata();
            for (int j = i + 1; j < children.size(); j++) {
                Metadata right = children.get(j).metadata();
                List<Object> shared = new ArrayList<>();
                for (Object requirement : left.requirements) {
                    if (right.requirements.contains(requirement)) shared.add(requirement);
                }
                if (!shared.isEmpty()) {
                    // named in one order in every binding, whatever order the sets iterate.
                    shared.sort(java.util.Comparator.comparing(Setlist::requirementName));
                    Object first = shared.get(0);
                    List<String> names = new ArrayList<>();
                    for (Object requirement : shared) names.add(requirementName(requirement));
                    throw new IllegalArgumentException(
                        "concurrent Setlist steps share a requirement: "
                            + left.owner(first) + " and " + right.owner(first)
                            + " both require " + String.join(", ", names));
                }
                if (!Collections.disjoint(left.identities, right.identities)) {
                    throw new IllegalArgumentException("concurrent Setlist steps share underlying identity");
                }
            }
        }
    }

    /**
     * a route hook runs while its route drives, so one that needs the drivetrain could only
     * fight the route for it; the whole-run commands of a run likewise. An arriveWith command
     * runs once its route has stopped driving and takes the drivetrain over from it.
     */
    private static void requireHooksOffTheDrivetrain(ComposerAccess.Occurrence occurrence,
            List<ComposerAccess.Hook> wholeHooks) {
        Object drive = requireBindings().driveRequirement();
        List<ComposerAccess.Hook> hooks = new ArrayList<>(occurrence.hooks());
        hooks.addAll(wholeHooks);
        for (ComposerAccess.Hook hook : hooks) {
            if (hook.kind().equals("arriveWith")) {
                continue;
            }
            if (hook.command().getRequirements().contains(drive)) {
                throw new IllegalArgumentException("[Tempo] "
                    + hookName(hook, occurrence.routeSection())
                    + " requires the drivetrain, which its route already drives");
            }
        }
    }

    /**
     * mirroring routes and routes that never flip cannot share an auto: which of them meet
     * would differ between alliances.
     */
    private static void requireOneFrame(Node root) {
        ComposerAccess.RouteSection[] first = new ComposerAccess.RouteSection[1];
        visitRoutes(root, route -> {
            ComposerAccess.RouteSection section = ((ComposerNode) route).occurrence.routeSection();
            if (first[0] == null) {
                first[0] = section;
            } else if (first[0].authoredFrameIdentity() != section.authoredFrameIdentity()) {
                boolean firstFixed = first[0].originAlliance() == com.tempo.Alliance.NEUTRAL;
                ComposerAccess.RouteSection flipping = firstFixed ? section : first[0];
                ComposerAccess.RouteSection fixed = firstFixed ? first[0] : section;
                // tests/fixtures/api/setlistMessages.json, freeze.mixedFrames
                throw new IllegalArgumentException("[Tempo] " + routeName(flipping)
                    + " flips with the alliance, and " + routeName(fixed)
                    + " has a neutral origin alliance and never flips; give every route of one"
                    + " auto a blue or red origin alliance, or make every one neutral");
            }
        });
    }

    private enum RouteOrder { FIRST, LAST, ALL }

    /**
     * add to {@code out} every route of {@code node} that could be the first of its run to
     * start, and return whether {@code node}, run to its end, always starts a route. A race
     * member or deadline companion can be cut off before its route starts, and a branch starts
     * a route only when both of its sides do.
     */
    private static boolean collectFirstRoutes(Node node, java.util.Collection<Node> out) {
        return collectRoutes(node, out, identitySet(), RouteOrder.FIRST, false);
    }

    private static boolean collectRoutes(Node node, java.util.Collection<Node> out,
            Set<Setlist> visiting, RouteOrder order, boolean cutOff) {
        return collectRoutes(node, out, visiting, order, cutOff, null, false);
    }

    /**
     * collect candidate first routes ({@code FIRST}), candidate last routes ({@code LAST}),
     * or every route ({@code ALL}), ignoring non-drive steps. A null candidate in {@code LAST}
     * means a race member or deadline companion can be interrupted before its route ends.
     * For {@code ALL}, {@code preceded} records route nodes that may have an earlier route in
     * the same run; {@code prior} carries that possibility into nested nodes. {@code FIRST}
     * and {@code LAST} return whether every path starts a route, while {@code ALL} returns
     * whether any path does. A branch guarantees a route only when both sides do, and a race
     * member or deadline companion may be cut off before starting one.
     */
    private static boolean collectRoutes(Node node, java.util.Collection<Node> out,
            Set<Setlist> visiting, RouteOrder order, boolean cutOff, Set<Node> preceded,
            boolean prior) {
        if (node instanceof ComposerNode) {
            if (preceded != null && prior) preceded.add(node);
            out.add(order == RouteOrder.LAST && cutOff ? null : node);
            return true;
        }
        if (node instanceof SetlistNode nested) {
            if (!visiting.add(nested.setlist)) {
                throw new IllegalStateException("cyclic Setlist nesting is not allowed");
            }
            try {
                return collectRoutes(nested.nested != null ? nested.nested.root
                    : new SequenceNode(nested.setlist.authoredChildren), out, visiting, order, cutOff, preceded, prior);
            } finally {
                visiting.remove(nested.setlist);
            }
        }
        if (node instanceof SequenceNode sequence) {
            boolean drives = false;
            for (int i = 0; i < sequence.children.size(); ++i) {
                int index = order == RouteOrder.LAST ? sequence.children.size() - i - 1 : i;
                drives |= collectRoutes(sequence.children.get(index), out, visiting, order, cutOff,
                    preceded, prior || drives);
                if (drives && order != RouteOrder.ALL) return true;
            }
            return drives;
        }
        if (node instanceof GroupNode group) {
            boolean drives = false;
            for (Node child : group.children) {
                drives |= collectRoutes(child, out, visiting, order,
                    cutOff || group.kind == GroupKind.RACE, preceded, prior);
            }
            return (order == RouteOrder.ALL || group.kind == GroupKind.PARALLEL) && drives;
        }
        if (node instanceof DeadlineNode deadline) {
            boolean drives = collectRoutes(deadline.deadline, out, visiting, order, cutOff, preceded, prior);
            for (Node child : deadline.companions) {
                boolean companion = collectRoutes(child, out, visiting, order, true, preceded, prior);
                if (order == RouteOrder.ALL) drives |= companion;
            }
            return drives;
        }
        if (node instanceof WhenNode when) {
            boolean yes = collectRoutes(when.yes, out, visiting, order, cutOff, preceded, prior);
            boolean no = when.no != null && collectRoutes(when.no, out, visiting, order, cutOff, preceded, prior);
            return order == RouteOrder.ALL ? yes || no : yes && no;
        }
        return false;
    }

    private static String routeName(ComposerAccess.RouteSection route) {
        if (route.startsAtLivePose()) {
            // tests/fixtures/api/pointToPoint.json, routeName
            return "the route from the robot's pose";
        }
        CorePose start = route.authoredEntry();
        return "the route from (" + twoPlaces(start.xM()) + ", " + twoPlaces(start.yM()) + ")";
    }

    /**
     * {@code value} to two places the way C's printf and Python's format write it: the exact
     * binary value rounded, ties to even, so 1.625 is "1.62" and 2.675, stored just below,
     * is "2.67". A negative value that rounds to zero keeps its sign.
     */
    static String twoPlaces(double value) {
        return com.tempo.internal.Decimals.twoPlaces(value);
    }

    /**
     * "run command 'Intake' on the way to waypoint 2 of the route from (1.00, 2.00)", as
     * the editor names the stretch; a whole-run command (leg -1) is "on the whole drive of" its
     * route.
     */
    private static String hookName(ComposerAccess.Hook hook, ComposerAccess.RouteSection route) {
        String where = hook.leg() < 0
            ? "the whole drive" : "the way to waypoint " + (hook.leg() + 1);
        return hook.kind() + " command '" + hook.command().getName() + "' on " + where + " of "
            + routeName(route);
    }

    private static String requirementName(Object requirement) {
        return Frameworks.requirementName(requirement);
    }

    private record Metadata(
            Set<Object> requirements,
            Set<Object> identities,
            Map<Object, String> owners,
            boolean routeBearing,
            boolean runsWhenDisabled,
            Lifecycle.Interruption interruptionBehavior) {
        static final Metadata EMPTY = new Metadata(Set.of(), Set.of(), Map.of(), false, true,
            Lifecycle.Interruption.CANCEL_SELF);
        static Metadata union(List<Node> nodes) {
            Set<Object> requirements = identitySet();
            Set<Object> identities = identitySet();
            Map<Object, String> owners = new IdentityHashMap<>();
            boolean route = false;
            boolean disabled = true;
            Lifecycle.Interruption interruption = Lifecycle.Interruption.CANCEL_SELF;
            for (Node node : nodes) {
                Metadata metadata = node.metadata();
                requirements.addAll(metadata.requirements);
                identities.addAll(metadata.identities);
                metadata.owners.forEach(owners::putIfAbsent);
                route |= metadata.routeBearing;
                disabled &= metadata.runsWhenDisabled;
                if (metadata.interruptionBehavior == Lifecycle.Interruption.CANCEL_INCOMING) {
                    interruption = Lifecycle.Interruption.CANCEL_INCOMING;
                }
            }
            return new Metadata(Collections.unmodifiableSet(requirements),
                Collections.unmodifiableSet(identities), Collections.unmodifiableMap(owners),
                route, disabled, interruption);
        }
        /** the step or hook inside this subtree that requires {@code requirement}. */
        String owner(Object requirement) {
            String owner = owners.get(requirement);
            return owner != null ? owner : "a step";
        }
    }

    /**
     * one path run of an auto. It starts the run's whole-run {@code runBefore} commands and
     * waits for them; then its drive starts. The first route of the auto to start resets
     * odometry by its own setting and drives from where it was authored to start. Every later
     * one compares the robot's live pose with the route's start in the route's runtime frame
     * ({@link RouteJoin}), and when the robot is outside the arrival tolerance of the route
     * that just ended it drives there first; then the route runs. The connecting drive is a
     * one-leg route in the route's frame and avoid settings at the default speed and control,
     * with no hooks, no timeout and no odometry reset. A whole-run {@code run} on a match time
     * or a {@code when} condition may fire while it drives; one at a fraction of the drive
     * measures the route's own path. The run's commands end with it; {@code endWhen} and
     * {@code giveUpAfter} end it early. Then the whole-run
     * {@code runAfter} commands start, and the step waits for them.
     *
     * <p>a route step followed in its sequence by another route step starts that step on the
     * loop it ends. Where nothing is to happen at rest between the two (no whole-run
     * {@code runAfter} here, no whole-run {@code runBefore} there, no {@code runBefore} on the
     * next route's first leg, and a next route with a start pose of its own), the route ends
     * moving into the next drive: the next route, or the drive to its start. The core decides
     * the speed and ends at rest where the route's last waypoint arrives stopped
     * ({@code tempo_auto_flow_into_v2}). While the route drives its last stretch, the next
     * drive plans its first leg from where the route plans to hand over. A connecting drive
     * flows into its route the same way.
     */
    private static final class RouteStep extends Lifecycle {
        private enum Phase { BEFORE, DRIVE, AFTER, DONE }

        private final ComposerAccess.Occurrence occurrence;
        private final RouteCommand route;
        private final RunCommands.Scope whole;
        private final AutoRun run;
        private final Supplier<Alliance> fallbackAlliance;
        // the route's finallyDo actions, run as the step ends however it ends, and whether
        // this start has yet to run them.
        private final List<Runnable> routeFinally;
        private boolean finallyDue;
        // the run's own state triggers and runWhile commands, whose starts and ends the core
        // decides on the connecting drive and on the route, and the state triggers that fired.
        private final List<Lifecycle> coreOnce = new ArrayList<>();
        private final List<Lifecycle> coreLevel = new ArrayList<>();
        private final Set<Lifecycle> firedOnce = identitySet();
        private final RunHooks hooks = new RunHooks();
        // whether this step runs a command, the test the step hands the runWhile watch.
        private final java.util.function.Predicate<Lifecycle> runsHook = hooks::contains;
        // the whole-run runBefore or runAfter command the step waits for now, and those written
        // after it, which start one at a time in written order.
        private final List<Lifecycle> waitingFor = new ArrayList<>();
        private final List<Lifecycle> queued = new ArrayList<>();
        private Phase phase = Phase.DONE;
        private RouteCommand connector;
        private boolean routeStarted;
        // which of its auto's routes this step's latest drive is, counting from 0.
        private int step;
        // the drive has started but the route's start is not known yet: its runtime's build is
        // in flight, and the join is decided on the first loop after it lands.
        private boolean awaitingStart;
        // the connecting drive of the latest run, kept after it ends; null when none ran.
        private RouteCommand lastConnector;
        // the route step after this one in its sequence, which starts on the loop this one
        // ends; null where something else follows.
        private RouteStep next;
        // the finallyDo scopes of the nested Setlists the step after this one starts inside,
        // outermost first: their actions run if that step fails as this one starts it
        private List<Finally> nextScopes = List.of();
        // this run started the step after it; and this step was started by the one before
        // it, so the initialize its group calls next is spent.
        private boolean handedOn;
        private boolean prestarted;
        // this step ended as it handed on, so the end its group calls next is spent.
        private boolean endedByHandOn;
        // this step runs the first loop the step before started it on.
        private boolean inPrestart;
        // the connecting drive the step before built ahead from where it planned to hand
        // over; null where it built none.
        private RouteCommand prebuilt;
        // the join under way needed a connecting drive that could not be built.
        private boolean connectorUnbuilt;
        private double driveStartS;
        private boolean failed;
        // when each whole-run run is due: a match time on the auto clock, or a predicate.
        private final List<BooleanSupplier> triggerDue = new ArrayList<>();
        private boolean[] triggerFired = new boolean[0];

        RouteStep(ComposerAccess.Occurrence occurrence, RouteCommand route,
                RunCommands.Scope whole, AutoRun run, Supplier<Alliance> fallbackAlliance,
                List<Runnable> routeFinally) {
            this.occurrence = occurrence;
            this.routeFinally = routeFinally;
            for (ComposerAccess.RunTrigger trigger : whole.triggers) {
                String kind = ComposerAccess.conditionKind(trigger.condition());
                if (!kind.equals("MATCH_TIME") && !kind.equals("PREDICATE")
                        && !kind.equals("PROGRESS")) {
                    coreOnce.add(trigger.command());
                }
            }
            for (ComposerAccess.RunTrigger trigger : whole.whiles) coreLevel.add(trigger.command());
            java.util.Set<Lifecycle> owned = identitySet();
            owned.addAll(coreOnce);
            owned.addAll(coreLevel);
            route.stepHooks(owned, this::coreFired);
            this.route = route;
            this.whole = whole;
            this.run = run;
            this.fallbackAlliance = fallbackAlliance;
            for (ComposerAccess.RunTrigger trigger : whole.triggers) {
                Condition condition = trigger.condition();
                if (ComposerAccess.conditionKind(condition).equals("MATCH_TIME")) {
                    double seconds = ComposerAccess.matchTimeSeconds(condition);
                    triggerDue.add(() -> {
                        double start = run.startS();
                        double elapsed = Double.isNaN(start) ? 0.0 : clock().getAsDouble() - start;
                        return elapsed >= seconds;
                    });
                } else if (ComposerAccess.conditionKind(condition).equals("PREDICATE")) {
                    triggerDue.add(ComposerAccess.predicate(condition));
                } else {
                    // a fraction or a state: the core fires it on the route's first leg.
                    triggerDue.add(() -> false);
                }
            }
            addRequirements(route.getRequirements());
            for (Lifecycle command : whole.commands()) addRequirements(command.getRequirements());
            setName(route.getName());
            if (whole.runOnFailure != null) {
                route.onLegFailure(this::fail);
            }
        }

        @Override public void initialize() {
            if (run.isOver()) {
                phase = Phase.DONE;
                return;
            }
            if (prestarted) {
                // the step before started this one on the loop it ended
                prestarted = false;
                return;
            }
            phase = Phase.BEFORE;
            handedOn = false;
            endedByHandOn = false;
            routeStarted = false;
            awaitingStart = false;
            connector = null;
            lastConnector = null;
            failed = false;
            triggerFired = new boolean[whole.triggers.size()];
            firedOnce.clear();
            finallyDue = true;
            waitingFor.clear();
            queued.clear();
            // the route's runWhile takes the watch over from the connecting drive. The step that
            // starts claims the watch: every root compiled from this Setlist shares it, and only
            // one of them runs at a time.
            whole.watching.test = runsHook;
            run.stepHooks(hooks);
            queued.addAll(whole.runBefore);
            if (waitedOut()) {
                beginDrive();
            }
        }

        /**
         * one loop of the step. Anything it runs that throws, such as the run's own endWhen
         * or a run predicate, ends the step at rest before the error leaves it: the route
         * or connecting drive stops the chassis, as a route command's own execute does.
         */
        @Override public void execute() {
            try {
                executePhase();
                handOn();
            } catch (RuntimeException | Error failure) {
                try {
                    end(true);
                } catch (RuntimeException | Error cleanup) {
                    if (cleanup != failure) failure.addSuppressed(cleanup);
                }
                // whatever failed, possibly at a join that was to carry speed, the chassis
                // stops
                try {
                    route.stopOutput();
                } catch (RuntimeException | Error cleanup) {
                    if (cleanup != failure) failure.addSuppressed(cleanup);
                }
                throw failure;
            }
        }

        /**
         * {@code following} comes after this step in its sequence: it starts on the loop this
         * step ends, and where nothing is to happen at rest between them, this step's route
         * ends moving into it.
         */
        void linkNext(RouteStep following, List<Finally> scopes) {
            next = following;
            nextScopes = scopes;
            ComposerAccess.RouteSection section = following.occurrence.routeSection();
            boolean firstLegRunsBefore = following.occurrence.hooks().stream()
                .anyMatch(hook -> hook.kind().equals("runBefore") && hook.leg() == 0);
            if (!whole.runAfter.isEmpty() || !following.whole.runBefore.isEmpty()
                    || section.startsAtLivePose() || section.readsTargetsAtStart()
                    || firstLegRunsBefore) {
                return;
            }
            flowInto(route, occurrence.routeSection().exitThroughFraction(),
                occurrence.routeSection(), following.occurrence);
        }

        /** the step has ended: the route step after it starts on this loop. */
        private void handOn() {
            RouteStep following = next;
            // a step started by the one before it on this loop hands on no further: its
            // sequence advances to the step after it as usual, so a cancel reaches it
            if (following == null || phase != Phase.DONE || handedOn || inPrestart) {
                return;
            }
            handedOn = true;
            // this step's own end runs before the next step's first loop, so nothing it
            // ends or runs as it ends overrides that loop's command
            end(false);
            endedByHandOn = true;
            // a step that fails as it starts here, ending itself, was never reached by the
            // groups around it: the finallyDo actions of the nested Setlists it starts inside
            // run, innermost first, as they would had those Setlists started and ended
            try {
                following.prestart();
            } catch (RuntimeException | Error failure) {
                CommandCleanup cleanup = new CommandCleanup();
                // each scope once, a scope two nested Setlists share included
                Set<Finally> abandoned = Collections.newSetFromMap(new IdentityHashMap<>());
                for (int i = nextScopes.size() - 1; i >= 0; i--) {
                    Finally scope = nextScopes.get(i);
                    if (abandoned.add(scope)) cleanup.run(scope::abandon);
                }
                try {
                    cleanup.finish();
                } catch (RuntimeException | Error also) {
                    failure.addSuppressed(also);
                }
                throw failure;
            }
        }

        /**
         * start this step on the loop the step before it ends, and run its first loop there;
         * the initialize its group calls next is spent.
         */
        private void prestart() {
            // a start that fails ends the step before the failure leaves it, as a loop that
            // fails does
            try {
                initialize();
            } catch (RuntimeException | Error failure) {
                try {
                    end(true);
                } catch (RuntimeException | Error cleanup) {
                    if (cleanup != failure) failure.addSuppressed(cleanup);
                }
                throw failure;
            }
            prestarted = true;
            inPrestart = true;
            try {
                execute();
            } finally {
                inPrestart = false;
            }
        }

        /**
         * once the route drives the stretch it hands over from, have the next drive plan its
         * first leg from where the route plans to hand the robot over.
         */
        private void expectNext() {
            RouteStep following = next;
            if (following == null || !routeStarted) {
                return;
            }
            double[] exit = route.plannedExit();
            if (exit != null) {
                ComposerAccess.RouteSection section = occurrence.routeSection();
                Double translation = section.exitTranslationToleranceM();
                Double rotation = section.exitRotationToleranceRad();
                following.expectEntry(exit, section.staticExitHeadingRad().isPresent(),
                    translation != null ? translation
                        : route.runConfig().defaultTranslationToleranceM(),
                    rotation != null ? rotation
                        : route.runConfig().defaultRotationToleranceRad());
            }
        }

        /**
         * plan this step's first drive ahead from {@code exit}, where the route before it plans
         * to hand the robot over (x, y, heading, vx, vy and turn rate in the runtime frame, then
         * the handover distance and whether the core flows that route into this one's route):
         * this route's first leg where the core flows into it, and otherwise a connecting drive
         * built now from there. Where the core flows into the route but the planned handoff
         * stands within half the previous route's tolerances ({@code translation},
         * {@code rotation}) of needing a drive to the start, that drive is built too, so the
         * join never builds one on the robot loop. Asked each loop; the core plans again only
         * when the handoff moves. False while a runtime it needs is still being built.
         */
        private boolean expectEntry(double[] exit, boolean previousStatic, double translation,
                double rotation) {
            CorePose start = route.upcomingStartAhead();
            if (start == null) {
                return false;
            }
            CorePose handoff = new CorePose(exit[0], exit[1], exit[2]);
            if (exit[7] == 1.0) {
                boolean compareHeading = RouteJoin.comparesHeading(previousStatic,
                    occurrence.routeSection().entryHeadingFree());
                double[] planned = {exit[3], exit[4], exit[5], exit[6], 1.0};
                if (prebuilt == null && RouteJoin.needsConnector(handoff, start, compareHeading,
                        com.tempo.Tempo.config().isDifferential(), translation / 2.0,
                        rotation / 2.0, planned)) {
                    prebuilt = buildConnector(handoff, true);
                }
                if (prebuilt != null) {
                    prebuilt.expectEntry(exit);
                }
                return route.expectEntry(exit);
            }
            if (prebuilt == null) {
                prebuilt = buildConnector(handoff, true);
                if (prebuilt == null) {
                    return true;
                }
            }
            return prebuilt.expectEntry(exit);
        }

        /**
         * have the route plan its first leg from where its connecting drive plans to hand the
         * robot over, asked each loop as {@link #expectEntry} is.
         */
        private void expectRoute() {
            double[] exit = connector.plannedExit();
            if (exit != null) {
                route.expectEntry(exit);
            }
        }

        /** release a connecting drive built ahead that the join did not run. */
        private void dropPrebuilt() {
            RouteCommand built = prebuilt;
            prebuilt = null;
            if (built != null && built != connector) {
                built.discardUpcoming();
            }
        }

        private void executePhase() {
            hooks.promote();
            switch (phase) {
                case BEFORE -> {
                    hooks.execute();
                    if (waitedOut()) beginDrive();
                }
                case DRIVE -> {
                    drive();
                    hooks.execute();
                }
                case AFTER -> {
                    hooks.execute();
                    if (waitedOut()) phase = Phase.DONE;
                }
                case DONE -> { }
            }
        }

        private void drive() {
            if (whole.endWhen != null && whole.endWhen.getAsBoolean()) {
                endDrive(true, false);
                return;
            }
            if (whole.giveUpAfterS != null
                    && clock().getAsDouble() - driveStartS >= whole.giveUpAfterS) {
                fail();
                endDrive(true, true);
                return;
            }
            fireDueTriggers();
            if (awaitingStart) {
                // the join decided now starts its drive on this loop
                join();
                if (awaitingStart || phase != Phase.DRIVE) {
                    return;
                }
            }
            if (!routeStarted) {
                RouteCommand running = connector;
                running.execute();
                expectRoute();
                if (!running.isFinished()) {
                    return;
                }
                double[] left = running.flowLeft();
                running.end(false);
                if (running.driveFailed()) {
                    failJoin();
                    return;
                }
                // the route starts on the loop its connecting drive ends
                startRoute(left);
            }
            route.execute();
            if (route.isFinished()) {
                route.end(false);
                boolean driveFailed = route.driveFailed();
                if (driveFailed) fail();
                endDrive(false, driveFailed);
                return;
            }
            expectNext();
        }

        @Override public boolean isFinished() { return phase == Phase.DONE; }

        @Override public void end(boolean interrupted) {
            if (endedByHandOn) {
                endedByHandOn = false;
                return;
            }
            CommandCleanup cleanup = new CommandCleanup();
            if (phase == Phase.DRIVE) {
                if (routeStarted) {
                    cleanup.run(() -> route.end(interrupted));
                } else {
                    RouteCommand running = connector;
                    if (running != null) {
                        cleanup.run(() -> running.end(interrupted));
                    } else if (awaitingStart) {
                        cleanup.run(route::stopOutput);
                    }
                    // the route's runtime was built for a start that will not come.
                    cleanup.run(route::discardUpcoming);
                }
            }
            cleanup.run(this::dropPrebuilt);
            cleanup.run(hooks::endAll);
            cleanup.run(() -> run.releaseStepHooks(hooks));
            // a step ended twice, once as a loop throws and again as its group ends, runs its
            // finallyDo actions once.
            if (finallyDue) {
                finallyDue = false;
                for (Runnable action : routeFinally) cleanup.run(action);
            }
            queued.clear();
            connector = null;
            awaitingStart = false;
            phase = Phase.DONE;
            cleanup.finish();
        }

        /** the whole-run runBefore commands are done; the drive starts. */
        private void beginDrive() {
            phase = Phase.DRIVE;
            driveStartS = clock().getAsDouble();
            boolean first = run.startsFirstRoute();
            step = run.nextStep();
            route.step(step);
            route.resetPolicy(first
                ? RouteCommand.ResetPolicy.AUTHORED : RouteCommand.ResetPolicy.FORCE_NO_RESET);
            // a route with no start pose starts wherever the robot is, so nothing drives to it
            if (first || occurrence.routeSection().startsAtLivePose()) {
                startRoute();
            } else {
                join();
            }
        }

        /**
         * decide the join from the live pose and the route's start, then start the connecting
         * drive or the route. While the route's runtime is still being built, its start is not
         * known: the step slows the chassis within the limits, from the motion a route that
         * flowed into it left, since a drivetrain command before it may have left one standing,
         * and a later loop decides from the slowed motion.
         */
        private void join() {
            CorePose start = route.upcomingStart();
            if (start == null && route.startFailed()) {
                // the route could not be built: it starts, and fails the drive as it does.
                awaitingStart = false;
                startRoute();
                return;
            }
            if (start == null) {
                awaitingStart = true;
                // slow from the motion the route before left, within the limits; the join
                // decides from the robot's slowed motion, or from rest once it has stopped
                run.slowJoinFlow(route.holdAtRestForStart(run.joinFlow()));
                if (route.startFailed()) {
                    awaitingStart = false;
                    startRoute();
                }
                return;
            }
            awaitingStart = false;
            connectorUnbuilt = false;
            connector = connectorFromLivePose(start);
            lastConnector = connector;
            dropPrebuilt();
            if (route.startFailed()) {
                // the pose callback threw as the join read it: the route fails as it starts
                startRoute();
                return;
            }
            if (connectorUnbuilt) {
                failJoin();
                return;
            }
            double[] flow = run.joinFlow();
            if (connector != null) {
                connector.flowEntry(flow);
                connector.initialize();
            } else {
                startRoute(flow);
            }
        }

        private void startRoute() {
            startRoute(null);
        }

        /**
         * the connecting drive failed: its leg gave up, stalled or had no route, or the drive
         * could not be built. The run fails as one that gave up does: its runOnFailure starts,
         * its route does not drive and its runAfter commands are skipped. The chassis is
         * commanded to rest, and the next join decides from rest.
         */
        private void failJoin() {
            connector = null;
            route.stopOutput();
            run.clearJoinFlow();
            fail();
            endDrive(true, true);
        }

        /**
         * start the route, from the motion {@code flow} names where the drive before it ended
         * moving into it.
         */
        private void startRoute(double[] flow) {
            connector = null;
            routeStarted = true;
            route.flowEntry(flow);
            route.initialize();
        }

        /**
         * the drive is over: it arrived, or {@code early} it was ended by {@code endWhen} or
         * {@code giveUpAfter}, or by its connecting drive failing. Its whole-run commands end
         * and the runAfter commands start, unless the run {@code failed}: it gave up, its
         * connecting drive failed, its route could not be built or started, a tick faulted, or
         * its last leg failed ({@code RouteCommand.driveFailed}). A last waypoint that was only
         * missed still starts them. Its runOnFailure starts once for any failed ending.
         */
        private void endDrive(boolean early, boolean failed) {
            if (early) {
                if (routeStarted) {
                    route.endEarly();
                } else {
                    if (connector != null) {
                        connector.endEarly();
                    } else if (awaitingStart) {
                        route.stopOutput();
                    }
                    route.discardUpcoming();
                }
            }
            connector = null;
            awaitingStart = false;
            List<Lifecycle> during = new ArrayList<>();
            for (ComposerAccess.RunTrigger trigger : whole.triggers) during.add(trigger.command());
            during.addAll(coreLevel);
            hooks.end(during);
            phase = Phase.AFTER;
            waitingFor.clear();
            queued.clear();
            if (!failed) queued.addAll(whole.runAfter);
            if (waitedOut()) phase = Phase.DONE;
        }

        /**
         * whether the commands the step waits for have all ended. The one running is dropped
         * once it ends and the next written starts, skipping any a running command refuses.
         */
        private boolean waitedOut() {
            waitingFor.removeIf(command -> !hooks.contains(command) && !route.runsHook(command));
            while (waitingFor.isEmpty() && !queued.isEmpty()) {
                Lifecycle next = queued.remove(0);
                if (startHook(next)) waitingFor.add(next);
            }
            return waitingFor.isEmpty();
        }

        private void fireDueTriggers() {
            for (int i = 0; i < triggerDue.size(); i++) {
                if (!triggerFired[i] && triggerDue.get(i).getAsBoolean()) {
                    triggerFired[i] = true;
                    startHook(whole.triggers.get(i).command());
                }
            }
        }

        /**
         * start a whole-run command. One already running keeps running. It takes over from a
         * hook, recovery or whole-run command that is the same command or shares a subsystem
         * with it, unless that one does not allow interruption. Returns whether it runs.
         */
        private boolean startHook(Lifecycle command) {
            if (hooks.contains(command) || route.runsHook(command)) {
                return true;
            }
            Lifecycle blocker = hooks.blocker(command);
            if (blocker == null) blocker = route.hookBlockerFor(command);
            if (blocker == null) blocker = run.blocker(command);
            if (blocker != null) {
                if (!com.tempo.internal.TempoConsole.quiet()) System.err.println(AutoRun.Claims.refused(command, blocker));
                return false;
            }
            hooks.interrupt(command);
            route.claimHooksFor(command);
            run.claim(command);
            if (command instanceof AutoRun.Bound bound) bound.bindRun(run);
            hooks.start(command);
            return true;
        }

        /**
         * a start or an end the core decided, on the connecting drive or the route, for one of
         * the run's own state triggers or runWhile commands. A state trigger starts once a
         * run; a runWhile command starts and ends with its state, and one already running
         * when the route takes the watch over from the connecting drive keeps running.
         */
        private void coreFired(Lifecycle command, boolean end) {
            if (phase != Phase.DRIVE) return;
            if (end) {
                hooks.end(List.of(command));
            } else if (coreLevel.contains(command) || firedOnce.add(command)) {
                startHook(command);
            }
        }

        /**
         * a leg failed, the connecting drive failed or the run gave up: the whole-run recovery
         * starts, once a run.
         */
        private void fail() {
            Lifecycle recovery = whole.runOnFailure;
            if (failed || recovery == null) {
                return;
            }
            failed = true;
            Lifecycle blocker = route.hookBlockerFor(recovery);
            if (blocker == null) blocker = run.blocker(recovery);
            if (blocker != null) {
                if (!com.tempo.internal.TempoConsole.quiet()) System.err.println(AutoRun.Claims.refused(recovery, blocker));
                return;
            }
            route.claimHooksFor(recovery);
            run.adopt(recovery);
        }

        /** the connecting drive to {@code start}, or null when the robot is at it. */
        private RouteCommand connectorFromLivePose(CorePose start) {
            CorePose live = route.joinPose();
            if (live == null) {
                return null;
            }
            // inside the arrival tolerance of the route that just ended, or the configured
            // default when no route precedes this one, the robot is at the start.
            double translationToleranceM = Double.isNaN(run.joinTranslationToleranceM())
                ? com.tempo.Tempo.config().defaultTranslationToleranceM()
                : run.joinTranslationToleranceM();
            double rotationToleranceRad = Double.isNaN(run.joinRotationToleranceRad())
                ? com.tempo.Tempo.config().defaultRotationToleranceRad()
                : run.joinRotationToleranceRad();
            boolean compareHeading = RouteJoin.comparesHeading(run.compareHeading(),
                occurrence.routeSection().entryHeadingFree());
            // a route the core ended moving into a drive to this start planned its exit for
            // that drive: it runs, wherever the robot reads
            double[] flow = run.joinFlow();
            boolean coreConnects = flow != null && flow.length > 4 && flow[4] == 0.0;
            if (!coreConnects && !RouteJoin.needsConnector(live, start, compareHeading,
                    com.tempo.Tempo.config().isDifferential(),
                    translationToleranceM, rotationToleranceRad, flow)) {
                return null;
            }
            RouteCommand drive = prebuilt != null ? prebuilt : buildConnector(live, false);
            connectorUnbuilt = drive == null;
            if (drive != null) {
                drive.step(step);
                // a Setlist run privately, such as the warm-up's, hands the team's consumer
                // nothing
                if (route.logs()) {
                    RouteLog.connect(step, live, start);
                }
            }
            return drive;
        }

        /**
         * the connecting drive from {@code origin}, in the runtime frame, to the route's start,
         * flowing into the route where its first leg runs no {@code runBefore}; null where it
         * cannot be built, with a console line unless it is built {@code ahead} of the join,
         * which builds it again from the live pose.
         */
        private RouteCommand buildConnector(CorePose origin, boolean ahead) {
            try {
                // the connecting drive is authored in the route's frame, so the pose it leaves
                // from goes there too.
                CorePose from = route.upcomingFlipped() ? ComposerAccess.mirror(origin) : origin;
                ComposerAccess.Occurrence connecting = occurrence.connector(from);
                RouteCommand drive = newRouteCommand(connecting,
                    RouteCommand.ResetPolicy.FORCE_NO_RESET, fallbackAlliance,
                    route.schedulerPort()).inRun(run, true,
                        connecting.routeSection().exitTranslationToleranceM(),
                        connecting.routeSection().exitRotationToleranceRad());
                java.util.Set<Lifecycle> owned = identitySet();
                owned.addAll(coreOnce);
                owned.addAll(coreLevel);
                drive.stepHooks(owned, this::coreFired);
                drive.step(step);
                boolean firstLegRunsBefore = occurrence.hooks().stream()
                    .anyMatch(hook -> hook.kind().equals("runBefore") && hook.leg() == 0);
                if (!firstLegRunsBefore) {
                    // a connecting drive arrives through its route's start
                    flowInto(drive, 1.0, connecting.routeSection(), occurrence);
                }
                return drive;
            } catch (RuntimeException failure) {
                if (!ahead && !com.tempo.internal.TempoConsole.quiet()) System.err.println("[Tempo] the drive to the next route's start could not be built ("
                    + failure.getMessage() + "); the run fails");
                return null;
            }
        }
    }

    /**
     * a sequence, parallel group, race or deadline group a private Setlist ({@link #runPrivately})
     * compiles to in place of WPILib's: a WPILib group records its members with the singleton
     * {@code CommandScheduler} as it is made, in a map the robot loop reads and writes unguarded,
     * and the warm-up compiles its throwaway Setlist on a thread of its own. Members run as in
     * WPILib's groups: a sequence runs each to its end in turn; a parallel group runs all until
     * every one has ended; a race ends all once any finishes, ending each as interrupted unless it
     * finished; a deadline group ends the rest, interrupted, once its first member finishes.
     */
    private static final class PrivateGroup extends Lifecycle {
        private enum Kind { SEQUENCE, PARALLEL, RACE, DEADLINE }

        private final Kind kind;
        private final Lifecycle[] members;
        private final boolean[] running;
        // the sequence's member now, members.length once it has run them all.
        private int index;
        private boolean finished;

        PrivateGroup(Kind kind, Lifecycle[] members) {
            this.kind = kind;
            this.members = members;
            this.running = new boolean[members.length];
            for (Lifecycle member : members) addRequirements(member.getRequirements());
        }

        @Override public void initialize() {
            finished = false;
            if (kind == Kind.SEQUENCE) {
                index = 0;
                if (members.length > 0) members[0].initialize();
                return;
            }
            for (int i = 0; i < members.length; i++) {
                members[i].initialize();
                running[i] = true;
            }
        }

        @Override public void execute() {
            switch (kind) {
                case SEQUENCE -> {
                    if (index >= members.length) return;
                    Lifecycle current = members[index];
                    current.execute();
                    if (current.isFinished()) {
                        current.end(false);
                        index++;
                        if (index < members.length) members[index].initialize();
                    }
                }
                case RACE -> {
                    for (Lifecycle member : members) {
                        member.execute();
                        if (member.isFinished()) finished = true;
                    }
                }
                default -> {
                    for (int i = 0; i < members.length; i++) {
                        if (!running[i]) continue;
                        members[i].execute();
                        if (members[i].isFinished()) {
                            members[i].end(false);
                            running[i] = false;
                            if (kind == Kind.DEADLINE && i == 0) finished = true;
                        }
                    }
                }
            }
        }

        @Override public boolean isFinished() {
            return switch (kind) {
                case SEQUENCE -> index >= members.length;
                case PARALLEL -> {
                    for (boolean member : running) if (member) yield false;
                    yield true;
                }
                default -> finished;
            };
        }

        @Override public void end(boolean interrupted) {
            // every member ends, and the first error rises once they all have.
            CommandCleanup cleanup = new CommandCleanup();
            switch (kind) {
                case SEQUENCE -> {
                    if (interrupted && index >= 0 && index < members.length) {
                        Lifecycle current = members[index];
                        cleanup.run(() -> current.end(true));
                    }
                    index = -1;
                }
                case RACE -> {
                    for (Lifecycle member : members) {
                        cleanup.run(() -> member.end(!member.isFinished()));
                    }
                }
                default -> {
                    for (int i = 0; i < members.length; i++) {
                        Lifecycle member = members[i];
                        if (running[i]) cleanup.run(() -> member.end(true));
                        running[i] = false;
                    }
                }
            }
            cleanup.finish();
        }

        @Override public boolean runsWhenDisabled() {
            for (Lifecycle member : members) if (!member.runsWhenDisabled()) return false;
            return true;
        }

        @Override public Interruption getInterruptionBehavior() {
            for (Lifecycle member : members) {
                if (member.getInterruptionBehavior() == Interruption.CANCEL_SELF) {
                    return Interruption.CANCEL_SELF;
                }
            }
            return Interruption.CANCEL_INCOMING;
        }
    }

    /**
     * a {@code when(...)}: as it starts it makes its check once and runs the side it picked,
     * or nothing when the check is false and there is no {@code otherwise}. It holds the
     * requirements of both sides.
     */
    private static final class Branch extends Lifecycle {
        private final Check check;
        private final Lifecycle yes;
        private final Lifecycle no;
        private final AutoRun run;
        private final Metadata metadata;
        private Lifecycle chosen;

        Branch(Check check, Lifecycle yes, Lifecycle no, AutoRun run, Metadata metadata) {
            this.check = check;
            this.yes = yes;
            this.no = no;
            this.run = run;
            this.metadata = metadata;
            addRequirements(yes.getRequirements());
            if (no != null) addRequirements(no.getRequirements());
            setName("when");
        }

        @Override public void initialize() {
            if (run.isOver()) {
                chosen = null;
                return;
            }
            chosen = check.test(run) ? yes : no;
            if (chosen != null) chosen.initialize();
        }
        @Override public void execute() { if (chosen != null) chosen.execute(); }
        @Override public boolean isFinished() { return chosen == null || chosen.isFinished(); }
        @Override public void end(boolean interrupted) {
            Lifecycle running = chosen;
            chosen = null;
            if (running != null) running.end(interrupted);
        }
        @Override public boolean runsWhenDisabled() { return metadata.runsWhenDisabled; }
        @Override public Interruption getInterruptionBehavior() {
            return metadata.interruptionBehavior;
        }
    }

    /**
     * a native step, run fresh as part of the auto's tree. It takes over from a recovery that
     * is the same command or shares a subsystem with it; when that recovery does not allow
     * interruption, the step does not run, the way the scheduler refuses a command.
     */
    private static class CommandLeaf extends Lifecycle {
        private final Lifecycle delegate;
        private final AutoRun run;
        private final boolean drives;
        // a step on a robot-loop run of a drivetrain with no subsystem: what it starts belongs
        // to the run around it.
        private final boolean marksStep;
        private boolean refused;
        CommandLeaf(Lifecycle delegate, AutoRun run, boolean drives) {
            this.delegate = delegate;
            this.run = run;
            this.drives = drives;
            marksStep = PRIVATE.get() == null && boundDriveOwner() instanceof UnscheduledDrive;
            addRequirements(delegate.getRequirements());
            setName(delegate.getName());
        }
        @Override public void initialize() {
            refused = false;
            if (run != null) {
                if (run.isOver()) {
                    refused = true;
                    return;
                }
                Lifecycle blocker = run.blocker(delegate);
                if (blocker != null) {
                    refused = true;
                    if (!com.tempo.internal.TempoConsole.quiet()) System.err.println(AutoRun.Claims.refused(delegate, blocker));
                    return;
                }
                run.claim(delegate);
                if (drives) run.driveCommandStarted();
            }
            if (!marksStep) {
                delegate.initialize();
                return;
            }
            com.tempo.internal.UnscheduledRuns.stepStarting();
            try {
                delegate.initialize();
            } finally {
                com.tempo.internal.UnscheduledRuns.stepStarted();
            }
        }
        @Override public void execute() { if (!refused) delegate.execute(); }
        @Override public boolean isFinished() { return refused || delegate.isFinished(); }
        @Override public void end(boolean interrupted) {
            if (!refused) delegate.end(interrupted);
            // a group still on the stack as its run ended may execute or end this step again
            if (run != null && run.isOver()) refused = true;
        }
        @Override public boolean runsWhenDisabled() { return delegate.runsWhenDisabled(); }
        @Override public Interruption getInterruptionBehavior() {
            return delegate.getInterruptionBehavior();
        }
    }

    /**
     * the command a Setlist hands out: each initialize compiles a fresh tree and a fresh
     * {@link AutoRun}. It starts the auto clock on its first loop and executes the run's
     * recoveries after the tree each loop. When the tree finishes with recoveries still
     * running, a root the v2 scheduler runs directly ends and schedules each as its own
     * {@link AutoRun.RecoveryTail}; the scheduler takes those up after its loop, before it
     * restores default commands. A root inside a larger command, a decorator included, runs
     * them to the end. V3 roots retain their requirements until recovery ends. Interrupting the
     * root ends its recoveries. The root carries the Setlist's name.
     */
    private static final class FreshRootCommand extends Lifecycle
            implements Warmable, com.tempo.internal.UnscheduledRuns.Run {
        private final Definition definition;
        private final Runnable dropWarmupCallback = this::dropWarmup;
        // the steps end() hands its cleanup, made with the root rather than as its first run
        // ends: a method reference links the first time it is made, which costs milliseconds of
        // a roboRIO loop.
        private final Runnable compileAheadStep = this::compileAhead;
        private final Runnable prebuildStep = this::prebuild;
        private WarmProgress lastWarmProgress = WarmProgress.NOT_WARMED;
        private Lifecycle current;
        private AutoRun run;
        private boolean currentDone;
        // the run ended on a failure; the root reports itself finished until it starts again.
        private boolean faulted;
        // from initialize to end, including inside a larger command.
        private boolean running;
        // how many runs have started, for an auto that asks whether the run it scheduled has
        // ended.
        private int starts;
        private List<RouteCommand> currentRouteCommands = List.of();
        private List<RouteStep> currentRouteSteps = List.of();
        // run by Tempo.update() rather than the scheduler: its groups are Tempo's own, it never
        // asks the scheduler about itself, and recoveries still running when the tree finishes
        // run to their end inside it.
        final boolean direct;
        FreshRootCommand(Definition definition) {
            this(definition, false);
        }
        // whether this root builds its routes' runtimes ahead of every run: a registered
        // auto's root, which lives as long as the registry.
        private boolean prebuilds;
        // the root whose warm-up this one takes over as it starts, or null: the root
        // pre-planning warms for the auto a command robot code made runs.
        private Supplier<FreshRootCommand> warmSource;
        // the chooser option running this root, or null: the scheduler running that option
        // counts as running this root directly.
        private ChooserOption option;
        // whether this run commands a drivetrain bound with no subsystem.
        private boolean drivesUnscheduled;
        // the root schedule() and chooser options run; a command made by hand is not.
        private boolean runsForItsAuto;
        // this run lost the drivetrain from inside its own tree, whose end waits for that call
        // to return: a v3 cancel of the command running the caller would never return to it.
        private boolean lost;
        FreshRootCommand(Definition definition, boolean direct) {
            this.definition = definition;
            this.direct = direct;
            setName(definition.name);
            addRequirements(definition.metadata.requirements.stream()
                .map(Object.class::cast).toList());
            // the tree is compiled here, so the first initialize never compiles on the loop.
            compileAhead();
        }
        /** take over what {@code source}'s root warmed when this root starts unwarmed. */
        FreshRootCommand warmFrom(Supplier<FreshRootCommand> source) {
            warmSource = source;
            return this;
        }
        /**
         * a root robot code made for an auto starts on the tree its auto's pre-planning warmed:
         * where this root holds no warm-up of its own and the warmed root, of the same kind and
         * not running, holds one, the two swap their compiled trees. Both trees come from the
         * same routes and hooks, so the warmed one runs here and the other is left to the
         * warmed root, which the start then drops as it drops every other warm-up. A warmed
         * root of the other kind, the one {@code Tempo.update()} runs under a root the scheduler
         * runs, keeps its tree, whose groups are its own, and hands each route's runtime and
         * build to the same route of this root's tree: both build a route from the same
         * occurrence.
         */
        private void adoptWarmed() {
            if (warmSource == null || PRIVATE.get() != null || current == null || warms()) {
                return;
            }
            FreshRootCommand source = warmSource.get();
            if (source == null || source == this || source.running
                    || source.scheduledHere() || source.current == null || !source.warms()) {
                return;
            }
            if (source.direct != direct) {
                // the source is this root's own auto, or the auto of the route a command
                // robot code made drives: the same routes in the same order
                List<RouteCommand> warmed = source.currentRouteCommands;
                if (warmed.size() != currentRouteCommands.size()) {
                    return;
                }
                for (int i = 0; i < warmed.size(); i++) {
                    currentRouteCommands.get(i).takeWarmup(warmed.get(i));
                }
                return;
            }
            Lifecycle tree = current;
            AutoRun treeRun = run;
            List<RouteCommand> routes = currentRouteCommands;
            List<RouteStep> steps = currentRouteSteps;
            current = source.current;
            run = source.run;
            currentRouteCommands = source.currentRouteCommands;
            currentRouteSteps = source.currentRouteSteps;
            source.current = tree;
            source.run = treeRun;
            source.currentRouteCommands = routes;
            source.currentRouteSteps = steps;
        }
        /** whether a route of the compiled tree holds a runtime or a build its warm-up began. */
        private boolean warms() {
            for (int i = 0; i < currentRouteCommands.size(); i++) {
                if (currentRouteCommands.get(i).holdsWarmup()) {
                    return true;
                }
            }
            return false;
        }
        /**
         * compile the tree the next initialize adopts, where it can be compiled now. A tree
         * that cannot, such as a WPILib group on a host whose scheduler cannot be made, is
         * compiled by the next warm-up or initialize, which reports the failure.
         */
        private void compileAhead() {
            try {
                compileFresh();
            } catch (RuntimeException | LinkageError notNow) {
                current = null;
                run = null;
                currentRouteCommands = List.of();
                currentRouteSteps = List.of();
            }
        }
        /**
         * build the runtimes of the next run's routes on the background helper, with no plans,
         * and again after every run: a registered auto's root, so a start nobody warmed adopts
         * them. A private root, such as the warm-up's throwaway, builds nothing ahead.
         */
        void prebuild() {
            if (PRIVATE.get() != null) {
                return;
            }
            prebuilds = true;
            if (running || scheduledHere()) {
                return;
            }
            if (current == null) {
                compileAhead();
            }
            for (int i = 0; i < currentRouteCommands.size(); i++) {
                currentRouteCommands.get(i).prebuild();
            }
        }
        /**
         * Compile this occurrence while disabled and build its route runtimes and
         * first plans. initialize() adopts the tree; end() discards it so the next
         * occurrence compiles a fresh one. Every possible first route, including
         * both sides of a branch, plans ahead. Ignored while the root runs,
         * directly or inside a larger command.
         */
        @Override public void warmup() {
            if (running || scheduledHere()) {
                return;
            }
            com.tempo.internal.LoopPriority.checkOnce();
            WarmSelection.warming(this, dropWarmupCallback);
            com.tempo.internal.LiveConfig.poll(clock().getAsDouble());
            warmupHere();
            RouteLog.prePlan(getName(), this);
        }
        /** {@link #warmup()} without counting as a command robot code warms. */
        void warmupHere() {
            if (running || scheduledHere()) {
                return;
            }
            if (current == null) {
                compileFresh();
            }
            for (int i = 0; i < currentRouteCommands.size(); i++) {
                currentRouteCommands.get(i).warmupHere();
            }
        }
        /**
         * how the pre-planning of every route in the compiled run stands, summed; ready once
         * the run is compiled and every route's is.
         */
        @Override public WarmProgress warmProgress() {
            if (running || current == null) {
                return WarmProgress.NOT_WARMED;
            }
            int landed = 0;
            int asked = 0;
            boolean ready = true;
            for (int i = 0; i < currentRouteCommands.size(); i++) {
                WarmProgress progress = currentRouteCommands.get(i).warmProgress();
                landed += progress.plansLanded();
                asked += progress.plansAsked();
                ready &= progress.ready();
            }
            lastWarmProgress = WarmProgress.reuse(lastWarmProgress, landed, asked, ready);
            return lastWarmProgress;
        }
        /**
         * drop every runtime and plan the warm-up built, unless the root runs. The compiled
         * tree has not run, so the next run adopts it and its initialize compiles nothing.
         */
        void dropWarmup() {
            if (running || scheduledHere()) {
                return;
            }
            CommandCleanup cleanup = new CommandCleanup();
            for (RouteCommand route : currentRouteCommands) {
                cleanup.run(route::discardUpcoming);
            }
            cleanup.finish();
        }
        private void compileFresh() {
            run = new AutoRun();
            run.autoName(definition.name);
            CompileContext context = new CompileContext(run, definition.firstCandidates, direct);
            current = definition.root.compile(context);
            currentRouteCommands = List.copyOf(context.tempoCommands);
            currentRouteSteps = List.copyOf(context.routeSteps);
        }
        @Override public void initialize() {
            // a start of this root's own ends the run a chooser option holds
            if (option != null) option.giveUp();
            begin();
        }
        /** start a run, for the scheduler or for the chooser option now holding this root. */
        private void begin() {
            adoptWarmed();
            // the plans other autos make ahead stop as this one starts; a private root, the
            // warm-up's throwaway, leaves the robot's plans alone. It runs on the warm-up
            // thread, so the once-only priority check is left for the robot loop.
            if (PRIVATE.get() == null) {
                com.tempo.internal.LoopPriority.checkOnce();
                WarmSelection.starting(this);
            }
            if (current == null) {
                compileFresh();
            }
            if (!claimDrive()) {
                faulted = true;
                return;
            }
            running = true;
            starts++;
            currentDone = false;
            faulted = false;
            // the run has started: every build a warm-up left in flight is now one a loop
            // will wait for.
            currentRouteCommands.forEach(RouteCommand::hurryBuild);
            try {
                current.initialize();
            } catch (RuntimeException | LinkageError failure) {
                fault(failure);
                return;
            }
            // hurrying a build stops its plan requests. A route the run has yet to reach asks
            // for its plans again while the routes before it drive.
            plansAhead.clear();
            plansAheadLoops = 0;
            if (PRIVATE.get() == null) {
                for (int i = 0; i < currentRouteCommands.size(); i++) {
                    RouteCommand route = currentRouteCommands.get(i);
                    if (route.plansDueAhead()) plansAhead.add(route);
                }
            }
        }
        /**
         * on a drivetrain bound with no subsystem, end the runs this one would overlap. False
         * where ending one started a newer run, which this one leaves the drivetrain to.
         */
        private boolean claimDrive() {
            if (PRIVATE.get() != null) return true;
            Object drive = boundDriveOwner();
            if (!(drive instanceof UnscheduledDrive) || !(direct || runsForItsAuto)) return true;
            if (!direct && com.tempo.internal.UnscheduledRuns.insideARun()
                    && !port().isScheduled(option != null ? option : this)) {
                return true;
            }
            drivesUnscheduled = definition.metadata.requirements.contains(drive);
            return com.tempo.internal.UnscheduledRuns.starting(this, true);
        }
        @Override public boolean onUpdateLoop() { return direct; }
        @Override public boolean drives() { return drivesUnscheduled; }
        @Override public boolean holdsDriveRequirement() { return drivesUnscheduled; }
        @Override public Object auto() { return definition; }
        /**
         * another run takes the drivetrain. A run the scheduler or {@code Tempo.update()} runs
         * is cancelled, and one its chooser option holds lets go as that option does.
         */
        @Override public void endForAnother() {
            if (!running) return;
            if (direct) {
                DirectRuns.cancel(this);
            } else if (option != null) {
                option.letGo();
            } else if (port().runsCaller(this)) {
                lose();
            } else {
                port().cancel(this);
            }
        }
        /** this run is over, and ends as interrupted once its tree's call has returned. */
        private void lose() {
            faulted = true;
            lost = true;
            if (run != null) run.markOver();
        }
        // the routes of the run that have yet to start and whose plans the warm-up had not
        // asked for as the run started, and the loops since they were last asked for.
        private final ArrayList<RouteCommand> plansAhead = new ArrayList<>();
        private int plansAheadLoops;
        /** how many loops pass between two asks for the plans of the routes ahead: 100 ms. */
        private static final int PLANS_AHEAD_EVERY = 5;
        /** ask for the plans of the routes ahead, and forget those with none left to ask. */
        private void planAhead() {
            if (++plansAheadLoops < PLANS_AHEAD_EVERY) return;
            plansAheadLoops = 0;
            for (int i = plansAhead.size() - 1; i >= 0; i--) {
                if (!plansAhead.get(i).planAheadOfStart()) plansAhead.remove(i);
            }
        }
        /**
         * end this run because {@code failure} left its tree: a hook threw, a factory made a
         * command the auto does not hold the subsystems for, or anything else the tree runs
         * failed. The whole auto ends as interrupted, with its routes, steps, recoveries and
         * {@code finallyDo} actions, the drivetrain is sent zero, and one console line says
         * what failed. The root then reports itself finished, so whatever runs it, the
         * scheduler or {@code Tempo.update()}, ends it and releases what it requires, and the
         * failure stops here instead of reaching the robot loop. A private root, the warm-up's
         * throwaway, leaves the failure to its caller. Every binding ends an auto this way:
         * {@code tests/fixtures/api/runnableAcceptance.json}, {@code autoFailure}.
         */
        private void fault(Throwable failure) {
            if (PRIVATE.get() != null) {
                if (failure instanceof RuntimeException runtime) throw runtime;
                throw (Error) failure;
            }
            try {
                endRun(true);
            } catch (RuntimeException | LinkageError cleanup) {
                if (cleanup != failure) failure.addSuppressed(cleanup);
            }
            boolean stopped = stopDrivetrain(failure);
            faulted = true;
            com.tempo.internal.TempoConsole.fatal(
                faultLine(definition.name, failure, stopped));
        }
        /** the recovery tail seam: whether the tree finished with recoveries still running. */
        boolean treeDoneForTesting() { return currentDone; }
        @Override public void execute() {
            // a hook can end this root from inside the tree's loop; what this loop runs stays
            // the run it started with.
            AutoRun loopRun = run;
            Lifecycle tree = current;
            if (faulted || loopRun == null || tree == null) {
                return;
            }
            try {
                if (Double.isNaN(loopRun.startS())) loopRun.markStart(clock().getAsDouble());
                if (!currentDone) {
                    tree.execute();
                }
                if (run == loopRun) {
                    loopRun.execute();
                }
                if (!plansAhead.isEmpty() && run == loopRun) planAhead();
            } catch (RuntimeException | LinkageError failure) {
                fault(failure);
            }
        }
        @Override public boolean isFinished() {
            if (faulted) {
                return true;
            }
            if (current == null) {
                return false;
            }
            try {
                if (!currentDone && current.isFinished()) {
                    // the tree is done; recoveries it started may still be running.
                    currentDone = true;
                    current.end(false);
                }
            } catch (RuntimeException | LinkageError failure) {
                fault(failure);
                return true;
            }
            return currentDone && (run.idle() || scheduledHere());
        }
        /**
         * end the run. A failure as it ends, such as a {@code finallyDo} action that throws,
         * is said on the console and stops here: everything else the end releases has been
         * released.
         */
        @Override public void end(boolean interrupted) {
            boolean endsInterrupted = interrupted || lost;
            lost = false;
            try {
                endRun(endsInterrupted);
            } catch (RuntimeException | LinkageError failure) {
                if (PRIVATE.get() != null) throw failure;
                boolean stopped = stopDrivetrain(failure);
                com.tempo.internal.TempoConsole.fatal(
                    faultLine(definition.name, failure, stopped));
            }
        }
        private void endRun(boolean interrupted) {
            // a root that is not running ends nothing: its tree is the next run's, and only
            // what its warm-up built is dropped.
            if (!running) {
                CommandCleanup cleanup = new CommandCleanup();
                for (RouteCommand route : currentRouteCommands) {
                    cleanup.run(route::discardUpcoming);
                }
                cleanup.finish();
                return;
            }
            CommandCleanup cleanup = new CommandCleanup();
            Lifecycle tree = current;
            AutoRun recoveries = run;
            // a run that finishes hands its recoveries on, and their steps go on in this run
            if (interrupted && recoveries != null) recoveries.markOver();
            if (tree != null && !currentDone) {
                cleanup.run(() -> tree.end(interrupted));
            }
            if (recoveries != null && !recoveries.idle()) {
                if (interrupted) {
                    cleanup.run(recoveries::end);
                } else {
                    for (Lifecycle tail : recoveries.handOff()) {
                        cleanup.run(() -> port().schedule(tail));
                    }
                }
            }
            for (Runnable action : definition.finallyActions) {
                cleanup.run(action);
            }
            // routes that never ran still hold the runtimes built for them ahead of time.
            for (RouteCommand route : currentRouteCommands) {
                cleanup.run(route::discardUpcoming);
            }
            current = null;
            run = null;
            currentDone = false;
            running = false;
            com.tempo.internal.UnscheduledRuns.ended(this);
            plansAhead.clear();
            currentRouteCommands = List.of();
            currentRouteSteps = List.of();
            // the next run's tree is compiled now, so its initialize never compiles on the loop.
            cleanup.run(compileAheadStep);
            if (prebuilds && (!com.tempo.Tempo.isReady()
                    || com.tempo.Tempo.config().warmWhileDisabled())) {
                cleanup.run(prebuildStep);
            }
            cleanup.finish();
        }
        /**
         * whether the scheduler runs this root directly, itself or through its chooser option;
         * never for a root Tempo.update() runs.
         */
        private boolean scheduledHere() {
            return !direct && Frameworks.get().supportsRecoveryTails()
                && port().isScheduled(option != null ? option : this);
        }
        @Override public boolean runsWhenDisabled() { return definition.metadata.runsWhenDisabled; }
        @Override public Interruption getInterruptionBehavior() {
            return definition.metadata.interruptionBehavior;
        }
    }

    /**
     * the command a team's own chooser lists for one auto. Making it freezes nothing, so a route
     * can still be written after it is listed: its name is the auto's, and the auto freezes as
     * its requirements, whether it runs disabled or its interruption behavior is first read,
     * which happens as it is scheduled or composed. It runs the root {@link #schedule()} runs,
     * so it starts on what pre-planning warmed, and the scheduler running it counts as running
     * that root directly. Its warm-up and progress are the auto's, so a dashboard can show
     * whether the selected option is ready.
     *
     * <p>An auto that cannot freeze throws nothing out of the scheduler: its line prints once
     * for the failure, the drivetrain is sent zero, and the command requires nothing and
     * finishes at once. The next schedule tries the freeze again. The v2 scheduler
     * reads a command's requirements once more after its end, to release them, so the failed
     * answer stands for {@link #FAILED_ANSWER_S} past that end on the robot clock: a root found
     * in that read would release subsystems this run never held.
     *
     * <p>A root has one run at a time. Whatever else starts it takes it from the option holding
     * it: an option the scheduler runs is cancelled, and one inside a larger command ends its
     * root as interrupted where it stands and reports finished, so that command goes on. A
     * cancel made inside the v2 scheduler's loop lands at the loop's end, so an option reaching
     * a root the scheduler still runs waits for that one run to end and then starts it. Where
     * anything else has started the root by then, the option finishes without starting it. A
     * calibration keeps one run across its owners itself.
     */
    private static final class ChooserOption extends Lifecycle
            implements Warmable, com.tempo.internal.UnscheduledRuns.Run {
        /** how long a failed freeze keeps answering after its run ends: half a robot loop. */
        private static final double FAILED_ANSWER_S = 0.01;
        private static final String COMPOSED_UNFROZEN = "[Tempo] the command around this auto was"
            + " made before the auto could freeze, so it does not hold the auto's subsystems;"
            + " make it once the auto is complete";

        private final com.tempo.Auto auto;
        private final Supplier<Lifecycle> source;
        // the root pre-planning warmed for this auto, read without freezing it; null for none.
        private final Supplier<FreshRootCommand> warmedRoot;
        // the root once the auto has frozen, and the requirements read from it.
        private Lifecycle root;
        private Set<Object> rootRequirements = Set.of();
        // why the auto could not freeze, and when that answer was last given.
        private Throwable failure;
        private double failedAtS;
        // from the initialize of a run that could not start to its end.
        private boolean failedRun;
        // the root this command is running.
        private Lifecycle running;
        // the root this command starts once the scheduler's cancel of it has landed, and how
        // many runs that root had started when the cancel was asked for.
        private FreshRootCommand waiting;
        private int waitingStarts;
        // the requirements last answered, which whatever runs this command holds.
        private Set<Object> answered;
        // the failure the console has printed for this option.
        private String reported;

        ChooserOption(String name, com.tempo.Auto auto, Supplier<Lifecycle> source,
                Supplier<FreshRootCommand> warmedRoot) {
            this.auto = auto;
            this.source = source;
            this.warmedRoot = warmedRoot;
            setName(name);
        }

        @Override public boolean requirementsReadLate() { return true; }

        @Override public void warmup() {
            try {
                auto.warmup();
            } catch (RuntimeException | LinkageError unfrozen) {
                // an auto that cannot freeze says why as it is scheduled
            }
        }

        @Override public WarmProgress warmProgress() {
            FreshRootCommand warmed = warmedRoot.get();
            return warmed == null ? WarmProgress.NOT_WARMED : warmed.warmProgress();
        }

        /** the auto's root, freezing the auto; null where it cannot freeze. */
        private Lifecycle resolved() {
            if (root != null) {
                return root;
            }
            if (failure != null
                    && (failedRun || clock().getAsDouble() - failedAtS < FAILED_ANSWER_S)) {
                return null;
            }
            try {
                Lifecycle made = source.get();
                rootRequirements = made.getRequirements();
                root = made;
                failure = null;
                return made;
            } catch (RuntimeException | LinkageError unfrozen) {
                failure = unfrozen;
                failedAtS = clock().getAsDouble();
                return null;
            }
        }

        @Override public Set<Object> getRequirements() {
            answered = resolved() == null ? Set.of() : rootRequirements;
            return answered;
        }

        // an auto that cannot freeze runs disabled too, so its run starts, says why and ends
        @Override public boolean runsWhenDisabled() {
            Lifecycle known = resolved();
            return known == null || known.runsWhenDisabled();
        }

        @Override public Interruption getInterruptionBehavior() {
            Lifecycle known = resolved();
            return known == null ? Interruption.CANCEL_SELF : known.getInterruptionBehavior();
        }

        @Override public void initialize() {
            Lifecycle known = resolved();
            if (known == null) {
                refuse(failure);
                return;
            }
            // a group composed while the auto could not freeze holds none of its subsystems
            if (answered != null && !answered.containsAll(rootRequirements)) {
                refuse(new IllegalStateException(COMPOSED_UNFROZEN));
                return;
            }
            reported = null;
            take(known);
        }

        /** run {@code known}, once whatever else runs it has ended. */
        private void take(Lifecycle known) {
            FreshRootCommand fresh = known instanceof FreshRootCommand made ? made : null;
            if (fresh != null) {
                if (fresh.option == this) {
                    dropRoot();
                } else if (fresh.option != null) {
                    fresh.option.giveUp();
                }
                if (port().isScheduled(fresh) && !port().runsCaller(fresh)) port().cancel(fresh);
                if (fresh.running || port().isScheduled(fresh)) {
                    waiting = fresh;
                    waitingStarts = fresh.starts;
                    if (boundDriveOwner() instanceof UnscheduledDrive) {
                        com.tempo.internal.UnscheduledRuns.waiting(this);
                    }
                    return;
                }
                fresh.option = this;
            }
            running = known;
            try {
                if (fresh != null) fresh.begin();
                else known.initialize();
            } catch (RuntimeException | LinkageError failed) {
                running = null;
                release(known);
                refuse(failed);
            }
        }

        private void release(Lifecycle known) {
            if (known instanceof FreshRootCommand fresh && fresh.option == this) {
                fresh.option = null;
            }
        }

        // what this option is while it waits for a root, listed so that a run on the other
        // loop that starts meanwhile voids the wait.
        @Override public boolean onUpdateLoop() { return false; }
        @Override public boolean drives() { return waiting != null && waiting.drives(); }
        @Override public boolean holdsDriveRequirement() { return drives(); }
        @Override public Object auto() { return waiting == null ? this : waiting.definition; }
        @Override public void endForAnother() { stopWaiting(); }

        private void stopWaiting() {
            waiting = null;
            com.tempo.internal.UnscheduledRuns.ended(this);
        }

        /**
         * another run is taking this option's root: the scheduler's own run of this option is
         * cancelled, and a run inside a larger command ends here.
         */
        void letGo() {
            if (port().runsCaller(this)) {
                if (running instanceof FreshRootCommand fresh) fresh.lose();
            } else if (port().isScheduled(this)) {
                port().cancel(this);
            } else {
                dropRoot();
            }
        }

        /**
         * {@link #letGo()}, with the root free on return even where the cancel has to wait,
         * unless the caller runs inside this command and the root ends as that call returns.
         */
        void giveUp() {
            letGo();
            if (!port().runsCaller(this)) dropRoot();
        }

        /** end the root as interrupted and report finished, so what holds this goes on. */
        private void dropRoot() {
            Lifecycle held = running;
            if (held == null) return;
            running = null;
            Throwable failed = ended(held, true);
            if (failed != null) report(failed);
        }

        /** end {@code root} and let go of it; returns what its end threw, or null. */
        private Throwable ended(Lifecycle root, boolean interrupted) {
            try {
                root.end(interrupted);
                return null;
            } catch (RuntimeException | LinkageError failed) {
                return failed;
            } finally {
                release(root);
            }
        }

        /** end this run before it starts: say why once, and send the drivetrain zero. */
        private void refuse(Throwable why) {
            failure = why;
            failedRun = true;
            report(why);
        }

        private void report(Throwable why) {
            boolean stopped = stopDrivetrain(why);
            String said = why.toString();
            if (!said.equals(reported)) {
                reported = said;
                com.tempo.internal.TempoConsole.fatal(faultLine(getName(), why, stopped));
            }
        }

        /** a root that threw from its loop ends here; a Setlist's root contains its own. */
        private void abandon(Lifecycle root, Throwable failed) {
            running = null;
            Throwable cleanup = ended(root, true);
            if (cleanup != null && cleanup != failed) failed.addSuppressed(cleanup);
            refuse(failed);
        }

        @Override public void execute() {
            FreshRootCommand due = waiting;
            if (due != null) {
                if (due.starts != waitingStarts) {
                    stopWaiting();
                } else if (!due.running && !port().isScheduled(due)) {
                    stopWaiting();
                    take(due);
                }
                return;
            }
            Lifecycle root = running;
            if (root == null) return;
            try {
                root.execute();
            } catch (RuntimeException | LinkageError failed) {
                abandon(root, failed);
            }
        }

        @Override public boolean isFinished() {
            if (waiting != null) return false;
            Lifecycle root = running;
            if (root == null) return true;
            try {
                return root.isFinished();
            } catch (RuntimeException | LinkageError failed) {
                abandon(root, failed);
                return true;
            }
        }

        @Override public void end(boolean interrupted) {
            if (waiting != null) stopWaiting();
            Lifecycle ending = running;
            running = null;
            if (ending == null) {
                if (failedRun) {
                    failedRun = false;
                    failedAtS = clock().getAsDouble();
                }
                return;
            }
            Throwable failed = ended(ending, interrupted);
            if (failed != null) report(failed);
        }
    }

    /**
     * send zero through the bound drivetrain, after a run that ended on {@code failure}:
     * whatever failed, a step that drove the drivetrain itself included, no speed it commanded
     * stays behind. Returns whether zero was sent; false where no drivetrain is bound or the
     * call threw, which joins {@code failure} as suppressed.
     */
    private static boolean stopDrivetrain(Throwable failure) {
        Bindings bound;
        synchronized (Setlist.class) {
            bound = bindings;
        }
        if (bound == null) {
            return false;
        }
        try {
            bound.velocityRunner().accept(new ChassisSpeeds());
            return true;
        } catch (RuntimeException | LinkageError cleanup) {
            if (cleanup != failure) failure.addSuppressed(cleanup);
            return false;
        }
    }

    // tests/fixtures/api/runnableAcceptance.json, autoFailure
    static final String AUTO_ENDED = "[Tempo] the auto \"{auto}\" ended: {why}. The drivetrain"
        + " is stopped and the rest of the auto does not run";
    static final String AUTO_ENDED_NO_DRIVETRAIN = "[Tempo] the auto \"{auto}\" ended: {why}."
        + " The rest of the auto does not run";
    static final String HOOK_THREW = "its hook '{hook}' threw {error}";
    static final String THREW = "it threw {error}";

    /**
     * the console line for an auto that ended on {@code failure}. One of Tempo's own refusals
     * already says what to write instead and is quoted as it is; anything else is named with
     * the hook that threw it, where a hook did, and its stack trace follows. {@code stopped}
     * is whether the drivetrain was sent zero.
     */
    static String faultLine(String auto, Throwable failure, boolean stopped) {
        String message = failure.getMessage();
        String line = stopped ? AUTO_ENDED : AUTO_ENDED_NO_DRIVETRAIN;
        String why;
        if (message != null && message.startsWith("[Tempo] ")) {
            why = message.substring("[Tempo] ".length());
            return line.replace("{auto}", auto).replace("{why}", why);
        }
        String hook = Lifecycle.failedHook(failure);
        why = (hook == null ? THREW : HOOK_THREW.replace("{hook}", hook))
            .replace("{error}", failure.toString());
        java.io.StringWriter trace = new java.io.StringWriter();
        failure.printStackTrace(new java.io.PrintWriter(trace, true));
        return line.replace("{auto}", auto).replace("{why}", why)
            + System.lineSeparator() + trace.toString().stripTrailing();
    }

    /**
     * a command that runs {@code actions} in order as it ends, however it ends, after the
     * command it wraps: a Setlist's {@code finallyDo} actions.
     */
    private static final class Finally extends Lifecycle {
        private final Lifecycle inner;
        private final List<Runnable> actions;

        static Lifecycle wrap(Lifecycle inner, List<Runnable> actions) {
            return actions.isEmpty() ? inner : new Finally(inner, actions);
        }

        private Finally(Lifecycle inner, List<Runnable> actions) {
            this.inner = inner;
            this.actions = actions;
            addRequirements(inner.getRequirements());
            setName(inner.getName());
        }

        // whether this start has yet to run its actions: they run once however often it ends.
        private boolean due;

        @Override public void initialize() {
            due = true;
            inner.initialize();
        }

        /**
         * run the actions for a start the group around this one never made: a route linked
         * into this nested Setlist failed as the route before it started it.
         */
        void abandon() {
            due = false;
            CommandCleanup cleanup = new CommandCleanup();
            for (Runnable action : actions) cleanup.run(action);
            cleanup.finish();
        }
        @Override public void execute() { inner.execute(); }
        @Override public boolean isFinished() { return inner.isFinished(); }
        @Override public void end(boolean interrupted) {
            if (!due) return;
            due = false;
            CommandCleanup cleanup = new CommandCleanup();
            cleanup.run(() -> inner.end(interrupted));
            for (Runnable action : actions) cleanup.run(action);
            cleanup.finish();
        }
        @Override public boolean runsWhenDisabled() { return inner.runsWhenDisabled(); }
        @Override public Interruption getInterruptionBehavior() {
            return inner.getInterruptionBehavior();
        }
    }

    // tests/fixtures/api/commandWorkflow.json, messages.hookDrives
    static final String HOOK_DRIVES = "[Tempo] the Setlist given to {hook} drives ({what}); a"
        + " hook runs while its route drives and cannot drive itself. Give it a Setlist with no"
        + " drive, or make the Setlist its own step with .then(...)";

    /**
     * a drive-free Setlist run as a hook of a route, in place of a command: each time it starts
     * it compiles a fresh tree of the Setlist's steps, with Tempo's own groups, and runs it to
     * its end, its {@code matchTime} checks counting from the start of the auto that runs it; its {@code finallyDo} actions run as it ends. It requires
     * what the Setlist's steps require. It freezes the Setlist as its route freezes and refuses
     * one with a drive, or a step that requires the drivetrain, since the route drives.
     */
    static final class SetlistHook extends NativeHooks.Native
            implements NativeHooks.FreezeHook, AutoRun.Bound {
        private final String hook;
        private final Setlist setlist;
        private Definition definition;
        private AutoRun boundRun;
        private AutoRun run;
        private Lifecycle tree;

        SetlistHook(String hook, Setlist setlist) {
            this.hook = hook;
            this.setlist = Objects.requireNonNull(setlist, RunCommands.RUN_MISSING);
            setName(setlist.name);
        }

        @Override public Object source() { return setlist; }

        @Override public void prepareAtFreeze() {
            // the Setlist's own freeze, which a step ahead of a pick may have dropped since this
            // hook last read it (FreezeAhead)
            Definition frozen = setlist.freeze();
            // authoring only adds steps, so a Setlist frozen again requires what it did before
            if (frozen == definition) return;
            Object drive = requireBindings().driveRequirement();
            String what = drivingStep(frozen.root, drive);
            if (what != null) {
                throw new IllegalArgumentException(
                    HOOK_DRIVES.replace("{hook}", hook).replace("{what}", what));
            }
            definition = frozen;
            for (Object requirement : frozen.metadata.requirements) {
                addRequirements((Object) requirement);
            }
        }

        @Override public void bindRun(AutoRun run) { boundRun = run; }

        @Override public void initialize() {
            prepareAtFreeze();
            // the hook claimed its subsystems as it started; its steps keep their claims among
            // themselves, and read the clock of the auto that started it.
            run = new AutoRun();
            double autoStart = boundRun == null ? Double.NaN : boundRun.startS();
            run.markStart(Double.isNaN(autoStart) ? clock().getAsDouble() : autoStart);
            CompileContext context = new CompileContext(run, Set.of(), true);
            tree = Finally.wrap(definition.root.compile(context), definition.finallyActions);
            tree.initialize();
        }
        @Override public void execute() { if (tree != null) tree.execute(); }
        @Override public boolean isFinished() { return tree == null || tree.isFinished(); }
        @Override public void end(boolean interrupted) {
            Lifecycle running = tree;
            tree = null;
            boundRun = null;
            if (running != null) running.end(interrupted);
        }
    }

    /**
     * the first step of {@code node} that drives, described for {@link #HOOK_DRIVES}, or null
     * when none does.
     */
    private static String drivingStep(Node node, Object drive) {
        String[] found = new String[1];
        visitLeaves(node, leaf -> {
            if (found[0] != null) return;
            if (leaf instanceof ComposerNode route) {
                found[0] = "a drive of " + routeName(route.occurrence().routeSection());
            } else if (leaf instanceof NativeCommandNode step
                    && step.command().getRequirements().contains(drive)) {
                found[0] = "the step '" + step.command().getName() + "' requires the drivetrain";
            }
        });
        return found[0];
    }

    /**
     * a fixed wait for a run started without the scheduler, on the clock every route of the
     * run reads.
     */
    private static final class PrivateWait extends Lifecycle {
        private final double seconds;
        private double startS;

        PrivateWait(double seconds) {
            this.seconds = seconds;
            setName("wait");
        }

        @Override public void initialize() { startS = clock().getAsDouble(); }
        @Override public boolean isFinished() { return clock().getAsDouble() - startS >= seconds; }
        @Override public boolean runsWhenDisabled() { return true; }
    }

    private static final class CompileContext {
        final AutoRun run;
        // the routes that may be the first of their run to start.
        final Set<Node> firstCandidates;
        // compiled for a run started without the scheduler (start()).
        final boolean direct;
        final AuthoredAllianceFrame allianceFrame = new AuthoredAllianceFrame();
        final List<RouteCommand> tempoCommands = new ArrayList<>();
        final List<RouteStep> routeSteps = new ArrayList<>();
        // the route step a compiled sequence or nested Setlist starts on, and the one it ends
        // on: a sequence starts its first member as it starts and ends as its last member ends,
        // so a route before or after it links to that member as to a route beside it
        private final Map<Lifecycle, RouteStep> startsOn = new IdentityHashMap<>();
        private final Map<Lifecycle, RouteStep> endsOn = new IdentityHashMap<>();
        // the finallyDo scopes a compiled step's first route starts inside, outermost first
        private final Map<Lifecycle, List<Finally>> startScopes = new IdentityHashMap<>();

        List<Finally> startScopes(Lifecycle compiled) {
            return startScopes.getOrDefault(compiled, List.of());
        }

        CompileContext(AutoRun run, Set<Node> firstCandidates) {
            this(run, firstCandidates, false);
        }

        CompileContext(AutoRun run, Set<Node> firstCandidates, boolean direct) {
            this.run = run;
            this.firstCandidates = firstCandidates;
            this.direct = direct;
        }

        void startsOn(Lifecycle compiled, RouteStep step) {
            if (step != null) startsOn.put(compiled, step);
        }

        void endsOn(Lifecycle compiled, RouteStep step) {
            if (step != null) endsOn.put(compiled, step);
        }

        /** the route step {@code compiled} starts on as it starts, or null. */
        RouteStep firstRoute(Lifecycle compiled) {
            return compiled instanceof RouteStep step ? step : startsOn.get(compiled);
        }

        /** the route step {@code compiled} ends on as it ends, or null. */
        RouteStep lastRoute(Lifecycle compiled) {
            return compiled instanceof RouteStep step ? step : endsOn.get(compiled);
        }

        /**
         * whether groups compile to {@link PrivateGroup}: a private Setlist's, and a run started
         * without the scheduler, whose groups the scheduler never sees.
         */
        boolean ownGroups() {
            return direct || PRIVATE.get() != null || ownGroupsForTesting;
        }

        void addPath(Alliance origin) { allianceFrame.addPath(origin); }

        Alliance allianceFallback() { return allianceFrame.fallback(); }
    }

    private record Definition(String name, Node root, Metadata metadata,
        Set<Node> firstCandidates, List<Runnable> finallyActions) {}

    @SafeVarargs
    private static <T> Set<T> identitySet(T... values) {
        Set<T> result = Collections.newSetFromMap(new IdentityHashMap<>());
        Collections.addAll(result, values);
        return result;
    }

    private static synchronized Bindings requireBindings() {
        Private own = PRIVATE.get();
        if (own != null) {
            return own.bindings();
        }
        if (bindings == null) {
            throw new IllegalStateException(UNCONFIGURED);
        }
        return bindings;
    }

    /** the drivetrain requirement this thread's Setlists bind, or null when none is bound. */
    private static synchronized Object boundDriveOwner() {
        Private own = PRIVATE.get();
        if (own != null) {
            return own.bindings().driveRequirement();
        }
        return bindings != null ? bindings.driveRequirement() : null;
    }

    /** the robot clock this thread's Setlists read. */
    private static DoubleSupplier clock() {
        Private own = PRIVATE.get();
        return own != null ? own.clock() : clock;
    }

    /** the scheduler this thread's Setlists hand recovery tails to and ask about roots. */
    private static SchedulerPort port() {
        Private own = PRIVATE.get();
        return own != null ? own.port() : schedulerPort;
    }

    /**
     * a drivetrain, clock and scheduler of its own for a Setlist built and run on one thread,
     * with the alliance its routes resolve their frame against and the gains they keep to: the
     * warm-up's throwaway Setlist, which reaches none of the robot's callbacks or state. Its
     * routes publish no telemetry and print no route lines.
     */
    record Private(Bindings bindings, DoubleSupplier clock, SchedulerPort port,
        Supplier<Alliance> alliance, Supplier<com.tempo.FollowerGains> gains) {}

    /**
     * run {@code body} on this thread with {@code own} in place of the robot's drivetrain,
     * clock and scheduler: every Setlist it freezes, compiles and runs uses them.
     */
    static void runPrivately(Private own, Runnable body) {
        Private outer = PRIVATE.get();
        PRIVATE.set(Objects.requireNonNull(own, "own"));
        try {
            body.run();
        } finally {
            if (outer == null) {
                PRIVATE.remove();
            } else {
                PRIVATE.set(outer);
            }
        }
    }

    /**
     * clear the drivetrain binding, the registered autos and every test override; for unit tests.
     *
     */
    public static synchronized void resetForTesting() {
        DirectRuns.resetForTesting();
        com.tempo.internal.AutoRegistry.resetForTesting();
        com.tempo.internal.UnscheduledRuns.resetForTesting();
        ownGroupsForTesting = false;
        WarmSelection.resetForTesting();
        bindings = null;
        scheduler = command -> Frameworks.get().schedule(command);
        clock = ROBOT_CLOCK;
        schedulerPort = SchedulerPort.REAL;
    }

    /** the scheduler recovery tails go to and every auto asks whether it runs directly. */
    static synchronized void setSchedulerPortForTesting(SchedulerPort port) {
        schedulerPort = Objects.requireNonNull(port, "port");
    }

    /**
     * route the commands Tempo schedules to {@code testScheduler}; for unit tests.
     *
     * @param testScheduler receives each command Tempo would schedule
     */
    public static synchronized void setSchedulerForTesting(Consumer<Lifecycle> testScheduler) {
        scheduler = Objects.requireNonNull(testScheduler, "testScheduler");
    }

    /** the robot clock every root and route reads, in seconds. */
    static synchronized void setClockForTesting(DoubleSupplier testClock) {
        clock = Objects.requireNonNull(testClock, "testClock");
    }

    /** read the robot clock a robot reads again, after {@link #setClockForTesting}. */
    static synchronized void useRobotClockForTesting() {
        clock = ROBOT_CLOCK;
    }

    void freezeForTesting() { freeze(); }
    boolean isFrozenForTesting() {
        return authorState.lifecycle == FreezeTransaction.FROZEN;
    }

    /** whether the root {@code start()} runs ({@code direct}) or schedules has been made. */
    boolean rootMadeForTesting(boolean direct) {
        return (direct ? directRoot : scheduledRoot) != null;
    }

    /** whether that root builds its routes' runtimes ahead of every run. */
    boolean rootPrebuildsForTesting(boolean direct) {
        FreshRootCommand root = direct ? directRoot : scheduledRoot;
        return root != null && root.prebuilds;
    }
    Lifecycle freshCommandForTesting() { return new FreshRootCommand(freeze()); }
    static Lifecycle freshLeafForTesting(Lifecycle command) { return new CommandLeaf(command, null, false); }
    List<RouteCommand> compiledComposersForTesting() {
        Definition frozen = freeze();
        CompileContext context = new CompileContext(new AutoRun(), frozen.firstCandidates);
        visitRoutes(frozen.root, route -> route.compile(context));
        return List.copyOf(context.tempoCommands);
    }

    /**
     * one run's leaves in compile order, sharing its {@link AutoRun}: {@code steps} holds
     * every route and native step, {@code routes} the route steps alone.
     */
    record CompiledRoutes(AutoRun run, List<Lifecycle> steps, List<Lifecycle> routes) {}

    /**
     * one run's leaves compiled one by one, sharing its {@link AutoRun}, with no group around
     * them.
     */
    CompiledRoutes compiledRoutesForTesting() {
        AutoRun run = new AutoRun();
        Definition frozen = freeze();
        run.autoName(frozen.name);
        CompileContext context = new CompileContext(run, frozen.firstCandidates);
        List<Lifecycle> steps = new ArrayList<>();
        List<Lifecycle> routes = new ArrayList<>();
        visitLeaves(frozen.root, leaf -> {
            Lifecycle compiled = leaf.compile(context);
            steps.add(compiled);
            if (leaf instanceof ComposerNode) routes.add(compiled);
        });
        return new CompiledRoutes(run, List.copyOf(steps), List.copyOf(routes));
    }

    /**
     * one run's top-level steps, each compiled whole and sharing its {@link AutoRun}: a
     * branch compiles to one step holding both of its sides.
     */
    CompiledRoutes compiledTopStepsForTesting() {
        AutoRun run = new AutoRun();
        Definition frozen = freeze();
        run.autoName(frozen.name);
        CompileContext context = new CompileContext(run, frozen.firstCandidates);
        List<Node> children = frozen.root instanceof SequenceNode sequence
            ? sequence.children : List.of(frozen.root);
        List<Lifecycle> steps = new ArrayList<>();
        for (Node child : children) steps.add(child.compile(context));
        linkRouteSteps(steps, context);
        List<Lifecycle> routes = new ArrayList<>(context.tempoCommands);
        return new CompiledRoutes(run, List.copyOf(steps), List.copyOf(routes));
    }

    /**
     * the route steps of one run of the whole tree that link to the route step after them, as
     * {@code [from, to]} by the order the route steps compile in, which is the order the drives
     * are written ({@code tests/fixtures/api/setlistLinks.json}).
     */
    List<int[]> linksForTesting() {
        AutoRun run = new AutoRun();
        Definition frozen = freeze();
        run.autoName(frozen.name);
        CompileContext context = new CompileContext(run, frozen.firstCandidates, true);
        frozen.root.compile(context);
        List<int[]> links = new ArrayList<>();
        for (int i = 0; i < context.routeSteps.size(); i++) {
            RouteStep next = context.routeSteps.get(i).next;
            if (next != null) links.add(new int[] {i, context.routeSteps.indexOf(next)});
        }
        return links;
    }

    /** whether {@code step}, a compiled route step, drove to its start in its latest run. */
    static boolean connectedForTesting(Lifecycle step) {
        return step instanceof RouteStep route && route.lastConnector != null;
    }

    /** whether {@code step} is running its connecting drive right now. */
    static boolean connectingForTesting(Lifecycle step) {
        return step instanceof RouteStep route && route.phase == RouteStep.Phase.DRIVE
            && route.lastConnector != null && !route.routeStarted;
    }

    /** whether a route step of the tree a root compiled drove to its start in this run. */
    static boolean rootConnectedForTesting(Lifecycle root) {
        for (RouteStep step : ((FreshRootCommand) root).currentRouteSteps) {
            if (step.lastConnector != null) {
                return true;
            }
        }
        return false;
    }

    /** the route commands of the tree a root command compiled for its current run. */
    /**
     * warm {@code root}, a Setlist's command, without counting it as a command robot code warms
     * ({@link WarmSelection}): the warm-up's throwaway Setlist.
     */
    static void warmupHere(Lifecycle root) {
        ((FreshRootCommand) root).warmupHere();
    }

    /** the root {@code Tempo.update()} runs for {@code setlist}: the warm-up's throwaway one. */
    static Lifecycle directRoot(Setlist setlist) {
        return new FreshRootCommand(setlist.freeze(), true);
    }

    /** compile every root's groups as Tempo's own, as a run Tempo.update() drives does. */
    static void ownGroupsForTesting(boolean own) { ownGroupsForTesting = own; }

    /** the root the next {@link #start()} runs. */
    Lifecycle startRootForTesting() { return startRoot(); }

    static List<RouteCommand> rootRoutesForTesting(Lifecycle root) {
        return ((FreshRootCommand) root).currentRouteCommands;
    }

    /** the tree a root command compiled for its current run, or null. */
    static Lifecycle rootTreeForTesting(Lifecycle root) {
        return ((FreshRootCommand) root).current;
    }

    /** the connecting drive of a compiled route step's latest run, or null when none ran. */
    static RouteCommand lastConnectorForTesting(Lifecycle step) {
        return step instanceof RouteStep route ? route.lastConnector : null;
    }

    /** the connecting drive a compiled route step is running, or null. */
    static RouteCommand connectorForTesting(Lifecycle step) {
        return step instanceof RouteStep route && route.phase == RouteStep.Phase.DRIVE
            && !route.routeStarted ? route.connector : null;
    }

    /** the reference pose a compiled route step's route commands now, or null. */
    static CorePose routeReferenceForTesting(Lifecycle step) {
        return step instanceof RouteStep route && route.routeStarted
            ? route.route.referenceNow() : null;
    }

    /** the route command inside a compiled route step. */
    static RouteCommand routeForTesting(Lifecycle step) {
        return step instanceof RouteStep route ? route.route : (RouteCommand) step;
    }

    /** the side a compiled branch picked in its latest start, or null. */
    static Lifecycle branchChoiceForTesting(Lifecycle step) {
        return step instanceof Branch branch ? branch.chosen : null;
    }

    /** the compiled tree, for example {@code sequence(route, parallel(route, command))}. */
    String shapeForTesting() { return shape(freeze().root); }

    private static String shape(Node node) {
        if (node instanceof ComposerNode) return "route";
        if (node instanceof NativeCommandNode) return "command";
        if (node instanceof WaitNode) return "wait";
        if (node instanceof SetlistNode nested) return shape(nested.nested.root);
        if (node instanceof SequenceNode sequence) return "sequence" + shapes(sequence.children);
        if (node instanceof GroupNode group) {
            return group.kind.name().toLowerCase(Locale.ROOT) + shapes(group.children);
        }
        if (node instanceof WhenNode when) {
            return "when" + shapes(when.no == null ? List.of(when.yes) : List.of(when.yes, when.no));
        }
        DeadlineNode deadline = (DeadlineNode) node;
        List<Node> all = new ArrayList<>();
        all.add(deadline.deadline);
        all.addAll(deadline.companions);
        return "deadline" + shapes(all);
    }

    private static String shapes(List<Node> nodes) {
        List<String> parts = new ArrayList<>();
        for (Node node : nodes) parts.add(shape(node));
        return "(" + String.join(", ", parts) + ")";
    }
    List<Lifecycle> compiledLeavesForTesting() {
        Definition frozen = freeze();
        CompileContext context = new CompileContext(new AutoRun(), frozen.firstCandidates);
        List<Lifecycle> commands = new ArrayList<>();
        visitLeaves(frozen.root, leaf -> commands.add(leaf.compile(context)));
        return List.copyOf(commands);
    }

    /**
     * the reset policy each route is built with, in tree order: AUTHORED for a route that may
     * be the first of its run to start, FORCE_NO_RESET for one that never can be.
     */
    List<RouteCommand.ResetPolicy> composerResetPoliciesForTesting() {
        Definition frozen = freeze();
        List<RouteCommand.ResetPolicy> policies = new ArrayList<>();
        visitRoutes(frozen.root, route -> policies.add(frozen.firstCandidates.contains(route)
            ? RouteCommand.ResetPolicy.AUTHORED : RouteCommand.ResetPolicy.FORCE_NO_RESET));
        return List.copyOf(policies);
    }
    /** the requirements the frozen root holds while it runs. */
    Set<Object> requirementsForTesting() { return freeze().metadata.requirements; }

    private static void visitRoutes(Node node, Consumer<Node> visitor) {
        visitLeaves(node, leaf -> {
            if (leaf instanceof ComposerNode) visitor.accept(leaf);
        });
    }

    private static void visitLeaves(Node node, Consumer<Node> visitor) {
        if (node instanceof ComposerNode || node instanceof NativeCommandNode) {
            visitor.accept(node);
        } else if (node instanceof SequenceNode sequence) {
            sequence.children.forEach(child -> visitLeaves(child, visitor));
        } else if (node instanceof SetlistNode nested) {
            visitLeaves(nested.nested.root, visitor);
        } else if (node instanceof GroupNode group) {
            group.children.forEach(child -> visitLeaves(child, visitor));
        } else if (node instanceof DeadlineNode deadline) {
            visitLeaves(deadline.deadline, visitor);
            deadline.companions.forEach(child -> visitLeaves(child, visitor));
        } else if (node instanceof WhenNode when) {
            visitLeaves(when.yes, visitor);
            if (when.no != null) visitLeaves(when.no, visitor);
        }
    }

    /**
     * the drivetrain wiring: {@code robotRelativeSpeeds} is the drivetrain's measured
     * robot-relative speeds, or null where none are reported.
     *
     * @param driveRequirement the drivetrain requirement every route holds
     * @param poseGetter returns the robot's field-frame pose
     * @param poseSetter seeds odometry to a pose
     * @param velocityRunner drives the robot at robot-relative speeds
     * @param robotRelativeSpeeds returns the measured robot-relative speeds, or null for none
     */
    public record Bindings(Object driveRequirement, Supplier<Pose2d> poseGetter,
            Consumer<Pose2d> poseSetter, Consumer<ChassisSpeeds> velocityRunner,
            Supplier<ChassisSpeeds> robotRelativeSpeeds) implements CommandResults.DriveRequirement {
        /**
         * the wiring with measured speeds.
         *
         * @param driveRequirement the drivetrain requirement every route holds
         * @param poseGetter returns the robot's field-frame pose
         * @param poseSetter seeds odometry to a pose
         * @param velocityRunner drives the robot at robot-relative speeds
         * @param robotRelativeSpeeds returns the measured robot-relative speeds, or null for none
         */
        public Bindings {
            velocityRunner = DriveOutput.wrap(velocityRunner);
        }
        /**
         * the wiring without measured speeds.
         *
         * @param drive the drivetrain requirement every route holds
         * @param poseGetter returns the robot's field-frame pose
         * @param poseSetter seeds odometry to a pose
         * @param velocityRunner drives the robot at robot-relative speeds
         */
        public Bindings(Object drive, Supplier<Pose2d> poseGetter,
                Consumer<Pose2d> poseSetter, Consumer<ChassisSpeeds> velocityRunner) {
            this(drive, poseGetter, poseSetter, velocityRunner, null);
        }
    }

}
