package com.tempo.internal;

import com.tempo.Alliance;
import com.tempo.Composer;
import com.tempo.internal.Point2d;
import com.tempo.TempoAuto;
import com.tempo.internal.commands.Lifecycle;
import java.lang.reflect.InvocationTargetException;
import java.lang.reflect.Method;
import java.util.List;
import java.util.Objects;
import java.util.OptionalDouble;
import java.util.function.BooleanSupplier;
import java.util.function.Function;

/** internal shared-secret access to frozen Composer occurrences. */
public final class ComposerAccess {
    private static final Method PREPARE_OCCURRENCE = findMethod(Composer.class,
        "prepareSetlistOccurrence", FreezeTransaction.class, List.class, RunEffects.class);
    private static final Method BUILD = findBuildMethod();
    private static final Method REPLAY_PLANNING = findMethod(TempoAuto.class, "replayPlanning");
    private static final Method ROBOT_PLANNING =
        findMethod(TempoAuto.class, "robotPlanning", double.class);
    private static final Method WARMUP_ROUTE = findMethod(TempoAuto.class, "warmupRoute");
    private static final Method CONDITION_KIND = findMethod(com.tempo.Condition.class, "kind");
    private static final Method MATCH_TIME_SECONDS =
        findMethod(com.tempo.Condition.class, "matchTimeSeconds");
    private static final Method PREDICATE = findMethod(com.tempo.Condition.class, "predicate");
    private static final Method CONDITION_FINGERPRINT =
        findMethod(com.tempo.Condition.class, "fingerprint");
    private static final Method WHILE_HOLDS =
        findMethod(com.tempo.Condition.class, "whileHolds", com.tempo.Condition.class);
    private static final Method ROUTE_WIDE =
        findMethod(com.tempo.Condition.class, "routeWide", com.tempo.Condition.class);
    private static final Method RESUMED_WHILE =
        findMethod(com.tempo.Condition.class, "resumedWhile", com.tempo.Condition.class,
            java.util.function.BooleanSupplier.class);
    private static final Method WATCHED = findMethod(com.tempo.Condition.class, "watched");
    private static final Method FINALLY_ACTIONS =
        findMethod(Composer.class, "finallyActions");
    private static final Method IS_TREE = findMethod(com.tempo.Condition.class, "isTree");
    private static final Method REFUSED_KIND =
        findMethod(com.tempo.Condition.class, "refusedKind");
    private static java.util.function.Function<Composer, com.tempo.Auto> directAutos;
    private static java.util.function.Function<Composer, String> fingerprints;
    private static java.util.function.Consumer<Composer> freezes;
    private static java.util.function.Function<Composer, Object> authorStates;
    private static java.util.function.UnaryOperator<CorePose> mirror;
    private static java.util.function.BiFunction<Composer, Alliance, CorePose> startPoses;
    @FunctionalInterface
    public interface EndPoseReader {
        CorePose read(Composer route, Alliance current, boolean firstRoute);
    }
    private static EndPoseReader endPoses;
    private static java.util.function.Function<Composer, Alliance> origins;

    /** the authored start in one current alliance frame, without freezing. */
    public static CorePose startPose(Composer route, Alliance current) {
        return startPoses.apply(route, current);
    }

    /** the fixed authored end in one current alliance frame, without freezing. */
    public static CorePose endPose(Composer route, Alliance current, boolean firstRoute) {
        return endPoses.read(route, current, firstRoute);
    }

    /** the authored route's origin alliance, without freezing. */
    public static Alliance originAlliance(Composer route) { return origins.apply(route); }

    /** install the authored pose and frame readers. */
    public static void installPoseAccess(
            java.util.function.BiFunction<Composer, Alliance, CorePose> poses,
            EndPoseReader ends,
            java.util.function.Function<Composer, Alliance> authoredOrigins) {
        startPoses = poses;
        endPoses = ends;
        origins = authoredOrigins;
    }
    private static final Method REQUIRE_KNOWN_ELEMENT = findMethod(
        Composer.class, "requireKnownTriggerElement", com.tempo.Condition.class);

    private ComposerAccess() {}

    private static Method findMethod(Class<?> owner, String name, Class<?>... parameters) {
        try {
            Method method = owner.getDeclaredMethod(name, parameters);
            method.setAccessible(true);
            return method;
        } catch (ReflectiveOperationException error) {
            throw new ExceptionInInitializerError(error);
        }
    }

    private static Object invoke(Method method, Object target, Object... arguments) {
        try {
            return method.invoke(target, arguments);
        } catch (IllegalAccessException error) {
            throw new IllegalStateException(method.getName() + " access failed", error);
        } catch (InvocationTargetException error) {
            Throwable cause = error.getCause();
            if (cause instanceof RuntimeException runtime) throw runtime;
            if (cause instanceof Error fatal) throw fatal;
            throw new IllegalStateException(method.getName() + " failed", cause);
        }
    }

    /** the one-route auto {@code route} schedules and starts. */
    public static com.tempo.Auto directAuto(Composer route) {
        return directAutos.apply(Objects.requireNonNull(route, "route"));
    }

    /** {@code route}'s content as text, freezing it: its serialized route and its hooks. */
    public static String fingerprint(Composer route) {
        return fingerprints.apply(Objects.requireNonNull(route, "route"));
    }

    /** freeze {@code route}, as its first pre-plan would. */
    public static void freeze(Composer route) {
        freezes.accept(Objects.requireNonNull(route, "route"));
    }

    /** {@code route}'s author state, the key {@link FreezeAhead} keeps its freezes under. */
    public static Object authorState(Composer route) {
        return authorStates.apply(Objects.requireNonNull(route, "route"));
    }

    /** installed once by Composer's static initializer: {@link #authorState}. */
    public static synchronized void installAuthorState(
            java.util.function.Function<Composer, Object> authorState) {
        authorStates = Objects.requireNonNull(authorState, "authorState");
    }

    /** installed once by Composer's static initializer: the typed accessors above. */
    public static synchronized void installAutoAccess(
            java.util.function.Function<Composer, com.tempo.Auto> directAuto,
            java.util.function.Function<Composer, String> fingerprint,
            java.util.function.Consumer<Composer> freeze) {
        directAutos = Objects.requireNonNull(directAuto, "directAuto");
        fingerprints = Objects.requireNonNull(fingerprint, "fingerprint");
        freezes = Objects.requireNonNull(freeze, "freeze");
    }

    /** installed once by Composer's static initializer: the loaded pack's alliance mirror. */
    public static synchronized void installMirror(java.util.function.UnaryOperator<CorePose> flip) {
        mirror = Objects.requireNonNull(flip, "flip");
    }

    /** {@code pose} mirrored to the other alliance about the loaded pack's center, bit for bit. */
    public static CorePose mirror(CorePose pose) {
        return mirror.apply(Objects.requireNonNull(pose, "pose"));
    }

    /** {@code condition} as text two conditions share exactly when they fire alike. */
    public static String conditionFingerprint(com.tempo.Condition condition) {
        return (String) invoke(CONDITION_FINGERPRINT, Objects.requireNonNull(condition, "condition"));
    }

    /**
     * a hook command as text two hooks share only when they are the same: an action, check or
     * factory by the object it was made from, any other command by itself. A lambda that
     * captures nothing is one object wherever it is evaluated, so autos built again from the
     * same code share it; one that captures, a method reference and a command made again are
     * new objects, and never match.
     */
    public static String commandFingerprint(Lifecycle command) {
        if (command == null) return "-";
        if (command instanceof NativeHooks.Native wrapped) {
            return wrapped.getClass().getSimpleName() + "("
                + AutoRegistry.identity(wrapped.source()) + wrapped.detail() + ")";
        }
        return "command(" + AutoRegistry.identity(command) + ")";
    }

    /**
     * the kind of {@code condition} as its enum name: PROGRESS, REMAINING, MATCH_TIME,
     * PASSED, ENTERED, EXITED, INSIDE, PREDICATE or ALWAYS.
     */
    public static String conditionKind(com.tempo.Condition condition) {
        return ((Enum<?>) invoke(CONDITION_KIND, Objects.requireNonNull(condition, "condition")))
            .name();
    }

    /** {@code state} as a runWhile's leg carries it; refuses a condition that is not a state. */
    public static com.tempo.Condition whileHolds(com.tempo.Condition state) {
        return (com.tempo.Condition) invoke(WHILE_HOLDS, null, state);
    }

    /** {@code state} as a runWhile that continues one its run's connecting drive watched. */
    public static com.tempo.Condition resumedWhile(com.tempo.Condition state,
            java.util.function.BooleanSupplier held) {
        return (com.tempo.Condition) invoke(RESUMED_WHILE, null, state, held);
    }

    /** the state a runWhile's condition watches. */
    public static com.tempo.Condition watchedState(com.tempo.Condition condition) {
        return (com.tempo.Condition) invoke(WATCHED, condition);
    }

    /** {@code state} as a Setlist run's own once-trigger, which its first leg carries. */
    public static com.tempo.Condition routeWide(com.tempo.Condition state) {
        return (com.tempo.Condition) invoke(ROUTE_WIDE, null, state);
    }

    /** the actions {@code route}'s {@code finallyDo} added, in written order. */
    @SuppressWarnings("unchecked")
    public static List<Runnable> finallyActions(Composer route) {
        return (List<Runnable>) invoke(FINALLY_ACTIONS, route);
    }

    /** whether the core tests {@code condition} as a tree: a near or a combination. */
    public static boolean isTree(com.tempo.Condition condition) {
        return (boolean) invoke(IS_TREE, condition);
    }

    /** the kind a refusal of {@code condition} names: its first near or inside, else its own. */
    public static String refusedKind(com.tempo.Condition condition) {
        return (String) invoke(REFUSED_KIND, condition);
    }

    /** the auto-clock seconds of a {@code Condition.matchTime}. */
    public static double matchTimeSeconds(com.tempo.Condition condition) {
        return (double) invoke(MATCH_TIME_SECONDS, condition);
    }

    /** the predicate of a {@code Condition.when}. */
    public static BooleanSupplier predicate(com.tempo.Condition condition) {
        return (BooleanSupplier) invoke(PREDICATE, condition);
    }

    /**
     * reject a passed/entered/exited/inside condition whose id the loaded game pack does not
     * have, with the message {@code Composer.run} gives.
     */
    public static void requireKnownTriggerElement(com.tempo.Condition condition) {
        invoke(REQUIRE_KNOWN_ELEMENT, null, condition);
    }

    private static Method findBuildMethod() {
        try {
            Method method = Composer.class.getDeclaredMethod("build");
            method.setAccessible(true);
            return method;
        } catch (ReflectiveOperationException error) {
            throw new ExceptionInInitializerError(error);
        }
    }

    /** Freeze {@code composer} and build one fresh runtime, SimRun's seam. */
    public static TempoAuto newRuntime(Composer composer) {
        try {
            return (TempoAuto) BUILD.invoke(Objects.requireNonNull(composer, "composer"));
        } catch (IllegalAccessException error) {
            throw new IllegalStateException("Composer build access failed", error);
        } catch (InvocationTargetException error) {
            Throwable cause = error.getCause();
            if (cause instanceof RuntimeException runtime) throw runtime;
            if (cause instanceof Error fatal) throw fatal;
            throw new IllegalStateException("Composer build failed", cause);
        }
    }

    /**
     * a runtime of {@code composer} that makes each plan in the tick that needs it, so a run
     * repeats tick for tick however fast it is ticked: what a simulation stepping time faster
     * than a robot loop runs ({@code TempoAuto.replayPlanning()}).
     */
    public static TempoAuto newReplayRuntime(Composer composer) {
        TempoAuto auto = newRuntime(composer);
        invoke(REPLAY_PLANNING, auto);
        return auto;
    }

    /**
     * mark {@code auto} as a binding's warm-up throwaway ({@code TempoAuto.warmupRoute()}):
     * nothing drives it, so the core prints none of its lines on how its legs drive.
     */
    public static void warmupRoute(TempoAuto auto) {
        invoke(WARMUP_ROUTE, auto);
    }

    /**
     * have {@code auto}'s core runtime plan in robot mode, holding a leg whose plan a worker
     * has not made within {@code planWaitS}, whatever {@code TEMPO_PLANNING_MODE} says
     * ({@code TempoAuto.robotPlanning(double)}): how a test drives the robot mode.
     */
    public static void robotPlanning(TempoAuto auto, double planWaitS) {
        invoke(ROBOT_PLANNING, auto, planWaitS);
    }

    /** prepare an immutable occurrence without exposing a public Composer conversion method. */
    public static Preparation prepare(Composer composer, FreezeTransaction transaction) {
        return prepare(composer, transaction, List.of(), RunEffects.NONE);
    }

    /**
     * prepare one occurrence of {@code composer} carrying a run's own commands: {@code legs}
     * merge into their legs for this occurrence only, and footprint inference reads
     * {@code effects} as well. The Composer itself does not change. Every leg {@code legs}
     * names must exist.
     */
    public static Preparation prepare(Composer composer, FreezeTransaction transaction,
            List<LegHooks> legs, RunEffects effects) {
        return (Preparation) invoke(PREPARE_OCCURRENCE,
            Objects.requireNonNull(composer, "composer"),
            Objects.requireNonNull(transaction, "transaction"),
            List.copyOf(legs), Objects.requireNonNull(effects, "effects"));
    }

    /** Concrete owner state and its immutable transaction-local occurrence data. */
    public record Preparation(
            FreezeTransaction.ComposerAuthorState authorState,
            Occurrence occurrence) {
        public Preparation {
            Objects.requireNonNull(authorState, "authorState");
            Objects.requireNonNull(occurrence, "occurrence");
        }
    }

    /**
     * immutable authored route geometry used only by the Setlist compiler. The exit
     * tolerances are the route's last leg's {@code arriveWithin}, null where that leg keeps
     * the configured default. {@code entryHeadingFree} is true when the route's first leg
     * requires no heading: its waypoint names none ({@code .to(x, y)}) and no rotation target
     * sits on it. A route that starts wherever the robot is ({@code startsAtLivePose}) has no
     * authored entry, and a Setlist never drives to it. A route with {@code readsTargetsAtStart}
     * reads a target from a supplier as each run starts, on the robot loop, so it is built then
     * and never ahead. {@code exitThroughFraction} is the through share of the arrival in force
     * at the route's last waypoint, 0 where it arrives stopped: a Setlist join after the route
     * carries speed only where it is positive.
     */
    public record RouteSection(
        CorePose authoredEntry,
        Point2d finalTranslation,
        OptionalDouble staticExitHeadingRad,
        Alliance originAlliance,
        boolean mirrors,
        Object authoredFrameIdentity,
        Object driveOwnerIdentity,
        long definitionIdentity,
        Double exitTranslationToleranceM,
        Double exitRotationToleranceRad,
        int legCount,
        boolean entryHeadingFree,
        boolean startsAtLivePose,
        boolean readsTargetsAtStart,
        double exitThroughFraction
    ) {}

    /**
     * what a route ending moving into the next drive hands the core
     * ({@code tempo_auto_flow_into_v2}): the through {@code fraction} of the arrival in force
     * at its last waypoint; the next route as the core holds it, {@code route} under
     * {@code config}, which a drive to its start plans under at Speed.FULL; whether the next
     * route names no start heading; and the join test's inputs as the Setlist takes them when
     * the next route starts, whether it compares headings and the previous route's arrival
     * tolerance.
     */
    public record FlowRequest(double fraction, AuthoredRoute route, ConfigHandle config,
            boolean freeHeading, boolean compareHeading, double translationM, double rotationRad) {}

    /**
     * the core's flow request for the route of {@code previous} ending moving into
     * {@code next}, joined at the through {@code fraction} of the arrival in force at its last
     * waypoint ({@link FlowRequest}). Null where Tempo is not configured or a run makes the
     * next route its own.
     */
    public static FlowRequest flowRequest(double fraction, RouteSection previous, Occurrence next) {
        RouteKey key = next.routeKey().get();
        if (key == null || key.route() == null) {
            return null;
        }
        ConfigHandle handle = key.config();
        if (handle.coreRefusal() != null || handle.pointer() == null) {
            // the next route could not resolve under it, as a runtime of it says
            throw AuthoredRoute.coreRejected(handle.coreRefusal());
        }
        com.tempo.config.TempoConfig config = com.tempo.Tempo.config();
        return new FlowRequest(fraction, key.route(), handle,
            next.routeSection().entryHeadingFree(),
            previous.staticExitHeadingRad().isPresent()
                && !next.routeSection().entryHeadingFree(),
            previous.exitTranslationToleranceM() != null
                ? previous.exitTranslationToleranceM() : config.defaultTranslationToleranceM(),
            previous.exitRotationToleranceRad() != null
                ? previous.exitRotationToleranceRad() : config.defaultRotationToleranceRad());
    }

    /**
     * the commands one run of a route adds to one of its legs ({@code leg} counts from 0),
     * merged into that occurrence alone: each list follows the path's own, {@code endWhen}
     * ends the leg when either ends it, the shorter give-up time wins, and a
     * {@code runOnFailure} beside the path's own runs with it.
     */
    public record LegHooks(int leg, List<Lifecycle> runBefore,
            List<Lifecycle> runAfter, List<RunTrigger> triggers, BooleanSupplier endWhen,
            Double giveUpAfterS, Lifecycle runOnFailure) {
        public LegHooks {
            runBefore = List.copyOf(runBefore);
            runAfter = List.copyOf(runAfter);
            triggers = List.copyOf(triggers);
        }
    }

    /** a {@code run} a run adds to a leg, and its optional window end. */
    public record RunTrigger(com.tempo.Condition condition, Lifecycle command, Double endFraction) {
        public RunTrigger {
            Objects.requireNonNull(condition, "condition");
            Objects.requireNonNull(command, "command");
        }
    }

    /**
     * the commands a run runs across its whole route, which footprint inference reads as
     * running before the first leg, during every leg and after the last.
     */
    public record RunEffects(List<Lifecycle> before, List<Lifecycle> during, List<Lifecycle> after,
            List<RunTrigger> driveTriggers, List<RunTrigger> connectorTriggers) {
        public RunEffects(List<Lifecycle> before, List<Lifecycle> during, List<Lifecycle> after) {
            this(before, during, after, List.of(), List.of());
        }
        /** the effects of a run with no states its connecting drive watches. */
        public RunEffects(List<Lifecycle> before, List<Lifecycle> during, List<Lifecycle> after,
                List<RunTrigger> driveTriggers) {
            this(before, during, after, driveTriggers, List.of());
        }
        public static final RunEffects NONE = new RunEffects(List.of(), List.of(), List.of());

        public RunEffects {
            before = List.copyOf(before);
            during = List.copyOf(during);
            after = List.copyOf(after);
            driveTriggers = List.copyOf(driveTriggers);
            connectorTriggers = List.copyOf(connectorTriggers);
        }

        public boolean isEmpty() {
            return before.isEmpty() && during.isEmpty() && after.isEmpty() && driveTriggers.isEmpty();
        }
    }

    /**
     * a command a route runs itself rather than scheduling: which hook authored it
     * ({@code runBefore}, {@code runDuring}, {@code runAfter}, {@code run} or
     * {@code runOnFailure}), the leg it belongs to (0-based), and the command.
     */
    public record Hook(String kind, int leg, Lifecycle command) {
        public Hook {
            Objects.requireNonNull(kind, "kind");
            Objects.requireNonNull(command, "command");
        }
    }

    /**
     * Frozen route metadata, a fresh runtime closure, the factory for the connecting drive
     * a Setlist runs first when the robot is not at this route's start, every hook
     * command the route runs, the serialized route a runtime is built from under the
     * active config and what that runtime is built from ({@link RouteKey}), each null where
     * Tempo is not configured.
     */
    public record Occurrence(
            RouteSection routeSection,
            Function<Alliance, TempoAuto> runtimeFactory,
            Function<CorePose, Occurrence> connectorFactory,
            List<Hook> hooks,
            java.util.function.Supplier<String> routeJson,
            java.util.function.Supplier<RouteKey> routeKey,
            java.util.function.Supplier<com.tempo.TrajectoryConstraints> entryConstraints,
            java.util.function.DoubleSupplier entryTrackWidth) {
        public Occurrence {
            Objects.requireNonNull(routeSection, "routeSection");
            Objects.requireNonNull(runtimeFactory, "runtimeFactory");
            Objects.requireNonNull(connectorFactory, "connectorFactory");
            Objects.requireNonNull(routeJson, "routeJson");
            Objects.requireNonNull(routeKey, "routeKey");
            Objects.requireNonNull(entryConstraints, "entryConstraints");
            Objects.requireNonNull(entryTrackWidth, "entryTrackWidth");
            hooks = List.copyOf(hooks);
        }

        /**
         * a one-leg route from {@code start} to this route's authored start, both in this
         * route's alliance frame.
         */
        public Occurrence connector(CorePose start) {
            return Objects.requireNonNull(connectorFactory.apply(start), "connector");
        }
    }
}
