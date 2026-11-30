package com.tempo.internal;

import com.tempo.FollowerGains;
import com.tempo.ReplanSettings;
import com.tempo.TrajectoryConstraints;
import com.tempo.config.ModuleConfigs;
import com.tempo.config.TempoConfig;
import com.tempo.config.TerrainConfigs;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Map;
import java.util.Objects;
import java.util.Set;
import java.util.WeakHashMap;
import java.util.function.Supplier;

/**
 * Samples the suppliers a {@link TempoConfig} was built from and installs a rebuilt config when
 * one of them answers something new.
 *
 * <p>Sampling is rate limited to {@link #PERIOD_S}, 5 Hz, however often the robot loop asks, so
 * a supplier is never read on every tick. It runs on the robot clock, so the rate stays in step
 * with a simulation that runs faster than real time. Route commands poll from their loop and
 * from their disabled warm-up.
 *
 * <p>Team suppliers run only on the loop. A sample that finds a new answer hands the answers to
 * the urgent helper and returns. The helper builds the config from those answers, calling no
 * team code, and reads through the core what the loop will ask of it, so the tick that installs
 * it pays for one reference swap. At most one rebuild is in flight, and the newest answers wait
 * behind it. Where the loop waits for its background work ({@link Background#loopWaits()}) the
 * config is built on the loop, so a replay repeats tick for tick, and so is one with a team's
 * own motor class, whose methods are team code.
 *
 * <p>What a new config changes takes effect as follows:
 * <ul>
 *   <li>follower gains reach a running route at the sample that read them, ahead of the
 *       rebuild, through {@code TempoAuto.applyGains};
 *   <li>every other value reaches the next route Tempo builds: the limits and what derives
 *       them (wheel grip, top speed, current limits), arrival tolerances, follower lag, the
 *       obstacle gap, replanning and terrain caps. A route warmed while disabled is built again
 *       once the new values have held for {@link #SETTLE_POLLS} polls. A route that starts while
 *       a rebuild is in flight starts on the active config, and one not yet compared with the
 *       active config starts as built.
 * </ul>
 *
 * <p>Each setting is checked on its own. An answer that is refused or a supplier that throws
 * keeps that setting's last good value while the others apply, and prints one line naming the
 * setting and the reason. A setting's last good value is the one the installed config holds.
 * Another bad number with the same cause prints nothing more, and a different cause prints its
 * own line. A supplier that threw is read again at every sample. Answers refused only together,
 * including ones that leave a route's speed level unusable, keep the active config, print the
 * reason, and are not built again until an answer changes. A build whose answers have been
 * overtaken does not install.
 */
public final class LiveConfig {

    /** 200 ms between samples. */
    public static final double PERIOD_S = 0.2;

    /** how a built config re-reads its suppliers and builds again. */
    public interface Recipe {
        /**
         * on the robot loop, read every supplier and check each answer; the answers to build
         * from where a good answer moved, else null.
         */
        Snapshot sample();

        /** build the config from {@code snapshot}, calling no team code. */
        TempoConfig build(Snapshot snapshot);

        /** the newest answers are refused together, for {@code reason}. */
        void refused(String reason);

        /** the active config now holds {@code snapshot}'s answers. */
        void applied(Snapshot snapshot);

        /** whether a build runs team code, as a team's own motor class does, and stays here. */
        boolean buildsOnLoop();

        /** run what a sample runs, with nothing moved, so its classes are loaded. */
        void rehearse();
    }

    /** one good answer to every live setting, immutable. */
    public interface Snapshot {
        /** the follower gains these answers moved, or null where they moved none. */
        FollowerGains gains();

        /** whether these answers are the ones the active config already holds. */
        boolean unchanged();
    }

    /** a route warmed ahead of its run, whose comparison a rebuild prepares. */
    public interface WarmedRoute {
        /**
         * on the robot loop, what a helper runs to prepare comparing this route with a config
         * being built; null where nothing is warmed.
         */
        Runnable comparison();
    }

    private record Landing(TempoConfig config, String refusal) {}

    private record Flight(Recipe recipe, TempoConfig base, Snapshot snapshot,
            Background.Task<Landing> task) {}

    private static final Map<TempoConfig, Recipe> RECIPES =
        Collections.synchronizedMap(new WeakHashMap<>());
    private static final Set<WarmedRoute> WARMED =
        Collections.synchronizedSet(Collections.newSetFromMap(new WeakHashMap<>()));
    private static volatile Supplier<TempoConfig> active = () -> null;
    private static volatile Installer installer = (expected, next) -> false;
    private static double lastPollS;
    private static boolean polled;
    private static long polls;
    // the rebuild on the helper, and the newest answers waiting behind it
    private static Flight flight;
    // newer answers have replaced the ones the rebuild in flight is building from
    private static boolean overtaken;
    private static Snapshot queued;
    private static Recipe queuedFor;
    // gains a sample read that no installed config holds yet
    private static volatile FollowerGains directGains;

    /** how many polls new planning values hold before a warmed route is built again. */
    public static final long SETTLE_POLLS = 2;

    /** swaps the active config from {@code expected} to {@code next}; false when it moved. */
    public interface Installer {
        boolean install(TempoConfig expected, TempoConfig next);
    }

    private LiveConfig() {}

    /** {@code config} was built from suppliers that {@code recipe} reads. */
    public static void register(TempoConfig config, Recipe recipe) {
        RECIPES.put(Objects.requireNonNull(config, "config"), Objects.requireNonNull(recipe));
    }

    /** whether {@code config} was built from at least one supplier. */
    public static boolean isLive(TempoConfig config) {
        return config != null && RECIPES.containsKey(ConfigAccess.frozen(config));
    }

    /** where the active config is read and replaced; set once by {@code Tempo}. */
    public static void bind(Supplier<TempoConfig> activeConfig, Installer install) {
        active = Objects.requireNonNull(activeConfig, "activeConfig");
        installer = Objects.requireNonNull(install, "install");
    }

    /** {@code route} holds a warmed runtime that a rebuild prepares the comparison of. */
    public static void track(WarmedRoute route) {
        WARMED.add(route);
    }

    /**
     * a new config is being configured: what a rebuild of the one it replaces would install is
     * dropped.
     */
    public static synchronized void configured() {
        flight = null;
        overtaken = false;
        queued = null;
        queuedFor = null;
        directGains = null;
    }

    /**
     * on robot hardware, load in robot init what the first tunable change runs on the loop: a
     * sample, a hand-over and a landing with nothing moved.
     */
    public static void prepare() {
        TempoConfig current = active.get();
        Recipe recipe = current == null ? null : RECIPES.get(current);
        if (recipe == null) {
            return;
        }
        recipe.rehearse();
        Background.Task<Landing> task =
            Background.submitUrgent(new Rebuild(recipe, current, null, List.of(), null));
        new Flight(recipe, current, null, task);
        land();
        comparisons();
    }

    /**
     * take in a finished rebuild, then sample the active config's suppliers if
     * {@link #PERIOD_S} has passed on the robot clock since the last sample, or the clock went
     * back. Call on the robot loop with the loop's time in seconds. Returns true when a new
     * config was installed.
     */
    public static boolean poll(double nowS) {
        boolean landed = land();
        synchronized (LiveConfig.class) {
            if (polled && nowS - lastPollS < PERIOD_S && nowS >= lastPollS) {
                return landed;
            }
            polled = true;
            lastPollS = nowS;
            polls++;
        }
        return sample() || landed;
    }

    /**
     * how many rate-limited polls have run, live config or not. A warm-up counts its debounce
     * in these.
     */
    public static synchronized long polls() {
        return polls;
    }

    /** take in a finished rebuild and sample the suppliers now, whatever the rate limit says. */
    public static boolean pollNow() {
        boolean landed = land();
        return sample() || landed;
    }

    /**
     * the follower gains a running route follows: the newest a sample read, which can be ahead
     * of the active config while its rebuild is on the helper.
     */
    public static FollowerGains gains() {
        FollowerGains direct = directGains;
        if (direct != null) {
            return direct;
        }
        TempoConfig current = active.get();
        return current == null ? null : current.gains();
    }

    /**
     * take in a finished rebuild; true while answers the loop has read are still on their way
     * into the active config, so a warm-up does not count them as having held.
     */
    public static boolean rebuilding() {
        land();
        synchronized (LiveConfig.class) {
            return flight != null || queued != null;
        }
    }

    private static boolean sample() {
        TempoConfig current = active.get();
        Recipe recipe = current == null ? null : RECIPES.get(current);
        if (recipe == null) {
            return false;
        }
        Snapshot snapshot = recipe.sample();
        if (snapshot == null) {
            return false;
        }
        FollowerGains gains = snapshot.gains();
        if (gains != null) {
            directGains = gains;
        }
        if (snapshot.unchanged()) {
            // back on what the active config holds: anything on its way is out of date
            synchronized (LiveConfig.class) {
                queued = null;
                queuedFor = null;
                overtaken = flight != null;
            }
            recipe.applied(snapshot);
            FollowerGains direct = directGains;
            if (direct != null && sameGains(direct, current.gains())) {
                directGains = null;
            }
            return false;
        }
        if (Background.loopWaits() || recipe.buildsOnLoop()) {
            synchronized (LiveConfig.class) {
                queued = null;
                queuedFor = null;
                overtaken = flight != null;
            }
            return buildHere(recipe, current, snapshot);
        }
        synchronized (LiveConfig.class) {
            if (flight != null) {
                queued = snapshot;
                queuedFor = recipe;
                return false;
            }
        }
        launch(recipe, current, snapshot);
        return false;
    }

    private static boolean buildHere(Recipe recipe, TempoConfig base, Snapshot snapshot) {
        TempoConfig next;
        String refusal;
        try {
            next = recipe.build(snapshot);
            refusal = unusable(base, next);
        } catch (RuntimeException refused) {
            recipe.refused(String.valueOf(refused.getMessage()));
            return false;
        }
        if (refusal != null) {
            recipe.refused(refusal);
            return false;
        }
        boolean installed = install(base, next);
        if (installed) {
            recipe.applied(snapshot);
        }
        return installed;
    }

    /**
     * why a route that can run under {@code base} could not run under {@code next}: its route
     * settings, a speed level or its turn caps are refused. Null where nothing is lost. A level
     * {@code base} already refuses stays refused and blocks nothing.
     */
    private static String unusable(TempoConfig base, TempoConfig next) {
        ConfigHandle now;
        try {
            now = ConfigHandle.of(next);
        } catch (RuntimeException refused) {
            return String.valueOf(refused.getMessage());
        }
        ConfigHandle was;
        try {
            was = ConfigHandle.of(base);
        } catch (RuntimeException unreadable) {
            return null;
        }
        if (now.coreRefusal() != null && was.coreRefusal() == null) {
            return now.coreRefusal();
        }
        for (com.tempo.Speed level : com.tempo.Speed.values()) {
            String refused = speedRefusal(now, level.ordinal());
            if (refused != null && speedRefusal(was, level.ordinal()) == null) {
                return "Speed." + level.name() + ": " + refused;
            }
        }
        String refused = angularRefusal(now);
        return refused != null && angularRefusal(was) == null ? refused : null;
    }

    private static String speedRefusal(ConfigHandle handle, int level) {
        try {
            handle.speed(level);
            return null;
        } catch (RuntimeException refused) {
            return String.valueOf(refused.getMessage());
        }
    }

    private static String angularRefusal(ConfigHandle handle) {
        try {
            handle.angular();
            return null;
        } catch (RuntimeException refused) {
            return String.valueOf(refused.getMessage());
        }
    }

    private static boolean install(TempoConfig base, TempoConfig next) {
        boolean installed = installer.install(base, next);
        FollowerGains direct = directGains;
        if (installed && direct != null && sameGains(direct, next.gains())) {
            directGains = null;
        }
        return installed;
    }

    // on the loop: what the helper needs from it, then the hand-over
    private static void launch(Recipe recipe, TempoConfig base, Snapshot snapshot) {
        List<Runnable> comparisons = comparisons();
        BuildInputs inputs = BuildInputs.capture();
        Background.Task<Landing> task;
        try {
            task = Background.submitUrgent(
                new Rebuild(recipe, base, snapshot, comparisons, inputs));
        } catch (RuntimeException | Error notStarted) {
            inputs.release();
            throw notStarted;
        }
        synchronized (LiveConfig.class) {
            flight = new Flight(recipe, base, snapshot, task);
            overtaken = false;
        }
    }

    private static List<Runnable> comparisons() {
        List<Runnable> out = new ArrayList<>();
        synchronized (WARMED) {
            for (WarmedRoute route : WARMED) {
                Runnable comparison = route.comparison();
                if (comparison != null) {
                    out.add(comparison);
                }
            }
        }
        return out;
    }

    // install a finished rebuild, and send the newest answers waiting behind it
    private static boolean land() {
        Flight done;
        boolean outOfDate;
        synchronized (LiveConfig.class) {
            done = flight;
            if (done == null || !done.task.isDone()) {
                return false;
            }
            flight = null;
            // a build newer answers replaced neither installs nor says anything
            outOfDate = overtaken || queued != null;
            overtaken = false;
        }
        boolean installed = false;
        if (!outOfDate) {
            Landing landing = done.task.failed() ? null : done.task.result();
            if (landing == null) {
                done.recipe.refused("the rebuild failed");
            } else if (landing.config == null) {
                done.recipe.refused(landing.refusal);
            } else {
                installed = install(done.base, landing.config);
                if (installed) {
                    done.recipe.applied(done.snapshot);
                }
            }
        }
        Snapshot next;
        Recipe nextFor;
        synchronized (LiveConfig.class) {
            next = queued;
            nextFor = queuedFor;
            queued = null;
            queuedFor = null;
        }
        if (next != null) {
            TempoConfig current = active.get();
            if (current != null && RECIPES.get(current) == nextFor) {
                launch(nextFor, current, next);
            }
        }
        return installed;
    }

    /**
     * the work a rebuild hands the urgent helper, a named class: the first lambda a call site
     * makes links on the thread that makes it, which on a roboRIO costs a loop tens of
     * milliseconds. With no answers it does nothing, which loads it in robot init.
     */
    private static final class Rebuild implements Supplier<Landing> {
        private final Recipe recipe;
        private final TempoConfig base;
        private final Snapshot snapshot;
        private final List<Runnable> comparisons;
        private final BuildInputs inputs;

        Rebuild(Recipe recipe, TempoConfig base, Snapshot snapshot, List<Runnable> comparisons,
                BuildInputs inputs) {
            this.recipe = recipe;
            this.base = base;
            this.snapshot = snapshot;
            this.comparisons = comparisons;
            this.inputs = inputs;
        }

        @Override public Landing get() {
            if (snapshot == null) {
                return new Landing(null, "");
            }
            return inputs.run(this::rebuild);
        }

        private Landing rebuild() {
            TempoConfig next;
            String refusal;
            try {
                next = recipe.build(snapshot);
                refusal = unusable(base, next);
            } catch (RuntimeException refused) {
                return new Landing(null, String.valueOf(refused.getMessage()));
            }
            if (refusal != null) {
                return new Landing(null, refusal);
            }
            prepare(next);
            return new Landing(next, null);
        }

        // read through the core what the loop asks of a new config, so its first tick finds it
        // kept; unusable has read its speed levels and turn caps.
        private void prepare(TempoConfig next) {
            try {
                ConfigHandle.of(next).angularCeilings();
            } catch (RuntimeException notNow) {
                // the loop reads what it needs
            }
            if (comparisons.isEmpty()) {
                return;
            }
            inputs.under(next).run(() -> {
                for (Runnable comparison : comparisons) {
                    try {
                        comparison.run();
                    } catch (RuntimeException notNow) {
                        // the loop compares this route itself
                    }
                }
                return null;
            });
        }
    }

    /**
     * whether a route built under {@code a} plans as one built under {@code b} would: the same
     * speed limits, the module values they derive from, arrival tolerances, follower lag,
     * obstacle gap, chassis rotation limits, replanning, terrain caps and stated background
     * planning, which decides the runtime's planning mode. Follower gains are left out; a running
     * route takes those live.
     */
    public static boolean samePlanning(TempoConfig a, TempoConfig b) {
        if (a == b) {
            return true;
        }
        if (a == null || b == null) {
            return false;
        }
        return sameLimits(a.constraints(), b.constraints())
            && Double.compare(a.defaultTranslationToleranceM(), b.defaultTranslationToleranceM()) == 0
            && Double.compare(a.defaultRotationToleranceRad(), b.defaultRotationToleranceRad()) == 0
            && Double.compare(a.obstacleMarginM(), b.obstacleMarginM()) == 0
            && Double.compare(a.maxAngularVelocityRadps(), b.maxAngularVelocityRadps()) == 0
            && Double.compare(a.maxAngularAccelerationRadps2(), b.maxAngularAccelerationRadps2()) == 0
            && sameReplanning(a.replanSettings(), b.replanSettings())
            && a.backgroundPlanning().equals(b.backgroundPlanning())
            && Double.compare(a.followerLatencyS(), b.followerLatencyS()) == 0
            && sameTerrain(a.terrain(), b.terrain())
            && sameModule(a.moduleConfig(), b.moduleConfig());
    }

    /**
     * the limits compared field by field, as {@link #sameGains}: a record's {@code equals} links
     * an invokedynamic bootstrap the first time it runs, 35 to 79 ms of a roboRIO loop
     * (2026-11-23).
     */
    public static boolean sameLimits(TrajectoryConstraints a, TrajectoryConstraints b) {
        return Double.compare(a.maxVelocityMps(), b.maxVelocityMps()) == 0
            && Double.compare(a.maxAccelerationMps2(), b.maxAccelerationMps2()) == 0
            && Double.compare(a.maxCentripetalMps2(), b.maxCentripetalMps2()) == 0
            && Double.compare(a.startVelocityMps(), b.startVelocityMps()) == 0
            && Double.compare(a.endVelocityMps(), b.endVelocityMps()) == 0
            && Double.compare(a.maxSteerRateRadps(), b.maxSteerRateRadps()) == 0
            && Double.compare(a.maxAngularVelocityRadS(), b.maxAngularVelocityRadS()) == 0
            && Double.compare(a.maxAngularAccelerationRadS2(),
                b.maxAngularAccelerationRadS2()) == 0;
    }

    private static boolean samePoints(List<Point2d> a, List<Point2d> b) {
        if (a.size() != b.size()) {
            return false;
        }
        for (int i = 0; i < a.size(); i++) {
            if (Double.compare(a.get(i).xM(), b.get(i).xM()) != 0
                    || Double.compare(a.get(i).yM(), b.get(i).yM()) != 0) {
                return false;
            }
        }
        return true;
    }

    /** the replanning settings compared field by field, null equal to null; see above. */
    public static boolean sameReplanning(ReplanSettings a, ReplanSettings b) {
        if (a == null || b == null) {
            return a == b;
        }
        return a.enabled() == b.enabled()
            && Double.compare(a.trackingErrorThresholdM(), b.trackingErrorThresholdM()) == 0
            && Double.compare(a.minIntervalS(), b.minIntervalS()) == 0
            && Double.compare(a.blendDurationS(), b.blendDurationS()) == 0
            && a.asyncReplan() == b.asyncReplan()
            && a.mode() == b.mode();
    }

    private static boolean sameTerrain(TerrainConfigs a, TerrainConfigs b) {
        return Double.compare(a.defaultCapMps(), b.defaultCapMps()) == 0
            && a.perIdCapMps().equals(b.perIdCapMps());
    }

    // null where a config keeps no swerve hardware
    private static boolean sameModule(ModuleConfigs a, ModuleConfigs b) {
        if (a == null || b == null) {
            return a == b;
        }
        return Double.compare(a.wheelCof(), b.wheelCof()) == 0
            && Double.compare(a.maxDriveSpeedMps(), b.maxDriveSpeedMps()) == 0
            && Double.compare(a.driveCurrentLimitA(), b.driveCurrentLimitA()) == 0
            && a.supplyCurrentLimitA().equals(b.supplyCurrentLimitA());
    }

    /**
     * whether a route built under {@code a} is the route one built under {@code b} would be,
     * where its serialized route cannot be compared: {@link #samePlanning}, and the footprint,
     * its radius, where the follower latency came from and the six gains, which the route
     * carries too.
     */
    public static boolean sameRouteInputs(TempoConfig a, TempoConfig b) {
        if (a == b) {
            return true;
        }
        if (!samePlanning(a, b)) {
            return false;
        }
        return samePoints(Point2d.ofAll(a.footprint().vertices()),
                Point2d.ofAll(b.footprint().vertices()))
            && Double.compare(a.robotRadiusM(), b.robotRadiusM()) == 0
            && a.followerLatencyEstimated() == b.followerLatencyEstimated()
            && a.followerLatencyCalibrated() == b.followerLatencyCalibrated()
            && sameGains(a.gains(), b.gains());
    }

    /**
     * the six gains compared field by field, null equal to nothing: a record's {@code equals}
     * links an invokedynamic bootstrap the first time a robot loop runs it.
     */
    public static boolean sameGains(FollowerGains a, FollowerGains b) {
        return a != null && b != null
            && Double.compare(a.kpXy(), b.kpXy()) == 0
            && Double.compare(a.kiXy(), b.kiXy()) == 0
            && Double.compare(a.kdXy(), b.kdXy()) == 0
            && Double.compare(a.kpTheta(), b.kpTheta()) == 0
            && Double.compare(a.kiTheta(), b.kiTheta()) == 0
            && Double.compare(a.kdTheta(), b.kdTheta()) == 0;
    }

    /** forget the rate limit and any rebuild. A test seam. */
    public static synchronized void resetForTesting() {
        polled = false;
        polls = 0L;
        lastPollS = 0.0;
        flight = null;
        overtaken = false;
        queued = null;
        queuedFor = null;
        directGains = null;
        WARMED.clear();
    }
}
