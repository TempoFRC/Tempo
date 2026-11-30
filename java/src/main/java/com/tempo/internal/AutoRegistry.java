package com.tempo.internal;

import com.tempo.Auto;
import com.tempo.internal.commands.Frameworks;
import com.tempo.internal.commands.Lifecycle;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import java.util.ArrayList;
import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Objects;
import java.util.function.BiConsumer;
import java.util.function.BiFunction;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;

/**
 * the autos {@code TempoAutos} knows by name, the choosers built from them, and the pick Tempo
 * pre-plans while the robot is disabled.
 *
 * <p>A named auto registers itself as it is made: a {@code Setlist} through its
 * constructor, a {@code Composer} through the start methods of {@code Composer.named(...)}.
 * Registration by hand marks an entry as kept, so turning auto-registration off removes
 * only what registered itself. A name holds one auto. The same auto again is ignored.
 * Another auto made under a taken name waits until the registry is next read, a chooser is
 * built, a pre-planning loop runs, or both autos have frozen; then it is compared by
 * content with the auto holding the name and dropped when they would run the same. When they
 * would not, a call robot code makes before the robot is first enabled refuses it by throwing.
 * A robot loop never throws, and nothing throws once the robot has been enabled: the clash is
 * printed once for the name and the first auto keeps it. The comparison waits because a Setlist is empty as it is constructed
 * and a Composer is named before its legs.
 *
 * <p>Pre-planning follows one pick: the selection of the chooser that changed last, or of the
 * newest chooser, or what a {@code prePlan} supplier answers. While the robot is disabled each
 * loop warms the root that pick's {@code start()} runs, on the loop that runs it:
 * {@code Tempo.update()} for a drivetrain given without a subsystem, the command scheduler's
 * loop otherwise, whose root {@code schedule()} runs too. The root is pinned in
 * {@code WarmSelection}, so it never goes stale; a new pick unpins the old one, whose warmed
 * state then frees as any deselected auto's does. Enabling unpins it and
 * leaves the warmed state for the auto's start to adopt. A chooser's pick is warmed only where
 * {@code PlanningConfigs.warmWhileDisabled} is on; a {@code prePlan} supplier's pick is
 * warmed whatever it says, since robot code asked for it.
 *
 * <p>A team's own chooser of commands is filled by {@link #populate}. It holds one small command
 * per auto, which freezes nothing until it is scheduled or composed. WPILib keeps one
 * {@code onChange} listener per chooser and it stays the team's, so the pick is read from the
 * chooser's selection on each pre-planning loop and mapped back to its auto; a command that is
 * no auto's is a pick of nothing.
 */
public final class AutoRegistry {

    /** the refusals and notices every binding gives, from tests/fixtures/api/autoRegistry.json. */
    public static final String DUPLICATE_NAME =
        "[Tempo] two different autos are named \"%s\"; build it once or rename one";
    public static final String DUPLICATE_NAME_KEPT =
        "[Tempo] two different autos are named \"%s\"; the first one keeps the name. Build the "
            + "auto once or rename one";
    public static final String UNNAMED =
        "[Tempo] this auto has no name; start the Composer with Composer.named(...) or register it with a name";
    public static final String BLANK_NAME = "[Tempo] an auto name must not be blank";
    public static final String DEFAULT_NOT_REGISTERED =
        "[Tempo] a chooser's default must be a registered auto";
    public static final String AUTO_REGISTER_AFTER_CHOOSER =
        "[Tempo] auto registration was turned off after a chooser was built; turn it off before "
            + "building one";
    public static final String PRE_PLAN_FAILED = "[Tempo] could not pre-plan the auto \"%s\": %s";
    public static final String RENAMED_AFTER_CHOOSER =
        "[Tempo] the auto \"%s\" is already on a chooser; give it its final name before building one";
    public static final String NO_COMMAND_FRAMEWORK =
        "[Tempo] no command framework is installed; use TempoAutos.chooser()";

    /** how long a pick whose pre-planning failed waits before it is tried again, seconds. */
    static final double PRE_PLAN_RETRY_S = 1.0;

    /** what the registry asks of Tempo's own autos; installed by Setlist. */
    public interface Warmer {
        /**
         * {@code auto}'s content as a string two autos share exactly when they would run the
         * same: freezing it if it is not frozen. Null for an auto Tempo did not build.
         */
        String fingerprint(Auto auto);

        /** whether {@code auto} is a Tempo auto already frozen. */
        boolean frozen(Auto auto);

        /** whether {@code auto} is frozen only by a step ahead of a pick ({@link FreezeAhead}). */
        boolean frozenAhead(Auto auto);

        /**
         * warm and pin the root {@code auto}'s start runs, when that root runs on the loop
         * ticking now: {@code Tempo.update()}'s ({@code fromUpdate}) or the scheduler's.
         * Returns whether this loop warmed it.
         */
        boolean warm(Auto auto, boolean fromUpdate);

        /**
         * freeze {@code auto}, a Setlist or a Composer, as its first pre-plan would; any other
         * auto has nothing to freeze. A registered auto's freeze builds its runtimes ahead
         * ({@link AutoRegistry#frozen}).
         */
        void freeze(Auto auto);

        /**
         * whether the root {@link #warm} warms for {@code auto} on the loop ticking now is made,
         * so warming it freezes and compiles nothing; true for an auto with nothing to make and
         * where that loop does not warm it.
         */
        boolean readyToWarm(Auto auto, boolean fromUpdate);

        /**
         * on a helper thread, freeze {@code auto} and make what of that root needs no loop
         * ({@link AutoRegistry#tick}).
         */
        void readyOffLoop(Auto auto, boolean fromUpdate);

        /** make the root {@link #warm} warms for {@code auto} on the loop ticking now. */
        void compile(Auto auto, boolean fromUpdate);

        /**
         * whether the pre-planning of the root {@link #warm} warms for {@code auto} is complete.
         * An auto Tempo did not build never is.
         */
        boolean prePlanned(Auto auto);

        /** unpin every root pinned for pre-planning, leaving what they warmed. */
        void unpinAll();

        /** run {@code action} as each loop of the scheduler autos are scheduled on starts. */
        void onSchedulerLoop(Runnable action);

        /**
         * build the runtimes of the run {@code auto}'s start begins, with no plans, on the
         * background helper, and again after each of its runs. Only for a frozen auto.
         */
        void prebuild(Auto auto);

        /**
         * a command listed as {@code name} that runs the root {@code auto}'s schedule runs,
         * made without freezing {@code auto}; null for an auto that is not one of Tempo's.
         */
        Lifecycle option(String name, Auto auto);
    }

    /** which autos a chooser lists. */
    public record Filter(boolean setlists, boolean composers, java.util.regex.Pattern named) {
        public static final Filter ALL = new Filter(false, false, null);

        boolean accepts(String name, Auto auto) {
            if (setlists || composers) {
                boolean setlist = auto instanceof com.tempo.wpi.Setlist;
                boolean composer = auto instanceof com.tempo.Composer;
                if (!((setlists && setlist) || (composers && composer))) return false;
            }
            return named == null || named.matcher(name).matches();
        }
    }

    private static final class Entry {
        final Auto auto;
        // registered by hand: auto-registration turned off keeps it.
        boolean kept;

        Entry(Auto auto, boolean kept) {
            this.auto = auto;
            this.kept = kept;
        }
    }

    /** who compares the autos waiting under a taken name ({@link #resolve}). */
    private enum Compare { AT_FREEZE, ON_LOOP, BY_CALL }

    /** an auto made under a name another auto holds, waiting to be compared with it. */
    private record Pending(String name, Auto auto, boolean kept) {}

    /**
     * a chooser the registry keeps listing autos on: one it built, which holds the autos, or a
     * team's own, which holds a command for each.
     */
    private static final class Chooser {
        // what a second populate of the same chooser is recognized by.
        final Object identity;
        final Filter filter;
        final BiConsumer<String, Object> adder;
        // what this chooser holds for an auto; null for an auto it cannot list.
        final BiFunction<String, Auto, Object> value;
        final Supplier<Auto> pick;
        // a team's own chooser, whose one onChange listener stays the team's.
        final boolean populated;
        final List<String> options = new ArrayList<>();

        Chooser(Object identity, Filter filter, BiConsumer<String, Object> adder,
                BiFunction<String, Auto, Object> value, Supplier<Auto> pick, boolean populated) {
            this.identity = identity;
            this.filter = filter;
            this.adder = adder;
            this.value = value;
            this.pick = pick;
            this.populated = populated;
        }

        void offer(String name, Auto auto) {
            if (!filter.accepts(name, auto) || options.contains(name)) return;
            Object option = value.apply(name, auto);
            if (option == null) return;
            options.add(name);
            adder.accept(name, option);
        }
    }

    private static final Map<String, Entry> ENTRIES = new LinkedHashMap<>();
    private static final List<Pending> PENDING = new ArrayList<>();
    // the waiting autos whose clash a freeze has reported already.
    private static final List<Pending> REPORTED = new ArrayList<>();
    // whether the robot has been seen enabled since the program started; never cleared.
    private static volatile boolean enabledOnce;
    // set on the thread comparing waiting autos.
    private static final ThreadLocal<Boolean> RESOLVING = ThreadLocal.withInitial(() -> false);
    // the names whose clash the console has printed.
    private static final java.util.Set<String> REPORTED_NAMES = new java.util.HashSet<>();
    // a number for each object a content key can only compare by identity; holding the
    // object keeps its number from being handed to another.
    private static final Map<Object, Integer> IDENTITIES = new java.util.IdentityHashMap<>();
    private static final List<Chooser> CHOOSERS = new ArrayList<>();
    // the auto of each command listed on a team's own chooser.
    private static final Map<Object, Auto> OPTION_AUTOS = new java.util.IdentityHashMap<>();
    // the name each auto was made with, registered or not.
    private static final Map<Auto, String> OWN_NAMES = new java.util.WeakHashMap<>();
    private static boolean autoRegister = true;
    private static Warmer warmer;
    private static BooleanSupplier disabled = edu.wpi.first.wpilibj.RobotState::isDisabled;

    // the pick Tempo pre-plans and where it comes from.
    private static Supplier<Auto> source;
    // whether source is a supplier robot code handed to prePlan, which warms its pick whatever
    // PlanningConfigs.warmWhileDisabled says; a chooser's pick follows the setting.
    private static boolean explicitSource;
    private static Auto pinned;
    // the pick whose pre-planning failed, tried again PRE_PLAN_RETRY_S after failedAtS; its
    // notice prints once.
    private static Auto failed;
    private static double failedAtS;
    // the pick the last pre-planning loop warmed.
    private static Auto warmedPick;
    // the autos registered when the first pre-planning loop ran, in registration order, that
    // later loops have yet to freeze and build ahead of their pick; null until that loop. An auto
    // registered later freezes as it is picked, since robot code may still be writing it.
    private static List<Auto> ahead;
    // whether the helper threads are idle, a step ahead's gate: Background.idle(), or a test's.
    private static BooleanSupplier helpersIdle = Background::idle;
    // set on the thread running a freeze ahead of a pick, whose build a later loop starts; a
    // freeze on any other thread builds as it always does.
    private static final ThreadLocal<Boolean> DEFERRING_BUILDS =
        ThreadLocal.withInitial(() -> false);
    private static final java.util.function.DoubleSupplier MONOTONIC =
        () -> System.nanoTime() * 1e-9;
    private static java.util.function.DoubleSupplier clock = MONOTONIC;
    private static final Runnable SCHEDULER_TICK = () -> tick(false);
    // the work readying a pick's first pre-plan off the loop, and the pick it readies: the pick
    // stays readied while it stays picked, so a pick whose work failed is not handed over again.
    private static Background.Task<Boolean> readying;
    private static Auto readiedPick;
    // whether the next loop hands the readied pick's work over
    private static boolean handOverNext;
    // the pick whose freeze off the loop left the runtimes a registered auto builds ahead to a
    // loop, which builds them before it warms the pick.
    private static Auto buildsDue;

    private AutoRegistry() {}

    /** install the root warmer; Setlist calls this once from its static initializer. */
    public static synchronized void installWarmer(Warmer installed) {
        warmer = Objects.requireNonNull(installed, "warmer");
    }

    /**
     * {@code auto} was made with {@code name}: register it unless auto-registration is off or it
     * is already registered by hand.
     */
    public static synchronized void declared(String name, Auto auto) {
        requireName(name);
        if (!autoRegister || hasKeptName(auto)) {
            OWN_NAMES.put(auto, name);
            return;
        }
        add(name, auto, false);
        OWN_NAMES.put(auto, name);
    }

    /**
     * register {@code auto} by hand under {@code name}, or under the name it was made with when
     * {@code name} is null. A name given here replaces the name it registered itself under.
     */
    public static synchronized void register(String name, Auto auto) {
        Objects.requireNonNull(auto, "auto");
        if (name == null) {
            name = OWN_NAMES.get(auto);
            if (name == null) throw new IllegalArgumentException(UNNAMED);
        }
        requireName(name);
        Entry existing = ENTRIES.get(name);
        if (existing != null && existing.auto == auto) {
            existing.kept = true;
            return;
        }
        if (existing == null) {
            for (Map.Entry<String, Entry> entry : ENTRIES.entrySet()) {
                if (entry.getValue().auto == auto && !entry.getValue().kept) {
                    requireUnlisted(entry.getKey());
                }
            }
            ENTRIES.values().removeIf(entry -> entry.auto == auto && !entry.kept);
        }
        add(name, auto, true);
    }

    /** turn auto-registration on or off; off removes every auto that registered itself. */
    public static synchronized void autoRegister(boolean enabled) {
        if (!enabled) {
            for (Map.Entry<String, Entry> entry : ENTRIES.entrySet()) {
                if (entry.getValue().kept) continue;
                for (Chooser chooser : CHOOSERS) {
                    if (chooser.options.contains(entry.getKey())) {
                        throw new IllegalStateException(AUTO_REGISTER_AFTER_CHOOSER);
                    }
                }
            }
            ENTRIES.values().removeIf(entry -> !entry.kept);
            PENDING.removeIf(pending -> !pending.kept);
        }
        autoRegister = enabled;
    }

    public static List<String> names() {
        resolve(Compare.BY_CALL);
        synchronized (AutoRegistry.class) {
            return List.copyOf(ENTRIES.keySet());
        }
    }

    public static Auto get(String name) {
        resolve(Compare.BY_CALL);
        synchronized (AutoRegistry.class) {
            Entry entry = ENTRIES.get(name);
            return entry == null ? null : entry.auto;
        }
    }

    public static List<Auto> all() {
        resolve(Compare.BY_CALL);
        synchronized (AutoRegistry.class) {
            List<Auto> autos = new ArrayList<>();
            for (Entry entry : ENTRIES.values()) autos.add(entry.auto);
            return Collections.unmodifiableList(autos);
        }
    }

    /**
     * {@code auto} has frozen: compare every waiting same-name pair whose autos are both frozen.
     * A pair with an auto still being written waits, so comparing never freezes it early.
     */
    public static void frozen(Auto auto) {
        // a step ahead of a pick compares nothing, since robot code never asked for its freeze
        if (!FreezeAhead.inStep()) resolve(Compare.AT_FREEZE);
        Warmer installed;
        synchronized (AutoRegistry.class) {
            installed = warmer;
            boolean registered = false;
            for (Entry entry : ENTRIES.values()) {
                registered |= entry.auto == auto;
            }
            if (!registered) return;
        }
        prebuild(installed, auto);
    }

    /**
     * build the runtimes of every registered auto that is frozen ahead of its runs, with no
     * plans, so a start nobody warmed adopts them: Tempo calls this as it is configured. An auto
     * frozen later is built as it freezes.
     */
    public static void prebuildAll() {
        Warmer installed;
        List<Auto> autos = new ArrayList<>();
        synchronized (AutoRegistry.class) {
            installed = warmer;
            for (Entry entry : ENTRIES.values()) autos.add(entry.auto);
        }
        for (Auto auto : autos) prebuild(installed, auto);
    }

    /**
     * build {@code auto}'s runtimes ahead of its runs where it is frozen and its drivetrain is
     * bound; an auto that cannot be built now is built by its warm-up or its start instead.
     * Nothing is built ahead where the config turns warming while disabled off.
     */
    private static void prebuild(Warmer installed, Auto auto) {
        if (DEFERRING_BUILDS.get() || installed == null || !warmsWhileDisabled()) return;
        try {
            if (installed.frozen(auto)) installed.prebuild(auto);
        } catch (RuntimeException | LinkageError notNow) {
            // nothing is built ahead; the auto's warm-up or start builds what it needs.
        }
    }

    /**
     * {@code object}'s identity as part of a content key: the same number for the same object,
     * a different one for every other. A hook that is not one of Tempo's own actions, checks or
     * factories over a shared function is keyed this way, so autos that differ in what they
     * capture or hold are never taken for the same.
     */
    public static synchronized String identity(Object object) {
        if (object == null) return "-";
        return "#" + IDENTITIES.computeIfAbsent(object, key -> IDENTITIES.size() + 1);
    }

    /**
     * compare each auto waiting under a taken name with the auto that holds it: same content
     * is dropped. Different content is refused by throwing only {@code BY_CALL}, from the calls
     * robot code makes, until the robot is first enabled ({@link #enabledOnce()}): a throw
     * there is seen as the robot starts up. A pre-planning loop ({@code ON_LOOP}), and a call
     * once the robot has been enabled, throw nothing, since a throw out of the robot loop or
     * out of {@code disabledInit} between autonomous and teleop ends the robot program: they
     * print the clash once for the name, drop the waiting auto and leave the name with the
     * first. Both freeze autos to compare them, and where nothing throws an auto that cannot
     * freeze counts as different. A freeze ({@code AT_FREEZE}) compares only pairs already frozen, prints
     * a clash the same way and leaves the auto waiting for the next of the others.
     */
    private static void resolve(Compare how) {
        // comparing freezes autos, and a freeze asks for a comparison of its own
        if (RESOLVING.get()) return;
        RESOLVING.set(true);
        try {
            resolveWaiting(how);
        } finally {
            RESOLVING.set(false);
        }
    }

    private static void resolveWaiting(Compare how) {
        List<Pending> waiting;
        Warmer installed;
        enabledOnce();
        synchronized (AutoRegistry.class) {
            if (PENDING.isEmpty()) return;
            waiting = List.copyOf(PENDING);
            installed = warmer;
        }
        boolean atFreeze = how == Compare.AT_FREEZE;
        for (Pending pending : waiting) {
            Auto holder;
            synchronized (AutoRegistry.class) {
                if (!PENDING.contains(pending)) continue;
                Entry entry = ENTRIES.get(pending.name);
                if (entry == null) {
                    PENDING.remove(pending);
                    REPORTED.remove(pending);
                    add(pending.name, pending.auto, pending.kept);
                    continue;
                }
                holder = entry.auto;
                if (atFreeze && REPORTED.contains(pending)) continue;
            }
            if (atFreeze && (installed == null || !robotFrozen(installed, holder)
                    || !robotFrozen(installed, pending.auto))) {
                continue;
            }
            boolean same;
            if (how == Compare.ON_LOOP || enabledOnce()) {
                try {
                    same = sameContent(installed, holder, pending.auto);
                } catch (RuntimeException | LinkageError unreadable) {
                    // an auto that cannot freeze cannot be the auto holding the name.
                    same = false;
                }
            } else {
                // before the first enable a freeze that fails says why to robot init
                same = sameContent(installed, holder, pending.auto);
            }
            if (!same && atFreeze) {
                synchronized (AutoRegistry.class) {
                    REPORTED.add(pending);
                }
                reportClash(pending.name);
                continue;
            }
            boolean refuse = !same && how == Compare.BY_CALL && !enabledOnce();
            synchronized (AutoRegistry.class) {
                PENDING.remove(pending);
                REPORTED.remove(pending);
                Entry entry = ENTRIES.get(pending.name);
                if (refuse) throw new IllegalStateException(DUPLICATE_NAME.formatted(pending.name));
                if (same && entry != null && pending.kept) entry.kept = true;
            }
            if (!same) reportClash(pending.name);
        }
    }

    private static boolean sameContent(Warmer installed, Auto holder, Auto made) {
        if (installed == null) return false;
        String first = installed.fingerprint(holder);
        return first != null && first.equals(installed.fingerprint(made));
    }

    /** print the clash under {@code name}, the first time the name clashes. */
    private static void reportClash(String name) {
        boolean report;
        synchronized (AutoRegistry.class) {
            report = REPORTED_NAMES.add(name);
        }
        if (report) TempoConsole.err(DUPLICATE_NAME_KEPT.formatted(name));
    }

    /**
     * whether the robot has been enabled since the program started, as far as the registry has
     * seen: it looks on every robot loop, as an auto is made under a taken name, at a freeze
     * and at each call that reads the registry, and a route or auto that starts says so
     * ({@link #autoStarted()}).
     */
    private static boolean enabledOnce() {
        if (!enabledOnce && !robotDisabled()) enabledOnce = true;
        return enabledOnce;
    }

    /**
     * a route or an auto of robot code's is starting, which only an enabled robot does: the
     * robot counts as enabled once from here on. A robot whose own chooser picks its autos
     * and that never calls {@code Tempo.update()} runs no pre-planning loop to see it enabled.
     */
    public static void autoStarted() {
        enabledOnce = true;
    }

    /** whether the robot is disabled; true where the driver station cannot be read. */
    private static boolean robotDisabled() {
        try {
            return disabled.getAsBoolean();
        } catch (RuntimeException | LinkageError unread) {
            return true;
        }
    }

    /** add {@code auto} to a team's own stock chooser under {@code name}. */
    public static void addOption(SendableChooser<Auto> chooser, String name, Auto auto) {
        Choosers.add(Objects.requireNonNull(chooser, "chooser"), name, auto);
    }

    /**
     * a stock chooser of every registered auto {@code filter} accepts, in registration order,
     * with {@code defaultAuto} selected when given. It lists autos registered later as they
     * register, and picking one while disabled pre-plans it.
     */
    public static SendableChooser<Auto> chooser(Auto defaultAuto, Filter filter) {
        Objects.requireNonNull(filter, "filter");
        WpilibVersionGuard.require();
        resolve(Compare.BY_CALL);
        SendableChooser<Auto> made = Choosers.make();
        Chooser chooser = new Chooser(made, filter,
            (name, auto) -> Choosers.add(made, name, (Auto) auto), (name, auto) -> auto,
            () -> Choosers.selected(made), false);
        synchronized (AutoRegistry.class) {
            String defaultName = null;
            if (defaultAuto != null) {
                defaultName = nameOf(defaultAuto);
                if (defaultName == null) throw new IllegalArgumentException(DEFAULT_NOT_REGISTERED);
                chooser.options.add(defaultName);
                Choosers.setDefault(made, defaultName, defaultAuto);
            }
            for (Map.Entry<String, Entry> entry : ENTRIES.entrySet()) {
                chooser.offer(entry.getKey(), entry.getValue().auto);
            }
            CHOOSERS.add(chooser);
            source = chooser.pick;
            explicitSource = false;
        }
        Choosers.onChange(made, AutoRegistry::picked);
        watchSchedulerLoop();
        return made;
    }

    /**
     * list every registered Setlist, Composer and calibration routine on a team's own chooser of
     * commands, in registration order; autos registered later join as they register. The
     * chooser's default stays what robot code set. Nothing freezes: waiting autos are left for
     * the next read or pre-planning loop to compare, since a comparison freezes both. Any other
     * {@link Auto} is not a command and is left off. A chooser given again adds nothing twice.
     * Each chooser holds commands of its own, since WPILib lets a command join one composition.
     *
     * @param identity the chooser, or the function that adds to it
     * @param add adds one option to the chooser
     * @param selected answers the chooser's selection
     */
    public static void populate(Object identity, BiConsumer<String, Object> add,
            Supplier<?> selected) {
        Objects.requireNonNull(identity, "chooser");
        Objects.requireNonNull(add, "addOption");
        Objects.requireNonNull(selected, "selected");
        WpilibVersionGuard.require();
        if (!Frameworks.get().available()) throw new IllegalStateException(NO_COMMAND_FRAMEWORK);
        requireWarmer();
        synchronized (AutoRegistry.class) {
            Chooser chooser = null;
            for (Chooser known : CHOOSERS) {
                if (known.identity == identity) chooser = known;
            }
            if (chooser == null) {
                Map<Auto, Lifecycle> own = new java.util.IdentityHashMap<>();
                chooser = new Chooser(identity, Filter.ALL, add,
                    (name, auto) -> optionFor(own, name, auto),
                    () -> autoOf(selected.get()), true);
                CHOOSERS.add(chooser);
            }
            for (Map.Entry<String, Entry> entry : ENTRIES.entrySet()) {
                chooser.offer(entry.getKey(), entry.getValue().auto);
            }
            source = chooser.pick;
            explicitSource = false;
        }
        watchSchedulerLoop();
    }

    /** the command one chooser lists {@code auto} as, kept in {@code own}; null for none. */
    private static Object optionFor(Map<Auto, Lifecycle> own, String name, Auto auto) {
        Lifecycle option = own.get(auto);
        if (option == null) {
            option = warmer.option(name, auto);
            if (option == null) return null;
            own.put(auto, option);
            OPTION_AUTOS.put(option, auto);
        }
        return option.command();
    }

    /** the auto whose option {@code selected} is; null for any other command. */
    private static synchronized Auto autoOf(Object selected) {
        return OPTION_AUTOS.get(
            selected instanceof Lifecycle.Wrapper wrapper ? wrapper.lifecycle() : selected);
    }

    /** pre-plan what {@code pick} answers while disabled: a chooser Tempo did not build. */
    public static void prePlan(Supplier<Auto> pick) {
        Objects.requireNonNull(pick, "pick");
        resolve(Compare.BY_CALL);
        synchronized (AutoRegistry.class) {
            source = pick;
            explicitSource = true;
        }
        watchSchedulerLoop();
    }

    /** the auto Tempo pre-plans: the current pick, or null when there is none. */
    public static Auto selected() {
        Supplier<Auto> current;
        synchronized (AutoRegistry.class) {
            current = source;
        }
        return current == null ? null : current.get();
    }

    /**
     * whether the active config has Tempo build registered autos ahead and warm the pick while
     * disabled ({@code PlanningConfigs.warmWhileDisabled}); true before Tempo is configured.
     */
    private static boolean warmsWhileDisabled() {
        return !com.tempo.Tempo.isReady() || com.tempo.Tempo.config().warmWhileDisabled();
    }

    /**
     * one loop of pre-planning: unpin when enabled, or when the pick is a chooser's and the
     * config turns warming while disabled off; otherwise follow the pick and warm it if its
     * start runs on this loop. A {@code prePlan} supplier's pick warms whatever the config
     * says. A loop that warms a pick it warmed before, once that pick is pre-planned, freezes and
     * builds ahead one of the autos registered before the first pre-planning loop.
     * {@code Tempo.update()} calls this with
     * {@code fromUpdate} true, the scheduler's loop with false. On a robot that never calls
     * {@code Tempo.update()}, the scheduler's loop also warms the root {@code Tempo.update()}
     * runs, which a drivetrain bound without its subsystem starts on.
     */
    public static void tick(boolean fromUpdate) {
        boolean standsIn = false;
        synchronized (AutoRegistry.class) {
            if (fromUpdate) {
                updateTicks++;
            } else {
                standsIn = schedulerTicked && updateTicks == updateTicksSeen;
                schedulerTicked = true;
                updateTicksSeen = updateTicks;
                schedulerStandsIn = standsIn;
            }
        }
        boolean waiting = false;
        try {
            waiting = tickOnce(fromUpdate);
            // a robot that runs the scheduler and never calls Tempo.update() pre-plans the root
            // Tempo.update() would have on the scheduler's loop
            if (standsIn) waiting |= tickOnce(true);
        } finally {
            if (!waiting) loopTicked = true;
        }
    }

    // how many loops of Tempo.update() have pre-planned, how many the scheduler's last loop had
    // seen, and whether the scheduler's loop has run: a scheduler loop that follows another with
    // no Tempo.update() between them stands in for it.
    private static long updateTicks;
    private static long updateTicksSeen;
    private static boolean schedulerTicked;
    private static volatile boolean schedulerStandsIn;

    /**
     * whether the scheduler's loop pre-plans in place of {@code Tempo.update()}, which this
     * robot does not call: its autos can only be scheduled.
     */
    public static boolean schedulerStandsIn() {
        return schedulerStandsIn;
    }

    // a pre-planning loop has run to its end with its pick warmed, or with nothing to ready.
    private static volatile boolean loopTicked;

    /**
     * whether a pre-planning loop has run to its end with nothing left to ready its pick, so the
     * pick's freeze and compile hold no lock a warm-up would wait on or make it wait on. The boot
     * warm-up waits for it before its first throwaway route.
     */
    public static boolean loopTicked() {
        return loopTicked;
    }

    /**
     * one loop of pre-planning; true where it left its pick's first pre-plan to a later loop:
     * the work readying it runs off the loop, or this loop made the root and the next warms it.
     */
    private static boolean tickOnce(boolean fromUpdate) {
        Supplier<Auto> current;
        Warmer installed;
        boolean explicit;
        synchronized (AutoRegistry.class) {
            current = source;
            installed = warmer;
            explicit = explicitSource;
        }
        enabledOnce();
        if (current == null || installed == null) return false;
        if (!disabled.getAsBoolean() || !(explicit || warmsWhileDisabled())) {
            unpin(installed);
            return false;
        }
        resolve(Compare.ON_LOOP);
        Auto pick = current.get();
        boolean retry;
        synchronized (AutoRegistry.class) {
            if (ahead == null) {
                ahead = new ArrayList<>();
                for (Entry entry : ENTRIES.values()) ahead.add(entry.auto);
            }
            if (pick != pinned) {
                // a pick warmed again only counts on loops it stayed picked.
                warmedPick = null;
                if (pinned != null) installed.unpinAll();
                pinned = pick;
                failed = null;
            }
            if (pick == null) return false;
            retry = pick == failed;
            if (retry && clock.getAsDouble() - failedAtS < PRE_PLAN_RETRY_S) return false;
        }
        boolean warmed;
        try {
            // a loop that waits for its background work, as in replay, freezes and compiles its
            // pick itself, so a run repeats tick for tick
            if (!Background.loopWaits() && !installed.readyToWarm(pick, fromUpdate)) {
                if (readyingOffLoop(installed, pick, fromUpdate)) return true;
                // what is left to make is a root only a loop may make: this loop makes it, and
                // the next warms it
                installed.compile(pick, fromUpdate);
                buildAheadIfDue(installed, pick);
                return true;
            }
            // the builds ahead the freeze off the loop left, on a loop of their own
            readiedOffLoop(pick);
            if (buildAheadIfDue(installed, pick)) return true;
            warmed = installed.warm(pick, fromUpdate);
            synchronized (AutoRegistry.class) {
                if (failed == pick) failed = null;
            }
        } catch (RuntimeException failure) {
            synchronized (AutoRegistry.class) {
                failed = pick;
                failedAtS = clock.getAsDouble();
            }
            if (!retry) {
                String name = nameOf(pick);
                TempoConsole.err(PRE_PLAN_FAILED.formatted(name == null ? "?" : name,
                    failure.getMessage()));
            }
            return false;
        }
        if (!warmed) return false;
        boolean again;
        synchronized (AutoRegistry.class) {
            // a pick this loop warmed again, not for the first time: the loop has room to freeze
            // another auto ahead of its pick.
            again = pick == warmedPick;
            warmedPick = pick;
        }
        // a config that does not build autos ahead takes no steps ahead either
        if (again && warmsWhileDisabled()) {
            FreezeAhead.stepping(new StepAhead(installed, pick));
        }
        return false;
    }

    /**
     * hand {@code pick}'s freeze, and what of its root needs no loop, to the urgent helper, once
     * per pick, on the loop after the one that first sees it; true until that work is done. On a roboRIO the first pre-plan after boot froze and
     * compiled the pick on one loop of 250 to 650 ms, nearly all of it the JVM's first run of
     * that code (2026-11-03). Off the loop, a start that comes meanwhile waits for the freeze and
     * the root as the loop would have. The freeze leaves the runtimes a registered auto builds
     * ahead to the loop that warms the pick ({@link #buildAheadIfDue}), since a scheduled root is
     * made on the loop.
     */
    private static boolean readyingOffLoop(Warmer installed, Auto pick, boolean fromUpdate) {
        Background.Task<Boolean> task;
        boolean handOver = false;
        synchronized (AutoRegistry.class) {
            if (readiedPick != pick) {
                // handed over on the next loop: a loop that first sees a pick may have more of
                // its own to do, such as the first run of the command scheduler, and the helper
                // runs at the loop's priority beside it on a roboRIO's two cores
                readiedPick = pick;
                buildsDue = null;
                readying = null;
                handOverNext = true;
                com.tempo.internal.commands.Lifecycle.restartInputReads();
                return true;
            }
            if (handOverNext) {
                handOverNext = false;
                handOver = true;
            }
            task = readying;
        }
        if (handOver) {
            // team code runs here on the loop, outside this class's lock; the freeze on the
            // helper takes its answers. A robot with many commands reads them over a few loops.
            if (!com.tempo.internal.commands.Lifecycle.readInputsOnLoop()) {
                synchronized (AutoRegistry.class) {
                    handOverNext = true;
                }
                return true;
            }
            LegSuppliers.readOnLoop();
            Background.Task<Boolean> handed =
                Background.submitUrgent(new ReadyOffLoop(installed, pick, fromUpdate));
            synchronized (AutoRegistry.class) {
                readying = handed;
            }
            return true;
        }
        if (task == null) return false;
        if (!task.isDone()) return true;
        synchronized (AutoRegistry.class) {
            if (readying == task) {
                readying = null;
                buildsDue = pick;
            }
        }
        return false;
    }

    /**
     * where the helper's work for {@code pick} has finished, leave its builds ahead due. The
     * helper makes the root {@code Tempo.update()} runs, so the loop finds that pick ready to
     * warm and never asks {@link #readyingOffLoop} again.
     */
    private static void readiedOffLoop(Auto pick) {
        synchronized (AutoRegistry.class) {
            Background.Task<Boolean> task = readying;
            if (task != null && readiedPick == pick && task.isDone()) {
                readying = null;
                buildsDue = pick;
            }
        }
    }

    /** {@link #freezeOneAhead} as a step, a named class for the reason {@link ReadyOffLoop} is. */
    private static final class StepAhead implements Runnable {
        private final Warmer installed;
        private final Auto pick;

        StepAhead(Warmer installed, Auto pick) {
            this.installed = installed;
            this.pick = pick;
        }

        @Override public void run() {
            freezeOneAhead(installed, pick);
        }
    }

    /**
     * the work {@link #readyingOffLoop} hands the urgent helper, a named class: the first lambda
     * a call site makes links on the thread that makes it, which on a roboRIO costs a loop tens
     * of milliseconds.
     */
    private static final class ReadyOffLoop implements Supplier<Boolean> {
        private final Warmer installed;
        private final Auto pick;
        private final boolean fromUpdate;

        ReadyOffLoop(Warmer installed, Auto pick, boolean fromUpdate) {
            this.installed = installed;
            this.pick = pick;
            this.fromUpdate = fromUpdate;
        }

        @Override public Boolean get() {
            DEFERRING_BUILDS.set(true);
            try {
                installed.readyOffLoop(pick, fromUpdate);
                return true;
            } catch (RuntimeException | LinkageError notNow) {
                // the loop freezes the pick again and reports why it cannot
                return false;
            } finally {
                DEFERRING_BUILDS.set(false);
            }
        }
    }

    /**
     * build ahead the runtimes {@code pick}'s freeze off the loop left to this loop; true where
     * it did.
     */
    private static boolean buildAheadIfDue(Warmer installed, Auto pick) {
        synchronized (AutoRegistry.class) {
            if (buildsDue != pick) return false;
            buildsDue = null;
            boolean registered = false;
            for (Entry entry : ENTRIES.values()) registered |= entry.auto == pick;
            if (!registered) return false;
        }
        prebuild(installed, pick);
        return true;
    }

    /** whether {@code auto} is frozen by robot code's own use, not only by a step ahead. */
    private static boolean robotFrozen(Warmer installed, Auto auto) {
        return installed.frozen(auto) && !installed.frozenAhead(auto);
    }

    /**
     * freeze {@code auto} on this loop and leave the runtimes a registered freeze builds ahead
     * ({@link #frozen}) to a later loop's step.
     */
    private static void freezeDeferringBuilds(Auto auto) {
        Warmer installed;
        synchronized (AutoRegistry.class) {
            installed = warmer;
        }
        DEFERRING_BUILDS.set(true);
        try {
            if (installed != null) installed.freeze(auto);
        } finally {
            DEFERRING_BUILDS.set(false);
        }
    }

    /**
     * take one step ahead of a pick for the next auto registered before the first pre-planning
     * loop: freeze it, as its first pick would, or, frozen, compile its root and start building
     * its runtimes. A first pick of it then warms a compiled root whose runtimes are already
     * being built; one that froze inside another, such as a named Composer a Setlist drives, is
     * built ahead too, and one already built finds nothing left to build. A freeze and a compile
     * each hold a loop, and on a roboRIO together overran one (2026-10-28). So a loop takes one
     * step, only once {@code pick} is pre-planned, so its own plans never queue behind these
     * builds, only while the helper threads are idle, so no step competes with another's builds,
     * and never on a loop that warms a new pick. Python and C++ freeze ahead the same way.
     */
    private static void freezeOneAhead(Warmer installed, Auto pick) {
        synchronized (AutoRegistry.class) {
            if (ahead == null || ahead.isEmpty()) return;
        }
        if (!helpersIdle.getAsBoolean()) return;
        try {
            if (!installed.prePlanned(pick)) return;
        } catch (RuntimeException unknown) {
            // a pick that cannot say how it stands leaves the others to their picks.
            return;
        }
        while (true) {
            Auto next;
            synchronized (AutoRegistry.class) {
                if (ahead.isEmpty()) return;
                next = ahead.remove(0);
                // the pick is warmed already, and an auto no longer registered is no pick's.
                boolean registered = false;
                for (Entry entry : ENTRIES.values()) registered |= entry.auto == next;
                if (next == pick || !registered) continue;
            }
            try {
                if (!installed.frozen(next)) {
                    // the freeze alone this loop; its build on a later one.
                    freezeDeferringBuilds(next);
                    // an auto Tempo did not build has nothing to freeze or build
                    if (!installed.frozen(next)) continue;
                    synchronized (AutoRegistry.class) {
                        ahead.add(0, next);
                    }
                    return;
                }
                prebuild(installed, next);
            } catch (RuntimeException notNow) {
                // the auto's pick freezes it again and reports why it cannot.
            }
            return;
        }
    }

    private static void picked(Auto pick) {
        synchronized (AutoRegistry.class) {
            for (Chooser chooser : CHOOSERS) {
                if (!chooser.populated && chooser.pick.get() == pick) {
                    source = chooser.pick;
                    explicitSource = false;
                    break;
                }
            }
        }
    }

    private static void unpin(Warmer installed) {
        boolean had;
        synchronized (AutoRegistry.class) {
            had = pinned != null;
            pinned = null;
            failed = null;
            // the next disabled loop warms its pick as new.
            warmedPick = null;
        }
        if (had) installed.unpinAll();
    }

    private static void watchSchedulerLoop() {
        requireWarmer().onSchedulerLoop(SCHEDULER_TICK);
    }

    /** the installed warmer, loading the class that installs it where none has yet. */
    private static Warmer requireWarmer() {
        Warmer installed;
        synchronized (AutoRegistry.class) {
            installed = warmer;
        }
        if (installed == null) {
            try {
                Class.forName("com.tempo.wpi.Setlist");
            } catch (ClassNotFoundException e) {
                throw new IllegalStateException("Setlist class unavailable", e);
            }
            synchronized (AutoRegistry.class) {
                installed = warmer;
            }
        }
        return installed;
    }

    /** the name {@code auto} is registered under, the first when there are several. */
    public static synchronized String nameOf(Auto auto) {
        for (Map.Entry<String, Entry> entry : ENTRIES.entrySet()) {
            if (entry.getValue().auto == auto) return entry.getKey();
        }
        return null;
    }

    private static boolean hasKeptName(Auto auto) {
        for (Entry entry : ENTRIES.values()) {
            if (entry.auto == auto && entry.kept) return true;
        }
        return false;
    }

    /**
     * register {@code auto} under {@code name}; under a name another auto holds it waits to be
     * compared with that one.
     */
    private static void add(String name, Auto auto, boolean kept) {
        Entry existing = ENTRIES.get(name);
        if (existing != null) {
            if (existing.auto != auto) {
                for (Pending pending : PENDING) {
                    if (pending.name.equals(name) && pending.auto == auto) return;
                }
                PENDING.add(new Pending(name, auto, kept));
                enabledOnce();
                return;
            }
            existing.kept |= kept;
            return;
        }
        ENTRIES.put(name, new Entry(auto, kept));
        for (Chooser chooser : CHOOSERS) chooser.offer(name, auto);
    }

    /** refuse to move {@code name} off the registry while a chooser lists it. */
    private static void requireUnlisted(String name) {
        for (Chooser chooser : CHOOSERS) {
            if (chooser.options.contains(name)) {
                throw new IllegalStateException(RENAMED_AFTER_CHOOSER.formatted(name));
            }
        }
    }

    /** Validate an auto name before its route is constructed. */
    public static String requireName(String name) {
        if (name == null || name.isBlank()) throw new IllegalArgumentException(BLANK_NAME);
        return name;
    }

    /** the names of the autos waiting to be compared, in order: a test seam. */
    public static synchronized List<String> pendingForTesting() {
        List<String> names = new ArrayList<>();
        for (Pending pending : PENDING) names.add(pending.name);
        return names;
    }

    /** the option names {@code chooser} lists, in order: a test seam. */
    public static synchronized List<String> optionsForTesting(Object chooser) {
        for (Chooser known : CHOOSERS) {
            if (known.identity == chooser) return List.copyOf(known.options);
        }
        return List.of();
    }

    /** the pick pinned for pre-planning, or null: a test seam. */
    public static synchronized Auto pinnedForTesting() {
        return pinned;
    }

    /** the clock a failed pre-plan's retry waits on, seconds: a test seam. */
    public static synchronized void setClockForTesting(java.util.function.DoubleSupplier testClock) {
        clock = Objects.requireNonNull(testClock, "testClock");
    }

    /** whether the robot counts as disabled for pre-planning: a test seam. */
    public static synchronized void setDisabledForTesting(BooleanSupplier testDisabled) {
        disabled = Objects.requireNonNull(testDisabled, "testDisabled");
    }

    /** answer whether the helper threads are idle from {@code idle}, for a test. */
    public static synchronized void setHelpersIdleForTesting(BooleanSupplier idle) {
        helpersIdle = idle;
    }

    /** forget every auto, chooser and pick, and turn auto-registration back on. */
    public static void resetForTesting() {
        Warmer installed;
        FreezeAhead.resetForTesting();
        synchronized (AutoRegistry.class) {
            ENTRIES.clear();
            PENDING.clear();
            REPORTED.clear();
            REPORTED_NAMES.clear();
            enabledOnce = false;
            IDENTITIES.clear();
            OWN_NAMES.clear();
            CHOOSERS.clear();
            OPTION_AUTOS.clear();
            autoRegister = true;
            source = null;
            explicitSource = false;
            pinned = null;
            failed = null;
            failedAtS = 0.0;
            warmedPick = null;
            ahead = null;
            readying = null;
            readiedPick = null;
            handOverNext = false;
            com.tempo.internal.commands.Lifecycle.restartInputReads();
            buildsDue = null;
            updateTicks = 0;
            updateTicksSeen = 0;
            schedulerTicked = false;
            schedulerStandsIn = false;
            helpersIdle = Background::idle;
            clock = MONOTONIC;
            disabled = edu.wpi.first.wpilibj.RobotState::isDisabled;
            installed = warmer;
        }
        loopTicked = false;
        if (installed != null) installed.unpinAll();
    }
}
