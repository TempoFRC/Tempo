package com.tempo.wpi;

import com.tempo.Condition;
import com.tempo.internal.ComposerAccess;
import com.tempo.internal.commands.Lifecycle;
import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import java.util.Objects;
import java.util.Set;
import java.util.TreeMap;
import java.util.function.BooleanSupplier;

/**
 * the commands one run of a path carries: those written before any {@code at(n)} cover the
 * whole run, and each {@code at(n)} scopes the commands after it to the drive to waypoint n
 * (counted from 1) until the next {@code at}. Checked as each command is written; whether
 * waypoint n exists is
 * checked when the Setlist freezes, once the path's legs are known.
 */
final class RunCommands {
    // the refusals of a missing argument, worded alike in every binding.
    static final String PATH_MISSING = "[Tempo] a path is required here; got none";
    static final String COMMAND_MISSING = "[Tempo] a run's command is required here; got none";
    static final String CONDITION_MISSING =
        "[Tempo] a run's condition is required here; got none";
    static final String CHECK_MISSING = "[Tempo] an end check is required here; got none";
    static final String GIVE_UP_MISSING = "[Tempo] a give-up time is required here; got none";
    static final String RUN_MISSING =
        "[Tempo] a command or a Setlist is required here; got none";
    static final String WAIT_MISSING = "[Tempo] a wait time is required here; got none";

    // the conditions measured along one leg, which only a leg's commands can use.
    private static final Set<String> LEG_ONLY_KINDS =
        Set.of("REMAINING", "PASSED", "ENTERED", "EXITED");

    /** the run's step's answer to whether one of its runWhile commands is running. */
    static final class Watching {
        volatile java.util.function.Predicate<Lifecycle> test = command -> false;
    }

    /** one scope's commands: the whole run's, or one leg's. */
    static final class Scope {
        final List<Lifecycle> runBefore = new ArrayList<>();
        final List<Lifecycle> runAfter = new ArrayList<>();
        final List<ComposerAccess.RunTrigger> triggers = new ArrayList<>();
        // runWhile hooks: the state each watches and the command it runs while it holds.
        final List<ComposerAccess.RunTrigger> whiles = new ArrayList<>();
        // whether a runWhile command is running in the run's step now, as the route takes the
        // watch over from the connecting drive; the step that runs the scope sets its test.
        Watching watching = new Watching();
        BooleanSupplier endWhen;
        Double giveUpAfterS;
        Lifecycle runOnFailure;

        Scope copy() {
            Scope copy = new Scope();
            copy.runBefore.addAll(runBefore);
            copy.runAfter.addAll(runAfter);
            copy.triggers.addAll(triggers);
            copy.whiles.addAll(whiles);
            copy.watching = watching;
            copy.endWhen = endWhen;
            copy.giveUpAfterS = giveUpAfterS;
            copy.runOnFailure = runOnFailure;
            return copy;
        }

        boolean isEmpty() {
            return runBefore.isEmpty() && runAfter.isEmpty()
                && triggers.isEmpty() && whiles.isEmpty() && endWhen == null
                && giveUpAfterS == null
                && runOnFailure == null;
        }

        /** every command of this scope, in the order the kinds are named. */
        List<Lifecycle> commands() {
            List<Lifecycle> all = new ArrayList<>(runBefore);
            for (ComposerAccess.RunTrigger trigger : triggers) all.add(trigger.command());
            for (ComposerAccess.RunTrigger trigger : whiles) all.add(trigger.command());
            all.addAll(runAfter);
            if (runOnFailure != null) all.add(runOnFailure);
            return all;
        }
    }

    final Scope whole = new Scope();
    // leg number (from 1) -> that leg's commands, in leg order.
    final Map<Integer, Scope> legs = new TreeMap<>();
    private Scope scope = whole;

    boolean isEmpty() {
        return whole.isEmpty() && legs.values().stream().allMatch(Scope::isEmpty);
    }

    void at(int n) {
        if (n < 1) {
            throw new IllegalArgumentException("[Tempo] .at(n) counts waypoints from 1; got " + n);
        }
        scope = legs.computeIfAbsent(n, ignored -> new Scope());
    }

    void runBefore(Lifecycle command) {
        scope.runBefore.add(Objects.requireNonNull(command, COMMAND_MISSING));
    }

    void run(double from, double to, Lifecycle command) {
        if (!Double.isFinite(from) || !Double.isFinite(to)
                || from < 0.0 || to < from || to > 1.0) {
            throw new IllegalArgumentException("[Tempo] a run window must satisfy 0 <= from <= to <= 1");
        }
        Objects.requireNonNull(command, COMMAND_MISSING);
        scope.triggers.add(new ComposerAccess.RunTrigger(Condition.progress(from), command, to));
    }

    void run(double fraction, Lifecycle command) {
        run(Condition.progress(fraction), command);
    }

    void runAfter(Lifecycle command) {
        scope.runAfter.add(Objects.requireNonNull(command, COMMAND_MISSING));
    }

    void run(Condition when, Lifecycle command) {
        Objects.requireNonNull(when, CONDITION_MISSING);
        Objects.requireNonNull(command, COMMAND_MISSING);
        String kind = ComposerAccess.conditionKind(when);
        if (kind.equals("ALWAYS")) {
            throw new IllegalArgumentException(
                "[Tempo] an always condition has no moment to run a command at");
        }
        if (scope == whole && LEG_ONLY_KINDS.contains(kind)) {
            throw new IllegalArgumentException("[Tempo] " + conditionWords(kind)
                + " condition is measured along the drive to one waypoint; pick the waypoint with"
                + " .at(n) first");
        }
        ComposerAccess.requireKnownTriggerElement(when);
        scope.triggers.add(new ComposerAccess.RunTrigger(when, command, null));
    }

    void runWhile(Condition condition, Lifecycle command) {
        Objects.requireNonNull(condition, CONDITION_MISSING);
        Objects.requireNonNull(command, COMMAND_MISSING);
        // refuses a condition that is not a state, worded as Composer.runWhile words it.
        Condition watched = ComposerAccess.whileHolds(condition);
        ComposerAccess.requireKnownTriggerElement(condition);
        scope.whiles.add(new ComposerAccess.RunTrigger(watched, command, null));
    }

    /**
     * complete every command of this run for the freeze, before anything reads what they
     * require, as a route's own hooks are.
     */
    void prepareAtFreeze() {
        whole.commands().forEach(com.tempo.internal.NativeHooks::prepareAtFreeze);
        for (Scope leg : legs.values()) {
            leg.commands().forEach(com.tempo.internal.NativeHooks::prepareAtFreeze);
        }
    }

    void endWhen(BooleanSupplier check) {
        scope.endWhen = Objects.requireNonNull(check, CHECK_MISSING);
    }

    void giveUpAfter(double seconds) {
        if (!Double.isFinite(seconds) || seconds <= 0.0) {
            throw new IllegalArgumentException(
                "[Tempo] a give-up time must be positive and finite");
        }
        scope.giveUpAfterS = seconds;
    }

    void runOnFailure(Lifecycle command) {
        scope.runOnFailure = Objects.requireNonNull(command, COMMAND_MISSING);
    }

    /** "a progress", "an entered": a condition kind as the messages name it. */
    static String conditionWords(String kind) {
        String word = kind.toLowerCase(java.util.Locale.ROOT);
        return ("aeiou".indexOf(word.charAt(0)) >= 0 ? "an " : "a ") + word;
    }

    /** the leg commands as the Composer merges them, legs counted from 0. */
    List<ComposerAccess.LegHooks> legHooks() {
        List<ComposerAccess.LegHooks> hooks = new ArrayList<>();
        legs.forEach((leg, commands) -> {
            // a leg's runWhile rides with its triggers, as Composer.runWhile's does.
            List<ComposerAccess.RunTrigger> triggers = new ArrayList<>(commands.triggers);
            triggers.addAll(commands.whiles);
            hooks.add(new ComposerAccess.LegHooks(leg - 1, commands.runBefore,
                commands.runAfter, triggers, commands.endWhen, commands.giveUpAfterS,
                commands.runOnFailure));
        });
        return hooks;
    }

    /**
     * the whole-run commands the core decides, which the route's first leg carries: a fraction
     * of the whole drive, a state it fires once (inside, near or a combination), and each
     * runWhile. A match time or a when condition stays with the run's step, which checks it
     * from the connecting drive on. The connecting drive carries the states too, so they are
     * watched from its start; {@code route} gives the route's own copy, whose runWhile
     * continues the connecting drive's watch.
     */
    private List<ComposerAccess.RunTrigger> coreTriggers(boolean route) {
        List<ComposerAccess.RunTrigger> core = new ArrayList<>();
        for (ComposerAccess.RunTrigger trigger : whole.triggers) {
            String kind = ComposerAccess.conditionKind(trigger.condition());
            if (kind.equals("PROGRESS")) {
                core.add(trigger);
            } else if (kind.equals("INSIDE") || ComposerAccess.isTree(trigger.condition())) {
                core.add(new ComposerAccess.RunTrigger(
                    ComposerAccess.routeWide(trigger.condition()), trigger.command(), null));
            }
        }
        for (ComposerAccess.RunTrigger trigger : whole.whiles) {
            // the route's watch continues the one its connecting drive kept.
            Lifecycle command = trigger.command();
            core.add(!route ? trigger : new ComposerAccess.RunTrigger(
                ComposerAccess.resumedWhile(ComposerAccess.watchedState(trigger.condition()),
                    () -> whole.watching.test.test(command)),
                command, null));
        }
        return core;
    }

    /** the whole-run commands, as footprint inference reads them. */
    ComposerAccess.RunEffects effects() {
        List<Lifecycle> during = new ArrayList<>();
        for (ComposerAccess.RunTrigger trigger : whole.triggers) during.add(trigger.command());
        for (ComposerAccess.RunTrigger trigger : whole.whiles) during.add(trigger.command());
        return new ComposerAccess.RunEffects(whole.runBefore, during, whole.runAfter,
            coreTriggers(true), coreTriggers(false).stream()
                .filter(t -> !ComposerAccess.conditionKind(t.condition()).equals("PROGRESS"))
                .toList());
    }
}
