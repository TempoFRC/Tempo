package com.tempo;

import com.tempo.Composer.SegmentSpec;
import com.tempo.internal.ComposerAccess;
import com.tempo.internal.Recoveries;
import com.tempo.internal.commands.Lifecycle;
import java.util.ArrayList;
import java.util.List;
import java.util.function.BooleanSupplier;

/**
 * the legs one occurrence of a route drives when a Setlist run adds its own commands: copies
 * of the route's legs with the run's leg commands merged in, and footprint inference run again
 * over them. The route's own legs are never changed.
 */
final class RunMerge {
    private RunMerge() {}

    record Prepared(List<SegmentSpec> segments, TreeSlots.Layout layout) {}

    /**
     * {@code authored}, the route's legs before footprint inference, with {@code legs} merged
     * into their legs and the inferred footprint of every leg recomputed, counting
     * {@code effects} as running before the first leg, during every leg and after the last.
     */
    static Prepared prepare(List<SegmentSpec> authored,
            List<ComposerAccess.LegHooks> legs, ComposerAccess.RunEffects effects,
            CommandRegistry registry) {
        List<SegmentSpec> merged = new ArrayList<>(authored);
        for (ComposerAccess.LegHooks leg : legs) {
            merged.set(leg.leg(), merge(merged.get(leg.leg()), leg));
        }
        if (!merged.isEmpty() && !effects.driveTriggers().isEmpty()) {
            SegmentSpec spec = merged.get(0);
            List<TimedTrigger> triggers = new ArrayList<>(spec.timedTriggers());
            for (ComposerAccess.RunTrigger trigger : effects.driveTriggers()) {
                Condition when = trigger.condition();
                // a state the run watches rides on its first leg, armed to the route's end.
                triggers.add(when.kind() == Condition.Kind.PROGRESS
                    ? new TimedTrigger(trigger.command(), when.progressFraction(),
                        TimedTrigger.TimingMode.DRIVE_PROGRESS, triggers.size() + 1,
                        trigger.endFraction())
                    : new TimedTrigger(trigger.command(), 0.0, TimedTrigger.TimingMode.CONDITION,
                        0, null, when));
            }
            merged.set(0, copy(spec, spec.runBefore(), spec.runDuring(), spec.runAfter(), triggers,
                spec.until(), spec.timeoutS(), spec.failCaseTimeoutS(), spec.failCaseFallback()));
        }
        List<SegmentSpec> inference = new ArrayList<>(merged.size());
        int last = merged.size() - 1;
        for (int i = 0; i < merged.size(); i++) {
            SegmentSpec spec = merged.get(i);
            inference.add(copy(spec,
                i == 0 ? concat(effects.before(), spec.runBefore()) : spec.runBefore(),
                concat(spec.runDuring(), effects.during()),
                i == last ? concat(spec.runAfter(), effects.after()) : spec.runAfter(),
                spec.timedTriggers(), spec.until(), spec.timeoutS(), spec.failCaseTimeoutS(),
                spec.failCaseFallback()));
        }
        List<SegmentSpec> inferred = ExtensionInference.inferSegmentExtensions(inference, registry);
        TreeSlots.Layout layout = new TreeSlots.Layout(merged);
        List<SegmentSpec> out = new ArrayList<>(merged.size());
        for (int i = 0; i < merged.size(); i++) {
            SegmentSpec spec = merged.get(i);
            RobotExtension extension = inferred.get(i).extension();
            out.add(extension.equals(spec.extension()) ? spec : spec.withExtension(extension));
        }
        return new Prepared(List.copyOf(out), layout);
    }

    /** {@code spec} with one run's commands for it merged in. */
    private static SegmentSpec merge(SegmentSpec spec, ComposerAccess.LegHooks leg) {
        List<TimedTrigger> triggers = new ArrayList<>(spec.timedTriggers());
        for (ComposerAccess.RunTrigger trigger : leg.triggers()) {
            // an explicit trigger's identity is its position among all the leg's triggers,
            // as Composer.run numbers them.
            triggers.add(timedTrigger(trigger, triggers.size() + 1));
        }
        Double timeoutS = shorter(spec.timeoutS(), leg.giveUpAfterS());
        Lifecycle fallback = spec.failCaseFallback();
        Double failTimeoutS = spec.failCaseTimeoutS();
        if (leg.runOnFailure() != null) {
            if (fallback == null) {
                // the leg's give-up time is its failure deadline, as it is for Composer.
                fallback = leg.runOnFailure();
                failTimeoutS = timeoutS;
            } else {
                fallback = new Recoveries(fallback, leg.runOnFailure());
            }
        }
        return copy(spec,
            concat(spec.runBefore(), leg.runBefore()),
            spec.runDuring(),
            concat(spec.runAfter(), leg.runAfter()),
            triggers, either(spec.until(), leg.endWhen()), timeoutS, failTimeoutS, fallback);
    }

    /** the trigger {@code Composer.run} builds for {@code trigger}, at position {@code id}. */
    private static TimedTrigger timedTrigger(ComposerAccess.RunTrigger trigger, int id) {
        Condition when = trigger.condition();
        Lifecycle command = trigger.command();
        return switch (when.kind()) {
            case PROGRESS -> new TimedTrigger(command, when.progressFraction(),
                TimedTrigger.TimingMode.PATH_PROGRESS, id, trigger.endFraction());
            case MATCH_TIME -> new TimedTrigger(command, when.matchTimeSeconds(),
                TimedTrigger.TimingMode.AUTO_SECONDS);
            case REMAINING -> new TimedTrigger(command, when.remainingMeters(),
                TimedTrigger.TimingMode.CONDITION, 0, null, when);
            case PASSED, ENTERED, EXITED, INSIDE, PREDICATE, NEAR, AND, OR, NOT, WHILE, ROUTE ->
                new TimedTrigger(command, 0.0, TimedTrigger.TimingMode.CONDITION, 0, null, when);
            default -> throw new IllegalArgumentException(
                "[Tempo] an always condition has no moment to run a command at");
        };
    }

    private static SegmentSpec copy(SegmentSpec s, List<Lifecycle> runBefore,
            List<Lifecycle> runDuring, List<Lifecycle> runAfter, List<TimedTrigger> triggers,
            BooleanSupplier until, Double timeoutS, Double failCaseTimeoutS,
            Lifecycle failCaseFallback) {
        return new SegmentSpec(
            s.target(), s.constraints(), s.rotation(), timeoutS,
            List.copyOf(runBefore), List.copyOf(runDuring), List.copyOf(runAfter),
            List.copyOf(triggers), failCaseTimeoutS, failCaseFallback,
            s.translationToleranceM(), s.rotationToleranceRad(),
            s.junctionFromPrevious(), s.keepIn(), s.followMode(), s.followerGains(),
            until, s.curveStyle(), s.aims(), s.extension(), s.replanSettings(),
            s.crossings(), s.arriveWith(), s.arriveWithFraction(), s.bias(), s.targetSupplier());
    }

    private static List<Lifecycle> concat(List<Lifecycle> first, List<Lifecycle> second) {
        if (second.isEmpty()) return first;
        if (first.isEmpty()) return second;
        List<Lifecycle> all = new ArrayList<>(first);
        all.addAll(second);
        return all;
    }

    private static Double shorter(Double first, Double second) {
        if (first == null) return second;
        if (second == null) return first;
        return Math.min(first, second);
    }

    private static BooleanSupplier either(BooleanSupplier first, BooleanSupplier second) {
        if (first == null) return second;
        if (second == null) return first;
        return () -> first.getAsBoolean() || second.getAsBoolean();
    }
}
