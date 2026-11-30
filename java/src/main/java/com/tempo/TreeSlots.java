package com.tempo;

import java.util.ArrayList;
import java.util.List;
import java.util.function.BooleanSupplier;

/**
 * the {@code when} checks a route reads, and one loop's answers to them.
 *
 * <p>Each check a condition tree reads takes one slot, numbered as the route serializer numbers
 * them: leg by leg, each leg's triggers and then its aims, each tree left to right, a check met
 * before keeping its slot, and a resumed runWhile's held check after its tree. The robot code
 * answers slot {@code n} in bit {@code 63 - n} of a loop's when bits, beside the low bits that
 * answer a leg's own {@code when} triggers, so a route's slots and any one leg's triggers or
 * aims number at most 64 together.
 *
 * <p>Each loop asks only the checks that can matter then: those of the current leg's trees, of
 * every route-wide tree armed by a leg up to it, and of the leg's plain {@code when} triggers,
 * {@code when} aims and {@code endWhen}. One check object read in several of those places is
 * asked once.
 */
final class TreeSlots {
    // tests/fixtures/api/commandWorkflow.json, messages.conditionBudget
    static final String BUDGET = "[Tempo] this route reads {checks} distinct when checks and"
        + " one of its legs has {triggers} run triggers or aims of its own; one loop answers at"
        + " most 64 of them together. Read one check object where several conditions need it,"
        + " or combine checks into one lambda";

    /** Immutable check numbering and leg membership shared by every run of a frozen route. */
    static final class Layout {
        /** the route's tree checks, by slot. */
        private final List<BooleanSupplier> checks;
        // per leg: the distinct checks a loop on it asks, and where each answer goes: the tree
        // slot (or -1) of each, the check index of each plain when trigger and aim (or -1), and of
        // the leg's endWhen (or -1).
        private final BooleanSupplier[][] legChecks;
        private final int[][] legSlots;
        private final int[][] triggerChecks;
        private final int[][] aimChecks;
        private final int[] untilCheck;
        private final int answerCount;

        Layout(List<Composer.SegmentSpec> segments) {
            List<BooleanSupplier> checks = new ArrayList<>();
            int legs = segments.size();
            long[] own = new long[legs];
            long[] wide = new long[legs];
            for (int leg = 0; leg < legs; leg++) {
                Composer.SegmentSpec spec = segments.get(leg);
                for (TimedTrigger t : spec.timedTriggers()) {
                    Condition c = t.condition();
                    if (c == null || !c.isTree()) continue;
                    long mask = slotsOf(c, checks);
                    if (c.routeWideTree()) wide[leg] |= mask;
                    else own[leg] |= mask;
                }
                for (Aim a : spec.aims()) {
                    if (a.condition() != null && a.condition().isTree()) {
                        own[leg] |= slotsOf(a.condition(), checks);
                    }
                }
            }
            legChecks = new BooleanSupplier[legs][];
            legSlots = new int[legs][];
            triggerChecks = new int[legs][];
            aimChecks = new int[legs][];
            untilCheck = new int[legs];
            int most = 0;
            long armed = 0;
            for (int leg = 0; leg < legs; leg++) {
                armed |= wide[leg];
                long mask = armed | own[leg];
                Composer.SegmentSpec spec = segments.get(leg);
                List<BooleanSupplier> asked = new ArrayList<>();
                List<Integer> slots = new ArrayList<>();
                for (int slot = 0; slot < checks.size(); slot++) {
                    if ((mask & (1L << slot)) != 0) {
                        asked.add(checks.get(slot));
                        slots.add(slot);
                    }
                }
                List<TimedTrigger> triggers = spec.timedTriggers();
                triggerChecks[leg] = new int[triggers.size()];
                for (int i = 0; i < triggers.size(); i++) {
                    triggerChecks[leg][i] = plainCheck(triggers.get(i).condition(), asked, slots);
                }
                List<Aim> aims = spec.aims();
                aimChecks[leg] = new int[aims.size()];
                for (int i = 0; i < aims.size(); i++) {
                    aimChecks[leg][i] = plainCheck(aims.get(i).condition(), asked, slots);
                }
                untilCheck[leg] = spec.until() == null ? -1 : indexOf(spec.until(), asked, slots);
                legChecks[leg] = asked.toArray(BooleanSupplier[]::new);
                legSlots[leg] = slots.stream().mapToInt(Integer::intValue).toArray();
                most = Math.max(most, asked.size());
            }
            answerCount = most;
            this.checks = List.copyOf(checks);
            requireBudget(segments);
        }

        /** the check index of a plain {@code when} condition, adding its check; else -1. */
        private static int plainCheck(Condition c, List<BooleanSupplier> asked, List<Integer> slots) {
            if (c == null || c.kind() != Condition.Kind.PREDICATE || c.predicate() == null) return -1;
            return indexOf(c.predicate(), asked, slots);
        }

        /** the index of {@code check} among {@code asked}, added with no tree slot when new. */
        private static int indexOf(BooleanSupplier check, List<BooleanSupplier> asked,
                List<Integer> slots) {
            for (int i = 0; i < asked.size(); i++) {
                if (asked.get(i) == check) return i;
            }
            asked.add(check);
            slots.add(-1);
            return asked.size() - 1;
        }

        /** the slots {@code condition}'s tree reads, numbering checks met for the first time. */
        private static long slotsOf(Condition condition, List<BooleanSupplier> checks) {
            condition.tree(checks);
            long mask = 0;
            List<Condition> leaves = new ArrayList<>(condition.leaves());
            for (Condition leaf : leaves) {
                if (leaf.kind() != Condition.Kind.PREDICATE) continue;
                mask |= 1L << checks.indexOf(leaf.predicate());
            }
            if (condition.resumes()) mask |= 1L << condition.resumeSlot(checks);
            return mask;
        }

        /**
         * refuse a route whose checks and one leg's triggers or aims need more than 64 answers in
         * one loop.
         */
        private void requireBudget(List<Composer.SegmentSpec> segments) {
            int most = 0;
            for (Composer.SegmentSpec spec : segments) {
                most = Math.max(most, Math.max(spec.timedTriggers().size(), spec.aims().size()));
            }
            if (checks.size() + most > 64) {
                throw new IllegalArgumentException(BUDGET
                    .replace("{checks}", String.valueOf(checks.size()))
                    .replace("{triggers}", String.valueOf(most)));
            }
        }

    }

    private final Layout layout;
    private final boolean[] answers;
    private int answeredLeg = -1;

    TreeSlots(Layout layout) {
        this.layout = layout;
        answers = new boolean[layout.answerCount];
    }

    /** ask each check that can matter on leg {@code leg} once, for this loop. */
    void ask(int leg) {
        answeredLeg = leg < layout.legChecks.length ? leg : -1;
        if (answeredLeg < 0) return;
        BooleanSupplier[] asked = layout.legChecks[leg];
        for (int i = 0; i < asked.length; i++) answers[i] = asked[i].getAsBoolean();
    }

    /** this loop's when bits: tree slots from bit 63 down, plain triggers from bit 0 up. */
    long whenBits() {
        if (answeredLeg < 0) return 0;
        long bits = 0;
        int[] slots = layout.legSlots[answeredLeg];
        for (int i = 0; i < slots.length; i++) {
            if (slots[i] >= 0 && answers[i]) bits |= 1L << (63 - slots[i]);
        }
        int[] triggers = layout.triggerChecks[answeredLeg];
        for (int i = 0; i < triggers.length && i < 64; i++) {
            if (triggers[i] >= 0 && answers[triggers[i]]) bits |= 1L << i;
        }
        return bits;
    }

    /** this loop's answers to the leg's plain when aims, aim {@code i} in bit {@code i}. */
    long aimBits() {
        if (answeredLeg < 0) return 0;
        long bits = 0;
        int[] aims = layout.aimChecks[answeredLeg];
        for (int i = 0; i < aims.length && i < 64; i++) {
            if (aims[i] >= 0 && answers[aims[i]]) bits |= 1L << i;
        }
        return bits;
    }

    /** this loop's answer to the leg's endWhen check; false for a leg with none. */
    boolean until() {
        if (answeredLeg < 0) return false;
        int check = layout.untilCheck[answeredLeg];
        return check >= 0 && answers[check];
    }
}
