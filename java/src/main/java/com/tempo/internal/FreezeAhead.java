package com.tempo.internal;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Collections;
import java.util.IdentityHashMap;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.function.Supplier;

/**
 * what a step ahead of a pick froze, kept apart from what robot code froze, so a step ahead never
 * changes what robot code can do. The twin of Python's {@code tempo._ahead}.
 *
 * <p>a disabled pre-planning loop may freeze a registered auto ahead of its pick
 * ({@link AutoRegistry}). Robot code never asked for that freeze, so it stays undoable. The
 * first time robot code uses the auto (a pick, a start, a schedule, a command, a comparison) or
 * freezes something that embeds it, the freeze becomes robot code's own, with everything the
 * auto contains. Until then, authoring the auto drops its freeze and the freeze of everything the
 * step froze around it, with the roots compiled from them and the runtimes built for them, and
 * the authoring goes through as if no step had run.
 *
 * <p>containment follows the freeze as it recurses: a Setlist contains the Setlists and routes it
 * drives, and a route the Setlists its hooks run, whether the freeze froze them or found them
 * frozen. The console lines a step's freeze prints are held under the Setlist or route being
 * frozen as they print, and print as robot code first uses it; an undone freeze drops them, and
 * its next freeze prints them again. Objects are their author states throughout.
 *
 * <p>a use and a step's commit never interleave: robot code's freezes reach this under
 * {@link FreezeTransaction#MONITOR}, as a step's commit does, and authoring and a step's end take
 * it too. The records themselves sit under a lock of their own, taken last.
 */
public final class FreezeAhead {
    private static final ThreadLocal<Boolean> STEPPING = ThreadLocal.withInitial(() -> false);
    // the author states whose own preparation runs on this thread, innermost last
    private static final ThreadLocal<ArrayDeque<Object>> FREEZING =
        ThreadLocal.withInitial(ArrayDeque::new);
    // the routes a step on this thread prepared, given their authoring back if it fails
    private static final ThreadLocal<List<Object>> PREPARED = ThreadLocal.withInitial(ArrayList::new);
    // whether a step on this thread began a freeze, which its end settles
    private static final ThreadLocal<Boolean> FROZE = ThreadLocal.withInitial(() -> false);

    // what is kept below, taken last: nothing is locked while it is held, so a reset under
    // another lock never waits on a freeze
    private static final Object LOCK = new Object();

    // each author state a step froze and robot code has not used
    private static final Set<Object> SPECULATIVE =
        Collections.newSetFromMap(new IdentityHashMap<>());
    // containment among frozen author states
    private static final Map<Object, Set<Object>> CHILDREN = new IdentityHashMap<>();
    private static final Map<Object, Set<Object>> PARENTS = new IdentityHashMap<>();

    private record Held(Object owner, Runnable print) {}

    // console lines a step held, in the order they printed
    private static final List<Held> HELD = new ArrayList<>();
    // whether anything above is kept, read without the monitor: a use of an auto no step froze
    // takes no lock
    private static volatile boolean any;

    private FreezeAhead() {}

    /** run {@code step} as a step ahead of a pick on this thread. */
    public static void stepping(Runnable step) {
        boolean outer = STEPPING.get();
        STEPPING.set(true);
        try {
            step.run();
        } finally {
            STEPPING.set(outer);
            if (!outer) ended();
        }
    }

    // a freeze that failed froze nothing: the routes it prepared get their authoring back, what
    // it found inside them is contained by nothing, and its pick's freeze prints again
    private static void ended() {
        // a step that began no freeze has nothing to settle, and takes no freeze lock: a freeze
        // on another thread, such as the boot warm-up's, can hold it for most of a loop
        boolean froze = FROZE.get();
        FROZE.set(false);
        if (!froze && PREPARED.get().isEmpty()) return;
        List<Object> prepared = new ArrayList<>(PREPARED.get());
        PREPARED.get().clear();
        synchronized (FreezeTransaction.MONITOR) {
            endedHolding(prepared);
        }
    }

    private static void endedHolding(List<Object> prepared) {
        synchronized (LOCK) {
            for (Object state : prepared) {
                if (!SPECULATIVE.contains(state)) hooks(state).restore.run();
            }
            HELD.removeIf(held -> !SPECULATIVE.contains(held.owner));
            for (Object parent : new ArrayList<>(CHILDREN.keySet())) {
                if (!SPECULATIVE.contains(parent)) forgetEdges(parent);
            }
            refresh();
        }
    }

    /** whether a step ahead of a pick runs on this thread. */
    public static boolean inStep() {
        return STEPPING.get();
    }

    /** {@code prepare}, the preparation of {@code state}'s owner: what it reaches it contains. */
    public static <T> T freezing(Object state, Supplier<T> prepare) {
        if (inStep()) FROZE.set(true);
        ArrayDeque<Object> stack = FREEZING.get();
        stack.addLast(state);
        try {
            return prepare.get();
        } finally {
            stack.removeLast();
        }
    }

    /**
     * a freeze or a use reached {@code state}, freezing it or finding it frozen. Inside a step,
     * the Setlist or route being frozen contains it; outside one, robot code uses it.
     */
    public static void reached(Object state) {
        if (!inStep()) {
            used(state);
            return;
        }
        Object container = FREEZING.get().peekLast();
        if (container == null || container == state) return;
        synchronized (LOCK) {
            CHILDREN.computeIfAbsent(container, key -> newIdentitySet()).add(state);
            PARENTS.computeIfAbsent(state, key -> newIdentitySet()).add(container);
            any = true;
        }
    }

    /** a step's freeze prepares the route whose state is {@code state}; see {@link #stepping}. */
    public static void preparing(Object state) {
        if (inStep()) PREPARED.get().add(state);
    }

    /**
     * a freeze is about to publish {@code frozen}: a step's freeze stays the step's. Recorded
     * first, so whoever sees the freeze sees whose it is.
     */
    static void committing(List<Object> frozen) {
        if (!inStep()) return;
        synchronized (LOCK) {
            SPECULATIVE.addAll(frozen);
            any = true;
        }
    }

    /**
     * whether a frozen route or Setlist whose author state is {@code state} may answer its
     * definition without the freeze lock: robot code froze it, and no step ahead of a pick runs
     * on this thread to record what it reaches. A freeze holds that lock while it prepares, and
     * the boot warm-up's throwaway routes freeze on a thread below the loop: on a roboRIO a
     * disabled loop that waited on one to answer its pick's frozen definition took 38 to 131 ms
     * (2026-11-03).
     */
    public static boolean settled(Object state) {
        return !inStep() && !isAhead(state);
    }

    /** whether {@code state} is frozen only by a step ahead of a pick. */
    public static boolean isAhead(Object state) {
        if (!any) return false;
        synchronized (LOCK) {
            return SPECULATIVE.contains(state);
        }
    }

    /**
     * keep {@code print}, a console line a step's freeze prints, until robot code uses what
     * printed it. Returns whether it was held.
     */
    public static boolean hold(Runnable print) {
        if (!inStep()) return false;
        Object container = FREEZING.get().peekLast();
        if (container == null) return false;
        synchronized (LOCK) {
            HELD.add(new Held(container, print));
            any = true;
        }
        return true;
    }

    /**
     * robot code uses the auto whose author state is {@code state}: a freeze a step made of it,
     * and of everything it contains, becomes robot code's, and the lines that freeze held print.
     * Ignored inside a step.
     */
    public static void used(Object state) {
        if (!any || inStep()) return;
        List<Runnable> lines = new ArrayList<>();
        synchronized (LOCK) {
            if (!SPECULATIVE.contains(state)) return;
            Set<Object> promoted = newIdentitySet();
            ArrayDeque<Object> pending = new ArrayDeque<>(List.of(state));
            while (!pending.isEmpty()) {
                Object next = pending.removeLast();
                if (promoted.contains(next) || !SPECULATIVE.remove(next)) continue;
                promoted.add(next);
                pending.addAll(CHILDREN.getOrDefault(next, Set.of()));
            }
            HELD.removeIf(held -> {
                if (!promoted.contains(held.owner)) return false;
                lines.add(held.print);
                return true;
            });
            for (Object each : promoted) forgetEdges(each);
            refresh();
        }
        for (Runnable line : lines) line.run();
    }

    /**
     * robot code authors the auto whose author state is {@code state}, frozen: drop the freeze a
     * step made of it and of everything frozen that contains it, with their compiled roots and
     * the runtimes built for them. Returns whether {@code state} was a step's to undo; one robot
     * code froze stays frozen.
     */
    public static boolean undo(Object state) {
        if (!any) return false;
        List<Object> undone;
        synchronized (FreezeTransaction.MONITOR) {
            undone = undoHolding(state);
        }
        if (undone == null) return false;
        for (Object each : undone) hooks(each).undone.run();
        return true;
    }

    // what undo drops, or null when state is no step's: the freezes undone under the monitor
    private static List<Object> undoHolding(Object state) {
        synchronized (LOCK) {
            if (!SPECULATIVE.contains(state)) return null;
            List<Object> undone = new ArrayList<>();
            Set<Object> seen = newIdentitySet();
            ArrayDeque<Object> pending = new ArrayDeque<>(List.of(state));
            while (!pending.isEmpty()) {
                Object next = pending.removeLast();
                if (!seen.add(next)) continue;
                if (!SPECULATIVE.remove(next)) continue;
                undone.add(next);
                pending.addAll(PARENTS.getOrDefault(next, Set.of()));
            }
            HELD.removeIf(held -> seen.contains(held.owner));
            for (Object each : seen) forgetEdges(each);
            for (Object each : undone) {
                if (each instanceof FreezeTransaction.ComposerAuthorState composer) {
                    composer.definition = null;
                    composer.lifecycle = FreezeTransaction.AUTHORING;
                } else if (each instanceof FreezeTransaction.SetlistAuthorState setlist) {
                    setlist.definition = null;
                    setlist.lifecycle = FreezeTransaction.AUTHORING;
                }
                hooks(each).restore.run();
            }
            refresh();
            return undone;
        }
    }

    private static void forgetEdges(Object state) {
        Set<Object> children = CHILDREN.remove(state);
        if (children != null) {
            for (Object child : children) {
                Set<Object> parents = PARENTS.get(child);
                if (parents != null && parents.remove(state) && parents.isEmpty()) {
                    PARENTS.remove(child);
                }
            }
        }
        Set<Object> parents = PARENTS.remove(state);
        if (parents != null) {
            for (Object parent : parents) {
                Set<Object> siblings = CHILDREN.get(parent);
                if (siblings != null && siblings.remove(state) && siblings.isEmpty()) {
                    CHILDREN.remove(parent);
                }
            }
        }
    }

    private static void refresh() {
        any = !SPECULATIVE.isEmpty() || !CHILDREN.isEmpty() || !HELD.isEmpty();
    }

    private static Set<Object> newIdentitySet() {
        return Collections.newSetFromMap(new IdentityHashMap<>());
    }

    private static FreezeTransaction.Hooks hooks(Object state) {
        if (state instanceof FreezeTransaction.ComposerAuthorState composer) return composer.hooks;
        return ((FreezeTransaction.SetlistAuthorState) state).hooks;
    }

    /** how many containment edges are kept. */
    public static int edgesForTesting() {
        synchronized (LOCK) {
            int edges = 0;
            for (Set<Object> children : CHILDREN.values()) edges += children.size();
            return edges;
        }
    }

    /** forget every step's freeze. */
    public static void resetForTesting() {
        synchronized (LOCK) {
            SPECULATIVE.clear();
            CHILDREN.clear();
            PARENTS.clear();
            HELD.clear();
            any = false;
        }
    }
}
