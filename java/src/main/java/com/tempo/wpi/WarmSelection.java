package com.tempo.wpi;

import java.util.ArrayList;
import java.util.List;

/**
 * the commands robot code warms while disabled, so the warmed state of one robot code stopped
 * warming is freed: the runtimes and plans of an auto deselected on the chooser. Robot code warms
 * its selected auto once on every disabled loop, so warm-ups count in epochs, not time: an epoch
 * ends when a command already warmed in it is warmed again, which is the next loop's first
 * warm-up, however long the loop took. As an epoch ends, a command not warmed for
 * {@link #STALE_EPOCHS} epochs drops what its warm-up built, unless it runs; warmed again, it builds
 * it all again. Commands warmed together on each loop, such as a selected auto and a backup, or
 * the route commands of a command group robot code built, keep theirs. As a command starts, every
 * other command robot code had stopped warming, one not warmed in the last loop that warmed any,
 * drops its warmed state at once, which cancels the plans it still makes ahead: an auto
 * deselected within the last second. One warmed in that loop keeps its runtime and plans, so a
 * route command that starts later in the same group starts on them. A changed alliance needs no
 * entry here: each command rebuilds a runtime resolved for the other alliance as it warms.
 *
 * <p>The auto picked on a {@code TempoAutos} chooser is pinned: it never goes stale, so it stays
 * warm with a warm-up on any loop rather than every loop. A new pick unpins the old, which then
 * goes stale as any command robot code stops warming does.
 *
 * <p>Only a warm-up robot code calls counts. A Setlist's warm-up of its own routes, and the
 * warm-up's throwaway routes, warm through {@code warmupHere}, which registers nothing.
 */
final class WarmSelection {

    /**
     * how many epochs a command goes unwarmed before it drops its warmed state: 50, a second of
     * disabled loops at 20 ms.
     */
    static final long STALE_EPOCHS = 50;

    /**
     * a command robot code warms, what drops its warmed state, and the epoch it was warmed in.
     * Both are held weakly, so the record never keeps alive a command robot code let go of: the
     * command owns its drop callback.
     */
    private static final class Entry {
        final java.lang.ref.WeakReference<Object> command;
        final java.lang.ref.WeakReference<Runnable> drop;
        long epoch;

        Entry(Object command, Runnable drop, long epoch) {
            this.command = new java.lang.ref.WeakReference<>(command);
            this.drop = new java.lang.ref.WeakReference<>(drop);
            this.epoch = epoch;
        }
    }

    private static final List<Entry> entries = new ArrayList<>();
    private static final java.util.Set<Object> pinned =
        java.util.Collections.newSetFromMap(new java.util.IdentityHashMap<>());
    private static long epoch;

    private WarmSelection() {}

    /**
     * {@code command} is being warmed now, and {@code drop} drops what its warm-up built. A command
     * warmed again in the epoch ends it, and every other command not warmed for more than
     * {@link #STALE_EPOCHS} epochs drops its state.
     */
    static void warming(Object command, Runnable drop) {
        List<Runnable> stale = null;
        synchronized (WarmSelection.class) {
            Entry known = find(command);
            if (known != null && known.epoch == epoch) {
                epoch++;
                for (int i = 0; i < entries.size();) {
                    Entry entry = entries.get(i);
                    Object other = entry.command.get();
                    if (other == null) {
                        entries.remove(i);
                    } else if (entry != known && !pinned.contains(other)
                            && epoch - entry.epoch > STALE_EPOCHS) {
                        Runnable dropped = entry.drop.get();
                        if (dropped != null) {
                            if (stale == null) stale = new ArrayList<>();
                            stale.add(dropped);
                        }
                        entries.remove(i);
                    } else {
                        i++;
                    }
                }
            }
            if (known == null) {
                entries.add(new Entry(command, drop, epoch));
            } else {
                known.epoch = epoch;
            }
        }
        if (stale != null) stale.forEach(Runnable::run);
    }

    /**
     * an auto is starting with {@code command}: every other command robot code had stopped warming
     * by the last loop that warmed any drops what its warm-up built, unless it runs, and leaves
     * the record. One warmed in that loop keeps its warm-up and its place. The starting command
     * leaves the record too, since its warm-up is spent, and so does one robot code let go of:
     * a robot that builds a command per run keeps none of them here.
     */
    static void starting(Object command) {
        com.tempo.internal.AutoRegistry.autoStarted();
        // plain loops: an auto's start is the first time this runs, and a lambda's call site
        // links the first time it runs, which costs milliseconds of a roboRIO loop.
        List<Runnable> others = new ArrayList<>();
        synchronized (WarmSelection.class) {
            for (int i = 0; i < entries.size();) {
                Entry entry = entries.get(i);
                Object other = entry.command.get();
                if (other == null || other == command) {
                    entries.remove(i);
                } else if (entry.epoch != epoch) {
                    Runnable dropped = entry.drop.get();
                    if (dropped != null) others.add(dropped);
                    pinned.remove(other);
                    entries.remove(i);
                } else {
                    i++;
                }
            }
        }
        for (int i = 0; i < others.size(); i++) {
            others.get(i).run();
        }
    }

    /** keep {@code command}, warmed by Tempo for the chooser's pick, from going stale. */
    static synchronized void pin(Object command) {
        pinned.add(command);
    }

    /** let every pinned command go stale again; what they warmed stays until it does. */
    static synchronized void unpinAll() {
        pinned.clear();
    }

    /** whether {@code command} is pinned: a test seam. */
    static synchronized boolean pinnedForTesting(Object command) {
        return pinned.contains(command);
    }

    private static Entry find(Object command) {
        for (int i = 0; i < entries.size(); i++) {
            Entry entry = entries.get(i);
            if (entry.command.get() == command) {
                return entry;
            }
        }
        return null;
    }

    /** how many commands the record holds: a test seam. */
    static synchronized int sizeForTesting() {
        return entries.size();
    }

    /** forget every command: a test seam. */
    static synchronized void resetForTesting() {
        entries.clear();
        pinned.clear();
        epoch = 0;
    }
}
