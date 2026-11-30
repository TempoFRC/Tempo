package com.tempo.internal;

import com.tempo.internal.commands.Lifecycle;
import java.util.ArrayList;
import java.util.Collections;
import java.util.IdentityHashMap;
import java.util.List;
import java.util.Objects;
import java.util.Set;
import java.util.function.BooleanSupplier;

/**
 * the autos started without the command scheduler, and the loop {@code Tempo.update()} runs
 * them in. Each is the same root command a scheduler would run, driven through initialize,
 * execute, isFinished and end in the order the scheduler calls them: {@link #start} initializes
 * it at once, each {@link #update} executes it and ends it once it has finished, and
 * {@link #cancel} and {@link #stop} end it interrupted. Every auto drives the drivetrain, so
 * starting one ends any other first, as a schedule interrupts the command holding the
 * subsystems it needs. While the robot is disabled, an update ends every auto that does not
 * run when disabled, as the scheduler cancels such a command.
 *
 * <p>A start, cancel or stop asked for from inside an update, by a hook the auto runs, waits
 * until that update's loop is over, as the scheduler defers a schedule or cancel made inside
 * its loop. The auto that asked runs the rest of its loop first.
 */
public final class DirectRuns {
    private static final List<Lifecycle> RUNNING = new ArrayList<>();
    // every root started at least once.
    private static final Set<Lifecycle> STARTED =
        Collections.newSetFromMap(new IdentityHashMap<>());
    // roots a hook started during the update in progress, which start once it is over.
    private static final Set<Lifecycle> PENDING =
        Collections.newSetFromMap(new IdentityHashMap<>());
    // what a hook asked for during the update in progress, in order.
    private static final List<Runnable> DEFERRED = new ArrayList<>();
    private static final BooleanSupplier DRIVER_STATION_DISABLED =
        edu.wpi.first.wpilibj.RobotState::isDisabled;
    private static BooleanSupplier disabled = DRIVER_STATION_DISABLED;
    private static boolean updating;
    // set while a start initializes its root, whose first steps start inside that call.
    private static boolean starting;

    private DirectRuns() {}

    /** end every running auto, then start {@code root}. */
    public static synchronized void start(Lifecycle root) {
        Objects.requireNonNull(root, "root");
        if (updating) {
            STARTED.add(root);
            PENDING.add(root);
            DEFERRED.add(() -> {
                PENDING.remove(root);
                start(root);
            });
            return;
        }
        stop();
        STARTED.add(root);
        boolean outer = starting;
        starting = true;
        try {
            root.initialize();
        } finally {
            starting = outer;
        }
        // robot code the initialize ran may have started this root already
        if (!RUNNING.contains(root)) RUNNING.add(root);
    }

    /**
     * one loop of every running auto: execute, then end it once it has finished. An auto whose
     * loop throws ends interrupted, and the error propagates.
     */
    public static synchronized void update() {
        if (updating) {
            return;
        }
        updating = true;
        CommandFailures failures = new CommandFailures();
        failures.run(() -> {
            boolean robotDisabled = !RUNNING.isEmpty() && disabled.getAsBoolean();
            for (Lifecycle root : List.copyOf(RUNNING)) {
                if (!RUNNING.contains(root)) {
                    continue;
                }
                if (robotDisabled && !root.runsWhenDisabled()) {
                    RUNNING.remove(root);
                    root.end(true);
                    continue;
                }
                loop(root);
            }
        });
        updating = false;
        // what hooks asked for runs even after a loop that threw; that loop's error comes first.
        failures.run(DirectRuns::runDeferred);
        failures.finish();
    }

    private static void loop(Lifecycle root) {
        boolean finished;
        try {
            com.tempo.internal.commands.Frameworks.get().pollDirect();
            root.execute();
            finished = root.isFinished();
        } catch (RuntimeException | Error failure) {
            RUNNING.remove(root);
            try {
                root.end(true);
            } catch (RuntimeException | Error cleanup) {
                if (cleanup != failure) failure.addSuppressed(cleanup);
            }
            throw failure;
        }
        if (finished) {
            RUNNING.remove(root);
            root.end(false);
        }
    }

    /**
     * run what hooks asked for during the update, in order. Each runs even when one before it
     * throws; the first failure then propagates with the later ones suppressed.
     */
    private static void runDeferred() {
        CommandFailures failures = new CommandFailures();
        while (!DEFERRED.isEmpty()) {
            failures.run(DEFERRED.remove(0));
        }
        failures.finish();
    }

    /** end {@code root} interrupted, if it is running. */
    public static synchronized void cancel(Lifecycle root) {
        if (updating) {
            DEFERRED.add(() -> cancel(root));
            return;
        }
        if (RUNNING.remove(root)) {
            root.end(true);
        }
    }

    /** end every running auto interrupted. */
    public static synchronized void stop() {
        if (updating) {
            DEFERRED.add(DirectRuns::stop);
            return;
        }
        CommandFailures failures = new CommandFailures();
        while (!RUNNING.isEmpty()) {
            Lifecycle root = RUNNING.remove(RUNNING.size() - 1);
            failures.run(() -> root.end(true));
        }
        failures.finish();
    }

    /**
     * whether {@code root} has been started and is no longer running, nor waiting to start
     * after the update in progress.
     */
    public static synchronized boolean isFinished(Lifecycle root) {
        return STARTED.contains(root) && !RUNNING.contains(root) && !PENDING.contains(root);
    }

    /** whether this call is inside a start or an update of the autos run here. */
    public static synchronized boolean inside() {
        return updating || starting;
    }

    /** whether the robot is disabled, as the updates read it. */
    public static synchronized boolean robotDisabled() {
        return disabled.getAsBoolean();
    }

    /** where updates read whether the robot is disabled; a test seam. */
    public static synchronized void disabledSourceForTesting(BooleanSupplier source) {
        disabled = Objects.requireNonNull(source, "source");
    }

    public static synchronized void resetForTesting() {
        RUNNING.clear();
        STARTED.clear();
        DEFERRED.clear();
        PENDING.clear();
        updating = false;
        starting = false;
        disabled = DRIVER_STATION_DISABLED;
    }

    /** runs every cleanup step, then throws the first failure with the rest suppressed. */
    private static final class CommandFailures {
        private Throwable first;

        void run(Runnable step) {
            try {
                step.run();
            } catch (RuntimeException | Error failure) {
                if (first == null) first = failure;
                else first.addSuppressed(failure);
            }
        }

        void finish() {
            if (first instanceof RuntimeException runtime) throw runtime;
            if (first instanceof Error error) throw error;
        }
    }
}
