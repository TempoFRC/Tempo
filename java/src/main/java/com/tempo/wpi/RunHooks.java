package com.tempo.wpi;

import com.tempo.internal.commands.Lifecycle;
import java.util.ArrayList;
import java.util.List;

/**
 * the whole-run commands one route step is running: its runBefore, run and runAfter
 * commands. The step starts, executes and ends them itself, as a command group runs
 * its members. While the step runs, its auto's {@link AutoRun} consults these too, so a route
 * hook, step or recovery that starts takes over from one of them that is the same command or
 * shares a subsystem with it, unless that one does not allow interruption.
 */
final class RunHooks {
    private final List<Lifecycle> running = new ArrayList<>();
    // started this loop: their first execute is the next loop.
    private final List<Lifecycle> started = new ArrayList<>();

    boolean contains(Lifecycle command) {
        return running.contains(command) || started.contains(command);
    }

    /** the running hook that is {@code incoming} or shares a subsystem with it and refuses it. */
    Lifecycle blocker(Lifecycle incoming) {
        Lifecycle blocker = AutoRun.Claims.blocker(running, incoming);
        return blocker != null ? blocker : AutoRun.Claims.blocker(started, incoming);
    }

    /** end every running hook that is {@code incoming} or shares a subsystem with it. */
    void interrupt(Lifecycle incoming) {
        for (List<Lifecycle> hooks : List.of(running, started)) {
            for (int i = 0; i < hooks.size(); ) {
                Lifecycle hook = hooks.get(i);
                if (AutoRun.Claims.conflicts(hook, incoming)) {
                    hooks.remove(i);
                    hook.end(true);
                } else {
                    i++;
                }
            }
        }
    }

    /** initialize {@code hook}, which the caller has cleared to start. */
    void start(Lifecycle hook) {
        // held before it starts, so one whose start throws still ends with its step.
        started.add(hook);
        hook.initializeHook();
    }

    /**
     * Make hooks started on earlier loops eligible to execute. A hook started during this
     * loop first executes on the next loop, matching scheduled command behavior.
     */
    void promote() {
        if (started.isEmpty()) return;
        running.addAll(started);
        started.clear();
    }

    /** one loop of every running hook; finished ones end. */
    void execute() {
        for (int i = 0; i < running.size(); ) {
            Lifecycle hook = running.get(i);
            hook.executeHook();
            if (hook.isFinished()) {
                running.remove(i);
                hook.end(false);
            } else {
                i++;
            }
        }
    }

    /** interrupt {@code hooks} that are still running. */
    void end(List<Lifecycle> hooks) {
        CommandCleanup cleanup = new CommandCleanup();
        for (Lifecycle hook : hooks) {
            if (running.remove(hook) || started.remove(hook)) {
                cleanup.run(() -> hook.end(true));
            }
        }
        cleanup.finish();
    }

    /** interrupt every hook still running. */
    void endAll() {
        List<Lifecycle> all = new ArrayList<>(running);
        all.addAll(started);
        end(all);
    }
}
