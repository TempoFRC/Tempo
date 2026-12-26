package com.tempo.internal;

import java.util.concurrent.ConcurrentLinkedQueue;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.concurrent.locks.LockSupport;
import java.util.function.Consumer;
import java.util.function.Supplier;

/**
 * the helper threads route builds, warm-up plans and cleanup run on, so a robot loop only ever
 * swaps in an object that is ready. They come in two classes, as the core's planning workers
 * do, and no thread moves between them:
 *
 * <ul>
 *   <li>the urgent helper ({@code TempoUrgent}) builds what a loop is about to start. It runs
 *       beside the loop ({@code tempo_run_beside_the_loop}): {@code SCHED_BATCH} at nice 0, so a
 *       busy thread at normal priority never starves it, and never a real-time policy it
 *       inherited from a raised loop.
 *   <li>the background helper ({@code TempoBuild}) runs what nothing waits for: builds and
 *       first plans ahead of a run, and closing what a run left behind. It runs below the loop
 *       ({@code tempo_run_below_the_loop}), {@code SCHED_BATCH} at nice 19. It looks for work
 *       every {@link #BELOW_POLL_NS} instead of being woken: waking a parked thread takes a lock
 *       the parked thread may hold, and a thread at nice 19 beside a busy core can hold it for
 *       milliseconds, which a loop handing it work would wait out.
 * </ul>
 *
 * <p>Raising a thread's priority needs a privilege robot code lacks, so work a loop comes to
 * need moves to the urgent helper instead ({@link Task#promote()}). A task runs once. A loop
 * that no longer wants one discards it ({@link Task#discard}): a queued task never runs, and
 * one already running hands its result to a cleanup on the thread that ran it, so a loop never
 * waits on a helper to cancel. {@link Task#join()} waits, and takes over a queued task on the
 * calling thread; a loop calls it only where it waits for what it needs ({@link #loopWaits()}):
 * a start's build and a warm-up's build and plans.
 */
public final class Background {

    /** how often the idle background helper looks for work: 10 ms. */
    static final long BELOW_POLL_NS = 10_000_000L;

    private static final Lane URGENT = new Lane("TempoUrgent", true);
    private static final Lane BELOW = new Lane("TempoBuild", false);

    // set on the threads Tempo runs its own work on. A loop that joins a task is not one.
    private static final ThreadLocal<Boolean> HELPER = new ThreadLocal<>();

    private Background() {}

    /** the calling thread runs Tempo's own work, off the robot loop, from now on. */
    public static void markHelper() {
        HELPER.set(Boolean.TRUE);
    }

    /** whether the calling thread is one of Tempo's helpers, where team suppliers never run. */
    public static boolean onHelper() {
        return HELPER.get() != null;
    }

    /**
     * start both helpers from the calling thread, whose scheduling a new thread takes: Tempo
     * starts them on the robot program's main thread as it is configured, after the core's
     * planning workers. A helper started later starts on first use. An urgent helper a lowered
     * thread started could never return to nice 0, since raising a thread needs a privilege
     * robot code lacks.
     */
    public static void start() {
        URGENT.start();
        BELOW.start();
    }

    /**
     * whether neither helper has work queued or running: a loop with optional work to hand over
     * waits for this, so that work never competes with work handed over before.
     */
    public static boolean idle() {
        return BELOW.idle() && URGENT.idle();
    }

    /** run {@code work} on the background helper. */
    public static <T> Task<T> submit(Supplier<T> work) {
        return BELOW.add(new Task<>(work));
    }

    /** run {@code work} on the urgent helper: a loop is about to need its result. */
    public static <T> Task<T> submitUrgent(Supplier<T> work) {
        return URGENT.add(new Task<>(work));
    }

    /**
     * put the calling helper thread below the loops it serves. A binding without the symbol,
     * or without the native library, keeps the scheduling it started with.
     */
    public static void belowTheLoop() {
        try {
            TempoNative.INSTANCE.tempo_run_below_the_loop();
        } catch (LinkageError | RuntimeException unavailable) {
            // the thread keeps the scheduling of the thread that started it.
        }
    }

    /**
     * put the calling helper thread beside the loops it serves, under SCHED_BATCH at nice 0.
     * A binding without the symbol, or without the native library, keeps the scheduling it
     * started with.
     */
    public static void besideTheLoop() {
        try {
            TempoNative.INSTANCE.tempo_run_beside_the_loop();
        } catch (LinkageError | RuntimeException unavailable) {
            // the thread keeps the scheduling of the thread that started it.
        }
    }

    /**
     * whether a robot loop waits for the background work it needs, so a run repeats tick for
     * tick: where the active config turns background planning off
     * ({@code PlanningConfigs.inBackground(false)}), on a real robot too, and where it
     * leaves it unstated, in the replay planning mode ({@code TEMPO_PLANNING_MODE=replay}) off a
     * robot ({@link PlanningSettings#decide}).
     */
    public static boolean loopWaits() {
        Boolean forced = loopWaits;
        if (forced != null) {
            return forced;
        }
        com.tempo.config.TempoConfig config =
            com.tempo.Tempo.isReady() ? com.tempo.Tempo.config() : null;
        Boolean stated = PlanningSettings.stated(config);
        if (stated != null) {
            return !stated;
        }
        if (!ENVIRONMENT_REPLAYS) {
            return false;
        }
        return PlanningSettings.decide(null, true, onRealRobot()).loopWaits();
    }

    /**
     * answer {@link #loopWaits()} with {@code waits}, or decide again with null: a test seam for
     * the robot planning mode in a replay suite.
     */
    public static void loopWaitsForTesting(Boolean waits) {
        loopWaits = waits;
    }

    private static boolean onRealRobot() {
        Boolean known = realRobot;
        if (known == null) {
            boolean answer;
            try {
                answer = edu.wpi.first.wpilibj.RobotBase.isReal();
            } catch (Throwable halNotLoaded) {
                answer = false;
            }
            realRobot = known = answer;
        }
        return known;
    }

    // read once: the environment of a running JVM never changes, nor does the hardware.
    private static final boolean ENVIRONMENT_REPLAYS =
        "replay".equals(System.getenv("TEMPO_PLANNING_MODE"));
    private static volatile Boolean realRobot;
    private static volatile Boolean loopWaits;

    /** one helper thread and its queue, started on first use and kept for the process's life. */
    private static final class Lane {
        private final String name;
        private final boolean urgent;
        private final ConcurrentLinkedQueue<Task<?>> queue = new ConcurrentLinkedQueue<>();
        private volatile Thread thread;
        // whether the helper is taking or running a task, set before a task leaves the queue
        // so idle() never sees neither.
        private volatile boolean busy;

        Lane(String name, boolean urgent) {
            this.name = name;
            this.urgent = urgent;
        }

        <T> Task<T> add(Task<T> task) {
            queue.add(task);
            Thread helper = thread;
            if (helper == null) {
                helper = start();
            }
            if (urgent) {
                LockSupport.unpark(helper);
            }
            return task;
        }

        boolean idle() {
            // the queue first: the helper marks itself busy before it takes a task, so a task
            // seen gone from the queue is seen running.
            return queue.isEmpty() && !busy;
        }

        private synchronized Thread start() {
            if (thread == null) {
                Thread helper = new Thread(this::drain, name);
                helper.setDaemon(true);
                thread = helper;
                helper.start();
            }
            return thread;
        }

        private void drain() {
            markHelper();
            if (urgent) {
                besideTheLoop();
            } else {
                belowTheLoop();
            }
            while (true) {
                busy = true;
                Task<?> task = queue.poll();
                if (task == null) {
                    busy = false;
                    if (urgent) {
                        LockSupport.park(this);
                    } else {
                        LockSupport.parkNanos(this, BELOW_POLL_NS);
                    }
                    continue;
                }
                try {
                    task.run(urgent);
                } finally {
                    busy = false;
                }
            }
        }
    }

    /** a unit of helper work and, once it has run, its result or its failure. */
    public static final class Task<T> {
        private static final int NEW = 0;
        // running on the background helper, or on a thread that joined it.
        private static final int RUNNING = 1;
        private static final int RUNNING_URGENT = 2;
        private static final int DONE = 3;
        // running, and its result goes to the cleanup on the thread running it.
        private static final int ABANDONED = 4;
        private static final int DISCARDED = 5;

        private final Supplier<T> work;
        private final AtomicInteger state = new AtomicInteger(NEW);
        private volatile T value;
        private volatile Throwable failure;
        private volatile Consumer<? super T> cleanup;
        private volatile Thread waiter;

        private Task(Supplier<T> work) {
            this.work = work;
        }

        /** whether the result, or the failure, is ready. */
        public boolean isDone() {
            return state.get() == DONE;
        }

        /** whether a thread is running the work now. */
        public boolean isRunning() {
            int now = state.get();
            return now == RUNNING || now == RUNNING_URGENT;
        }

        /** whether a thread other than the urgent helper is running the work now. */
        public boolean isRunningBelow() {
            return state.get() == RUNNING;
        }

        /** whether the task failed; only meaningful once it {@link #isDone is done}. */
        public boolean failed() {
            return failure != null;
        }

        /**
         * Queue an unstarted task on the urgent helper. The background helper may still
         * start it first. Returns true if the task was queued; a running task continues
         * on its current thread.
         */
        public boolean promote() {
            if (state.get() != NEW) {
                return false;
            }
            URGENT.add(this);
            return true;
        }

        /**
         * the work is no longer wanted. A task no thread has started never runs. One running
         * hands its result to {@code cleanup} on the thread running it, once it ends. One that
         * has finished hands its result to {@code cleanup} on the background helper. Never
         * waits. Repeated discards leave the first cleanup in place. Returns whether this call
         * kept the work from ever running.
         */
        public boolean discard(Consumer<? super T> cleanup) {
            while (true) {
                int now = state.get();
                if (now == NEW) {
                    if (state.compareAndSet(NEW, DISCARDED)) {
                        return true;
                    }
                } else if (now == RUNNING || now == RUNNING_URGENT) {
                    // set before abandoning, so the thread running the work sees it once it
                    // ends; the lock keeps a losing concurrent discard from overwriting it.
                    synchronized (this) {
                        if (state.get() == now) {
                            this.cleanup = cleanup;
                            if (state.compareAndSet(now, ABANDONED)) {
                                return false;
                            }
                        }
                    }
                } else if (now == DONE) {
                    if (state.compareAndSet(DONE, DISCARDED)) {
                        T result = value;
                        if (result != null && cleanup != null) {
                            submit(() -> {
                                cleanup.accept(result);
                                return null;
                            });
                        }
                        return false;
                    }
                } else {
                    return false;
                }
            }
        }

        private void run(boolean onUrgent) {
            int running = onUrgent ? RUNNING_URGENT : RUNNING;
            if (!state.compareAndSet(NEW, running)) {
                return;
            }
            T result = null;
            try {
                result = work.get();
            } catch (Throwable thrown) {
                failure = thrown;
            }
            value = result;
            if (!state.compareAndSet(running, DONE)) {
                // discarded while it ran: nothing will take the result.
                state.set(DISCARDED);
                Consumer<? super T> release = cleanup;
                if (result != null && release != null) {
                    try {
                        release.accept(result);
                    } catch (RuntimeException | Error ignored) {
                        // a cleanup that fails leaves nothing more to do with the result.
                    }
                }
            }
            Thread joined = waiter;
            if (joined != null) {
                LockSupport.unpark(joined);
            }
        }

        /**
         * the result: waits for a task a helper is running, runs one no helper has started on
         * the calling thread. A failure of the work is rethrown here. For tests, and for a loop
         * that waits for the work it needs ({@link Background#loopWaits()}); a loop whose plans
         * run in the background never calls it.
         */
        public T join() {
            run(false);
            if (state.get() != DONE) {
                waiter = Thread.currentThread();
                while (isRunning()) {
                    LockSupport.park(this);
                }
            }
            if (state.get() != DONE) {
                throw new IllegalStateException("the task was discarded");
            }
            return result();
        }

        /** the result of a task that {@link #isDone is done}; its failure is rethrown here. */
        public T result() {
            if (state.get() != DONE) {
                throw new IllegalStateException("the task has not finished");
            }
            Throwable thrown = failure;
            if (thrown instanceof RuntimeException runtime) {
                throw runtime;
            }
            if (thrown instanceof Error error) {
                throw error;
            }
            if (thrown != null) {
                throw new IllegalStateException(thrown);
            }
            return value;
        }
    }
}
