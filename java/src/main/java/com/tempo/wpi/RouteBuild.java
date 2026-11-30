package com.tempo.wpi;

import com.tempo.internal.CorePose;

import com.tempo.Alliance;
import com.tempo.TempoAuto;
import com.tempo.internal.Background;
import com.tempo.internal.BuildInputs;
import java.util.concurrent.locks.LockSupport;
import java.util.function.Supplier;

/**
 * Builds or warms a route command's runtime off the robot loop. Before starting the work,
 * the loop reads the alliance source and captures the reset policy, config and game pack
 * ({@link BuildInputs}). The build uses those inputs to resolve the runtime's frame and
 * configuration. In robot planning mode, the loop does not wait for the build:
 *
 * <ul>
 *   <li>{@link #landed()} reports completion; {@link #take()} collects the result.
 *   <li>{@link #hurry()} moves a queued build to the urgent helper and stops requesting a
 *       first plan. If the background helper has already started, the urgent helper starts
 *       a second build because a thread at nice 19 may be starved by a busy thread at nice 0.
 *       The first result is used and the other runtime is closed.
 *   <li>{@link #discard()} cancels queued work. Work already running closes its result on
 *       the thread that built it.
 * </ul>
 */
final class RouteBuild {

    /**
     * what a build hands back: the runtime, whether the plans its warm-up asks for have been
     * asked for (the first plan standing, for a route from its authored start), or the failure.
     */
    record Warmed(TempoAuto auto, boolean planned, Throwable failure) {}

    private final Job job;
    private final Background.Task<Warmed> task;
    private Job rescueJob;
    private Background.Task<Warmed> rescue;

    private RouteBuild(Job job, Background.Task<Warmed> task) {
        this.job = job;
        this.task = task;
    }

    /**
     * build a runtime ahead of a run on the background helper, with its first plan where the
     * route drives from its authored start and the plans of the later legs whose start it fixes.
     */
    static RouteBuild ahead(Supplier<TempoAuto> factory, Alliance alliance,
            RouteCommand.ResetPolicy policy) {
        return ahead(factory, alliance, policy, null);
    }

    /**
     * {@link #ahead(Supplier, Alliance, RouteCommand.ResetPolicy)} for a route with no start
     * pose, which starts from {@code liveStart}, the robot's pose the loop read; null for a route
     * with a start pose of its own.
     */
    static RouteBuild ahead(Supplier<TempoAuto> factory, Alliance alliance,
            RouteCommand.ResetPolicy policy, CorePose liveStart) {
        Job job = new Job(factory, alliance, policy, null, true, BuildInputs.capture(), liveStart);
        return new RouteBuild(job, Background.submit(job::run));
    }

    /**
     * Request plans for an existing {@code runtime} on the background helper. This includes
     * the first leg if it drives from the authored start, and the later legs.
     */
    static RouteBuild plan(TempoAuto runtime, Supplier<TempoAuto> factory, Alliance alliance,
            RouteCommand.ResetPolicy policy) {
        Job job = new Job(factory, alliance, policy, runtime, true, BuildInputs.capture(), null);
        return new RouteBuild(job, Background.submit(job::run));
    }

    /**
     * build {@code runtime}, which the loop made and started from the robot's pose and whose
     * supplied targets it read, on the urgent helper, without a first plan: the start of a route
     * that reads them on the loop.
     */
    static RouteBuild urgent(TempoAuto runtime, Supplier<TempoAuto> factory, Alliance alliance,
            RouteCommand.ResetPolicy policy) {
        Job job = new Job(factory, alliance, policy, runtime, false, BuildInputs.capture(), null);
        return new RouteBuild(job, Background.submitUrgent(job::run));
    }

    /**
     * build a runtime ahead of a run on the background helper, with no plans: a registered
     * auto's route, built as Tempo is configured so a start nobody warmed has one to adopt.
     */
    static RouteBuild unplanned(Supplier<TempoAuto> factory, Alliance alliance,
            RouteCommand.ResetPolicy policy) {
        Job job = new Job(factory, alliance, policy, null, false, BuildInputs.capture(), null);
        return new RouteBuild(job, Background.submit(job::run));
    }

    /** build a runtime a loop is about to start on the urgent helper, without a first plan. */
    static RouteBuild urgent(Supplier<TempoAuto> factory, Alliance alliance,
            RouteCommand.ResetPolicy policy) {
        return urgent(factory, alliance, policy, null);
    }

    /**
     * {@link #urgent(Supplier, Alliance, RouteCommand.ResetPolicy)} for a route with no start
     * pose, which starts from {@code liveStart}; null for one with a start pose of its own.
     */
    static RouteBuild urgent(Supplier<TempoAuto> factory, Alliance alliance,
            RouteCommand.ResetPolicy policy, CorePose liveStart) {
        Job job = new Job(factory, alliance, policy, null, false, BuildInputs.capture(), liveStart);
        return new RouteBuild(job, Background.submitUrgent(job::run));
    }

    /**
     * whether the build asks for the runtime's plans as well: what the job read as it reached
     * them, once it has.
     */
    boolean asksForPlans() {
        Boolean asked = job.asked;
        return asked == null ? job.plan : asked;
    }

    /**
     * have a build started with no plans ask for them as well, so they land with the runtime.
     * A job already past the point where it asks lands without them, and the next warm-up asks.
     * Ignored once the loop has hurried the build to start.
     */
    void askForPlans() {
        if (!job.abandoned) {
            job.plan = true;
        }
    }

    /** whether a runtime, or a failure, has landed. */
    boolean landed() {
        return task.isDone() || (rescue != null && rescue.isDone());
    }

    /**
     * what landed first; the other build, if any, is discarded and closes what it built.
     * Only once {@link #landed()}.
     */
    Warmed take() {
        if (task.isDone()) {
            if (rescue != null) {
                drop(rescueJob, rescue);
            }
            return outcome(task);
        }
        drop(job, task);
        return outcome(rescue);
    }

    /**
     * the loop needs the runtime: stop asking for a first plan, and move the build to the urgent
     * helper, building it there again if the background helper already runs it.
     */
    void hurry() {
        job.abandon();
        // a runtime the loop made is built once, by its own job
        if (task.promote() || rescue != null || job.existing != null || !task.isRunningBelow()) {
            return;
        }
        BuildInputs held;
        try {
            held = job.inputs.again();
        } catch (IllegalStateException released) {
            // the build let its pack go as it finished, so its outcome stands and there is
            // nothing left to build again.
            return;
        }
        rescueJob = new Job(job.factory, job.alliance, job.policy, null, false, held,
            job.liveStart);
        rescue = Background.submitUrgent(rescueJob::run);
    }

    /**
     * wait for the build and take it: for the replay planning mode, where a loop waits for what
     * it needs, and for tests.
     */
    Warmed join() {
        job.abandon();
        if (rescue != null) {
            drop(rescueJob, rescue);
        }
        try {
            task.join();
        } catch (RuntimeException | Error ignored) {
            // the job reports its own failure in what it returns.
        }
        return outcome(task);
    }

    /**
     * wait for the build without hurrying it, and take it: a warm-up where the loop waits for
     * what it needs, and tests. The calling thread runs a build no helper has started.
     */
    Warmed settle() {
        if (rescue != null) {
            return join();
        }
        try {
            task.join();
        } catch (RuntimeException | Error ignored) {
            // the job reports its own failure in what it returns.
        }
        return outcome(task);
    }

    /** drop the build: queued work never runs, running work closes what it built. */
    void discard() {
        drop(job, task);
        if (job.existing != null && job.claimExisting()) {
            // the plan request never reached the runtime it was handed, so it is closed here.
            TempoAuto owned = job.existing;
            Background.submit(() -> {
                owned.close();
                return null;
            });
        }
        if (rescue != null) {
            drop(rescueJob, rescue);
        }
    }

    /**
     * stop {@code job} and drop its task: queued, it never runs and lets its inputs go here;
     * running, it closes what it built on its own thread.
     */
    private static void drop(Job job, Background.Task<Warmed> task) {
        job.abandon();
        if (task.discard(RouteBuild::close)) {
            job.inputs.release();
        }
    }

    /** the thread that ran the build, or null while none has: a test seam. */
    Thread ranOnForTesting() {
        return job.ranOn;
    }

    private static Warmed outcome(Background.Task<Warmed> finished) {
        try {
            return finished.result();
        } catch (RuntimeException | Error failure) {
            return new Warmed(null, false, failure);
        }
    }

    private static void close(Warmed warmed) {
        if (warmed.auto() != null) {
            warmed.auto().close();
        }
    }

    /** the work itself, with everything it reads handed in by the loop. */
    private static final class Job {
        final Supplier<TempoAuto> factory;
        final Alliance alliance;
        final RouteCommand.ResetPolicy policy;
        final TempoAuto existing;
        // the loop may turn this on while the job is queued or building (askForPlans); the job
        // reads it once, as it reaches the plans, and keeps what it read in asked.
        volatile boolean plan;
        volatile Boolean asked;
        // the config and game pack the loop captured as it started the work.
        final BuildInputs inputs;
        // the robot's pose the loop read, where the route starts with no start pose of its own.
        final CorePose liveStart;
        private volatile boolean abandoned;
        private volatile Thread runner;
        // the thread that ran the work, once one has: a test reads it.
        private volatile Thread ranOn;
        // set once by whichever of the job and a discard of it takes the runtime it was handed.
        private final java.util.concurrent.atomic.AtomicBoolean existingClaimed =
            new java.util.concurrent.atomic.AtomicBoolean();

        Job(Supplier<TempoAuto> factory, Alliance alliance, RouteCommand.ResetPolicy policy,
                TempoAuto existing, boolean plan, BuildInputs inputs, CorePose liveStart) {
            this.liveStart = liveStart;
            this.factory = factory;
            this.alliance = alliance;
            this.policy = policy;
            this.existing = existing;
            this.plan = plan;
            this.inputs = inputs;
        }

        boolean claimExisting() {
            return existingClaimed.compareAndSet(false, true);
        }

        /**
         * stop asking for plans. A helper between two asks sees it as its 20 ms pause ends;
         * it is never woken, since waking a parked helper takes a lock a starved helper at
         * nice 19 can hold for milliseconds.
         */
        void abandon() {
            abandoned = true;
        }

        Warmed run() {
            return inputs.run(this::build);
        }

        private Warmed build() {
            runner = Thread.currentThread();
            ranOn = runner;
            TempoAuto candidate = null;
            try {
                if (existing != null) {
                    if (!claimExisting()) {
                        return new Warmed(null, false, null);
                    }
                    candidate = existing;
                    // a runtime the loop made for a start is built here; a warmed one already is
                    candidate.coordination().runtimeStartPose();
                } else {
                    candidate = factory.get();
                    candidate.coordination().presetRuntimeAlliance(alliance);
                    if (liveStart != null && candidate.coordination().awaitsLiveStart()) {
                        candidate.coordination().startFrom(liveStart);
                    }
                    // always build the runtime itself: native construction is also what bakes
                    // this route's planning keys into the shared per-pack cache.
                    candidate.coordination().runtimeStartPose();
                }
                // a route whose first leg the core plans from its authored start takes its
                // first plan and its later legs'; the core drives that plan for a robot within
                // the arrival tolerance of the start, reset or not, first of its run or not.
                // One whose first leg plans from the live pose takes the later legs' alone.
                boolean asks = plan;
                asked = asks;
                boolean planned = asks && (RouteCommand.plansFirstLegAhead(policy, candidate)
                    ? askForPlan(candidate) : askForLaterLegs(candidate));
                return new Warmed(candidate, planned, null);
            } catch (RuntimeException | Error failure) {
                return new Warmed(candidate, false, failure);
            } finally {
                runner = null;
            }
        }

        /**
         * ask the core for the first plan, again for up to a second while a worker negotiates
         * the route's junctions and plans; the loop's next warm-up asks once more. Returns
         * whether the plan has landed.
         */
        private boolean askForPlan(TempoAuto target) {
            for (int attempt = 0; attempt < 50 && !abandoned; attempt++) {
                // a worker may still hold the plan the core asked it for: asking again takes it
                // in once it has landed, and a plan stands to be sampled from then on.
                target.coordination().warmStep();
                if (target.coordination().planKey() != 0L) {
                    return true;
                }
                if (abandoned) {
                    return false;
                }
                LockSupport.parkNanos(this, 20_000_000L);
            }
            return false;
        }

        /**
         * ask the core for the later legs' plans, again for up to a second while a worker
         * negotiates the route's junctions; the loop's next warm-up asks once more. Returns
         * whether they were asked for.
         */
        private boolean askForLaterLegs(TempoAuto target) {
            for (int attempt = 0; attempt < 50 && !abandoned; attempt++) {
                if (target.coordination().warmLaterStep()) {
                    return true;
                }
                if (abandoned) {
                    return false;
                }
                LockSupport.parkNanos(this, 20_000_000L);
            }
            return false;
        }
    }
}
