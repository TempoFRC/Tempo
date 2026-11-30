package com.tempo.internal;

import com.tempo.internal.commands.Lifecycle;
import java.util.ArrayList;
import java.util.List;
import java.util.function.Predicate;

/**
 * the runs live on a drivetrain bound with no subsystem, where no requirement keeps a run
 * {@code Tempo.update()} drives from one the command scheduler drives. Among chooser options,
 * {@code schedule()} and {@code start()}, the run started last keeps the drivetrain: it ends
 * another run of its own auto on the other loop and any other run that drives, and an auto with
 * no route keeps running beside it. Two scheduler runs that hold the drivetrain's requirement
 * are left to the scheduler. A command made by hand is never listed, since it can be a step of
 * another auto or a teleop binding; a calibration's own command is, and inside a group it ends
 * only runs of its routine. Nothing here runs on a loop that starts and ends no run.
 */
public final class UnscheduledRuns {
    /** one live run, or an option waiting to start one. */
    public interface Run {
        /** whether {@code Tempo.update()} drives it. */
        boolean onUpdateLoop();

        /** whether it commands the drivetrain. */
        boolean drives();

        /** whether it holds the requirement the scheduler keeps drivetrain commands apart by. */
        boolean holdsDriveRequirement();

        /** what it is a run of: two runs of one auto answer the same object. */
        Object auto();

        /** end this run, or give up on starting it, for a run that overlaps it. */
        void endForAnother();
    }

    private static final List<Run> LIVE = new ArrayList<>();
    // how many runs have been listed, so a start sees one its overlaps' ends began.
    private static int begun;
    // how many steps of a run are starting on the robot loop.
    private static int stepsStarting;
    // whether the scheduler runs a command itself, with no command around it.
    private static Predicate<Lifecycle> scheduledAlone = command -> false;

    private UnscheduledRuns() {}

    /**
     * {@code run} is starting: end what it overlaps and list it. A run that does not
     * {@code takesDrive}, a command inside a group, ends only runs of its own auto. False where
     * an end ran robot code that started a newer run, which keeps the drivetrain, and
     * {@code run} must not start.
     */
    public static boolean starting(Run run, boolean takesDrive) {
        if (!LIVE.isEmpty()) {
            int seen = begun;
            for (Run other : List.copyOf(LIVE)) {
                if (other != run && overlap(run, other, takesDrive)) other.endForAnother();
            }
            if (begun != seen) return false;
        }
        begun++;
        LIVE.add(run);
        return true;
    }

    /** list an option waiting to start {@code run}, so a run that overlaps it voids the wait. */
    public static void waiting(Run run) {
        LIVE.add(run);
    }

    /** {@code run} has ended, or its wait has. */
    public static void ended(Run run) {
        if (!LIVE.isEmpty()) LIVE.remove(run);
    }

    private static boolean overlap(Run a, Run b, boolean takesDrive) {
        if (a.auto() == b.auto()) return a.onUpdateLoop() != b.onUpdateLoop();
        if (!takesDrive || !a.drives() || !b.drives()) return false;
        return a.onUpdateLoop() != b.onUpdateLoop()
            || !a.holdsDriveRequirement() || !b.holdsDriveRequirement();
    }

    /** a step of a run is starting on this thread; pair with {@link #stepStarted()}. */
    public static void stepStarting() {
        stepsStarting++;
    }

    public static void stepStarted() {
        stepsStarting--;
    }

    /** whether what starts now starts from inside a run: as its step, its hook or its loop. */
    public static boolean insideARun() {
        return stepsStarting > 0 || Lifecycle.startsHook() || DirectRuns.inside();
    }

    /** install what answers whether the scheduler runs a command with none around it. */
    public static void installScheduledAlone(Predicate<Lifecycle> check) {
        scheduledAlone = check;
    }

    /** whether the scheduler runs {@code command} itself, with no command around it. */
    public static boolean isScheduledAlone(Lifecycle command) {
        return scheduledAlone.test(command);
    }

    /** forget every run: a test seam. */
    public static void resetForTesting() {
        LIVE.clear();
        begun = 0;
        stepsStarting = 0;
    }
}
