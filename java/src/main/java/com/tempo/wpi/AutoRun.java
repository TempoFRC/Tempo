package com.tempo.wpi;

import com.tempo.internal.commands.Lifecycle;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * what one run of an auto shares across its steps: the moment it started, which
 * {@code Condition.matchTime} counts from in every route; whether a route has started yet,
 * since only the first to start resets odometry; what the next route's join test uses
 * (whether its start heading counts, and the arrival tolerance of the route that just ended);
 * and the {@code runOnFailure} recoveries that outlive the route that started them. Every run
 * builds a fresh one.
 *
 * <p>Recoveries run inside the auto: its owner executes them each loop after its own steps
 * and interrupts them when it is interrupted. When the auto's steps finish while recoveries
 * still run, a directly scheduled owner ends and hands each one to its own
 * {@link RecoveryTail}, which holds only that recovery's subsystems; an owner running inside a
 * larger command keeps running them until they finish.
 *
 * <p>Inside the auto, a step, hook or recovery that starts takes over from a recovery, or a
 * whole-run command of the route step running, that is the same command or shares a subsystem
 * with it, the way WPILib interrupts a command whose subsystem a new one takes; one that does
 * not allow interruption ({@code kCancelIncoming}) refuses the newcomer instead.
 */
final class AutoRun {
    /** a hook that runs inside the auto it is started by, sharing its clock and claims. */
    interface Bound {
        void bindRun(AutoRun run);
    }

    private final List<Lifecycle> running = new ArrayList<>();
    // adopted this loop: their first execute is the next loop, as a scheduled command's is.
    private final List<Lifecycle> starting = new ArrayList<>();
    private boolean over;
    private double startS = Double.NaN;
    private boolean compareHeading = true;
    // the arrival tolerance of the route that just ended; NaN when no route precedes the
    // next join, which then uses the configured default.
    private double joinTranslationToleranceM = Double.NaN;
    private double joinRotationToleranceRad = Double.NaN;
    // how the route that just ended flowed into the next drive: its last command's field-frame
    // vx, vy and turn rate and its last leg's moving handover distance; null where it ended at
    // rest or no route precedes the join.
    private double[] joinFlow;
    private boolean routeStarted;
    // routes that have started driving this run, and the auto's name; null for none.
    private int steps;
    private String autoName;
    // the whole-run commands of the route step running now, or null.
    private RunHooks stepHooks;

    /**
     * true for the first route of this run to start driving, false for every later one: the
     * first resets odometry by its own setting and never connects, whichever route it is.
     */
    boolean startsFirstRoute() {
        boolean first = !routeStarted;
        routeStarted = true;
        return first;
    }

    /** the number the next route to drive in this run takes, counting from 0. */
    int nextStep() {
        return steps++;
    }

    /** name this run's auto {@code name}, as its logged state carries it. */
    void autoName(String name) {
        autoName = name;
    }

    /** the name of this run's auto, or null where none was given. */
    String autoName() {
        return autoName;
    }

    /** the whole-run commands of the route step running now. */
    void stepHooks(RunHooks hooks) {
        stepHooks = hooks;
    }

    /** the route step running {@code hooks} has ended. */
    void releaseStepHooks(RunHooks hooks) {
        if (stepHooks == hooks) {
            stepHooks = null;
        }
    }

    /** whether {@code command} runs as a whole-run command of the route step running now. */
    boolean runsStepHook(Lifecycle command) {
        return stepHooks != null && stepHooks.contains(command);
    }

    /** the auto clock's origin on the robot clock, or NaN before the auto's first loop. */
    double startS() {
        return startS;
    }

    /** start the auto clock at {@code nowS} unless it has started. */
    void markStart(double nowS) {
        if (Double.isNaN(startS)) {
            startS = nowS;
        }
    }

    /**
     * whether the next route's start heading is compared with the robot's before it runs:
     * false only while the robot last drove a route that ends on a dynamic heading.
     */
    boolean compareHeading() {
        return compareHeading;
    }

    /**
     * how far from the next route's start the robot may stand, meters: the arrival tolerance
     * of the route that just ended, or NaN when no route precedes the join.
     */
    double joinTranslationToleranceM() {
        return joinTranslationToleranceM;
    }

    /** the heading counterpart of {@link #joinTranslationToleranceM()}, radians. */
    double joinRotationToleranceRad() {
        return joinRotationToleranceRad;
    }

    /**
     * how the route that just ended flowed into the next drive, as
     * {@link #routeEnded(boolean, double, double, double[])} took it; null where it ended at
     * rest.
     */
    double[] joinFlow() {
        return joinFlow;
    }

    /**
     * a route or connecting drive ended; {@code staticExitHeading} is its last leg's, and the
     * tolerances are the ones its last leg accepts as arriving.
     */
    void routeEnded(boolean staticExitHeading, double translationToleranceM,
            double rotationToleranceRad) {
        routeEnded(staticExitHeading, translationToleranceM, rotationToleranceRad, null);
    }

    /**
     * {@link #routeEnded(boolean, double, double)}, with {@code flow} how the route ended
     * moving into the next drive: its last command's field-frame vx, vy and turn rate and its
     * last leg's moving handover distance, or null where it ended at rest.
     */
    void routeEnded(boolean staticExitHeading, double translationToleranceM,
            double rotationToleranceRad, double[] flow) {
        compareHeading = staticExitHeading;
        joinTranslationToleranceM = translationToleranceM;
        joinRotationToleranceRad = rotationToleranceRad;
        joinFlow = flow;
    }

    /**
     * the join stopped the robot while the next route's runtime was built: it no longer moves
     * as the route before left it.
     */
    void clearJoinFlow() {
        joinFlow = null;
    }

    /**
     * the join slowed the robot to {@code motion} (field vx, vy and turn rate) while the next
     * route's runtime was built: the flow the join decides from moves with it, and ends once
     * the robot is at rest.
     */
    void slowJoinFlow(double[] motion) {
        if (joinFlow == null) {
            return;
        }
        if (Math.hypot(motion[0], motion[1]) <= 1e-3) {
            joinFlow = null;
            return;
        }
        double[] slowed = joinFlow.clone();
        slowed[0] = motion[0];
        slowed[1] = motion[1];
        slowed[2] = motion[2];
        joinFlow = slowed;
    }

    /**
     * a command that requires the drivetrain started: the robot is no longer where a route
     * left it.
     */
    void driveCommandStarted() {
        compareHeading = true;
        joinTranslationToleranceM = Double.NaN;
        joinRotationToleranceRad = Double.NaN;
        joinFlow = null;
    }

    /**
     * the running recovery, or whole-run command of the route step running now, that refuses
     * to give way to {@code incoming}: one that is the same command or shares a subsystem
     * with it, and does not allow interruption. Null when none does.
     */
    Lifecycle blocker(Lifecycle incoming) {
        Lifecycle blocker = Claims.blocker(running, incoming);
        if (blocker == null) blocker = Claims.blocker(starting, incoming);
        if (blocker == null && stepHooks != null) blocker = stepHooks.blocker(incoming);
        return blocker;
    }

    /**
     * make way for {@code incoming}: interrupt every recovery, and every whole-run command of
     * the route step running now, that is the same command or shares a subsystem with it.
     * Returns false, interrupting nothing, when one of them does not allow interruption.
     */
    boolean claim(Lifecycle incoming) {
        if (blocker(incoming) != null) {
            return false;
        }
        Claims.interrupt(running, incoming);
        Claims.interrupt(starting, incoming);
        if (stepHooks != null) stepHooks.interrupt(incoming);
        return true;
    }

    /**
     * start {@code recovery}; its first execute is the next loop. A recovery already running
     * keeps running. Returns false when a running recovery refuses to give way to it.
     */
    boolean adopt(Lifecycle recovery) {
        if (running.contains(recovery) || starting.contains(recovery)) {
            return true;
        }
        if (!claim(recovery)) {
            return false;
        }
        recovery.initializeHook();
        starting.add(recovery);
        return true;
    }

    /** one loop of every running recovery; finished ones end. */
    void execute() {
        for (int i = 0; i < running.size(); ) {
            Lifecycle recovery = running.get(i);
            recovery.executeHook();
            if (recovery.isFinished()) {
                running.remove(i);
                recovery.end(false);
            } else {
                i++;
            }
        }
        if (!starting.isEmpty()) {
            running.addAll(starting);
            starting.clear();
        }
    }

    /** true when no recovery is running. */
    boolean idle() {
        return running.isEmpty() && starting.isEmpty();
    }

    /** this run was interrupted. A group still on the stack may yet start a step of its tree. */
    void markOver() {
        over = true;
    }

    /** whether this run was interrupted, so a step of its tree must not start. */
    boolean isOver() {
        return over;
    }

    /**
     * one {@link RecoveryTail} per recovery still running, which this run no longer runs.
     */
    List<Lifecycle> handOff() {
        List<Lifecycle> tails = new ArrayList<>();
        for (Lifecycle recovery : running) tails.add(new RecoveryTail(recovery));
        for (Lifecycle recovery : starting) tails.add(new RecoveryTail(recovery));
        running.clear();
        starting.clear();
        return tails;
    }

    /** interrupt every recovery still running. */
    void end() {
        CommandCleanup cleanup = new CommandCleanup();
        List<Lifecycle> all = new ArrayList<>(running);
        all.addAll(starting);
        running.clear();
        starting.clear();
        for (Lifecycle recovery : all) {
            cleanup.run(() -> recovery.end(true));
        }
        cleanup.finish();
    }

    /**
     * a recovery still running when its auto's steps finished, scheduled on its own. It
     * requires only that recovery's subsystems, never the drivetrain, so the auto releases the
     * drive the moment its steps finish, and it answers for the recovery's name, interruption
     * behavior and whether it runs disabled. It does not initialize the recovery again: the
     * recovery carries on from where the auto left it, and the tail ends when it does.
     */
    static final class RecoveryTail extends Lifecycle {
        private final Lifecycle recovery;

        RecoveryTail(Lifecycle recovery) {
            this.recovery = recovery;
            addRequirements(recovery.getRequirements().toArray(Object[]::new));
            setName(recovery.getName());
        }

        @Override public void initialize() {}
        @Override public void execute() { recovery.execute(); }
        @Override public boolean isFinished() { return recovery.isFinished(); }
        @Override public void end(boolean interrupted) { recovery.end(interrupted); }
        @Override public boolean runsWhenDisabled() { return recovery.runsWhenDisabled(); }
        @Override public Interruption getInterruptionBehavior() {
            return recovery.getInterruptionBehavior();
        }
    }

    /** the take-over rule every step, hook and recovery start shares. */
    static final class Claims {
        private Claims() {}

        /** whether {@code incoming} would take over from {@code running}. */
        static boolean conflicts(Lifecycle running, Lifecycle incoming) {
            return running == incoming
                || !Collections.disjoint(running.getRequirements(), incoming.getRequirements());
        }

        /** the first of {@code commands} that conflicts with {@code incoming} and refuses it. */
        static Lifecycle blocker(List<Lifecycle> commands, Lifecycle incoming) {
            for (Lifecycle command : commands) {
                if (conflicts(command, incoming)
                        && com.tempo.internal.commands.Frameworks.get().blocks(command, incoming)) {
                    return command;
                }
            }
            return null;
        }

        /** end every one of {@code commands} that conflicts with {@code incoming}. */
        static void interrupt(List<Lifecycle> commands, Lifecycle incoming) {
            for (int i = 0; i < commands.size(); ) {
                Lifecycle command = commands.get(i);
                if (conflicts(command, incoming)) {
                    commands.remove(i);
                    command.end(true);
                } else {
                    i++;
                }
            }
        }

        /** the console line for a start refused by {@code blocker}. */
        static String refused(Lifecycle incoming, Lifecycle blocker) {
            return "[Tempo] command '" + incoming.getName() + "' did not start: '"
                + blocker.getName() + "' is running and cannot be interrupted";
        }
    }
}
