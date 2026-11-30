package com.tempo.wpi;

import static com.tempo.testcommands.TestCommands.*;

import static com.tempo.TestPoses.wpiPose;

import com.tempo.internal.CorePose;


import edu.wpi.first.math.geometry.Pose2d;


import static org.junit.jupiter.api.Assertions.assertNotEquals;

import com.sun.jna.Pointer;
import com.tempo.internal.TestSchedulerPort;
import com.tempo.internal.TempoNative;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Subsystem;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.function.Consumer;
import java.util.function.DoublePredicate;

/**
 * drives Setlist commands the way the WPILib scheduler would, one 20 ms loop at a time, on
 * the core's point-mass physics. The robot clock, the pose getter and the velocity runner the
 * Setlist is configured with all read this harness; an odometry reset places the robot at the
 * reset pose. There is no HAL here, so a tree with more than one step is driven one route step
 * at a time, and commands scheduled on their own run in a small stand-in for the scheduler:
 * started after the loop that scheduled them, executed after the command under test each loop,
 * taking their subsystems from the commands that hold them the way WPILib does.
 */
final class SetlistHarness implements AutoCloseable {
    static final double DT = 0.02;

    final Drive drive = new Drive();
    final List<Pose2d> resets = new ArrayList<>();
    final List<Tick> ticks = new ArrayList<>();
    final Scheduler scheduler = new Scheduler();
    double t = 100.0;
    private Pose2d pose = wpiPose(0, 0, 0);
    /** the clock times at which the pose getter has no pose to give. */
    DoublePredicate poseLost = time -> false;
    /** what the pose getter reports for the robot's true pose; the truth itself by default. */
    java.util.function.UnaryOperator<Pose2d> reported = truth -> truth;
    /** whether the drivetrain's odometry reset throws. */
    boolean resetFails;
    private ChassisSpeeds speeds = new ChassisSpeeds();
    private Pointer sim;

    /** the drivetrain subsystem, named so console lines read naturally. */
    static final class Drive implements Subsystem {
        @Override public String getName() { return "Drive"; }
    }

    /**
     * one loop of a run: which step ran, whether it was connecting, the pose after it, the
     * speeds commanded that loop, and the reference pose the connecting drive, or else the
     * route, commanded, if any.
     */
    record Tick(double t, int step, boolean connecting, Pose2d pose, ChassisSpeeds speeds,
            Pose2d reference) {}

    /**
     * the scheduler stand-in, on WPILib's rules: {@code direct} is the command the harness is
     * running as if the scheduler ran it directly. Outside a loop a schedule starts at once and
     * a cancel ends a running command at once. Inside a loop both wait until it is over, the
     * schedules first, so a command scheduled and cancelled on one loop starts and then ends.
     * A schedule interrupts the commands holding its subsystems unless one of them refuses
     * ({@code kCancelIncoming}), and then it is dropped; {@code refused} lists those. A
     * schedule that would interrupt the command under test fails the test.
     */
    final class Scheduler implements TestSchedulerPort {
        Command direct;
        final List<Command> scheduled = new ArrayList<>();
        final List<Command> refused = new ArrayList<>();
        final List<Command> active = new ArrayList<>();
        final Map<Subsystem, Command> defaults = new HashMap<>();
        private boolean inLoop;
        private final List<Command> toSchedule = new ArrayList<>();
        private final List<Command> toCancel = new ArrayList<>();
        private final List<Consumer<Command>> endActions = new ArrayList<>();
        private final List<Consumer<Command>> initActions = new ArrayList<>();
        private final List<Runnable> loopStartActions = new ArrayList<>();

        @Override public boolean isScheduled(Command command) {
            return command == direct || active.contains(command);
        }
        @Override public void schedule(Command command) {
            if (inLoop) {
                toSchedule.add(command);
                return;
            }
            if (isScheduled(command)) {
                return;
            }
            List<Command> holders = new ArrayList<>();
            for (Subsystem requirement : command.getRequirements()) {
                Command holder = requiring(requirement);
                if (holder != null && !holders.contains(holder)) {
                    holders.add(holder);
                }
            }
            for (Command holder : holders) {
                if (holder.getInterruptionBehavior()
                        == Command.InterruptionBehavior.kCancelIncoming) {
                    refused.add(command);
                    return;
                }
            }
            for (Command holder : holders) {
                if (holder == direct) {
                    throw new AssertionError("scheduling '" + command.getName()
                        + "' interrupts the command under test");
                }
                cancel(holder);
            }
            scheduled.add(command);
            active.add(command);
            command.initialize();
            initActions.forEach(action -> action.accept(command));
        }
        @Override public void cancel(Command command) {
            if (inLoop) {
                toCancel.add(command);
                return;
            }
            if (active.remove(command)) {
                command.end(true);
                endActions.forEach(action -> action.accept(command));
            }
        }
        @Override public Command requiring(Subsystem subsystem) {
            if (direct != null && direct.getRequirements().contains(subsystem)) {
                return direct;
            }
            for (Command command : active) {
                if (command.getRequirements().contains(subsystem)) {
                    return command;
                }
            }
            return null;
        }
        @Override public Command defaultCommand(Subsystem subsystem) {
            return defaults.get(subsystem);
        }
        @Override public Object identity() {
            return this;
        }
        @Override public void onCommandEnd(Consumer<Command> action) {
            endActions.add(action);
        }
        @Override public void onCommandInitialize(Consumer<Command> action) {
            initActions.add(action);
        }
        @Override public void onLoopStart(Runnable action) {
            if (!loopStartActions.contains(action)) {
                loopStartActions.add(action);
            }
        }

        /** drop every loop-start action, as unregistering every subsystem drops its marker. */
        void unregisterAllSubsystems() {
            loopStartActions.clear();
        }

        /** start {@code command} as the default command of each of its subsystems. */
        void startDefault(Command command) {
            for (Subsystem requirement : command.getRequirements()) {
                defaults.put(requirement, command);
            }
            active.add(command);
            command.initialize();
        }

        /** a loop begins: its start actions run, then the command under test runs first. */
        void beginLoop() {
            loopStartActions.forEach(Runnable::run);
            inLoop = true;
        }

        /**
         * after the command under test: run what is active, then what the loop scheduled,
         * then what it cancelled.
         */
        void loop() {
            inLoop = true;
            for (int i = 0; i < active.size(); ) {
                Command command = active.get(i);
                command.execute();
                if (command.isFinished()) {
                    active.remove(i);
                    command.end(false);
                    endActions.forEach(action -> action.accept(command));
                } else {
                    i++;
                }
            }
            inLoop = false;
            List<Command> starting = List.copyOf(toSchedule);
            List<Command> ending = List.copyOf(toCancel);
            toSchedule.clear();
            toCancel.clear();
            starting.forEach(this::schedule);
            ending.forEach(this::cancel);
        }
    }

    SetlistHarness() {
        Setlist.resetForTesting();
        reportSpeeds(null);
        Setlist.setClockForTesting(() -> t);
        Setlist.setSchedulerPortForTesting(scheduler.neutral());
        // the robot counts as enabled; there is no driver station here.
        com.tempo.internal.DirectRuns.disabledSourceForTesting(() -> false);
    }

    /**
     * bind this harness's drivetrain with {@code measured} as its measured robot-relative
     * speeds; null reports none.
     */
    void reportSpeeds(java.util.function.Supplier<ChassisSpeeds> measured) {
        Setlist.configure(drive,
            () -> poseLost.test(t) ? wpiPose(Double.NaN, Double.NaN, Double.NaN)
                : reported.apply(pose),
            reset -> {
                if (resetFails) throw new IllegalStateException("the odometry reset failed");
                Pose2d at = reset;
                resets.add(at);
                place(at);
            },
            commanded -> {
                speeds = commanded;
                writes.add(new Write(t, "route", commanded));
            },
            measured);
    }

    /** put the robot at {@code at}, at rest. */
    void place(Pose2d at) {
        pose = at;
        freeSim();
        sim = TempoNative.INSTANCE.tempo_sim_physics_new(
            at.getX(), at.getY(), at.getRotation().getRadians(), DT, 0.0, 0.0, 0.0, 0.0, 0.0, 0L);
    }

    Pose2d pose() {
        return pose;
    }

    /** the speeds commanded last. */
    ChassisSpeeds speeds() {
        return speeds;
    }

    /** the speeds the next loop's physics runs under, from a command other than the route. */
    void command(ChassisSpeeds commanded) {
        speeds = commanded;
        writes.add(new Write(t, "command", commanded));
    }

    /** one write to the drivetrain: the loop's clock, who wrote, and the speeds. */
    record Write(double t, String by, ChassisSpeeds speeds) {}

    /** every write to the drivetrain, in order. */
    final List<Write> writes = new ArrayList<>();

    /** the physics for one loop under the speeds commanded last, then the clock advances. */
    void advance() {
        if (sim == null) {
            place(pose);
        }
        double[] out = new double[8];
        assertNotEquals(0, TempoNative.INSTANCE.tempo_sim_physics_step(sim,
            speeds.vxMetersPerSecond, speeds.vyMetersPerSecond, speeds.omegaRadiansPerSecond,
            out));
        pose = wpiPose(out[3], out[4], out[5]);
        t += DT;
    }

    /**
     * run {@code command} from initialize to its end, a loop at a time, as the scheduler
     * would run it directly: execute, then isFinished, then end, then whatever it scheduled.
     * {@code everyLoop} runs after each execute. Returns whether it finished within
     * {@code maxS}; one that did not is interrupted.
     */
    boolean run(Object input, int stepIndex, double maxS, Runnable everyLoop) {
        Command command = exported(input);
        return run(command, stepIndex, maxS, everyLoop, true);
    }

    /**
     * {@link #run(Command, int, double, Runnable)}, with {@code direct} false for a command
     * that runs inside a larger one rather than directly under the scheduler.
     */
    boolean run(Object input, int stepIndex, double maxS, Runnable everyLoop,
            boolean direct) {
        Command command = exported(input);
        scheduler.direct = direct ? command : null;
        command.initialize();
        double until = t + maxS;
        try {
            while (t < until) {
                scheduler.beginLoop();
                command.execute();
                if (everyLoop != null) {
                    everyLoop.run();
                }
                RouteCommand connector = Setlist.connectorForTesting(lifecycle(command));
                CorePose core = connector == null
                    ? Setlist.routeReferenceForTesting(lifecycle(command)) : connector.referenceNow();
                Pose2d reference = core == null ? null : core.toWpi();
                boolean done = command.isFinished();
                if (done) {
                    // the scheduler has let go of a command by the time what its end
                    // scheduled starts.
                    scheduler.direct = null;
                    command.end(false);
                }
                ticks.add(new Tick(t, stepIndex, Setlist.connectingForTesting(lifecycle(command)), pose,
                    speeds, reference));
                scheduler.loop();
                advance();
                if (done) {
                    return true;
                }
            }
            command.end(true);
            return false;
        } finally {
            scheduler.direct = null;
        }
    }

    boolean run(Object input, double maxS) {
        Command command = exported(input);
        return run(command, 0, maxS, null);
    }

    /**
     * run {@code first} and {@code second} side by side, as a parallel group would, in that
     * order each loop, until {@code first} finishes; {@code second} is then interrupted.
     * Returns whether {@code first} finished within {@code maxS}.
     */
    boolean parallel(Object firstInput, Object secondInput, double maxS) {
        Command first = exported(firstInput);
        Command second = exported(secondInput);
        first.initialize();
        second.initialize();
        double until = t + maxS;
        while (t < until) {
            scheduler.beginLoop();
            first.execute();
            second.execute();
            boolean done = first.isFinished();
            if (done) {
                first.end(false);
                second.end(true);
            }
            ticks.add(new Tick(t, 0, false, pose, speeds, null));
            scheduler.loop();
            advance();
            if (done) {
                return true;
            }
        }
        first.end(true);
        second.end(true);
        return false;
    }

    /**
     * run {@code command} directly as a race with a command that finishes once {@code other}
     * holds: on that loop, after {@code command} executes, the race interrupts it. Returns
     * whether the race ended within {@code maxS}.
     */
    boolean race(Object input, java.util.function.BooleanSupplier other, double maxS) {
        Command command = exported(input);
        command.initialize();
        double until = t + maxS;
        while (t < until) {
            scheduler.beginLoop();
            command.execute();
            boolean finished = command.isFinished();
            boolean raced = !finished && other.getAsBoolean();
            if (finished || raced) {
                command.end(raced);
            }
            ticks.add(new Tick(t, 0, false, pose, speeds, null));
            scheduler.loop();
            advance();
            if (finished || raced) {
                return true;
            }
        }
        command.end(true);
        return false;
    }

    /** loops of the scheduler stand-in alone, until nothing it runs is left or maxS passes. */
    void runScheduled(double maxS) {
        double until = t + maxS;
        while (t < until && !scheduler.active.isEmpty()) {
            scheduler.beginLoop();
            scheduler.loop();
            advance();
        }
    }

    /**
     * run a Setlist's steps in order, as its sequence would, sharing one auto run whose
     * clock starts now. Tick step indices are positions in {@code steps()}.
     */
    Setlist.CompiledRoutes runSteps(Setlist setlist, double maxSPerStep) {
        Setlist.CompiledRoutes compiled = setlist.compiledRoutesForTesting();
        compiled.run().markStart(t);
        for (int i = 0; i < compiled.steps().size(); i++) {
            if (!runStep(compiled, i, maxSPerStep)) {
                throw new AssertionError("step " + i + " did not finish");
            }
        }
        return compiled;
    }

    /**
     * run a Setlist's top-level steps in order, as its sequence would, sharing one auto run
     * whose clock starts now: a branch runs as one step. Tick step indices are positions in
     * {@code steps()}.
     */
    Setlist.CompiledRoutes runTopSteps(Setlist setlist, double maxSPerStep) {
        Setlist.CompiledRoutes compiled = setlist.compiledTopStepsForTesting();
        compiled.run().markStart(t);
        for (int i = 0; i < compiled.steps().size(); i++) {
            if (!runStep(compiled, i, maxSPerStep)) {
                throw new AssertionError("step " + i + " did not finish");
            }
        }
        return compiled;
    }

    /** run step {@code index} of {@code compiled} in its auto run. */
    boolean runStep(Setlist.CompiledRoutes compiled, int index, double maxS) {
        return run(compiled.steps().get(index), index, maxS, compiled.run()::execute, false);
    }

    /** the pose on the last tick of {@code step}. */
    Pose2d lastPose(int step) {
        Pose2d last = null;
        for (Tick tick : ticks) {
            if (tick.step() == step) {
                last = tick.pose();
            }
        }
        return last;
    }

    /** the first tick of {@code step}'s route after its connecting drive, or -1. */
    int routeStart(int step) {
        for (int i = 0; i < ticks.size(); i++) {
            Tick tick = ticks.get(i);
            if (tick.step() == step && !tick.connecting()) {
                return i;
            }
        }
        return -1;
    }

    private void freeSim() {
        if (sim != null) {
            TempoNative.INSTANCE.tempo_sim_physics_free(sim);
            sim = null;
        }
    }

    @Override
    public void close() {
        freeSim();
        Setlist.resetForTesting();
    }
}
