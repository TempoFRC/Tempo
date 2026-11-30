package com.tempo.wpi;

import com.tempo.Composer;
import com.tempo.Condition;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Time;
import com.tempo.internal.commands.Lifecycle;
import java.util.Objects;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;

/**
 * a path run with its own commands, for a group or a branch of a {@link Setlist}, made by
 * {@link Step#drive(Composer)}. Its commands mean what they mean after
 * {@link Setlist#drive(Composer)}, and belong to this run alone. Passing the step to a group
 * or branch fixes it: the step can be passed again, and any further command on it throws.
 */
public final class DriveStep implements Step {
    private final Composer path;
    private final RunCommands commands = new RunCommands();
    private boolean locked;

    DriveStep(Composer path) {
        this.path = Objects.requireNonNull(path, RunCommands.PATH_MISSING);
    }

    /**
     * scope the commands after this to the drive to waypoint {@code n} of the path, until the
     * next {@code at}. Waypoints count from 1 as the path editor numbers them; the start is not
     * one.
     *
     * @param n the waypoint, counted from 1; the start is not one
     * @return this DriveStep, for chaining
     */
    public DriveStep at(int n) {
        editable().at(n);
        return this;
    }

    /**
     * run {@code command} before the run (or before waypoint n's drive), and wait for it.
     *
     * @param commandValue the WPILib command to run
     * @return this DriveStep, for chaining
     */
    public DriveStep runBefore(Object commandValue) {
        Lifecycle command = Lifecycle.from(commandValue);
        editable().runBefore(command);
        return this;
    }

    /**
     * run {@code command} once the robot has covered {@code fraction} of the run's path distance
     * (after {@code at(n)}, of the drive to waypoint n). The command runs until it finishes or the
     * route ends. The trigger fires before its waypoint counts as reached; a drive that ends
     * without arriving does not fire it.
     *
     * @param fraction fraction of distance along the run's path, 0 to 1
     * @param commandValue the WPILib command to run
     * @return this DriveStep, for chaining
     */
    public DriveStep run(double fraction, Object commandValue) {
        Lifecycle command = Lifecycle.from(commandValue);
        editable().run(fraction, command);
        return this;
    }

    /**
     * run {@code action} once at {@code fraction} of the path distance, as
     * {@link #run(double, Object)}.
     *
     * @param fraction fraction of distance along the run's path, 0 to 1
     * @param action the action to run once
     * @return this DriveStep, for chaining
     */
    public DriveStep run(double fraction, Runnable action) {
        return run(fraction, com.tempo.internal.NativeHooks.once(action));
    }

    /**
     * run {@code command} from {@code from} to {@code to} of the run's path distance (after
     * {@code at(n)}, of the drive to waypoint n), and end it, interrupted, at {@code to} or when
     * the drive ends first.
     *
     * @param from fraction of distance along the run's path where the window starts, 0 to 1
     * @param to fraction of distance along the run's path where the window ends, 0 to 1
     * @param commandValue the WPILib command to run
     * @return this DriveStep, for chaining
     */
    public DriveStep run(double from, double to, Object commandValue) {
        Lifecycle command = Lifecycle.from(commandValue);
        editable().run(from, to, command);
        return this;
    }

    /**
     * run {@code command} when {@code when} holds during the run (or on waypoint n's drive).
     *
     * @param when the condition that fires the hook
     * @param commandValue the WPILib command to run
     * @return this DriveStep, for chaining
     */
    public DriveStep run(Condition when, Object commandValue) {
        Lifecycle command = Lifecycle.from(commandValue);
        editable().run(when, command);
        return this;
    }

    /**
     * run {@code command} while {@code condition} holds, from the start of the run's drive (or
     * waypoint n's drive) until the run ends, as {@link Setlist#runWhile(Condition, Object)}.
     *
     * @param condition the state that runs the hook while it holds
     * @param commandValue the WPILib command to run
     * @return this DriveStep, for chaining
     */
    public DriveStep runWhile(Condition condition, Object commandValue) {
        Lifecycle command = Lifecycle.from(commandValue);
        editable().runWhile(condition, command);
        return this;
    }

    /**
     * run {@code onStart} each time {@code condition} comes to hold, as {@link #runWhile(Condition, Object)}.
     *
     * @param condition the state that runs the hook while it holds
     * @param onStart runs each time the condition comes to hold
     * @return this DriveStep, for chaining
     */
    public DriveStep runWhile(Condition condition, Runnable onStart) {
        return runWhile(condition, com.tempo.internal.NativeHooks.window(onStart, null));
    }

    /**
     * run {@code onStart} each time {@code condition} comes to hold and {@code onEnd} each time
     * it stops holding or the run ends while it holds.
     *
     * @param condition the state that runs the hook while it holds
     * @param onStart runs each time the condition comes to hold
     * @param onEnd runs each time the condition stops holding, and when the run ends while it holds
     * @return this DriveStep, for chaining
     */
    public DriveStep runWhile(Condition condition, Runnable onStart, Runnable onEnd) {
        return runWhile(condition, com.tempo.internal.NativeHooks.window(onStart, onEnd));
    }

    /**
     * run {@code setlist}'s steps while {@code condition} holds; the Setlist must not drive.
     *
     * @param condition the state that runs the hook while it holds
     * @param setlist the Setlist to run; it must not drive
     * @return this DriveStep, for chaining
     */
    public DriveStep runWhile(Condition condition, Setlist setlist) {
        return runWhile(condition,
            com.tempo.internal.SetlistAccess.setlistHook("runWhile", setlist));
    }

    /**
     * run {@code setlist}'s steps before the run drives, and wait for them; it must not drive.
     *
     * @param setlist the Setlist to run; it must not drive
     * @return this DriveStep, for chaining
     */
    public DriveStep runBefore(Setlist setlist) {
        return runBefore(com.tempo.internal.SetlistAccess.setlistHook("runBefore", setlist));
    }

    /**
     * run {@code setlist}'s steps once the run arrives, and wait for them; it must not drive.
     *
     * @param setlist the Setlist to run; it must not drive
     * @return this DriveStep, for chaining
     */
    public DriveStep runAfter(Setlist setlist) {
        return runAfter(com.tempo.internal.SetlistAccess.setlistHook("runAfter", setlist));
    }

    /**
     * run {@code setlist}'s steps at {@code fraction} of the path distance; it must not drive.
     *
     * @param fraction fraction of distance along the run's path, 0 to 1
     * @param setlist the Setlist to run; it must not drive
     * @return this DriveStep, for chaining
     */
    public DriveStep run(double fraction, Setlist setlist) {
        return run(fraction, com.tempo.internal.SetlistAccess.setlistHook("run", setlist));
    }

    /**
     * run {@code setlist}'s steps over a window of the path distance; it must not drive.
     *
     * @param from fraction of distance along the run's path where the window starts, 0 to 1
     * @param to fraction of distance along the run's path where the window ends, 0 to 1
     * @param setlist the Setlist to run; it must not drive
     * @return this DriveStep, for chaining
     */
    public DriveStep run(double from, double to, Setlist setlist) {
        return run(from, to, com.tempo.internal.SetlistAccess.setlistHook("run", setlist));
    }

    /**
     * run {@code setlist}'s steps when {@code when} holds; it must not drive.
     *
     * @param when the condition that fires the hook
     * @param setlist the Setlist to run; it must not drive
     * @return this DriveStep, for chaining
     */
    public DriveStep run(Condition when, Setlist setlist) {
        return run(when, com.tempo.internal.SetlistAccess.setlistHook("run", setlist));
    }

    /**
     * run {@code command} once the run (or waypoint n's drive) arrives, and wait for it.
     *
     * @param commandValue the WPILib command to run
     * @return this DriveStep, for chaining
     */
    public DriveStep runAfter(Object commandValue) {
        Lifecycle command = Lifecycle.from(commandValue);
        editable().runAfter(command);
        return this;
    }

    /**
     * end the run (or waypoint n's drive) early once {@code check} is true.
     *
     * @param check read every loop; the run ends once it returns true
     * @return this DriveStep, for chaining
     */
    public DriveStep endWhen(BooleanSupplier check) {
        editable().endWhen(check);
        return this;
    }

    /**
     * end the run (or waypoint n's drive) once it has driven for {@code duration}.
     *
     * @param duration how long the run may drive before it gives up
     * @return this DriveStep, for chaining
     */
    public DriveStep giveUpAfter(Time duration) {
        RunCommands open = editable();
        Objects.requireNonNull(duration, RunCommands.GIVE_UP_MISSING);
        open.giveUpAfter(duration.in(Units.Seconds));
        return this;
    }

    /**
     * run {@code command} if the run (or waypoint n's drive) fails.
     *
     * @param commandValue the WPILib command to run
     * @return this DriveStep, for chaining
     */
    public DriveStep runOnFailure(Object commandValue) {
        Lifecycle command = Lifecycle.from(commandValue);
        editable().runOnFailure(command);
        return this;
    }

    /**
     * run {@code action} once before the run (or before waypoint n's drive).
     *
     * <p>A lambda or method reference that returns a {@code boolean} is a check that waits, one
     * that returns a command is a factory whose command runs, and any other is an action.
     *
     * @param action the action to run once
     * @return this DriveStep, for chaining
     */
    public DriveStep runBefore(Runnable action) {
        RunCommands open = editable();
        open.runBefore(Setlist.once(action));
        return this;
    }

    /**
     * hold the robot still before the run (or before waypoint n's drive) until {@code check}
     * returns true.
     *
     * <p>A lambda or method reference that returns a {@code boolean} is a check that waits, one
     * that returns a command is a factory whose command runs, and any other is an action.
     *
     * @param check read every loop; the robot holds still until it returns true
     * @return this DriveStep, for chaining
     */
    public DriveStep runBefore(BooleanSupplier check) {
        RunCommands open = editable();
        open.runBefore(Setlist.until(check));
        return this;
    }

    /**
     * run {@code action} once as the window from {@code from} to {@code to} starts, as
     * {@link #run(double, double, Object)}.
     *
     * <p>A lambda or method reference that returns a {@code boolean} is a check that waits, one
     * that returns a command is a factory whose command runs, and any other is an action.
     *
     * @param from fraction of distance along the run's path where the window starts, 0 to 1
     * @param to fraction of distance along the run's path where the window ends, 0 to 1
     * @param action the action to run once
     * @return this DriveStep, for chaining
     */
    public DriveStep run(double from, double to, Runnable action) {
        RunCommands open = editable();
        open.run(from, to, Setlist.once(action));
        return this;
    }

    /**
     * run {@code onStart} as the window from {@code from} to {@code to} starts and {@code onEnd}
     * as it ends, as {@link #run(double, double, Object)}.
     *
     * <p>A lambda or method reference that returns a {@code boolean} is a check that waits, one
     * that returns a command is a factory whose command runs, and any other is an action.
     *
     * @param from fraction of distance along the run's path where the window starts, 0 to 1
     * @param to fraction of distance along the run's path where the window ends, 0 to 1
     * @param onStart runs as the window starts
     * @param onEnd runs as the window ends
     * @return this DriveStep, for chaining
     */
    public DriveStep run(double from, double to, Runnable onStart, Runnable onEnd) {
        RunCommands open = editable();
        Objects.requireNonNull(onStart, RunCommands.COMMAND_MISSING);
        Objects.requireNonNull(onEnd, RunCommands.COMMAND_MISSING);
        open.run(from, to, com.tempo.internal.NativeHooks.window(onStart, onEnd));
        return this;
    }

    /**
     * run {@code action} once when {@code when} holds during the run (or on waypoint n's drive).
     *
     * <p>A lambda or method reference that returns a {@code boolean} is a check that waits, one
     * that returns a command is a factory whose command runs, and any other is an action.
     *
     * @param when the condition that fires the hook
     * @param action the action to run once
     * @return this DriveStep, for chaining
     */
    public DriveStep run(Condition when, Runnable action) {
        RunCommands open = editable();
        Objects.requireNonNull(when, RunCommands.CONDITION_MISSING);
        open.run(when, Setlist.once(action));
        return this;
    }

    /**
     * run {@code action} once the run (or waypoint n's drive) arrives.
     *
     * <p>A lambda or method reference that returns a {@code boolean} is a check that waits, one
     * that returns a command is a factory whose command runs, and any other is an action.
     *
     * @param action the action to run once
     * @return this DriveStep, for chaining
     */
    public DriveStep runAfter(Runnable action) {
        RunCommands open = editable();
        open.runAfter(Setlist.once(action));
        return this;
    }

    /**
     * once the run (or waypoint n's drive) arrives, hold the robot still until {@code check}
     * returns true.
     *
     * <p>A lambda or method reference that returns a {@code boolean} is a check that waits, one
     * that returns a command is a factory whose command runs, and any other is an action.
     *
     * @param check read every loop; the robot holds still until it returns true
     * @return this DriveStep, for chaining
     */
    public DriveStep runAfter(BooleanSupplier check) {
        RunCommands open = editable();
        open.runAfter(Setlist.until(check));
        return this;
    }

    /**
     * run {@code action} once if the run (or waypoint n's drive) fails.
     *
     * <p>A lambda or method reference that returns a {@code boolean} is a check that waits, one
     * that returns a command is a factory whose command runs, and any other is an action.
     *
     * @param action the action to run once
     * @return this DriveStep, for chaining
     */
    public DriveStep runOnFailure(Runnable action) {
        RunCommands open = editable();
        open.runOnFailure(Setlist.once(action));
        return this;
    }

    /**
     * make a command with {@code factory} and run it before the run (or waypoint n's drive) drives,
     * and wait for it.
     *
     * <p>A lambda or method reference whose call returns a value, such as
     * {@code () -> motor.setControl(request)}, also reaches this overload. Its call is the
     * action: it runs once as the hook starts, and a value that is not a command is dropped.
     *
     * @param factory makes the command each time the hook starts
     * @return this DriveStep, for chaining
     */
    public DriveStep runBefore(Supplier<?> factory) {
        RunCommands open = editable();
        open.runBefore(Setlist.factory("runBefore", factory));
        return this;
    }

    /**
     * make a command with {@code factory} and run it before the run (or waypoint n's drive) drives,
     * and wait for it.
     *
     * <p>{@code requirements} are the subsystems the command made requires; the auto holds them
     * from its freeze. A command made that requires another is refused as it is made, which ends
     * the auto.
     *
     * @param factory makes the command each time the hook starts
     * @param requirements the subsystems the command made requires
     * @return this DriveStep, for chaining
     */
    public DriveStep runBefore(Supplier<?> factory,
            Object... requirements) {
        RunCommands open = editable();
        open.runBefore(Setlist.factory("runBefore", factory, requirements));
        return this;
    }

    /**
     * make a command with {@code factory} and run it over the window from {@code from} to
     * {@code to}, as {@link #run(double, double, Object)}.
     *
     * <p>A lambda or method reference whose call returns a value, such as
     * {@code () -> motor.setControl(request)}, also reaches this overload. Its call is the
     * action: it runs once as the hook starts, and a value that is not a command is dropped.
     *
     * @param from fraction of distance along the run's path where the window starts, 0 to 1
     * @param to fraction of distance along the run's path where the window ends, 0 to 1
     * @param factory makes the command each time the hook starts
     * @return this DriveStep, for chaining
     */
    public DriveStep run(double from, double to, Supplier<?> factory) {
        RunCommands open = editable();
        open.run(from, to, Setlist.factory("run", factory));
        return this;
    }

    /**
     * make a command with {@code factory} and run it over the window from {@code from} to
     * {@code to}, as {@link #run(double, double, Object)}.
     *
     * <p>{@code requirements} are the subsystems the command made requires; the auto holds them
     * from its freeze. A command made that requires another is refused as it is made, which ends
     * the auto.
     *
     * @param from fraction of distance along the run's path where the window starts, 0 to 1
     * @param to fraction of distance along the run's path where the window ends, 0 to 1
     * @param factory makes the command each time the hook starts
     * @param requirements the subsystems the command made requires
     * @return this DriveStep, for chaining
     */
    public DriveStep run(double from, double to, Supplier<?> factory,
            Object... requirements) {
        RunCommands open = editable();
        open.run(from, to, Setlist.factory("run", factory, requirements));
        return this;
    }

    /**
     * make a command with {@code factory} and run it once the run (or waypoint n's drive) arrives,
     * and wait for it.
     *
     * <p>A lambda or method reference whose call returns a value, such as
     * {@code () -> motor.setControl(request)}, also reaches this overload. Its call is the
     * action: it runs once as the hook starts, and a value that is not a command is dropped.
     *
     * @param factory makes the command each time the hook starts
     * @return this DriveStep, for chaining
     */
    public DriveStep runAfter(Supplier<?> factory) {
        RunCommands open = editable();
        open.runAfter(Setlist.factory("runAfter", factory));
        return this;
    }

    /**
     * make a command with {@code factory} and run it once the run (or waypoint n's drive) arrives,
     * and wait for it.
     *
     * <p>{@code requirements} are the subsystems the command made requires; the auto holds them
     * from its freeze. A command made that requires another is refused as it is made, which ends
     * the auto.
     *
     * @param factory makes the command each time the hook starts
     * @param requirements the subsystems the command made requires
     * @return this DriveStep, for chaining
     */
    public DriveStep runAfter(Supplier<?> factory,
            Object... requirements) {
        RunCommands open = editable();
        open.runAfter(Setlist.factory("runAfter", factory, requirements));
        return this;
    }

    /**
     * make a command with {@code factory} and run it at {@code fraction} of the path distance,
     * as {@link #run(double, Object)}.
     *
     * <p>A lambda or method reference whose call returns a value, such as
     * {@code () -> motor.setControl(request)}, also reaches this overload. Its call is the
     * action: it runs once as the hook starts, and a value that is not a command is dropped.
     *
     * @param fraction fraction of distance along the run's path, 0 to 1
     * @param factory makes the command each time the hook starts
     * @return this DriveStep, for chaining
     */
    public DriveStep run(double fraction, Supplier<?> factory) {
        RunCommands open = editable();
        open.run(fraction, Setlist.factory("run", factory));
        return this;
    }

    /**
     * make a command with {@code factory} and run it at {@code fraction} of the path distance,
     * as {@link #run(double, Object)}.
     *
     * <p>{@code requirements} are the subsystems the command made requires; the auto holds them
     * from its freeze. A command made that requires another is refused as it is made, which ends
     * the auto.
     *
     * @param fraction fraction of distance along the run's path, 0 to 1
     * @param factory makes the command each time the hook starts
     * @param requirements the subsystems the command made requires
     * @return this DriveStep, for chaining
     */
    public DriveStep run(double fraction, Supplier<?> factory,
            Object... requirements) {
        RunCommands open = editable();
        open.run(fraction, Setlist.factory("run", factory, requirements));
        return this;
    }

    /**
     * make a command with {@code factory} and run it when {@code when} holds.
     *
     * <p>A lambda or method reference whose call returns a value, such as
     * {@code () -> motor.setControl(request)}, also reaches this overload. Its call is the
     * action: it runs once as the hook starts, and a value that is not a command is dropped.
     *
     * @param when the condition that fires the hook
     * @param factory makes the command each time the hook starts
     * @return this DriveStep, for chaining
     */
    public DriveStep run(Condition when, Supplier<?> factory) {
        RunCommands open = editable();
        Objects.requireNonNull(when, RunCommands.CONDITION_MISSING);
        open.run(when, Setlist.factory("run", factory));
        return this;
    }

    /**
     * make a command with {@code factory} and run it when {@code when} holds.
     *
     * <p>{@code requirements} are the subsystems the command made requires; the auto holds
     * them from its freeze. A command made that requires another is refused as it is made,
     * which ends the auto.
     *
     * @param when the condition that fires the hook
     * @param factory makes the command each time the hook starts
     * @param requirements the subsystems the command made requires
     * @return this DriveStep, for chaining
     */
    public DriveStep run(Condition when, Supplier<?> factory,
            Object... requirements) {
        RunCommands open = editable();
        Objects.requireNonNull(when, RunCommands.CONDITION_MISSING);
        open.run(when, Setlist.factory("run", factory, requirements));
        return this;
    }

    /**
     * make a command with {@code factory} and run it if the run (or waypoint n's drive) fails.
     *
     * <p>A lambda or method reference whose call returns a value, such as
     * {@code () -> motor.setControl(request)}, also reaches this overload. Its call is the
     * action: it runs once as the hook starts, and a value that is not a command is dropped.
     *
     * @param factory makes the command each time the hook starts
     * @return this DriveStep, for chaining
     */
    public DriveStep runOnFailure(Supplier<?> factory) {
        RunCommands open = editable();
        open.runOnFailure(Setlist.factory("runOnFailure", factory));
        return this;
    }

    /**
     * make a command with {@code factory} and run it if the run (or waypoint n's drive) fails.
     *
     * <p>{@code requirements} are the subsystems the command made requires; the auto holds
     * them from its freeze. A command made that requires another is refused as it is made,
     * which ends the auto.
     *
     * @param factory makes the command each time the hook starts
     * @param requirements the subsystems the command made requires
     * @return this DriveStep, for chaining
     */
    public DriveStep runOnFailure(Supplier<?> factory,
            Object... requirements) {
        RunCommands open = editable();
        open.runOnFailure(Setlist.factory("runOnFailure", factory, requirements));
        return this;
    }

    private RunCommands editable() {
        if (locked) {
            throw new IllegalStateException(
                "[Tempo] this step is already part of an auto; start a new Step.drive");
        }
        return commands;
    }

    Composer path() {
        return path;
    }

    /** the step's commands, which a group or branch takes as they stand. */
    RunCommands commands() {
        return commands;
    }

    /** a group or branch has taken the step: its commands are fixed from now on. */
    void lock() {
        locked = true;
    }

}
