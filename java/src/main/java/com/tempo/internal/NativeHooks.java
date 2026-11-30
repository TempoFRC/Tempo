package com.tempo.internal;

import com.tempo.internal.commands.Lifecycle;
import java.util.Objects;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;

/**
 * the commands a hook written as a {@link Runnable} or {@link BooleanSupplier} runs as. Each
 * requires no subsystem and keeps what it was made from as its {@link Native#source()}, which
 * {@code CommandRegistry} looks up when the command itself carries no effect. A route runs
 * them as part of itself, as it runs any hook command, so they need no scheduler.
 *
 * <ul>
 *   <li>{@link #once(Runnable)}, named {@code runOnce}: runs the action as it starts and
 *       finishes at once.
 *   <li>{@link #until(BooleanSupplier)}, named {@code waitUntil}: finishes once the check
 *       returns true, or, given a timeout, once that much time has passed on the auto's clock,
 *       whichever comes first. A route waiting on one before or after a leg holds the robot
 *       still.
 *   <li>{@link #window(Runnable, Runnable)}, named {@code startEnd}: runs the first action as
 *       it starts and the second as it ends, and never finishes on its own.
 *   <li>{@link #factory(String, Supplier, Object...)}, named {@code commandFactory}: calls
 *       its supplier once as it starts. A command returned is run to its end. Anything else
 *       returned, or nothing, means the call was an action, which has run, and the hook is
 *       done: javac resolves an expression lambda or method reference whose call returns a
 *       value, such as {@code () -> motor.setControl(request)}, to the {@code Supplier}
 *       overload over the {@code Runnable} one. The supplier is never called before the hook
 *       starts, so what it returns is known only then. The hook requires the subsystems
 *       declared beside it, which the auto holds from its freeze. A command made as the hook
 *       runs that requires the drivetrain, or any subsystem not declared, is refused as it is
 *       made, which ends the auto. An arrival is driven by a command, so an
 *       {@code arriveWith} supplier that returns no command is refused as it runs. A refusal
 *       ends the whole auto at its root, which says it on the console and keeps it out of the
 *       robot loop.
 * </ul>
 */
public final class NativeHooks {
    private NativeHooks() {}

    static final String RUNNABLE_MISSING = "[Tempo] a hook's action is required here; got none";
    static final String FACTORY_MISSING =
        "[Tempo] a hook's command factory is required here; got none";
    static final String FACTORY_MADE_NOTHING = "[Tempo] a hook's command factory made no command";
    static final String CHECK_MISSING = "[Tempo] a hook's wait check is required here; got none";
    // tests/fixtures/api/commandWorkflow.json, messages.waitTimeout
    static final String WAIT_TIMEOUT =
        "[Tempo] a waitUntil timeout must be finite and positive; got {value}";
    // tests/fixtures/api/runnableAcceptance.json, factoryMessages.drivetrain
    static final String FACTORY_DRIVES = "[Tempo] the {hook} command factory made '{name}',"
        + " which requires the drivetrain its route drives; run that command as its own Setlist"
        + " step";
    static final String ARRIVAL_NEEDS_COMMAND = "[Tempo] the arriveWith lambda returned a"
        + " {type}, not a command; an arrival is driven by a command, and an action goes in"
        + " run(...) or runAfter(...)";
    static final String RETURNED_AUTHORING = "[Tempo] the {hook} lambda returned a {type},"
        + " which does not run from there; pass the {type} itself in place of the lambda";

    /**
     * a hook that completes itself as the route or Setlist holding it freezes, before anything
     * reads what it requires.
     */
    public interface FreezeHook {
        void prepareAtFreeze();
    }

    /** complete {@code hook} for its auto's freeze, when it is a {@link FreezeHook}. */
    public static void prepareAtFreeze(Lifecycle hook) {
        if (hook != null) {
            hook.prepareAtFreeze();
            com.tempo.internal.commands.Frameworks.validateRequirements(hook.getRequirements());
        }
    }

    /** a hook command made from a team's own action or check. */
    public abstract static class Native extends Lifecycle {
        /** the {@link Runnable}, {@link BooleanSupplier} or start action it was made from. */
        public abstract Object source();

        /** what besides its source tells two hooks of this kind apart, such as a timeout. */
        public String detail() {
            return "";
        }
    }

    /** a command that runs {@code action} once as it starts. */
    public static Lifecycle once(Runnable action) {
        return new Once(Objects.requireNonNull(action, RUNNABLE_MISSING));
    }

    /** a command that finishes once {@code check} returns true. */
    public static Lifecycle until(BooleanSupplier check) {
        return new Until(Objects.requireNonNull(check, CHECK_MISSING), Double.NaN);
    }

    /**
     * a command that finishes once {@code check} returns true or {@code timeoutS} seconds have
     * passed since it started, whichever comes first. A timeout is not a failure: what follows
     * runs either way.
     */
    public static Lifecycle until(BooleanSupplier check, double timeoutS) {
        Objects.requireNonNull(check, CHECK_MISSING);
        if (!Double.isFinite(timeoutS) || timeoutS <= 0.0) {
            throw new IllegalArgumentException(
                WAIT_TIMEOUT.replace("{value}", String.valueOf(timeoutS)));
        }
        return new Until(check, timeoutS);
    }

    /** a command that runs {@code onStart} as it starts and {@code onEnd}, when given, as it ends. */
    public static Lifecycle window(Runnable onStart, Runnable onEnd) {
        return new Window(Objects.requireNonNull(onStart, RUNNABLE_MISSING), onEnd);
    }

    /**
     * a command that calls {@code factory} as it starts and runs the command it returns, or is
     * done when it returns anything else, for the hook method {@code hook}, requiring
     * {@code requirements}.
     */
    public static Lifecycle factory(String hook, Supplier<?> factory,
            Object... requirements) {
        Objects.requireNonNull(requirements, "requirements");
        for (Object requirement : requirements) {
            Objects.requireNonNull(requirement, "requirement");
        }
        return new Factory(hook, Objects.requireNonNull(factory, FACTORY_MISSING), requirements);
    }

    /** {@code step} as a command: a command as it is, a {@link Runnable} as {@link #once}. */
    public static Object asStep(Object step) {
        return com.tempo.internal.commands.Frameworks.accepts(step) || !(step instanceof Runnable action) ? step : once(action);
    }

    /** Defers framework validation until freeze without executing the coroutine body. */
    public static <C> Lifecycle coroutine(String hook, com.tempo.CoroutineBody<C> body,
            Object... requirements) {
        return new CoroutineHook<>(hook, Objects.requireNonNull(body, "coroutine body"),
            Objects.requireNonNull(requirements, "requirements").clone());
    }

    private static final class CoroutineHook<C> extends Native {
        private final com.tempo.CoroutineBody<C> body;
        private final Object[] requirements;
        private Lifecycle delegate;

        CoroutineHook(String hook, com.tempo.CoroutineBody<C> body, Object[] requirements) {
            this.body = body;
            this.requirements = requirements;
            addRequirements(requirements);
            setName(hook + " coroutine");
        }
        @Override public Object source() { return body; }
        @Override public void prepareAtFreeze() {
            if (delegate == null) delegate = com.tempo.internal.commands.Frameworks.forCoroutine()
                .coroutine(getName(), body, requirements);
        }
        @Override public void initialize() { prepareAtFreeze(); delegate.initialize(); }
        @Override public void execute() { delegate.execute(); }
        @Override public boolean isFinished() { return delegate == null || delegate.isFinished(); }
        @Override public void end(boolean interrupted) { if (delegate != null) delegate.end(interrupted); }
    }

    private static final class Once extends Native {
        private final Runnable action;

        Once(Runnable action) {
            this.action = action;
            setName("runOnce");
        }

        @Override public Object source() { return action; }
        @Override public void initialize() { action.run(); }
        @Override public boolean isFinished() { return true; }
    }

    private static final class Until extends Native {
        private final BooleanSupplier check;
        // NaN waits for the check alone.
        private final double timeoutS;
        private double startS;

        Until(BooleanSupplier check, double timeoutS) {
            this.check = check;
            this.timeoutS = timeoutS;
            setName("waitUntil");
        }

        @Override public Object source() { return check; }
        @Override public String detail() {
            return Double.isNaN(timeoutS) ? "" : "timeout " + timeoutS;
        }
        @Override public void initialize() {
            if (!Double.isNaN(timeoutS)) startS = SetlistAccess.clock();
        }
        @Override public boolean isFinished() {
            return check.getAsBoolean()
                || (!Double.isNaN(timeoutS) && SetlistAccess.clock() - startS >= timeoutS);
        }
    }

    private static final class Window extends Native {
        private final Runnable onStart;
        private final Runnable onEnd;

        Window(Runnable onStart, Runnable onEnd) {
            this.onStart = onStart;
            this.onEnd = onEnd;
            setName("startEnd");
        }

        @Override public Object source() { return onStart; }
        @Override public void initialize() { onStart.run(); }
        @Override public boolean isFinished() { return false; }
        @Override public void end(boolean interrupted) {
            if (onEnd != null) onEnd.run();
        }
    }

    private static final class Factory extends Native {
        private final String hook;
        private final Supplier<?> factory;
        private Lifecycle made;
        private boolean saidReturned;

        Factory(String hook, Supplier<?> factory, Object[] requirements) {
            this.hook = hook;
            this.factory = factory;
            addRequirements(requirements);
            setName("commandFactory");
        }

        @Override public Object source() { return factory; }

        @Override public void initialize() {
            made = null;
            Object value = factory.get();
            if (value == null || !com.tempo.internal.commands.Frameworks.accepts(value)) {
                ranAsAction(value);
                return;
            }
            Lifecycle command = Lifecycle.from(value);
            command.prepareAtFreeze();
            refuseUndeclared(command);
            made = command;
            command.initialize();
        }

        /**
         * the supplier returned {@code value}, which is no command: its call was the action.
         * An arrival cannot be an action, and a Composer, Setlist or drive step returned is
         * said once, since it does not run.
         */
        private void ranAsAction(Object value) {
            if (hook.equals("arriveWith")) {
                throw new IllegalStateException(value == null ? FACTORY_MADE_NOTHING
                    : ARRIVAL_NEEDS_COMMAND.replace("{type}", typeName(value)));
            }
            if (!saidReturned
                    && (value instanceof com.tempo.wpi.Step || value instanceof com.tempo.Auto)) {
                saidReturned = true;
                TempoConsole.err(RETURNED_AUTHORING.replace("{hook}", hook)
                    .replace("{type}", typeName(value)));
            }
        }

        /** the class name of {@code value}, in full for a class with no simple name. */
        private static String typeName(Object value) {
            String simple = value.getClass().getSimpleName();
            return simple.isEmpty() ? value.getClass().getName() : simple;
        }

        @Override public void execute() {
            if (made != null) made.execute();
        }
        @Override public boolean isFinished() { return made == null || made.isFinished(); }
        @Override public void end(boolean interrupted) {
            Lifecycle running = made;
            made = null;
            if (running != null) running.end(interrupted);
        }

        /**
         * refuse {@code command} when it needs the drivetrain the route drives, or a subsystem
         * this hook did not declare: the auto holds only what was declared.
         */
        private void refuseUndeclared(Lifecycle command) {
            Object drive = SetlistAccess.driveOwnerIdentity();
            // a hook runs beside its route, which drives; a Setlist step may drive when it
            // declares the drivetrain, and an arriveWith command takes the drivetrain over
            // from its route.
            boolean drives = hook.equals("arriveWith");
            if (!hook.equals("then") && !drives && command.getRequirements().contains(drive)) {
                throw new IllegalStateException(FACTORY_DRIVES.replace("{hook}", hook)
                    .replace("{name}", command.getName()));
            }
            java.util.List<String> undeclared = new java.util.ArrayList<>();
            for (Object requirement : command.getRequirements()) {
                if (!getRequirements().contains(requirement) && !(drives && requirement == drive)) {
                    undeclared.add(com.tempo.internal.commands.Frameworks.requirementName(requirement));
                }
            }
            if (!undeclared.isEmpty()) {
                java.util.Collections.sort(undeclared);
                String names = String.join(", ", undeclared);
                throw new IllegalStateException("[Tempo] the " + hook + " command factory made '"
                    + command.getName() + "', which requires " + names + " that the hook did not"
                    + " declare; declare them beside the factory: " + hook + "(factory, " + names
                    + ")");
            }
        }
    }
}
