package com.tempo.internal.cmd3;

import com.tempo.internal.commands.Lifecycle;
import com.tempo.internal.commands.Lifecycles;
import com.tempo.internal.commands.Framework;
import com.tempo.internal.commands.LocalRequirement;
import com.tempo.wpi.Warmable;
import com.tempo.wpi.WarmProgress;
import java.util.Arrays;
import java.util.Collections;
import java.util.IdentityHashMap;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.function.Consumer;
import java.util.function.Function;
import java.util.stream.Stream;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.SchedulerEvent;

/** Runs neutral route lifecycles and scoped command children on Commands v3. */
public final class Adapter implements Framework {
    private final Map<Object, Mechanism> localRequirements = new IdentityHashMap<>();
    private final ThreadLocal<Coroutine> activeBody = new ThreadLocal<>();
    private final Set<Runnable> loopActions = Collections.newSetFromMap(new IdentityHashMap<>());
    private Scheduler direct;

    private static final StackWalker STACK = StackWalker.getInstance();
    private static final Function<Stream<StackWalker.StackFrame>, Boolean> CANCEL_ALL_ON_STACK =
        new CancelAllOnStack();

    /** whether this call is inside {@code Scheduler.cancelAll}. */
    private static final class CancelAllOnStack
            implements Function<Stream<StackWalker.StackFrame>, Boolean> {
        @Override public Boolean apply(Stream<StackWalker.StackFrame> frames) {
            for (var walked = frames.iterator(); walked.hasNext(); ) {
                StackWalker.StackFrame frame = walked.next();
                if (frame.getMethodName().equals("cancelAll")
                        && frame.getClassName().equals("org.wpilib.command3.Scheduler")) {
                    return true;
                }
            }
            return false;
        }
    }

    {
        // the walker's classes load with the adapter, not on the loop of the first interrupt
        STACK.walk(CANCEL_ALL_ON_STACK);
    }

    private Scheduler directScheduler() {
        if (direct == null) direct = Scheduler.createIndependentScheduler();
        return direct;
    }
    public void pollDirect() { if (direct != null) direct.run(); }

    private Scheduler scheduler() { return Scheduler.getDefault(); }
    public boolean accepts(Object value) { return value instanceof org.wpilib.command3.Command; }
    public boolean acceptsRequirement(Object value) {
        return value instanceof Mechanism || value instanceof LocalRequirement;
    }
    public Lifecycle wrap(Object value) { return new External((org.wpilib.command3.Command) value); }
    @SuppressWarnings("unchecked")
    public <C> Lifecycle coroutine(String name, com.tempo.CoroutineBody<C> body, Object[] requirements) {
        com.tempo.internal.commands.Frameworks.validateRequirements(Arrays.asList(requirements));
        return wrap(org.wpilib.command3.Command.requiring(Arrays.stream(requirements)
            .map(this::requirement).toList()).executing(co -> body.run((C) co)).named(name));
    }
    public Object export(Lifecycle command) {
        Object source = command.source();
        if (source instanceof org.wpilib.command3.Command raw) return raw;
        Object existing = command.exported();
        if (existing != null) return existing;
        return command.exported(() -> new Bridge(command));
    }
    private org.wpilib.command3.Command nativeCommand(Lifecycle command) {
        return (org.wpilib.command3.Command) export(command);
    }
    private Lifecycle neutral(org.wpilib.command3.Command command) {
        if (command == null) return null;
        return command instanceof Bridge bridge ? bridge.body : Lifecycle.from(command);
    }
    private Mechanism requirement(Object value) {
        if (value instanceof Mechanism mechanism) return mechanism;
        if (value instanceof LocalRequirement local) {
            return localRequirements.computeIfAbsent(value, ignored -> new Mechanism() {
                @Override public String getName() { return local.getName(); }
            });
        }
        throw new IllegalArgumentException("[Tempo] expected a Commands v3 mechanism; got "
            + value.getClass().getName());
    }
    public void schedule(Lifecycle command) {
        Scheduler.ScheduleResult result = scheduler().schedule(nativeCommand(command));
        if (result instanceof Scheduler.ScheduleResult.Failure) {
            if (!com.tempo.internal.TempoConsole.quiet()) {
                System.err.println("[Tempo] command '" + command.getName() + "' could not start: "
                    + result);
            }
        }
    }
    public void cancel(Lifecycle command) { scheduler().cancel(nativeCommand(command)); }
    public boolean isScheduled(Lifecycle command) {
        return scheduler().isScheduledOrRunning(nativeCommand(command));
    }
    public Lifecycle requiring(Object value) {
        var running = scheduler().getRunningCommandsFor(requirement(value));
        return running.isEmpty() ? null : neutral(running.getFirst());
    }
    public Lifecycle defaultCommand(Object value) {
        return neutral(scheduler().getDefaultCommandFor(requirement(value)));
    }
    public String requirementName(Object value) { return requirement(value).getName(); }
    public Object identity() { return scheduler(); }
    public boolean supportsRecoveryTails() { return false; }
    // a v3 cancel of the running command, or of its ancestor, yields and never returns.
    @Override public boolean runsCaller(Lifecycle command) {
        Object exported = command.exported();
        if (exported == null) return false;
        Scheduler now = scheduler();
        for (var running = now.currentCommand(); running != null;
                running = now.getParentOf(running)) {
            if (running == exported) return true;
        }
        return false;
    }
    @Override public boolean hasParent(Lifecycle command) {
        return command.exported() instanceof org.wpilib.command3.Command exported
            && scheduler().getParentOf(exported) != null;
    }
    public boolean blocks(Lifecycle running, Lifecycle incoming) {
        return running.priority() > incoming.priority();
    }
    public void onCommandEnd(Consumer<Lifecycle> action) {
        scheduler().addEventListener(event -> {
            if (event instanceof SchedulerEvent.Completed ended) action.accept(neutral(ended.command()));
            else if (event instanceof SchedulerEvent.Canceled ended) action.accept(neutral(ended.command()));
            else if (event instanceof SchedulerEvent.CompletedWithError ended) action.accept(neutral(ended.command()));
        });
    }
    public void onCommandInitialize(Consumer<Lifecycle> action) {
        Set<org.wpilib.command3.Command> started = Collections.newSetFromMap(new IdentityHashMap<>());
        scheduler().addEventListener(event -> {
            if (event instanceof SchedulerEvent.Mounted mounted && started.add(mounted.command())) {
                action.accept(neutral(mounted.command()));
            } else if (event instanceof SchedulerEvent.Completed ended) started.remove(ended.command());
            else if (event instanceof SchedulerEvent.Canceled ended) started.remove(ended.command());
            else if (event instanceof SchedulerEvent.CompletedWithError ended) started.remove(ended.command());
        });
    }
    public void onLoopStart(Runnable action) {
        if (loopActions.add(action)) scheduler().getDefaultEventLoop().bind(action);
    }

    private final Map<Scheduler, Set<Child>> hookQueues = new java.util.WeakHashMap<>();

    private void queue(Child hook) {
        Set<Child> hooks = hookQueues.computeIfAbsent(hook.owner, owner -> {
            Set<Child> pending = Collections.newSetFromMap(new IdentityHashMap<>());
            owner.getDefaultEventLoop().bind(() -> {
                for (Child running : List.copyOf(pending)) running.tickHook();
                pending.removeIf(running -> running.done);
            });
            return pending;
        });
        hook.queue = hooks;
        hooks.add(hook);
    }

    public Lifecycle group(Lifecycles.Group kind, Lifecycle[] members) {
        org.wpilib.command3.Command[] children = Arrays.stream(members)
            .map(this::nativeCommand).toArray(org.wpilib.command3.Command[]::new);
        Set<Mechanism> requirements = Collections.newSetFromMap(new IdentityHashMap<>());
        for (var child : children) requirements.addAll(child.requirements());
        var group = org.wpilib.command3.Command.requiring(requirements).executing(co -> {
            co.setCancelOnForkFailure(false);
            switch (kind) {
                case SEQUENCE -> { for (var child : children) co.await(child); }
                case PARALLEL -> co.awaitAll(children);
                case RACE -> co.awaitAny(children);
                case DEADLINE -> {
                    if (co.fork(children).successful()) {
                        while (co.scheduler().isScheduledOrRunning(children[0])) co.yield();
                        for (int i = 1; i < children.length; i++) co.scheduler().cancel(children[i]);
                    }
                }
            }
        }).named("Tempo " + kind.name().toLowerCase(java.util.Locale.ROOT));
        return new External(group);
    }

    private final class Bridge implements org.wpilib.command3.Command, Warmable, Lifecycle.Wrapper {
        private final Lifecycle body;
        private Set<Mechanism> requirements;
        // the body's requirements as last mapped, for a body that reads them late; null otherwise.
        private Set<Object> mappedRequirements;
        private boolean running;
        @Override public Lifecycle lifecycle() { return body; }

        Bridge(Lifecycle body) {
            this.body = body;
            if (!body.requirementsReadLate()) requirements = mapped(body.getRequirements());
        }
        private Set<Mechanism> mapped(Set<Object> values) {
            return Set.copyOf(values.stream().map(Adapter.this::requirement).toList());
        }
        @Override public String name() { return body.getName(); }
        @Override public Set<Mechanism> requirements() {
            if (body.requirementsReadLate()) {
                Set<Object> read = body.getRequirements();
                if (read != mappedRequirements) {
                    mappedRequirements = read;
                    requirements = mapped(read);
                }
            }
            return requirements;
        }
        @Override public int priority() { return body.priority(); }
        @Override public void run(Coroutine co) {
            running = true;
            co.setCancelOnForkFailure(false);
            try {
                Coroutine previous = activeBody.get();
                activeBody.set(co);
                try { body.initialize(); } finally { activeBody.set(previous); }
                while (running) {
                    previous = activeBody.get();
                    activeBody.set(co);
                    try {
                        body.execute();
                        if (!running) return;
                        if (body.isFinished()) { finish(false); return; }
                    } finally { activeBody.set(previous); }
                    co.yield();
                }
            } catch (RuntimeException | Error failure) {
                try { finish(true); } catch (RuntimeException | Error cleanup) { failure.addSuppressed(cleanup); }
                throw failure;
            }
        }
        private void finish(boolean interrupted) {
            if (!running) return;
            running = false;
            body.end(interrupted);
        }
        @Override public void onCancel() { finish(true); }
        @Override public void warmup() { if (body instanceof Warmable warmable) warmable.warmup(); }
        @Override public WarmProgress warmProgress() {
            return body instanceof Warmable warmable ? warmable.warmProgress() : new WarmProgress(0, 0, false);
        }
    }

    private final class External extends Lifecycle {
        private final org.wpilib.command3.Command raw;
        private final Set<Object> requirements;
        private Child child;

        External(org.wpilib.command3.Command raw) {
            this.raw = raw;
            requirements = Set.copyOf(raw.requirements());
        }
        @Override public Object source() { return raw; }
        @Override public String getName() { return raw.name(); }
        @Override public Set<Object> getRequirements() { return requirements; }
        @Override public int priority() { return raw.priority(); }
        @Override public Interruption getInterruptionBehavior() {
            return raw.priority() > 0 ? Interruption.CANCEL_INCOMING : Interruption.CANCEL_SELF;
        }
        @Override public void initialize() {
            Coroutine parent = activeBody.get();
            child = new Child(raw, Lifecycle.startsHook(),
                parent == null ? directScheduler() : parent.scheduler());
            // AutoRun owns recovery lifetimes across routes; route cleanup owns other hooks.
            if (child.protect) {
                queue(child);
                return;
            }
            boolean hook = Lifecycle.setHookContext(false);
            activeBody.remove();
            try {
                boolean started = parent == null ? child.owner.schedule(child).successful()
                    : parent.fork(child).successful();
                if (!started) child.done = true;
            } finally {
                activeBody.set(parent);
                Lifecycle.setHookContext(hook);
            }
        }
        @Override public boolean isFinished() { return child == null || child.done; }
        @Override public void end(boolean interrupted) {
            Child running = child;
            child = null;
            if (running != null && !running.done) {
                if (running.protect) running.onCancel();
                else if (running.owner != direct && STACK.walk(CANCEL_ALL_ON_STACK)) {
                    endInsideCancelAll(running.owner, running);
                } else running.owner.cancel(running);
            }
        }
    }

    /**
     * end {@code command} and what it forked as a cancel would, from inside
     * {@code Scheduler.cancelAll}. That call walks the running commands with a live iterator, so
     * a cancel made during it throws {@code ConcurrentModificationException} at the walk's next
     * step. The walk reaches every command and removes it, so only Tempo's own are ended here,
     * which keeps a step's end ahead of its auto's {@code finallyDo}; their second end does
     * nothing, and a team's command ends once, as the walk reaches it.
     */
    private void endInsideCancelAll(Scheduler walking, org.wpilib.command3.Command command) {
        if (command instanceof Child child) {
            child.onExit();
            child.onCancel();
        } else if (command instanceof Bridge bridge) {
            bridge.onCancel();
        }
        for (var running : walking.getRunningCommands()) {
            if (walking.getParentOf(running) == command) endInsideCancelAll(walking, running);
        }
    }

    /** A hook's descendant failures stay inside its private scheduler. */
    private final class Child implements org.wpilib.command3.Command {
        private final org.wpilib.command3.Command raw;
        private final boolean protect;
        private final Scheduler owner;
        private Scheduler nested;
        private Set<Child> queue;
        private boolean started;
        private boolean cleaned;
        private boolean exited;
        private boolean done;

        Child(org.wpilib.command3.Command raw, boolean protect, Scheduler owner) {
            this.raw = raw;
            this.protect = protect;
            this.owner = owner;
        }
        @Override public String name() { return raw.name(); }
        @Override public Set<Mechanism> requirements() { return raw.requirements(); }
        @Override public int priority() { return raw.priority(); }
        @Override public void run(Coroutine co) {
            started = true;
            try { raw.run(co); }
            finally { done = true; }
        }
        private void tickHook() {
            if (done) return;
            try {
                if (nested == null) {
                    nested = Scheduler.createIndependentScheduler();
                    protectedRoot = org.wpilib.command3.Command.requiring(raw.requirements())
                        .executing(inner -> { started = true; raw.run(inner); })
                        .whenCanceled(this::cleanup).named(raw.name());
                    nested.schedule(protectedRoot);
                }
                nested.run();
                done = !nested.isScheduledOrRunning(protectedRoot);
            } catch (RuntimeException | Error failure) {
                done = true;
                if (!com.tempo.internal.TempoConsole.quiet()) {
                    System.err.println("[Tempo] hook '" + raw.name() + "' failed: " + failure);
                }
            }
            if (done) exitOnce();
        }
        private org.wpilib.command3.Command protectedRoot;
        private void cleanup() {
            if (started && !cleaned) { cleaned = true; raw.onCancel(); }
        }
        private void exitOnce() {
            if (started && !exited) { exited = true; Exits.exit(raw); }
        }
        @Override public void onCancel() {
            if (done) return;
            done = true;
            if (queue != null) queue.remove(this);
            try {
                if (nested != null) nested.cancelAll();
            } finally {
                cleanup();
                if (protect) exitOnce();
            }
        }
        // the scheduler that runs an unprotected child calls this on alpha-8 as the child
        // stops; a protected child's exit follows its private scheduler in tickHook and onCancel.
        public void onExit() {
            if (!protect) exitOnce();
        }
    }
}
