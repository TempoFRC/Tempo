package com.tempo.internal.commands;

import com.tempo.internal.Background;
import java.util.ArrayDeque;
import java.util.Collection;
import java.util.Collections;
import java.util.IdentityHashMap;
import java.lang.ref.WeakReference;
import java.lang.ref.ReferenceQueue;
import java.util.Map;
import java.util.Objects;
import java.util.Set;

/** Scheduler-neutral lifecycle used by route execution and scheduler-free runs. */
public abstract class Lifecycle {
    public interface Wrapper { Lifecycle lifecycle(); }
    public enum Interruption { CANCEL_SELF, CANCEL_INCOMING }

    private final Set<Object> requirements = Collections.newSetFromMap(new IdentityHashMap<>());
    private String name = getClass().getSimpleName();
    private static final Map<Object, InputReference> inputs = new IdentityHashMap<>();
    private static final ReferenceQueue<Lifecycle> releasedInputs = new ReferenceQueue<>();
    private volatile Object exported;
    private static final ThreadLocal<Boolean> hookContext = ThreadLocal.withInitial(() -> false);

    public void initialize() {}
    // the hook whose start or loop last threw, and what it threw, for the line its auto
    // prints as it ends.
    private static Throwable hookFailure;
    private static String failedHookName;

    public final void initializeHook() {
        boolean previous = setHookContext(true);
        try {
            initialize();
        } catch (RuntimeException | Error failure) {
            noteHookFailure(failure);
            throw failure;
        } finally {
            setHookContext(previous);
        }
    }
    public final void executeHook() {
        boolean previous = setHookContext(true);
        try {
            execute();
        } catch (RuntimeException | Error failure) {
            noteHookFailure(failure);
            throw failure;
        } finally {
            setHookContext(previous);
        }
    }
    // the innermost hook keeps the failure: a hook that runs another names the one that threw.
    private void noteHookFailure(Throwable failure) {
        synchronized (Lifecycle.class) {
            if (hookFailure == failure) return;
            hookFailure = failure;
            try {
                failedHookName = getName();
            } catch (RuntimeException | Error unnamed) {
                failedHookName = getClass().getSimpleName();
            }
        }
    }
    /** the name of the hook that threw {@code failure}, or null when no hook did. */
    public static String failedHook(Throwable failure) {
        synchronized (Lifecycle.class) {
            return hookFailure == failure ? failedHookName : null;
        }
    }
    public static boolean startsHook() { return hookContext.get(); }
    /** Adapters clear the host thread's context while a coroutine yields to its scheduler. */
    public static boolean setHookContext(boolean value) {
        boolean previous = hookContext.get();
        hookContext.set(value);
        return previous;
    }
    public void execute() {}
    public void end(boolean interrupted) {}
    public boolean isFinished() { return false; }
    public boolean runsWhenDisabled() { return false; }
    public Interruption getInterruptionBehavior() { return Interruption.CANCEL_SELF; }
    public int priority() {
        return getInterruptionBehavior() == Interruption.CANCEL_INCOMING ? Integer.MAX_VALUE : 0;
    }
    public String getName() { return name; }
    public void setName(String value) { name = Objects.requireNonNull(value, "name"); }
    public Set<Object> getRequirements() { return Collections.unmodifiableSet(requirements); }
    public final void addRequirements(Object... values) { Collections.addAll(requirements, values); }
    public final void addRequirements(Collection<?> values) { requirements.addAll(values); }
    /**
     * whether the command an adapter exports for this one asks for its requirements each time
     * they are read. Every other command's are copied as it is exported.
     */
    public boolean requirementsReadLate() { return false; }
    public void prepareAtFreeze() {}
    public Object source() { return this; }

    /** Keeps adapter identity for this lifecycle without a global owner of completed runs. */
    public final Object exported() { return exported; }
    public final synchronized Object exported(java.util.function.Supplier<Object> make) {
        if (exported == null) exported = make.get();
        return exported;
    }

    /** Returns the command object belonging to the installed framework. */
    @SuppressWarnings("unchecked")
    public final <T> T command() {
        prepareAtFreeze();
        return (T) Frameworks.get().export(this);
    }

    public final void schedule() { Frameworks.get().schedule(this); }
    public final void cancel() { Frameworks.get().cancel(this); }
    public final boolean isScheduled() { return Frameworks.get().isScheduled(this); }
    public final boolean hasRequirement(Object requirement) { return getRequirements().contains(requirement); }
    public Lifecycle withName(String value) { setName(value); return this; }
    public Lifecycle ignoringDisable(boolean disabled) {
        Lifecycle inner = this;
        return new Lifecycle() {
            @Override public void initialize() { inner.initialize(); }
            @Override public void execute() { inner.execute(); }
            @Override public void end(boolean interrupted) { inner.end(interrupted); }
            @Override public boolean isFinished() { return inner.isFinished(); }
            @Override public String getName() { return inner.getName(); }
            @Override public Set<Object> getRequirements() { return inner.getRequirements(); }
            @Override public boolean runsWhenDisabled() { return disabled; }
            @Override public int priority() { return inner.priority(); }
            @Override public Interruption getInterruptionBehavior() {
                return inner.getInterruptionBehavior();
            }
            @Override public void prepareAtFreeze() { inner.prepareAtFreeze(); }
        };
    }

    /** Retains command identity and delays type validation until the auto freezes. */
    public static Lifecycle from(Object value) {
        if (value == null) return null;
        if (value instanceof Lifecycle command) return command;
        if (value instanceof Wrapper wrapper) return wrapper.lifecycle();
        synchronized (inputs) {
            releaseInputs();
            InputReference entry = inputs.get(value);
            Lifecycle existing = entry == null ? null : entry.get();
            if (existing != null) return existing;
            Input input = new Input(value);
            NEW_INPUTS.add(new WeakReference<>(input));
            return remember(value, input);
        }
    }

    // team commands given to Tempo that the loop has not read yet
    private static final java.util.concurrent.ConcurrentLinkedQueue<WeakReference<Input>>
        NEW_INPUTS = new java.util.concurrent.ConcurrentLinkedQueue<>();

    // what one robot loop spends reading team commands, across every read of that loop. The
    // window is shorter than a 20 ms loop, so each loop has a budget of its own. Only the loop
    // touches these.
    private static final long READ_BUDGET_NS = 1_000_000L;
    private static final long READ_WINDOW_NS = 15_000_000L;
    private static long readWindowStartNs = System.nanoTime() - READ_WINDOW_NS;
    private static long readSpentNs;
    private static int readRound;

    private static long beginReads() {
        long now = System.nanoTime();
        if (now - readWindowStartNs >= READ_WINDOW_NS) {
            readWindowStartNs = now;
            readSpentNs = 0L;
        }
        return now;
    }

    private static boolean readsLeft(long began) {
        return readSpentNs + System.nanoTime() - began < READ_BUDGET_NS;
    }

    private static void endReads(long began) {
        readSpentNs += System.nanoTime() - began;
    }

    /**
     * on the robot loop, ahead of a build on a helper thread: read the team commands given to
     * Tempo and never read, within this loop's budget. True once none is left; false leaves the
     * rest to a later loop. A loop that waits for its builds reads them all.
     */
    public static boolean readNewInputsOnLoop() {
        if (Background.onHelper() || NEW_INPUTS.isEmpty()) return true;
        boolean waits = Background.loopWaits();
        long began = beginReads();
        try {
            WeakReference<Input> next;
            while ((next = NEW_INPUTS.peek()) != null) {
                Input input = next.get();
                boolean unread = input != null && input.read == null;
                if (unread && !waits && !readsLeft(began)) return false;
                NEW_INPUTS.poll();
                if (unread) input.readOnLoop();
            }
            return true;
        } finally {
            endReads(began);
        }
    }

    /** Adapter-owned groups keep the same identity in scheduler callbacks and auto claims. */
    public static Lifecycle remember(Object value, Lifecycle command) {
        synchronized (inputs) {
            releaseInputs();
            inputs.put(value, new InputReference(value, command));
            return command;
        }
    }

    // the team commands the loop is reading ahead of a freeze on a helper thread; only the loop
    // touches it, and team code never runs under a lock here
    private static ArrayDeque<Input> toRead;

    /**
     * on the robot loop, ahead of a freeze on a helper thread: read what a freeze asks of every
     * team command, within this loop's budget. True once all are read; false leaves the rest to
     * the next call. A command already read since {@link #restartInputReads} is not read again.
     */
    public static boolean readInputsOnLoop() {
        if (toRead == null) {
            toRead = new ArrayDeque<>();
            synchronized (inputs) {
                releaseInputs();
                for (InputReference entry : inputs.values()) {
                    if (entry.get() instanceof Input input) toRead.add(input);
                }
            }
        }
        long began = beginReads();
        try {
            while (!toRead.isEmpty()) {
                Input next = toRead.peek();
                boolean unread = next.roundRead != readRound;
                if (unread && !readsLeft(began)) return false;
                toRead.poll();
                if (unread) next.readOnLoop();
            }
        } finally {
            endReads(began);
        }
        toRead = null;
        // a command given to Tempo during these reads
        return readNewInputsOnLoop();
    }

    /** start the next {@link #readInputsOnLoop} from every team command again. */
    public static void restartInputReads() {
        toRead = null;
        readRound++;
    }

    /**
     * a freeze on a helper thread reached team code the loop has not read. The freeze stops
     * here, and the loop makes it.
     */
    public static IllegalStateException notReadOnLoop() {
        return new NotReadOnLoop();
    }

    /** whether {@code failure} is, or was caused by, a freeze stopped by {@link #notReadOnLoop}. */
    public static boolean stoppedForLoop(Throwable failure) {
        for (Throwable at = failure; at != null; at = at.getCause()) {
            if (at instanceof NotReadOnLoop) return true;
            if (at.getCause() == at) return false;
        }
        return false;
    }

    private static final class NotReadOnLoop extends IllegalStateException {
        private static final long serialVersionUID = 1L;

        NotReadOnLoop() {
            super("[Tempo] a command was not read on the robot loop");
        }
    }

    private static void releaseInputs() {
        InputReference entry;
        while ((entry = (InputReference) releasedInputs.poll()) != null) inputs.remove(entry.source, entry);
    }

    private static final class InputReference extends WeakReference<Lifecycle> {
        private final Object source;
        InputReference(Object source, Lifecycle command) {
            super(command, releasedInputs);
            this.source = source;
        }
    }

    /**
     * a team's command. Everything asked of it runs on the robot loop: on one of Tempo's helper
     * threads a freeze reads the answers the loop saved, and with none it stops.
     */
    private static final class Input extends Lifecycle {
        // what the loop read, or why it could not
        private record Read(String name, Set<Object> requirements, boolean runsWhenDisabled,
                Interruption interruption, int priority, RuntimeException failure) {}

        private final Object value;
        private volatile Lifecycle delegate;
        private volatile Read read;
        // the round of reads that last read this command; only the loop touches it
        private int roundRead = -1;

        Input(Object value) { this.value = value; }
        private Lifecycle checked() {
            Lifecycle held = delegate;
            if (held == null) {
                // wrapping a command reads its requirements
                if (Background.onHelper()) {
                    saved();
                    throw notReadOnLoop();
                }
                Framework framework = Frameworks.forValue(value);
                if (!framework.accepts(value)) throw Frameworks.wrongCommand(value);
                held = framework.wrap(value);
                delegate = held;
            }
            return held;
        }

        // a helper that reaches a command the loop could not read stops with what it threw
        void readOnLoop() {
            roundRead = readRound;
            try {
                Lifecycle command = checked();
                read = new Read(command.getName(), command.getRequirements(),
                    command.runsWhenDisabled(), command.getInterruptionBehavior(),
                    command.priority(), null);
            } catch (RuntimeException unreadable) {
                read = new Read(null, null, false, null, 0, unreadable);
            }
        }

        private Read saved() {
            Read held = read;
            if (held == null) throw notReadOnLoop();
            if (held.failure() != null) throw held.failure();
            return held;
        }

        @Override public Object source() { return value; }
        @Override public void prepareAtFreeze() { checked().prepareAtFreeze(); }
        @Override public void initialize() { checked().initialize(); }
        @Override public void execute() { checked().execute(); }
        @Override public void end(boolean interrupted) { checked().end(interrupted); }
        @Override public boolean isFinished() { return checked().isFinished(); }
        @Override public Set<Object> getRequirements() {
            return Background.onHelper() ? saved().requirements() : checked().getRequirements();
        }
        @Override public String getName() {
            return Background.onHelper() ? saved().name() : checked().getName();
        }
        @Override public boolean runsWhenDisabled() {
            return Background.onHelper() ? saved().runsWhenDisabled()
                : checked().runsWhenDisabled();
        }
        @Override public int priority() {
            return Background.onHelper() ? saved().priority() : checked().priority();
        }
        @Override public Interruption getInterruptionBehavior() {
            return Background.onHelper() ? saved().interruption()
                : checked().getInterruptionBehavior();
        }
    }
}
