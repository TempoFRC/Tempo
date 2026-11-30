package com.tempo.internal;

import com.tempo.internal.commands.Lifecycle;
import java.util.function.Consumer;

/** Command ownership operations the route adapter performs on the scheduler. */
public interface SchedulerPort {
    boolean isScheduled(Lifecycle command);
    void schedule(Lifecycle command);
    void cancel(Lifecycle command);
    /** the scheduled command that requires {@code subsystem}, or null. */
    Lifecycle requiring(Object subsystem);
    /** the default command registered for {@code subsystem}, or null. */
    Lifecycle defaultCommand(Object subsystem);
    /** the scheduler this port reaches, which a callback is registered with once. */
    Object identity();
    /** run {@code action} with every command that ends from now on, finished or interrupted. */
    void onCommandEnd(Consumer<Lifecycle> action);
    /** run {@code action} with every command the scheduler starts from now on. */
    void onCommandInitialize(Consumer<Lifecycle> action);
    /**
     * run {@code action} as every scheduler loop from now on starts, before any binding or
     * command runs in it. Asked again with the same action, it stays registered once, and is
     * registered again when the scheduler has dropped its subsystems.
     */
    void onLoopStart(Runnable action);

    /** whether the code calling now runs inside {@code command}, so canceling it never returns. */
    default boolean runsCaller(Lifecycle command) { return false; }

    /** whether {@code command} runs as the child of another command the scheduler holds. */
    default boolean hasParent(Lifecycle command) { return false; }

    /**
     * no scheduler: what a run {@code Tempo.update()} drives answers, whose route commands are
     * never scheduled and run their hooks themselves.
     */
    SchedulerPort NONE = new SchedulerPort() {
        public boolean isScheduled(Lifecycle command) { return false; }
        public void schedule(Lifecycle command) {
            throw new IllegalStateException(
                "[Tempo] an auto run without the command scheduler cannot schedule '"
                    + command.getName() + "'");
        }
        public void cancel(Lifecycle command) { }
        public Lifecycle requiring(Object subsystem) { return null; }
        public Lifecycle defaultCommand(Object subsystem) { return null; }
        public Object identity() { return this; }
        public void onCommandEnd(Consumer<Lifecycle> action) { }
        public void onCommandInitialize(Consumer<Lifecycle> action) { }
        public void onLoopStart(Runnable action) { }
    };

    SchedulerPort REAL = new SchedulerPort() {
        private com.tempo.internal.commands.Framework adapter() {
            return com.tempo.internal.commands.Frameworks.get();
        }
        public boolean isScheduled(Lifecycle command) { return adapter().isScheduled(command); }
        public void schedule(Lifecycle command) { adapter().schedule(command); }
        public void cancel(Lifecycle command) { adapter().cancel(command); }
        public Lifecycle requiring(Object requirement) { return adapter().requiring(requirement); }
        public Lifecycle defaultCommand(Object requirement) { return adapter().defaultCommand(requirement); }
        public Object identity() { return adapter().identity(); }
        public void onCommandEnd(Consumer<Lifecycle> action) { adapter().onCommandEnd(action); }
        public void onCommandInitialize(Consumer<Lifecycle> action) { adapter().onCommandInitialize(action); }
        public void onLoopStart(Runnable action) { adapter().onLoopStart(action); }
        @Override public boolean runsCaller(Lifecycle command) {
            return adapter().runsCaller(command);
        }
        @Override public boolean hasParent(Lifecycle command) {
            return adapter().hasParent(command);
        }
    };
}
