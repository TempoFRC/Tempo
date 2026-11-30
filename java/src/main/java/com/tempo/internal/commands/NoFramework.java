package com.tempo.internal.commands;

import java.util.function.Consumer;

/** Scheduler-free operation has no external commands or scheduler callbacks. */
final class NoFramework implements Framework {
    public boolean available() { return false; }
    public boolean accepts(Object command) { return false; }
    public boolean acceptsRequirement(Object requirement) { return requirement instanceof LocalRequirement; }
    public Lifecycle wrap(Object command) { throw Frameworks.wrongCommand(command); }
    public Object export(Lifecycle command) { return command; }
    public void schedule(Lifecycle command) {
        throw new IllegalStateException("[Tempo] no command framework is installed; use start() and Tempo.update()");
    }
    public void cancel(Lifecycle command) {}
    public boolean isScheduled(Lifecycle command) { return false; }
    public Lifecycle requiring(Object requirement) { return null; }
    public Lifecycle defaultCommand(Object requirement) { return null; }
    public String requirementName(Object requirement) {
        return requirement instanceof LocalRequirement local ? local.getName() : requirement.getClass().getSimpleName();
    }
    public Object identity() { return this; }
    public void onCommandEnd(Consumer<Lifecycle> action) {}
    public void onCommandInitialize(Consumer<Lifecycle> action) {}
    public void onLoopStart(Runnable action) {}
    public Lifecycle group(Lifecycles.Group kind, Lifecycle[] members) {
        throw new IllegalStateException("[Tempo] scheduler-free groups must use the auto clock");
    }
}
