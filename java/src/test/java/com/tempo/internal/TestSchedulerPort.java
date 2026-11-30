package com.tempo.internal;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Subsystem;
import java.util.function.Consumer;
import static com.tempo.testcommands.TestCommands.*;

/** Adapts a test's v2 scheduler to the neutral runtime port. */
public interface TestSchedulerPort {
    boolean isScheduled(Command command);
    void schedule(Command command);
    void cancel(Command command);
    Command requiring(Subsystem subsystem);
    Command defaultCommand(Subsystem subsystem);
    Object identity();
    void onCommandEnd(Consumer<Command> action);
    void onCommandInitialize(Consumer<Command> action);
    void onLoopStart(Runnable action);

    default SchedulerPort neutral() {
        TestSchedulerPort scheduler = this;
        return new SchedulerPort() {
            public boolean isScheduled(com.tempo.internal.commands.Lifecycle body) { return scheduler.isScheduled(exported(body)); }
            public void schedule(com.tempo.internal.commands.Lifecycle body) { scheduler.schedule(exported(body)); }
            public void cancel(com.tempo.internal.commands.Lifecycle body) { scheduler.cancel(exported(body)); }
            public com.tempo.internal.commands.Lifecycle requiring(Object subsystem) { return lifecycle(scheduler.requiring((Subsystem) subsystem)); }
            public com.tempo.internal.commands.Lifecycle defaultCommand(Object subsystem) { return lifecycle(scheduler.defaultCommand((Subsystem) subsystem)); }
            public Object identity() { return scheduler.identity(); }
            public void onCommandEnd(Consumer<com.tempo.internal.commands.Lifecycle> action) { scheduler.onCommandEnd(value -> action.accept(lifecycle(value))); }
            public void onCommandInitialize(Consumer<com.tempo.internal.commands.Lifecycle> action) { scheduler.onCommandInitialize(value -> action.accept(lifecycle(value))); }
            public void onLoopStart(Runnable action) { scheduler.onLoopStart(action); }
        };
    }
}
