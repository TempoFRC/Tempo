package com.tempo.testcommands;

import edu.wpi.first.wpilibj2.command.Command;
import java.util.Collection;
import java.util.List;

/** Converts only at the shared runtime boundary; robot command leaves use real Commands v2. */
public final class TestCommands {
    private TestCommands() {}
    public static Command exported(Object body) {
        return body == null ? null : body instanceof Command raw ? raw : ((com.tempo.internal.commands.Lifecycle) body).command();
    }
    public static List<Command> commands(Collection<?> bodies) {
        return bodies.stream().map(TestCommands::exported).toList();
    }
    public static com.tempo.internal.commands.Lifecycle lifecycle(Object command) {
        return com.tempo.internal.commands.Lifecycle.from(command);
    }
    public static List<com.tempo.internal.commands.Lifecycle> lifecycles(Collection<?> commands) {
        return commands.stream().map(TestCommands::lifecycle).toList();
    }
}
