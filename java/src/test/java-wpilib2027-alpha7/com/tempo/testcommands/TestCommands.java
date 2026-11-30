package com.tempo.testcommands;

import com.tempo.internal.commands.Lifecycle;
import java.util.Collection;
import java.util.List;

/** The alpha-7 shared-runtime suite passes neutral command leaves through unchanged. */
public final class TestCommands {
    private TestCommands() {}
    public static Lifecycle exported(Object body) { return com.tempo.internal.commands.Lifecycle.from(body); }
    public static List<Lifecycle> commands(Collection<?> bodies) { return bodies.stream().map(TestCommands::exported).toList(); }
    public static Lifecycle lifecycle(Object command) { return com.tempo.internal.commands.Lifecycle.from(command); }
    public static List<Lifecycle> lifecycles(Collection<?> commands) { return commands.stream().map(TestCommands::lifecycle).toList(); }
}
