package com.tempo.testcommands;

import com.tempo.internal.commands.Lifecycle;

/** Runs one action when the test scheduler initializes its command. */
public final class InstantCommand extends Lifecycle {
    private final Runnable action;
    public InstantCommand() { this(() -> {}); }
    public InstantCommand(Runnable action, Object... requirements) {
        this.action = action;
        addRequirements(requirements);
    }
    @Override public void initialize() { action.run(); }
    @Override public boolean isFinished() { return true; }
}
