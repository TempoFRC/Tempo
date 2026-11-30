package com.tempo.testcommands;

import com.tempo.internal.commands.Lifecycle;

/** Neutral command leaves for tests whose scheduler invokes the lifecycle directly. */
public final class Commands {
    private Commands() {}
    public static Lifecycle none() { return new InstantCommand(); }
    public static Lifecycle runOnce(Runnable action, Object... requirements) {
        return new InstantCommand(action, requirements);
    }
    public static Lifecycle idle(Object... requirements) {
        return new Lifecycle() {{ addRequirements(requirements); }};
    }
    public static Lifecycle waitUntil(java.util.function.BooleanSupplier condition) {
        return new Lifecycle() {
            @Override public boolean isFinished() { return condition.getAsBoolean(); }
        };
    }
}
