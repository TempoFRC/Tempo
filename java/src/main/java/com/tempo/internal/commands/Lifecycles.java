package com.tempo.internal.commands;

import com.tempo.internal.NativeHooks;

/** Framework-owned compositions of neutral command lifecycles. */
public final class Lifecycles {
    public enum Group { SEQUENCE, PARALLEL, RACE, DEADLINE }
    private Lifecycles() {}
    public static Lifecycle sequence(Lifecycle... members) { return Frameworks.get().group(Group.SEQUENCE, members); }
    public static Lifecycle parallel(Lifecycle... members) { return Frameworks.get().group(Group.PARALLEL, members); }
    public static Lifecycle race(Lifecycle... members) { return Frameworks.get().group(Group.RACE, members); }
    public static Lifecycle deadline(Lifecycle leader, Lifecycle... others) {
        Lifecycle[] members = new Lifecycle[others.length + 1];
        members[0] = leader;
        System.arraycopy(others, 0, members, 1, others.length);
        return Frameworks.get().group(Group.DEADLINE, members);
    }
    public static Lifecycle runOnce(Runnable action) { return NativeHooks.once(action); }
    public static Lifecycle waitSeconds(double seconds) {
        return new Lifecycle() {
            private double start;
            @Override public void initialize() { start = com.tempo.internal.SetlistAccess.clock(); }
            @Override public boolean isFinished() {
                return com.tempo.internal.SetlistAccess.clock() - start >= seconds;
            }
            @Override public boolean runsWhenDisabled() { return true; }
        };
    }
}
