package com.tempo.internal;

import com.tempo.internal.commands.Lifecycle;
import java.util.List;
import java.util.Objects;

/**
 * the {@code runOnFailure} recoveries of one leg of one run when both the path and the run
 * name one: the leg's single fail-case slot holds this, and the route adopts each member when
 * the leg fails. It never runs itself.
 */
public final class Recoveries extends Lifecycle {
    private final List<Lifecycle> members;

    public Recoveries(Lifecycle path, Lifecycle run) {
        members = List.of(Objects.requireNonNull(path, "path"), Objects.requireNonNull(run, "run"));
        setName(path.getName() + " + " + run.getName());
    }

    /** the path's recovery, then the run's. */
    public List<Lifecycle> members() {
        return members;
    }

    @Override
    public boolean isFinished() {
        return true;
    }
}
