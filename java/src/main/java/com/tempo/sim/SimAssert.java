package com.tempo.sim;

import com.tempo.Composer;
import com.tempo.internal.Point2d;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Time;
import java.util.Objects;

/**
 * fluent headless regression checks over a whole authored route.
 *
 * <pre>{@code
 * SimAssert.that(route)
 *     .finishesWithin(Seconds.of(5))
 *     .staysWithin(Inches.of(6))
 *     .endsWithin(Inches.of(2))
 *     .check();
 * }</pre>
 *
 * <p>{@code check()} runs one {@link SimRun} and throws {@link AssertionError} naming the first
 * violated bound. Unstated bounds are not checked.
 */
public final class SimAssert {

    private final Composer route;
    private Realism realism = Realism.none();
    private Double finishesWithinS;
    private Double staysWithinM;
    private Double endsWithinM;
    private final java.util.List<String> firesNames = new java.util.ArrayList<>();
    private final java.util.List<String> neverFiresNames = new java.util.ArrayList<>();
    private java.util.List<String> firesInOrderNames;

    private SimAssert(Composer route) {
        this.route = Objects.requireNonNull(route, "route");
    }

    public static SimAssert that(Composer route) {
        return new SimAssert(route);
    }

    /** Simulate with realism effects instead of a perfect robot. */
    public SimAssert withRealism(Realism realism) {
        this.realism = Objects.requireNonNull(realism, "realism");
        return this;
    }

    /** the whole route must complete within this long. */
    public SimAssert finishesWithin(Time bound) {
        this.finishesWithinS = bound.in(Units.Seconds);
        return this;
    }

    /** tracking error must never exceed this distance. */
    public SimAssert staysWithin(Distance bound) {
        this.staysWithinM = bound.in(Units.Meters);
        return this;
    }

    /**
     * the final pose must end this close to the last target the run drove toward: the route's
     * last target for a run that reached its last leg, an earlier one for a run that ended on
     * the way.
     */
    public SimAssert endsWithin(Distance bound) {
        this.endsWithinM = bound.in(Units.Meters);
        return this;
    }

    /**
     * a hook with this name must fire at some point in the run.
     *
     * <p>Name-based, so a command asserted on needs a name ({@code cmd.withName("shoot")}
     * or a {@code Command} subclass). {@link SimRun#fired()} also carries the
     * {@code Command} itself, for assertions on identity.
     */
    public SimAssert fires(String commandName) {
        firesNames.add(Objects.requireNonNull(commandName, "commandName"));
        return this;
    }

    /** a hook with this name must not fire at any point in the run. */
    public SimAssert neverFires(String commandName) {
        neverFiresNames.add(Objects.requireNonNull(commandName, "commandName"));
        return this;
    }

    /**
     * these hooks must fire, and in this relative order. Other hooks may fire between them;
     * this pins ordering, not exclusivity.
     */
    public SimAssert firesInOrder(String... commandNames) {
        firesInOrderNames = java.util.List.of(commandNames);
        return this;
    }

    /** run the simulation and throw {@link AssertionError} on the first violated bound. */
    public SimRun check() {
        SimRun run = SimRun.of(route).withRealism(realism).go();
        Point2d lastTarget = run.lastTarget();
        if (finishesWithinS != null && run.duration() > finishesWithinS) {
            throw new AssertionError(String.format(
                "route took %.2f s, bound was %.2f s", run.duration(), finishesWithinS));
        }
        if (staysWithinM != null && run.maxError() > staysWithinM) {
            throw new AssertionError(String.format(
                "tracking error peaked at %.3f m, bound was %.3f m",
                run.maxError(), staysWithinM));
        }
        if (endsWithinM != null) {
            if (lastTarget == null) {
                throw new AssertionError("route never reached a driving phase");
            }
            double d = Math.hypot(
                run.finalPose().getX() - lastTarget.xM(), run.finalPose().getY() - lastTarget.yM());
            if (d > endsWithinM) {
                throw new AssertionError(String.format(
                    "ended %.3f m from the final target, bound was %.3f m", d, endsWithinM));
            }
        }
        for (String name : firesNames) {
            if (!run.firedAny(name)) {
                throw new AssertionError(
                    "hook \"" + name + "\" never fired; the run scheduled " + firedNames(run));
            }
        }
        for (String name : neverFiresNames) {
            if (run.firedAny(name)) {
                throw new AssertionError(String.format(
                    "hook \"%s\" fired at %.2f s and should not have", name,
                    run.firstFiredAt(name)));
            }
        }
        if (firesInOrderNames != null) {
            java.util.List<String> actual = firedNames(run);
            int at = 0;
            for (String name : firesInOrderNames) {
                int next = actual.subList(at, actual.size()).indexOf(name);
                if (next < 0) {
                    throw new AssertionError(
                        "hooks fired out of order or not at all: expected "
                            + firesInOrderNames + "; got " + actual);
                }
                at += next + 1;
            }
        }
        return run;
    }

    private static java.util.List<String> firedNames(SimRun run) {
        return run.fired().stream().map(SimRun.Fired::name).toList();
    }
}
