package com.tempo.wpi;

/**
 * how a warmed auto's pre-planning stands while the robot is disabled.
 *
 * <p>A warm-up plans a route's first leg, where the route starts at its authored start, and
 * every later leg whose start the route fixes: a leg that starts where the leg before it ends,
 * with that end's authored heading and the speed the route carries through the junction. An
 * auto the robot then drives as authored plans none of those legs once it runs. Legs whose start
 * is known only as the auto runs, such as the first leg after a connecting drive or a leg after
 * one that turns with a live aim, still plan as they start.
 *
 * @param plansLanded the plans the warm-up asked for that have finished, including any that
 *     found no route
 * @param plansAsked the plans the warm-up asked for
 * @param ready whether pre-planning has finished: every runtime is built, every plan it asks
 *     for has been asked for, and each has landed
 */
public record WarmProgress(int plansLanded, int plansAsked, boolean ready) {

    /** a command whose warm-up has not run, or is still building its runtimes. */
    static final WarmProgress NOT_WARMED = new WarmProgress(0, 0, false);

    static WarmProgress reuse(WarmProgress previous, int landed, int asked, boolean ready) {
        return previous.plansLanded == landed && previous.plansAsked == asked && previous.ready == ready
            ? previous : new WarmProgress(landed, asked, ready);
    }

    /** this and {@code other} together, ready when both are. */
    WarmProgress plus(WarmProgress other) {
        return new WarmProgress(plansLanded + other.plansLanded, plansAsked + other.plansAsked,
            ready && other.ready);
    }
}
