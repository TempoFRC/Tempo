package com.tempo.config;

/**
 * where and when Tempo plans. Robot-wide only.
 *
 * <pre>{@code
 * new PlanningConfigs()
 *     .inBackground(true)        // default
 *     .warmWhileDisabled(true)   // default
 *     .preplanAhead(2);          // default
 * }</pre>
 *
 * <p>{@code Auto.warmup()}, {@code Tempo.warmup()} and {@code TempoAutos.prePlan(...)} still run
 * when robot code calls them, whatever this config says. A route's own
 * {@code Composer.preplanAhead(n)} overrides {@link #preplanAhead(int)} for that route.
 */
public final class PlanningConfigs {

    // the refusal of a negative preplanAhead, as tests/fixtures/api/planningSettings.json words
    // it for every binding; {units} is the value given.
    static final String NEGATIVE_PREPLAN_AHEAD =
        "[Tempo] the planning units kept ahead must be 0 or more; got {units}";

    // null: not stated, so a process with TEMPO_PLANNING_MODE=replay off a robot still replays.
    Boolean background;
    boolean warm = true;
    int preplanAhead = 2;

    /**
     * plans and route builds on Tempo's helper threads, registered autos built and the chosen
     * auto planned while disabled, and 2 planning units kept ready ahead while driving.
     */
    public PlanningConfigs() {}

    PlanningConfigs copy() {
        PlanningConfigs out = new PlanningConfigs();
        out.background = background;
        out.warm = warm;
        out.preplanAhead = preplanAhead;
        return out;
    }

    /**
     * whether plans and route builds run on Tempo's helper threads ({@code true}, the default)
     * or in the robot loop that needs them ({@code false}). With {@code false} a run repeats
     * tick for tick and its plans are the same, but each plan and build stalls the loop that
     * waits for it for as long as it takes, tens of milliseconds on a roboRIO at a leg start or
     * replan. A warm-up while disabled then builds and plans on the loop that asks for it.
     * Stated either way, it applies on a real robot too; {@code false} prints one line on the
     * console when the first route is built.
     *
     * @param enabled true to plan on helper threads, false to plan in the robot loop
     * @return this {@code PlanningConfigs}, for chaining
     */
    public PlanningConfigs inBackground(boolean enabled) {
        background = enabled;
        return this;
    }

    /**
     * whether Tempo builds every registered auto as it is configured, as the auto is frozen and
     * after each run, and plans the auto picked on a {@code TempoAutos} chooser on each disabled
     * loop. Default {@code true}. With {@code false} Tempo does none of that on its own, and
     * each auto's first start builds its route and plans its first leg as it starts, which
     * holds the robot at rest until that plan is ready (29 to 164 ms a plan, measured on a
     * roboRIO). A warm-up robot code asks for still runs: {@code Auto.warmup()}, and the pick of
     * a {@code TempoAutos.prePlan(...)} supplier.
     *
     * @param enabled true to build and plan autos while disabled
     * @return this {@code PlanningConfigs}, for chaining
     */
    public PlanningConfigs warmWhileDisabled(boolean enabled) {
        warm = enabled;
        return this;
    }

    /**
     * how many later planning units a route keeps planned ahead while driving and while it
     * warms up. Default 2; 0 plans each unit as it starts, which holds the robot at each one
     * until its plan lands. Larger values cost background CPU and memory, not loop time.
     *
     * @param units planning units kept ready ahead; 0 or more
     * @return this {@code PlanningConfigs}, for chaining
     * @throws IllegalArgumentException if {@code units} is negative
     */
    public PlanningConfigs preplanAhead(int units) {
        if (units < 0) {
            throw new IllegalArgumentException(NEGATIVE_PREPLAN_AHEAD.replace("{units}",
                Integer.toString(units)));
        }
        preplanAhead = units;
        return this;
    }
}
