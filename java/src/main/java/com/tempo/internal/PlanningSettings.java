package com.tempo.internal;

/**
 * the planning mode a route's runtime is built with, and whether a robot loop waits for the
 * work it needs, as {@code tests/fixtures/api/planningSettings.json} decides them for every
 * binding: a stated {@code PlanningConfigs.inBackground(...)} wins, on a real robot too;
 * unstated, a real robot plans in robot mode and ignores {@code TEMPO_PLANNING_MODE}, and
 * elsewhere {@code TEMPO_PLANNING_MODE=replay} replays. A test or simulation seam on one route
 * precedes this.
 */
public final class PlanningSettings {

    /** the line a config that turns background planning off prints once. */
    public static final String BACKGROUND_OFF = "[Tempo] background planning is off: each plan"
        + " and route build runs in the robot loop that needs it, and stalls that loop for as"
        + " long as it takes";
    /** the line a replay runtime outside a test prints once. */
    public static final String REPLAY_ACTIVE = "[Tempo] planning in replay mode: each plan is"
        + " made in the tick that needs it, which stalls a robot loop for as long as the plan"
        + " takes; for simulation only";
    /** the line a real robot prints once where the environment asks for replay. */
    public static final String ENVIRONMENT_IGNORED = "[Tempo] TEMPO_PLANNING_MODE=replay is"
        + " ignored on a real robot, which plans in robot mode";

    private PlanningSettings() {}

    /**
     * a route's planning mode: {@code stamp} is the {@code config.planningMode} it is built
     * with, or null to leave the core to read {@code TEMPO_PLANNING_MODE}; {@code loopWaits}
     * whether a robot loop waits for each plan and build it needs; {@code message} the
     * one-time console line, or null.
     */
    public record Decision(String stamp, boolean loopWaits, String message) {}

    /**
     * the decision for a config that states {@code inBackground} (null where it leaves it
     * unstated), in a process whose environment does or does not ask for replay, on robot
     * hardware or off it.
     */
    public static Decision decide(Boolean inBackground, boolean environmentReplays,
                                  boolean realRobot) {
        if (inBackground != null) {
            return inBackground ? STATED_BACKGROUND : STATED_ON_LOOP;
        }
        if (realRobot) {
            return environmentReplays ? ROBOT_IGNORING_ENVIRONMENT : ROBOT;
        }
        return environmentReplays ? ENVIRONMENT_REPLAY : UNNAMED;
    }

    // every decision there is, made once, so a loop that asks allocates nothing.
    private static final Decision STATED_BACKGROUND = new Decision("robot", false, null);
    private static final Decision STATED_ON_LOOP = new Decision("replay", true, BACKGROUND_OFF);
    private static final Decision ROBOT = new Decision("robot", false, null);
    private static final Decision ROBOT_IGNORING_ENVIRONMENT =
        new Decision("robot", false, ENVIRONMENT_IGNORED);
    private static final Decision ENVIRONMENT_REPLAY = new Decision(null, true, REPLAY_ACTIVE);
    private static final Decision UNNAMED = new Decision(null, false, null);

    /**
     * whether a start under a config stating {@code now} adopts a runtime built ahead under one
     * stating {@code built} (null for unstated): only under the same stated value, whatever
     * planning mode either names, so every binding adopts alike.
     */
    public static boolean adopts(Boolean built, Boolean now) {
        return java.util.Objects.equals(built, now);
    }

    /** {@code config}'s stated {@code inBackground}, or null where it states none. */
    public static Boolean stated(com.tempo.config.TempoConfig config) {
        return config == null ? null : config.backgroundPlanning().orElse(null);
    }
}
