package com.tempo;

import com.tempo.internal.PlanningSettings;
import java.util.concurrent.atomic.AtomicBoolean;

/**
 * where the core's planning mode comes from on this side of the boundary
 * ({@link PlanningSettings#decide}): a stated {@code PlanningConfigs.inBackground(...)},
 * else robot mode on a real robot, which never reads {@code TEMPO_PLANNING_MODE}, else that
 * variable. Each line it prints is said once: a replay runtime's only outside a test, since
 * its tick waits for every plan it needs.
 */
final class PlanningModes {
    private static final AtomicBoolean REPLAY_SAID = new AtomicBoolean();
    private static final AtomicBoolean IGNORED_SAID = new AtomicBoolean();
    private static final AtomicBoolean BACKGROUND_OFF_SAID = new AtomicBoolean();
    private static volatile Boolean real;

    private PlanningModes() {}

    /** whether this process runs on robot hardware; false where the HAL is not loaded. */
    static boolean onRealRobot() {
        Boolean known = real;
        if (known == null) {
            boolean answer;
            try {
                answer = edu.wpi.first.wpilibj.RobotBase.isReal();
            } catch (Throwable halNotLoaded) {
                answer = false;
            }
            real = known = answer;
        }
        return known;
    }

    // read once: the environment of a running JVM never changes.
    private static final boolean ENVIRONMENT_REPLAYS =
        "replay".equals(System.getenv("TEMPO_PLANNING_MODE"));

    /** whether {@code TEMPO_PLANNING_MODE} asks for the replay mode. */
    static boolean environmentReplays() {
        return ENVIRONMENT_REPLAYS;
    }

    /** the decision for a route built under {@code config}, which may be null. */
    static PlanningSettings.Decision decide(com.tempo.config.TempoConfig config) {
        return PlanningSettings.decide(PlanningSettings.stated(config), environmentReplays(),
            onRealRobot());
    }

    /** print {@code decision}'s line, once for each line. */
    static void say(PlanningSettings.Decision decision) {
        String line = decision.message();
        if (line == null) {
            return;
        }
        if (line.equals(PlanningSettings.BACKGROUND_OFF)) {
            if (BACKGROUND_OFF_SAID.compareAndSet(false, true)) {
                if (!com.tempo.internal.TempoConsole.quiet()) System.err.println(line);
            }
        } else if (line.equals(PlanningSettings.ENVIRONMENT_IGNORED)) {
            if (IGNORED_SAID.compareAndSet(false, true)) {
                if (!com.tempo.internal.TempoConsole.quiet()) System.err.println(line);
            }
        } else {
            replayActive();
        }
    }

    /** say, once and outside a test, that a runtime plans in replay mode. */
    static void replayActive() {
        if (!underTest() && REPLAY_SAID.compareAndSet(false, true)) {
            if (!com.tempo.internal.TempoConsole.quiet()) System.err.println(PlanningSettings.REPLAY_ACTIVE);
        }
    }

    /** whether JUnit is on the class path, which a robot program's never is. */
    private static boolean underTest() {
        try {
            Class.forName("org.junit.jupiter.api.Test", false,
                PlanningModes.class.getClassLoader());
            return true;
        } catch (ClassNotFoundException notTesting) {
            return false;
        }
    }
}
