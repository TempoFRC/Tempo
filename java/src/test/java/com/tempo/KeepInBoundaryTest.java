package com.tempo;

import com.tempo.config.TestConfigs;
import static com.tempo.testcommands.TestCommands.*;

import com.tempo.internal.CorePose;

import static org.junit.jupiter.api.Assertions.assertEquals;

import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import java.nio.file.Path;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;

/**
 * {@code robot-code/stay-within.mdx} promises "The start and end of the segment are always
 * honored even if they sit on the boundary." The sweep below walks a goal in from the east
 * edge of a keep-in rectangle, (5.50, 2.00) to (9.00, 6.00), with a 0.90 x 0.86 m bumper
 * box: every inset plans, including 0.00 m on the line. An endpoint required
 * to clear the boundary by the robot's whole footprint is instead unplannable at every
 * inset below 0.45 m, the box's half-length, and a leg that cannot plan is skipped on tick
 * one, leaving its boundary goal unreached.
 *
 * <p>the negative case is the other half of the sentence: honored on the boundary, and no
 * further out.
 */
class KeepInBoundaryTest {

    private static final double TICK_S = 0.02;
    // inside the rectangle, level with the goals the sweep walks in from the east edge.
    private static final CorePose START = new CorePose(6.50, 4.03, 0.0);
    private static final double EAST_EDGE_X = 9.00;

    private static Region keepIn() {
        return Region.rectangle(5.50, 2.00, 9.00, 6.00);
    }

    @BeforeEach
    void setUp() {
        Tempo.resetForTesting();
        Tempo.configureForTesting(TestConfigs.exact(
            ReplanSettings.defaults(),
            TrajectoryConstraints.defaults(),
            FollowerGains.defaults(),
            // 0.90 m front-to-back, 0.86 m across, circumradius
            // 0.6224 m. A rectangle is what reaches the exact-footprint planner; a plain
            // circular footprint takes a different path through it.
            RobotFootprint.rectangle(0.86, 0.90)),
            Path.of("../tests/fixtures/planning/fields/rebuilt2026Legacy.toml"));
    }

    @AfterEach
    void cleanup() {
        Tempo.resetForTesting();
    }

    private static void pump(TempoAuto auto) {
        double t = 0.0;
        for (int i = 0; i < 25 && !auto.isComplete(t); i++) {
            auto.tick(START, t);
            commands(auto.drainPendingScheduleCommands());
            TempoAuto.Phase phase = auto.phase();
            if (phase == TempoAuto.Phase.PRE_BLOCKING || phase == TempoAuto.Phase.POST_BLOCKING) {
                commands(auto.drainPendingBlockingCommands());
                auto.notifyBlockingDone(t);
            }
            t += TICK_S;
        }
    }

    /** insets from the east edge, 0.00 m sitting on the line: every one must plan. */
    @ParameterizedTest(name = "inset={0}m")
    @ValueSource(doubles = {0.00, 0.20, 0.40, 0.45, 0.60})
    void aGoalOnOrInsideTheKeepInBoundaryPlans(double inset) {
        TempoAuto auto = Composer.startAt(START)
            .originAlliance(Alliance.BLUE)
            .to(EAST_EDGE_X - inset, 4.03)
                .stayWithin(keepIn())
            .build();

        pump(auto);

        assertEquals(0, auto.skippedSegments(),
            "a goal " + inset + " m inside the keep-in boundary must plan");
        auto.close();
    }

    /** Past the line is still past the line: no route, and the leg says so. */
    @Test
    void aGoalOutsideTheKeepInIsStillUnplannable() {
        TempoAuto auto = Composer.startAt(START)
            .originAlliance(Alliance.BLUE)
            .to(9.50, 4.03)
                .stayWithin(keepIn())
            .build();

        pump(auto);

        assertEquals(1, auto.skippedSegments(),
            "a goal outside the region must not quietly become plannable");
        auto.close();
    }
}
