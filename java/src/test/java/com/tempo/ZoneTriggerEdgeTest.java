package com.tempo;

import com.tempo.config.TestConfigs;
import static com.tempo.testcommands.TestCommands.*;

import edu.wpi.first.math.geometry.Pose2d;

import com.tempo.internal.CorePose;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * {@code entered}/{@code exited} are boundary crossings; {@code inside} is the state test.
 *
 * <p>a route starting at (3.00, 7.40) is already inside {@code allianceZoneBlue} (rect
 * [0,0]..[4.0219, 8.069]) on tick 0. It crosses no boundary, so
 * {@code entered("allianceZoneBlue")} does not fire: a zone latch defaulting to "outside"
 * would read that first tick as a false-to-true transition. {@code exited} is a real edge,
 * and the pair is coherent only when {@code entered} is one too.
 *
 * <p>the edge detection lives in the core sequencer, which is the only thing that decides
 * when a hook runs.
 */
class ZoneTriggerEdgeTest {

    private static final double TICK_S = 0.02;
    private static final String ZONE = "allianceZoneBlue";
    // Inside the zone on tick 0, without having crossed into it.
    private static final CorePose INSIDE = new CorePose(3.00, 7.40, 0.0);
    private static final CorePose OUTSIDE = new CorePose(5.50, 7.40, 0.0);

    @BeforeEach
    void setUp() {
        Tempo.resetForTesting();
        Tempo.configureForTesting(TestConfigs.exact(
            ReplanSettings.defaults(),
            TrajectoryConstraints.defaults(),
            FollowerGains.defaults(),
            RobotFootprint.circle(0.46)),
            Path.of("../tests/fixtures/planning/fields/rebuilt2026Legacy.toml"));
    }

    @AfterEach
    void cleanup() {
        Tempo.resetForTesting();
    }

    /**
     * Drive the route along its own expected pose so the run is deterministic, and return
     * the tick index of every scheduled hook.
     */
    private static List<Integer> run(TempoAuto auto, CorePose start) {
        List<Integer> firedAtTick = new ArrayList<>();
        CorePose pose = start;
        double t = 0.0;
        for (int i = 0; i < 400 && !auto.isComplete(t); i++) {
            auto.tick(pose, t);
            for (Command ignored : commands(auto.drainPendingScheduleCommands())) {
                firedAtTick.add(i);
            }
            TempoAuto.Phase phase = auto.phase();
            if (phase == TempoAuto.Phase.PRE_BLOCKING || phase == TempoAuto.Phase.POST_BLOCKING) {
                commands(auto.drainPendingBlockingCommands());
                auto.notifyBlockingDone(t);
            }
            CorePose expected = auto.coreExpectedPose(t);
            if (expected != null) {
                pose = expected;
            }
            t += TICK_S;
        }
        auto.close();
        return firedAtTick;
    }

    private static TempoAuto route(CorePose start, double targetX, Condition when) {
        return Composer.startAt(start)
            .originAlliance(Alliance.BLUE)
            .to(targetX, 7.40)
                .run(when, Commands.none())
            .build();
    }

    /** a leg that begins inside the zone crossed nothing, so nothing fires. */
    @Test
    void aLegThatStartsInsideTheZoneDoesNotFireEntered() {
        // stays inside the zone for the whole leg.
        List<Integer> fired = run(route(INSIDE, 2.00, Condition.entered(ZONE)), INSIDE);
        assertEquals(List.of(), fired,
            "entered() is a crossing; a leg that begins inside the zone entered nothing");
    }

    /** inside() is the state test, and it answers on the first tick. */
    @Test
    void aLegThatStartsInsideTheZoneFiresInsideOnTickZero() {
        List<Integer> fired = run(route(INSIDE, 2.00, Condition.inside(ZONE)), INSIDE);
        assertEquals(List.of(0), fired,
            "inside() is a state test: it is true on the first tick and fires once");
    }

    /** a real crossing fires entered() once, mid-leg. */
    @Test
    void crossingIntoTheZoneStillFiresEnteredExactlyOnce() {
        List<Integer> fired = run(route(OUTSIDE, 3.00, Condition.entered(ZONE)), OUTSIDE);
        assertEquals(1, fired.size(), "entered() must fire on the crossing, got " + fired);
        assertTrue(fired.get(0) > 0, "the crossing is mid-leg, not tick 0: " + fired);
    }

    /** exited() is an edge too, including from a leg that starts inside the zone. */
    @Test
    void leavingTheZoneStillFiresExited() {
        List<Integer> fired = run(route(INSIDE, 5.50, Condition.exited(ZONE)), INSIDE);
        assertEquals(1, fired.size(), "exited() must fire on the crossing, got " + fired);
        assertTrue(fired.get(0) > 0, "the crossing is mid-leg, not tick 0: " + fired);
    }
}
