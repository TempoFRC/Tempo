package com.tempo;

import com.tempo.config.TestConfigs;
import static com.tempo.testcommands.TestCommands.*;

import com.tempo.internal.CorePose;

import static edu.wpi.first.units.Units.Seconds;
import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;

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
 * a leg with no plannable route is dropped so the auto cannot hang, and the drop is
 * reported: {@code skippedSegments()} counts it, {@code skippedSegmentIndices()} names
 * it, and the leg's {@code runOnFailure} command is scheduled even though a dropped leg
 * never enters DRIVING.
 *
 * <p>the route below authors an unreachable target with {@code giveUpAfter(3 s)} and
 * {@code runOnFailure}, then a reachable one. It completes in about a second having
 * driven only the second leg, so the counter is the only signal that the first leg was
 * dropped.
 */
class SkippedLegTest {

    private static final double TICK_S = 0.02;
    // the target sits 2 m outside a keep-in box the robot cannot leave, so no
    // route to it exists.
    private static final CorePose START = new CorePose(6.00, 4.03, 0.0);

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

    /** the wrapper's drain loop, headless: tick, collect, advance blocking phases. */
    private List<Command> pump(TempoAuto auto, int ticks) {
        List<Command> scheduled = new ArrayList<>();
        double t = 0.0;
        for (int i = 0; i < ticks && !auto.isComplete(t); i++) {
            auto.tick(START, t);
            scheduled.addAll(commands(auto.drainPendingScheduleCommands()));
            TempoAuto.Phase phase = auto.phase();
            if (phase == TempoAuto.Phase.PRE_BLOCKING
                    || phase == TempoAuto.Phase.POST_BLOCKING) {
                commands(auto.drainPendingBlockingCommands());
                auto.notifyBlockingDone(t);
            }
            t += TICK_S;
        }
        return scheduled;
    }

    @Test
    void anUnplannableLegIsReportedAndFiresItsRunOnFailure() {
        Command recover = Commands.none();

        TempoAuto auto = Composer.startAt(START)
            .originAlliance(Alliance.BLUE)
            .to(10.00, 4.03)
                .stayWithin(Region.rectangle(5.50, 3.00, 8.00, 5.00))
                .giveUpAfter(Seconds.of(3.0))
                .runOnFailure(recover)
            .to(7.00, 4.03)
            .build();

        List<Command> scheduled = pump(auto, 25);

        assertEquals(1, auto.skippedSegments(), "the doomed leg must be reported as skipped");
        assertArrayEquals(new int[] {0}, auto.skippedSegmentIndices(),
            "leg 0 is the one with no route");
        assertEquals(1, scheduled.stream().filter(c -> c == recover).count(),
            "runOnFailure must fire once for a leg that never got to drive");
        // the skip stays a skip: the route moves on to the reachable leg instead of
        // waiting out the 3 s deadline or hanging.
        assertEquals(1, auto.coordination().currentSegment(),
            "the following plannable leg must still run");
        auto.close();
    }

    /**
     * waypoints the robot drives through share one plan. One of them inside an avoid region
     * leaves that plan with no route, and the legs then plan one by one: the legs before and
     * after it drive, and it alone is skipped.
     */
    @Test
    void anUnplannableLegAmongLegsDrivenThroughIsTheOnlyOneSkipped() {
        TempoAuto auto = Composer.startAt(START)
            .originAlliance(Alliance.BLUE)
            .avoid(Region.rectangle(9.80, 3.80, 10.20, 4.30))
            .to(7.00, 4.03).arrival(Arrival.THROUGH)
            .to(10.00, 4.03).arrival(Arrival.THROUGH)
            .to(6.50, 4.03)
            .build();

        List<Integer> drove = new ArrayList<>();
        CorePose pose = START;
        double t = 0.0;
        for (int i = 0; i < 1000 && !auto.isComplete(t); i++) {
            auto.tick(pose, t);
            commands(auto.drainPendingScheduleCommands());
            TempoAuto.Phase phase = auto.phase();
            if (phase == TempoAuto.Phase.PRE_BLOCKING
                    || phase == TempoAuto.Phase.POST_BLOCKING) {
                commands(auto.drainPendingBlockingCommands());
                auto.notifyBlockingDone(t);
            }
            int leg = auto.coordination().currentSegment();
            if (phase == TempoAuto.Phase.DRIVING
                    && (drove.isEmpty() || drove.get(drove.size() - 1) != leg)) {
                drove.add(leg);
            }
            CorePose expected = auto.coreExpectedPose(t);
            if (expected != null) {
                pose = expected;
            }
            t += TICK_S;
        }

        assertEquals(List.of(0, 2), drove, "the legs with a route drive");
        assertArrayEquals(new int[] {1}, auto.skippedSegmentIndices(),
            "the leg into the avoid region is the one with no route");
        assertEquals(6.50, pose.xM(), 0.05, "the robot ends at the last waypoint");
        auto.close();
    }

    @Test
    void aHealthyRouteReportsNoSkips() {
        TempoAuto auto = Composer.startAt(START)
            .originAlliance(Alliance.BLUE)
            .to(7.00, 4.03)
            .build();

        pump(auto, 25);

        assertEquals(0, auto.skippedSegments());
        assertEquals(0, auto.skippedSegmentIndices().length);
        auto.close();
    }
}
