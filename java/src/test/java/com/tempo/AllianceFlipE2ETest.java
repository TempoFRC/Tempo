package com.tempo;

import com.tempo.config.TestConfigs;
import static com.tempo.testcommands.TestCommands.*;

import static com.tempo.TestPoses.wpiPose;

import com.tempo.internal.CoreSpeeds;

import com.tempo.internal.CorePose;

import com.tempo.internal.Point2d;

import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import com.tempo.internal.sim.TempoSimulator;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import java.nio.file.Path;

import static org.junit.jupiter.api.Assertions.*;

/**
 * End-to-end tests for automatic alliance flipping. Runs the same authored
 * auto under two alliance suppliers (BLUE and RED) and verifies:
 *
 * <ol>
 *   <li>BLUE auto with BLUE DS fallback is not flipped.</li>
 *   <li>NEUTRAL origin is never flipped.</li>
 *   <li>the field-geometry mirror math is verified via Mirroring.</li>
 * </ol>
 */
class AllianceFlipE2ETest {

    private static final Path PACK_PATH = Path.of("../tests/fixtures/planning/fields/rebuilt2026Legacy.toml");

    private static TempoConfig makeTestConfig() {
        return TestConfigs.exact(
            ReplanSettings.defaults(),
            TrajectoryConstraints.defaults(),
            FollowerGains.defaults(),
            RobotFootprint.circle(0.46));
    }

    @BeforeEach
    void setup() {
        Tempo.configureForTesting(makeTestConfig(), PACK_PATH);
    }

    @AfterEach
    void cleanup() {
        Tempo.resetForTesting();
    }

    // RED-alliance flip coverage needs DriverStationSim (WPILib HAL initialization) and
    // lives in the example robot's simulation suite. The paths covered here (the default
    // blue fallback and the NEUTRAL-origin no-flip) resolve without the HAL.

    @Test
    void blueAutoOnBlueIsNotFlipped() {
        // DS returns BLUE (default when no DS connected), origin is BLUE -> no flip.
        TempoAuto auto = Composer.startAt(wpiPose(1.5, 4.03, 0.0))
            .originAlliance(Alliance.BLUE)
            .to(new Point2d(5.0, 4.03))
            .build();

        auto.tick(new CorePose(1.5, 4.03, 0.0), 0.0);
        assertFalse(auto.isFlipped(), "BLUE auto with BLUE DS fallback should not flip");
        assertEquals(Alliance.BLUE, auto.runtimeAlliance());
    }

    @Test
    void neutralOriginNeverFlips() {
        // NEUTRAL origin means "coordinates are symmetric; never mirror."
        TempoAuto auto = Composer.startAt(wpiPose(1.5, 4.03, 0.0))
            .originAlliance(Alliance.NEUTRAL)
            .to(new Point2d(5.0, 4.03))
            .build();

        auto.tick(new CorePose(1.5, 4.03, 0.0), 0.0);
        assertFalse(auto.isFlipped(), "NEUTRAL origin should never flip");
    }

    @Test
    void defaultOriginIsBlue() {
        // Composer.originAlliance defaults to BLUE: omitting the call is safe.
        TempoAuto auto = Composer.startAt(wpiPose(1.5, 4.03, 0.0))
            .to(new Point2d(5.0, 4.03))
            .build();
        assertEquals(Alliance.BLUE, auto.alliance());
    }

    // Simulator-level geometry check

    @Test
    void blueRunArrivesNearTarget() {
        // a short, open-field drive on blue: blue start -> hubBlueApproachNear.
        // endpoint is at x=3.3 (left of the hub which starts at x≈4.02), so
        // the straight-line path is unobstructed.
        CorePose start = new CorePose(1.5, 4.03, 0.0);
        Point2d end = new Point2d(3.3, 4.03);

        TempoSimulator sim = new TempoSimulator(start, end, Alliance.BLUE);
        sim.run();

        double dist = Math.hypot(
            sim.finalPose().xM() - end.xM(),
            sim.finalPose().yM() - end.yM());
        assertTrue(dist < 0.15, "should arrive within 15cm, got " + dist + "m");
    }

    @Test
    void mirroredEndPointIsSymmetricAboutFieldCenter() {
        // authored: start=(1.5, 4.03), end=(3.3, 4.03) on BLUE.
        // (3.3 is hubBlueApproachNear; to the left of the hub which starts at
        //  x≈4.02, so the path is unobstructed on both alliances.)
        // Mirrored: start=(2*8.2705-1.5, 2*4.0345-4.03) ≈ (15.04, 4.04)
        //           end  = (2*8.2705-3.3, 2*4.0345-4.03) ≈ (13.24, 4.04)
        Point2d center = Tempo.pack().fieldCenter();
        Point2d blueEnd = new Point2d(3.3, 4.03);
        Point2d expectedRedEnd = Mirroring.flip(blueEnd, center);

        // the mirrored red end lands near (13.24, 4.04).
        assertEquals(2 * center.xM() - 3.3, expectedRedEnd.xM(), 0.001);
        assertEquals(2 * center.yM() - 4.03, expectedRedEnd.yM(), 0.001);

        // Drive the RED path through TempoSimulator (direct, no TempoAuto) from the
        // mirrored start to the mirrored end, so the planner is exercised on it.
        CorePose redStart = Mirroring.flip(new CorePose(1.5, 4.03, 0.0), center);
        TempoSimulator redSim = new TempoSimulator(redStart, expectedRedEnd, Alliance.RED);
        redSim.run();

        double dist = Math.hypot(
            redSim.finalPose().xM() - expectedRedEnd.xM(),
            redSim.finalPose().yM() - expectedRedEnd.yM());
        assertTrue(dist < 0.15,
            "RED path should arrive near mirrored target, got " + dist + "m off");
    }

    @Test
    void fieldCenterIsExposedFromPack() {
        Point2d center = Tempo.pack().fieldCenter();
        // REBUILT 2026: field is 16.54m x 8.07m, center at (8.27, 4.035)
        assertEquals(8.27, center.xM(), 0.01);
        assertEquals(4.035, center.yM(), 0.01);
    }

    // Runtime-frame accessors used by the WPILib adapter (no HAL needed)
    // the adapter seeds odometry and checks arrival in the runtime frame, and a later
    // segment carries that frame forward instead of mirroring the pose a second time.

    @Test
    void runtimeStartAndTargetAreMirroredOnRed() {
        // no DriverStation in a unit test, so the runtime alliance is named through the
        // global source rather than read off the field.
        com.tempo.internal.LiveAlliance.sourceForTesting(() -> Alliance.RED);
        Point2d center = Tempo.pack().fieldCenter();
        CorePose authoredStart = new CorePose(1.5, 4.03, 0.0);
        Point2d authoredTarget = new Point2d(3.3, 4.03);

        TempoAuto auto = Composer.startAt(authoredStart)
            .originAlliance(Alliance.BLUE)
            .to(authoredTarget)
            .build();

        // first tick resolves the flip state and starts segment 0.
        auto.tick(Mirroring.flip(authoredStart, center), 0.0);
        assertTrue(auto.isFlipped(), "BLUE auto on RED should flip");

        // Adapter seeds odometry to the runtime-frame (mirrored) start, not the authored one.
        CorePose expectedStart = Mirroring.flip(authoredStart, center);
        assertEquals(expectedStart.xM(), auto.runtimeStartPose().xM(), 1e-9);
        assertEquals(expectedStart.yM(), auto.runtimeStartPose().yM(), 1e-9);

        // Adapter checks arrival against the runtime-frame (mirrored) target.
        Point2d expectedTarget = Mirroring.flip(authoredTarget, center);
        assertEquals(expectedTarget.xM(), auto.currentSegmentTarget().xM(), 1e-9);
        assertEquals(expectedTarget.yM(), auto.currentSegmentTarget().yM(), 1e-9);
    }

    @Test
    void laterSegmentStartIsNotDoubleFlipped() {
        com.tempo.internal.LiveAlliance.sourceForTesting(() -> Alliance.RED);
        // a two-segment auto on RED. Once segment 0 completes, segment 1 plans from the
        // robot's live (runtime-frame) pose verbatim; re-mirroring it would warp the path
        // back across the field. The loop integrates the commanded velocity so the pose
        // advances, then captures segment 1's planned start, which stays in the RED half.
        Point2d center = Tempo.pack().fieldCenter();
        CorePose authoredStart = new CorePose(1.5, 4.03, 0.0);

        TempoAuto auto = Composer.startAt(authoredStart)
            .originAlliance(Alliance.BLUE)
            .to(new Point2d(3.0, 4.03))
            .to(new Point2d(5.0, 4.03))
            .build();

        CorePose pose = Mirroring.flip(authoredStart, center); // robot starts where it physically is
        CorePose secondSegStart = null;
        double tickS = 0.02;
        for (double t = 0.0; t < 30.0 && !auto.isComplete(t); t += tickS) {
            CoreSpeeds cmd = auto.tick(pose, t);
            commands(auto.drainPendingScheduleCommands());

            TempoAuto.Phase phase = auto.phase();
            if (phase == TempoAuto.Phase.PRE_BLOCKING || phase == TempoAuto.Phase.POST_BLOCKING) {
                commands(auto.drainPendingBlockingCommands());
                auto.notifyBlockingDone(t);
            }
            if (auto.currentSegment() == 1 && secondSegStart == null) {
                CorePose[] path = auto.plannedPoses(2);
                if (path.length > 0) {
                    secondSegStart = path[0];
                }
            }

            double cos = Math.cos(pose.headingRad());
            double sin = Math.sin(pose.headingRad());
            double fvx = cmd.vxMps() * cos - cmd.vyMps() * sin;
            double fvy = cmd.vxMps() * sin + cmd.vyMps() * cos;
            pose = new CorePose(
                pose.xM() + fvx * tickS,
                pose.yM() + fvy * tickS,
                pose.headingRad() + cmd.omegaRadPs() * tickS);
        }

        assertNotNull(secondSegStart, "should have reached the second segment");
        // the second segment's plan must begin in the red half of the field (x > center),
        // near the robot's live pose, not flipped back to the blue half.
        assertTrue(secondSegStart.xM() > center.xM(),
            "second segment must plan in the runtime (RED) frame, got x=" + secondSegStart.xM());
    }
}
