package com.tempo.wpi;

import com.tempo.config.TestConfigs;
import com.tempo.internal.CoreSpeeds;

import static com.tempo.TestPoses.wpiPose;

import com.tempo.internal.CorePose;
import edu.wpi.first.math.geometry.Pose2d;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.tempo.Alliance;
import com.tempo.Arrival;
import com.tempo.Composer;
import com.tempo.FollowerGains;
import com.tempo.ReplanSettings;
import com.tempo.Tempo;
import com.tempo.TempoAuto;
import com.tempo.TrajectoryConstraints;
import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import com.tempo.internal.ComposerAccess;
import com.tempo.internal.TestPlanGate;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Subsystem;
import java.nio.file.Files;
import java.nio.file.Path;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/**
 * a route command whose runtime plans in the core's robot mode, where no tick plans: a leg
 * start whose plan a worker has not made holds, reading WAITING, while a robot that was moving
 * slows within the leg's acceleration limit, and a leg whose plan cannot be taken at
 * blocking-done holds in its blocking phase until a worker plans it from where the robot
 * stands. The suite replays ({@code TEMPO_PLANNING_MODE=replay}), so the command's runtime asks
 * for the robot mode itself, with no wait on a worker, so every plan not made before its tick
 * holds for at least that tick.
 *
 * <p>this module has no HAL, so the command is driven through the clock overload of
 * {@code initialize()} and the runtime's own tick, as the other command tests here are.
 */
class TempoCommandRobotPlanningTest {
    private static final Pose2d START = wpiPose(2.0, 10.0, 0.0);
    private static final double DT = 0.02;
    @TempDir Path scratch;

    @BeforeEach
    void setUp() throws Exception {
        Path pack = scratch.resolve("pack.toml");
        Files.writeString(pack, """
            [meta]
            name = "RobotPlanning"
            year = 2026
            schemaVersion = 1
            tempoVersion = "^1.0"
            [field]
            lengthM = 20.0
            widthM = 20.0
            origin = "alwaysBlue"
            [mirroring.alliance]
            strategy = "centerRotate"
            fieldCenterM = [10.0, 10.0]
            [mirroring.naming]
            allianceSwaps = []
            symmetrySwaps = []
            """);
        Tempo.configureForTesting(TestConfigs.exact(ReplanSettings.defaults(),
            TrajectoryConstraints.defaults(), FollowerGains.defaults(),
            RobotFootprint.circle(0.4)), pack);
    }

    @AfterEach void tearDown() { Tempo.resetForTesting(); }

    /** a command over a robot-mode runtime of {@code route}, with no NT publishing. */
    private static final class RobotModeCommand extends RouteCommand {
        RobotModeCommand(Composer route) {
            super(new Subsystem() {}, Pose2d::new,
                ignored -> {}, ignored -> {}, () -> {
                    TempoAuto auto = ComposerAccess.newRuntime(route);
                    ComposerAccess.robotPlanning(auto, 0.0);
                    return auto;
                });
        }
    }

    @Test
    void aRobotRuntimeHoldsAtBlockingDoneAndCoastsIntoAHeldLeg() throws Exception {
        // the first leg's runBefore ends at once; the robot stands 0.5 m off the route's
        // authored start, so blocking-done cannot take the plan made from that start
        // no look-ahead plans, so each leg start asks a worker for its plan, and a stop at
        // the first target, which a robot that trails its commands reaches within tolerance
        // still slowing
        RobotModeCommand command = new RobotModeCommand(Composer.startAt(START)
            .originAlliance(Alliance.NEUTRAL)
            .preplanAhead(0)
            .to(8.0, 10.0).runBefore(new Command() {}).arrival(Arrival.STOP)
            .to(14.0, 10.0));
        double limit = TrajectoryConstraints.defaults().maxAccelerationMps2();
        // A plan is held in the core's test gate until the tick the test waits for has been
        // seen: the first leg's plan from where the robot stands once blocking-done is
        // signalled, and the second leg's while the robot is still moving. Every other plan the
        // first leg asks for is released as it is held. A release returns once the plan has
        // landed, so the next tick takes it before simulated time moves on.
        TestPlanGate.close();
        boolean heldInBlocking = false;
        boolean heldWhileMoving = false;
        command.initialize(0.0);
        try {
            TempoAuto auto = command.auto();
            CorePose pose = new CorePose(2.0, 10.5, 0.0);
            double t = 0.0;
            boolean signalled = false;
            int heldAtBlockingDone = 0;
            int coastingWaits = 0;
            double worstHeldStep = 0.0;
            CoreSpeeds last = CoreSpeeds.ZERO;
            TempoAuto.Phase lastPhase = TempoAuto.Phase.NOT_STARTED;
            while (!auto.isComplete(t) && t < 30.0) {
                CoreSpeeds speeds = auto.coordination().tick(pose, t);
                auto.coordination().drainPendingScheduleCommands();
                TempoAuto.Phase phase = auto.phase();
                if (phase == TempoAuto.Phase.PRE_BLOCKING && auto.coordination().currentSegment() == 0) {
                    auto.coordination().drainPendingBlockingCommands();
                    if (signalled) {
                        heldAtBlockingDone++;
                        assertEquals(CoreSpeeds.ZERO, speeds, "a robot at rest holds at rest");
                    } else {
                        auto.coordination().notifyBlockingDone(t);
                        signalled = true;
                        // the plan from where the robot stands is a worker's, so the leg
                        // stays in its blocking phase until a later tick takes it
                        if (auto.phase() == TempoAuto.Phase.PRE_BLOCKING) {
                            heldAtBlockingDone++;
                        }
                    }
                } else if (phase == TempoAuto.Phase.PRE_BLOCKING
                        || phase == TempoAuto.Phase.POST_BLOCKING) {
                    auto.coordination().drainPendingBlockingCommands();
                    auto.coordination().notifyBlockingDone(t);
                } else if (phase == TempoAuto.Phase.DRIVING) {
                    // the wrapper's arrival signal, as its driving hooks give it
                    var target = auto.coordination().currentSegmentTarget();
                    if (Math.hypot(pose.xM() - target.xM(), pose.yM() - target.yM()) <= 0.05) {
                        auto.coordination().notifySegmentArrivedByTolerance(t);
                    }
                }
                double speed = Math.hypot(speeds.vxMps(), speeds.vyMps());
                if (phase == TempoAuto.Phase.WAITING && auto.coordination().currentSegment() == 1) {
                    if (speed > 0.0) {
                        coastingWaits++;
                    }
                    if (lastPhase == TempoAuto.Phase.WAITING || lastPhase == TempoAuto.Phase.DRIVING) {
                        double step = Math.hypot(speeds.vxMps() - last.vxMps(),
                            speeds.vyMps() - last.vyMps()) / DT;
                        worstHeldStep = Math.max(worstHeldStep, step);
                    }
                }
                if (!heldWhileMoving && TestPlanGate.held() > 0) {
                    int segment = auto.coordination().currentSegment();
                    boolean blocking = segment == 0 && signalled
                        && auto.phase() == TempoAuto.Phase.PRE_BLOCKING;
                    boolean moving = segment == 1 && phase == TempoAuto.Phase.WAITING
                        && speed > 0.0;
                    if (blocking || moving || segment == 0) {
                        assertTrue(TestPlanGate.release(), "a held plan did not land");
                        heldInBlocking |= blocking;
                        heldWhileMoving = moving;
                        if (!heldWhileMoving) {
                            TestPlanGate.close();
                        }
                    }
                }
                last = speeds;
                lastPhase = phase;
                double cos = Math.cos(pose.headingRad());
                double sin = Math.sin(pose.headingRad());
                // the drivetrain delivers 85% of each command
                pose = new CorePose(
                    pose.xM() + 0.85 * (speeds.vxMps() * cos - speeds.vyMps() * sin) * DT,
                    pose.yM() + 0.85 * (speeds.vxMps() * sin + speeds.vyMps() * cos) * DT,
                    pose.headingRad() + speeds.omegaRadPs() * DT);
                t += DT;
            }
            assertNull(auto.tickFault());
            assertTrue(heldInBlocking, "the first leg's plan was held past blocking-done");
            assertTrue(heldWhileMoving, "the second leg's plan was held while the robot moved");
            assertTrue(auto.isComplete(t), "the route ends");
            assertTrue(heldAtBlockingDone > 0, "the first leg held in its blocking phase");
            assertTrue(coastingWaits > 0, "the robot coasted into the second leg's hold");
            assertTrue(worstHeldStep <= limit + 1e-6,
                "a held tick changed the command at " + worstHeldStep + " m/s²");
            assertEquals(14.0, pose.xM(), 0.1, "the route drove to its end");
        } finally {
            TestPlanGate.remove();
            command.end(false);
        }
    }
}
