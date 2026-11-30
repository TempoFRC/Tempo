package com.tempo;

import com.tempo.config.TestConfigs;
import static com.tempo.testcommands.TestCommands.*;

import edu.wpi.first.math.geometry.Pose2d;

import com.tempo.internal.CoreSpeeds;

import com.tempo.internal.CorePose;

import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Seconds;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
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
 * when a trigger is allowed to fire, and when a leg is allowed to end.
 *
 * <p><strong>matchTime.</strong> {@code Condition.matchTime} is a moment on the auto's
 * clock: "five seconds in" means the same thing no matter which leg is driving, so its
 * arming window is the whole route rather than the leg it was authored on. A
 * {@code matchTime(2.60)} authored on a leg that ends near 1.5 s still fires, at 2.60 s on
 * the auto clock, exactly once.
 *
 * <p><strong>required().</strong> A leg does not count as complete until its required
 * trigger has fired, on both exits: the trajectory-clock exit and the tolerance-arrival
 * seam that com.tempo.wpi.RouteCommand drives every tick the robot sits inside its arrival radius. A leg
 * short enough to reach its tolerance below the required progress fraction is the case
 * that separates the two.
 */
class TriggerArmingTest {

    private static final double TICK_S = 0.02;
    private static final CorePose START = new CorePose(2.60, 5.50, 0.0);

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

    /** one recorded schedule decision: what fired, and when. */
    private record Fire(double timeS, Command command) {}

    /**
     * the wrapper's drain loop, headless: tick, collect, advance blocking phases, and
     * follow the trajectory the follower expects so the run is deterministic.
     */
    private List<Fire> drive(TempoAuto auto, double untilS) {
        List<Fire> fires = new ArrayList<>();
        CorePose pose = START;
        double t = 0.0;
        while (t <= untilS && !auto.isComplete(t)) {
            auto.tick(pose, t);
            for (Command c : commands(auto.drainPendingScheduleCommands())) {
                fires.add(new Fire(t, c));
            }
            TempoAuto.Phase phase = auto.phase();
            if (phase == TempoAuto.Phase.PRE_BLOCKING
                    || phase == TempoAuto.Phase.POST_BLOCKING) {
                commands(auto.drainPendingBlockingCommands());
                auto.notifyBlockingDone(t);
            }
            CorePose expected = auto.coreExpectedPose(t);
            if (expected != null) {
                pose = expected;
            }
            t += TICK_S;
        }
        return fires;
    }

    private static double firstFireOf(List<Fire> fires, Command command) {
        return fires.stream()
            .filter(f -> f.command() == command)
            .mapToDouble(Fire::timeS)
            .findFirst()
            .orElse(Double.NaN);
    }

    // matchTime is a whole-route clock

    @Test
    void matchTimeSurvivesItsOwnLeg() {
        Command early = Commands.none();
        Command late = Commands.none();

        TempoAuto auto = Composer.startAt(START)
            .originAlliance(Alliance.BLUE)
            .to(5.60, 5.50)
                .run(Condition.matchTime(Seconds.of(0.30)), early)
                .run(Condition.matchTime(Seconds.of(2.60)), late)
            .to(10.60, 5.50)
            .build();

        List<Fire> fires = drive(auto, 12.0);
        double earlyAt = firstFireOf(fires, early);
        double lateAt = firstFireOf(fires, late);

        assertTrue(Math.abs(earlyAt - 0.30) <= TICK_S,
            "a matchTime on its own leg still fires at its moment, got " + earlyAt);
        assertFalse(Double.isNaN(lateAt),
            "matchTime(2.60) authored on leg 1 must fire even though leg 1 ended first,"
                + " at its moment on the auto clock");
        assertTrue(Math.abs(lateAt - 2.60) <= TICK_S,
            "and on the auto clock, at 2.60 s of the route rather than of a leg; got " + lateAt);
        assertEquals(1, fires.stream().filter(f -> f.command() == late).count(),
            "exactly once: the route-lifetime cursor must not double up with the per-leg pass");
        auto.close();
    }

    @Test
    void matchTimeOnTheDrivingLegStillFiresExactlyOnce() {
        Command spinUp = Commands.none();

        TempoAuto auto = Composer.startAt(START)
            .originAlliance(Alliance.BLUE)
            .to(10.60, 5.50)
                .run(Condition.matchTime(Seconds.of(0.50)), spinUp)
            .build();

        List<Fire> fires = drive(auto, 12.0);

        assertEquals(1, fires.stream().filter(f -> f.command() == spinUp).count(),
            "matchTime must fire once: " + fires.size() + " schedule decisions total");
        assertTrue(Math.abs(firstFireOf(fires, spinUp) - 0.50) <= TICK_S);
        auto.close();
    }

    /**
     * the second of each tick on which a matchTime(2) hook came out, then the second of the
     * first tick that commanded motion, the pose non-finite from {@code lostFromS} to
     * {@code lostUntilS}; every tick without a pose slows the command toward a stop.
     */
    private static List<Double> matchTimeAndDriveAcross(double lostFromS, double lostUntilS) {
        Command hook = Commands.none();
        CorePose lost = new CorePose(Double.NaN, Double.NaN, Double.NaN);
        List<Double> fired = new ArrayList<>();
        double moving = Double.NaN;
        double lastSpeed = 0.0;
        try (TempoAuto auto = Composer.startAt(START)
                .originAlliance(Alliance.BLUE)
                .to(10.60, 5.50)
                    .run(Condition.matchTime(Seconds.of(2.0)), hook)
                .build()) {
            for (int i = 0; i < 400; i++) {
                double now = i * TICK_S;
                boolean withoutPose = now >= lostFromS - 1e-9 && now < lostUntilS - 1e-9;
                CoreSpeeds speeds = auto.tick(withoutPose ? lost : START, now);
                for (Command c : commands(auto.drainPendingScheduleCommands())) {
                    if (c == hook) fired.add(now);
                }
                if (withoutPose) {
                    assertTrue(Math.hypot(speeds.vxMps(), speeds.vyMps()) <= lastSpeed + 1e-12,
                        "a tick without a pose slows, at " + now + ": " + speeds);
                } else if (Double.isNaN(moving) && speeds.vxMps() != 0.0) {
                    moving = now;
                }
                lastSpeed = Math.hypot(speeds.vxMps(), speeds.vyMps());
            }
        }
        fired.add(moving);
        return fired;
    }

    @Test
    void matchTimeCountsFromTheFirstTickWhenThePoseIsMissingAtTheStart() {
        // missing for the first 3 s: the auto clock still starts at the first tick, and
        // the leg drives only once a pose arrives.
        List<Double> fired = matchTimeAndDriveAcross(0.0, 3.0);
        assertEquals(2, fired.size(), "fired once: " + fired);
        assertEquals(2.0, fired.get(0), 1e-9);
        assertTrue(fired.get(1) >= 3.0 - 1e-9, "drove without a pose at " + fired.get(1));
    }

    @Test
    void matchTimeFiresOnTimeWhileThePoseIsLost() {
        List<Double> fired = matchTimeAndDriveAcross(1.0, 5.0);
        assertEquals(2, fired.size(), "fired once: " + fired);
        assertEquals(2.0, fired.get(0), 1e-9, "fired during the loss");
        assertTrue(fired.get(1) < 1.0, "the leg drove before the loss");
    }

    // remaining is measured to the leg's target

    @Test
    void remainingFiresOnceAMeterFromTheTarget() {
        Command near = Commands.none();
        double targetX = 7.60;
        double targetY = 5.50;
        TempoAuto auto = Composer.startAt(START)
            .originAlliance(Alliance.BLUE)
            .to(targetX, targetY)
                .run(Condition.remaining(Meters.of(1.0)), near)
            .build();

        List<Double> firedAtM = new ArrayList<>();
        CorePose pose = START;
        double t = 0.0;
        while (t <= 12.0 && !auto.isComplete(t)) {
            auto.tick(pose, t);
            for (Command c : commands(auto.drainPendingScheduleCommands())) {
                if (c == near) {
                    firedAtM.add(Math.hypot(targetX - pose.xM(), targetY - pose.yM()));
                }
            }
            TempoAuto.Phase phase = auto.phase();
            if (phase == TempoAuto.Phase.PRE_BLOCKING
                    || phase == TempoAuto.Phase.POST_BLOCKING) {
                commands(auto.drainPendingBlockingCommands());
                auto.notifyBlockingDone(t);
            }
            CorePose expected = auto.coreExpectedPose(t);
            if (expected != null) {
                pose = expected;
            }
            t += TICK_S;
        }

        assertEquals(1, firedAtM.size(), "remaining fires once: " + firedAtM);
        double at = firedAtM.get(0);
        assertTrue(at <= 1.0 && at > 0.8, "fired " + at + " m from the target");
        auto.close();
    }

    // required triggers at a tolerance arrival and a deadline

    /**
     * a short leg with a loose arrival tolerance reaches that tolerance long before
     * {@code progress(0.99)}. The arrival reaches the end of the leg's path, so it fires
     * the required trigger as it ends the leg.
     */
    @Test
    void toleranceArrivalFiresAnUnfiredRequiredTrigger() {
        Command handoff = Commands.none();

        // 0.30 m of tolerance on a 0.50 m leg: "arrived" at a spatial fraction of ~0.40,
        // far below the required 0.99.
        TempoAuto auto = Composer.startAt(START)
            .originAlliance(Alliance.BLUE)
            .to(3.10, 5.50)
                .arriveWithin(Meters.of(0.30), edu.wpi.first.units.Units.Degrees.of(180))
                .run(Condition.progress(0.99), handoff)
            .build();

        double firedAt = Double.NaN;
        double leftDrivingAt = Double.NaN;
        CorePose pose = START;
        double t = 0.0;
        while (t <= 6.0 && !auto.isComplete(t)) {
            boolean wasDriving = auto.phase() == TempoAuto.Phase.DRIVING;
            auto.tick(pose, t);
            for (Command c : commands(auto.drainPendingScheduleCommands())) {
                if (c == handoff && Double.isNaN(firedAt)) {
                    firedAt = t;
                }
            }
            TempoAuto.Phase phase = auto.phase();
            if (phase == TempoAuto.Phase.PRE_BLOCKING
                    || phase == TempoAuto.Phase.POST_BLOCKING) {
                commands(auto.drainPendingBlockingCommands());
                auto.notifyBlockingDone(t);
            }
            CorePose expected = auto.coreExpectedPose(t);
            if (expected != null) {
                pose = expected;
            }
            // what com.tempo.wpi.RouteCommand does every tick.
            if (auto.phase() == TempoAuto.Phase.DRIVING
                    && auto.coordination().arrivedByTolerance(pose, 0.30, Math.PI)) {
                auto.coordination().notifySegmentArrivedByTolerance(t);
                for (Command c : commands(auto.drainPendingScheduleCommands())) {
                    if (c == handoff && Double.isNaN(firedAt)) {
                        firedAt = t;
                    }
                }
            }
            if (wasDriving && auto.phase() != TempoAuto.Phase.DRIVING
                    && Double.isNaN(leftDrivingAt)) {
                leftDrivingAt = t;
            }
            t += TICK_S;
        }

        assertFalse(Double.isNaN(firedAt),
            "the required trigger must fire on the arrival");
        assertTrue(!Double.isNaN(leftDrivingAt) && leftDrivingAt >= firedAt,
            "the leg must not leave DRIVING before its required trigger fires (fired at "
                + firedAt + ", left at " + leftDrivingAt + ")");
        assertTrue(auto.isComplete(t), "and the route must still finish");
        auto.close();
    }

    /**
     * a leg with no required trigger early-outs on tolerance at full speed.
     */
    @Test
    void aLegWithoutARequiredTriggerStillEndsOnTolerance() {

        TempoAuto auto = Composer.startAt(START)
            .originAlliance(Alliance.BLUE)
            .to(3.10, 5.50)
                .arriveWithin(Meters.of(0.30), edu.wpi.first.units.Units.Degrees.of(180))
            .build();

        CorePose pose = START;
        double t = 0.0;
        while (t <= 6.0 && !auto.isComplete(t)) {
            auto.tick(pose, t);
            commands(auto.drainPendingScheduleCommands());
            TempoAuto.Phase phase = auto.phase();
            if (phase == TempoAuto.Phase.PRE_BLOCKING
                    || phase == TempoAuto.Phase.POST_BLOCKING) {
                commands(auto.drainPendingBlockingCommands());
                auto.notifyBlockingDone(t);
            }
            CorePose expected = auto.coreExpectedPose(t);
            if (expected != null) {
                pose = expected;
            }
            if (auto.phase() == TempoAuto.Phase.DRIVING
                    && auto.coordination().arrivedByTolerance(pose, 0.30, Math.PI)) {
                auto.coordination().notifySegmentArrivedByTolerance(t);
            }
            t += TICK_S;
        }

        assertTrue(auto.isComplete(t));
        assertTrue(t < 1.0,
            "a 0.50 m leg with a 0.30 m tolerance must still early-out, took " + t + " s");
        auto.close();
    }
}
