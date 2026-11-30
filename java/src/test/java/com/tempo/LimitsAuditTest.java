package com.tempo;

import com.tempo.config.ModuleConfigs;
import com.tempo.config.BumperConfigs;
import com.tempo.config.TestConfigs;
import static com.tempo.testcommands.TestCommands.*;

import static edu.wpi.first.units.Units.Kilograms;
import static edu.wpi.first.units.Units.Milliseconds;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.tempo.config.TempoConfig;
import com.tempo.internal.AngularDefaults;
import com.tempo.internal.AutoCoordination;
import com.tempo.internal.CorePose;
import com.tempo.internal.CoreSpeeds;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj2.command.Commands;
import java.nio.file.Path;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * what the 2026 competition robot's routes send its drivetrain: every command within the
 * drivetrain's ceilings, through the Java binding as a robot runs it. A leg's plan keeps to
 * the leg's limits, and feedback may ask for more than them while it makes up a hold or a
 * shove, up to the ceilings ({@code ConfigHandle.commandCeilings}): 5.12 m/s, 15.19 m/s^2
 * along the motion and 19.62 m/s^2 across it, 13.41 rad/s, and the angular acceleration
 * 15.19 m/s^2 at the wheels gives the chassis. The speed commanded stays within the leg's
 * velocity limit.
 *
 * <p>The robot is Kraken X60 FOC swerve at 6.03:1 on 2 in wheels, modules 10.625 in from
 * center, 60.6 kg and 20 ms follower latency, with the default chassis caps the binding derives
 * for it (12.618 rad/s, 32.501 rad/s^2). The drivetrain moves exactly as commanded one loop
 * later, or is held, shoved or turned. Each command is taken to the field frame at the heading
 * the robot will have when it acts, the measured heading plus the last command's turn over
 * one loop, as the core judges it, and compared with the command before: speed at most the
 * leg's velocity limit, the step inside the ellipse of half-axes {@code a dt} along the mean
 * velocity and {@code c dt} across it for the ceilings' {@code a} and {@code c}, turn rate
 * and its change within the angular ceilings. While the
 * drivetrain disagrees with its commands the core turns them at its own estimate of that
 * heading, a few milliradians from this one, so the bounds compare to a relative 1e-3;
 * {@code rust/core/tests/output_limits.rs} checks the core's own field commands to 1e-9.
 */
class LimitsAuditTest {
    private static double inches(double value) {
        return value * 0.0254;
    }

    private static final double DT = 0.02;
    private static final double TOLERANCE = 1e-3;
    private static final edu.wpi.first.math.geometry.Pose2d HUB_START =
        new edu.wpi.first.math.geometry.Pose2d(3.58, 4.03, Rotation2d.kZero);

    @BeforeEach
    void configure() {
        double offset = inches(10.625);
        TestConfigs.Part swerve = c -> c.withModule(new ModuleConfigs().wheelRadius(inches(2)).topSpeed(4.81584).cof(2.0).motor(PinnedMotors.krakenX60Foc(1)).ratio(6.03).statorCurrentLimit(100.0).motorCount(1)).withMass(Kilograms.of(60.6226203)).withModuleOffsets(new Translation2d(offset, offset), new Translation2d(offset, -offset), new Translation2d(-offset, offset), new Translation2d(-offset, -offset)).withLag(Milliseconds.of(20));
        TestConfigs.Part footprint =
            c -> c.withFrame(inches(27.5), inches(27.0)).withBumpers(new BumperConfigs().frontThickness(inches(3.5)).backThickness(inches(3.0)).leftThickness(inches(3.5)).rightThickness(inches(3.5)));
        Tempo.configureForTesting(TestConfigs.assemble(swerve, footprint),
            Path.of("../assets/fields/rebuilt-2026.toml"));
    }

    @AfterEach
    void reset() {
        Tempo.resetForTesting();
    }

    /** where the drivetrain goes on one loop of a field command. */
    interface Drivetrain {
        CorePose step(int tick, CorePose pose, double vx, double vy, double omega);
    }

    /** moves as commanded one loop after the command, as the 20 ms latency says. */
    static Drivetrain exact() {
        double[] last = new double[3];
        return (tick, pose, vx, vy, omega) -> {
            CorePose next = new CorePose(pose.xM() + last[0] * DT, pose.yM() + last[1] * DT,
                pose.headingRad() + last[2] * DT);
            last[0] = vx;
            last[1] = vy;
            last[2] = omega;
            return next;
        };
    }

    static Drivetrain held(int from, int to) {
        Drivetrain free = exact();
        return (tick, pose, vx, vy, omega) -> {
            CorePose next = free.step(tick, pose, vx, vy, omega);
            return tick >= from && tick < to ? pose : next;
        };
    }

    static Drivetrain knocked(int at, double dx, double dy, double dHeading) {
        Drivetrain free = exact();
        return (tick, pose, vx, vy, omega) -> {
            CorePose next = free.step(tick, pose, vx, vy, omega);
            return tick == at
                ? new CorePose(next.xM() + dx, next.yM() + dy, next.headingRad() + dHeading)
                : next;
        };
    }

    /** the share of each of the leg's limits a run used at most. */
    record Usage(double speed, double ellipse, double omega, double alpha, CorePose end,
            boolean complete) {}

    /** the ceilings that bound every command: velocity, acceleration, centripetal, turn. */
    private static double[] ceilings() {
        return com.tempo.internal.ConfigHandle.of(Tempo.config()).commandCeilings();
    }

    private static Usage run(String what, Composer route, CorePose live, Drivetrain drivetrain,
            double[] limits) {
        double v = limits[0];
        double a = limits[1];
        double c = limits[2];
        double omegaCap = limits[3];
        double alphaCap = limits[4];
        double[] ceilings = ceilings();
        TempoAuto auto = com.tempo.internal.ComposerAccess.newReplayRuntime(route);
        AutoCoordination coordination = auto.coordination();
        if (coordination.awaitsLiveStart()) {
            coordination.startFrom(live);
        }
        CorePose pose = coordination.startsAtLivePose() ? live : CorePose.of(auto.startPose());
        double tolerance = Tempo.config().defaultTranslationToleranceM();
        double rotation = Tempo.config().defaultRotationToleranceRad();
        double pvx = 0;
        double pvy = 0;
        double pomega = 0;
        double speedUse = 0;
        double ellipseUse = 0;
        double omegaUse = 0;
        double alphaUse = 0;
        double handedOffAt = Double.NaN;
        // the turn rate the route itself last sent, none while a hand-off drives
        double sentOmega = 0;
        double t = 0;
        int tick = 0;
        try {
            while (t <= 20 && !auto.isComplete(t)) {
                // the drivetrain reports its motion, robot-relative at its heading
                double cosP = Math.cos(pose.headingRad());
                double sinP = Math.sin(pose.headingRad());
                auto.setMeasuredMotion(pvx * cosP + pvy * sinP, -pvx * sinP + pvy * cosP, pomega);
                CoreSpeeds command = auto.tick(pose, t);
                TempoAuto.Phase phase = auto.phase();
                if (phase == TempoAuto.Phase.PRE_BLOCKING
                        || phase == TempoAuto.Phase.POST_BLOCKING) {
                    commands(coordination.drainPendingBlockingCommands());
                    coordination.notifyBlockingDone(t);
                } else if (phase == TempoAuto.Phase.HANDED_OFF) {
                    commands(coordination.drainPendingScheduleCommands());
                    coordination.takeArrival();
                    if (Double.isNaN(handedOffAt)) {
                        handedOffAt = t;
                    } else if (t - handedOffAt >= 0.5) {
                        coordination.notifyHandoffDone(t);
                    }
                    // the arriveWith command drives and the route sends nothing: the robot
                    // keeps its motion, and the route steps from it once the leg is back
                    commands(coordination.drainPendingScheduleCommands());
                    pose = drivetrain.step(tick, pose, pvx, pvy, pomega);
                    sentOmega = 0;
                    t += DT;
                    tick++;
                    continue;
                } else if (phase == TempoAuto.Phase.DRIVING
                        && coordination.arrivedByTolerance(pose, tolerance, rotation)) {
                    coordination.notifySegmentArrivedByTolerance(t);
                }
                commands(coordination.drainPendingScheduleCommands());
                // the core turns its command by the heading the turn it last sent reaches
                double heading = pose.headingRad() + sentOmega * DT;
                double cos = Math.cos(heading);
                double sin = Math.sin(heading);
                double vx = command.vxMps() * cos - command.vyMps() * sin;
                double vy = command.vxMps() * sin + command.vyMps() * cos;
                double omega = command.omegaRadPs();
                String at = what + " tick " + tick + " (" + phase + ")";

                double speed = Math.hypot(vx, vy);
                assertTrue(speed <= v * (1 + TOLERANCE)
                    || speed <= Math.hypot(pvx, pvy) * (1 + TOLERANCE), at + ": speed " + speed);
                speedUse = Math.max(speedUse, speed / v);
                double dx = vx - pvx;
                double dy = vy - pvy;
                double mx = vx + pvx;
                double my = vy + pvy;
                double mean = Math.hypot(mx, my);
                double along = mean > 1e-12 ? (dx * mx + dy * my) / mean : Math.hypot(dx, dy);
                double across = mean > 1e-12 ? (-dx * my + dy * mx) / mean : 0;
                double load = Math.hypot(along / (ceilings[1] * DT), across / (ceilings[2] * DT));
                assertTrue(load <= 1 + TOLERANCE, at + ": acceleration ellipse at " + load);
                ellipseUse = Math.max(ellipseUse,
                    Math.hypot(along / (a * DT), across / (c * DT)));
                assertTrue(Math.abs(omega) <= ceilings[3] * (1 + TOLERANCE),
                    at + ": turn rate " + omega);
                omegaUse = Math.max(omegaUse, Math.abs(omega) / omegaCap);
                double alpha = Math.abs(omega - pomega) / DT;
                assertTrue(alpha <= ceilings[4] * (1 + TOLERANCE), at + ": turn change " + alpha);
                alphaUse = Math.max(alphaUse, alpha / alphaCap);

                pvx = vx;
                pvy = vy;
                pomega = omega;
                sentOmega = omega;
                pose = drivetrain.step(tick, pose, vx, vy, omega);
                t += DT;
                tick++;
            }
            return new Usage(speedUse, ellipseUse, omegaUse, alphaUse, pose, auto.isComplete(t));
        } finally {
            auto.close();
        }
    }

    private static double[] competitionLimits() {
        TempoConfig config = Tempo.config();
        return new double[] {2, 6, 8, AngularDefaults.velocityRadps(config),
            AngularDefaults.accelerationRadps2(config)};
    }

    private static Composer box() {
        return Composer.startAt(HUB_START).originAlliance(Alliance.BLUE).resetOdometry(true)
            .limits(2, 6, 8)
            .to(3.00, 4.03, Angles.deg(0)).arrival(Arrival.STOP)
            .to(3.00, 5.00, Angles.deg(90)).arrival(Arrival.STOP)
            .to(2.40, 5.00, Angles.deg(180)).arrival(Arrival.STOP)
            .to(2.40, 4.03, Angles.deg(-90)).arrival(Arrival.STOP)
            .to(3.30, 4.03, Angles.deg(0));
    }

    private static Composer longRun() {
        return Composer.startAt(new edu.wpi.first.math.geometry.Pose2d(2.0, 1.0, Rotation2d.kZero))
            .originAlliance(Alliance.BLUE).resetOdometry(true)
            .limits(2, 6, 8)
            .to(2.0, 7.0, Angles.deg(90));
    }

    private static void assertEndsAt(Usage usage, double x, double y) {
        assertTrue(usage.complete(), "the route never completed: " + usage);
        assertEquals(0, Math.hypot(usage.end().xM() - x, usage.end().yM() - y), 0.06,
            usage.toString());
    }

    @Test
    void theDefaultAngularCapsAreTheRobotsWheelLimits() {
        assertEquals(12.618112537691239, competitionLimits()[3], 1e-9);
        assertEquals(44.508350508401556, competitionLimits()[4], 1e-9);
    }

    @Test
    void theCeilingsAreTheRobotsSimplePhysics() {
        double[] ceilings = ceilings();
        // 5800 rpm through 6.03:1 on a 2 in wheel; 100 A a module over 60.6 kg; COF 2.0
        assertEquals(5.1169, ceilings[0], 1e-3);
        assertEquals(15.194, ceilings[1], 1e-3);
        assertEquals(19.62, ceilings[2], 1e-9);
        assertEquals(ceilings[0] / Math.hypot(inches(10.625), inches(10.625)), ceilings[3], 1e-9);
        // above the default cap, which the estimated acceleration gives
        assertTrue(ceilings[4] > competitionLimits()[4] && Double.isFinite(ceilings[4]));
    }

    @Test
    void aBoxOfStopsStaysWithinTheCeilings() {
        Usage exact = run("box", box(), null, exact(), competitionLimits());
        assertEndsAt(exact, 3.3, 4.03);
        assertTrue(exact.ellipse() > 0.99, exact.toString());
        assertEndsAt(run("box held", box(), null, held(30, 50), competitionLimits()), 3.3, 4.03);
    }

    @Test
    void aLongDriveStaysWithinTheCeilingsThroughDisturbances() {
        Object[][] cases = {
            {"exact", exact()},
            {"held at enable", held(0, 50)},
            {"held 1-2 s", held(50, 100)},
            {"stalled 1-4 s", held(50, 200)},
            {"shoved 0.5 m across", knocked(50, 0.5, 0, 0)},
            {"shoved 1 m across", knocked(50, 1.0, 0, 0)},
            {"shoved 0.4 m back", knocked(50, 0, -0.4, 0)},
            {"started 0.3 m off", knocked(0, 0.3, 0, 0)},
            {"turned 2.5 rad", knocked(40, 0, 0, 2.5)},
        };
        for (Object[] c : cases) {
            Usage usage = run("long " + c[0], longRun(), null, (Drivetrain) c[1], competitionLimits());
            assertEndsAt(usage, 2.0, 7.0);
            assertTrue(usage.speed() > 0.99, c[0] + ": " + usage);
            assertTrue(usage.speed() <= 1 + TOLERANCE, c[0] + ": " + usage);
        }
        // making up a shove asks for more than the leg's acceleration
        Usage shoved = run("long shoved", longRun(), null, knocked(50, 0, -0.4, 0),
            competitionLimits());
        assertTrue(shoved.ellipse() > 1.2, shoved.toString());
    }

    @Test
    void aTempoToLegDrivesAtTheLimitsWrittenAfterIt() {
        CorePose live = new CorePose(2.0, 1.0, 0);
        Usage usage = run("Tempo.to", Tempo.to(2.0, 7.0, Rotation2d.kCCW_Pi_2).limits(2, 6, 8),
            live, exact(), competitionLimits());
        assertEndsAt(usage, 2.0, 7.0);
        assertTrue(usage.speed() > 0.99, usage.toString());
    }

    @Test
    void anArriveWithHandOffSlowsWithinTheCeilings() {
        Usage usage = run("arriveWith", longRun().arriveWith(0.7, Commands.none()), null, exact(),
            competitionLimits());
        assertTrue(usage.complete(), usage.toString());
        assertTrue(usage.ellipse() > 0.99, usage.toString());
    }

    @Test
    void aTurnInPlaceStaysWithinTheAngularCeilings() {
        Composer turn = Composer.startAt(new edu.wpi.first.math.geometry.Pose2d(
                2.0, 2.0, Rotation2d.kZero)).originAlliance(Alliance.BLUE)
            .limits(2, 6, 8, 3, 6).to(2.0, 2.0, Rotation2d.kPi);
        Usage usage = run("turn", turn, null, exact(), new double[] {2, 6, 8, 3, 6});
        assertTrue(usage.complete(), usage.toString());
        assertTrue(usage.omega() > 0.8, usage.toString());
        assertEquals(Math.PI, usage.end().headingRad(), 0.06, usage.toString());
    }
}
