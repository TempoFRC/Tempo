package com.tempo.wpi;

import com.tempo.config.MecanumConfigs;
import com.tempo.config.LimitsConfigs;
import static com.tempo.TestPoses.wpiPose;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.tempo.Alliance;
import com.tempo.Composer;
import com.tempo.Tempo;
import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import com.tempo.internal.ComposerAccess;
import com.tempo.internal.CoreSpeeds;
import com.tempo.internal.TestSchedulerPort;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Subsystem;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.function.Consumer;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/**
 * a route that resets odometry rests until the pose getter shows the reset, for a getter that
 * shows it some loops late, as one reading a once-per-loop state snapshot does. The route then
 * drives from the reset pose, never from the pose read before it, on either alliance; the red
 * route resets to the blue start mirrored. Mirrors
 * {@code python/robot_sim/test_team_style.py} and {@code rust/core/tests/delayed_pose_reset.rs}.
 */
class DelayedResetTest {
    private static final Pose2d START = wpiPose(2.0, 10.0, 0.0);
    // where odometry stood before the reset.
    private static final Pose2d STALE = wpiPose(12.0, 16.0, 0.0);
    private static final double DT = 0.02;
    @TempDir Path scratch;

    private final double[] clock = {0.0};
    // a robot that follows the commanded speeds exactly: x, y, heading.
    private final double[] pose = {START.getX(), START.getY(), START.getRotation().getRadians()};
    // loops since the reset was made, -1 before it.
    private int sinceReset = -1;
    // the pose the route reset odometry to.
    private Pose2d resetTo;
    private CoreSpeeds commanded = CoreSpeeds.ZERO;

    @BeforeEach
    void setUp() throws Exception {
        Path pack = scratch.resolve("pack.toml");
        Files.writeString(pack, """
            [meta]
            name = "DelayedReset"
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
        Tempo.configureForTesting(new TempoConfig().withMecanum(new MecanumConfigs()).withFootprint(RobotFootprint.circle(0.4)).withLimits(new LimitsConfigs().maxVelocity(Units.MetersPerSecond.of(3.0))
                    .maxAcceleration(Units.MetersPerSecondPerSecond.of(3.0))), pack);
        com.tempo.internal.LiveAlliance.sourceForTesting(() -> Alliance.BLUE);
        WarmSelection.resetForTesting();
    }

    @AfterEach
    void tearDown() {
        Tempo.resetForTesting();
    }

    private static final class IdleScheduler implements TestSchedulerPort {
        @Override public boolean isScheduled(Command command) { return false; }
        @Override public void schedule(Command command) {}
        @Override public void cancel(Command command) {}
        @Override public Command requiring(Subsystem subsystem) { return null; }
        @Override public Command defaultCommand(Subsystem subsystem) { return null; }
        @Override public Object identity() { return this; }
        @Override public void onCommandEnd(Consumer<Command> action) {}
        @Override public void onCommandInitialize(Consumer<Command> action) {}
        @Override public void onLoopStart(Runnable action) {}
    }

    private RouteCommand command(int late) {
        Composer route = Composer.startAt(START).originAlliance(Alliance.BLUE).to(8.0, 10.0);
        return new RouteCommand(new Subsystem() {},
            () -> sinceReset >= late
                ? new Pose2d(pose[0], pose[1], new Rotation2d(pose[2]))
                : STALE,
            reset -> {
                sinceReset = 0;
                resetTo = reset;
                pose[0] = reset.getX();
                pose[1] = reset.getY();
                pose[2] = reset.getRotation().getRadians();
            },
            speeds -> commanded = CoreSpeeds.of(speeds),
            () -> ComposerAccess.newRuntime(route), RouteCommand.ResetPolicy.FORCE_RESET,
            () -> clock[0], new IdleScheduler().neutral())
            .waitsForBuildsForTesting(true);
    }

    /**
     * runs the route on {@code alliance} for a getter that shows the reset {@code late} loops
     * after it was made, from the robot standing at {@code start}, and checks that it rests
     * until then and that its first command drives toward the first target.
     */
    private void runLate(Alliance alliance, Pose2d start, int late) {
        com.tempo.internal.LiveAlliance.sourceForTesting(() -> alliance);
        sinceReset = -1;
        resetTo = null;
        commanded = CoreSpeeds.ZERO;
        pose[0] = start.getX();
        pose[1] = start.getY();
        pose[2] = start.getRotation().getRadians();
        RouteCommand command = command(late);
        command.initialize(clock[0]);
        int movedOn = -1;
        CoreSpeeds first = CoreSpeeds.ZERO;
        try {
            for (int i = 0; i < 100 && movedOn < 0; i++) {
                command.execute();
                if (Math.hypot(commanded.vxMps(), commanded.vyMps()) > 0.0) {
                    movedOn = sinceReset;
                    first = commanded;
                }
                double cos = Math.cos(pose[2]);
                double sin = Math.sin(pose[2]);
                pose[0] += (commanded.vxMps() * cos - commanded.vyMps() * sin) * DT;
                pose[1] += (commanded.vxMps() * sin + commanded.vyMps() * cos) * DT;
                pose[2] += commanded.omegaRadPs() * DT;
                clock[0] += DT;
                sinceReset++;
            }
        } finally {
            command.end(true);
        }
        String which = alliance + ", " + late + " loops late";
        assertEquals(start.getX(), resetTo.getX(), 1e-9, which + ": reset to " + resetTo);
        assertEquals(start.getY(), resetTo.getY(), 1e-9, which + ": reset to " + resetTo);
        assertEquals(0.0, start.getRotation().minus(resetTo.getRotation()).getRadians(), 1e-9,
            which + ": reset to " + resetTo);
        assertTrue(movedOn >= late, which + ": it moved on loop " + movedOn);
        // the first target lies straight ahead of the start on either alliance. A plan from
        // the stale pose heads off to the side.
        assertTrue(first.vxMps() > 0.0, which + ": " + first);
        assertEquals(0.0, first.vyMps(), 1e-3, which + ": " + first);
    }

    @Test
    void theRouteRestsUntilTheResetShowsThenDrivesFromIt() {
        for (int late : new int[] {1, 2, 5}) {
            runLate(Alliance.BLUE, START, late);
        }
    }

    @Test
    void aRedRouteWaitsForTheResetToItsMirroredStart() {
        // the blue start (2, 10, 0) turned half a turn about the field's center (10, 10)
        Pose2d red = wpiPose(18.0, 10.0, Math.PI);
        for (int late : new int[] {2, 5}) {
            runLate(Alliance.RED, red, late);
        }
    }
}
