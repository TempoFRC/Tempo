package com.tempo;

import com.tempo.config.ModuleConfigs;
import com.tempo.config.BumperConfigs;
import com.tempo.config.TestConfigs;
import static edu.wpi.first.units.Units.Kilograms;
import static edu.wpi.first.units.Units.Milliseconds;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.tempo.config.TempoConfig;
import com.tempo.internal.TempoConsole;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.system.plant.DCMotor;
import java.io.ByteArrayOutputStream;
import java.io.PrintStream;
import java.nio.charset.StandardCharsets;
import java.nio.file.Path;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * which legs a route's limits reach: the leg a {@code Tempo.to} starter opens takes the
 * {@code speed(...)} or {@code limits(...)} written before the route's next {@code to(...)},
 * every other open leg keeps its own; and the line a route prints as it freezes when a leg
 * asks for more than the robot's {@code Speed.FULL}.
 */
class LimitsRoutingTest {
    private static double inches(double value) {
        return value * 0.0254;
    }

    private static final double OFFSET_M = inches(10.625);

    @BeforeEach
    void configure() {
        TestConfigs.Part swerve = c -> c.withModule(new ModuleConfigs().wheelRadius(inches(2)).topSpeed(4.81584).cof(2.0).motor(PinnedMotors.krakenX60Foc(1)).ratio(6.03).statorCurrentLimit(100.0).motorCount(1)).withMass(Kilograms.of(60.6226203)).withModuleOffsets(new Translation2d(OFFSET_M, OFFSET_M), new Translation2d(OFFSET_M, -OFFSET_M), new Translation2d(-OFFSET_M, OFFSET_M), new Translation2d(-OFFSET_M, -OFFSET_M)).withLag(Milliseconds.of(20));
        TestConfigs.Part footprint =
            c -> c.withFrame(inches(27.5), inches(27.0)).withBumpers(new BumperConfigs().frontThickness(inches(3.5)).backThickness(inches(3.0)).leftThickness(inches(3.5)).rightThickness(inches(3.5)));
        Tempo.configureForTesting(TestConfigs.assemble(swerve, footprint),
            Path.of("../assets/fields/rebuilt-2026.toml"));
        com.tempo.wpi.Setlist.configure(() -> null, pose -> { }, speeds -> { });
    }

    @AfterEach
    void reset() {
        com.tempo.wpi.Setlist.resetForTesting();
        Tempo.resetForTesting();
    }

    private static TrajectoryConstraints limits(Composer route, int leg) {
        return ComposerTestAccess.segments(route).get(leg).constraints();
    }

    private static void assertLimits(TrajectoryConstraints expected, TrajectoryConstraints actual,
            String what) {
        assertEquals(expected.maxVelocityMps(), actual.maxVelocityMps(), 0.0, what);
        assertEquals(expected.maxAccelerationMps2(), actual.maxAccelerationMps2(), 0.0, what);
        assertEquals(expected.maxCentripetalMps2(), actual.maxCentripetalMps2(), 0.0, what);
    }

    private static final TrajectoryConstraints ROUTE_LIMITS = new TrajectoryConstraints(2, 6, 8, 0, 0);

    @Test
    void theLegATempoToStarterOpensTakesTheLimitsAfterIt() {
        Composer limited = Tempo.to(2.0, 7.0, Rotation2d.kCCW_Pi_2).limits(2, 6, 8);
        assertLimits(ROUTE_LIMITS, limits(limited, 0), "limits");
        Composer half = Tempo.to(2.0, 7.0, Rotation2d.kCCW_Pi_2).speed(Speed.HALF);
        assertLimits(Speed.HALF.constraints(), limits(half, 0), "speed");
    }

    @Test
    void theLimitsAlsoReachTheLegsAfterTheStartersLeg() {
        Composer route = Tempo.to(2.0, 7.0).limits(2, 6, 8).to(3.0, 7.0);
        assertLimits(ROUTE_LIMITS, limits(route, 0), "the starter's leg");
        assertLimits(ROUTE_LIMITS, limits(route, 1), "the next leg");
    }

    @Test
    void onlyTheStartersOwnLegTakesLimitsWrittenAfterIt() {
        Composer route = Tempo.to(2.0, 7.0).to(3.0, 7.0).limits(2, 6, 8).to(4.0, 7.0);
        assertLimits(Speed.FULL.constraints(), limits(route, 0), "the starter's leg");
        assertLimits(Speed.FULL.constraints(), limits(route, 1), "the open leg");
        assertLimits(ROUTE_LIMITS, limits(route, 2), "the next leg");
    }

    @Test
    void aRouteWithAStartKeepsTheOpenLegsLimits() {
        Composer route = Composer.startAt(TestPoses.wpiPose(2.0, 1.0, 0.0)).to(2.0, 4.0)
            .limits(2, 6, 8).to(2.0, 7.0);
        assertLimits(Speed.FULL.constraints(), limits(route, 0), "the open leg");
        assertLimits(ROUTE_LIMITS, limits(route, 1), "the next leg");
    }

    private static String captureErr(Runnable body) {
        PrintStream original = System.err;
        ByteArrayOutputStream captured = new ByteArrayOutputStream();
        System.setErr(new PrintStream(captured, true, StandardCharsets.UTF_8));
        try {
            body.run();
            TempoConsole.flush();
        } finally {
            System.setErr(original);
        }
        return captured.toString(StandardCharsets.UTF_8);
    }

    @Test
    void aRouteAskingForMoreThanFullSaysSoOnceAsItFreezes() {
        Composer route = Composer.startAt(TestPoses.wpiPose(2.0, 1.0, 0.0)).to(2.0, 4.0)
            .limits(4.5, 17.522, 22.122).to(2.0, 7.0, Rotation2d.kCCW_Pi_2);
        String console = captureErr(() -> {
            ComposerTestAccess.segments(route);
            ComposerTestAccess.segments(route);
        });
        String line = "[Tempo] leg 2 asks for more than this drivetrain's Speed.FULL:"
            + " acceleration 17.52 m/s^2 against 14.50 m/s^2, centripetal acceleration"
            + " 22.12 m/s^2 against 19.62 m/s^2. Tempo lowers them to Speed.FULL.";
        assertEquals(1, console.split(java.util.regex.Pattern.quote(line), -1).length - 1,
            console);
        String within = captureErr(() -> ComposerTestAccess.segments(
            Composer.startAt(TestPoses.wpiPose(2.0, 1.0, 0.0)).limits(2, 6, 8).to(2.0, 7.0)));
        assertFalse(within.contains("Speed.FULL"), within);
        List<String> lines = within.lines().toList();
        assertTrue(lines.stream().noneMatch(text -> text.contains("asks for more")), within);
    }

    @Test
    void aLegAskingForMoreThanFullDrivesAsOneAtFull() {
        TrajectoryConstraints full = Speed.FULL.constraints();
        java.util.function.Function<double[], com.tempo.sim.SimRun> run = limits ->
            com.tempo.sim.SimRun.of(Composer.startAt(TestPoses.wpiPose(2.0, 1.0, 0.0))
                .limits(limits[0], limits[1], limits[2]).to(2.0, 4.0)).go();
        com.tempo.sim.SimRun atFull = run.apply(new double[] {full.maxVelocityMps(),
            full.maxAccelerationMps2(), full.maxCentripetalMps2()});
        com.tempo.sim.SimRun above = run.apply(new double[] {10 * full.maxVelocityMps(), 100.0,
            100.0});
        assertEquals(atFull.duration(), above.duration());
        assertEquals(atFull.frames().size(), above.frames().size());
        for (int i = 0; i < atFull.frames().size(); i++) {
            var a = atFull.frames().get(i).command();
            var b = above.frames().get(i).command();
            assertEquals(a.vxMetersPerSecond, b.vxMetersPerSecond, "frame " + i);
            assertEquals(a.vyMetersPerSecond, b.vyMetersPerSecond, "frame " + i);
            assertEquals(a.omegaRadiansPerSecond, b.omegaRadiansPerSecond, "frame " + i);
        }
    }
}
