package com.tempo;

import com.tempo.config.LimitsConfigs;
import com.tempo.config.TankConfigs;
import com.tempo.config.TankSideConfigs;
import com.tempo.config.TestConfigs;
import com.tempo.internal.CorePose;

import static org.junit.jupiter.api.Assertions.assertDoesNotThrow;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import edu.wpi.first.math.system.plant.DCMotor;
import java.nio.file.Path;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;

/**
 * a route the core sequencer cannot be told about must fail at FREEZE, which is
 * robotInit, and not at segment start, which is mid-auto with the robot already
 * out of its starting zone.
 *
 * <p>a holonomic-only law on a tank robot is one such route: nothing downstream
 * can run it, and freeze is the first moment at which both the route and the
 * config are fully known and the robot is standing still. The same refusal
 * lives in {@code RouteSerializer} and {@code Replanner.build}.
 *
 * <p>Its sibling refusal is a {@code DIFFERENTIAL} base with no resolvable track
 * width. The public config surface cannot produce one, since
 * {@code TankConfigs} rejects a non-positive track width in its own
 * constructor and a tank robot therefore always knows its track. The freeze-time
 * check is the backstop for a config assembled some other way, and the test below
 * reaches it through the package-private {@code Control.ofBase}.
 */
class FreezeTimeRefusalTest {

    private static final Path PACK_PATH = Path.of("../tests/fixtures/planning/fields/rebuilt2026Legacy.toml");
    private static final CorePose START = new CorePose(1.5, 6.5, 0.0);

    @AfterEach
    void cleanup() {
        Tempo.resetForTesting();
    }

    private static TankSideConfigs tankSide() {
        return new TankSideConfigs().motor(DCMotor.getKrakenX60Foc(1)).ratio(8.0).motorCount(2).wheelRadius(0.0762).statorCurrentLimit(60.0);
    }

    private static void configureTank() {
        Tempo.resetForTesting();
        Tempo.configureForTesting(
            new TempoConfig().withTank(new TankConfigs().left(tankSide()).right(tankSide()).topSpeed(5.5).trackWidth(0.62)).withMass(edu.wpi.first.units.Units.Kilograms.of(54.0)).withFootprint(RobotFootprint.square(0.78)).withLimits(LimitsConfigs.of(TrajectoryConstraints.defaults())),
            PACK_PATH);
    }

    @Test
    void standardControlResolvesTankBeforeFreeze() {
        configureTank();
        Composer route = Composer.startAt(START).originAlliance(Alliance.BLUE);
        route.to(2.5, 4.0).control(Control.standard());
        assertDoesNotThrow(() -> route.build());
    }

    @Test
    void tankRouteTakesABias() {
        configureTank();
        Composer route = Composer.startAt(START).originAlliance(Alliance.BLUE);
        route.to(2.5, 4.0, Bias.toward(-Math.PI / 2, 0.6)).control(Control.standard());
        TempoAuto auto = assertDoesNotThrow(() -> route.build());
        assertEquals(Bias.toward(-Math.PI / 2, 0.6), auto.segmentsView().get(0).bias());
    }

    @Test
    void tracklessDifferentialRefusalNamesTheJavaTankEntryPoint() {
        Tempo.resetForTesting();
        Tempo.configureForTesting(
            TestConfigs.exact(
                ReplanSettings.defaults(),
                TrajectoryConstraints.defaults(),
                FollowerGains.defaults(),
                RobotFootprint.circle(0.46)),
            PACK_PATH);
        Composer route = Composer.startAt(START).originAlliance(Alliance.BLUE);
        route.to(2.5, 4.0).control(Control.ofBase(Control.Base.DIFFERENTIAL, 0.0, 0.0));

        String message = assertThrows(IllegalStateException.class, route::build).getMessage();

        assertTrue(message.contains("track width"),
            "the refusal must say what is missing: " + message);
        // Java states a tank drivetrain with TempoConfig.withTank(...); the Python and C++
        // bindings name their own entry points in the same refusal.
        assertTrue(message.contains("TempoConfig.withTank(...)"), message);
    }
}
