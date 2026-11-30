package com.tempo;

import com.tempo.config.ModuleConfigs;
import com.tempo.config.ReplanningConfigs;
import com.tempo.config.MecanumConfigs;
import com.tempo.config.LimitsConfigs;
import com.tempo.config.TestConfigs;
import com.tempo.internal.CorePose;

import static edu.wpi.first.units.Units.*;
import static org.junit.jupiter.api.Assertions.*;

import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import com.tempo.internal.HeadingSpec;
import com.tempo.internal.Point2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.system.plant.DCMotor;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/**
 * a standalone replanner plans a mecanum robot within its wheel limits: a strafe takes longer
 * than the same move on swerve, and a swerve plan is the same in every direction.
 */
class MecanumReplannerTest {
    private static final CorePose START = new CorePose(4, 4, 0);
    private static final Point2d SIDEWAYS = new Point2d(4, 7);
    private static final Point2d FORWARD = new Point2d(7, 4);
    @TempDir Path temporary;

    @BeforeEach
    void pack() throws IOException {
        Path pack = temporary.resolve("field.toml");
        Files.writeString(pack, """
            [meta]
            name = "Mecanum replanner"
            year = 2026
            version = 1
            [field]
            lengthM = 20.0
            widthM = 10.0
            origin = "alwaysBlue"
            symmetry = "none"
            """);
        Tempo.configureForTesting(swerve(), pack);
    }

    @AfterEach
    void close() {
        Tempo.resetForTesting();
    }

    private static TempoConfig swerve() {
        return new TempoConfig().withModule(new ModuleConfigs().wheelRadius(0.0508).topSpeed(4.5).cof(1.1).motor(DCMotor.getKrakenX60Foc(1)).ratio(6.75).statorCurrentLimit(60).motorCount(1)).withMass(Kilograms.of(55)).withModuleOffsets(new Translation2d(0.3, 0.3), new Translation2d(0.3, -0.3), new Translation2d(-0.3, 0.3), new Translation2d(-0.3, -0.3)).withFootprint(RobotFootprint.circle(0.3)).withLimits(LimitsConfigs.of(TrajectoryConstraints.defaults())).withReplanning(ReplanningConfigs.off());
    }

    private static TempoConfig mecanum(MecanumConfigs settings) {
        return new TempoConfig().withMecanum(settings).withFootprint(RobotFootprint.circle(0.3))
            .withLimits(LimitsConfigs.of(TrajectoryConstraints.defaults()))
            .withReplanning(ReplanningConfigs.off());
    }

    /** the earliest time, to 1 ms, at which the plan reports itself complete. */
    private static double duration(Replanner replanner) {
        double low = 0;
        double high = 1;
        while (!replanner.isComplete(high)) {
            high *= 2;
            assertTrue(high < 1000, "the plan never completes");
        }
        while (high - low > 1e-3) {
            double mid = 0.5 * (low + high);
            if (replanner.isComplete(mid)) {
                high = mid;
            } else {
                low = mid;
            }
        }
        return high;
    }

    private static double plan(TempoConfig config, Point2d end, List<Aim> aims) {
        try (Replanner replanner = Replanner.build(Tempo.pack(), config, Alliance.NEUTRAL,
                HeadingSpec.hold(0.0), START, end, 0.0,
                Tempo.pack().defaultAvoidMask(), List.of(), List.of(),
                List.of(), null, Control.standard(), CurveStyle.SMOOTH,
                List.of(), aims, null)) {
            assertNotNull(replanner.targetPose(0));
            return duration(replanner);
        }
    }

    @Test
    void aMecanumStrafeTakesLongerThanTheSameSwerveMove() {
        TempoConfig swerve = Tempo.config();
        TempoConfig mecanum = TestConfigs.withConstraints(mecanum(new MecanumConfigs().strafeEfficiency(0.6)), swerve.constraints());
        assertNull(swerve.mecanum());
        assertNotNull(mecanum.mecanum());

        double swerveSideways = plan(swerve, SIDEWAYS, List.of());
        double mecanumSideways = plan(mecanum, SIDEWAYS, List.of());
        assertTrue(mecanumSideways > swerveSideways * 1.05,
            "mecanum strafe " + mecanumSideways + " s vs swerve " + swerveSideways + " s");
    }

    @Test
    void wheelOffsetsReachThePlanner() {
        TempoConfig swerve = Tempo.config();
        TempoConfig withOffsets = TestConfigs.withConstraints(mecanum(new MecanumConfigs().strafeEfficiency(0.6)
                .wheelOffsets(new Translation2d(0.25, 0.25), new Translation2d(0.25, -0.25),
                    new Translation2d(-0.25, 0.25), new Translation2d(-0.25, -0.25))), swerve.constraints());
        assertEquals(0.5, withOffsets.mecanum().turnRadiusM(), 1e-12);
        assertTrue(plan(withOffsets, SIDEWAYS, List.of()) > plan(swerve, SIDEWAYS, List.of()) * 1.05);
    }

    @Test
    void aSwervePlanIsTheSameInEveryDirection() {
        TempoConfig swerve = Tempo.config();
        assertEquals(plan(swerve, FORWARD, List.of()), plan(swerve, SIDEWAYS, List.of()), 2e-3);
        List<Aim> aims = List.of(Aim.heading(Angles.deg(90)));
        assertEquals(plan(swerve, FORWARD, List.of()), plan(swerve, FORWARD, aims), 2e-3);
    }

    @Test
    void plannedAimsShareMecanumWheelCapacityWithTranslation() {
        TempoConfig mecanum = TestConfigs.withConstraints(mecanum(new MecanumConfigs().strafeEfficiency(0.6)), Tempo.config().constraints());
        double fixed = plan(mecanum, FORWARD, List.of());
        double aimed = plan(mecanum, FORWARD, List.of(Aim.heading(Angles.deg(90))));
        assertTrue(aimed > fixed * 1.05, "aimed " + aimed + " s vs fixed " + fixed + " s");
    }
}
