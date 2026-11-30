package com.tempo;

import com.tempo.config.ModuleConfigs;
import com.tempo.config.ReplanningConfigs;
import com.tempo.config.MecanumConfigs;
import com.tempo.config.LimitsConfigs;
import com.tempo.config.TestConfigs;
import com.tempo.internal.CorePose;

import static edu.wpi.first.units.Units.Kilograms;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assertions.fail;

import com.google.gson.JsonArray;
import com.google.gson.JsonElement;
import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import com.tempo.internal.HeadingSpec;
import com.tempo.internal.Point2d;
import com.tempo.internal.TempoNativeFast;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.system.plant.DCMotor;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/**
 * the aim evaluator under a mecanum turn limit against the core's parity table
 * {@code mecanumAimLimit.json}, which the Python and C++ evaluators replay too, and a
 * standalone replanner that reads the limit from its native handle.
 */
class MecanumAimLimitTest {
    private static final Path TABLE = Path.of("../tests/fixtures/api/mecanumAimLimit.json");
    private static final double TOLERANCE = 1e-12;
    private static final CorePose START = new CorePose(4, 4, 0);
    private static final Point2d END = new Point2d(7, 4);

    @TempDir Path temporary;

    @AfterEach
    void close() {
        Tempo.resetForTesting();
    }

    private static JsonObject table() throws IOException {
        return JsonParser.parseString(Files.readString(TABLE)).getAsJsonObject();
    }

    private static Double optional(JsonElement element) {
        return element == null || element.isJsonNull() ? null : element.getAsDouble();
    }

    @Test
    void liveInterruptionRejoinsAMovingPlan() throws IOException {
        for (String name : List.of("movingPlanRejoin", "tightMovingPlanRejoin", "faceTravelMovingPlanRejoin")) {
            JsonObject scenario = table().getAsJsonObject(name);
            double rate = scenario.get("rate").getAsDouble();
            boolean[] armed = {false};
            Aim aim = Aim.heading(() -> new Rotation2d(1.0)).when(Condition.when(() -> armed[0]));
            AimEvaluator evaluator = new AimEvaluator(List.of(aim), null,
                new Point2d(0, 0), new Point2d(10, 0), null, 0.0, 4.0);
            evaluator.planFixedAims(!scenario.has("faceTravel") || !scenario.get("faceTravel").getAsBoolean());
            evaluator.plannedFrom(now -> rate * now);
            evaluator.rejoinFrom(now -> rate, scenario.get("rotationTolerance").getAsDouble());
            evaluator.turnLimitFrom((now, out) -> {
                out[0] = scenario.getAsJsonArray("limit").get(0).getAsDouble();
                out[1] = scenario.getAsJsonArray("limit").get(1).getAsDouble();
                return true;
            });
            for (JsonElement element : scenario.getAsJsonArray("ticks")) {
                JsonObject row = element.getAsJsonObject();
                armed[0] = row.get("armed").getAsBoolean();
                double actual = evaluator.overrideRad(new CorePose(0, 0, 0), row.get("t").getAsDouble());
                if (row.get("expected").isJsonNull()) assertTrue(Double.isNaN(actual), row.toString());
                else assertEquals(row.get("expected").getAsDouble(), actual, TOLERANCE);
            }
        }
    }

    @Test
    void proportionalSaturationMatchesTheCore() throws IOException {
        JsonObject fixture = JsonParser.parseString(Files.readString(
            Path.of("../tests/fixtures/api/mecanumSaturation.json"))).getAsJsonObject();
        for (JsonElement element : fixture.getAsJsonArray("cases")) {
            JsonObject row = element.getAsJsonObject();
            double[] command = new double[3], previous = new double[3], out = new double[3];
            for (int i = 0; i < 3; i++) {
                command[i] = row.getAsJsonArray("command").get(i).getAsDouble();
                previous[i] = row.getAsJsonArray("previous").get(i).getAsDouble();
            }
            assertEquals(1, com.tempo.internal.TempoNative.INSTANCE.tempo_mecanum_limit_command_v1(
                row.get("efficiency").getAsDouble(), row.get("radius").getAsDouble(), row.get("margin").getAsDouble(),
                row.get("speed").getAsDouble(), row.get("acceleration").getAsDouble(), row.get("dt").getAsDouble(),
                command, previous, out));
            for (int i = 0; i < 3; i++) assertEquals(row.getAsJsonArray("expected").get(i).getAsDouble(), out[i], TOLERANCE);
        }
    }

    @Test
    void limitedStepsMatchTheCore() throws IOException {
        double[] out = new double[2];
        JsonArray steps = table().getAsJsonArray("steps");
        assertFalse(steps.isEmpty());
        for (JsonElement element : steps) {
            JsonObject step = element.getAsJsonObject();
            assertEquals(1, TempoNativeFast.tempo_aim_limited_step_v1(
                step.get("from").getAsDouble(), step.get("target").getAsDouble(),
                step.get("lastRate").getAsDouble(), step.get("dt").getAsDouble(),
                step.get("rate").getAsDouble(), step.get("acceleration").getAsDouble(), out));
            assertEquals(step.get("expectedHeading").getAsDouble(), out[0], TOLERANCE, step.toString());
            assertEquals(step.get("expectedRate").getAsDouble(), out[1], TOLERANCE, step.toString());
        }
    }

    @Test
    void aimScenariosMatchTheCore() throws IOException {
        JsonArray scenarios = table().getAsJsonArray("scenarios");
        assertFalse(scenarios.isEmpty());
        for (JsonElement element : scenarios) {
            JsonObject scenario = element.getAsJsonObject();
            String name = scenario.get("name").getAsString();
            JsonArray ticks = scenario.getAsJsonArray("ticks");
            // one aim on a state condition: armed while the tick says so. Its target and
            // cap are the same on every tick of a scenario.
            JsonObject first = ticks.get(0).getAsJsonObject();
            Double target = optional(first.get("target"));
            Double cap = optional(first.get("cap"));
            boolean[] armed = {false};
            double[] planned = {Double.NaN};
            JsonArray[] limit = {null};
            Aim aim = Aim.heading(() -> target == null ? null
                    : new Rotation2d(target))
                .when(Condition.when(() -> armed[0]))
                .withTurnRate(cap);
            AimEvaluator evaluator = new AimEvaluator(List.of(aim), null,
                new Point2d(0, 0), new Point2d(10, 0), null, 0.0,
                scenario.get("maxRateRadS").getAsDouble());
            evaluator.plannedFrom(nowS -> planned[0]);
            evaluator.turnLimitFrom((nowS, out) -> {
                if (limit[0] == null) {
                    return false;
                }
                out[0] = limit[0].get(0).getAsDouble();
                out[1] = limit[0].get(1).getAsDouble();
                return true;
            });
            CorePose pose = new CorePose(1, 0, 0);
            for (JsonElement tickElement : ticks) {
                JsonObject tick = tickElement.getAsJsonObject();
                assertEquals(target, optional(tick.get("target")), name + ": one target per scenario");
                assertEquals(cap, optional(tick.get("cap")), name + ": one cap per scenario");
                double t = tick.get("t").getAsDouble();
                armed[0] = tick.get("armed").getAsBoolean();
                planned[0] = tick.get("planned").getAsDouble();
                limit[0] = tick.get("limit").isJsonNull() ? null : tick.getAsJsonArray("limit");
                double commanded = evaluator.overrideRad(pose, t);
                Double expected = optional(tick.get("expected"));
                if (expected == null) {
                    assertTrue(Double.isNaN(commanded), name + " at " + t + ": " + commanded);
                } else if (Double.isNaN(commanded)) {
                    fail(name + " at " + t + ": none, expected " + expected);
                } else {
                    assertEquals(expected, commanded, TOLERANCE, name + " at " + t);
                }
            }
        }
    }

    private static TempoConfig swerve() {
        return new TempoConfig().withModule(new ModuleConfigs().wheelRadius(0.0508).topSpeed(4.5).cof(1.1).motor(DCMotor.getKrakenX60Foc(1)).ratio(6.75).statorCurrentLimit(60).motorCount(1)).withMass(Kilograms.of(55)).withModuleOffsets(new Translation2d(0.3, 0.3), new Translation2d(0.3, -0.3), new Translation2d(-0.3, 0.3), new Translation2d(-0.3, -0.3)).withFootprint(RobotFootprint.circle(0.3)).withLimits(LimitsConfigs.of(TrajectoryConstraints.defaults())).withReplanning(ReplanningConfigs.off());
    }

    private static TempoConfig mecanum(TempoConfig swerve) {
        return TestConfigs.withConstraints(new TempoConfig().withMecanum(new MecanumConfigs().strafeEfficiency(0.6)).withFootprint(RobotFootprint.circle(0.3)).withLimits(LimitsConfigs.of(TrajectoryConstraints.defaults())).withReplanning(ReplanningConfigs.off()), swerve.constraints());
    }

    private void configure() throws IOException {
        Path pack = temporary.resolve("field.toml");
        Files.writeString(pack, """
            [meta]
            name = "Mecanum aims"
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

    private static Replanner replanner(TempoConfig config) {
        return Replanner.build(Tempo.pack(), config, Alliance.NEUTRAL,
            HeadingSpec.hold(0.0), START, END, 0.0,
            Tempo.pack().defaultAvoidMask(), List.of(), List.of(),
            List.of(), null, Control.standard(), CurveStyle.SMOOTH,
            List.of(), List.of(Aim.heading(() -> Rotation2d.fromDegrees(90))), null);
    }

    @Test
    void fixedPointAimIsNativePlannedRotation() throws IOException {
        configure();
        try (Replanner replanner = Replanner.build(Tempo.pack(), mecanum(Tempo.config()), Alliance.NEUTRAL,
                HeadingSpec.hold(0.0), START, END, 0.0,
                Tempo.pack().defaultAvoidMask(), List.of(), List.of(), List.of(), null,
                Control.standard(), CurveStyle.SMOOTH, List.of(),
                List.of(Aim.toward(new Point2d(4.0, 1000.0))), null)) {
            assertEquals(0.0, replanner.targetPose(0.0).getRotation().getRadians(), 1e-12);
            assertEquals(Math.atan2(996.0, -3.0), replanner.targetPose(60.0).getRotation().getRadians(), 1e-6);
            assertTrue(Double.isNaN(replanner.computeHeadingOverride(START, 0.0)));
        }
    }

    @Test
    void faceTravelKeepsFixedPointAimsReactive() throws IOException {
        configure();
        try (Replanner replanner = Replanner.build(Tempo.pack(), mecanum(Tempo.config()), Alliance.NEUTRAL,
                HeadingSpec.faceTravel(0.0), START, END, 0.0,
                Tempo.pack().defaultAvoidMask(), List.of(), List.of(), List.of(), null,
                Control.standard(), CurveStyle.SMOOTH, List.of(),
                List.of(Aim.toward(new Point2d(4.0, 1000.0))), null)) {
            assertTrue(Double.isFinite(replanner.computeHeadingOverride(START, 0.0)));
            assertTrue(replanner.computeHeadingOverride(START, 0.02) > 0.0);
        }
        boolean[] armed = {true};
        try (Replanner replanner = Replanner.build(Tempo.pack(), mecanum(Tempo.config()), Alliance.NEUTRAL,
                HeadingSpec.faceTravel(0.0), START, END, 0.0,
                Tempo.pack().defaultAvoidMask(), List.of(), List.of(), List.of(), null,
                Control.standard(), CurveStyle.SMOOTH, List.of(),
                List.of(Aim.toward(new Point2d(4.0, 1000.0)).when(Condition.when(() -> armed[0]))), null)) {
            replanner.computeHeadingOverride(START, 0.0);
            assertTrue(replanner.computeHeadingOverride(START, 0.02) > 0.0);
            armed[0] = false;
            assertTrue(Double.isNaN(replanner.computeHeadingOverride(START, 0.04)));
        }
    }

    private static final int TICKS = 5;
    private static final double LOOP_S = 0.02;
    // Sample after translation stops so the planned heading is constant.
    private static final double AT_REST_S = 10.0;
    private static final CorePose ARRIVED = new CorePose(7, 4, 0);

    /** the heading override over the replanner's first ticks, at rest on the end. */
    private static double[] headings(Replanner replanner) {
        double[] headings = new double[TICKS];
        for (int i = 0; i < TICKS; i++) {
            headings[i] = replanner.computeHeadingOverride(ARRIVED, AT_REST_S + LOOP_S * i);
            assertTrue(Double.isFinite(headings[i]), "the aim steers at tick " + i);
        }
        return headings;
    }

    @Test
    void aMecanumReplannerSteersItsAimUnderTheWheelLimit() throws IOException {
        configure();
        try (Replanner replanner = replanner(mecanum(Tempo.config()))) {
            assertTrue(replanner.hasReactiveRotation());
            double[] headings = headings(replanner);
            // from rest, each loop's turn rate changes by at most the limit's acceleration,
            // the limit the native handle gives for that loop.
            double[] limit = new double[2];
            double previousRate = 0.0;
            for (int i = 1; i < TICKS; i++) {
                assertTrue(replanner.aimTurnLimit(AT_REST_S + LOOP_S * i, limit),
                    "a mecanum replanner limits the turn");
                double rate = (headings[i] - headings[i - 1]) / LOOP_S;
                assertTrue(rate > 0.0, "turning toward the aim at tick " + i);
                assertTrue(rate <= limit[0] + 1e-9, "tick " + i + ": " + rate + " rad/s");
                assertTrue(rate - previousRate <= limit[1] * LOOP_S + 1e-9,
                    "tick " + i + ": " + rate + " rad/s after " + previousRate);
                previousRate = rate;
            }
            assertTrue(headings[TICKS - 1] < Math.PI / 2, "still short of the aim");
        }
    }

    @Test
    void aSwerveReplannerSteersItsAimAsBefore() throws IOException {
        configure();
        try (Replanner swerve = replanner(Tempo.config());
                Replanner mecanum = replanner(mecanum(Tempo.config()))) {
            assertFalse(swerve.aimTurnLimit(0.0, new double[2]), "a swerve turn has no wheel limit");
            double[] plain = headings(swerve);
            double[] limited = headings(mecanum);
            // the plain command slews at a constant rate, or takes the aim's heading at
            // once with no angular-velocity limit; the limited one starts from rest.
            double first = plain[1] - plain[0];
            for (int i = 2; i < TICKS; i++) {
                double step = plain[i] - plain[i - 1];
                assertTrue(Math.abs(step - first) <= 1e-12 || plain[i] == plain[TICKS - 1],
                    "tick " + i + ": " + step + " rad after " + first + " rad");
            }
            assertTrue(Math.PI / 2 - plain[TICKS - 1] < Math.PI / 2 - limited[TICKS - 1],
                plain[TICKS - 1] + " vs " + limited[TICKS - 1]);
            assertNotNull(swerve.targetPose(0));
        }
    }
}
