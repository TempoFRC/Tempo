package com.tempo;

import com.tempo.config.LimitsConfigs;
import com.tempo.config.TankConfigs;
import com.tempo.config.TankSideConfigs;
import com.tempo.config.TestConfigs;
import static com.tempo.TestPoses.wpiPose;

import edu.wpi.first.math.geometry.Rotation2d;

import com.tempo.internal.CorePose;
import edu.wpi.first.math.geometry.Pose2d;

import com.tempo.internal.Point2d;

import static edu.wpi.first.units.Units.Seconds;
import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

/**
 * unit tests for the Composer fluent builder. These exercise builder
 * mechanics (sticky state, per-segment state, validation) without
 * running a Replanner.
 */
class ComposerTest {

    private static final String SIMPLE_PACK = """
        [meta]
        name = "ComposerTest"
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
        """;

    private static final Point2d LOC_A = new Point2d(5.0, 5.0);
    private static final Point2d LOC_B = new Point2d(15.0, 5.0);
    private static final Point2d LOC_C = new Point2d(15.0, 15.0);

    private static TempoConfig makeTestConfig() {
        return TestConfigs.exact(
            ReplanSettings.defaults(),
            TrajectoryConstraints.defaults(),
            FollowerGains.defaults(),
            RobotFootprint.circle(0.46));
    }

    @BeforeEach
    void setUp() throws IOException {
        Path tmp = Files.createTempFile("composer-test-", ".toml");
        Files.writeString(tmp, SIMPLE_PACK);
        Tempo.configureForTesting(makeTestConfig(), tmp);
    }

    @AfterEach
    void cleanup() {
        Tempo.resetForTesting();
    }

    private static com.google.gson.JsonObject biasFixture() throws IOException {
        return com.google.gson.JsonParser.parseString(Files.readString(
            Path.of("../tests/fixtures/api/bias.json"))).getAsJsonObject();
    }

    /** a fixture number, which spells the non-finite values as strings. */
    private static double fixtureDouble(com.google.gson.JsonElement value) {
        if (value.getAsJsonPrimitive().isString()) {
            return switch (value.getAsString()) {
                case "NaN" -> Double.NaN;
                case "Infinity" -> Double.POSITIVE_INFINITY;
                case "-Infinity" -> Double.NEGATIVE_INFINITY;
                default -> throw new IllegalArgumentException(value.getAsString());
            };
        }
        return value.getAsDouble();
    }

    private static com.google.gson.JsonArray serializedSegments(CorePose pose, Composer route) {
        var segments = route.build().segmentsView();
        return com.google.gson.JsonParser.parseString(RouteSerializer.serialize(
            pose, Alliance.BLUE, segments, 0L, java.util.List.of(), 2)).getAsJsonObject()
            .getAsJsonArray("segments");
    }

    private static void assertBias(com.google.gson.JsonArray expected, com.google.gson.JsonObject segment) {
        assertTrue(segment.has("bias"), segment.toString());
        var actual = segment.getAsJsonArray("bias");
        assertEquals(2, actual.size());
        assertEquals(expected.get(0).getAsDouble(), actual.get(0).getAsDouble(), 1e-12);
        assertEquals(expected.get(1).getAsDouble(), actual.get(1).getAsDouble(), 1e-12);
    }

    @Test
    void biasSerializesItsVectorInEveryUnitForm() throws IOException {
        var pose = new CorePose(2, 2, 0);
        for (var element : biasFixture().getAsJsonArray("cases")) {
            var c = element.getAsJsonObject();
            double dir = c.get("directionRad").getAsDouble();
            double reach = c.get("reachM").getAsDouble();
            var expected = c.getAsJsonArray("bias");
            List<Bias> forms = List.of(
                Bias.toward(dir, reach),
                Bias.toward(new edu.wpi.first.math.geometry.Rotation2d(dir), reach),
                Bias.toward(edu.wpi.first.units.Units.Degrees.of(Math.toDegrees(dir)), reach),
                Bias.toward(dir, edu.wpi.first.units.Units.Meters.of(reach)),
                Bias.toward(edu.wpi.first.units.Units.Degrees.of(Math.toDegrees(dir)),
                    edu.wpi.first.units.Units.Meters.of(reach)));
            for (Bias bias : forms) {
                assertBias(expected, serializedSegments(pose,
                    Composer.startAt(pose).to(5, 3, bias)).get(0).getAsJsonObject());
                assertBias(expected, serializedSegments(pose, Composer.startAt(pose)
                    .to(new edu.wpi.first.math.geometry.Translation2d(5, 3), bias))
                    .get(0).getAsJsonObject());
                assertBias(expected, serializedSegments(pose, Composer.startAt(pose)
                    .to(new Pose2d(5, 3,
                        new edu.wpi.first.math.geometry.Rotation2d(0.5)), bias))
                    .get(0).getAsJsonObject());
                assertBias(expected, serializedSegments(pose, Composer.startAt(pose)
                    .to(wpiPose(5, 3, 0.5), bias)).get(0).getAsJsonObject());
            }
            assertEquals(Bias.toward(dir, reach),
                Bias.toward(dir, edu.wpi.first.units.Units.Meters.of(reach)));
            assertEquals(reach, Bias.toward(dir,
                edu.wpi.first.units.Units.Inches.of(reach / 0.0254)).reachM(), 1e-12);
        }
    }

    private static com.google.gson.JsonObject routeObject(Composer route) {
        return com.google.gson.JsonParser.parseString(route.build().routeJson())
            .getAsJsonObject();
    }

    private static void assertStartBias(com.google.gson.JsonArray expected,
            com.google.gson.JsonObject route) {
        assertTrue(route.has("startBias"), route.toString());
        var actual = route.getAsJsonArray("startBias");
        assertEquals(2, actual.size());
        assertEquals(expected.get(0).getAsDouble(), actual.get(0).getAsDouble(), 1e-12);
        assertEquals(expected.get(1).getAsDouble(), actual.get(1).getAsDouble(), 1e-12);
    }

    @Test
    void startBiasSerializesItsVectorInEveryForm() throws IOException {
        int named = 0;
        for (var element : biasFixture().getAsJsonArray("cases")) {
            var c = element.getAsJsonObject();
            double dir = c.get("directionRad").getAsDouble();
            double reach = c.get("reachM").getAsDouble();
            var expected = c.getAsJsonArray("bias");
            List<Bias> forms = List.of(
                Bias.toward(dir, reach),
                Bias.toward(new Rotation2d(dir), reach),
                Bias.toward(edu.wpi.first.units.Units.Degrees.of(Math.toDegrees(dir)), reach),
                Bias.toward(dir, edu.wpi.first.units.Units.Meters.of(reach)),
                Bias.toward(edu.wpi.first.units.Units.Degrees.of(Math.toDegrees(dir)),
                    edu.wpi.first.units.Units.Meters.of(reach)));
            for (Bias bias : forms) {
                assertStartBias(expected,
                    routeObject(Composer.startAt(wpiPose(2, 2, 0), bias).to(5, 3)));
                assertStartBias(expected,
                    routeObject(Composer.startAt(2, 2, new Rotation2d(0), bias).to(5, 3)));
                assertStartBias(expected, routeObject(Composer.named("StartBiasPose" + named)
                    .startAt(wpiPose(2, 2, 0), bias).to(5, 3)));
                assertStartBias(expected, routeObject(Composer.named("StartBiasXY" + named)
                    .startAt(2, 2, new Rotation2d(0), bias).to(5, 3)));
                assertStartBias(expected,
                    routeObject(Composer.startAt(2, 2, 0.0, bias).to(5, 3)));
                assertStartBias(expected, routeObject(Composer.named("StartBiasRad" + named)
                    .startAt(2, 2, 0.0, bias).to(5, 3)));
                named++;
            }
        }
        var plain = routeObject(Composer.startAt(wpiPose(2, 2, 0)).to(5, 3));
        assertTrue(plain.has("startPose"), plain.toString());
        assertFalse(plain.has("startBias"), plain.toString());
        assertFalse(routeObject(Composer.startAt(wpiPose(2, 2, 0)).to(5, 3, Bias.toward(0.5, 1.0)))
            .has("startBias"));
        assertThrows(NullPointerException.class,
            () -> Composer.startAt(wpiPose(2, 2, 0), (Bias) null));
        assertThrows(NullPointerException.class,
            () -> Composer.startAt(2, 2, new Rotation2d(0), (Bias) null));
        assertThrows(NullPointerException.class,
            () -> Composer.startAt(2, 2, 0.0, (Bias) null));
    }

    @Test
    void differentialStartBiasMustPointAlongTheStartHeading() throws IOException {
        Path tmp = Files.createTempFile("composer-tank-", ".toml");
        Files.writeString(tmp, SIMPLE_PACK);
        var side = new TankSideConfigs().motor(edu.wpi.first.math.system.plant.DCMotor.getKrakenX60Foc(1)).ratio(8.45).motorCount(2).wheelRadius(0.0762).statorCurrentLimit(60.0);
        Tempo.configureForTesting(
            new TempoConfig().withTank(new TankConfigs().left(side).right(side).topSpeed(5.5).trackWidth(0.6)).withMass(edu.wpi.first.units.Units.Kilograms.of(55)).withFootprint(RobotFootprint.circle(0.2)).withLimits(LimitsConfigs.of(TrajectoryConstraints.defaults())),
            tmp);
        String message = null;
        for (var element : com.google.gson.JsonParser.parseString(Files.readString(
                Path.of("../tests/fixtures/api/authoringRefusals.json"))).getAsJsonObject()
                .getAsJsonArray("cases")) {
            var c = element.getAsJsonObject();
            if (c.get("name").getAsString().equals("differential start bias off its heading")) {
                message = c.getAsJsonObject("messages").get("java").getAsString();
            }
        }
        assertNotNull(message);
        var off = Composer.startAt(wpiPose(1, 1, 0), Bias.toward(Math.PI / 2, 0.8)).to(4, 2);
        assertEquals(message, assertThrows(IllegalStateException.class, off::build).getMessage());
        var turned = Composer.startAt(1, 1, new Rotation2d(Math.PI / 2), Bias.toward(0.0, 0.8))
            .to(4, 2);
        assertEquals(message, assertThrows(IllegalStateException.class, turned::build).getMessage());
        assertStartBias(numbers(0.8, 0.0),
            routeObject(Composer.startAt(wpiPose(1, 1, 0), Bias.toward(0.0, 0.8)).to(4, 2)));
        assertDoesNotThrow(
            () -> Composer.startAt(wpiPose(1, 1, 0), Bias.toward(Math.PI, 0.8)).to(4, 2).build());
        assertDoesNotThrow(() -> Composer.startAt(1, 1, new Rotation2d(Math.PI / 2),
            Bias.toward(-Math.PI / 2, 0.8)).to(4, 2).build());
    }

    private static com.google.gson.JsonArray numbers(double... values) {
        var out = new com.google.gson.JsonArray();
        for (double value : values) out.add(value);
        return out;
    }

    @Test
    void biasRejectsTheFixtureInvalidEntriesWithItsMessages() throws IOException {
        var fixture = biasFixture();
        var errors = fixture.getAsJsonObject("errors");
        for (var element : fixture.getAsJsonArray("invalid")) {
            var c = element.getAsJsonObject();
            double dir = fixtureDouble(c.get("directionRad"));
            double reach = fixtureDouble(c.get("reachM"));
            String message = errors.get(c.get("error").getAsString()).getAsString();
            assertEquals(message, assertThrows(IllegalArgumentException.class,
                () -> Bias.toward(dir, reach)).getMessage());
            assertEquals(message, assertThrows(IllegalArgumentException.class,
                () -> Bias.toward(dir, edu.wpi.first.units.Units.Meters.of(reach))).getMessage());
        }
    }

    @Test
    void biasRouteSerializesPerLegAndKeepsTheHeading() throws IOException {
        var route = biasFixture().getAsJsonObject("route");
        var start = route.getAsJsonArray("startAt");
        var pose = new CorePose(start.get(0).getAsDouble(), start.get(1).getAsDouble(),
            start.get(2).getAsDouble());
        var composer = Composer.startAt(pose);
        var legs = route.getAsJsonArray("legs");
        for (var element : legs) {
            var leg = element.getAsJsonObject();
            var target = leg.getAsJsonArray("target");
            double x = target.get(0).getAsDouble();
            double y = target.get(1).getAsDouble();
            Bias bias = null;
            if (leg.has("bias")) {
                var b = leg.getAsJsonObject("bias");
                bias = Bias.toward(b.get("directionRad").getAsDouble(), b.get("reachM").getAsDouble());
            }
            if (leg.has("headingRad")) {
                composer.to(x, y, new edu.wpi.first.math.geometry.Rotation2d(
                    leg.get("headingRad").getAsDouble()), bias);
            } else if (bias != null) {
                composer.to(x, y, bias);
            } else {
                composer.to(x, y);
            }
        }
        var segments = serializedSegments(pose, composer);
        var expected = route.getAsJsonArray("expectedBias");
        for (int i = 0; i < legs.size(); i++) {
            var segment = segments.get(i).getAsJsonObject();
            if (expected.get(i).isJsonNull()) {
                assertFalse(segment.has("bias"), segment.toString());
            } else {
                assertBias(expected.get(i).getAsJsonArray(), segment);
            }
            var leg = legs.get(i).getAsJsonObject();
            if (leg.has("headingRad")) {
                var keyframes = segment.getAsJsonObject("rotation").getAsJsonArray("keyframes");
                assertEquals(1, keyframes.size());
                var keyframe = keyframes.get(0).getAsJsonArray();
                assertEquals(1.0, keyframe.get(0).getAsDouble());
                assertEquals(leg.get("headingRad").getAsDouble(), keyframe.get(1).getAsDouble(), 1e-12);
            }
        }
        assertThrows(NullPointerException.class,
            () -> Composer.startAt(pose).to(5, 3, (Bias) null));
    }

    @Test
    void buildsSingleSegmentAuto() {
        TempoAuto auto = Composer.startAt(wpiPose(1.0, 5.0, 0.0))
            .to(LOC_A)
            .build();

        assertEquals(1, auto.segmentCount());
        assertEquals(-1, auto.currentSegment(), "should not be started yet");
    }

    @Test
    void buildsMultiSegmentAuto() {
        TempoAuto auto = Composer.startAt(wpiPose(1.0, 5.0, 0.0))
            .to(LOC_A)
            .to(LOC_B)
            .to(LOC_C)
            .build();

        assertEquals(3, auto.segmentCount());
    }

    @Test
    void perSegmentReplanningIsStickyAndOverridable() {
        ReplanSettings looser = new ReplanSettings(true, 0.5, 0.1, 0.25, false, ReplanMode.REJOIN_PATH);
        TempoAuto auto = Composer.startAt(wpiPose(1.0, 5.0, 0.0))
            .to(LOC_A)               // seg 0: global (null)
            .to(LOC_B).replanning(ReplanSettings.defaults().disabled()) // seg 1: disabled, sticky
            .to(LOC_C)               // seg 2: still disabled (sticky)
            .to(LOC_A).replanning(looser)   // seg 3: looser, sticky
            .to(LOC_B).replanning((ReplanSettings) null)     // seg 4: back to global (null)
            .build();

        var segs = auto.segmentsView();
        assertNull(segs.get(0).replanSettings(), "seg 0 should use global (null)");
        assertNotNull(segs.get(1).replanSettings());
        assertFalse(segs.get(1).replanSettings().enabled(), "noReplanning() disables");
        assertFalse(segs.get(2).replanSettings().enabled(), "replan override is sticky");
        assertEquals(looser, segs.get(3).replanSettings());
        assertNull(segs.get(4).replanSettings(), "replanning(null) restores global");
    }

    @Test
    void requiresStartPose() {
        Composer c = new Composer().to(LOC_A);
        assertThrows(IllegalStateException.class, c::build);
    }

    @Test
    void requiresAtLeastOneSegment() {
        Composer c = Composer.startAt(wpiPose(1.0, 5.0, 0.0));
        assertThrows(IllegalStateException.class, c::build);
    }

    @Test
    void poseTargetEncodesHeading() {
        // .to(CorePose) sets the segment's heading to FixedHeading(pose.headingRad()).
        TempoAuto auto = Composer.startAt(wpiPose(1.0, 5.0, 0.0))
            .to(wpiPose(5.0, 5.0, Math.PI / 2))
            .build();
        assertEquals(1, auto.segmentCount());
    }

    @Test
    void originAllianceDefaultsToBlue() {
        TempoAuto auto = Composer.startAt(wpiPose(1.0, 5.0, 0.0))
            .to(LOC_A)
            .build();
        assertEquals(Alliance.BLUE, auto.alliance());
    }

    @Test
    void originAllianceCanBeSet() {
        TempoAuto auto = Composer.startAt(wpiPose(1.0, 5.0, 0.0))
            .originAlliance(Alliance.RED)
            .to(LOC_A)
            .build();
        assertEquals(Alliance.RED, auto.alliance());
    }

    @Test
    void mirroringIsAlwaysOnForBlueOrigin() {
        // DS returns BLUE (default fallback when no DS), origin is BLUE -> no flip.
        TempoAuto auto = Composer.startAt(wpiPose(1.0, 5.0, 0.0))
            .originAlliance(Alliance.BLUE)
            .to(LOC_A)
            .build();
        auto.tick(new CorePose(1.0, 5.0, 0.0), 0.0);
        assertFalse(auto.isFlipped(), "BLUE origin with BLUE runtime should not flip");
    }

    @Test
    void neutralOriginNeverFlips() {
        TempoAuto auto = Composer.startAt(wpiPose(1.0, 5.0, 0.0))
            .originAlliance(Alliance.NEUTRAL)
            .to(LOC_A)
            .build();
        auto.tick(new CorePose(1.0, 5.0, 0.0), 0.0);
        assertFalse(auto.isFlipped(), "NEUTRAL origin should never flip");
    }

    @Test
    void flipStateResolvedOnceNotPerTick() {
        // Flip state is resolved on the first tick and must not change on subsequent ticks.
        TempoAuto auto = Composer.startAt(wpiPose(1.0, 5.0, 0.0))
            .originAlliance(Alliance.BLUE)
            .to(LOC_A)
            .build();

        CorePose p = new CorePose(1.0, 5.0, 0.0);
        auto.tick(p, 0.0);
        boolean flippedOnFirstTick = auto.isFlipped();
        for (int i = 1; i < 5; i++) {
            auto.tick(p, i * 0.02);
        }
        assertEquals(flippedOnFirstTick, auto.isFlipped(),
            "flip state must be stable across ticks");
    }

    @Test
    void timeoutValidationRejectsZeroAndNegative() {
        assertThrows(IllegalArgumentException.class,
            () -> new Composer().to(LOC_A).giveUpAfter(Seconds.of(0.0)));
        assertThrows(IllegalArgumentException.class,
            () -> new Composer().to(LOC_B).giveUpAfter(Seconds.of(-1.0)));
    }

    // Junction validation

    @Test
    void smoothJunctionRejectsBadFraction() {
        assertThrows(IllegalArgumentException.class, () -> Junction.smooth(0.0));
        assertThrows(IllegalArgumentException.class, () -> Junction.smooth(-0.5));
        assertThrows(IllegalArgumentException.class, () -> Junction.smooth(1.5));
        assertThrows(IllegalArgumentException.class, () -> Junction.smooth(Double.NaN));
    }

    @Test
    void explicitSmoothJunctionIsSeventy() {
        assertInstanceOf(Junction.Smooth.class, Junction.SMOOTH);
        assertEquals(0.7, ((Junction.Smooth) Junction.SMOOTH).velocityFraction());
    }

    @Test
    void waitJunctionRejectsNegativeDuration() {
        assertThrows(IllegalArgumentException.class, () -> Junction.wait(-0.1));
        assertThrows(IllegalArgumentException.class, () -> Junction.wait(Double.NaN));
    }

    @Test
    void waitZeroIsAllowed() {
        // a 0-second wait is accepted, and behaves as a Stop.
        Junction.Wait w = (Junction.Wait) Junction.wait(0.0);
        assertEquals(0.0, w.durationS());
    }

    // Wire-format preset vocabulary

    @Test
    void speedLevelsAreOrderedFastestFirst() {
        // the names have to mean what they say: an author picking HALF over
        // CAREFUL is asking to go slower, and nothing else in the library
        // enforces that the fractions run in the order the words imply.
        // Speed is where the levels live.
        assertEquals(List.of(Speed.FULL, Speed.CAREFUL, Speed.HALF, Speed.CRAWL), List.of(Speed.values()));
        assertTrue(Speed.FULL.constraints().maxVelocityMps()
                 > Speed.CAREFUL.constraints().maxVelocityMps());
        assertTrue(Speed.CAREFUL.constraints().maxVelocityMps()
                 > Speed.HALF.constraints().maxVelocityMps());
        assertTrue(Speed.HALF.constraints().maxVelocityMps()
                 > Speed.CRAWL.constraints().maxVelocityMps());
    }
}
