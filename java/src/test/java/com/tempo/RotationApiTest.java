package com.tempo;

import com.tempo.config.LimitsConfigs;
import com.tempo.config.TankConfigs;
import com.tempo.config.TankSideConfigs;
import com.tempo.config.TestConfigs;
import static com.tempo.TestPoses.wpiPose;

import com.tempo.internal.CorePose;
import edu.wpi.first.math.geometry.Pose2d;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.DegreesPerSecond;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.Seconds;
import static org.junit.jupiter.api.Assertions.assertDoesNotThrow;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.google.gson.JsonArray;
import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import com.tempo.internal.Point2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.system.plant.DCMotor;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import java.util.function.Consumer;
import java.util.function.Supplier;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.function.Executable;

/**
 * the public rotation API: {@code rotationTarget} and the {@code aimTarget} family.
 * Error text matches tests/fixtures/api/rotationMessages.json, which the Python and
 * C++ bindings read as well; each form's aim JSON is the wire shape the core parses.
 */
class RotationApiTest {

    private static final Path MESSAGES = Path.of("../tests/fixtures/api/rotationMessages.json");
    private static final Path TANK_PACK = Path.of("../tests/fixtures/planning/fields/rebuilt2026Legacy.toml");

    private static final String PACK = """
        [meta]
        name = "RotationApi"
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

        [[field.zones]]
        id = "event"
        type = "rectangle"
        minM = [6.0, 4.0]
        maxM = [8.0, 6.0]
        alliance = "neutral"
        """;

    private static final Supplier<Translation2d> POINT_SUPPLIER = () -> new Translation2d(3, 4);
    private static final HeadingSupplier HEADING_SUPPLIER = () -> Rotation2d.fromDegrees(30);

    @AfterEach
    void cleanup() {
        Tempo.resetForTesting();
    }

    private static void configure() throws IOException {
        Path pack = Files.createTempFile("rotation-api-test-", ".toml");
        Files.writeString(pack, PACK);
        Tempo.configureForTesting(TestConfigs.exact(
            ReplanSettings.defaults(),
            TrajectoryConstraints.defaults(),
            FollowerGains.defaults(),
            RobotFootprint.circle(0.46)), pack);
    }

    private static TankSideConfigs tankSide() {
        return new TankSideConfigs().motor(DCMotor.getKrakenX60Foc(1)).ratio(8.0).motorCount(2).wheelRadius(0.0762).statorCurrentLimit(60.0);
    }

    private static void configureTank() {
        Tempo.resetForTesting();
        Tempo.configureForTesting(
            new TempoConfig().withTank(new TankConfigs().left(tankSide()).right(tankSide()).topSpeed(5.5).trackWidth(0.62)).withMass(edu.wpi.first.units.Units.Kilograms.of(54.0)).withFootprint(RobotFootprint.square(0.78)).withLimits(LimitsConfigs.of(TrajectoryConstraints.defaults())),
            TANK_PACK);
    }

    private static JsonObject messages() throws IOException {
        return JsonParser.parseString(Files.readString(MESSAGES)).getAsJsonObject();
    }

    private static String message(String section, String key) throws IOException {
        return messages().getAsJsonObject(section).getAsJsonObject(key).get("message").getAsString();
    }

    /** the fixture text up to its {value} placeholder. */
    private static String prefix(String key) throws IOException {
        String text = message("authoring", key);
        return text.substring(0, text.indexOf("{value}"));
    }

    private static void assertRefused(String key, Executable call) throws IOException {
        IllegalArgumentException e = assertThrows(IllegalArgumentException.class, call);
        assertTrue(e.getMessage().startsWith(prefix(key)),
            "expected the " + key + " text, got: " + e.getMessage());
    }

    private static Composer leg() {
        return Composer.startAt(wpiPose(1.0, 5.0, 0.0)).to(5.0, 5.0);
    }

    // rotationTarget validation

    @Test
    void rotationTargetRefusesAPositionOffTheLeg() throws IOException {
        configure();
        for (double bad : new double[] {-0.01, 1.01, Double.NaN, Double.POSITIVE_INFINITY}) {
            assertRefused("targetPosition", () -> leg().rotationTarget(bad, 1.0));
            assertRefused("targetPosition", () -> leg().rotationTarget(bad, Rotation2d.fromDegrees(10)));
            assertRefused("targetPosition", () -> leg().rotationTarget(bad, Degrees.of(10)));
        }
        assertDoesNotThrow(() -> leg().rotationTarget(0.0, 1.0).rotationTarget(1.0, 1.0));
    }

    @Test
    void rotationTargetRefusesANonFiniteHeading() throws IOException {
        configure();
        for (double bad : new double[] {Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY}) {
            assertRefused("targetHeading", () -> leg().rotationTarget(0.5, bad));
            assertRefused("targetHeading", () -> leg().rotationTarget(0.5, edu.wpi.first.units.Units.Radians.of(bad)));
            assertRefused("targetHeading", () -> leg().rotationTarget(0.5, bad, 2.0));
        }
    }

    @Test
    void rotationTargetRefusesATurnRateThatIsNotPositiveAndFinite() throws IOException {
        configure();
        for (double bad : new double[] {0.0, -1.0, Double.NaN, Double.POSITIVE_INFINITY}) {
            assertRefused("turnRate", () -> leg().rotationTarget(0.5, 1.0, bad));
            assertRefused("turnRate", () -> leg().rotationTarget(0.5, 1.0, RadiansPerSecond.of(bad)));
            assertRefused("turnRate",
                () -> leg().rotationTarget(0.5, Rotation2d.fromDegrees(10), DegreesPerSecond.of(bad)));
            assertRefused("turnRate", () -> leg().rotationTarget(0.5, Degrees.of(10), bad));
        }
    }

    // aimTarget forms and their wire shape

    private record Form(String name, Consumer<Composer> author, String json) { }

    private static Form form(String name, Consumer<Composer> author, String json) {
        return new Form(name, author, json);
    }

    private static List<Form> forms() {
        return List.of(
            form("translation whole", c -> c.aimTarget(new Translation2d(3, 4)),
                "{\"kind\":\"TOWARD_POINT\",\"x\":3.0,\"y\":4.0,\"atFraction\":0.0}"),
            form("translation whole rate", c -> c.aimTarget(new Translation2d(3, 4), 2.0),
                "{\"kind\":\"TOWARD_POINT\",\"x\":3.0,\"y\":4.0,\"atFraction\":0.0,\"turnRateRadS\":2.0}"),
            form("translation whole typedRate", c -> c.aimTarget(new Translation2d(3, 4), RadiansPerSecond.of(2.0)),
                "{\"kind\":\"TOWARD_POINT\",\"x\":3.0,\"y\":4.0,\"atFraction\":0.0,\"turnRateRadS\":2.0}"),
            form("translation at", c -> c.aimTarget(0.25, new Translation2d(3, 4)),
                "{\"kind\":\"TOWARD_POINT\",\"x\":3.0,\"y\":4.0,\"atFraction\":0.25}"),
            form("translation at rate", c -> c.aimTarget(0.25, new Translation2d(3, 4), 2.0),
                "{\"kind\":\"TOWARD_POINT\",\"x\":3.0,\"y\":4.0,\"atFraction\":0.25,\"turnRateRadS\":2.0}"),
            form("translation at typedRate", c -> c.aimTarget(0.25, new Translation2d(3, 4), RadiansPerSecond.of(2.0)),
                "{\"kind\":\"TOWARD_POINT\",\"x\":3.0,\"y\":4.0,\"atFraction\":0.25,\"turnRateRadS\":2.0}"),
            form("translation window", c -> c.aimTarget(0.2, 0.6, new Translation2d(3, 4)),
                "{\"kind\":\"TOWARD_POINT\",\"x\":3.0,\"y\":4.0,\"atFraction\":0.2,\"untilFraction\":0.6}"),
            form("translation window rate", c -> c.aimTarget(0.2, 0.6, new Translation2d(3, 4), 2.0),
                "{\"kind\":\"TOWARD_POINT\",\"x\":3.0,\"y\":4.0,\"atFraction\":0.2,\"untilFraction\":0.6,\"turnRateRadS\":2.0}"),
            form("translation window typedRate", c -> c.aimTarget(0.2, 0.6, new Translation2d(3, 4), RadiansPerSecond.of(2.0)),
                "{\"kind\":\"TOWARD_POINT\",\"x\":3.0,\"y\":4.0,\"atFraction\":0.2,\"untilFraction\":0.6,\"turnRateRadS\":2.0}"),
            form("translation windowToEnd", c -> c.aimTarget(0.2, 1.0, new Translation2d(3, 4)),
                "{\"kind\":\"TOWARD_POINT\",\"x\":3.0,\"y\":4.0,\"atFraction\":0.2}"),
            form("translation windowToEnd rate", c -> c.aimTarget(0.2, 1.0, new Translation2d(3, 4), 2.0),
                "{\"kind\":\"TOWARD_POINT\",\"x\":3.0,\"y\":4.0,\"atFraction\":0.2,\"turnRateRadS\":2.0}"),
            form("translation windowToEnd typedRate", c -> c.aimTarget(0.2, 1.0, new Translation2d(3, 4), RadiansPerSecond.of(2.0)),
                "{\"kind\":\"TOWARD_POINT\",\"x\":3.0,\"y\":4.0,\"atFraction\":0.2,\"turnRateRadS\":2.0}"),
            form("translation condition", c -> c.aimTarget(Condition.entered("event"), new Translation2d(3, 4)),
                "{\"kind\":\"TOWARD_POINT\",\"x\":3.0,\"y\":4.0,\"conditionKind\":\"ENTERED\",\"conditionName\":\"event\"}"),
            form("translation condition rate", c -> c.aimTarget(Condition.entered("event"), new Translation2d(3, 4), 2.0),
                "{\"kind\":\"TOWARD_POINT\",\"x\":3.0,\"y\":4.0,\"conditionKind\":\"ENTERED\",\"conditionName\":\"event\",\"turnRateRadS\":2.0}"),
            form("translation condition typedRate", c -> c.aimTarget(Condition.entered("event"), new Translation2d(3, 4), RadiansPerSecond.of(2.0)),
                "{\"kind\":\"TOWARD_POINT\",\"x\":3.0,\"y\":4.0,\"conditionKind\":\"ENTERED\",\"conditionName\":\"event\",\"turnRateRadS\":2.0}"),
            form("wpilibPose whole", c -> c.aimTarget(wpiPose(3, 4, 0.5)),
                "{\"kind\":\"TOWARD_POINT\",\"x\":3.0,\"y\":4.0,\"atFraction\":0.0}"),
            form("wpilibPose whole rate", c -> c.aimTarget(wpiPose(3, 4, 0.5), 2.0),
                "{\"kind\":\"TOWARD_POINT\",\"x\":3.0,\"y\":4.0,\"atFraction\":0.0,\"turnRateRadS\":2.0}"),
            form("wpilibPose whole typedRate", c -> c.aimTarget(wpiPose(3, 4, 0.5), RadiansPerSecond.of(2.0)),
                "{\"kind\":\"TOWARD_POINT\",\"x\":3.0,\"y\":4.0,\"atFraction\":0.0,\"turnRateRadS\":2.0}"),
            form("wpilibPose at", c -> c.aimTarget(0.25, wpiPose(3, 4, 0.5)),
                "{\"kind\":\"TOWARD_POINT\",\"x\":3.0,\"y\":4.0,\"atFraction\":0.25}"),
            form("wpilibPose at rate", c -> c.aimTarget(0.25, wpiPose(3, 4, 0.5), 2.0),
                "{\"kind\":\"TOWARD_POINT\",\"x\":3.0,\"y\":4.0,\"atFraction\":0.25,\"turnRateRadS\":2.0}"),
            form("wpilibPose at typedRate", c -> c.aimTarget(0.25, wpiPose(3, 4, 0.5), RadiansPerSecond.of(2.0)),
                "{\"kind\":\"TOWARD_POINT\",\"x\":3.0,\"y\":4.0,\"atFraction\":0.25,\"turnRateRadS\":2.0}"),
            form("wpilibPose window", c -> c.aimTarget(0.2, 0.6, wpiPose(3, 4, 0.5)),
                "{\"kind\":\"TOWARD_POINT\",\"x\":3.0,\"y\":4.0,\"atFraction\":0.2,\"untilFraction\":0.6}"),
            form("wpilibPose window rate", c -> c.aimTarget(0.2, 0.6, wpiPose(3, 4, 0.5), 2.0),
                "{\"kind\":\"TOWARD_POINT\",\"x\":3.0,\"y\":4.0,\"atFraction\":0.2,\"untilFraction\":0.6,\"turnRateRadS\":2.0}"),
            form("wpilibPose window typedRate", c -> c.aimTarget(0.2, 0.6, wpiPose(3, 4, 0.5), RadiansPerSecond.of(2.0)),
                "{\"kind\":\"TOWARD_POINT\",\"x\":3.0,\"y\":4.0,\"atFraction\":0.2,\"untilFraction\":0.6,\"turnRateRadS\":2.0}"),
            form("wpilibPose windowToEnd", c -> c.aimTarget(0.2, 1.0, wpiPose(3, 4, 0.5)),
                "{\"kind\":\"TOWARD_POINT\",\"x\":3.0,\"y\":4.0,\"atFraction\":0.2}"),
            form("wpilibPose windowToEnd rate", c -> c.aimTarget(0.2, 1.0, wpiPose(3, 4, 0.5), 2.0),
                "{\"kind\":\"TOWARD_POINT\",\"x\":3.0,\"y\":4.0,\"atFraction\":0.2,\"turnRateRadS\":2.0}"),
            form("wpilibPose windowToEnd typedRate", c -> c.aimTarget(0.2, 1.0, wpiPose(3, 4, 0.5), RadiansPerSecond.of(2.0)),
                "{\"kind\":\"TOWARD_POINT\",\"x\":3.0,\"y\":4.0,\"atFraction\":0.2,\"turnRateRadS\":2.0}"),
            form("wpilibPose condition", c -> c.aimTarget(Condition.entered("event"), wpiPose(3, 4, 0.5)),
                "{\"kind\":\"TOWARD_POINT\",\"x\":3.0,\"y\":4.0,\"conditionKind\":\"ENTERED\",\"conditionName\":\"event\"}"),
            form("wpilibPose condition rate", c -> c.aimTarget(Condition.entered("event"), wpiPose(3, 4, 0.5), 2.0),
                "{\"kind\":\"TOWARD_POINT\",\"x\":3.0,\"y\":4.0,\"conditionKind\":\"ENTERED\",\"conditionName\":\"event\",\"turnRateRadS\":2.0}"),
            form("wpilibPose condition typedRate", c -> c.aimTarget(Condition.entered("event"), wpiPose(3, 4, 0.5), RadiansPerSecond.of(2.0)),
                "{\"kind\":\"TOWARD_POINT\",\"x\":3.0,\"y\":4.0,\"conditionKind\":\"ENTERED\",\"conditionName\":\"event\",\"turnRateRadS\":2.0}"),
            form("pointSupplier whole", c -> c.aimTarget(POINT_SUPPLIER),
                "{\"kind\":\"TOWARD_SUPPLIER\",\"atFraction\":0.0}"),
            form("pointSupplier whole rate", c -> c.aimTarget(POINT_SUPPLIER, 2.0),
                "{\"kind\":\"TOWARD_SUPPLIER\",\"atFraction\":0.0,\"turnRateRadS\":2.0}"),
            form("pointSupplier whole typedRate", c -> c.aimTarget(POINT_SUPPLIER, RadiansPerSecond.of(2.0)),
                "{\"kind\":\"TOWARD_SUPPLIER\",\"atFraction\":0.0,\"turnRateRadS\":2.0}"),
            form("pointSupplier at", c -> c.aimTarget(0.25, POINT_SUPPLIER),
                "{\"kind\":\"TOWARD_SUPPLIER\",\"atFraction\":0.25}"),
            form("pointSupplier at rate", c -> c.aimTarget(0.25, POINT_SUPPLIER, 2.0),
                "{\"kind\":\"TOWARD_SUPPLIER\",\"atFraction\":0.25,\"turnRateRadS\":2.0}"),
            form("pointSupplier at typedRate", c -> c.aimTarget(0.25, POINT_SUPPLIER, RadiansPerSecond.of(2.0)),
                "{\"kind\":\"TOWARD_SUPPLIER\",\"atFraction\":0.25,\"turnRateRadS\":2.0}"),
            form("pointSupplier window", c -> c.aimTarget(0.2, 0.6, POINT_SUPPLIER),
                "{\"kind\":\"TOWARD_SUPPLIER\",\"atFraction\":0.2,\"untilFraction\":0.6}"),
            form("pointSupplier window rate", c -> c.aimTarget(0.2, 0.6, POINT_SUPPLIER, 2.0),
                "{\"kind\":\"TOWARD_SUPPLIER\",\"atFraction\":0.2,\"untilFraction\":0.6,\"turnRateRadS\":2.0}"),
            form("pointSupplier window typedRate", c -> c.aimTarget(0.2, 0.6, POINT_SUPPLIER, RadiansPerSecond.of(2.0)),
                "{\"kind\":\"TOWARD_SUPPLIER\",\"atFraction\":0.2,\"untilFraction\":0.6,\"turnRateRadS\":2.0}"),
            form("pointSupplier windowToEnd", c -> c.aimTarget(0.2, 1.0, POINT_SUPPLIER),
                "{\"kind\":\"TOWARD_SUPPLIER\",\"atFraction\":0.2}"),
            form("pointSupplier windowToEnd rate", c -> c.aimTarget(0.2, 1.0, POINT_SUPPLIER, 2.0),
                "{\"kind\":\"TOWARD_SUPPLIER\",\"atFraction\":0.2,\"turnRateRadS\":2.0}"),
            form("pointSupplier windowToEnd typedRate", c -> c.aimTarget(0.2, 1.0, POINT_SUPPLIER, RadiansPerSecond.of(2.0)),
                "{\"kind\":\"TOWARD_SUPPLIER\",\"atFraction\":0.2,\"turnRateRadS\":2.0}"),
            form("pointSupplier condition", c -> c.aimTarget(Condition.entered("event"), POINT_SUPPLIER),
                "{\"kind\":\"TOWARD_SUPPLIER\",\"conditionKind\":\"ENTERED\",\"conditionName\":\"event\"}"),
            form("pointSupplier condition rate", c -> c.aimTarget(Condition.entered("event"), POINT_SUPPLIER, 2.0),
                "{\"kind\":\"TOWARD_SUPPLIER\",\"conditionKind\":\"ENTERED\",\"conditionName\":\"event\",\"turnRateRadS\":2.0}"),
            form("pointSupplier condition typedRate", c -> c.aimTarget(Condition.entered("event"), POINT_SUPPLIER, RadiansPerSecond.of(2.0)),
                "{\"kind\":\"TOWARD_SUPPLIER\",\"conditionKind\":\"ENTERED\",\"conditionName\":\"event\",\"turnRateRadS\":2.0}"),
            form("headingSupplier whole", c -> c.aimTarget(HEADING_SUPPLIER),
                "{\"kind\":\"SUPPLIED_HEADING\",\"atFraction\":0.0}"),
            form("headingSupplier whole rate", c -> c.aimTarget(HEADING_SUPPLIER, 2.0),
                "{\"kind\":\"SUPPLIED_HEADING\",\"atFraction\":0.0,\"turnRateRadS\":2.0}"),
            form("headingSupplier whole typedRate", c -> c.aimTarget(HEADING_SUPPLIER, RadiansPerSecond.of(2.0)),
                "{\"kind\":\"SUPPLIED_HEADING\",\"atFraction\":0.0,\"turnRateRadS\":2.0}"),
            form("headingSupplier at", c -> c.aimTarget(0.25, HEADING_SUPPLIER),
                "{\"kind\":\"SUPPLIED_HEADING\",\"atFraction\":0.25}"),
            form("headingSupplier at rate", c -> c.aimTarget(0.25, HEADING_SUPPLIER, 2.0),
                "{\"kind\":\"SUPPLIED_HEADING\",\"atFraction\":0.25,\"turnRateRadS\":2.0}"),
            form("headingSupplier at typedRate", c -> c.aimTarget(0.25, HEADING_SUPPLIER, RadiansPerSecond.of(2.0)),
                "{\"kind\":\"SUPPLIED_HEADING\",\"atFraction\":0.25,\"turnRateRadS\":2.0}"),
            form("headingSupplier window", c -> c.aimTarget(0.2, 0.6, HEADING_SUPPLIER),
                "{\"kind\":\"SUPPLIED_HEADING\",\"atFraction\":0.2,\"untilFraction\":0.6}"),
            form("headingSupplier window rate", c -> c.aimTarget(0.2, 0.6, HEADING_SUPPLIER, 2.0),
                "{\"kind\":\"SUPPLIED_HEADING\",\"atFraction\":0.2,\"untilFraction\":0.6,\"turnRateRadS\":2.0}"),
            form("headingSupplier window typedRate", c -> c.aimTarget(0.2, 0.6, HEADING_SUPPLIER, RadiansPerSecond.of(2.0)),
                "{\"kind\":\"SUPPLIED_HEADING\",\"atFraction\":0.2,\"untilFraction\":0.6,\"turnRateRadS\":2.0}"),
            form("headingSupplier windowToEnd", c -> c.aimTarget(0.2, 1.0, HEADING_SUPPLIER),
                "{\"kind\":\"SUPPLIED_HEADING\",\"atFraction\":0.2}"),
            form("headingSupplier windowToEnd rate", c -> c.aimTarget(0.2, 1.0, HEADING_SUPPLIER, 2.0),
                "{\"kind\":\"SUPPLIED_HEADING\",\"atFraction\":0.2,\"turnRateRadS\":2.0}"),
            form("headingSupplier windowToEnd typedRate", c -> c.aimTarget(0.2, 1.0, HEADING_SUPPLIER, RadiansPerSecond.of(2.0)),
                "{\"kind\":\"SUPPLIED_HEADING\",\"atFraction\":0.2,\"turnRateRadS\":2.0}"),
            form("headingSupplier condition", c -> c.aimTarget(Condition.entered("event"), HEADING_SUPPLIER),
                "{\"kind\":\"SUPPLIED_HEADING\",\"conditionKind\":\"ENTERED\",\"conditionName\":\"event\"}"),
            form("headingSupplier condition rate", c -> c.aimTarget(Condition.entered("event"), HEADING_SUPPLIER, 2.0),
                "{\"kind\":\"SUPPLIED_HEADING\",\"conditionKind\":\"ENTERED\",\"conditionName\":\"event\",\"turnRateRadS\":2.0}"),
            form("headingSupplier condition typedRate", c -> c.aimTarget(Condition.entered("event"), HEADING_SUPPLIER, RadiansPerSecond.of(2.0)),
                "{\"kind\":\"SUPPLIED_HEADING\",\"conditionKind\":\"ENTERED\",\"conditionName\":\"event\",\"turnRateRadS\":2.0}")

        );
    }

    private static JsonArray serializedAims(Composer route) {
        TempoAuto auto = route.build();
        String json = RouteSerializer.serialize(auto.coordination().authoredStartPose(), Alliance.BLUE,
            auto.segmentsView(), 0, List.of(), 0);
        return JsonParser.parseString(json).getAsJsonObject()
            .getAsJsonArray("segments").get(0).getAsJsonObject().getAsJsonArray("aims");
    }

    @Test
    void everyAimTargetFormSerializesItsAim() throws IOException {
        configure();
        for (Form form : forms()) {
            Composer route = leg();
            form.author().accept(route);
            JsonArray aims = serializedAims(route);
            assertEquals(1, aims.size(), form.name());
            assertEquals(JsonParser.parseString(form.json()), aims.get(0), form.name());
        }
    }

    @Test
    void aWindowEndingAtTheLegsEndCarriesNoUntilFraction() throws IOException {
        configure();
        JsonObject toEnd = serializedAims(leg().aimTarget(0.3, 1.0, new Translation2d(3, 4)))
            .get(0).getAsJsonObject();
        assertFalse(toEnd.has("untilFraction"), toEnd.toString());
        JsonObject window = serializedAims(leg().aimTarget(0.3, 0.7, new Translation2d(3, 4)))
            .get(0).getAsJsonObject();
        assertEquals(0.7, window.get("untilFraction").getAsDouble());
    }

    @Test
    void lambdasPickTheirOverloadByReturnType() throws IOException {
        configure();
        Composer point = leg().aimTarget(() -> new Translation2d(1, 2));
        Composer heading = leg().aimTarget(() -> Rotation2d.fromDegrees(30));
        Composer windowed = leg().aimTarget(0.1, 0.9, () -> Rotation2d.fromDegrees(30), 3.0);
        assertEquals("TOWARD_SUPPLIER",
            serializedAims(point).get(0).getAsJsonObject().get("kind").getAsString());
        assertEquals("SUPPLIED_HEADING",
            serializedAims(heading).get(0).getAsJsonObject().get("kind").getAsString());
        assertEquals("SUPPLIED_HEADING",
            serializedAims(windowed).get(0).getAsJsonObject().get("kind").getAsString());
    }

    @Test
    void anExistingHeadingSupplierPassesAsAMethodReference() throws IOException {
        configure();
        Supplier<Rotation2d> solver = () -> Rotation2d.fromDegrees(30);
        Composer route = leg().aimTarget(solver::get);
        JsonObject aim = serializedAims(route).get(0).getAsJsonObject();
        assertEquals("SUPPLIED_HEADING", aim.get("kind").getAsString());
    }

    @Test
    void validationNamesThePositionThenTheHeadingThenTheRate() throws IOException {
        configure();
        Translation2d hub = new Translation2d(3, 4);
        assertRefused("targetPosition",
            () -> leg().rotationTarget(1.5, Double.NaN, RadiansPerSecond.of(-1.0)));
        assertRefused("targetPosition", () -> leg().rotationTarget(1.5, Double.NaN, -1.0));
        assertRefused("targetHeading",
            () -> leg().rotationTarget(0.5, Double.NaN, RadiansPerSecond.of(-1.0)));
        assertRefused("targetHeading",
            () -> leg().rotationTarget(0.5, Degrees.of(Double.NaN), -1.0));
        assertRefused("aimPosition", () -> leg().aimTarget(1.5, hub, RadiansPerSecond.of(-1.0)));
        assertRefused("aimPosition", () -> leg().aimTarget(-0.5, 0.5, HEADING_SUPPLIER, -1.0));
        IllegalArgumentException window = assertThrows(IllegalArgumentException.class,
            () -> leg().aimTarget(0.6, 0.2, hub, RadiansPerSecond.of(-1.0)));
        assertEquals(message("authoring", "aimWindow").replace("{from}", "0.6").replace("{to}", "0.2"),
            window.getMessage());
        IllegalArgumentException condition = assertThrows(IllegalArgumentException.class,
            () -> leg().aimTarget(Condition.progress(0.5), hub, -1.0));
        assertEquals(message("authoring", "aimCondition").replace("{kind}", "progress"),
            condition.getMessage());
    }

    @Test
    void aBadPositionIsNamedBeforeANullHeadingOrPoint() throws IOException {
        configure();
        assertRefused("targetPosition", () -> leg().rotationTarget(1.5, (Rotation2d) null));
        assertRefused("targetPosition",
            () -> leg().rotationTarget(1.5, (edu.wpi.first.units.measure.Angle) null, 2.0));
        assertRefused("aimPosition", () -> leg().aimTarget(1.5, (Translation2d) null));
        assertRefused("aimPosition", () -> leg().aimTarget(0.2, 1.5, (HeadingSupplier) null));
        assertRefused("aimPosition", () -> leg().aimTarget(-0.1, (Pose2d) null, 2.0));
        IllegalArgumentException window = assertThrows(IllegalArgumentException.class,
            () -> leg().aimTarget(0.6, 0.2, (Supplier<Translation2d>) null));
        assertTrue(window.getMessage().startsWith("[Tempo] an aim target's window"), window.getMessage());
        assertThrows(NullPointerException.class, () -> leg().aimTarget(0.5, (Translation2d) null));
        assertThrows(NullPointerException.class, () -> leg().rotationTarget(0.5, (Rotation2d) null));
    }

    @Test
    void aReplannersAimsTurnNoFasterThanTheLegsAngularLimit() throws Exception {
        configure();
        // the robot sets no limit; the leg's constraints cap angular velocity at 1 rad/s.
        TempoConfig config = TestConfigs.exact(
            ReplanSettings.defaults(),
            new TrajectoryConstraints(4.0, 3.0, 5.0, 0.0, 0.0, 0.0, 1.0, 0.0),
            FollowerGains.defaults(),
            RobotFootprint.circle(0.46));
        List<Aim> aims = List.of(Aim.heading(() -> Rotation2d.fromDegrees(90)).from(0.0));
        try (Replanner replanner = Replanner.build(
                Tempo.pack(), config, Alliance.NEUTRAL,
                com.tempo.internal.HeadingSpec.hold(0.0), new CorePose(2.0, 2.0, 0.0),
                new Point2d(8.0, 2.0), 0.0,
                Tempo.pack().defaultAvoidMask(), List.of(), List.of(),
                List.of(), null, Control.standard(), CurveStyle.SMOOTH,
                List.of(), aims, null)) {
            java.lang.reflect.Field field = Replanner.class.getDeclaredField("reactiveEval");
            field.setAccessible(true);
            AimEvaluator evaluator = (AimEvaluator) field.get(replanner);
            evaluator.plannedFrom(nowS -> 0.0);
            CorePose pose = new CorePose(2.0, 2.0, 0.0);
            assertEquals(0.0, evaluator.overrideRad(pose, 0.0), 1e-12);
            assertEquals(0.5, evaluator.overrideRad(pose, 0.5), 1e-12, "1 rad/s for 0.5 s");
        }
    }

    @Test
    void aimTargetRefusesAPositionOffTheLeg() throws IOException {
        configure();
        Translation2d hub = new Translation2d(3, 4);
        for (double bad : new double[] {-0.01, 1.01, Double.NaN}) {
            assertRefused("aimPosition", () -> leg().aimTarget(bad, hub));
            assertRefused("aimPosition", () -> leg().aimTarget(bad, 0.9, hub));
            assertRefused("aimPosition", () -> leg().aimTarget(0.1, bad, hub));
            assertRefused("aimPosition", () -> leg().aimTarget(bad, HEADING_SUPPLIER, 2.0));
        }
    }

    @Test
    void aimTargetRefusesAWindowThatDoesNotStartBeforeItEnds() throws IOException {
        configure();
        String text = message("authoring", "aimWindow");
        Translation2d hub = new Translation2d(3, 4);
        double[][] windows = {{0.6, 0.2}, {0.5, 0.5}, {1.0, 1.0}};
        for (double[] w : windows) {
            IllegalArgumentException e = assertThrows(IllegalArgumentException.class,
                () -> leg().aimTarget(w[0], w[1], hub));
            assertEquals(text.replace("{from}", Double.toString(w[0]))
                .replace("{to}", Double.toString(w[1])), e.getMessage());
        }
    }

    @Test
    void aimTargetRefusesATurnRateThatIsNotPositiveAndFinite() throws IOException {
        configure();
        Translation2d hub = new Translation2d(3, 4);
        for (double bad : new double[] {0.0, -1.0, Double.NaN, Double.POSITIVE_INFINITY}) {
            assertRefused("turnRate", () -> leg().aimTarget(hub, bad));
            assertRefused("turnRate", () -> leg().aimTarget(0.2, 0.8, hub, RadiansPerSecond.of(bad)));
            assertRefused("turnRate", () -> leg().aimTarget(HEADING_SUPPLIER, bad));
        }
    }

    @Test
    void aimTargetRefusesAConditionThatCannotStartAnAim() throws IOException {
        configure();
        JsonObject entry = messages().getAsJsonObject("authoring").getAsJsonObject("aimCondition");
        String text = entry.get("message").getAsString();
        List<String> rejected = new java.util.ArrayList<>();
        entry.getAsJsonObject("rejected").getAsJsonArray("java")
            .forEach(e -> rejected.add(e.getAsString()));
        assertEquals(List.of("progress", "remaining", "matchTime"), rejected);
        Condition[] conditions = {
            Condition.progress(0.5), Condition.remaining(Meters.of(1)), Condition.matchTime(Seconds.of(5)),
        };
        Translation2d hub = new Translation2d(3, 4);
        for (int i = 0; i < conditions.length; i++) {
            Condition condition = conditions[i];
            IllegalArgumentException e = assertThrows(IllegalArgumentException.class,
                () -> leg().aimTarget(condition, hub));
            assertEquals(text.replace("{kind}", rejected.get(i)), e.getMessage());
            IllegalArgumentException supplied = assertThrows(IllegalArgumentException.class,
                () -> leg().aimTarget(condition, HEADING_SUPPLIER, 2.0));
            assertEquals(text.replace("{kind}", rejected.get(i)), supplied.getMessage());
        }
    }

    // a differential drivetrain faces along its path

    private static String freeze(String key, int leg) throws IOException {
        return message("freeze", key).replace("{leg}", Integer.toString(leg));
    }

    @Test
    void aTankLegRefusesARotationTargetAtFreeze() throws IOException {
        configureTank();
        Composer route = Composer.startAt(wpiPose(1.5, 6.5, 0.0)).originAlliance(Alliance.BLUE);
        route.to(2.5, 4.0).control(Control.standard())
            .to(3.5, 4.0).control(Control.standard()).rotationTarget(0.5, Rotation2d.fromDegrees(90));
        IllegalStateException e = assertThrows(IllegalStateException.class, route::build);
        assertEquals(freeze("tankRotationTarget", 2), e.getMessage());
    }

    @Test
    void aTankLegRefusesAnAimTargetAtFreeze() throws IOException {
        configureTank();
        Composer route = Composer.startAt(wpiPose(1.5, 6.5, 0.0)).originAlliance(Alliance.BLUE);
        route.to(2.5, 4.0).control(Control.standard()).aimTarget(new Translation2d(6.0, 4.0));
        IllegalStateException e = assertThrows(IllegalStateException.class, route::build);
        assertEquals(freeze("tankAimTarget", 1), e.getMessage());
    }

    @Test
    void aTankLegWithBothNamesTheRotationTarget() throws IOException {
        configureTank();
        Composer route = Composer.startAt(wpiPose(1.5, 6.5, 0.0)).originAlliance(Alliance.BLUE);
        route.to(2.5, 4.0).control(Control.standard())
            .aimTarget(0.5, () -> new Translation2d(6.0, 4.0))
            .rotationTarget(0.2, 1.0);
        IllegalStateException e = assertThrows(IllegalStateException.class, route::build);
        assertEquals(freeze("tankRotationTarget", 1), e.getMessage());
    }

    @Test
    void aTankWaypointHeadingWhereTheRouteDrivesThroughIsRefusedAtFreeze() throws IOException {
        configureTank();
        Composer route = Composer.startAt(wpiPose(1.5, 6.5, 0.0)).originAlliance(Alliance.BLUE);
        route.to(2.5, 4.0).control(Control.standard())
            .to(3.5, 4.0, Rotation2d.fromDegrees(-90)).control(Control.standard())
            .to(4.5, 4.0).control(Control.standard());
        IllegalStateException e = assertThrows(IllegalStateException.class, route::build);
        assertEquals(freeze("tankWaypointHeading", 2), e.getMessage());
    }

    @Test
    void aTankWaypointHeadingWhereTheRouteStopsOrWaitsBuilds() {
        configureTank();
        Composer stop = Composer.startAt(wpiPose(1.5, 6.5, 0.0)).originAlliance(Alliance.BLUE);
        stop.to(2.5, 4.0, Rotation2d.fromDegrees(-90)).control(Control.standard())
                .arrival(Arrival.STOP)
            .to(3.5, 4.0).control(Control.standard());
        assertDoesNotThrow(() -> stop.build());
        Composer pause = Composer.startAt(wpiPose(1.5, 6.5, 0.0)).originAlliance(Alliance.BLUE);
        pause.to(2.5, 4.0, Rotation2d.fromDegrees(-90)).control(Control.standard())
                .arrival(Arrival.pause(Seconds.of(0.5)))
            .to(3.5, 4.0).control(Control.standard());
        assertDoesNotThrow(() -> pause.build());
    }

    @Test
    void aTankWaypointHeadingOnAnArriveWithLegBuilds() {
        configureTank();
        Composer route = Composer.startAt(wpiPose(1.5, 6.5, 0.0)).originAlliance(Alliance.BLUE);
        route.to(2.5, 4.0, Rotation2d.fromDegrees(-90)).control(Control.standard())
                .arriveWith(edu.wpi.first.wpilibj2.command.Commands.none())
            .to(3.5, 4.0).control(Control.standard());
        assertDoesNotThrow(() -> route.build());
    }

    @Test
    void aTankLegTakesAWaypointHeading() {
        configureTank();
        Composer route = Composer.startAt(wpiPose(1.5, 6.5, 0.0)).originAlliance(Alliance.BLUE);
        route.to(2.5, 4.0, Rotation2d.fromDegrees(-90)).control(Control.standard());
        assertDoesNotThrow(() -> route.build());
    }

    // the host evaluator retires a window at its end

    @Test
    void aWindowRetiresAtItsEndAndHandsBackToTheEarlierAim() {
        Point2d east = new Point2d(10.0, 0.0);
        Point2d north = new Point2d(0.0, 10.0);
        AimEvaluator evaluator = new AimEvaluator(
            List.of(Aim.toward(east).from(0.0), Aim.toward(north).window(0.2, 0.6)),
            null, new Point2d(0.0, 0.0), new Point2d(10.0, 0.0), null, 0.0);
        double[] covered = {0.0};
        evaluator.progressFrom((pose, nowS) -> covered[0]);
        CorePose pose = new CorePose(0.0, 0.0, 0.0);

        covered[0] = 0.1;
        assertEquals(0.0, evaluator.overrideRad(pose, 0.0), 1e-12, "only the whole-leg aim is armed");
        covered[0] = 0.3;
        assertEquals(Math.PI / 2, evaluator.overrideRad(pose, 0.02), 1e-12, "the window steers");
        covered[0] = 0.6;
        assertEquals(0.0, evaluator.overrideRad(pose, 0.04), 1e-12,
            "the window retires at its end and the earlier aim takes over");
        covered[0] = 0.3;
        assertEquals(0.0, evaluator.overrideRad(pose, 0.06), 1e-12, "a retired window never re-arms");
    }

    @Test
    void aWindowAloneLeavesThePlannedHeadingOnceItRetires() {
        AimEvaluator evaluator = new AimEvaluator(
            List.of(Aim.toward(new Point2d(0.0, 10.0)).window(0.2, 0.6)),
            null, new Point2d(0.0, 0.0), new Point2d(10.0, 0.0), null, 0.0);
        double[] covered = {0.0};
        evaluator.progressFrom((pose, nowS) -> covered[0]);
        CorePose pose = new CorePose(0.0, 0.0, 0.0);

        assertTrue(Double.isNaN(evaluator.overrideRad(pose, 0.0)), "not armed before its start");
        covered[0] = 0.4;
        assertEquals(Math.PI / 2, evaluator.overrideRad(pose, 0.02), 1e-12);
        covered[0] = 0.8;
        assertTrue(Double.isNaN(evaluator.overrideRad(pose, 0.04)), "retired: the plan steers");
        covered[0] = 0.4;
        assertTrue(Double.isNaN(evaluator.overrideRad(pose, 0.06)), "retired for good");
    }

    // state conditions release and re-arm; a change of steering slews

    private static AimEvaluator evaluator(List<Aim> aims, double maxRateRadS) {
        return new AimEvaluator(aims, null, new Point2d(0.0, 0.0), new Point2d(10.0, 0.0),
            null, 0.0, maxRateRadS);
    }

    @Test
    void aPredicateAimSteersOnlyWhileItHoldsAndArmsAgainAsTheMostRecent() {
        boolean[] flag = {true};
        AimEvaluator evaluator = evaluator(List.of(
            Aim.heading(() -> new Rotation2d(0.0)).from(0.0),
            Aim.heading(() -> new Rotation2d(1.0)).when(Condition.when(() -> flag[0]))),
            Double.POSITIVE_INFINITY);
        CorePose pose = new CorePose(0.0, 0.0, 0.0);
        assertEquals(1.0, evaluator.overrideRad(pose, 0.0), 1e-12, "the predicate holds");
        flag[0] = false;
        assertEquals(0.0, evaluator.overrideRad(pose, 0.02), 1e-12, "released: the earlier aim");
        flag[0] = true;
        assertEquals(1.0, evaluator.overrideRad(pose, 0.04), 1e-12, "armed again as the most recent");
    }

    @Test
    void anAlwaysAimNeverReleases() {
        AimEvaluator evaluator = evaluator(List.of(
            Aim.heading(() -> new Rotation2d(0.0)).from(0.0),
            Aim.heading(() -> new Rotation2d(1.0)).when(Condition.always())),
            Double.POSITIVE_INFINITY);
        CorePose pose = new CorePose(0.0, 0.0, 0.0);
        for (int i = 0; i < 5; i++) {
            assertEquals(1.0, evaluator.overrideRad(pose, 0.02 * i), 1e-12);
        }
    }

    @Test
    void aFractionStartStaysArmedWhenTheProgressReadsBack() {
        double[] covered = {0.0};
        AimEvaluator evaluator = evaluator(List.of(
            Aim.heading(() -> new Rotation2d(1.0)).from(0.5)), Double.POSITIVE_INFINITY);
        evaluator.progressFrom((pose, nowS) -> covered[0]);
        CorePose pose = new CorePose(0.0, 0.0, 0.0);
        covered[0] = 0.6;
        assertEquals(1.0, evaluator.overrideRad(pose, 0.0), 1e-12);
        covered[0] = 0.4;
        assertEquals(1.0, evaluator.overrideRad(pose, 0.02), 1e-12, "a fraction start latches");
    }

    @Test
    void aHandoffSlewsAtTheIncomingCap() {
        boolean[] second = {false};
        AimEvaluator evaluator = evaluator(List.of(
            Aim.heading(() -> new Rotation2d(0.0)).from(0.0),
            Aim.heading(() -> new Rotation2d(1.0)).when(Condition.when(() -> second[0]))
                .withTurnRate(1.0)),
            4.0);
        CorePose pose = new CorePose(0.0, 0.0, 0.0);
        assertEquals(0.0, evaluator.overrideRad(pose, 0.0), 1e-12);
        second[0] = true;
        assertEquals(0.1, evaluator.overrideRad(pose, 0.1), 1e-12, "1 rad/s for 0.1 s");
        assertEquals(0.6, evaluator.overrideRad(pose, 0.6), 1e-12);
        assertEquals(1.0, evaluator.overrideRad(pose, 1.2), 1e-12, "reached");
    }

    @Test
    void anUncappedHandoffSlewsAtTheOutgoingCapThenTheRobotLimit() {
        boolean[] second = {false};
        AimEvaluator outgoing = evaluator(List.of(
            Aim.heading(() -> new Rotation2d(0.0)).from(0.0).withTurnRate(0.5),
            Aim.heading(() -> new Rotation2d(1.0)).when(Condition.when(() -> second[0]))),
            4.0);
        CorePose pose = new CorePose(0.0, 0.0, 0.0);
        assertEquals(0.0, outgoing.overrideRad(pose, 0.0), 1e-12);
        second[0] = true;
        assertEquals(0.0, outgoing.overrideRad(pose, 0.0), 1e-12);
        assertEquals(0.5, outgoing.overrideRad(pose, 1.0), 1e-12, "the outgoing cap");

        boolean[] other = {false};
        AimEvaluator limit = evaluator(List.of(
            Aim.heading(() -> new Rotation2d(0.0)).from(0.0),
            Aim.heading(() -> new Rotation2d(1.0)).when(Condition.when(() -> other[0]))),
            2.0);
        limit.overrideRad(pose, 0.0);
        other[0] = true;
        limit.overrideRad(pose, 0.0);
        assertEquals(0.5, limit.overrideRad(pose, 0.25), 1e-12, "the robot's limit");
    }

    @Test
    void theLastAimLettingGoSlewsBackToThePlannedHeadingThenHandsOver() {
        double[] covered = {0.0};
        AimEvaluator evaluator = evaluator(List.of(
            Aim.heading(() -> new Rotation2d(1.0)).withTurnRate(0.5).window(0.0, 0.5)), 4.0);
        evaluator.progressFrom((pose, nowS) -> covered[0]);
        double[] planned = {1.0};
        evaluator.plannedFrom(nowS -> planned[0]);
        CorePose pose = new CorePose(0.0, 0.0, 0.0);
        assertEquals(1.0, evaluator.overrideRad(pose, 0.0), 1e-12,
            "the plan already faces the aim when it starts");
        planned[0] = 0.0;
        covered[0] = 0.6;
        assertEquals(1.0, evaluator.overrideRad(pose, 0.0), 1e-12);
        assertEquals(0.5, evaluator.overrideRad(pose, 1.0), 1e-12, "back at the outgoing cap");
        assertTrue(Double.isNaN(evaluator.overrideRad(pose, 2.0)), "reached: the plan steers");
    }
}
