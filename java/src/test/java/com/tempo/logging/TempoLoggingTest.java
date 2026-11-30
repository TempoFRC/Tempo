package com.tempo.logging;

import static com.tempo.TestPoses.wpiPose;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.google.gson.JsonArray;
import com.google.gson.JsonElement;
import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import com.tempo.TempoAuto;
import com.tempo.internal.LogWiring;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.function.Consumer;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

/**
 * the logging surface against {@code tests/fixtures/api/logging.json}, which Python and C++
 * read too: the items in bit order, the names each enum logs, and the keys
 * {@link TempoLogging#everything(String, TempoLogSink)} writes for every item.
 */
class TempoLoggingTest {
    private static final Path TABLE = Path.of("../tests/fixtures/api/logging.json");
    private static JsonObject table;

    @BeforeAll
    static void load() throws IOException {
        table = JsonParser.parseString(Files.readString(TABLE)).getAsJsonObject();
    }

    @AfterEach
    void off() {
        TempoLogging.off();
    }

    private static List<String> strings(String name) {
        List<String> out = new ArrayList<>();
        for (JsonElement element : table.getAsJsonArray(name)) out.add(element.getAsString());
        return out;
    }

    private static String camel(String upperSnake) {
        StringBuilder out = new StringBuilder();
        boolean up = false;
        for (char c : upperSnake.toLowerCase().toCharArray()) {
            if (c == '_') {
                up = true;
            } else {
                out.append(up ? Character.toUpperCase(c) : c);
                up = false;
            }
        }
        return out.toString();
    }

    @Test
    void theItemsAreTheFixturesInBitOrder() {
        JsonArray items = table.getAsJsonArray("items");
        assertEquals(LogWiring.ITEMS, items.size());
        assertEquals(items.size(), TempoLogging.Item.values().length);
        for (TempoLogging.Item item : TempoLogging.Item.values()) {
            assertEquals(items.get(item.ordinal()).getAsJsonObject().get("name").getAsString(),
                camel(item.name()));
        }
    }

    @Test
    void eachEnumLogsTheFixturesNames() {
        assertEquals(strings("replanReasons"),
            Arrays.stream(TempoReplan.Reason.values()).map(Object::toString).toList());
        assertEquals(strings("giveUpCauses"),
            Arrays.stream(TempoGiveUp.Cause.values()).map(Object::toString).toList());
        assertEquals(strings("warningCodes"),
            Arrays.stream(TempoWarning.Code.values()).map(Object::toString).toList());
        assertEquals(strings("rotationKinds"),
            Arrays.stream(TempoRotationEvent.Kind.values()).map(Object::toString).toList());
        assertEquals(strings("zoneKinds"),
            Arrays.stream(TempoZone.Kind.values()).map(Object::toString).toList());
        List<String> phases = new ArrayList<>();
        for (TempoAuto.Phase phase : TempoAuto.Phase.values()) {
            phases.add(SinkWiring.phaseText(phase));
        }
        assertEquals(strings("phases"), phases);
    }

    /** the keys a sink was given, in order. */
    private static final class Keys implements TempoLogSink {
        final List<String> keys = new ArrayList<>();
        @Override public void pose(String key, Pose2d value) { keys.add(key); }
        @Override public void poses(String key, Pose2d[] value) { keys.add(key); }
        @Override public void number(String key, double value) { keys.add(key); }
        @Override public void text(String key, String value) { keys.add(key); }
        @Override public void flag(String key, boolean value) { keys.add(key); }
    }

    /** a value of the type item {@code index}'s consumer takes. */
    private static Object sample(int index) {
        Pose2d pose = wpiPose(1, 2, 0.5);
        return switch (index) {
            case LogWiring.POSE, LogWiring.PLANNED_POSE, LogWiring.TARGET -> pose;
            case LogWiring.PATH -> new Pose2d[] {pose, pose};
            case LogWiring.ERROR -> new Transform2d(0.1, 0.2, new Rotation2d(0.3));
            case LogWiring.SPEEDS, LogWiring.PLANNED_SPEEDS -> new ChassisSpeeds(1, 2, 3);
            case LogWiring.REPLANS ->
                new TempoReplan(0, TempoReplan.Reason.OFF_PATH, true, 0.4);
            case LogWiring.CONNECTS -> new TempoConnect(1, pose, pose);
            case LogWiring.GIVE_UPS -> new TempoGiveUp(0, TempoGiveUp.Cause.TIMEOUT, pose);
            case LogWiring.COMMANDS -> new TempoCommandEvent("Intake", 0);
            case LogWiring.ROTATION_EVENTS ->
                new TempoRotationEvent(0, TempoRotationEvent.Kind.AIM, 0, new Rotation2d(1));
            case LogWiring.ARRIVALS -> new TempoArrival(0, true, 0.01, 0.02);
            case LogWiring.WARNINGS -> new TempoWarning(TempoWarning.Code.COAST, "line");
            case LogWiring.STATE -> new TempoState("Auto", 0, 1, TempoAuto.Phase.DRIVING);
            case LogWiring.ZONES -> new TempoZone[] {new TempoZone(TempoZone.Kind.OBSTACLE,
                "hub", new Translation2d[] {new Translation2d(), new Translation2d(1, 0)})};
            case LogWiring.TIMING -> new TempoTiming(0.001, 0.002, 1, 0.0, 0);
            case LogWiring.PRE_PLAN -> new TempoPrePlan("Auto", true, 3, 3);
            case LogWiring.CALIBRATION -> new com.tempo.TempoCalibrationResult("rotation", true,
                3.4, 6.6, 7.2, 9.0, 21.0, 0.05, 0.03, 0.0495, new double[][] {{1.0, 6.6}},
                new double[][] {{1.0, 6.0, 20.0}}, java.util.List.of(), Double.NaN, "",
                "{}");
            default -> throw new AssertionError(index);
        };
    }

    @Test
    @SuppressWarnings("unchecked")
    void everythingWritesTheFixturesKeysForEveryItem() {
        Keys sink = new Keys();
        TempoLogging.everything("Auto/Tempo/", sink).apply();
        LogWiring wiring = LogWiring.active();
        assertEquals((1 << LogWiring.ITEMS) - 1, wiring.mask());
        JsonArray items = table.getAsJsonArray("items");
        for (int i = 0; i < LogWiring.ITEMS; i++) {
            sink.keys.clear();
            ((Consumer<Object>) wiring.consumer(i)).accept(sample(i));
            List<String> expected = new ArrayList<>();
            for (JsonElement key : items.get(i).getAsJsonObject().getAsJsonArray("keys")) {
                expected.add("Auto/Tempo/" + key.getAsJsonArray().get(0).getAsString()
                    .replace("<i>", "0"));
            }
            assertEquals(expected.stream().sorted().toList(), sink.keys.stream().sorted().toList(),
                items.get(i).getAsJsonObject().get("name").getAsString());
        }
    }

    @Test
    void anItemGivenTwoConsumersRunsBothInOrderAndExceptKeepsThemOffTheSink() {
        List<String> calls = new ArrayList<>();
        Keys sink = new Keys();
        TempoLogging.everything("P", sink).except(TempoLogging.POSE)
            .pose(p -> calls.add("first")).pose(p -> calls.add("second")).apply();
        LogWiring.active().<Pose2d>consumer(LogWiring.POSE).accept(new Pose2d());
        assertEquals(List.of("first", "second"), calls);
        assertTrue(sink.keys.isEmpty());
    }

    @Test
    void offAndAnEmptyBuilderInstallNothing() {
        TempoLogging.pose(p -> {}).apply();
        assertEquals(1, LogWiring.active().mask());
        TempoLogging.off();
        assertEquals(0, LogWiring.active().mask());
        assertNull(LogWiring.active().consumer(LogWiring.POSE));
    }

    @Test
    void aNullConsumerOrSinkIsRefused() {
        assertThrows(NullPointerException.class, () -> TempoLogging.pose(null));
        assertThrows(NullPointerException.class, () -> TempoLogging.everything("P", null));
        assertThrows(NullPointerException.class,
            () -> TempoLogging.everything("P", new Keys()).except((TempoLogging.Item) null));
    }
}
