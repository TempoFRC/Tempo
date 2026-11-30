package com.tempo;

import com.tempo.config.TestConfigs;
import static com.tempo.testcommands.TestCommands.*;

import static com.tempo.TestPoses.wpiPose;

import com.tempo.internal.CorePose;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;

import com.google.gson.JsonElement;
import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/**
 * {@code arriveWith} authoring against the shared table {@code arriveWith.json}: the refusals
 * and their text, and the route JSON each leg carries to the core.
 */
class ArriveWithAuthoringTest {
    private static final Path TABLE = Path.of("../tests/fixtures/api/arriveWith.json");
    private static final String PACK = """
        [meta]
        name = "ArriveWith"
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

    @TempDir Path tempDirectory;

    @BeforeEach
    void setUp() throws IOException {
        Path pack = tempDirectory.resolve("pack.toml");
        Files.writeString(pack, PACK);
        Tempo.configureForTesting(TestConfigs.exact(ReplanSettings.defaults(),
            TrajectoryConstraints.defaults(), FollowerGains.defaults(),
            RobotFootprint.circle(0.3)), pack);
        com.tempo.wpi.Setlist.configure(() -> null, pose -> { }, speeds -> { });
    }

    @AfterEach
    void tearDown() {
        com.tempo.wpi.Setlist.resetForTesting();
        Tempo.resetForTesting();
    }

    private static JsonObject table() throws IOException {
        return JsonParser.parseString(Files.readString(TABLE)).getAsJsonObject();
    }

    private static Composer leg() {
        return Composer.startAt(wpiPose(2, 2, 0)).to(6, 2);
    }

    @Test
    void everyRefusalRaisesTheSharedText() throws IOException {
        JsonObject table = table();
        JsonObject messages = table.getAsJsonObject("messages");
        for (JsonElement element : table.getAsJsonArray("refusals")) {
            JsonObject refusal = element.getAsJsonObject();
            String name = refusal.get("name").getAsString();
            Class<? extends RuntimeException> kind =
                refusal.get("error").getAsString().equals("argument")
                    ? IllegalArgumentException.class : IllegalStateException.class;
            RuntimeException error;
            if (refusal.has("twice")) {
                Composer route = leg().arriveWith(Commands.none());
                error = assertThrows(kind, () -> route.arriveWith(Commands.none()), name);
            } else {
                double fraction = refusal.get("fraction").getAsDouble();
                error = assertThrows(kind, () -> leg().arriveWith(fraction, Commands.none()),
                    name);
            }
            String expected = messages.get(refusal.get("message").getAsString()).getAsString()
                .replace("{value}", refusal.has("fraction")
                    ? Double.toString(refusal.get("fraction").getAsDouble()) : "");
            assertEquals(expected, error.getMessage(), name);
        }
        NullPointerException missing = assertThrows(NullPointerException.class,
            () -> leg().arriveWith((Command) null));
        assertEquals(messages.get("commandMissing").getAsString(), missing.getMessage());
        assertThrows(IllegalStateException.class,
            () -> Composer.startAt(wpiPose(2, 2, 0)).arriveWith(Commands.none()));
    }

    @Test
    void eachLegSerializesItsHandoverPoint() throws IOException {
        for (JsonElement element : table().getAsJsonArray("serialized")) {
            JsonObject entry = element.getAsJsonObject();
            String name = entry.get("name").getAsString();
            Command command = Commands.none();
            Composer route = leg();
            if (entry.get("call").getAsBoolean()) {
                route = entry.get("fraction").isJsonNull()
                    ? route.arriveWith(command)
                    : route.arriveWith(entry.get("fraction").getAsDouble(), command);
            }
            route.to(6, 5);
            List<Composer.SegmentSpec> segments = route.build().segmentsView();
            JsonObject json = JsonParser.parseString(RouteSerializer.serialize(new CorePose(2, 2, 0),
                Alliance.BLUE, segments, 0L, List.of(), 2)).getAsJsonObject();
            JsonObject first = json.getAsJsonArray("segments").get(0).getAsJsonObject();
            JsonElement expected = entry.get("arriveWith");
            if (expected.isJsonNull()) {
                assertFalse(first.has("arriveWith"), name);
                assertNull(exported(segments.get(0).arriveWith()), name);
            } else {
                assertEquals(expected, first.get("arriveWith"), name);
                assertSame(command, exported(segments.get(0).arriveWith()), name);
            }
            assertFalse(json.getAsJsonArray("segments").get(1).getAsJsonObject()
                .has("arriveWith"), name + ": the next leg");
        }
    }

    @Test
    void theHandoverIsAHookOfItsLeg() {
        Command align = Commands.none();
        Composer route = leg().arriveWith(0.85, align).to(6, 5);
        var hooks = route.occurrenceForTesting().hooks();
        assertEquals(1, hooks.size());
        assertEquals("arriveWith", hooks.get(0).kind());
        assertEquals(0, hooks.get(0).leg());
        assertSame(align, exported(hooks.get(0).command()));
    }
}
