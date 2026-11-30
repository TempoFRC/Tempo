package com.tempo.wpi;

import static com.tempo.TestPoses.wpiPose;




import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;

import com.google.gson.JsonArray;
import com.google.gson.JsonElement;
import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import com.tempo.Auto;
import com.tempo.Composer;
import com.tempo.Tempo;
import com.tempo.TempoAutos;
import com.tempo.internal.AutoRegistry;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.stream.Stream;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.DynamicTest;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.TestFactory;

/**
 * the auto registry's scenarios and refusals, read from the table the Python and C++ bindings
 * replay as well, so all three register, refuse and list the same autos.
 */
class TempoAutosRegistryTest {
    private static final Path TABLE = Path.of("../tests/fixtures/api/autoRegistry.json");
    private static final Map<String, Class<? extends RuntimeException>> KINDS = Map.of(
        "argument", IllegalArgumentException.class,
        "state", IllegalStateException.class);

    private static JsonObject table() throws IOException {
        return JsonParser.parseString(Files.readString(TABLE)).getAsJsonObject();
    }

    private SetlistHarness harness;

    @BeforeEach
    void setUp() throws IOException {
        SetlistTest.configureTempoForTesting();
        harness = new SetlistHarness();
    }

    @AfterEach
    void tearDown() {
        harness.close();
        Tempo.resetForTesting();
    }

    @Test
    void messagesMatchTheSharedTable() throws IOException {
        JsonObject messages = table().getAsJsonObject("messages");
        Map<String, String> java = Map.of(
            "duplicateName", AutoRegistry.DUPLICATE_NAME.formatted("{name}"),
            "duplicateNameKept", AutoRegistry.DUPLICATE_NAME_KEPT.formatted("{name}"),
            "unnamed", AutoRegistry.UNNAMED,
            "blankName", AutoRegistry.BLANK_NAME,
            "defaultNotRegistered", AutoRegistry.DEFAULT_NOT_REGISTERED,
            "autoRegisterAfterChooser", AutoRegistry.AUTO_REGISTER_AFTER_CHOOSER,
            "prePlanFailed", AutoRegistry.PRE_PLAN_FAILED.formatted("{name}", "{reason}"),
            "renamedAfterChooser", AutoRegistry.RENAMED_AFTER_CHOOSER.formatted("{name}"));
        assertEquals(messages.keySet(), java.keySet());
        for (Map.Entry<String, String> entry : java.entrySet()) {
            assertEquals(messages.getAsJsonObject(entry.getKey()).get("message").getAsString(),
                entry.getValue(), entry.getKey());
        }
    }

    @Test
    void aNameRegistersOnlyAfterAValidStartAndCanBuildIndependentRoutes() {
        Composer.NamedBuilder builder = Composer.named("Taxi");
        assertEquals(List.of(), TempoAutos.names());
        assertThrows(NullPointerException.class, () -> builder.startAt(null));
        assertEquals(List.of(), TempoAutos.names());
        Composer first = builder.startAt(wpiPose(0, 0, 0)).to(1, 0);
        Composer second = builder.startAt(wpiPose(0, 0, 0)).to(1, 0);
        org.junit.jupiter.api.Assertions.assertNotSame(first, second);
        assertEquals(List.of("Taxi"), TempoAutos.names());
        assertSame(first, TempoAutos.get("Taxi"));
        assertEquals("Taxi", com.tempo.internal.commands.Lifecycle.from(first.command()).getName());
    }

    @Test
    void aNameIsValidatedBeforeTheRouteExists() {
        for (String name : new String[] {null, "", " ", "\t", "\n"}) {
            assertEquals(AutoRegistry.BLANK_NAME,
                assertThrows(IllegalArgumentException.class, () -> Composer.named(name)).getMessage());
        }
        assertEquals(List.of(), TempoAutos.names());
    }

    @Test
    void everyPointToPointStartFormRegistersItsNameAndKeepsTheLiveStart() {
        var pose = wpiPose(1, 1, 0);
        var point = new Translation2d(1, 1);
        var heading = edu.wpi.first.math.geometry.Rotation2d.fromRadians(0.4);
        var bias = com.tempo.Bias.toward(0.0, 0.5);
        List<java.util.function.Function<Composer.NamedBuilder, Composer>> forms = List.of(
            b -> b.to(pose), b -> b.to(point), b -> b.to(1, 1), b -> b.to(1, 1, heading),
            b -> b.to(pose, bias), b -> b.to(point, bias), b -> b.to(1, 1, bias),
            b -> b.to(1, 1, heading, bias), b -> b.to((com.tempo.PoseSupplier) () -> pose),
            b -> b.to((java.util.function.Supplier<Translation2d>) () -> point));
        for (int i = 0; i < forms.size(); i++) {
            String name = "Live " + i;
            Composer route = forms.get(i).apply(Composer.named(name));
            assertSame(route, TempoAutos.get(name));
            route.resetOdometry(true);
            var error = assertThrows(IllegalStateException.class,
                () -> com.tempo.ComposerTestAccess.segments(route));
            org.junit.jupiter.api.Assertions.assertTrue(error.getMessage().contains("no start pose"));
        }
    }

    @TestFactory
    Stream<DynamicTest> scenarios() throws IOException {
        JsonObject table = table();
        List<DynamicTest> tests = new ArrayList<>();
        for (JsonElement element : table.getAsJsonArray("scenarios")) {
            JsonObject scenario = element.getAsJsonObject();
            tests.add(DynamicTest.dynamicTest(scenario.get("name").getAsString(), () -> {
                TempoAutos.resetForTesting();
                replay(table.getAsJsonObject("messages"), table.getAsJsonObject("routes"),
                    scenario.getAsJsonArray("steps"));
            }));
        }
        return tests.stream();
    }

    /** the table's route {@code id}: from (0, 0) facing 0, one leg to its point. */
    private static Composer route(JsonObject routes, JsonObject step) {
        JsonArray to = routes.getAsJsonArray(
            step.has("route") ? step.get("route").getAsString() : "a");
        return Composer.startAt(wpiPose(0, 0, 0))
            .to(new Translation2d(to.get(0).getAsDouble(), to.get(1).getAsDouble()));
    }

    private static List<String> strings(JsonArray array) {
        List<String> values = new ArrayList<>();
        for (JsonElement value : array) values.add(value.getAsString());
        return values;
    }

    private static void replay(JsonObject messages, JsonObject routes, JsonArray steps) {
        Map<String, Auto> autos = new HashMap<>();
        Map<String, SendableChooser<Auto>> choosers = new HashMap<>();
        for (JsonElement element : steps) {
            JsonObject step = element.getAsJsonObject();
            String op = step.get("op").getAsString();
            org.junit.jupiter.api.function.Executable action = switch (op) {
                case "setlist" -> () -> {
                    Setlist made = Setlist.named(step.get("name").getAsString());
                    boolean empty = step.has("empty") && step.get("empty").getAsBoolean();
                    autos.put(step.get("id").getAsString(),
                        empty ? made : made.drive(route(routes, step)));
                };
                case "composer" -> () -> {
                    Composer route = step.has("name")
                        ? Composer.named(step.get("name").getAsString()).startAt(wpiPose(0, 0, 0))
                        : Composer.startAt(wpiPose(0, 0, 0));
                    JsonArray to = routes.getAsJsonArray(
                        step.has("route") ? step.get("route").getAsString() : "a");
                    route.to(new Translation2d(to.get(0).getAsDouble(), to.get(1).getAsDouble()));
                    autos.put(step.get("id").getAsString(), route);
                };
                case "register" -> () -> {
                    Auto auto = autos.get(step.get("id").getAsString());
                    if (step.has("as")) TempoAutos.register(step.get("as").getAsString(), auto);
                    else TempoAutos.register(auto);
                };
                case "autoRegister" -> () ->
                    TempoAutos.autoRegister(step.get("enabled").getAsBoolean());
                case "names" -> () -> {
                    List<String> names = TempoAutos.names();
                    if (step.has("expect")) {
                        assertEquals(strings(step.getAsJsonArray("expect")), names);
                    }
                };
                case "get" -> () -> {
                    Auto found = TempoAutos.get(step.get("name").getAsString());
                    if (!step.has("expect")) return;
                    if (step.get("expect").isJsonNull()) assertNull(found);
                    else assertSame(autos.get(step.get("expect").getAsString()), found);
                };
                case "chooser" -> () -> {
                    Auto defaultAuto = step.has("default")
                        ? autos.get(step.get("default").getAsString()) : null;
                    JsonObject filter = step.has("filter") ? step.getAsJsonObject("filter") : null;
                    SendableChooser<Auto> chooser;
                    if (filter != null) {
                        chooser = TempoAutos.chooser(only -> {
                            TempoAutos.Filter result = only;
                            if (filter.has("setlists")) result = result.setlists();
                            if (filter.has("composers")) result = result.composers();
                            if (filter.has("named")) result = result.named(filter.get("named").getAsString());
                            return result;
                        });
                    } else if (defaultAuto != null) {
                        chooser = TempoAutos.chooser(defaultAuto);
                    } else {
                        chooser = TempoAutos.chooser();
                    }
                    choosers.put(step.get("id").getAsString(), chooser);
                };
                case "options" -> () -> assertEquals(strings(step.getAsJsonArray("expect")),
                    AutoRegistry.optionsForTesting(choosers.get(step.get("id").getAsString())));
                case "robot" -> () -> {
                    boolean enabled = step.get("enabled").getAsBoolean();
                    AutoRegistry.setDisabledForTesting(() -> !enabled);
                };
                default -> throw new IllegalArgumentException("unknown op " + op);
            };
            if (step.has("error")) {
                JsonObject expected = messages.getAsJsonObject(step.get("error").getAsString());
                RuntimeException thrown = assertThrows(
                    KINDS.get(expected.get("error").getAsString()), action, step.toString());
                String name = step.has("errorName") ? step.get("errorName").getAsString()
                    : step.has("as") ? step.get("as").getAsString()
                    : step.has("name") ? step.get("name").getAsString() : "";
                assertEquals(expected.get("message").getAsString().replace("{name}", name),
                    thrown.getMessage(), step.toString());
            } else {
                try {
                    action.execute();
                } catch (Throwable failure) {
                    throw new AssertionError(step.toString(), failure);
                }
            }
        }
    }
}
