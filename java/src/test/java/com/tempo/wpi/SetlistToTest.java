package com.tempo.wpi;

import com.tempo.config.TestConfigs;
import static com.tempo.TestPoses.wpiPose;
import static edu.wpi.first.units.Units.Seconds;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.google.gson.JsonArray;
import com.google.gson.JsonElement;
import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import com.tempo.Alliance;
import com.tempo.Bias;
import com.tempo.Composer;
import com.tempo.FollowerGains;
import com.tempo.PoseSupplier;
import com.tempo.ReplanSettings;
import com.tempo.Tempo;
import com.tempo.TrajectoryConstraints;
import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.Command;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.function.Supplier;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/**
 * the {@code to(...)} step of a Setlist: {@code Setlist.to(target)} and {@code Step.to(target)}
 * drive one leg from wherever the robot is to a target, as {@code drive(Tempo.to(target))}
 * does. The cases, the fields and the messages are tests/fixtures/api/setlistTo.json, which the
 * Python and C++ suites read too.
 */
class SetlistToTest {
    private static final Path FIXTURE = Path.of("../tests/fixtures/api/setlistTo.json");

    @TempDir Path tempDirectory;
    private JsonObject fixture;
    private SetlistHarness harness;
    private Alliance alliance = Alliance.BLUE;
    private double toleranceM;
    private double headingToleranceRad;

    @BeforeEach
    void setUp() throws IOException {
        fixture = JsonParser.parseString(Files.readString(FIXTURE)).getAsJsonObject();
        toleranceM = fixture.get("toleranceM").getAsDouble();
        headingToleranceRad = fixture.get("headingToleranceRad").getAsDouble();
        use("rotational", "BLUE");
    }

    /** configure Tempo on the fixture's pack {@code name} for {@code allianceName}. */
    private void use(String name, String allianceName) throws IOException {
        if (harness != null) {
            harness.close();
            Tempo.resetForTesting();
        }
        StringBuilder text = new StringBuilder();
        for (JsonElement line : fixture.getAsJsonObject("packs").getAsJsonArray(name)) {
            text.append(line.getAsString()).append('\n');
        }
        Path pack = tempDirectory.resolve(name + ".toml");
        Files.writeString(pack, text.toString());
        Tempo.configureForTesting(TestConfigs.exact(ReplanSettings.defaults(),
            TrajectoryConstraints.defaults(), FollowerGains.defaults(),
            RobotFootprint.circle(fixture.get("robotRadiusM").getAsDouble())), pack);
        alliance = Alliance.valueOf(allianceName);
        com.tempo.internal.LiveAlliance.sourceForTesting(() -> alliance);
        harness = new SetlistHarness();
    }

    private void use(JsonObject scenario) throws IOException {
        use(scenario.get("pack").getAsString(), scenario.get("alliance").getAsString());
        harness.place(pose(scenario.getAsJsonArray("livePose")));
        harness.resets.clear();
        harness.ticks.clear();
    }

    @AfterEach
    void tearDown() {
        harness.close();
        Tempo.resetForTesting();
    }

    /** a fixture number, which spells the non-finite values as strings. */
    private static double number(JsonElement value) {
        return value.getAsJsonPrimitive().isString()
            ? Double.parseDouble(value.getAsString()) : value.getAsDouble();
    }

    private static Pose2d pose(JsonArray values) {
        return wpiPose(number(values.get(0)), number(values.get(1)),
            values.size() > 2 ? number(values.get(2)) : 0.0);
    }

    /** add the to step for a target of two numbers (a point) or three (a pose). */
    private static Setlist to(Setlist setlist, JsonArray target) {
        return target.size() > 2 ? setlist.to(pose(target))
            : setlist.to(number(target.get(0)), number(target.get(1)));
    }

    private void assertAt(JsonArray expected, Pose2d actual, String name) {
        assertEquals(number(expected.get(0)), actual.getX(), toleranceM, name + " x");
        assertEquals(number(expected.get(1)), actual.getY(), toleranceM, name + " y");
    }

    private void assertFacing(double expected, Pose2d actual, String name) {
        double error = actual.getRotation().getRadians() - expected;
        assertEquals(0.0, Math.atan2(Math.sin(error), Math.cos(error)), headingToleranceRad,
            name + " heading");
    }

    private String message(String key) {
        return fixture.getAsJsonObject("messages").getAsJsonObject(key).get("message").getAsString();
    }

    @Test
    void everyFormDrivesFromTheLivePoseToItsTarget() {
        Pose2d live = pose(fixture.getAsJsonArray("formsLivePose"));
        for (JsonElement element : fixture.getAsJsonArray("forms")) {
            JsonObject form = element.getAsJsonObject();
            String name = form.get("name").getAsString();
            JsonArray target = form.getAsJsonArray("target");
            double x = number(target.get(0));
            double y = number(target.get(1));
            Rotation2d heading = target.size() > 2
                ? Rotation2d.fromRadians(number(target.get(2))) : null;
            Bias bias = form.has("bias")
                ? Bias.toward(form.getAsJsonArray("bias").get(0).getAsDouble(),
                    form.getAsJsonArray("bias").get(1).getAsDouble())
                : null;
            int[] reads = {0};
            Setlist setlist = new Setlist();
            DriveStep step;
            switch (form.get("form").getAsString()) {
                case "pose" -> {
                    Pose2d pose = new Pose2d(x, y, heading);
                    setlist = bias == null ? setlist.to(pose) : setlist.to(pose, bias);
                    step = bias == null ? Step.to(pose) : Step.to(pose, bias);
                }
                case "point" -> {
                    Translation2d point = new Translation2d(x, y);
                    setlist = bias == null ? setlist.to(point) : setlist.to(point, bias);
                    step = bias == null ? Step.to(point) : Step.to(point, bias);
                }
                case "xy" -> {
                    setlist = bias == null ? setlist.to(x, y) : setlist.to(x, y, bias);
                    step = bias == null ? Step.to(x, y) : Step.to(x, y, bias);
                }
                case "xyHeading" -> {
                    setlist = bias == null ? setlist.to(x, y, heading)
                        : setlist.to(x, y, heading, bias);
                    step = bias == null ? Step.to(x, y, heading) : Step.to(x, y, heading, bias);
                }
                case "poseSupplier" -> {
                    PoseSupplier supplier = () -> {
                        reads[0]++;
                        return new Pose2d(x, y, heading);
                    };
                    setlist = setlist.to(supplier);
                    step = Step.to(supplier);
                }
                case "pointSupplier" -> {
                    Supplier<Translation2d> supplier = () -> {
                        reads[0]++;
                        return new Translation2d(x, y);
                    };
                    setlist = setlist.to(supplier);
                    step = Step.to(supplier);
                }
                default -> throw new AssertionError("unknown form in " + name);
            }
            assertNotNull(step, name);
            harness.place(live);
            harness.runSteps(setlist, 20.0);
            assertAt(form.getAsJsonArray("expected"), harness.pose(), name);
            assertFacing(form.get("expectedHeading").getAsDouble(), harness.pose(), name);
            if (form.has("reads")) {
                assertEquals(form.get("reads").getAsInt(), reads[0], name + " reads");
            }
            assertEquals("sequence(sequence(route, command))",
                new Setlist().sequence(step, (Runnable) () -> { }).shapeForTesting(),
                name + " in a group");
        }
    }

    @Test
    void aTargetThatIsNotFiniteOrOffTheFieldIsRefusedAtTheCall() {
        for (JsonElement element : fixture.getAsJsonArray("refusals")) {
            JsonObject refusal = element.getAsJsonObject();
            String name = refusal.get("name").getAsString();
            JsonArray target = refusal.getAsJsonArray("target");
            JsonObject expected =
                fixture.getAsJsonObject("messages").getAsJsonObject(refusal.get("message").getAsString());
            assertEquals("argument", expected.get("error").getAsString(), name);
            for (boolean inGroup : new boolean[] {false, true}) {
                IllegalArgumentException thrown = assertThrows(IllegalArgumentException.class, () -> {
                    double x = number(target.get(0));
                    double y = number(target.get(1));
                    if (target.size() > 2) {
                        Rotation2d heading = Rotation2d.fromRadians(number(target.get(2)));
                        if (inGroup) Step.to(x, y, heading); else new Setlist().to(x, y, heading);
                    } else if (inGroup) {
                        Step.to(x, y);
                    } else {
                        new Setlist().to(x, y);
                    }
                }, name);
                if (expected.has("message")) {
                    // the heading arrives as a Rotation2d, which on WPILib 2027 holds NaN for
                    // an infinite angle
                    String text = expected.get("message").getAsString();
                    String value = refusal.get("value").getAsString();
                    assertTrue(thrown.getMessage().equals(text.replace("{value}", value))
                        || thrown.getMessage().equals(text.replace("{value}", "NaN")),
                        name + ": " + thrown.getMessage());
                } else {
                    for (JsonElement part : expected.getAsJsonArray("contains")) {
                        String text = part.getAsString()
                            .replace("{axis}", refusal.get("axis").getAsString());
                        assertTrue(thrown.getMessage().contains(text), name + ": " + thrown.getMessage());
                    }
                }
            }
        }
    }

    @Test
    void aSetlistOfToStepsAndRoutesJoinsByTheSharedRule() throws IOException {
        JsonObject sequence = fixture.getAsJsonObject("sequence");
        use(sequence);
        Pose2d live = harness.pose();
        Setlist setlist = new Setlist();
        JsonArray steps = sequence.getAsJsonArray("steps");
        for (JsonElement element : steps) {
            JsonObject step = element.getAsJsonObject();
            if (step.has("to")) {
                setlist = to(setlist, step.getAsJsonArray("to"));
            } else {
                JsonObject route = step.getAsJsonObject("route");
                JsonArray target = route.getAsJsonArray("to");
                setlist = setlist.drive(Composer.startAt(pose(route.getAsJsonArray("start")))
                    .to(number(target.get(0)), number(target.get(1))));
            }
        }
        harness.runSteps(setlist, 20.0);
        assertEquals("livePose", sequence.get("firstPlanStart").getAsString());
        Pose2d first = harness.ticks.stream().map(SetlistHarness.Tick::reference)
            .filter(reference -> reference != null).findFirst().orElseThrow();
        assertEquals(live.getX(), first.getX(), 0.05, "the first plan starts at the robot");
        assertEquals(live.getY(), first.getY(), 0.05, "the first plan starts at the robot");
        assertEquals(sequence.get("resets").getAsInt(), harness.resets.size(), "odometry resets");
        for (int i = 0; i < steps.size(); i++) {
            JsonObject step = steps.get(i).getAsJsonObject();
            int index = i;
            assertAt(step.getAsJsonArray("end"), harness.lastPose(i), "step " + i);
            assertEquals(step.get("connects").getAsBoolean(),
                harness.ticks.stream().anyMatch(tick -> tick.step() == index && tick.connecting()),
                "step " + i + " connects");
        }
    }

    @Test
    void aToStepTakesTheCommandsOfADrive() throws IOException {
        JsonObject hooks = fixture.getAsJsonObject("hooks");
        use(hooks);
        List<String> events = new ArrayList<>();
        Setlist setlist = to(new Setlist(), hooks.getAsJsonArray("to"))
            .runBefore(() -> events.add("runBefore"))
            .run(0.5, () -> events.add("run 0.5"))
            .runAfter(() -> events.add("runAfter"))
            .at(1)
                .run(0.25, () -> events.add("at(1) run 0.25"))
                .runAfter(() -> events.add("at(1) runAfter"));
        harness.runSteps(setlist, 20.0);
        List<String> expected = new ArrayList<>();
        hooks.getAsJsonArray("events").forEach(event -> expected.add(event.getAsString()));
        assertEquals(expected, events);
        assertAt(hooks.getAsJsonArray("end"), harness.pose(), "hooks");
    }

    @Test
    void aToStepHasOneWaypoint() {
        JsonObject expected = fixture.getAsJsonObject("messages").getAsJsonObject("atOutOfRange");
        assertEquals("argument", expected.get("error").getAsString());
        IllegalArgumentException thrown = assertThrows(IllegalArgumentException.class,
            () -> new Setlist().to(6.0, 3.0).at(2).runAfter(() -> { }).freezeForTesting());
        assertEquals(message("atOutOfRange"), thrown.getMessage());
    }

    @Test
    void aTargetWithNoRouteIsSkippedWithItsRecovery() throws IOException {
        JsonObject noRoute = fixture.getAsJsonObject("noRoute");
        use(noRoute);
        Pose2d live = harness.pose();
        int[] recoveries = {0};
        int[] after = {0};
        Setlist setlist = to(to(new Setlist(), noRoute.getAsJsonArray("to"))
            .runOnFailure(() -> recoveries[0]++)
            .runAfter(() -> after[0]++), noRoute.getAsJsonArray("next"));
        harness.runSteps(setlist, 20.0);
        assertEquals(noRoute.get("recoveries").getAsInt(), recoveries[0], "recoveries");
        assertEquals(0, after[0], "runAfter");
        Pose2d skipped = harness.lastPose(0);
        assertTrue(skipped.getTranslation().getDistance(live.getTranslation())
            <= noRoute.get("movesM").getAsDouble(), "the skipped step moved the robot");
        assertAt(noRoute.getAsJsonArray("end"), harness.pose(), "no route");
    }

    @Test
    void aToStepGivesUpAfterItsTime() throws IOException {
        JsonObject giveUp = fixture.getAsJsonObject("giveUp");
        use(giveUp);
        int[] recoveries = {0};
        int[] after = {0};
        JsonArray target = giveUp.getAsJsonArray("to");
        Setlist setlist = to(new Setlist(), target)
            .giveUpAfter(Seconds.of(giveUp.get("giveUpAfterS").getAsDouble()))
            .runOnFailure(() -> recoveries[0]++)
            .runAfter(() -> after[0]++);
        harness.runSteps(setlist, 20.0);
        assertEquals(giveUp.get("recoveries").getAsInt(), recoveries[0], "recoveries");
        assertEquals(0, after[0], "runAfter");
        double shortBy = harness.pose().getTranslation()
            .getDistance(pose(target).getTranslation());
        assertTrue(shortBy >= giveUp.get("shortByAtLeastM").getAsDouble(), "short by " + shortBy);
    }

    @Test
    void aFixedTargetMirrorsOnceOnRed() throws IOException {
        for (JsonElement element : fixture.getAsJsonArray("flips")) {
            JsonObject flip = element.getAsJsonObject();
            String name = flip.get("name").getAsString();
            use(flip);
            harness.runSteps(to(new Setlist(), flip.getAsJsonArray("to")), 20.0);
            assertAt(flip.getAsJsonArray("expected"), harness.pose(), name);
            assertFacing(flip.get("expectedHeading").getAsDouble(), harness.pose(), name);
            assertEquals(0, harness.resets.size(), name + " resets odometry");
        }
    }

    @Test
    void aToStepIsAMemberOfAGroup() {
        // a group compiles to a WPILib command group, which this suite has no scheduler to
        // run on: the Python and C++ suites run these cases.
        for (JsonElement element : fixture.getAsJsonArray("groups")) {
            JsonObject group = element.getAsJsonObject();
            String name = group.get("name").getAsString();
            JsonArray target = group.getAsJsonArray("to");
            DriveStep step = Step.to(number(target.get(0)), number(target.get(1)));
            Command companion = new Command() { };
            Setlist setlist = group.get("group").getAsString().equals("deadline")
                ? new Setlist().deadline(step, companion)
                : new Setlist().parallel(step, companion);
            assertEquals(group.get("shape").getAsString(), setlist.shapeForTesting(), name);
            assertEquals(java.util.Set.of(harness.drive), setlist.requirementsForTesting(), name);
        }
    }
}
