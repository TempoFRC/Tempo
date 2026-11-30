package com.tempo.wpi;

import com.tempo.config.TestConfigs;
import static com.tempo.TestPoses.wpiPose;
import static com.tempo.testcommands.TestCommands.exported;
import static org.junit.jupiter.api.Assertions.*;

import com.google.gson.JsonArray;
import com.google.gson.JsonElement;
import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import com.tempo.Alliance;
import com.tempo.Composer;
import com.tempo.FollowerGains;
import com.tempo.ReplanSettings;
import com.tempo.Tempo;
import com.tempo.Terrain;
import com.tempo.TrajectoryConstraints;
import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/**
 * which route steps of a Setlist link to the route step after them, by the shapes of
 * {@code tests/fixtures/api/setlistLinks.json}, and which joins end at rest for the next route's
 * first crossing, by the {@code exitStops} cases of
 * {@code tests/fixtures/sequencing/routeJoins.json}. Mirrors the Python
 * {@code test_setlist_links.py} and the C++ {@code SetlistLinks} tests.
 */
class SetlistLinksTest {
    private static final Path LINKS = Path.of("../tests/fixtures/api/setlistLinks.json");
    private static final Path JOINS = Path.of("../tests/fixtures/sequencing/routeJoins.json");

    @TempDir Path tempDirectory;
    private SetlistHarness harness;
    private JsonObject exitStops;

    @BeforeEach
    void setUp() throws IOException {
        exitStops = JsonParser.parseString(Files.readString(JOINS)).getAsJsonObject()
            .getAsJsonObject("exitStops");
        JsonObject terrain = exitStops.getAsJsonObject("terrain");
        Path pack = tempDirectory.resolve("pack.toml");
        Files.writeString(pack, """
            [meta]
            name = "SetlistLinks"
            year = 2026
            version = 1
            tempoVersion = "^1.0"
            [field]
            lengthM = 20.0
            widthM = 20.0
            origin = "alwaysBlue"
            symmetry = "none"
            [[terrain]]
            id = %s
            shape = "rectangle"
            minM = %s
            maxM = %s
            """.formatted(terrain.get("id"), terrain.get("minM"), terrain.get("maxM")));
        Tempo.configureForTesting(TestConfigs.exact(ReplanSettings.defaults(),
            new TrajectoryConstraints(5.0, 6.0, 7.0, 0.0, 0.0), FollowerGains.defaults(),
            RobotFootprint.circle(0.2)), pack);
        com.tempo.internal.LiveAlliance.sourceForTesting(() -> Alliance.BLUE);
        harness = new SetlistHarness();
        com.tempo.TempoAutos.autoRegister(false);
    }

    @AfterEach
    void tearDown() {
        harness.close();
        Tempo.resetForTesting();
    }

    private int drives;

    private Composer path() {
        double y = 2.0 + drives++;
        return Composer.startAt(wpiPose(2, y, 0)).to(wpiPose(4, y, 0));
    }

    /** one member of a group or branch, as the shape names it. */
    private Object member(JsonElement shape) {
        if (shape.isJsonPrimitive()) {
            return switch (shape.getAsString()) {
                case "path" -> path();
                case "cmd" -> new SetlistTest.CountingCommand();
                default -> throw new AssertionError("no member " + shape);
            };
        }
        JsonObject group = shape.getAsJsonObject();
        if (group.has("nested")) return nested(group);
        Setlist piece = new Setlist();
        add(piece, shape);
        return piece;
    }

    private Setlist nested(JsonObject shape) {
        Setlist piece = new Setlist();
        for (JsonElement step : shape.getAsJsonArray("nested")) add(piece, step);
        if (shape.get("finally").getAsBoolean()) piece.finallyDo(() -> { });
        return piece;
    }

    private Object[] members(JsonArray shapes) {
        Object[] out = new Object[shapes.size()];
        for (int i = 0; i < out.length; i++) out[i] = member(shapes.get(i));
        return out;
    }

    private void add(Setlist setlist, JsonElement shape) {
        if (shape.isJsonPrimitive()) {
            switch (shape.getAsString()) {
                case "path" -> setlist.drive(path());
                case "cmd" -> setlist.then(new SetlistTest.CountingCommand());
                case "wait" -> setlist.wait(0.1);
                default -> throw new AssertionError("no step " + shape);
            }
            return;
        }
        JsonObject group = shape.getAsJsonObject();
        if (group.has("nested")) {
            setlist.then(nested(group));
        } else if (group.has("when")) {
            JsonArray sides = group.getAsJsonArray("when");
            setlist.when(() -> true, member(sides.get(0))).otherwise(member(sides.get(1)));
        } else {
            String kind = group.keySet().iterator().next();
            Object[] all = members(group.getAsJsonArray(kind));
            Object[] more = java.util.Arrays.copyOfRange(all, 2, all.length);
            switch (kind) {
                case "sequence" -> setlist.sequence(all[0], all[1], more);
                case "parallel" -> setlist.parallel(all[0], all[1], more);
                case "race" -> setlist.race(all[0], all[1], more);
                case "deadline" -> setlist.deadline(all[0], all[1], more);
                default -> throw new AssertionError("no group " + kind);
            }
        }
    }

    @Test
    void everyShapeLinksTheDrivesTheTableSays() throws IOException {
        JsonArray cases = JsonParser.parseString(Files.readString(LINKS)).getAsJsonObject()
            .getAsJsonArray("cases");
        assertTrue(cases.size() >= 20);
        for (JsonElement entry : cases) {
            JsonObject shape = entry.getAsJsonObject();
            drives = 0;
            Setlist setlist = Setlist.named(shape.get("name").getAsString());
            for (JsonElement step : shape.getAsJsonArray("shape")) add(setlist, step);
            List<String> expected = new ArrayList<>();
            for (JsonElement link : shape.getAsJsonArray("links")) {
                expected.add(link.getAsJsonArray().get(0).getAsInt() + "->"
                    + link.getAsJsonArray().get(1).getAsInt());
            }
            List<String> actual = new ArrayList<>();
            for (int[] link : setlist.linksForTesting()) actual.add(link[0] + "->" + link[1]);
            assertEquals(expected, actual, shape.get("name").getAsString());
        }
    }

    private static double[] numbers(JsonArray values) {
        double[] out = new double[values.size()];
        for (int i = 0; i < out.length; i++) out[i] = values.get(i).getAsDouble();
        return out;
    }

    @Test
    void aRouteEndsAtRestBeforeAFirstLegThatStopsForACrossingHeading() {
        String terrain = exitStops.getAsJsonObject("terrain").get("id").getAsString();
        double[] firstStart = numbers(exitStops.getAsJsonObject("first").getAsJsonArray("start"));
        double[] firstTarget = numbers(exitStops.getAsJsonObject("first").getAsJsonArray("target"));
        double[] nextStart = numbers(exitStops.getAsJsonObject("next").getAsJsonArray("start"));
        double[] nextTarget = numbers(exitStops.getAsJsonObject("next").getAsJsonArray("target"));
        for (JsonElement entry : exitStops.getAsJsonArray("cases")) {
            JsonObject row = entry.getAsJsonObject();
            String name = row.get("name").getAsString();
            harness.close();
            harness = new SetlistHarness();
            Composer first = Composer.startAt(wpiPose(firstStart[0], firstStart[1], firstStart[2]))
                .to(firstTarget[0], firstTarget[1]).resetOdometry(true);
            Composer leg = row.get("legHeading").isJsonNull()
                ? Composer.startAt(wpiPose(nextStart[0], nextStart[1], nextStart[2]))
                    .to(nextTarget[0], nextTarget[1])
                : Composer.startAt(wpiPose(nextStart[0], nextStart[1], nextStart[2]))
                    .to(nextTarget[0], nextTarget[1],
                        new Rotation2d(row.get("legHeading").getAsDouble()));
            Composer next = leg;
            JsonElement crossing = row.get("crossing");
            if (!crossing.isJsonNull()) {
                JsonObject authored = crossing.getAsJsonObject();
                Terrain named = Terrain.named(terrain);
                if (!authored.get("target").isJsonNull()) {
                    double[] at = numbers(authored.getAsJsonArray("target"));
                    named = authored.get("heading").isJsonNull()
                        ? named.target(at[0], at[1])
                        : named.target(at[0], at[1], authored.get("heading").getAsDouble());
                }
                next = leg.cross(named);
            }
            Command root = exported(
                Setlist.named(name).drive(first).drive(next).rootForTesting(true));
            harness.place(wpiPose(firstStart[0], firstStart[1], firstStart[2]));
            assertTrue(harness.run(root, 0, 30.0, null), name + ": the auto ran to its end");
            double slowest = Double.POSITIVE_INFINITY;
            for (SetlistHarness.Tick tick : harness.ticks) {
                if (Math.abs(tick.pose().getX() - nextStart[0]) < 0.1) {
                    ChassisSpeeds speeds = tick.speeds();
                    slowest = Math.min(slowest,
                        Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond));
                }
            }
            assertTrue(Double.isFinite(slowest), name + ": the robot never reached the join");
            if (row.get("flows").getAsBoolean()) {
                assertTrue(slowest > 0.5, name + ": the robot slowed to " + slowest + " m/s");
            } else {
                assertTrue(slowest < 0.05, name + ": the robot passed the join at " + slowest);
            }
        }
    }
}
