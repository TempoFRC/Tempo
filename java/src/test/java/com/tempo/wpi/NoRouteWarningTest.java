package com.tempo.wpi;

import com.tempo.config.TestConfigs;
import static com.tempo.TestPoses.wpiPose;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.google.gson.JsonArray;
import com.google.gson.JsonElement;
import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import com.tempo.Alliance;
import com.tempo.Arrival;
import com.tempo.Composer;
import com.tempo.FollowerGains;
import com.tempo.Region;
import com.tempo.ReplanSettings;
import com.tempo.Tempo;
import com.tempo.TempoAuto;
import com.tempo.TrajectoryConstraints;
import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import com.tempo.internal.Background;
import com.tempo.internal.ComposerAccess;
import com.tempo.internal.TempoConsole;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj2.command.Subsystem;
import java.io.ByteArrayOutputStream;
import java.io.PrintStream;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/**
 * A route's warm-up says, while the robot is disabled, which of its plans found no route: one
 * line a planning group, once however long the warm-up goes on, in the words and cases of
 * {@code tests/fixtures/api/noRouteWarning.json}, which Python and C++ read too.
 */
class NoRouteWarningTest {
    private static final JsonObject FIXTURE = fixture();

    @TempDir Path scratch;
    private Pose2d pose = new Pose2d();
    private SetlistHarness harness;
    private double clock;

    private static JsonObject fixture() {
        Path path = Path.of(System.getProperty("user.dir")).resolve("..")
            .resolve("tests/fixtures/api/noRouteWarning.json");
        try {
            return JsonParser.parseString(Files.readString(path)).getAsJsonObject();
        } catch (java.io.IOException error) {
            throw new AssertionError(error);
        }
    }

    @BeforeEach
    void setUp() throws Exception {
        Path pack = scratch.resolve("pack.toml");
        Files.writeString(pack, """
            [meta]
            name = "NoRouteWarning"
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
            """);
        double footprint = FIXTURE.getAsJsonObject("route").get("footprintCircleM").getAsDouble();
        Tempo.configureForTesting(TestConfigs.exact(ReplanSettings.defaults(),
            TrajectoryConstraints.defaults(), FollowerGains.defaults(),
            RobotFootprint.circle(footprint)), pack);
        Background.loopWaitsForTesting(false);
        harness = new SetlistHarness();
    }

    @AfterEach
    void tearDown() {
        harness.close();
        Background.loopWaitsForTesting(null);
        Tempo.resetForTesting();
    }

    /** warm {@code command} on the loop for {@code seconds}; the lines it reported. */
    private static List<String> warmFor(RouteCommand command, double seconds) throws Exception {
        PrintStream original = System.err;
        ByteArrayOutputStream captured = new ByteArrayOutputStream();
        System.setErr(new PrintStream(captured, true, StandardCharsets.UTF_8));
        try {
            long until = System.nanoTime() + (long) (seconds * 1e9);
            while (System.nanoTime() < until) {
                command.warmup();
                Thread.sleep(5);
            }
            TempoConsole.flush();
        } finally {
            System.setErr(original);
        }
        List<String> lines = new ArrayList<>();
        for (String line : captured.toString(StandardCharsets.UTF_8).split("\n")) {
            if (line.contains("no path was found")) {
                lines.add(line.strip());
            }
        }
        return lines;
    }

    /**
     * warm {@code command} until it has reported {@code want} lines, or is ready where it is to
     * report none; the lines.
     */
    private static List<String> warmUntil(RouteCommand command, int want, String name)
            throws Exception {
        List<String> lines = new ArrayList<>();
        long deadline = System.nanoTime() + 60_000_000_000L;
        while (lines.size() < want || (want == 0 && !command.warmProgress().ready())) {
            assertTrue(System.nanoTime() < deadline, name + ": the warm-up lands");
            lines.addAll(warmFor(command, 0.05));
        }
        return lines;
    }

    /** the fixture's route with the legs of case {@code c}, as a standalone command. */
    private RouteCommand commandFor(JsonObject c) {
        JsonObject route = FIXTURE.getAsJsonObject("route");
        JsonArray start = route.getAsJsonArray("start");
        JsonArray avoid = route.getAsJsonArray("avoid");
        Composer composer = Composer.startAt(wpiPose(start.get(0).getAsDouble(),
                start.get(1).getAsDouble(), start.get(2).getAsDouble()))
            .originAlliance(Alliance.NEUTRAL)
            .avoid(Region.rectangle(avoid.get(0).getAsDouble(), avoid.get(1).getAsDouble(),
                avoid.get(2).getAsDouble(), avoid.get(3).getAsDouble()));
        for (JsonElement legElement : c.getAsJsonArray("legs")) {
            JsonObject leg = legElement.getAsJsonObject();
            JsonArray to = leg.getAsJsonArray("to");
            composer.to(to.get(0).getAsDouble(), to.get(1).getAsDouble())
                .arrival(leg.get("stop").getAsBoolean() ? Arrival.STOP : Arrival.THROUGH);
        }
        pose = new Pose2d(start.get(0).getAsDouble(), start.get(1).getAsDouble(),
            Rotation2d.fromRadians(start.get(2).getAsDouble()));
        RouteCommand command = new RouteCommand(new Subsystem() {}, () -> pose,
            ignored -> {}, ignored -> {}, () -> {
                TempoAuto auto = ComposerAccess.newRuntime(composer);
                ComposerAccess.robotPlanning(auto, 0.0015);
                return auto;
            }, RouteCommand.ResetPolicy.AUTHORED, () -> clock, harness.scheduler.neutral());
        command.setName(FIXTURE.get("auto").getAsString());
        return command;
    }

    private static List<String> wanted(JsonObject c) {
        List<String> want = new ArrayList<>();
        for (JsonElement line : c.getAsJsonArray("lines")) {
            want.add(line.getAsString());
        }
        return sorted(want);
    }

    private static List<String> sorted(List<String> lines) {
        List<String> copy = new ArrayList<>(lines);
        java.util.Collections.sort(copy);
        return copy;
    }

    @Test
    void theWarmUpSaysOnceWhichPlansFoundNoRoute() throws Exception {
        for (JsonElement element : FIXTURE.getAsJsonArray("cases")) {
            JsonObject c = element.getAsJsonObject();
            String name = c.get("name").getAsString();
            RouteCommand command = commandFor(c);
            List<String> want = wanted(c);
            assertEquals(want, sorted(warmUntil(command, want.size(), name)), name);
            // long enough for the warm-up to ask for a failed first plan again
            assertEquals(List.of(), warmFor(command, 1.3), name + ": a line was printed again");
            // a runtime built afresh says it again, once
            command.dropWarmup();
            assertEquals(want, sorted(warmUntil(command, want.size(), name)),
                name + ": built afresh");
        }
    }

    @Test
    void aRunAskingAheadOfTheRoutesStartReadsAndPrintsNothing() throws Exception {
        String enabledCase = FIXTURE.get("enabledCase").getAsString();
        for (JsonElement element : FIXTURE.getAsJsonArray("cases")) {
            JsonObject c = element.getAsJsonObject();
            String name = c.get("name").getAsString();
            if (!name.equals(enabledCase)) {
                continue;
            }
            RouteCommand command = commandFor(c);
            // a running Setlist asks ahead for a later route on its enabled loops
            int asked = 0;
            PrintStream original = System.err;
            ByteArrayOutputStream captured = new ByteArrayOutputStream();
            System.setErr(new PrintStream(captured, true, StandardCharsets.UTF_8));
            try {
                long until = System.nanoTime() + 2_500_000_000L;
                while (System.nanoTime() < until) {
                    asked += command.planAheadOfStart() ? 1 : 0;
                    Thread.sleep(5);
                }
                TempoConsole.flush();
            } finally {
                System.setErr(original);
            }
            assertTrue(asked > 0, name + ": the run asked ahead for the route");
            assertTrue(!captured.toString(StandardCharsets.UTF_8).contains("no path was found"),
                name + ": printed on an enabled loop");
            // each group is given once a runtime, so the lines the disabled warm-up now
            // prints were not read before
            List<String> want = wanted(c);
            assertTrue(!want.isEmpty());
            assertEquals(want, sorted(warmUntil(command, want.size(), name)), name);
        }
    }
}
