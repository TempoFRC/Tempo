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
import com.tempo.Composer;
import com.tempo.FollowerGains;
import com.tempo.Region;
import com.tempo.ReplanSettings;
import com.tempo.Tempo;
import com.tempo.TempoAuto;
import com.tempo.TrajectoryConstraints;
import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import com.tempo.internal.AutoCoordination;
import com.tempo.internal.Background;
import com.tempo.internal.ComposerAccess;
import com.tempo.internal.FirstPlanSources;
import com.tempo.internal.TempoConsole;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj2.command.Subsystem;
import java.io.ByteArrayOutputStream;
import java.io.PrintStream;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/**
 * {@link RouteCommand#planSource()} reports what the core's first leg drove: the warm-up's plan
 * where the robot stands within the arrival tolerance of the start, and a live plan naming why
 * otherwise, in the words and cases of {@code tests/fixtures/api/firstPlanSource.json}, which
 * Python and C++ read too.
 */
class FirstPlanSourceTest {
    private static final JsonObject FIXTURE = fixture();

    @TempDir Path scratch;
    private Pose2d pose = new Pose2d();
    private SetlistHarness harness;
    private double clock;

    private static JsonObject fixture() {
        Path path = Path.of(System.getProperty("user.dir")).resolve("..")
            .resolve("tests/fixtures/api/firstPlanSource.json");
        try {
            return JsonParser.parseString(Files.readString(path)).getAsJsonObject();
        } catch (java.io.IOException error) {
            throw new AssertionError(error);
        }
    }

    @BeforeEach
    void setUp() throws Exception {
        JsonObject route = FIXTURE.getAsJsonObject("route");
        JsonObject field = route.getAsJsonObject("pack");
        Path pack = scratch.resolve("pack.toml");
        Files.writeString(pack, """
            [meta]
            name = "FirstPlanSource"
            year = 2026
            schemaVersion = 1
            tempoVersion = "^1.0"
            [field]
            lengthM = %s
            widthM = %s
            origin = "alwaysBlue"
            [mirroring.alliance]
            strategy = "centerRotate"
            fieldCenterM = [10.0, 10.0]
            [mirroring.naming]
            allianceSwaps = []
            symmetrySwaps = []
            """.formatted(field.get("lengthM").getAsDouble(), field.get("widthM").getAsDouble()));
        Tempo.configureForTesting(TestConfigs.exact(ReplanSettings.defaults(),
            TrajectoryConstraints.defaults(), FollowerGains.defaults(),
            RobotFootprint.circle(route.get("footprintCircleM").getAsDouble())), pack);
        Background.loopWaitsForTesting(false);
        harness = new SetlistHarness();
    }

    @AfterEach
    void tearDown() {
        harness.close();
        Background.loopWaitsForTesting(null);
        Tempo.resetForTesting();
    }

    @Test
    void theLabelsAreTheFixturesWords() {
        JsonObject labels = FIXTURE.getAsJsonObject("labels");
        assertEquals(null, FirstPlanSources.label(0));
        for (String code : labels.keySet()) {
            assertEquals(labels.get(code).getAsString(),
                FirstPlanSources.label(Integer.parseInt(code)), "code " + code);
        }
        assertEquals(null, FirstPlanSources.label(labels.size() + 1));
    }

    /** the fixture's start pose moved by {@code offset}: x m, y m, heading rad. */
    private static Pose2d placed(JsonArray start, JsonArray offset) {
        return new Pose2d(start.get(0).getAsDouble() + offset.get(0).getAsDouble(),
            start.get(1).getAsDouble() + offset.get(1).getAsDouble(),
            Rotation2d.fromRadians(start.get(2).getAsDouble() + offset.get(2).getAsDouble()));
    }

    @Test
    void theCommandReportsWhatTheCoreDrove() throws Exception {
        JsonObject route = FIXTURE.getAsJsonObject("route");
        JsonArray start = route.getAsJsonArray("start");
        JsonArray to = route.getAsJsonArray("to");
        for (JsonElement element : FIXTURE.getAsJsonArray("cases")) {
            JsonObject c = element.getAsJsonObject();
            String name = c.get("name").getAsString();
            JsonArray offset = c.getAsJsonArray("offset");
            Composer composer = Composer.startAt(wpiPose(start.get(0).getAsDouble(),
                    start.get(1).getAsDouble(), start.get(2).getAsDouble()))
                .originAlliance(Alliance.NEUTRAL);
            if (c.has("avoid")) {
                for (JsonElement rect : c.getAsJsonArray("avoid")) {
                    JsonArray r = rect.getAsJsonArray();
                    composer.avoid(Region.rectangle(r.get(0).getAsDouble(),
                        r.get(1).getAsDouble(), r.get(2).getAsDouble(), r.get(3).getAsDouble()));
                }
            }
            composer.to(to.get(0).getAsDouble(), to.get(1).getAsDouble());
            pose = placed(start, offset);
            RouteCommand command = new RouteCommand(new Subsystem() {}, () -> pose,
                ignored -> {}, ignored -> {}, () -> {
                    TempoAuto auto = ComposerAccess.newRuntime(composer);
                    ComposerAccess.robotPlanning(auto, 0.0015);
                    return auto;
                }, RouteCommand.ResetPolicy.AUTHORED, () -> clock, harness.scheduler.neutral());
            if (c.has("authoredRoute") && !c.get("authoredRoute").getAsBoolean()) {
                assertEquals(c.get("noRouteLines").getAsInt(), warmWithNoAuthoredRoute(
                    command, placed(start, c.getAsJsonArray("disabled").get(0).getAsJsonObject()
                        .getAsJsonArray("offset")), c.get("livePlans").getAsInt(), name),
                    name + ": lines that say the authored start has no route");
                pose = placed(start, offset);
                assertStartsOn(command, c, name);
                continue;
            }
            if (c.get("warm").getAsBoolean()) {
                long deadline = System.nanoTime() + 60_000_000_000L;
                do {
                    command.warmup();
                    Thread.sleep(5);
                    assertTrue(System.nanoTime() < deadline, name + ": the warm-up lands");
                } while (!command.warmProgress().ready());
            }
            int livePlans = 0;
            if (c.has("disabled")) {
                long landing = System.nanoTime() + 60_000_000_000L;
                for (JsonElement stepElement : c.getAsJsonArray("disabled")) {
                    JsonObject step = stepElement.getAsJsonObject();
                    pose = placed(start, step.getAsJsonArray("offset"));
                    double until = clock + step.get("s").getAsDouble() - 1e-9;
                    while (clock < until) {
                        command.warmup();
                        while (!command.warmProgress().ready()) {
                            assertTrue(System.nanoTime() < landing, name + ": the plans land");
                            Thread.sleep(1);
                            command.warmup();
                        }
                        clock += FIXTURE.get("loopS").getAsDouble();
                    }
                }
                livePlans = c.get("livePlans").getAsInt();
                pose = placed(start, offset);
            }
            if (c.get("warm").getAsBoolean()) {
                assertEquals(livePlans, command.warmedAutoForTesting().coordination()
                    .livePlansAsked(), name + ": plans from the robot's pose");
            }
            assertStartsOn(command, c, name);
        }
    }

    /** start {@code command} and drive until its first leg does: it reports case {@code c}'s source. */
    private void assertStartsOn(RouteCommand command, JsonObject c, String name)
            throws Exception {
        command.initialize(clock);
        long deadline = System.nanoTime() + 60_000_000_000L;
        while (command.auto() == null
                || command.auto().coordination().firstPlanSource() == 0) {
            command.execute();
            clock += 0.02;
            Thread.sleep(2);
            assertTrue(System.nanoTime() < deadline, name + ": the first leg starts");
        }
        String want = FIXTURE.getAsJsonObject("labels")
            .get(c.get("source").getAsString()).getAsString();
        assertEquals(java.util.Optional.of(want), command.planSource(), name);
        command.end(true);
    }

    /**
     * warm {@code command}, whose authored start has no route, with the robot standing at
     * {@code at} until the warm-up has asked for {@code livePlans} plans from the pose and they
     * have landed; how many lines it printed saying a plan found no route.
     */
    private int warmWithNoAuthoredRoute(RouteCommand command, Pose2d at, int livePlans,
            String name) throws Exception {
        PrintStream original = System.err;
        ByteArrayOutputStream captured = new ByteArrayOutputStream();
        System.setErr(new PrintStream(captured, true, StandardCharsets.UTF_8));
        try {
            pose = at;
            long deadline = System.nanoTime() + 60_000_000_000L;
            while (true) {
                assertTrue(System.nanoTime() < deadline, name + ": the pose is planned from");
                command.warmup();
                clock += FIXTURE.get("loopS").getAsDouble();
                Thread.sleep(1);
                // a helper asking again for the authored plan holds the runtime meanwhile
                TempoAuto warmed = command.warmedAutoForTesting();
                if (warmed == null || warmed.coordination().livePlansAsked() < livePlans) {
                    continue;
                }
                assertEquals(livePlans, warmed.coordination().livePlansAsked(), name);
                WarmProgress progress = command.warmProgress();
                if (progress.plansAsked() > 0 && progress.plansLanded() == progress.plansAsked()) {
                    assertTrue(!progress.ready(), name + ": no plan from the authored start");
                    break;
                }
            }
            TempoConsole.flush();
        } finally {
            System.setErr(original);
        }
        int lines = 0;
        for (String line : captured.toString(StandardCharsets.UTF_8).split("\n")) {
            lines += line.contains("no path was found") ? 1 : 0;
        }
        return lines;
    }

    /** the fixture's route, warmed until its plans have landed, as a standalone command. */
    private RouteCommand warmedRoute() throws Exception {
        JsonObject route = FIXTURE.getAsJsonObject("route");
        JsonArray start = route.getAsJsonArray("start");
        JsonArray to = route.getAsJsonArray("to");
        Composer composer = Composer.startAt(wpiPose(start.get(0).getAsDouble(),
                start.get(1).getAsDouble(), start.get(2).getAsDouble()))
            .originAlliance(Alliance.NEUTRAL)
            .to(to.get(0).getAsDouble(), to.get(1).getAsDouble());
        pose = wpiPose(start.get(0).getAsDouble(), start.get(1).getAsDouble(),
                start.get(2).getAsDouble());
        RouteCommand command = new RouteCommand(new Subsystem() {}, () -> pose,
            ignored -> {}, ignored -> {}, () -> {
                TempoAuto auto = ComposerAccess.newRuntime(composer);
                ComposerAccess.robotPlanning(auto, 0.0015);
                return auto;
            }, RouteCommand.ResetPolicy.AUTHORED, () -> clock, harness.scheduler.neutral());
        long deadline = System.nanoTime() + 60_000_000_000L;
        do {
            command.warmup();
            Thread.sleep(5);
            assertTrue(System.nanoTime() < deadline, "the warm-up lands");
        } while (!command.warmProgress().ready());
        return command;
    }

    private static double part(JsonElement named, double value) {
        if (named.isJsonNull()) {
            return value;
        }
        return switch (named.getAsString()) {
            case "nan" -> Double.NaN;
            case "inf" -> Double.POSITIVE_INFINITY;
            case "-inf" -> Double.NEGATIVE_INFINITY;
            default -> throw new AssertionError(named);
        };
    }

    /**
     * a drivetrain that reports a pose that is not finite, as one may before it knows where it
     * is, has nothing planned from it and nothing thrown, and a robot then standing at the
     * start drives the warmed plan.
     */
    @Test
    void aPoseThatIsNotFinitePlansNothingAndThrowsNothing() throws Exception {
        JsonArray start = FIXTURE.getAsJsonObject("route").getAsJsonArray("start");
        JsonArray poses = FIXTURE.getAsJsonArray("notFinitePoses");
        assertEquals(10, poses.size());
        for (JsonElement element : poses) {
            JsonArray bad = element.getAsJsonArray();
            RouteCommand command = warmedRoute();
            pose = new Pose2d(part(bad.get(0), start.get(0).getAsDouble()),
                part(bad.get(1), start.get(1).getAsDouble()),
                new Rotation2d(part(bad.get(2), start.get(2).getAsDouble())));
            double until = clock + FIXTURE.get("notFiniteS").getAsDouble();
            while (clock < until) {
                command.warmup();
                clock += FIXTURE.get("loopS").getAsDouble();
            }
            AutoCoordination warmed = command.warmedAutoForTesting().coordination();
            assertEquals(0, warmed.livePlansAsked(), bad.toString());
            assertTrue(warmed.livePosesReported() > 0, bad + ": passed to the core");
            pose = wpiPose(start.get(0).getAsDouble(), start.get(1).getAsDouble(),
                start.get(2).getAsDouble());
            JsonObject atStart = new JsonObject();
            atStart.addProperty("source", "1");
            assertStartsOn(command, atStart, bad.toString());
        }
    }

    /**
     * once the core says a pose is settled the warm-up passes it on once in
     * {@code everyLoops} loops, and again on the loop it moves.
     */
    @Test
    void aSettledPoseIsNotReportedAgainUntilItMoves() throws Exception {
        JsonObject settled = FIXTURE.getAsJsonObject("settled");
        assertEquals(settled.get("withinM").getAsDouble(), AutoCoordination.SETTLED_WITHIN_M);
        assertEquals(settled.get("withinRad").getAsDouble(), AutoCoordination.SETTLED_WITHIN_RAD);
        assertEquals(settled.get("everyLoops").getAsInt(), AutoCoordination.SETTLED_EVERY_LOOPS);
        assertEquals(settled.get("readEveryLoops").getAsInt(),
            AutoCoordination.SETTLED_READ_EVERY_LOOPS);
        JsonArray start = FIXTURE.getAsJsonObject("route").getAsJsonArray("start");
        RouteCommand command = warmedRoute();
        double loopS = FIXTURE.get("loopS").getAsDouble();
        pose = new Pose2d(start.get(0).getAsDouble(), start.get(1).getAsDouble() + 0.30,
            new Rotation2d(start.get(2).getAsDouble()));
        AutoCoordination warmed = command.warmedAutoForTesting().coordination();
        long deadline = System.nanoTime() + 60_000_000_000L;
        // until the plan from the pose has landed and the core has called the pose settled
        int before = -1;
        while (before != warmed.livePosesReported() || !command.warmProgress().ready()
                || warmed.livePlansAsked() == 0) {
            assertTrue(System.nanoTime() < deadline, "the pose settles");
            before = warmed.livePosesReported();
            command.warmup();
            clock += loopS;
            Thread.sleep(1);
        }
        int loops = settled.get("loops").getAsInt();
        int every = settled.get("everyLoops").getAsInt();
        for (int loop = 0; loop < loops; loop++) {
            command.warmup();
            clock += loopS;
        }
        int reported = warmed.livePosesReported() - before;
        assertTrue(reported >= loops / every - 1 && reported <= loops / every + 1,
            reported + " poses reported over " + loops + " loops");
        assertEquals(1, warmed.livePlansAsked());
        pose = new Pose2d(pose.getX() + 2.0 * settled.get("withinM").getAsDouble(), pose.getY(),
            pose.getRotation());
        before = warmed.livePosesReported();
        for (int loop = 0; loop < settled.get("readEveryLoops").getAsInt(); loop++) {
            command.warmup();
            clock += loopS;
        }
        assertEquals(before + 1, warmed.livePosesReported(), "a moved pose is reported");
        command.end(true);
    }

    /**
     * only a route that may start its run and keeps the robot's own pose is planned from where
     * the robot rests: one that resets odometry, and one a Setlist reaches after another
     * route, plan from the authored start alone, however long the robot rests off it.
     */
    @Test
    void aRouteThatResetsOrCannotBeFirstPlansFromItsStartAlone() throws Exception {
        JsonObject route = FIXTURE.getAsJsonObject("route");
        JsonArray start = route.getAsJsonArray("start");
        JsonArray to = route.getAsJsonArray("to");
        for (boolean resets : new boolean[] {true, false}) {
            Composer composer = Composer.startAt(wpiPose(start.get(0).getAsDouble(),
                    start.get(1).getAsDouble(), start.get(2).getAsDouble()))
                .originAlliance(Alliance.NEUTRAL)
                .resetOdometry(resets)
                .to(to.get(0).getAsDouble(), to.get(1).getAsDouble());
            pose = new Pose2d(start.get(0).getAsDouble(), start.get(1).getAsDouble() + 0.30,
                Rotation2d.fromRadians(start.get(2).getAsDouble()));
            RouteCommand command = new RouteCommand(new Subsystem() {}, () -> pose,
                ignored -> {}, ignored -> {}, () -> {
                    TempoAuto auto = ComposerAccess.newRuntime(composer);
                    ComposerAccess.robotPlanning(auto, 0.0015);
                    return auto;
                }, resets ? RouteCommand.ResetPolicy.AUTHORED
                    : RouteCommand.ResetPolicy.FORCE_NO_RESET,
                () -> clock, harness.scheduler.neutral());
            long deadline = System.nanoTime() + 60_000_000_000L;
            do {
                command.warmup();
                Thread.sleep(5);
                assertTrue(System.nanoTime() < deadline, "the warm-up lands");
            } while (!command.warmProgress().ready());
            for (int loop = 0; loop < 150; loop++) {
                command.warmup();
                clock += 0.02;
            }
            assertEquals(0, command.warmedAutoForTesting().coordination().livePlansAsked(),
                resets ? "resets odometry" : "cannot be first");
            assertEquals(1, command.warmProgress().plansAsked());
            command.end(true);
        }
    }
}
