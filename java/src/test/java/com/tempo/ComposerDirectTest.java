package com.tempo;

import com.tempo.config.TestConfigs;
import static com.tempo.testcommands.TestCommands.*;

import static com.tempo.TestPoses.wpiPose;

import com.tempo.internal.CorePose;

import edu.wpi.first.math.geometry.Rotation2d;

import edu.wpi.first.math.geometry.Pose2d;

import com.tempo.internal.Point2d;

import static edu.wpi.first.units.Units.Seconds;
import static org.junit.jupiter.api.Assertions.*;

import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import com.tempo.internal.ComposerAccess;
import com.tempo.wpi.Setlist;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.Subsystem;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.OptionalDouble;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.regex.Pattern;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/** contract tests for the directly schedulable, freeze-on-use Composer definition. */
class ComposerDirectTest {
    private static final String PACK = """
        [meta]
        name = "ComposerDirect"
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

    private final Subsystem drive = new Subsystem() {};
    private Path pack;

    @BeforeEach
    void setUp() throws IOException {
        pack = Files.createTempFile("composer-direct-", ".toml");
        Files.writeString(pack, PACK);
        Tempo.configureForTesting(TestConfigs.exact(
            ReplanSettings.defaults(),
            TrajectoryConstraints.defaults(),
            FollowerGains.defaults(),
            RobotFootprint.circle(0.2)), pack);
        Setlist.resetForTesting();
        Setlist.configure(drive, Pose2d::new, p -> {}, s -> {});
        Setlist.setSchedulerForTesting(command -> {});
    }

    @AfterEach
    void tearDown() {
        Setlist.resetForTesting();
        Tempo.resetForTesting();
    }

    @Test
    void primaryCallShapeNeedsNoTerminalConversionAndSchedulesDirectly() {
        Command during = Commands.none();
        Command after = Commands.none();
        Pose2d start = wpiPose(1, 2, 0.25);

        Composer route = Composer.startAt(start)
            .to(new Point2d(3, 2))
            .run(0, 1, during)
            .runAfter(after)
            .to(wpiPose(5, 4, Math.PI / 2));

        List<Command> occurrences = new ArrayList<>();
        Setlist.setSchedulerForTesting(body -> occurrences.add(exported(body)));
        assertFalse(route.isFrozen());
        route.schedule();
        route.schedule();
        assertTrue(route.isFrozen());
        assertEquals(2, occurrences.size());
        assertSame(occurrences.get(0), occurrences.get(1));

        Composer alias = Tempo.composer(start).to(new Point2d(2, 2));
        assertEquals(CorePose.of(start), alias.routeSectionForTesting().authoredEntry());
    }

    /**
     * a live pose on the field whose heading is not a number: the connecting drive refuses as
     * the core's {@code connector} authoring query refuses that pose, an
     * {@code IllegalStateException} with the query's own text.
     */
    @Test
    void aConnectingDriveFromAHeadingThatIsNotANumberRefusesAsTheConnectorQuery() {
        Composer next = Composer.startAt(wpiPose(6, 2, 0)).to(new Point2d(8, 2));
        ComposerAccess.Occurrence occurrence = next.occurrenceForTesting();
        CorePose start = new CorePose(5, 3, Double.NaN);
        IllegalStateException query = assertThrows(IllegalStateException.class,
            () -> CoreAuthoring.connector(start, occurrence.routeSection().authoredEntry(), false,
                Speed.FULL.of(Tempo.config())));
        assertEquals("connector poses must contain three finite numbers", query.getMessage());
        RuntimeException refused = assertThrows(RuntimeException.class,
            () -> occurrence.connector(start));
        assertEquals(IllegalStateException.class, refused.getClass());
        assertEquals(query.getMessage(), refused.getMessage());
    }

    /**
     * a connecting drive under a config whose route settings the core refuses (a replan
     * threshold that is not a number), to a route that reads its target as it starts: a start
     * off the field refuses as the {@code connector} query refuses it, and a drive from the
     * field is made and refuses as its runtime is built, where the core cannot read the
     * threshold Gson spells in the drive's serialized route.
     */
    @Test
    void aConnectingDriveUnderARefusedConfigRefusesAsItsSerializedRouteReads() {
        TempoConfig good = TestConfigs.exact(ReplanSettings.defaults(),
            TrajectoryConstraints.defaults(), FollowerGains.defaults(), RobotFootprint.circle(0.4));
        Composer next = Composer.startAt(wpiPose(6, 2, 0))
            .to(() -> new edu.wpi.first.math.geometry.Translation2d(8, 2));
        Tempo.configureForTesting(good, pack);
        ComposerAccess.Occurrence occurrence = next.occurrenceForTesting();
        Tempo.configureForTesting(TestConfigs.withReplanSettings(good, new ReplanSettings(true, Double.NaN, 0.1, 0.25, false, ReplanMode.REJOIN_PATH)), pack);

        IllegalArgumentException off = assertThrows(IllegalArgumentException.class,
            () -> occurrence.connector(new CorePose(-30, 2, 0)));
        assertEquals("route start pose x = -30.0 m is off the field; the pack is 20.000 x"
            + " 20.000 m and a route coordinate may sit at most 0.400 m (one robot"
            + " circumradius) outside it. Check for transposed x/y, centimetres, or inches",
            off.getMessage());

        ComposerAccess.Occurrence drive = occurrence.connector(new CorePose(5, 3, 0.2));
        TempoException refused = assertThrows(TempoException.class,
            () -> drive.runtimeFactory().apply(null).runtimeStartPose());
        assertEquals("the Tempo core rejected this route: route json: expected value at line 1"
            + " column 217; this is a Tempo bug, please report the route and the log",
            refused.getMessage());
    }

    @Test
    void scheduleAndNestingPreparationFreezeSeparately() {
        Composer scheduled = Composer.startAt(wpiPose(0, 0, 0)).to(new Point2d(1, 0));
        scheduled.schedule();
        assertTrue(scheduled.isFrozen());

        Composer nested = Composer.startAt(wpiPose(2, 0, 0)).to(new Point2d(3, 0));
        nested.prepareForNesting();
        assertTrue(nested.isFrozen());
    }

    @Test
    void failedValidationLeavesTheSameDefinitionAuthorable() {
        Composer route = Composer.startAt(wpiPose(0, 0, 0));

        IllegalStateException error = assertThrows(
            IllegalStateException.class, route::prepareForNesting);
        assertTrue(error.getMessage().contains("at least one"));
        assertFalse(route.isFrozen());

        route.to(new Point2d(1, 0));
        route.prepareForNesting();
        assertTrue(route.isFrozen());
    }

    @Test
    void everyAuthoringLayerRejectsMutationAfterFreeze() {
        Composer route = Composer.startAt(wpiPose(0, 0, 0));
        route.to(new Point2d(1, 0));
        route.prepareForNesting();

        assertFrozen(() -> route.originAlliance(Alliance.RED));
        assertFrozen(() -> route.resetOdometry(true));
        assertFrozen(() -> route.preplanAhead(4));
        assertFrozen(() -> route.speed(Speed.FULL));
        assertFrozen(() -> route.avoid(Region.circle(4, 4, 0.2)));
        assertFrozen(() -> route.ignore(Zone.named("anything")));
        assertFrozen(() -> route.runBefore(Commands.none()));
        assertFrozen(() -> route.run(0, 1, Commands.none()));
        assertFrozen(() -> route.runAfter(Commands.none()));
        assertFrozen(() -> route.speed(Speed.HALF));
        assertFrozen(() -> route.arrival(Arrival.STOP));
        assertFrozen(() -> route.rotationTarget(1.0, Angles.deg(90)));
        assertFrozen(() -> route.rotationTarget(0.5, Angles.deg(30)));
        assertFrozen(() -> route.aimTarget(new edu.wpi.first.math.geometry.Translation2d(9, 9)));
        assertFrozen(() -> route.stayWithin(Region.circle(0, 0, 2)));
        assertFrozen(() -> route.giveUpAfter(Seconds.of(1)));
        assertFrozen(() -> route.to(new Point2d(2, 0)));

    }

    @Test
    void eachOccurrenceGetsFreshRuntimeAndInterruptedDefinitionIsReusable() {
        Composer route = Composer.startAt(wpiPose(0, 0, 0))
            .to(new Point2d(1, 0))
            .run(0, 1, Commands.none());
        route.prepareForNesting();

        TempoAuto first = route.newRuntimeForTesting();
        TempoAuto second = route.newRuntimeForTesting();
        assertNotSame(first, second);
        assertEquals(-1, first.currentSegment());
        assertEquals(-1, second.currentSegment());

        first.tick(CorePose.of(wpiPose(0, 0, 0)), 0.0);
        first.cancel();
        TempoAuto afterInterruption = route.newRuntimeForTesting();
        assertNotSame(first, afterInterruption);
        assertEquals(-1, afterInterruption.currentSegment());
        assertTrue(route.isFrozen());

        assertNotSame(route.newRuntimeForTesting(), route.newRuntimeForTesting(),
            "the frozen definition must retain a fresh runtime closure");
    }

    @Test
    void missingBindingsFailBeforeDirectScheduleFreezes() {
        Composer route = Composer.startAt(wpiPose(0, 0, 0)).to(new Point2d(1, 0));
        Setlist.resetForTesting();

        IllegalStateException error = assertThrows(IllegalStateException.class, route::schedule);
        assertTrue(error.getMessage().contains("Setlist.configure"));
        assertFalse(route.isFrozen());

        route.to(new Point2d(2, 0));
        Setlist.configure(drive, Pose2d::new, p -> {}, s -> {});
        Setlist.setSchedulerForTesting(command -> {});
        route.schedule();
        assertTrue(route.isFrozen());
    }

    @Test
    void routeMetadataIsImmutableStableAndTruthfulAboutDynamicHeading() {
        Pose2d entry = wpiPose(1, 2, 0.25);
        Composer staticRoute = Composer.startAt(entry)
            .originAlliance(Alliance.NEUTRAL)
            .to(wpiPose(4, 5, Math.PI / 2));

        ComposerAccess.RouteSection first = staticRoute.routeSectionForTesting();
        ComposerAccess.RouteSection second = staticRoute.routeSectionForTesting();
        assertSame(first, second, "freezing publishes one stable immutable route section");
        assertEquals(CorePose.of(entry), first.authoredEntry());
        assertEquals(new Point2d(4, 5), first.finalTranslation());
        assertEquals(OptionalDouble.of(Math.PI / 2), first.staticExitHeadingRad());
        assertEquals(Alliance.NEUTRAL, first.originAlliance());
        assertFalse(first.mirrors());
        assertSame(drive, first.driveOwnerIdentity());
        assertEquals(first.definitionIdentity(), second.definitionIdentity());

        Composer dynamicRoute = Composer.startAt(wpiPose(0, 0, 0))
            .to(new Point2d(2, 0))
            .aimTarget(new edu.wpi.first.math.geometry.Translation2d(9, 9));
        ComposerAccess.RouteSection dynamic = dynamicRoute.routeSectionForTesting();
        assertEquals(new Point2d(2, 0), dynamic.finalTranslation());
        assertTrue(dynamic.staticExitHeadingRad().isEmpty());
    }

    /**
     * the core starts the legs after a leg that a reactive aim alone steers at the heading
     * the aim left, so a holding last leg that carry reaches has no fixed end. A keyframe, a
     * leg facing travel or a leg on a differential base stops the carry.
     */
    /** the shared table of which first legs require no heading, read by all three bindings. */
    @Test
    void everySharedWaypointHeadingClassifiesAsRecorded() throws IOException {
        com.google.gson.JsonArray rows = com.google.gson.JsonParser.parseString(Files.readString(
                Path.of("../tests/fixtures/sequencing/routeJoins.json")))
            .getAsJsonObject().getAsJsonArray("waypointHeadings");
        assertFalse(rows.isEmpty());
        for (com.google.gson.JsonElement element : rows) {
            com.google.gson.JsonObject row = element.getAsJsonObject();
            com.google.gson.JsonObject leg = row.getAsJsonObject("leg");
            Composer route = Composer.startAt(wpiPose(2, 4, 0));
            if (leg.get("heading").isJsonNull()) {
                route.to(5, 4);
            } else {
                route.to(5, 4, edu.wpi.first.math.geometry.Rotation2d.fromRadians(
                    leg.get("heading").getAsDouble()));
            }
            if (leg.has("rotationTarget")) {
                com.google.gson.JsonArray target = leg.getAsJsonArray("rotationTarget");
                route.rotationTarget(target.get(0).getAsDouble(), target.get(1).getAsDouble());
            }
            assertEquals(row.get("classify").getAsString().equals("free"),
                route.routeSectionForTesting().entryHeadingFree(), row.get("name").getAsString());
        }
    }

    @Test
    void aHoldingLegAfterAReactiveAimHasNoFixedExitHeading() {
        edu.wpi.first.math.geometry.Translation2d hub = new edu.wpi.first.math.geometry.Translation2d(9, 9);
        assertTrue(Composer.startAt(wpiPose(0, 0, 0.25))
            .to(new Point2d(2, 0)).aimTarget(hub)
            .to(new Point2d(3, 0))
            .to(new Point2d(4, 0))
            .routeSectionForTesting().staticExitHeadingRad().isEmpty());
        assertEquals(OptionalDouble.of(1.0), Composer.startAt(wpiPose(0, 0, 0.25))
            .to(new Point2d(2, 0)).aimTarget(hub)
            .to(wpiPose(3, 0, 1.0))
            .to(new Point2d(4, 0))
            .routeSectionForTesting().staticExitHeadingRad());
        assertEquals(OptionalDouble.of(0.25), Composer.startAt(wpiPose(0, 0, 0.25))
            .to(new Point2d(2, 0)).aimTarget(hub)
            .to(new Point2d(3, 0)).facingTravel()
            .to(new Point2d(4, 0))
            .routeSectionForTesting().staticExitHeadingRad());
        Control tank = Control.ofBase(Control.Base.DIFFERENTIAL, 0.0, 0.6);
        assertEquals(OptionalDouble.of(0.25), Composer.startAt(wpiPose(0, 0, 0.25))
            .to(new Point2d(2, 0)).aimTarget(hub)
            .to(new Point2d(3, 0)).control(tank)
            .to(new Point2d(4, 0)).control(Control.standard())
            .routeSectionForTesting().staticExitHeadingRad());
        assertEquals(OptionalDouble.of(0.25), Composer.startAt(wpiPose(0, 0, 0.25))
            .to(new Point2d(2, 0)).aimTarget(hub)
            .to(new Point2d(3, 0)).control(tank)
            .routeSectionForTesting().staticExitHeadingRad());
        // a differential leg follows its path's heading, so it refuses an aim outright.
        Composer tankAim = Composer.startAt(wpiPose(0, 0, 0.25))
            .control(tank)
            .to(new Point2d(2, 0)).aimTarget(hub)
            .to(new Point2d(3, 0)).control(Control.standard());
        assertThrows(IllegalStateException.class, tankAim::routeSectionForTesting);
    }

    @Test
    void allianceSourceIsNotInvokedUntilRuntimeMirroringNeedsIt() {
        AtomicInteger calls = new AtomicInteger();
        com.tempo.internal.LiveAlliance.sourceForTesting(() -> {
            calls.incrementAndGet();
            return Alliance.RED;
        });
        Composer route = Composer.startAt(wpiPose(0, 0, 0))
            .originAlliance(Alliance.BLUE)
            .to(new Point2d(1, 0));

        route.routeSectionForTesting();
        assertEquals(0, calls.get(), "freezing route metadata must not invoke the supplier");

        route.newRuntimeForTesting().runtimeStartPose();
        assertEquals(1, calls.get(), "runtime mirroring resolves the alliance lazily");
    }

    @Test
    void publicComposerAndSetlistSurfaceContainsNoRuntimeBridge() throws IOException {
        List<String> surface = Files.readAllLines(
            Path.of("..", "tests/fixtures/api/java.txt"));
        List<String> forbiddenTokens = List.of(
            "prepareSetlistOccurrence",
            "SetlistOccurrence",
            "RouteSection",
            "runtimeFactory",
            "Supplier<TempoAuto>",
            "public Definition",
            "public freeze",
            "driveOwnerIdentity",
            "scheduleComposer");
        Pattern renamedBridge = Pattern.compile(
            "(?i)(occurrence|runtime).*(factory|supplier)|(?:factory|supplier).*TempoAuto");

        List<String> bad = surface.stream()
            .filter(line -> line.startsWith("com.tempo.Composer ::")
                || line.startsWith("com.tempo.wpi.Setlist ::"))
            .filter(line -> forbiddenTokens.stream().anyMatch(line::contains)
                || renamedBridge.matcher(line).find())
            .toList();

        assertTrue(bad.isEmpty(), () -> "public runtime bridges leaked into the fixture: " + bad);
    }

    private static void assertFrozen(org.junit.jupiter.api.function.Executable mutation) {
        IllegalStateException error = assertThrows(IllegalStateException.class, mutation);
        assertTrue(error.getMessage().toLowerCase().contains("frozen"), error::getMessage);
    }
}
