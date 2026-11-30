package com.tempo;

import com.tempo.config.TestConfigs;
import static com.tempo.testcommands.TestCommands.*;

import static com.tempo.TestPoses.wpiPose;

import com.tempo.internal.CorePose;
import edu.wpi.first.math.geometry.Pose2d;

import com.tempo.internal.Point2d;

import static edu.wpi.first.units.Units.Seconds;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * {@link Composer} applies each leg option to the preceding {@code to(...)} call.
 * a subsequent {@code to(...)} starts a new leg without consuming a pending option draft.
 */
class LegOrderTest {

    private static final String PACK = """
        [meta]
        name = "LegOrderTest"
        year = 2026
        schemaVersion = 1
        tempoVersion = "^1.0"

        [field]
        lengthM = 20.0
        widthM = 20.0
        origin = "alwaysBlue"

        # A real zone id, so a trigger leaf can be authored here at all: an id
        # absent from the loaded pack is now refused while authoring.
        [[field.zones]]
        id = "bay"
        type = "rectangle"
        minM = [12.0, 12.0]
        maxM = [14.0, 14.0]

        [mirroring.alliance]
        strategy = "centerRotate"
        fieldCenterM = [10.0, 10.0]

        [mirroring.naming]
        allianceSwaps = []
        symmetrySwaps = []
        """;

    private Path packPath;
    private final edu.wpi.first.wpilibj2.command.Subsystem drive =
        new edu.wpi.first.wpilibj2.command.Subsystem() {};

    @BeforeEach
    void setUp() throws IOException {
        packPath = Files.createTempFile("leg-order-", ".toml");
        Files.writeString(packPath, PACK);
        com.tempo.wpi.Setlist.resetForTesting();
        com.tempo.wpi.Setlist.configure(
            drive, Pose2d::new, p -> {}, s -> {});
        Tempo.configureForTesting(
            TestConfigs.exact(
                ReplanSettings.defaults(),
                TrajectoryConstraints.defaults(),
                FollowerGains.defaults(),
                RobotFootprint.circle(0.46)),
            packPath);
    }

    @AfterEach
    void tearDown() throws IOException {
        com.tempo.wpi.Setlist.resetForTesting();
        Tempo.resetForTesting();
        if (packPath != null) {
            Files.deleteIfExists(packPath);
        }
    }

    private static Composer route() {
        return Composer.startAt(wpiPose(1, 1, 0)).originAlliance(Alliance.NEUTRAL);
    }

    // the junction reads forwards

    @Test
    void stopAtEndStopsAtTheLegItFollows() {
        // "stop at A" is recorded on the wire as "B was entered through a stop",
        // because that is the segment whose entry speed it constrains. The
        // authoring surface must not leak that inversion.
        List<Composer.SegmentSpec> segments = route()
            .to(3, 1).arrival(Arrival.STOP)
            .to(5, 1)
            .build().segmentsView();

        assertEquals(2, segments.size());
        assertNull(segments.get(0).junctionFromPrevious(),
            "the first leg is entered from the start pose, never through a junction");
        assertTrue(segments.get(1).junctionFromPrevious() instanceof Junction.Stop);
    }

    @Test
    void blendThroughAndWaitAtEndBindToTheirOwnLeg() {
        List<Composer.SegmentSpec> segments = route()
            .to(3, 1).junction(com.tempo.Junction.smooth(0.6))
            .to(5, 1).arrival(Arrival.pause(Units.Seconds.of(1.5)))
            .to(7, 1)
            .build().segmentsView();

        assertEquals(new Junction.Smooth(0.6), segments.get(1).junctionFromPrevious());
        assertEquals(new Junction.Wait(1.5), segments.get(2).junctionFromPrevious());
    }

    @Test
    void anExitJunctionOnTheLastLegAffectsNothing() {
        // nothing follows it, so there is no entry for it to constrain. It must not
        // silently wrap onto leg 0.
        List<Composer.SegmentSpec> segments = route()
            .to(3, 1)
            .to(5, 1).arrival(Arrival.STOP)
            .build().segmentsView();

        assertEquals(2, segments.size());
        assertNull(segments.get(0).junctionFromPrevious());
    }

    // hooks and completion bind to the leg they follow

    @Test
    void hooksAttachToTheLegTheyFollowNotTheNextOne() {
        Command before = Commands.none();
        Command during = Commands.none();
        Command arrive = Commands.none();

        List<Composer.SegmentSpec> segments = route()
            .to(3, 1).runBefore(before).run(0, 1, during).runAfter(arrive)
            .to(5, 1)
            .build().segmentsView();

        assertEquals(List.of(before), commands(segments.get(0).runBefore()));
        assertEquals(List.of(during),
            segments.get(0).timedTriggers().stream().map(TimedTrigger::command).toList());
        assertEquals(List.of(arrive), commands(segments.get(0).runAfter()));
        assertTrue(commands(segments.get(1).runBefore()).isEmpty());
        assertTrue(segments.get(1).timedTriggers().isEmpty());
        assertTrue(commands(segments.get(1).runAfter()).isEmpty());
    }

    @Test
    void completionOptionsBindToTheLegTheyFollow() {
        Command fallback = Commands.none();
        java.util.function.BooleanSupplier trigger = () -> true;

        List<Composer.SegmentSpec> segments = route()
            .to(3, 1)
                .giveUpAfter(Units.Seconds.of(2.5))
                .runOnFailure(fallback)
                .endWhen(trigger)
                .arriveWithin(Units.Inches.of(1), Units.Degrees.of(2))
            .to(5, 1)
            .build().segmentsView();

        Composer.SegmentSpec first = segments.get(0);
        assertEquals(2.5, first.failCaseTimeoutS(), 1e-9);
        assertSame(fallback, exported(first.failCaseFallback()));
        assertSame(trigger, first.until());
        assertEquals(0.0254, first.translationToleranceM(), 1e-9);
        assertEquals(Math.toRadians(2), first.rotationToleranceRad(), 1e-9);

        Composer.SegmentSpec second = segments.get(1);
        assertNull(second.failCaseTimeoutS());
        assertNull(exported(second.failCaseFallback()));
        assertNull(second.until());
        assertNull(second.translationToleranceM());
    }

    @Test
    void aimBindsToTheLegItFollows() {
        List<Composer.SegmentSpec> segments = route()
            .to(3, 1).aimTarget(new edu.wpi.first.math.geometry.Translation2d(9, 9))
            .to(5, 1)
            .build().segmentsView();

        assertEquals(1, segments.get(0).aims().size());
        assertTrue(segments.get(1).aims().isEmpty());
    }

    // authoring shapes the surface rejects

    @Test
    void anOptionBeforeAnyLegSaysWhatToDo() {
        Composer composer = route();
        // sticky options (ending included) are legal before the first leg; they set route
        // state. Per-leg one-shots still need a leg and say so:
        composer.arrival(Arrival.STOP);

        assertThrows(IllegalStateException.class,
            () -> route().run(0, 1, Commands.none()));
        assertThrows(IllegalStateException.class,
            () -> route().giveUpAfter(Units.Seconds.of(1)));
    }

    @Test
    void onFailureWithoutADeadlineArmsOnAStallAlone() {
        Command fallback = Commands.none();
        Composer.SegmentSpec spec = route().to(3, 1).runOnFailure(fallback)
            .build().segmentsView().get(0);
        assertSame(fallback, exported(spec.failCaseFallback()));
        assertNull(spec.failCaseTimeoutS(), "only a stall can fire it");
    }

    @Test
    void theFinalLegIsCommittedByBuildingRatherThanNeedingATerminator() {
        // freezing closes the open leg, so a route ends without a terminator call whose
        // only job is to say "that is the end of that leg".
        assertEquals(1, route().to(3, 1).run(0, 1, Commands.none())
            .build().segmentsView().size());
    }

    // run: two typed whens

    @Test
    void progressAndMatchTimeLandOnTheModesTheyName() {
        Command atProgress = Commands.none();
        Command atClock = Commands.none();

        List<TimedTrigger> triggers = route()
            .to(3, 1)
                .run(Condition.progress(0.75), atProgress)
                .run(Condition.matchTime(Units.Seconds.of(5)), atClock)
            .build().segmentsView().get(0).timedTriggers();

        assertEquals(2, triggers.size());
        assertSame(atProgress, triggers.get(0).command());
        assertEquals(TimedTrigger.TimingMode.PATH_PROGRESS, triggers.get(0).mode());
        assertEquals(0.75, triggers.get(0).value(), 1e-9);

        assertSame(atClock, triggers.get(1).command());
        assertEquals(TimedTrigger.TimingMode.AUTO_SECONDS, triggers.get(1).mode());
        assertEquals(5.0, triggers.get(1).value(), 1e-9);
    }





    /**
     * the rejection names the leaf the route contains. A diagnosis fixed to matchTime would
     * report a leaf absent from a route written with {@code entered("bay")}, leaving the
     * generic clause and the prescription correct but pointing at nothing.
     */


    @Test
    void progressRejectsAFractionOutsideTheLeg() {
        assertThrows(IllegalArgumentException.class, () -> Condition.progress(1.5));
        assertThrows(IllegalArgumentException.class, () -> Condition.progress(-0.1));
        assertThrows(IllegalArgumentException.class, () -> Condition.matchTime(Seconds.of(-1)));
    }

    // a route is schedulable on its own

    @Test
    void aRouteCompilesToACommandWithoutASetlistIncantation() {
        // a route compiles to a Command directly, without routing through Setlist.
        Command first = route().to(3, 1).command();
        assertTrue(first.getRequirements().contains(drive),
            "the route's command must require the bound drivetrain");

        Command second = route().to(3, 1).command();
        assertTrue(second.getRequirements().contains(drive));
    }

    // Speed is a fraction of the robot's configured ceiling

    @Test
    void speedScalesWithTheConfiguredLimitsRatherThanHardcodingThem() {
        TrajectoryConstraints ceiling = Tempo.config().constraints();

        List<Composer.SegmentSpec> segments = route()
            .speed(Speed.FULL).to(3, 1)
            .speed(Speed.HALF).to(5, 1)
            .build().segmentsView();

        // FULL is "everything this robot has", whatever that happens to be.
        assertEquals(ceiling.maxVelocityMps(),
            segments.get(0).constraints().maxVelocityMps(), 1e-9);

        // HALF is a fixed fraction of FULL, so it scales with the ceiling.
        assertEquals(ceiling.maxVelocityMps() * 0.50,
            segments.get(1).constraints().maxVelocityMps(), 1e-9);
        assertEquals(ceiling.maxAccelerationMps2() * 0.50,
            segments.get(1).constraints().maxAccelerationMps2(), 1e-9);
    }

    @Test
    void speedSetsTheNextLegDefaultAndPersists() {
        TrajectoryConstraints ceiling = Tempo.config().constraints();

        List<Composer.SegmentSpec> segments = Composer.startAt(wpiPose(1, 1, 0))
            .originAlliance(Alliance.NEUTRAL)
            .speed(Speed.CRAWL)
            .to(3, 1)
            .speed(Speed.FULL).to(5, 1)
            .to(7, 1)
            .build().segmentsView();

        assertEquals(ceiling.maxVelocityMps() * 0.25,
            segments.get(0).constraints().maxVelocityMps(), 1e-9);
        assertEquals(ceiling.maxVelocityMps(),
            segments.get(1).constraints().maxVelocityMps(), 1e-9,
            "the next leg receives the new speed");
        assertEquals(ceiling.maxVelocityMps(),
            segments.get(2).constraints().maxVelocityMps(), 1e-9,
            "later legs inherit the same speed");
    }

    @Test
    void aSpeedLevelCanBeResolvedAgainstAnExplicitCeiling() {
        TrajectoryConstraints tank = new TrajectoryConstraints(4.0, 3.0, 5.0, 0.0, 0.0);
        assertEquals(2.0, Speed.HALF.of(tank).maxVelocityMps(), 1e-9);
        assertEquals(1.5, Speed.HALF.of(tank).maxAccelerationMps2(), 1e-9);
        assertEquals(1.25, Speed.CRAWL.of(tank).maxCentripetalMps2(), 1e-9);
    }

    // one Region, two verbs

    @Test
    void oneRegionShapeServesBothStayWithinAndAvoid() {
        // one Region value serves either verb; KeepIn and AvoidZone are the two views
        // it projects of the same circle.
        Region circle = Region.circle(new edu.wpi.first.math.geometry.Translation2d(5, 5), Units.Inches.of(24));

        double radiusM = Units.Inches.of(24).in(Units.Meters);
        assertEquals(radiusM, ((KeepIn.Circle) circle.asKeepIn()).radiusM(), 1e-12);
        assertEquals(radiusM, ((AvoidZone.Circle) circle.asAvoidZone()).radiusM(), 1e-12);

        TempoAuto auto = route()
            .avoid(circle)
            .to(3, 1).stayWithin(Region.rectangle(0, 0, 10, 10))
            .build();

        assertEquals(1, auto.segmentsView().get(0).keepIn().size());
    }

    @Test
    void aSquareLowersToItsRectangleForKeepInButStaysASquareForAvoid() {
        Region square = Region.square(new edu.wpi.first.math.geometry.Translation2d(4, 4), Units.Meters.of(2));
        KeepIn.Rectangle asRect = (KeepIn.Rectangle) square.asKeepIn();
        assertEquals(3.0, asRect.minXM(), 1e-12);
        assertEquals(5.0, asRect.maxYM(), 1e-12);
        assertEquals(2.0, ((AvoidZone.Square) square.asAvoidZone()).sideLengthM(), 1e-12);
    }

    @Test
    void regionRejectsShapesWithNoArea() {
        assertThrows(IllegalArgumentException.class, () -> Region.rectangle(5, 5, 5, 6));
        assertThrows(IllegalArgumentException.class, () -> Region.circle(0, 0, 0));
        assertThrows(IllegalArgumentException.class, () -> Region.square(0, 0, -1));
    }
}
