package com.tempo;

import com.tempo.config.TestConfigs;
import static com.tempo.testcommands.TestCommands.*;

import static com.tempo.TestPoses.wpiPose;

import com.tempo.internal.CorePose;

import com.tempo.internal.Point2d;

import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.Seconds;
import static org.junit.jupiter.api.Assertions.*;

import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import java.io.IOException;
import java.lang.reflect.Field;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import java.util.function.BooleanSupplier;
import java.util.regex.Pattern;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * exhaustive capability and lifecycle contract for the Composer authoring surface.
 *
 * <p>every authoring option is reachable from the one flat
 * {@code startAt(...).to(...)} chain, so the specs that chain freezes are the whole contract.
 */
class ComposerContractTest {
    private static final String PACK = """
        [meta]
        name = "ComposerContract"
        year = 2026
        # Schema 2 so the pack can declare terrain: .cross() resolves its id against the
        # pack at authoring, so the two ids the full-coverage route below crosses have to
        # be declared here. The field geometry mirrors rotationally about (10, 10).
        version = 1
        tempoVersion = "^1.0"
        [field]
        lengthM = 20.0
        widthM = 20.0
        origin = "alwaysBlue"
        symmetry = "rotational"
        fieldCenterM = [10.0, 10.0]

        [[terrain]]
        id = "first"
        shape = "rectangle"
        minM = [3.0, 1.0]
        maxM = [4.0, 3.0]
        alliance = "neutral"

        [[terrain]]
        id = "second"
        shape = "rectangle"
        minM = [4.5, 1.0]
        maxM = [5.5, 3.0]
        alliance = "neutral"
        """;

    @BeforeEach
    void setUp() throws IOException {
        // no DriverStation here, so name the runtime alliance: RED-authored routes
        // in this file run as RED and therefore never mirror.
        com.tempo.internal.LiveAlliance.sourceForTesting(() -> Alliance.RED);
        Path pack = Files.createTempFile("composer-contract-", ".toml");
        Files.writeString(pack, PACK);
        Tempo.configureForTesting(TestConfigs.exact(
            ReplanSettings.defaults(),
            TrajectoryConstraints.defaults(),
            FollowerGains.defaults(),
            RobotFootprint.circle(0.2)), pack);
    }

    @AfterEach
    void tearDown() {
        Tempo.resetForTesting();
    }

    @Test
    void throughIsTheDefaultAndExplicitArrivalsStaySticky() {
        for (Arrival arrival : List.of(Arrival.through(0.7), Arrival.through(0.4),
                Arrival.STOP, Arrival.pause(Seconds.of(0.5)))) {
            try (TempoAuto auto = Composer.startAt(wpiPose(0, 5, 0))
                    .to(2, 5).to(4, 5).arrival(arrival)
                    .to(6, 5).to(8, 5).arrival(Arrival.THROUGH).to(10, 5)
                    .build()) {
                var segments = auto.segmentsView();
                assertNull(segments.get(0).junctionFromPrevious());
                assertEquals(Junction.smooth(1.0), segments.get(1).junctionFromPrevious());
                assertEquals(arrival.junction(), segments.get(2).junctionFromPrevious());
                assertEquals(arrival.junction(), segments.get(3).junctionFromPrevious());
                assertEquals(Junction.smooth(1.0), segments.get(4).junctionFromPrevious());
                assertEquals(0.0, segments.get(4).constraints().endVelocityMps());
            }
        }
    }

    @Test
    void finalizedSpecCoversEveryFieldAndRoutineOption() throws Exception {
        Command before = Commands.none();
        Command during = Commands.none();
        Command after = Commands.none();
        Command atProgress = Commands.none();
        Command atMatchTime = Commands.none();
        Command fallback = Commands.none();
        BooleanSupplier until = () -> false;
        TrajectoryConstraints constraints =
            new TrajectoryConstraints(2.4, 2.1, 1.8, 0.1, 0.2);
        FollowerGains gains = new FollowerGains(3, 0, .1, 4, 0, .2);
        ReplanSettings replanning = new ReplanSettings(true, .4, .1, .2, false, ReplanMode.REJOIN_PATH);
        RobotExtension extension = RobotExtension.front(.25);
        Region keepA = Region.rectangle(0, 0, 8, 8);
        Region keepB = Region.circle(4, 4, 3);
        Region avoid = Region.circle(9, 9, .5);

        Composer composer = Composer.startAt(wpiPose(1, 2, .25))
            .originAlliance(Alliance.RED)   // runtime is RED too (see setUp), so nothing mirrors
            .resetOdometry(true)
            .preplanAhead(3)
            .avoid(avoid)
            .limits(constraints)
                .control(Control.standard())
                .gains(gains)
                .replanning(replanning)
                .curve(CurveStyle.STRAIGHT)
                .extension(extension);

        composer.speed(Speed.HALF).to(new Point2d(6, 2))
                .control(Control.custom(ControlContext::suggested))
                .gains(new PIDConstants(5, 0, .3), new PIDConstants(6, 0, .4))
                .noReplanning()
                .curve(CurveStyle.SMOOTH)
                .extension(RobotExtension.back(.2))
            .rotationTarget(.5, Angles.deg(90))
            .rotationTarget(.5, Angles.deg(45), Rates.degPerSec(120))
            // a real pack id: an aim gated on an id the pack does not declare can never
            // arm, and is refused while the route is authored rather than silently held.
            .aimTarget(Condition.passed("first"), () -> Angles.deg(135))
            .rotationTarget(1.0, Angles.deg(180))
                .stayWithin(keepA)
                .stayWithin(keepB)
                .cross(Terrain.named("first").crossingDepth(Distances.meters(.05)))
                .cross(Terrain.named("second").crossingDepth(Distances.inches(1)))
                .giveUpAfter(Seconds.of(4))
                .endWhen(until)
                .runOnFailure(fallback)
                .arriveWithin(Meters.of(.08), Radians.of(.09))
                .runBefore(before)
                .run(0, 1, during)
                .runAfter(after)
                .run(Condition.progress(.4), atProgress)
                .run(Condition.matchTime(Seconds.of(3)), atMatchTime)
                .arrival(Arrival.STOP);

        // One-shot lists and completion settings must not leak.
        composer.to(new Point2d(7, 2));

        TempoAuto auto = composer.build();
        assertEquals(wpiPose(1, 2, .25), auto.startPose());
        assertEquals(Alliance.RED, auto.alliance());
        assertTrue(auto.resetOdometry());
        assertEquals(3, auto.preplanAhead());
        assertEquals(List.of(avoid.asAvoidZone()), privateField(auto, "customAvoidZones"));

        Composer.SegmentSpec first = auto.segmentsView().get(0);
        assertEquals(new Point2d(6, 2), first.target());
        assertEquals(Speed.HALF.constraints(), first.constraints());
        assertNull(first.junctionFromPrevious(), "segment zero has no incoming junction");
        assertEquals(Control.Base.TRAJECTORY, first.followMode().base());
        assertTrue(first.followMode().hasHook());
        assertEquals(5, first.followerGains().kpXy());
        assertFalse(first.replanSettings().enabled());
        assertEquals(CurveStyle.SMOOTH, first.curveStyle());
        assertEquals(RobotExtension.back(.2), first.extension());
        assertEquals(4.0, first.timeoutS());
        assertSame(until, first.until());
        // onFailure reuses the deadline giveUpAfter already stated, so the leg timeout and
        // the fail-case timeout are one value that cannot drift apart.
        assertEquals(4.0, first.failCaseTimeoutS());
        assertSame(fallback, exported(first.failCaseFallback()));
        assertEquals(.08, first.translationToleranceM());
        assertEquals(.09, first.rotationToleranceRad());
        assertEquals(List.of(before), commands(first.runBefore()));
        assertEquals(List.of(after), commands(first.runAfter()));
        assertEquals(List.of(keepA.asKeepIn(), keepB.asKeepIn()), first.keepIn());
        assertEquals(List.of("first", "second"),
            first.crossings().stream().map(Composer.Crossing::id).toList());
        assertEquals(3, first.timedTriggers().size());
        assertSame(during, first.timedTriggers().get(0).command());
        assertEquals(TimedTrigger.TimingMode.PATH_PROGRESS,
            first.timedTriggers().get(0).mode());
        assertEquals(0.0, first.timedTriggers().get(0).value());
        assertEquals(1.0, first.timedTriggers().get(0).endFraction());
        assertSame(atProgress, first.timedTriggers().get(1).command());
        assertEquals(TimedTrigger.TimingMode.PATH_PROGRESS,
            first.timedTriggers().get(1).mode());
        assertNull(first.timedTriggers().get(1).endFraction());
        assertSame(atMatchTime, first.timedTriggers().get(2).command());
        assertEquals(TimedTrigger.TimingMode.AUTO_SECONDS, first.timedTriggers().get(2).mode());

        assertEquals(3, first.rotation().keyframes.size());
        assertEquals(.5, first.rotation().keyframes.get(0).atFraction());
        assertEquals(Math.PI / 2, first.rotation().keyframes.get(0).angleRad(), 1e-9,
            "equal-fraction keyframes retain declaration order");
        assertEquals(Math.PI / 4, first.rotation().keyframes.get(1).angleRad(), 1e-9);
        assertEquals(1.0, first.rotation().keyframes.get(2).atFraction());
        assertEquals(Math.PI, first.rotation().keyframes.get(2).angleRad(), 1e-9);
        assertEquals(1, first.aims().size());

        Composer.SegmentSpec second = auto.segmentsView().get(1);
        assertEquals(
            Speed.HALF.constraints(),
            second.constraints(),
            "a leg speed override is sticky and carries to the next leg");
        assertEquals(Junction.STOP, second.junctionFromPrevious(),
            "stopAtEnd() on the previous leg is the next leg's entry junction");
        assertEquals(
            Control.Base.TRAJECTORY,
            second.followMode().base(),
            "a leg control override is sticky and carries to the next leg");
        assertSame(first.followMode().hook(), second.followMode().hook());
        assertEquals(
            new FollowerGains(new PIDConstants(5, 0, .3), new PIDConstants(6, 0, .4)),
            second.followerGains(),
            "a leg gains override is sticky and carries to the next leg");
        assertFalse(
            second.replanSettings().enabled(),
            "a leg noReplanning() is sticky and carries to the next leg");
        assertEquals(CurveStyle.SMOOTH, second.curveStyle(), "leg curve override is sticky");
        assertEquals(
            RobotExtension.back(.2), second.extension(), "leg extension override is sticky");
        assertNull(second.timeoutS());
        assertNull(second.until());
        assertTrue(commands(second.runBefore()).isEmpty());
        assertTrue(second.runDuring().isEmpty());
        assertTrue(commands(second.runAfter()).isEmpty());
        assertTrue(second.timedTriggers().isEmpty());
        assertTrue(second.keepIn().isEmpty());
        assertTrue(second.crossings().isEmpty());
        assertTrue(second.aims().isEmpty());
        assertEquals(Math.PI, second.rotation().startHeadingRad, 1e-9,
            "only the last baked keyframe advances the rotation chain");
    }

    @Test
    void fiveSegmentDefaultsInheritanceOverrideAndGlobalReset() {
        FollowerGains gains = new FollowerGains(2, 0, 0, 3, 0, 0);
        ReplanSettings custom = new ReplanSettings(true, .5, .1, .2, false, ReplanMode.REJOIN_PATH);
        Composer composer = Composer.startAt(wpiPose(0, 0, 0));
        composer.to(1, 0);
        composer.to(2, 0).gains(gains).replanning(ReplanSettings.defaults().disabled());
        composer.to(3, 0);
        composer.to(4, 0).replanning(custom).gains((FollowerGains) null);
        composer.to(5, 0).gains((FollowerGains) null).replanning((ReplanSettings) null);

        List<Composer.SegmentSpec> segments = composer.build().segmentsView();
        assertNull(segments.get(0).followerGains());
        assertEquals(gains, segments.get(1).followerGains());
        assertEquals(gains, segments.get(2).followerGains());
        assertNull(segments.get(3).followerGains());
        assertNull(segments.get(4).followerGains());
        assertNull(segments.get(0).replanSettings());
        assertFalse(segments.get(1).replanSettings().enabled());
        assertFalse(segments.get(2).replanSettings().enabled());
        assertEquals(custom, segments.get(3).replanSettings());
        assertNull(segments.get(4).replanSettings());
    }

    @Test
    void everyLegIsSnapshottedWhenTheLegOpensAndLoopAuthoringStaysAssignable() {
        Composer composer = Composer.startAt(wpiPose(0, 0, 0));
        composer.speed(Speed.CRAWL);
        composer.to(1, 0);
        for (int i = 2; i <= 4; i++) {
            // to(...) returns Composer, so a route stays assignable mid-chain.
            composer = composer.to(i, 0);
            if (i == 2) {
                composer.speed(Speed.FULL);
            }
        }
        List<Composer.SegmentSpec> segments = composer.build().segmentsView();
        assertEquals(Speed.CRAWL.constraints(), segments.get(0).constraints());
        assertEquals(Speed.CRAWL.constraints(), segments.get(1).constraints());
        assertEquals(Speed.FULL.constraints(), segments.get(2).constraints());
        assertEquals(Speed.FULL.constraints(), segments.get(3).constraints());
        assertEquals(4, segments.size());
    }

    @Test
    void compactLimitsApplyToNextLegAndPersistWithoutChangingTheOpenLeg() {
        Composer route = Composer.startAt(wpiPose(0, 0, 0))
            .limits(3.5, 4.0, 6.0).to(1, 0).to(2, 0)
            .limits(1.5, 2.0, 3.0).to(3, 0).to(4, 0)
            .limits(8.0, 9.0, 10.0);
        var segments = route.build().segmentsView();
        var first = new TrajectoryConstraints(3.5, 4.0, 6.0, 0.0, 0.0);
        var second = new TrajectoryConstraints(1.5, 2.0, 3.0, 0.0, 0.0);
        assertEquals(List.of(first, first, second, second),
            segments.stream().map(Composer.SegmentSpec::constraints).toList());
        assertThrows(IllegalStateException.class, () -> route.limits(1, 2, 3));
        assertThrows(IllegalStateException.class, () -> route.limits(first));
    }

    @Test
    void fullLimitsPreserveBoundaryAndSteeringFieldsUntilReplaced() {
        var full = new TrajectoryConstraints(3.5, 4.0, 6.0, 0.2, 0.4, 2.5);
        var route = Composer.startAt(wpiPose(0, 0, 0)).to(1, 0)
            .limits(full).to(2, 0).to(3, 0)
            .limits(1.5, 2.0, 3.0).to(4, 0);
        var segments = route.build().segmentsView();
        assertEquals(Speed.FULL.constraints(), segments.get(0).constraints());
        assertEquals(full, segments.get(1).constraints());
        assertEquals(full, segments.get(2).constraints());
        assertEquals(new TrajectoryConstraints(1.5, 2.0, 3.0, 0, 0),
            segments.get(3).constraints());
    }

    @Test
    void invalidCompactLimitsRejectEveryFieldWithoutChangingDefaults() {
        var route = Composer.startAt(wpiPose(0, 0, 0)).limits(3.5, 4, 6).to(1, 0);
        double[] invalid = {0, -1, Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY};
        String[] names = {"maxVelocityMps", "maxAccelerationMps2", "maxCentripetalMps2"};
        for (int field = 0; field < 3; field++) {
            for (double value : invalid) {
                double[] caps = {3.5, 4, 6};
                caps[field] = value;
                var error = assertThrows(IllegalArgumentException.class,
                    () -> route.limits(caps[0], caps[1], caps[2]));
                assertTrue(error.getMessage().contains(names[field]));
            }
        }
        route.to(2, 0);
        var expected = new TrajectoryConstraints(3.5, 4, 6, 0, 0);
        assertEquals(List.of(expected, expected), route.build().segmentsView().stream()
            .map(Composer.SegmentSpec::constraints).toList());
    }

    @Test
    void legOptionsBeforeAnyTargetAndInvalidInputsFailEagerly() {
        // sticky options are legal before the first leg (they set route state)...
        Composer noLeg = Composer.startAt(wpiPose(0, 0, 0));
        noLeg.speed(Speed.FULL);
        // ...but per-leg one-shots still need a leg to bind to, and say so.
        noLeg.arrival(Arrival.STOP); // ending is sticky too, legal as route state
        IllegalStateException early = assertThrows(IllegalStateException.class,
            () -> noLeg.giveUpAfter(Seconds.of(2)));
        assertTrue(early.getMessage().contains(".to(target)"),
            "a one-shot with no leg must name the call that binds it: " + early.getMessage());

        Composer composer = Composer.startAt(wpiPose(0, 0, 0));
        assertThrows(IllegalArgumentException.class,
            () -> composer.to(2, 0).rotationTarget(1.1, Angles.deg(10)));

        assertThrows(IllegalArgumentException.class,
            () -> Composer.startAt(wpiPose(0, 0, 0)).to(1, 0)
                .giveUpAfter(Seconds.of(Double.NaN)));
        assertThrows(IllegalArgumentException.class,
            () -> Composer.startAt(wpiPose(0, 0, 0)).to(1, 0)
                .giveUpAfter(Seconds.of(-1)));

        // without a deadline, onFailure arms on a stall alone.
        assertNull(Composer.startAt(wpiPose(0, 0, 0)).to(1, 0)
            .runOnFailure(Commands.none()).build().segmentsView().get(0).failCaseTimeoutS());
    }

    @Test
    void remainingIsALegTriggerCarryingItsDistance() {
        Command near = Commands.none();
        Composer.SegmentSpec spec = Composer.startAt(wpiPose(0, 0, 0)).to(4, 0)
            .run(Condition.remaining(Meters.of(1.25)), near)
            .build().segmentsView().get(0);
        TimedTrigger trigger = spec.timedTriggers().get(0);
        assertSame(near, trigger.command());
        assertEquals(TimedTrigger.TimingMode.CONDITION, trigger.mode());
        assertEquals(1.25, trigger.value());
        assertEquals(Condition.Kind.REMAINING, trigger.condition().kind());

        for (double bad : new double[] {0.0, -1.0, Double.NaN, Double.POSITIVE_INFINITY}) {
            assertThrows(IllegalArgumentException.class,
                () -> Condition.remaining(Meters.of(bad)), "remaining(" + bad + ")");
        }
        assertThrows(IllegalArgumentException.class,
            () -> Composer.startAt(wpiPose(0, 0, 0)).to(4, 0)
                .aimTarget(Condition.remaining(Meters.of(1)), () -> Angles.deg(90)));
    }

    @Test
    void wholeSegmentEndReplacementIsExclusiveAndControlsRotationChain() {
        Translation2d firstReactive = new Translation2d(8, 1);
        Translation2d latestReactive = new Translation2d(9, 2);

        Composer staticToReactive = Composer.startAt(wpiPose(0, 0, 0));
        staticToReactive.to(1, 0, Angles.deg(90))
            .aimTarget(firstReactive);
        staticToReactive.to(2, 0);
        List<Composer.SegmentSpec> staticToReactiveSegments =
            staticToReactive.build().segmentsView();
        assertTrue(staticToReactiveSegments.get(0).rotation().keyframes.isEmpty());
        assertEquals(1, staticToReactiveSegments.get(0).aims().size());
        assertEquals(new Point2d(8, 1),
            staticToReactiveSegments.get(0).aims().get(0).point());
        assertEquals(0.0,
            staticToReactiveSegments.get(1).rotation().startHeadingRad, 1e-9,
            "a discarded static end must not advance the next segment chain");

        Composer reactiveToReactive = Composer.startAt(wpiPose(0, 0, 0));
        reactiveToReactive.to(1, 0).aimTarget(firstReactive)
            .aimTarget(latestReactive);
        Composer.SegmentSpec replaced = reactiveToReactive.build().segmentsView().get(0);
        assertTrue(replaced.rotation().keyframes.isEmpty());
        assertEquals(1, replaced.aims().size());
        assertEquals(new Point2d(9, 2), replaced.aims().get(0).point());
    }

    @Test
    void reactiveEndReplacementKeepsLatestDeclarationPositionAmongOrdinaryTargets() {
        Composer composer = Composer.startAt(wpiPose(0, 0, 0));
        composer.to(1, 0)
            .aimTarget(0.0, new Translation2d(10, 1))
            .aimTarget(new Translation2d(10, 2))
            .aimTarget(0.0, new Translation2d(10, 3))
            .aimTarget(new Translation2d(10, 4))
            .aimTarget(0.0, new Translation2d(10, 5));

        List<Aim> aims = composer.build().segmentsView().get(0).aims();
        assertEquals(4, aims.size());
        assertEquals(new Point2d(10, 1), aims.get(0).point());
        assertEquals(new Point2d(10, 3), aims.get(1).point());
        assertEquals(new Point2d(10, 4), aims.get(2).point());
        assertEquals(new Point2d(10, 5), aims.get(3).point());
        assertFalse(aims.stream().anyMatch(a -> new Point2d(10, 2).equals(a.point())));
    }

    @Test
    void aWholeLegAimFirstOnTheLegUsesTheSameLatestDeclarationOrdering() {
        Composer composer = Composer.startAt(wpiPose(0, 0, 0));
        composer.to(1, 0)
            .aimTarget(new Translation2d(11, 1))
            .aimTarget(0.0, new Translation2d(11, 2))
            .aimTarget(new Translation2d(11, 3))
            .aimTarget(0.0, new Translation2d(11, 4));

        List<Aim> aims = composer.build().segmentsView().get(0).aims();
        assertEquals(3, aims.size());
        assertEquals(new Point2d(11, 2), aims.get(0).point());
        assertEquals(new Point2d(11, 3), aims.get(1).point());
        assertEquals(new Point2d(11, 4), aims.get(2).point());
    }

    @Test
    void invalidRotationTargetOverloadsDoNotOpenALeg() {
        // the rotation is validated before the leg opens, so a rejected one cannot
        // leave a half-authored leg for the next to(...) to commit.
        Composer nullRotation = Composer.startAt(wpiPose(0, 0, 0));
        assertThrows(NullPointerException.class,
            () -> nullRotation.to(1, 0, (Rotation2d) null));
        nullRotation.to(2, 0);
        assertEquals(1, nullRotation.build().segmentsView().size());
    }

    /**
     * a degenerate trajectory envelope is rejected by {@link TrajectoryConstraints} itself,
     * where it is written. Driven instead of rejected, {@code (0, 4, 6, 0, 0)} yields a
     * profile whose every sample carries time 0: the leg reports completion in one 20 ms
     * tick, 4.800 m short, with the robot parked on the start pose. The
     * {@link IllegalArgumentException} names the offending field, so a typo is findable.
     */
    @Test
    void degenerateLimitsAreRejectedAtAuthoringAndNameTheField() {
        record Case(String field, double v, double a, double c) {}
        Case[] rejected = {
            new Case("maxVelocityMps", 0.0, 4.0, 6.0),
            new Case("maxAccelerationMps2", 3.5, 0.0, 6.0),
            new Case("maxVelocityMps", -3.5, 4.0, 6.0),
            new Case("maxCentripetalMps2", 3.5, 4.0, -6.0),
            new Case("maxVelocityMps", 0.0, 0.0, 0.0),
            new Case("maxVelocityMps", Double.NaN, 4.0, 6.0),
            new Case("maxAccelerationMps2", 3.5, Double.POSITIVE_INFINITY, 6.0),
        };
        for (Case k : rejected) {
            IllegalArgumentException thrown = assertThrows(IllegalArgumentException.class,
                () -> new TrajectoryConstraints(k.v(), k.a(), k.c(), 0.0, 0.0),
                () -> "(" + k.v() + ", " + k.a() + ", " + k.c() + ") must not author");
            assertTrue(thrown.getMessage().contains(k.field()),
                "message must name the offending field, got: " + thrown.getMessage());
        }

        // the throw lands on the record's constructor, so it fires before .limits() sees
        // the value: no route in (.limits(), Speed.of(ceiling), TempoConfig) can skip it.
        Composer route = Composer.startAt(wpiPose(1, 2, 0));
        assertThrows(IllegalArgumentException.class,
            () -> route.limits(new TrajectoryConstraints(0.0, 4.0, 6.0, 0.0, 0.0))
                      .to(6, 2).command());

        // Entry/exit velocities and the steer-rate cap are legitimately 0 ("at rest",
        // "no cap"), and every shipped preset must still resolve.
        assertDoesNotThrow(() -> new TrajectoryConstraints(3.5, 4.0, 6.0, 0.0, 0.0));
        assertDoesNotThrow(() -> new TrajectoryConstraints(3.5, 4.0, 6.0, 1.0, 2.0, 0.0));
        assertDoesNotThrow(TrajectoryConstraints::defaults);
        for (Speed level : Speed.values()) {
            assertDoesNotThrow(level::constraints, level + " must resolve against the config");
        }
        // a negative entry/exit velocity is refused.
        assertThrows(IllegalArgumentException.class,
            () -> new TrajectoryConstraints(3.5, 4.0, 6.0, -0.1, 0.0));
    }

    /**
     * Route coordinates are bounds-checked against the pack at authoring, as the pack's own
     * shapes are. Left unchecked they plan and drive: {@code .to(fieldLengthM + 12, 4.03)}
     * plans in 1.617 ms, drives 11.3 m into the east wall and reports the leg "completed"
     * 12.76 m from its target, and {@code startAt(-2.0, -1.0)} drives 7.58 m to a 3.36 m
     * final error against the west wall.
     */
    @Test
    void offFieldRoutePosesAreRejectedAtAuthoring() {
        double lengthM = Tempo.pack().fieldLengthM();
        double widthM = Tempo.pack().fieldWidthM();

        Composer offTarget = Composer.startAt(wpiPose(1, 2, 0));
        IllegalArgumentException target = assertThrows(IllegalArgumentException.class,
            () -> offTarget.to(lengthM + 12.0, 4.03));
        assertTrue(target.getMessage().contains("off the field"), target.getMessage());
        assertTrue(target.getMessage().contains("target x"), target.getMessage());
        // the rejected target must not have opened a leg for the next to(...) to commit.
        offTarget.to(6, 2);
        assertEquals(1, offTarget.build().segmentsView().size());

        IllegalArgumentException start = assertThrows(IllegalArgumentException.class,
            () -> Composer.startAt(wpiPose(-2.0, -1.0, 0)));
        assertTrue(start.getMessage().contains("start pose x"), start.getMessage());

        assertThrows(IllegalArgumentException.class,
            () -> Composer.startAt(wpiPose(1, 2, 0)).to(4.0, widthM + 3.0));
        assertThrows(IllegalArgumentException.class,
            () -> Composer.startAt(wpiPose(1, 2, 0)).to(Double.NaN, 2.0));

        // the slack is one robot circumradius (0.2 m in this fixture's config), because a
        // robot legitimately starts with its bumpers over the line. Just inside it authors.
        assertDoesNotThrow(() -> Composer.startAt(wpiPose(-0.15, 2, 0))
            .to(lengthM + 0.15, widthM + 0.15).build());
        // Just outside it does not.
        assertThrows(IllegalArgumentException.class,
            () -> Composer.startAt(wpiPose(-0.25, 2, 0)));
    }

    @Test
    void canonicalJavaComposerDocumentationUsesTypedTerrain() throws IOException {
        Path composerDocs = composerReferencePage();
        assertTrue(Files.isRegularFile(composerDocs),
            "canonical composer documentation is missing: " + composerDocs.toAbsolutePath());
        String mdx = Files.readString(composerDocs);
        var examples = Pattern.compile("<Fragment slot=\"java\">(.*?)</Fragment>", Pattern.DOTALL)
            .matcher(mdx).results().map(match -> match.group(1)).toList();
        assertFalse(examples.isEmpty(), "canonical Java CodeTab must exist");
        // Terrain examples use typed handles regardless of their position on the page.
        // crossing options belong to the Terrain descriptor.
        assertTrue(examples.stream().anyMatch(example ->
            example.contains(".cross(Terrain.named(\"practiceRamp\"))")),
            "canonical Composer reference needs a typed terrain-crossing example");
        for (String example : examples) {
            assertFalse(Pattern.compile("\\.cross\\s*\\(\\s*\"").matcher(example).find(), example);
        }
    }

    /**
     * the composer reference page, {@code src/content/docs/reference/api/composer.mdx}
     * under {@code website/}, or the {@code tempo.docsDir} system property forwarded
     * from {@code -Ptempo.docsDir}. An explicit override never falls back to another tree.
     */
    private static Path composerReferencePage() {
        String override = System.getProperty("tempo.docsDir");
        Path root = override == null || override.isBlank()
            ? Path.of("..", "website") : Path.of(override);
        return root.resolve(Path.of("src", "content", "docs", "reference", "api",
            "composer.mdx")).normalize();
    }

    @SuppressWarnings("unchecked")
    private static <T> T privateField(Object object, String name) throws Exception {
        Field field = object.getClass().getDeclaredField(name);
        field.setAccessible(true);
        return (T) field.get(object);
    }
}
