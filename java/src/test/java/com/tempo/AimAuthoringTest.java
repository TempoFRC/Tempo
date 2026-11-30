package com.tempo;

import com.tempo.config.TestConfigs;
import static com.tempo.TestPoses.wpiPose;

import com.tempo.internal.CorePose;

import com.tempo.internal.Point2d;

import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import edu.wpi.first.math.geometry.Rotation2d;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;

import static org.junit.jupiter.api.Assertions.*;
import com.tempo.internal.HeadingSpec;

/**
 * unit tests for grouped Composer rotation authoring:
 * {@code .to(x,y)}, {@code .to(x,y,Rotation2d)}, {@code .rotationTarget(f, heading)}
 * with and without a turn rate, the {@code .aimTarget(...)} lowering, plus the
 * rotation chain (startHeadingRad propagation across segments).
 */
class AimAuthoringTest {

    private static final String SIMPLE_PACK = """
        [meta]
        name = "RotationTest"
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

        # A real element for the condition-gated aim below to name. Composer resolves an
        # aim's gate id against the pack at authoring, the same way run does, so an
        # undeclared id is refused there.
        [[field.zones]]
        id = "event"
        type = "rectangle"
        minM = [6.0, 4.0]
        maxM = [8.0, 6.0]
        alliance = "neutral"
        """;

    @BeforeEach
    void setUp() throws IOException {
        Path tmp = Files.createTempFile("rotation-authoring-test-", ".toml");
        Files.writeString(tmp, SIMPLE_PACK);
        Tempo.configureForTesting(makeTestConfig(), tmp);
    }

    @AfterEach
    void cleanup() {
        Tempo.resetForTesting();
    }

    private static TempoConfig makeTestConfig() {
        return TestConfigs.exact(
            ReplanSettings.defaults(),
            TrajectoryConstraints.defaults(),
            FollowerGains.defaults(),
            RobotFootprint.circle(0.46));
    }

    // .to(x,y): hold heading

    @Test
    void toXyProducesHoldRotation() {
        TempoAuto auto = Composer.startAt(wpiPose(1.0, 5.0, 0.5))
            .to(5.0, 5.0)
            .build();

        HeadingSpec rot = auto.segmentsView().get(0).rotation();
        assertEquals(0.5, rot.startHeadingRad, 1e-9, "start heading from startPose");
        assertTrue(rot.keyframes.isEmpty(), "hold: no keyframes");
        assertFalse(rot.faceTravel);
    }

    // .to(x,y,Rotation2d): end at rotation

    @Test
    void toXyRotation2dAddsEndKeyframe() {
        TempoAuto auto = Composer.startAt(wpiPose(1.0, 5.0, 0.0))
            .to(5.0, 5.0, Angles.deg(90))
            .build();

        HeadingSpec rot = auto.segmentsView().get(0).rotation();
        assertEquals(0.0, rot.startHeadingRad, 1e-9);
        assertEquals(1, rot.keyframes.size());
        HeadingSpec.Keyframe kf = rot.keyframes.get(0);
        assertEquals(1.0, kf.atFraction(), 1e-9);
        assertEquals(Math.PI / 2, kf.angleRad(), 1e-9);
        assertNull(kf.maxTurnRateRadS());
    }

    // .rotationTarget(f, heading): mid-segment keyframe

    @Test
    void rotationTargetAddsKeyframe() {
        TempoAuto auto = Composer.startAt(wpiPose(1.0, 5.0, 0.0))
            .to(5.0, 5.0)
                .rotationTarget(0.5, Angles.deg(90))
            .build();

        HeadingSpec rot = auto.segmentsView().get(0).rotation();
        assertEquals(1, rot.keyframes.size());
        HeadingSpec.Keyframe kf = rot.keyframes.get(0);
        assertEquals(0.5, kf.atFraction(), 1e-9);
        assertEquals(Math.PI / 2, kf.angleRad(), 1e-9);
        assertNull(kf.maxTurnRateRadS());
        assertTrue(auto.segmentsView().get(0).aims().isEmpty(), "a rotation target bakes");
    }

    @Test
    void rotationTargetHeadingOverloadsAgree() {
        double[] radians = new double[3];
        Composer[] routes = {
            Composer.startAt(wpiPose(1.0, 5.0, 0.0)).to(5.0, 5.0).rotationTarget(0.4, 1.25),
            Composer.startAt(wpiPose(1.0, 5.0, 0.0)).to(5.0, 5.0)
                .rotationTarget(0.4, new Rotation2d(1.25)),
            Composer.startAt(wpiPose(1.0, 5.0, 0.0)).to(5.0, 5.0)
                .rotationTarget(0.4, edu.wpi.first.units.Units.Radians.of(1.25)),
        };
        for (int i = 0; i < routes.length; i++) {
            radians[i] = routes[i].build().segmentsView().get(0).rotation().keyframes.get(0).angleRad();
        }
        assertEquals(1.25, radians[0], 1e-12);
        assertEquals(radians[0], radians[1], 1e-12);
        assertEquals(radians[0], radians[2], 1e-12);
    }

    // a trailing turn rate caps the keyframe

    @Test
    void rotationTargetTurnRateSetsCapOnKeyframe() {
        TempoAuto auto = Composer.startAt(wpiPose(1.0, 5.0, 0.0))
            .to(5.0, 5.0)
                .rotationTarget(0.5, Angles.deg(90), Rates.degPerSec(180))
            .build();

        HeadingSpec rot = auto.segmentsView().get(0).rotation();
        assertEquals(1, rot.keyframes.size());
        HeadingSpec.Keyframe kf = rot.keyframes.get(0);
        assertNotNull(kf.maxTurnRateRadS());
        assertEquals(Math.toRadians(180), kf.maxTurnRateRadS(), 1e-9);

        HeadingSpec.Keyframe radPerSec = Composer.startAt(wpiPose(1.0, 5.0, 0.0))
            .to(5.0, 5.0)
                .rotationTarget(0.5, Math.PI / 2, 2.0)
            .build().segmentsView().get(0).rotation().keyframes.get(0);
        assertEquals(2.0, radPerSec.maxTurnRateRadS(), 1e-12);
    }

    // combined mid-segment keyframe + end keyframe

    @Test
    void midKeyframeAndEndRotationBothPresent() {
        TempoAuto auto = Composer.startAt(wpiPose(1.0, 5.0, 0.0))
            .to(5.0, 5.0, Angles.deg(180))
                .rotationTarget(0.5, Angles.deg(90))
            .build();

        HeadingSpec rot = auto.segmentsView().get(0).rotation();
        assertEquals(2, rot.keyframes.size());
        // keyframes are sorted ascending
        assertEquals(0.5, rot.keyframes.get(0).atFraction(), 1e-9);
        assertEquals(Math.PI / 2, rot.keyframes.get(0).angleRad(), 1e-9);
        assertEquals(1.0, rot.keyframes.get(1).atFraction(), 1e-9);
        assertEquals(Math.PI, rot.keyframes.get(1).angleRad(), 1e-9);
    }

    // rotation chain: second segment starts at first segment's end heading

    @Test
    void rotationChainPropagatesEndHeadingToNextSegment() {
        TempoAuto auto = Composer.startAt(wpiPose(1.0, 5.0, 0.0))
            .to(5.0, 5.0, Angles.deg(90)) // segment 0 ends at π/2
            .to(10.0, 5.0)                    // segment 1 starts at π/2
            .build();

        List<Composer.SegmentSpec> segs = auto.segmentsView();
        assertEquals(2, segs.size());

        HeadingSpec seg0 = segs.get(0).rotation();
        assertEquals(1, seg0.keyframes.size());
        assertEquals(Math.PI / 2, seg0.keyframes.get(0).angleRad(), 1e-9);

        HeadingSpec seg1 = segs.get(1).rotation();
        assertEquals(Math.PI / 2, seg1.startHeadingRad, 1e-9,
            "second segment's startHeadingRad should equal first segment's end angle");
        assertTrue(seg1.keyframes.isEmpty(), "second segment has no rotation target: hold");
    }

    // three-segment chain

    @Test
    void rotationChainPropagatsThroughThreeSegments() {
        TempoAuto auto = Composer.startAt(wpiPose(1.0, 5.0, 0.0))
            .to(5.0, 5.0, Angles.deg(45))
            .to(10.0, 5.0, Angles.deg(135))
            .to(15.0, 5.0)
            .build();

        List<Composer.SegmentSpec> segs = auto.segmentsView();
        assertEquals(3, segs.size());

        double deg45  = Math.toRadians(45);
        double deg135 = Math.toRadians(135);

        assertEquals(0.0,    segs.get(0).rotation().startHeadingRad, 1e-9);
        assertEquals(deg45,  segs.get(1).rotation().startHeadingRad, 1e-9);
        assertEquals(deg135, segs.get(2).rotation().startHeadingRad, 1e-9);
        assertTrue(segs.get(2).rotation().keyframes.isEmpty());
    }

    // .to(CorePose) sets end rotation

    @Test
    void toPoseEncodesHeadingAsEndKeyframe() {
        TempoAuto auto = Composer.startAt(wpiPose(1.0, 5.0, 0.0))
            .to(wpiPose(5.0, 5.0, Math.PI / 2))
            .build();

        HeadingSpec rot = auto.segmentsView().get(0).rotation();
        assertEquals(1, rot.keyframes.size());
        assertEquals(1.0, rot.keyframes.get(0).atFraction(), 1e-9);
        assertEquals(Math.PI / 2, rot.keyframes.get(0).angleRad(), 1e-9);
    }

    // aim targets

    @Test
    void aimTargetAtFractionIsReactiveNotBaked() {
        TempoAuto auto = Composer.startAt(wpiPose(1.0, 5.0, 0.0))
            .to(5.0, 5.0)
                .aimTarget(0.5, new edu.wpi.first.math.geometry.Translation2d(5.0, 5.0))
            .build();

        // an aim target does not bake a keyframe; it lands in aims().
        Composer.SegmentSpec spec = auto.segmentsView().get(0);
        assertTrue(spec.rotation().keyframes.isEmpty(), "a reactive aim must not bake a keyframe");
        assertEquals(1, spec.aims().size());
        Aim recorded = spec.aims().get(0);
        assertEquals(Aim.Kind.TOWARD_POINT, recorded.kind());
        assertEquals(0.5, recorded.atFraction(), 1e-9);
        assertNull(recorded.untilFraction());
    }

    @Test
    void aWholeLegAimTargetArmsFromTheStart() {
        TempoAuto auto = Composer.startAt(wpiPose(1.0, 5.0, 0.0))
            .to(5.0, 5.0)
                .aimTarget(new edu.wpi.first.math.geometry.Translation2d(5.0, 5.0))
            .build();

        Composer.SegmentSpec spec = auto.segmentsView().get(0);
        assertTrue(spec.rotation().keyframes.isEmpty());
        assertEquals(1, spec.aims().size());
        assertEquals(0.0, spec.aims().get(0).atFraction(), 1e-9);
    }

    @Test
    void aWholeLegAimTargetReplacesTheWaypointHeading() {
        TempoAuto auto = Composer.startAt(wpiPose(1.0, 5.0, 0.0))
            .to(5.0, 5.0, Angles.deg(180))
                .aimTarget(new edu.wpi.first.math.geometry.Translation2d(9.0, 9.0))
            .build();

        Composer.SegmentSpec spec = auto.segmentsView().get(0);
        assertTrue(spec.rotation().keyframes.isEmpty());
        assertEquals(1, spec.aims().size());
    }

    // aimTarget(Condition, ...) records a condition-gated aim

    @Test
    void conditionGatedAimIsReactive() {
        TempoAuto auto = Composer.startAt(wpiPose(1.0, 5.0, 0.0))
            .to(5.0, 5.0)
                .aimTarget(Condition.passed("event"), () -> Angles.deg(90))
            .build();

        Composer.SegmentSpec spec = auto.segmentsView().get(0);
        assertTrue(spec.rotation().keyframes.isEmpty(),
            "a condition-gated aim must not bake a keyframe");
        assertEquals(1, spec.aims().size());
        Aim recorded = spec.aims().get(0);
        assertNotNull(recorded.condition());
        assertNull(recorded.atFraction());
        assertEquals(Aim.Kind.SUPPLIED_HEADING, recorded.kind());
        assertEquals(Math.PI / 2,
            recorded.resolveHeadingRad(new CorePose(0, 0, 0)).getAsDouble(), 1e-9);
    }

    @Test
    void conditionsThatCannotArmARouteRotationAreRejected() {
        Composer composer = Composer.startAt(wpiPose(1.0, 5.0, 0.0)).to(5.0, 5.0);
        edu.wpi.first.math.geometry.Translation2d hub =
            new edu.wpi.first.math.geometry.Translation2d(9.0, 9.0);
        assertThrows(IllegalArgumentException.class,
            () -> composer.aimTarget(Condition.progress(0.5), hub));
        assertThrows(IllegalArgumentException.class,
            () -> composer.aimTarget(Condition.remaining(1.0), hub));
        assertThrows(IllegalArgumentException.class,
            () -> composer.aimTarget(Condition.matchTime(5.0), hub));
    }

    @Test
    void alwaysArmsAnAimButCannotFireACommand() {
        Composer composer = Composer.startAt(wpiPose(1.0, 5.0, 0.0)).to(5.0, 5.0);
        assertDoesNotThrow(() -> composer.aimTarget(Condition.always(),
            new edu.wpi.first.math.geometry.Translation2d(9.0, 9.0)));
        IllegalArgumentException refused = assertThrows(IllegalArgumentException.class,
            () -> composer.run(Condition.always(),
                edu.wpi.first.wpilibj2.command.Commands.none()));
        assertTrue(refused.getMessage().contains("run(0, 1, ...)"), refused.getMessage());
    }

    // keyframes sorted ascending

    @Test
    void multipleKeyframesAreSortedAscending() {
        TempoAuto auto = Composer.startAt(wpiPose(1.0, 5.0, 0.0))
            .to(5.0, 5.0)
                .rotationTarget(0.8, Angles.deg(45))
                .rotationTarget(0.3, Angles.deg(90))
            .build();

        List<HeadingSpec.Keyframe> kfs =
            auto.segmentsView().get(0).rotation().keyframes;
        assertEquals(2, kfs.size());
        assertTrue(kfs.get(0).atFraction() <= kfs.get(1).atFraction(),
            "keyframes should be sorted by atFraction");
        assertEquals(0.3, kfs.get(0).atFraction(), 1e-9);
        assertEquals(0.8, kfs.get(1).atFraction(), 1e-9);
    }

    // Aim.headingRad() accessor

    @Test
    void aimHeadingRadReturnsRadians() {
        assertEquals(Math.PI / 2, Aim.heading(Angles.deg(90)).headingRad(), 1e-9);
    }

    @Test
    void aimHeadingRadThrowsForAToward() {
        Aim reactive = Aim.toward(new Point2d(0, 0));
        assertThrows(IllegalStateException.class, reactive::headingRad);
    }

    // .facingTravel()

    @Test
    void facingTravelCouplesHeadingToThePath() {
        TempoAuto auto = Composer.startAt(wpiPose(1.0, 5.0, 0.0))
            .to(5.0, 5.0).facingTravel()
            .build();

        assertTrue(auto.segmentsView().get(0).rotation().faceTravel);
    }
}
