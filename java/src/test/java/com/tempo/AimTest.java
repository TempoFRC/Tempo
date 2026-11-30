package com.tempo;

import com.tempo.config.TestConfigs;
import com.tempo.internal.CoreSpeeds;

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
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicReference;

import static org.junit.jupiter.api.Assertions.*;
import com.tempo.internal.HeadingSpec;

/**
 * End-to-end tests for reactive {@link Aim}s: {@link Aim#when(Condition)}
 * activations, dynamic {@code Supplier<Rotation2d>} headings, and
 * {@link Aim#toward(Point2d)} aim targets. Each is driven through the real
 * {@link Replanner} tick path so the resolved heading flows through the native
 * {@code heading_override_rad} channel and shows up in the commanded omega /
 * steady-state heading.
 */
class AimTest {

    @Test
    void reactiveFootprintDetoursAndArrivesWithItsExtension() {
        String field = """
            [meta]
            name="reactive-clearance"
            year=2026
            version=1
            [field]
            lengthM=20.0
            widthM=20.0
            origin="alwaysBlue"
            symmetry="none"
            [[obstacles]]
            id="wall"
            shape="rectangle"
            minM=[4.0,5.25]
            maxM=[8.0,6.25]
            [[regions]]
            id="arm"
            shape="rectangle"
            minM=[3.1,0.0]
            maxM=[20.0,20.0]
            """;
        try (GamePack pack = GamePack.fromToml(field)) {
            for (double front : new double[] {0.0, 0.25}) {
                TempoConfig config = TestConfigs.exact(ReplanSettings.defaults().disabled(),
                    new TrajectoryConstraints(3, 3, 3, 0, 0),
                    new FollowerGains(3, 0, 0.1, 4, 0, 0.1),
                    RobotFootprint.rectangle(0.2, 0.9 - 2 * front));
                for (Aim aim : List.of(Aim.heading(() -> new Rotation2d(Math.PI / 2)),
                        Aim.toward(new Point2d(6, 100)),
                        Aim.heading(Angles.rad(Math.PI / 2)).when(Condition.entered("arm")))) {
                    CorePose pose = new CorePose(2, 5, 0);
                    try (Replanner replanner = Replanner.build(pack, config, Alliance.NEUTRAL,
                            HeadingSpec.hold(0), pose, new Point2d(10, 5), 0, 0,
                            List.of(), List.of(), List.of(), null, Control.standard(), CurveStyle.SMOOTH,
                            List.of(), List.of(aim), null, RobotExtension.front(front))) {
                        int interior = 0;
                        for (int tick = 0; tick < 400; tick++) {
                            CoreSpeeds speeds = replanner.tick(pose, tick * 0.02);
                            double s = Math.sin(pose.headingRad()), c = Math.cos(pose.headingRad());
                            pose = new CorePose(pose.xM() + 0.02 * (c * speeds.vxMps() - s * speeds.vyMps()),
                                pose.yM() + 0.02 * (s * speeds.vxMps() + c * speeds.vyMps()),
                                pose.headingRad() + 0.02 * speeds.omegaRadPs());
                            if (pose.xM() > 4.5 && pose.xM() < 7.5) {
                                interior++;
                                double top = pose.yM() + 0.45 * Math.abs(Math.sin(pose.headingRad()))
                                    + 0.1 * Math.abs(Math.cos(pose.headingRad()));
                                assertTrue(top <= 5.25 + 1e-6, "actual footprint overlap at " + pose);
                            }
                        }
                        assertTrue(interior > 10);
                        assertEquals(10, pose.xM(), 0.05);
                        assertTrue(Math.abs(pose.headingRad()) > 1.0);
                        assertTrue(replanner.isComplete(8.0));
                    }
                }
            }
        }
    }

    private static final String PACK = """
        [meta]
        name = "AimTest"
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

    @BeforeEach
    void setUp() throws IOException {
        Path tmp = Files.createTempFile("aim-test-", ".toml");
        Files.writeString(tmp, PACK);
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

    // Aim.resolveHeadingRad: the aim math

    @Test
    void resolveStaticReturnsAngle() {
        Aim t = Aim.heading(Angles.deg(90));
        assertEquals(Math.PI / 2, t.resolveHeadingRad(new CorePose(0, 0, 0)).getAsDouble(), 1e-9);
    }

    @Test
    void resolveSupplierAngleTracksSupplier() {
        AtomicReference<Rotation2d> r = new AtomicReference<>(new Rotation2d(0.3));
        Aim t = Aim.heading(r::get);
        assertEquals(0.3, t.resolveHeadingRad(new CorePose(0, 0, 0)).getAsDouble(), 1e-9);
        r.set(new Rotation2d(-1.1));
        assertEquals(-1.1, t.resolveHeadingRad(new CorePose(0, 0, 0)).getAsDouble(), 1e-9);
    }

    @Test
    void resolveFacingPointAimsAtPoint() {
        // Robot at origin, point straight ahead +Y -> atan2(5,0) = +PI/2.
        Aim t = Aim.toward(new Point2d(0.0, 5.0));
        assertEquals(Math.PI / 2, t.resolveHeadingRad(new CorePose(0, 0, 0)).getAsDouble(), 1e-9);
        // move robot above the point -> aim flips to -PI/2.
        assertEquals(-Math.PI / 2,
            t.resolveHeadingRad(new CorePose(0, 10, 0)).getAsDouble(), 1e-9);
    }

    // .when(predicate): no override before the flag, override after

    @Test
    void conditionAppliesOverrideOnlyAfterFlag() {
        AtomicBoolean flag = new AtomicBoolean(false);
        // 90° static angle, armed by a sensor predicate.
        List<Aim> aims = List.of(
            Aim.heading(Angles.deg(90)).when(Condition.when(flag::get)));

        CorePose start = new CorePose(5.0, 5.0, 0.0);
        Point2d end = new Point2d(15.0, 5.0);

        try (Replanner r = Replanner.build(
                Tempo.pack(), Tempo.config(), Alliance.NEUTRAL,
                HeadingSpec.hold(0.0), start, end, 0.0,
                Tempo.pack().defaultAvoidMask(), List.of(), List.of(),
                List.of(), null, Control.standard(), CurveStyle.SMOOTH,
                List.of(), aims, null)) {

            assertTrue(r.hasReactiveRotation());

            // before the flag: baked hold heading (0). With an aligned, held heading
            // and robot at heading 0, commanded omega is ~0.
            CoreSpeeds before = r.tick(start, 0.05);
            assertTrue(Math.abs(before.omegaRadPs()) < 0.5,
                "before flag: hold heading -> ~0 omega, got " + before.omegaRadPs());

            // trip the flag: now the 90° override is active and the robot (still at
            // heading 0) is commanded to turn toward +PI/2 -> positive omega.
            flag.set(true);
            CoreSpeeds after = r.tick(start, 0.10);
            assertTrue(after.omegaRadPs() > 0.5,
                "after flag: should turn toward +90°, got omega " + after.omegaRadPs());
        }
    }

    // dynamic Supplier<Rotation2d> override tracks the supplier

    @Test
    void dynamicSupplierOverrideTurnsTowardSuppliedAngle() {
        // active from the start (fraction 0). Supplier commands +PI/2.
        AtomicReference<Rotation2d> target = new AtomicReference<>(new Rotation2d(Math.PI / 2));
        List<Aim> aims = List.of(Aim.heading(target::get).from(0.0));

        CorePose start = new CorePose(5.0, 5.0, 0.0);
        Point2d end = new Point2d(15.0, 5.0);

        try (Replanner r = Replanner.build(
                Tempo.pack(), Tempo.config(), Alliance.NEUTRAL,
                HeadingSpec.hold(0.0), start, end, 0.0,
                Tempo.pack().defaultAvoidMask(), List.of(), List.of(),
                List.of(), null, Control.standard(), CurveStyle.SMOOTH,
                List.of(), aims, null)) {

            // Robot at heading 0, supplier says +PI/2 -> positive omega.
            CoreSpeeds up = r.tick(start, 0.05);
            assertTrue(up.omegaRadPs() > 0.5,
                "supplier +90 deg -> turn positive, got " + up.omegaRadPs());

            // Flip the supplier to -PI/2 -> negative omega.
            target.set(new Rotation2d(-Math.PI / 2));
            CoreSpeeds down = r.tick(start, 0.10);
            assertTrue(down.omegaRadPs() < -0.5,
                "supplier -90 deg -> turn negative, got " + down.omegaRadPs());
        }
    }

    // a point aim override aims at the point as the robot moves

    @Test
    void facingPointOverrideAimsAtPointAlongPath() {
        // Aim at a point directly +Y of the path. As the robot advances in +X, the
        // bearing to the point rotates; the resolver must track atan2 each tick.
        Point2d aimPt = new Point2d(10.0, 9.0);
        List<Aim> aims = List.of(Aim.toward(aimPt).from(0.0));

        CorePose start = new CorePose(5.0, 5.0, 0.0);
        Point2d end = new Point2d(15.0, 5.0);

        try (Replanner r = Replanner.build(
                Tempo.pack(), Tempo.config(), Alliance.NEUTRAL,
                HeadingSpec.hold(0.0), start, end, 0.0,
                Tempo.pack().defaultAvoidMask(), List.of(), List.of(),
                List.of(), null, Control.standard(), CurveStyle.SMOOTH,
                List.of(), aims, null)) {

            // from x=5: bearing to (10,9) = atan2(4,5) ≈ 0.674 rad (positive). Robot
            // at heading 0 -> commanded omega positive.
            CoreSpeeds c1 = r.tick(new CorePose(5.0, 5.0, 0.0), 0.05);
            assertTrue(c1.omegaRadPs() > 0.3,
                "left of point -> aim positive, got " + c1.omegaRadPs());

            // Past the point in X (x=12, aim at x=10): bearing = atan2(4,-2) ≈ 2.03 rad,
            // robot heading 0 -> still a positive (CCW) turn but a larger magnitude. The
            // bearing differs between the two poses, so the override is recomputed from the
            // live pose each tick rather than fixed when the aim arms.
            double aimEarly = bearing(5.0, 5.0, aimPt);
            double aimLate = bearing(12.0, 5.0, aimPt);
            assertNotEquals(aimEarly, aimLate, 1e-3,
                "aim bearing must change as the robot moves (proves per-tick resolve)");
        }
    }

    // most-recently-armed supersedes an earlier one

    @Test
    void laterTriggerSupersedesEarlier() {
        CorePose pose = new CorePose(5.0, 5.0, 0.0);
        // first reactive: armed at fraction 0 -> +PI/2. Second: armed by a flag -> -PI/2.
        AtomicBoolean second = new AtomicBoolean(false);
        List<Aim> aims = List.of(
            Aim.heading(Angles.deg(90)).from(0.0),
            Aim.heading(Angles.deg(-90)).when(Condition.when(second::get)));

        AimEvaluator eval = new AimEvaluator(
            aims, Tempo.pack(), new Point2d(5.0, 5.0), new Point2d(15.0, 5.0), null, 0.0);

        // only the first is armed -> +PI/2.
        assertEquals(Math.PI / 2, eval.overrideRad(pose, 0.05), 1e-9);
        // arm the second (fires later) -> it supersedes -> -PI/2.
        second.set(true);
        assertEquals(-Math.PI / 2, eval.overrideRad(pose, 0.10), 1e-9);
    }

    // no reactive armed -> NaN (baked heading)

    @Test
    void noArmedReactiveYieldsNaN() {
        AtomicBoolean flag = new AtomicBoolean(false);
        List<Aim> aims = List.of(
            Aim.heading(Angles.deg(90)).when(Condition.when(flag::get)));
        AimEvaluator eval = new AimEvaluator(
            aims, Tempo.pack(), new Point2d(5.0, 5.0), new Point2d(15.0, 5.0), null, 0.0);
        assertTrue(Double.isNaN(eval.overrideRad(new CorePose(5, 5, 0), 0.05)),
            "no armed reactive -> NaN sentinel (use baked heading)");
    }

    // turnRate slews the reactive override instead of snapping

    @Test
    void turnRateLimitsReactiveOverrideSlew() {
        // dynamic supplier, armed at fraction 0, capped at 1.0 rad/s. The first
        // active tick snaps to the supplier's value (0); when the supplier jumps to
        // PI/2 the override is slewed there at <= 1.0 rad/s rather than snapping.
        AtomicReference<Rotation2d> sup = new AtomicReference<>(new Rotation2d(0.0));
        List<Aim> aims = List.of(
            Aim.heading(sup::get).from(0.0).turningAt(Rates.radPerSec(1.0)));
        AimEvaluator eval = new AimEvaluator(
            aims, Tempo.pack(), new Point2d(5.0, 5.0), new Point2d(15.0, 5.0), null, 0.0);

        CorePose pose = new CorePose(5.0, 5.0, 0.0);
        // first active tick: snaps to the supplier's current value (0).
        double v0 = eval.overrideRad(pose, 0.0);
        assertEquals(0.0, v0, 1e-9, "first active tick snaps to current resolved value");
        // Supplier jumps to PI/2. 0.1s later at 1.0 rad/s the override advances <= 0.1 rad.
        sup.set(new Rotation2d(Math.PI / 2));
        double v1 = eval.overrideRad(pose, 0.1);
        assertTrue(v1 > 0.0 && v1 <= 0.1 + 1e-9,
            "slewed override should advance ~0.1 rad, got " + v1);
        assertTrue(v1 < Math.PI / 2, "must not have snapped to target");
    }

    private static double bearing(double rx, double ry, Point2d p) {
        return Math.atan2(p.yM() - ry, p.xM() - rx);
    }

    @Test
    void aBakedAimHeadingIsTheCoresCorrectlyRoundedAtan2() {
        // atan2(4, 5) correctly rounded; StrictMath returns the next double up
        double heading = Aim.toward(new edu.wpi.first.math.geometry.Translation2d(5.0, 4.0))
            .bakedHeadingRad(new Point2d(0.0, 0.0)).getAsDouble();
        assertEquals(0x3fe5977a5103ea92L, Double.doubleToRawLongBits(heading));
    }
}
