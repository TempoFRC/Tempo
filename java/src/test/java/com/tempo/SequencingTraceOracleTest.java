package com.tempo;

import com.tempo.config.TestConfigs;
import static com.tempo.testcommands.TestCommands.*;

import static com.tempo.TestPoses.wpiPose;

import edu.wpi.first.math.kinematics.ChassisSpeeds;

import edu.wpi.first.math.geometry.Pose2d;

import com.tempo.internal.CoreSpeeds;

import com.tempo.internal.CorePose;

import com.tempo.internal.Point2d;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.DegreesPerSecond;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Seconds;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assertions.fail;

import com.google.gson.JsonArray;
import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import com.tempo.internal.AutoCoordination;
import com.tempo.internal.ComposerAccess;
import com.tempo.internal.TempoNative;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.IdentityHashMap;
import java.util.List;
import java.util.Map;
import java.util.function.Function;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.DynamicTest;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.TestFactory;

/**
 * acceptance oracle for the core sequencer: every recorded host-sequencer
 * trace must replay identically through the Rust core.
 *
 * <p>each route in the battery was simulated headlessly against the host-side
 * sequencer, and everything observable about its sequencing was recorded: every
 * phase transition, every leg advancement, every fired command, and the full
 * per-tick command stream. Those recordings live in {@code tests/fixtures/sequencing/}.
 * this test replays every route against the core sequencer and compares, so a
 * change in sequencing behaviour either reproduces the recordings or shows up as
 * a fixture edit.
 *
 * <p>Discrete facts (phase order, leg order, firing order, tick counts)
 * compare exactly; floats compare to 1e-9, which is tight enough to pin
 * behavior while tolerating cross-platform libm differences.
 *
 * <h2>The fixtures are frozen</h2>
 *
 * <p>the fixtures hold only because their producer is independent of the code under
 * test, and the host sequencer that recorded them has been deleted. A regeneration
 * would re-record from the core and yield a snapshot of the implementation under
 * test, which matches any behaviour it is compared against.
 * {@code TEMPO_REGEN_TRACES=1} therefore fails rather than rewriting a fixture.
 *
 * <p>a fixture change is a hand edit, in a commit naming the behaviour that moved,
 * reviewed as code.
 */
class SequencingTraceOracleTest {

    private static final Path PACK_PATH = Path.of("../tests/fixtures/planning/fields/rebuilt2026Legacy.toml");
    private static final Path TRACE_DIR = Path.of("../tests/fixtures/sequencing");

    private static String traceFileName(String id) {
        String stem = switch (id) {
            case "aim" -> "aim";
            case "custom-avoid" -> "customAvoid";
            case "endwhen" -> "endWhen";
            case "extension" -> "extension";
            case "flipped-keepin" -> "flippedKeepIn";
            case "flipped" -> "flipped";
            case "geometric" -> "geometric";
            case "giveup-failcase" -> "giveUpFailure";
            case "heading" -> "heading";
            case "hooked" -> "hooked";
            case "hooks-blocking" -> "blockingHooks";
            case "junctions" -> "junctions";
            case "keepin" -> "keepIn";
            case "merged-during" -> "mergedDuring";
            case "merged-three" -> "mergedThree";
            case "overrides" -> "overrides";
            case "pathtight" -> "pathTight";
            case "single-leg" -> "singleLeg";
            case "skip-doomed" -> "skipDoomed";
            case "speeds" -> "speeds";
            case "tolerance" -> "tolerance";
            case "triggers" -> "triggers";
            default -> throw new IllegalArgumentException("Unknown recorded route: " + id);
        };
        return stem + ".trace.json";
    }
    private static final double TICK_S = 0.02;
    private static final double MAX_DURATION_S = 60.0;
    private static final double EPS = 1e-9;

    /**
     * the follower gains the battery was recorded with, which every route's
     * lowered config carries; the traces pin commands that depend on them.
     */
    private static final FollowerGains RECORDED_GAINS =
        new FollowerGains(3.0, 0.0, 0.1, 4.0, 0.0, 0.1);

    @BeforeEach
    void setUp() {
        Tempo.resetForTesting();
        // Recorded commands use the physical envelope with no preferred gap.
        Tempo.configureForTesting(TestConfigs.exact(
            ReplanSettings.defaults(), TrajectoryConstraints.defaults(),
            RECORDED_GAINS, RobotFootprint.circle(0.46))
            .withObstacleMargin(Meters.of(0)), PACK_PATH);
    }

    @AfterEach
    void tearDown() {
        Tempo.resetForTesting();
    }

    // the route battery

    /** one authored route plus the label map its trace reports firings under. */
    private record Scenario(Composer route, Map<Command, String> labels) {}

    /** Ticks elapsed in the current run; predicates key off it deterministically. */
    private static int tickCount;

    private static Scenario scenario(String name) {
        Map<Command, String> labels = new IdentityHashMap<>();
        Function<String, Command> cmd = label -> {
            Command c = Commands.none();
            labels.put(c, label);
            return c;
        };
        Composer r = switch (name) {
            // waypoints live in the open left corridor (x ~1.5-3.0, clear of the
            // tower, hub, and bumps) and the neutral band (y 7.5, clear of the
            // outposts). (4.6, 4.0) sits inside the blue hub and belongs to
            // "skip-doomed" alone.
            case "single-leg" -> Composer.startAt(wpiPose(1.5, 6.5, 0))
                .originAlliance(Alliance.BLUE)
                .to(2.5, 4.0);
            case "merged-three" -> Composer.startAt(wpiPose(1.5, 6.5, 0))
                .originAlliance(Alliance.BLUE)
                .to(2.5, 5.0).to(2.5, 2.5).to(1.8, 1.5);
            case "merged-during" -> {
                Composer c3 = Composer.startAt(wpiPose(1.5, 6.5, 0))
                    .originAlliance(Alliance.BLUE);
                c3.to(2.5, 5.0).run(0, 1, cmd.apply("d1"));
                c3.to(2.5, 2.5).run(0, 1, cmd.apply("d2"));
                c3.to(1.8, 1.5).run(0, 1, cmd.apply("d3"));
                yield c3;
            }
            case "junctions" -> Composer.startAt(wpiPose(1.5, 6.5, 0))
                .originAlliance(Alliance.BLUE)
                .to(2.5, 5.0)
                .to(2.5, 2.5).arrival(Arrival.STOP)
                .to(1.8, 1.5).arrival(Arrival.pause(Seconds.of(0.3)))
                .to(1.5, 3.0).arrival(Arrival.through(0.9));
            case "speeds" -> Composer.startAt(wpiPose(1.5, 6.5, 0))
                .originAlliance(Alliance.BLUE)
                // the recorded first leg runs at 40% speed, 33% acceleration and
                // 43% centripetal of the default ceiling.
                .limits(new TrajectoryConstraints(5.0 * 0.40, 6.0 * 0.33, 8.1 * 0.43, 0.0, 0.0))
                .to(2.5, 5.0)
                .speed(Speed.CAREFUL).to(2.5, 2.5)
                .to(1.8, 1.5);
            case "hooks-blocking" -> {
                Composer c = Composer.startAt(wpiPose(1.5, 6.5, 0))
                    .originAlliance(Alliance.BLUE);
                c.to(2.5, 4.0)
                    .runBefore(cmd.apply("b1"))
                    .runAfter(cmd.apply("a1"));
                c.to(2.5, 1.5);
                yield c;
            }
            case "triggers" -> {
                // Crosses the neutral zone (x 5.2..11.3) along y=7.5 and passes
                // the blue hub's projection, so every field-event leaf fires.
                Composer c = Composer.startAt(wpiPose(2.0, 7.5, 0))
                    .originAlliance(Alliance.BLUE);
                c.to(12.0, 7.5)
                    .run(Condition.progress(0.5), cmd.apply("p1"))
                    .run(Condition.matchTime(Seconds.of(0.5)), cmd.apply("m1"))
                    .run(Condition.entered("neutralZone"), cmd.apply("e1"))
                    .run(Condition.exited("neutralZone"), cmd.apply("x1"))
                    .run(Condition.passed("hubBlue"), cmd.apply("h1"))
                    .run(Condition.when(() -> tickCount > 25), cmd.apply("w1"));
                yield c;
            }
            case "giveup-failcase" -> {
                Composer c = Composer.startAt(wpiPose(2.0, 7.5, 0))
                    .originAlliance(Alliance.BLUE);
                c.to(14.5, 7.5)
                    .giveUpAfter(Seconds.of(0.5))
                    .runOnFailure(cmd.apply("f1"));
                c.to(12.0, 7.5);
                yield c;
            }
            case "endwhen" -> {
                Composer c = Composer.startAt(wpiPose(1.5, 6.5, 0))
                    .originAlliance(Alliance.BLUE);
                c.to(2.5, 1.5).endWhen(() -> tickCount >= 30);
                c.to(2.5, 6.0);
                yield c;
            }
            case "tolerance" -> {
                Composer c = Composer.startAt(wpiPose(1.5, 6.5, 0))
                    .originAlliance(Alliance.BLUE);
                c.to(2.5, 4.0).arriveWithin(Meters.of(0.25), Degrees.of(10));
                yield c;
            }
            case "heading" -> Composer.startAt(wpiPose(1.5, 6.5, 0))
                .originAlliance(Alliance.BLUE)
                .to(2.5, 4.0, Angles.deg(90));
            case "flipped" -> {
                // authored BLUE, recorded with a RED alliance source: the
                // whole route mirrors at runtime. One triggered leg (triggers
                // block merging) and one runDuring leg.
                Composer c = Composer.startAt(wpiPose(1.5, 6.5, 0))
                    .originAlliance(Alliance.BLUE);
                c.to(2.5, 5.0).run(Condition.passed("hubBlue"), cmd.apply("p1"));
                c.to(2.5, 2.5).run(0, 1, cmd.apply("d1"));
                yield c;
            }
            case "extension" -> {
                // a deployed front mechanism grows the planning footprint for
                // the middle leg only; the plan must clear obstacles wider.
                Composer c = Composer.startAt(wpiPose(1.5, 6.5, 0))
                    .originAlliance(Alliance.BLUE);
                c.to(2.5, 5.0);
                c.to(2.5, 2.5).extension(RobotExtension.front(0.35));
                c.to(1.8, 1.5);
                yield c;
            }
            case "custom-avoid" -> Composer.startAt(wpiPose(1.5, 6.5, 0))
                .originAlliance(Alliance.BLUE)
                .avoid(Region.circle(2.2, 4.5, 0.5))
                .to(2.5, 2.5);
            case "aim" -> {
                // a reactive aim: point at (4.0, 4.0) once 40% along the leg,
                // slewing at 180°/s. Pins the ported AimEvaluator: progress
                // arming, per-tick toward-point resolution, and the slew cap.
                Composer c = Composer.startAt(wpiPose(1.5, 6.5, 0))
                    .originAlliance(Alliance.BLUE);
                c.to(2.5, 2.5).aimTarget(0.4,
                    new edu.wpi.first.math.geometry.Translation2d(4.0, 4.0),
                    DegreesPerSecond.of(180));
                yield c;
            }
            case "hooked" -> {
                // a Control.custom hook scaling Tempo's suggestion by 0.85.
                // Hook-paced legs do not clock-complete, so this one arrives by
                // tolerance. The Rust replay applies the same scale host-side
                // (HOOK_SCALE there must match this constant).
                Composer c = Composer.startAt(wpiPose(1.5, 6.5, 0))
                    .originAlliance(Alliance.BLUE);
                c.to(2.5, 4.0).control(Control.custom(ctx -> {
                    ChassisSpeeds s = ctx.suggested();
                    return new ChassisSpeeds(
                        0.85 * s.vxMetersPerSecond, 0.85 * s.vyMetersPerSecond, 0.85 * s.omegaRadiansPerSecond);
                }));
                yield c;
            }
            case "flipped-keepin" -> {
                // authored BLUE, recorded RED: the keep-in corridor and the
                // per-leg overrides must mirror with the route. Pins the
                // rect-corner re-sort after the flip and flipped overrides.
                Composer c = Composer.startAt(wpiPose(1.5, 6.5, 0))
                    .originAlliance(Alliance.BLUE);
                c.to(2.5, 2.0)
                    .stayWithin(Region.rectangle(1.0, 1.0, 3.5, 7.0))
                    .gains(new FollowerGains(5.0, 0.0, 0.2, 6.0, 0.0, 0.2));
                c.to(1.8, 1.5).noReplanning();
                yield c;
            }
            case "keepin" -> {
                // a stay-within corridor that pinches the route: without it the
                // planner would cut the corner across x < 2.1.
                Composer c = Composer.startAt(wpiPose(1.5, 6.5, 0))
                    .originAlliance(Alliance.BLUE);
                c.to(2.6, 2.0).stayWithin(Region.rectangle(2.1, 1.5, 3.2, 7.0));
                yield c;
            }
            case "overrides" -> Composer.startAt(wpiPose(1.5, 6.5, 0))
                .originAlliance(Alliance.BLUE)
                .to(2.5, 5.0)
                .gains(new FollowerGains(5.0, 0.0, 0.2, 6.0, 0.0, 0.2))
                .to(2.5, 2.5)
                .noReplanning()
                .to(1.8, 1.5);
            case "skip-doomed" -> {
                // (4.6, 4.03) is inside the blue hub, so no viable plan exists and
                // the sequencer skips the doomed leg, hooks included, and drives the
                // next one.
                Composer c = Composer.startAt(wpiPose(1.5, 6.5, 0))
                    .originAlliance(Alliance.BLUE);
                c.to(4.6, 4.03).run(0, 1, cmd.apply("doomed"));
                c.to(2.5, 4.0).run(0, 1, cmd.apply("alive"));
                yield c;
            }
            default -> throw new IllegalArgumentException(name);
        };
        return new Scenario(r, labels);
    }

    private static final List<String> ROUTES = List.of(
        "single-leg", "merged-three", "merged-during", "junctions", "speeds",
        "hooks-blocking", "triggers", "giveup-failcase", "endwhen",
        "tolerance", "heading", "skip-doomed", "flipped", "keepin",
        "overrides", "flipped-keepin", "extension", "custom-avoid", "aim", "hooked");

    // recording

    /**
     * the SimRun loop (perfect integrator), instrumented. Mirrors
     * {@link com.tempo.sim.SimRun#go()} tick for tick; a change there needs the same
     * change here, and the traces diverge otherwise.
     */
    private static JsonObject record(String name) {
        // originAlliance captures com.tempo.internal.LiveAlliance.sourceForTesting() at authoring time,
        // so a flipped scenario sets it before the route is built.
        if (name.startsWith("flipped")) {
            com.tempo.internal.LiveAlliance.sourceForTesting(() -> Alliance.RED);
        }
        Scenario s = scenario(name);
        TempoAuto auto = ComposerAccess.newRuntime(s.route());
        // the traces were recorded on the stock curves
        auto.editRouteText(json -> {
            JsonObject route = JsonParser.parseString(json).getAsJsonObject();
            route.getAsJsonObject("config").addProperty("fastestCurves", false);
            return route.toString();
        });
        AutoCoordination coordination = auto.coordination();
        double translationTolM = Tempo.config().defaultTranslationToleranceM();

        // the runtime-frame start (mirrored when flipped), what com.tempo.wpi.RouteCommand
        // seeds odometry with.
        CorePose start = coordination.runtimeStartPose();
        com.sun.jna.Pointer sim = TempoNative.INSTANCE.tempo_sim_physics_new(
            start.xM(), start.yM(), start.headingRad(),
            TICK_S, 0, 0, 0, 0, 0, 42L);

        JsonArray phaseChanges = new JsonArray();
        JsonArray legChanges = new JsonArray();
        JsonArray firings = new JsonArray();
        List<Double> ticksT = new ArrayList<>();
        List<Double> vx = new ArrayList<>();
        List<Double> vy = new ArrayList<>();
        List<Double> omega = new ArrayList<>();

        String lastPhase = "";
        int lastLeg = -1;
        CorePose reported = start;
        double[] step = new double[8];
        double t = 0.0;
        tickCount = 0;
        try {
            while (t <= MAX_DURATION_S && !auto.isComplete(t)) {
                CoreSpeeds cmd = auto.tick(reported, t);
                tickCount++;

                TempoAuto.Phase phase = auto.phase();
                if (phase == TempoAuto.Phase.PRE_BLOCKING
                        || phase == TempoAuto.Phase.POST_BLOCKING) {
                    commands(coordination.drainPendingBlockingCommands());
                    coordination.notifyBlockingDone(t);
                } else if (phase == TempoAuto.Phase.DRIVING) {
                    Point2d target = coordination.currentSegmentTarget();
                    if (target != null
                            && Math.hypot(reported.xM() - target.xM(),
                                          reported.yM() - target.yM()) <= translationTolM) {
                        coordination.notifySegmentArrivedByTolerance(t);
                    }
                }
                for (Command fired : commands(coordination.drainPendingScheduleCommands())) {
                    JsonArray e = new JsonArray();
                    e.add(t);
                    e.add(s.labels().getOrDefault(fired, "?unlabeled"));
                    firings.add(e);
                }

                if (!phase.name().equals(lastPhase)) {
                    lastPhase = phase.name();
                    JsonArray e = new JsonArray();
                    e.add(t);
                    e.add(lastPhase);
                    phaseChanges.add(e);
                }
                int leg = auto.progress(t).leg();
                if (leg != lastLeg) {
                    lastLeg = leg;
                    JsonArray e = new JsonArray();
                    e.add(t);
                    e.add(leg);
                    legChanges.add(e);
                }

                ticksT.add(t);
                vx.add(cmd.vxMps());
                vy.add(cmd.vyMps());
                omega.add(cmd.omegaRadPs());

                TempoNative.INSTANCE.tempo_sim_physics_step(
                    sim, cmd.vxMps(), cmd.vyMps(), cmd.omegaRadPs(), step);
                reported = new CorePose(step[3], step[4], step[5]);
                t = step[6];
            }
        } finally {
            TempoNative.INSTANCE.tempo_sim_physics_free(sim);
            auto.close();
        }

        JsonObject trace = new JsonObject();
        trace.addProperty("schema", "tempo.sequencing-trace/v1");
        trace.addProperty("route", name);
        trace.addProperty("durationS", t);
        JsonArray fin = new JsonArray();
        fin.add(reported.xM());
        fin.add(reported.yM());
        fin.add(reported.headingRad());
        trace.add("finalPose", fin);
        trace.add("phaseChanges", phaseChanges);
        trace.add("legChanges", legChanges);
        trace.add("firings", firings);
        JsonObject ticks = new JsonObject();
        ticks.add("t", doubles(ticksT));
        ticks.add("vx", doubles(vx));
        ticks.add("vy", doubles(vy));
        ticks.add("omega", doubles(omega));
        trace.add("ticks", ticks);
        return trace;
    }

    private static JsonArray doubles(List<Double> values) {
        JsonArray out = new JsonArray();
        for (double v : values) {
            out.add(v);
        }
        return out;
    }

    // the oracle

    @Test
    void endpointHeadingUsesAnalyticDurationAndPreservesFieldTranslation() {
        double distanceM = Math.hypot(2.5 - 1.5, 4.0 - 6.5);
        double accelerationMps2 = 6.0;
        assertTrue(Math.sqrt(accelerationMps2 * distanceM) < 5.0);
        double durationS = 2.0 * Math.sqrt(distanceM / accelerationMps2);
        // the robot's default angular acceleration limit (AngularDefaults): with no module
        // offsets, FULL's acceleration over the 0.46 m drive radius, which the plan and the
        // commands obey
        double alphaRadS2 = com.tempo.internal.AngularDefaults.accelerationRadps2(Tempo.config());
        assertEquals(6.0 / 0.46, alphaRadS2, 1e-12);
        double omegaCapRadS = com.tempo.internal.AngularDefaults.velocityRadps(Tempo.config());

        try (TempoAuto auto = ComposerAccess.newRuntime(scenario("heading").route())) {
            auto.tick(auto.coordination().runtimeStartPose(), 0.0);
            double beforeS = 0.0;
            double afterS = 2.0 * durationS;
            for (int step = 0; step < 64; step++) {
                double middleS = (beforeS + afterS) / 2.0;
                CorePose reference = auto.coreExpectedPose(middleS);
                if (reference.xM() == 2.5 && reference.yM() == 4.0) afterS = middleS;
                else beforeS = middleS;
            }
            assertEquals(durationS, afterS, 1e-12, "position profile duration");
            // the planned turn starts at rest, keeps within both angular limits and
            // reaches its heading by the end of the drive
            double dt = durationS / 256.0;
            double lastHeading = auto.expectedPose(0.0).getRotation().getRadians();
            assertEquals(0.0, lastHeading, 1e-12);
            double lastRate = 0.0;
            for (int step = 1; step <= 256; step++) {
                double heading = auto.expectedPose(dt * step).getRotation().getRadians();
                double rate = (heading - lastHeading) / dt;
                assertTrue(Math.abs(rate) <= omegaCapRadS * (1 + 1e-6), "planned rate at step " + step);
                assertTrue(Math.abs(rate - lastRate) <= alphaRadS2 * dt * (1 + 1e-6) + 1e-9,
                    "planned rate change at step " + step);
                lastHeading = heading;
                lastRate = rate;
            }
            assertEquals(Math.PI / 2.0, lastHeading, 1e-9, "the planned turn ends on its heading");
        }

        JsonObject straight = record("single-leg");
        tearDown();
        setUp();
        JsonObject turning = record("heading");
        // the turn the commands follow keeps within the angular acceleration limit: the
        // translation is the straight drive's, tick for tick
        for (String key : new String[]{"phaseChanges", "legChanges", "firings"}) {
            assertEquals(straight.get(key), turning.get(key), key);
        }
        JsonObject straightTicks = straight.getAsJsonObject("ticks");
        JsonObject turningTicks = turning.getAsJsonObject("ticks");
        int straightCount = straightTicks.getAsJsonArray("t").size();
        int count = turningTicks.getAsJsonArray("t").size();
        assertTrue(count >= straightCount, "the turning route ended first");
        double straightYaw = 0.0;
        double turningYaw = 0.0;
        double lastOmega = 0.0;
        for (int i = 0; i < count; i++) {
            double omega = turningTicks.getAsJsonArray("omega").get(i).getAsDouble();
            assertTrue(Math.abs(omega - lastOmega) <= alphaRadS2 * TICK_S * (1 + 1e-9),
                "angular command change at tick " + i);
            assertTrue(omega <= omegaCapRadS * (1 + 1e-9), "angular command at tick " + i);
            lastOmega = omega;
            double turningVx = turningTicks.getAsJsonArray("vx").get(i).getAsDouble();
            double turningVy = turningTicks.getAsJsonArray("vy").get(i).getAsDouble();
            double fieldVx = turningVx * Math.cos(turningYaw) - turningVy * Math.sin(turningYaw);
            double fieldVy = turningVx * Math.sin(turningYaw) + turningVy * Math.cos(turningYaw);
            if (i < straightCount) {
                double straightVx = straightTicks.getAsJsonArray("vx").get(i).getAsDouble();
                double straightVy = straightTicks.getAsJsonArray("vy").get(i).getAsDouble();
                assertEquals(straightVx * Math.cos(straightYaw) - straightVy * Math.sin(straightYaw),
                    fieldVx, 1e-9, "field vx at tick " + i);
                assertEquals(straightVx * Math.sin(straightYaw) + straightVy * Math.cos(straightYaw),
                    fieldVy, 1e-9, "field vy at tick " + i);
                straightYaw += straightTicks.getAsJsonArray("omega").get(i).getAsDouble() * TICK_S;
            } else {
                assertEquals(0.0, Math.hypot(fieldVx, fieldVy), 1e-12, "translation after the leg");
            }
            turningYaw += omega * TICK_S;
        }
        assertEquals(0.0, lastOmega, 0.0, "the turn ends at rest");
        assertEquals(Math.PI / 2.0, turningYaw, Math.toRadians(3), "the turn ends on its heading");
        assertEquals(turningYaw, turning.getAsJsonArray("finalPose").get(2).getAsDouble(), 1e-12);
        for (int axis = 0; axis < 2; axis++) {
            assertEquals(straight.getAsJsonArray("finalPose").get(axis).getAsDouble(),
                turning.getAsJsonArray("finalPose").get(axis).getAsDouble(), 1e-9);
        }
    }

    @TestFactory
    List<DynamicTest> everyRouteReproducesItsRecordedTrace() {
        if (System.getenv("TEMPO_REGEN_TRACES") != null) {
            // These frozen traces were recorded by the host sequencer. Regeneration
            // from the core under test would remove their independence, so this
            // switch must fail.
            return List.of(DynamicTest.dynamicTest("regeneration is frozen", () ->
                fail("TEMPO_REGEN_TRACES is refused: tests/fixtures/sequencing/ was recorded"
                    + " from the host sequencer, which has been deleted. Re-recording"
                    + " now would capture the core sequencer's own output, and this"
                    + " oracle would then agree with any behavior it is compared"
                    + " against. A fixture change is a hand edit, in a commit that"
                    + " names the behavior that moved.")));
        }
        List<DynamicTest> tests = new ArrayList<>();
        for (String name : ROUTES) {
            tests.add(DynamicTest.dynamicTest(name, () -> {
                setUp();
                try {
                    JsonObject actual = record(name);
                    Path file = TRACE_DIR.resolve(traceFileName(name));
                    if (!Files.exists(file)) {
                        fail("no recorded trace for '" + name + "': the fixture is"
                            + " missing and cannot be regenerated (see this class's"
                            + " javadoc). Restore it from git history.");
                    }
                    JsonObject expected = JsonParser.parseString(
                        Files.readString(file)).getAsJsonObject();
                    compare(name, expected, actual);
                } finally {
                    tearDown();
                }
            }));
        }
        return tests;
    }

    private static void compare(String name, JsonObject expected, JsonObject actual) {
        compareEvents(name + ".phaseChanges",
            expected.getAsJsonArray("phaseChanges"), actual.getAsJsonArray("phaseChanges"));
        compareEvents(name + ".legChanges",
            expected.getAsJsonArray("legChanges"), actual.getAsJsonArray("legChanges"));
        compareEvents(name + ".firings",
            expected.getAsJsonArray("firings"), actual.getAsJsonArray("firings"));
        assertEquals(expected.get("durationS").getAsDouble(),
            actual.get("durationS").getAsDouble(), EPS, name + ".durationS");
        compareDoubles(name + ".finalPose",
            expected.getAsJsonArray("finalPose"), actual.getAsJsonArray("finalPose"));
        JsonObject et = expected.getAsJsonObject("ticks");
        JsonObject at = actual.getAsJsonObject("ticks");
        for (String series : new String[]{"t", "vx", "vy", "omega"}) {
            compareDoubles(name + ".ticks." + series,
                et.getAsJsonArray(series), at.getAsJsonArray(series));
        }
    }

    /** Event lists: [t, discrete] pairs, time toleranced, the rest exact. */
    private static void compareEvents(String what, JsonArray expected, JsonArray actual) {
        assertEquals(expected.size(), actual.size(), what + " count");
        for (int i = 0; i < expected.size(); i++) {
            JsonArray e = expected.get(i).getAsJsonArray();
            JsonArray a = actual.get(i).getAsJsonArray();
            assertEquals(e.get(0).getAsDouble(), a.get(0).getAsDouble(), EPS,
                what + "[" + i + "].t");
            assertEquals(e.get(1), a.get(1), what + "[" + i + "].value");
        }
    }

    private static void compareDoubles(String what, JsonArray expected, JsonArray actual) {
        assertEquals(expected.size(), actual.size(), what + " length");
        for (int i = 0; i < expected.size(); i++) {
            double e = expected.get(i).getAsDouble();
            double a = actual.get(i).getAsDouble();
            if (Math.abs(e - a) > EPS) {
                fail(String.format("%s[%d]: expected %.12g, got %.12g", what, i, e, a));
            }
        }
    }
}
