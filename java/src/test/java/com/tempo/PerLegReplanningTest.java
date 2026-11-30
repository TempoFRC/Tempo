package com.tempo;

import com.tempo.config.ModuleConfigs;
import com.tempo.config.ReplanningConfigs;
import com.tempo.config.TestConfigs;
import static com.tempo.testcommands.TestCommands.*;

import com.tempo.internal.CoreSpeeds;

import com.tempo.internal.CorePose;

import com.tempo.internal.Point2d;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import com.tempo.config.RobotFootprint;
import com.tempo.config.Sensitivity;
import com.tempo.config.TempoConfig;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.units.Units;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * a replanning config scoped to a leg means the same thing there as it does on the
 * robot: {@link Sensitivity} scales the robot's derived drift threshold, and
 * unspecified settings are inherited from the robot rather than the record defaults.
 *
 * <p>{@code Composer.replanning(config)} therefore carries the scale as well as
 * {@code config.settings()}, which is only the pre-derivation seed. Carrying the seed
 * alone leaves {@code Sensitivity.HIGH} and {@code Sensitivity.LOW} on a leg running
 * identically through a 0.30 m shove: same replan tick, same final error.
 */
class PerLegReplanningTest {

    private static final String PACK = """
        [meta]
        name = "PerLegReplan"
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

    // a big robot so the derived threshold (0.4 * circumradius = 0.36 m) is comfortably
    // clear of the flat 0.25 m the record defaults carry, and of 3 * arrival tolerance.
    private static final double ROBOT_RADIUS_M = 0.9;
    private static final double DERIVED_THRESHOLD_M = 0.4 * ROBOT_RADIUS_M;

    private static final CorePose START = new CorePose(2.0, 10.0, 0.0);
    private static final Point2d MID = new Point2d(8.0, 10.0);
    private static final Point2d END = new Point2d(16.0, 10.0);

    private Path packPath;

    @BeforeEach
    void setUp() throws IOException {
        packPath = Files.createTempFile("tempo-perleg-replan-", ".toml");
        Files.writeString(packPath, PACK);
        Tempo.configureForTesting(robotConfig(false), packPath);
    }

    @AfterEach
    void tearDown() throws IOException {
        Tempo.resetForTesting();
        Files.deleteIfExists(packPath);
    }

    /** a config built the way a team builds one, with the threshold derived. */
    private static TempoConfig robotConfig(boolean background) {
        TestConfigs.Part swerve = c -> c.withModule(new ModuleConfigs().wheelRadius(0.0508).topSpeed(4.5).cof(1.1).motor(edu.wpi.first.math.system.plant.DCMotor.getKrakenX60Foc(1)).ratio(6.75).statorCurrentLimit(60.0).motorCount(1)).withMass(Units.Kilograms.of(55)).withModuleOffsets(new Translation2d(0.3, 0.3), new Translation2d(0.3, -0.3), new Translation2d(-0.3, 0.3), new Translation2d(-0.3, -0.3));
        ReplanningConfigs replanning = background
            ? new ReplanningConfigs().openingFirst(true)
            : new ReplanningConfigs();
        return TestConfigs.assemble(swerve, c -> c.withFootprint(RobotFootprint.circle(ROBOT_RADIUS_M)),
            c -> c.withReplanning(replanning));
    }

    private static TempoAuto route(ReplanningConfigs legTwo) {
        return Composer.startAt(START)
            .originAlliance(Alliance.NEUTRAL)
            .to(MID)
            .to(END).replanning(legTwo)
            .build();
    }

    @Test
    void sensitivityScalesTheRobotsDerivedThresholdOnTheLeg() {
        assertEquals(DERIVED_THRESHOLD_M, Tempo.config().replanSettings().trackingErrorThresholdM(),
            1e-9, "precondition: the robot's own threshold is derived, not the flat 0.25");

        try (TempoAuto high = route(new ReplanningConfigs().drift(Sensitivity.HIGH));
             TempoAuto low = route(new ReplanningConfigs().drift(Sensitivity.LOW));
             TempoAuto plain = route(new ReplanningConfigs())) {
            assertEquals(DERIVED_THRESHOLD_M * 0.5,
                high.segmentsView().get(1).replanSettings().trackingErrorThresholdM(), 1e-9,
                "HIGH must halve the derived threshold on the leg, not vanish");
            assertEquals(DERIVED_THRESHOLD_M * 2.0,
                low.segmentsView().get(1).replanSettings().trackingErrorThresholdM(), 1e-9,
                "LOW must double the derived threshold on the leg, not vanish");
            assertEquals(Tempo.config().replanSettings(),
                plain.segmentsView().get(1).replanSettings(),
                "a leg that only says standard() must equal the robot's resolved policy");
            assertEquals(Tempo.config().replanSettings(),
                plain.segmentsView().get(0).replanSettings() == null
                    ? Tempo.config().replanSettings()
                    : plain.segmentsView().get(0).replanSettings(),
                "the untouched first leg keeps the global policy");
        }
    }

    @Test
    void aLegKeepsItsOwnCopyOfTheReplanning() {
        ReplanningConfigs legTwo = new ReplanningConfigs().drift(Sensitivity.HIGH);
        Composer route = Composer.startAt(START)
            .originAlliance(Alliance.NEUTRAL)
            .to(MID)
            .to(END).replanning(legTwo);
        legTwo.drift(Sensitivity.LOW).rate(1);
        try (TempoAuto built = route.build()) {
            assertEquals(DERIVED_THRESHOLD_M * 0.5,
                built.segmentsView().get(1).replanSettings().trackingErrorThresholdM(), 1e-9);
            assertEquals(Tempo.config().replanSettings().minIntervalS(),
                built.segmentsView().get(1).replanSettings().minIntervalS(), 1e-12);
        }
    }

    @Test
    void anUnnamedKnobKeepsTheRobotsSetting() {
        Tempo.resetForTesting();
        Tempo.configureForTesting(robotConfig(true), packPath);
        assertTrue(Tempo.config().replanSettings().asyncReplan(), "precondition: robot is async");

        try (TempoAuto inherited = route(new ReplanningConfigs());
             TempoAuto explicit =
                 route(new ReplanningConfigs().openingFirst(false))) {
            assertTrue(inherited.segmentsView().get(1).replanSettings().asyncReplan(),
                "a leg that never mentions background planning must not un-background the robot");
            assertTrue(!explicit.segmentsView().get(1).replanSettings().asyncReplan(),
                "a leg that explicitly asks for on-loop planning still gets it");
        }
    }

    @Test
    void theScaledThresholdCrossesToTheCore() {
        try (TempoAuto high = route(new ReplanningConfigs().drift(Sensitivity.HIGH))) {
            String json = RouteSerializer.serialize(
                START, Alliance.NEUTRAL, high.segmentsView(), 0L, java.util.List.of(),
                high.preplanAhead());
            assertNotNull(json, "this route must serialize for the core sequencer");
            JsonObject leg = JsonParser.parseString(json).getAsJsonObject()
                .getAsJsonArray("segments").get(1).getAsJsonObject()
                .getAsJsonObject("replan");
            assertEquals(DERIVED_THRESHOLD_M * 0.5,
                leg.get("trackingErrorThresholdM").getAsDouble(), 1e-9,
                "the core must be told the scaled threshold, not the seed");
        }
    }

    @Test
    void aLegsDriftOfExactlyTheDefaultValueStands() {
        assertTrue(Math.abs(DERIVED_THRESHOLD_M - 0.25) > 0.01,
            "precondition: the robot derives some other threshold");
        try (TempoAuto exact = route(new ReplanningConfigs().drift(0.25))) {
            assertEquals(0.25,
                exact.segmentsView().get(1).replanSettings().trackingErrorThresholdM());
            String json = RouteSerializer.serialize(
                START, Alliance.NEUTRAL, exact.segmentsView(), 0L, java.util.List.of(),
                exact.preplanAhead());
            assertNotNull(json, "this route must serialize for the core sequencer");
            JsonObject leg = JsonParser.parseString(json).getAsJsonObject()
                .getAsJsonArray("segments").get(1).getAsJsonObject()
                .getAsJsonObject("replan");
            assertEquals(0.25, leg.get("trackingErrorThresholdM").getAsDouble(),
                "the core must be told the stated drift");
        }
    }

    /**
     * The stress-bench measurement uses the same 0.30 m estimator shove for both legs.
     * HIGH triggers a replan; LOW continues on its current route. If both legs use the
     * 0.25 m seed, each replans once on the same tick and ends with the same error.
     */
    @Test
    void highRerouteAndLowRidesOutTheSameShove() {
        int high = replansThroughShove(
            new ReplanningConfigs().drift(Sensitivity.HIGH));
        int low = replansThroughShove(new ReplanningConfigs().drift(Sensitivity.LOW));

        assertTrue(high >= 1, "HIGH (threshold 0.18 m) must reroute after a 0.30 m shove");
        assertEquals(0, low, "LOW (threshold 0.72 m) must ride out a 0.30 m shove");
    }

    /** Drive leg two, shove the estimator 0.30 m sideways once, count reroutes. */
    private static int replansThroughShove(ReplanningConfigs legTwo) {
        try (TempoAuto auto = route(legTwo)) {
            CorePose pose = START;
            double tickS = 0.02;
            double t = 0.0;
            double offsetY = 0.0;
            while (t <= 20.0 && !auto.isComplete(t)) {
                CorePose reported = new CorePose(pose.xM(), pose.yM() + offsetY, pose.headingRad());
                CoreSpeeds cmd = auto.tick(reported, t);
                TempoAuto.Phase phase = auto.phase();
                if (phase == TempoAuto.Phase.PRE_BLOCKING
                        || phase == TempoAuto.Phase.POST_BLOCKING) {
                    commands(auto.drainPendingBlockingCommands());
                    auto.notifyBlockingDone(t);
                    continue;
                }
                double cos = Math.cos(pose.headingRad());
                double sin = Math.sin(pose.headingRad());
                pose = new CorePose(
                    pose.xM() + (cmd.vxMps() * cos - cmd.vyMps() * sin) * tickS,
                    pose.yM() + (cmd.vxMps() * sin + cmd.vyMps() * cos) * tickS,
                    pose.headingRad() + cmd.omegaRadPs() * tickS);
                t += tickS;
                // well inside leg two, and well under the 0.75 m pose-jump threshold
                // that would relocalize regardless of any drift setting.
                if (offsetY == 0.0 && pose.xM() > 10.0) {
                    offsetY = 0.30;
                }
            }
            return auto.replans();
        }
    }
}
