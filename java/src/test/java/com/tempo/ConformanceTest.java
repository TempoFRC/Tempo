package com.tempo;

import com.tempo.config.TestConfigs;
import edu.wpi.first.math.geometry.Pose2d;

import com.tempo.internal.CorePose;

import com.tempo.internal.Point2d;

import com.google.gson.JsonArray;
import com.google.gson.JsonElement;
import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import com.tempo.internal.sim.TempoSimulator;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.Paths;
import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.TreeSet;

import static org.junit.jupiter.api.Assertions.*;
import com.tempo.internal.HeadingSpec;

/**
 * conformance suite: Java wrapper against core-generated fixtures.
 *
 * <p>Fixture directory: tests/fixtures/planning/ (generated + self-verified by
 * rust/core/tests/conformance.rs). This test file consumes the retained
 * fixture groups through the public Java API and asserts that the Java
 * wrapper produces results that agree with the Rust core within the tolerances
 * specified in each fixture (1e-6 for planner geometry; structural deep-equal
 * for auto round-trip).
 *
 * <p>cases.json: Replanner.build() per case, asserting 20 sampled poses
 * and position-based via progress.
 */
class ConformanceTest {

    /** shared planner cases resolved from the java/ working directory. */
    private static final Path CONFORMANCE =
        Paths.get("..", "tests", "fixtures", "planning");

    /**
     * every case name cases.json is allowed to contain.
     *
     * <p>the generic pose loop below substitutes defaults for any fixture field it
     * does not parse, so a new case that keeps the generic shape while adding
     * semantics (a replan_settings override, a follower_kind, a footprint, ...) would
     * pass while asserting nothing about the added dimension. Pinning the name set
     * turns a new case from the Rust generator into a failure here until the generic
     * loop is extended, or a dedicated test and an explicit skip are added. Python's
     * test_conformance.py and C++'s test_conformance.cpp carry the same pin.
     */
    private static final Set<String> EXPECTED_CASE_NAMES = Set.of(
        "straight_12m",
        "dogleg_via",
        "two_vias_scurve",
        "obstacle_detour",
        "terrain_allow_crossing",
        "carry_velocity",
        "end_rotation_90deg",
        "terrain_ordered_multicross",
        "drift_replan_blend");

    @AfterEach
    void tearDown() {
        Tempo.resetForTesting();
    }

    // Per-case pack/config setup

    /**
     * build a TempoConfig for a conformance case. Mirrors the Rust generator's
     * make_config: robot_radius_m=0.3, FollowerGains.defaults(),
     * ReplanSettings.defaults(). The per-case TrajectoryConstraints come from
     * the fixture.
     */
    private static TempoConfig makeConfig(TrajectoryConstraints constraints) {
        return TestConfigs.exact(
            ReplanSettings.defaults(),
            constraints,
            FollowerGains.defaults(),
            RobotFootprint.circle(0.3))
            .withObstacleMargin(edu.wpi.first.units.Units.Meters.of(0));
    }

    /**
     * the follower gains the core recorded the drift-replan case with: its
     * realized path depends on them, so the case names its own.
     */
    private static final FollowerGains DRIFT_GAINS = new FollowerGains(3.0, 0.0, 0.1, 4.0, 0.0, 0.1);

    /**
     * mirrors {@link #makeConfig(TrajectoryConstraints)} with a fixture-provided
     * {@link ReplanSettings} in place of {@code defaults()} and the case's
     * recorded gains. Used by {@link #driftReplanCaseMatchesCore}; every other
     * case uses the defaults()-based overload above.
     */
    private static TempoConfig makeConfig(
            TrajectoryConstraints constraints, ReplanSettings replanSettings) {
        return TestConfigs.exact(
            replanSettings,
            constraints,
            DRIFT_GAINS,
            RobotFootprint.circle(0.3))
            .withObstacleMargin(edu.wpi.first.units.Units.Meters.of(0));
    }

    /**
     * write pack_toml to a temp file, configure Tempo for testing, and return
     * the active GamePack. Caller must call Tempo.resetForTesting() after use
     * (handled by tearDown or explicitly in the per-case loop).
     */
    private static GamePack setupCase(
            String packToml,
            TrajectoryConstraints constraints,
            Path tempDir) throws IOException {
        Path packFile = tempDir.resolve("case.toml");
        Files.writeString(packFile, packToml);
        Tempo.configureForTesting(makeConfig(constraints), packFile);
        return Tempo.pack();
    }

    // group 1: planner cases, poses

    @Test
    void plannerCasesPosesMatchCore(@TempDir Path tempDir) throws IOException {
        String raw = Files.readString(
            CONFORMANCE.resolve("cases.json"), StandardCharsets.UTF_8);
        JsonArray cases = JsonParser.parseString(raw).getAsJsonArray();
        assertFalse(cases.isEmpty(), "cases.json must not be empty");

        // an unknown case fails here, before the generic loop below passes a case
        // whose semantics it does not parse. See EXPECTED_CASE_NAMES.
        Set<String> fixtureNames = new TreeSet<>();
        for (JsonElement el : cases) {
            fixtureNames.add(el.getAsJsonObject().get("name").getAsString());
        }
        assertEquals(
            new TreeSet<>(EXPECTED_CASE_NAMES), fixtureNames,
            "cases.json case set changed; update EXPECTED_CASE_NAMES "
                + "only after deciding how this suite covers the new/renamed case "
                + "(extend the generic loop or add a dedicated test)");

        for (JsonElement el : cases) {
            JsonObject caseObj = el.getAsJsonObject();
            String name = caseObj.get("name").getAsString();
            if ("drift_replan_blend".equals(name)) {
                // a tick-index-sampled drift/replan scenario rather than a static
                // 20-pose plan, so it is asserted by driftReplanCaseMatchesCore.
                continue;
            }
            double tol = caseObj.get("tolerance").getAsDouble();

            TrajectoryConstraints constraints =
                parseConstraints(caseObj.getAsJsonObject("constraints"));

            JsonObject startObj = caseObj.getAsJsonObject("start");
            CorePose startPose = new CorePose(
                startObj.get("x").getAsDouble(),
                startObj.get("y").getAsDouble(),
                startObj.get("heading").getAsDouble());

            JsonObject endObj = caseObj.getAsJsonObject("end");
            Point2d end = new Point2d(
                endObj.get("x").getAsDouble(),
                endObj.get("y").getAsDouble());

            List<Point2d> vias = parseVias(caseObj);
            long crossTerrainMask = caseObj.get("cross_terrain_mask").getAsLong();
            String packToml = caseObj.get("pack_toml").getAsString();
            JsonArray expectedPoses = caseObj.getAsJsonArray("sampled_poses");

            HeadingSpec rotation = parseRotation(caseObj);
            GamePack pack = setupCase(packToml, constraints, tempDir);
            Replanner r = Replanner.build(
                pack,
                makeConfig(constraints),
                Alliance.BLUE,
                rotation,
                startPose,
                end,
                0.0,
                pack.defaultAvoidMask(),
                List.of(),
                List.of(),
                crossingsFromCase(caseObj, crossTerrainMask, packToml),
                null,
                Control.standard(),
                CurveStyle.SMOOTH,
                vias);
            try {
                CorePose[] actual = r.corePlannedPoses(20);
                assertEquals(
                    expectedPoses.size(), actual.length,
                    "[" + name + "] plannedPoses(20) returned " + actual.length
                        + " poses, expected " + expectedPoses.size());
                // sample the commanded rotation heading profile via target_state:
                // the baked HeadingSpec output, which is the keyframes as they
                // arrived through JNA in the Rust core, and is distinct from the path
                // tangent. The 1e-3 rad tolerance (< 0.06°) is tight enough to catch
                // an ABI mis-mapping.
                double headingTol = 1e-3;
                double[] actualHeadings = r.sampledRotationHeadings(
                    expectedPoses.size());
                for (int i = 0; i < actual.length; i++) {
                    JsonObject exp = expectedPoses.get(i).getAsJsonObject();
                    double expX = exp.get("x").getAsDouble();
                    double expY = exp.get("y").getAsDouble();
                    assertTrue(
                        Math.abs(actual[i].xM() - expX) <= tol,
                        "[" + name + "] pose[" + i + "].x: got " + actual[i].xM()
                            + ", expected " + expX + " (tol=" + tol + ")");
                    assertTrue(
                        Math.abs(actual[i].yM() - expY) <= tol,
                        "[" + name + "] pose[" + i + "].y: got " + actual[i].yM()
                            + ", expected " + expY + " (tol=" + tol + ")");
                    if (exp.has("heading_rad")) {
                        double expHeading = exp.get("heading_rad").getAsDouble();
                        assertTrue(
                            Math.abs(actualHeadings[i] - expHeading) <= headingTol,
                            "[" + name + "] pose[" + i + "].heading_rad: got "
                                + actualHeadings[i]
                                + ", expected " + expHeading
                                + " (tol=" + headingTol + ")");
                    }
                }
            } finally {
                r.close();
            }
            Tempo.resetForTesting();
        }
    }

    // group 1: planner cases, via times

    @Test
    void plannerCasesViaProgressMatchesCore(@TempDir Path tempDir) throws IOException {
        String raw = Files.readString(
            CONFORMANCE.resolve("cases.json"), StandardCharsets.UTF_8);
        JsonArray cases = JsonParser.parseString(raw).getAsJsonArray();

        for (JsonElement el : cases) {
            JsonObject caseObj = el.getAsJsonObject();
            String name = caseObj.get("name").getAsString();

            List<Point2d> vias = parseVias(caseObj);
            if (vias.isEmpty()) {
                continue; // no vias to track
            }

            TrajectoryConstraints constraints =
                parseConstraints(caseObj.getAsJsonObject("constraints"));

            JsonObject startObj = caseObj.getAsJsonObject("start");
            CorePose startPose = new CorePose(
                startObj.get("x").getAsDouble(),
                startObj.get("y").getAsDouble(),
                startObj.get("heading").getAsDouble());

            JsonObject endObj = caseObj.getAsJsonObject("end");
            Point2d end = new Point2d(
                endObj.get("x").getAsDouble(),
                endObj.get("y").getAsDouble());

            long crossTerrainMask = caseObj.get("cross_terrain_mask").getAsLong();
            String packToml = caseObj.get("pack_toml").getAsString();

            GamePack pack = setupCase(packToml, constraints, tempDir);
            Replanner r = Replanner.build(
                pack,
                makeConfig(constraints),
                Alliance.BLUE,
                HeadingSpec.hold(startPose.headingRad()),
                startPose,
                end,
                0.0,
                pack.defaultAvoidMask(),
                List.of(),
                List.of(),
                crossingsFromCase(caseObj, crossTerrainMask, packToml),
                null,
                Control.standard(),
                CurveStyle.SMOOTH,
                vias);
            try {
                // Via progress is position-based and monotonic: a via counts as passed
                // once the robot reaches it. Drive to each via in order and confirm the
                // count steps up by one, identically across languages.
                assertEquals(0, r.viaPointsPassed(0.0), "[" + name + "] starts at 0");
                for (int k = 0; k < vias.size(); k++) {
                    Point2d via = vias.get(k);
                    r.tick(new CorePose(via.xM(), via.yM(), 0.0), 0.1 * (k + 1));
                    int count = r.viaPointsPassed(0.0);
                    assertEquals(k + 1, count,
                        "[" + name + "] reaching via " + k + " should advance count to "
                            + (k + 1) + ", got " + count);
                }
            } finally {
                r.close();
            }
            Tempo.resetForTesting();
        }
    }

    // drift-replan case: the one fixture case with non-default ReplanSettings

    /**
     * ReplanSettings field effect and replan decision, neither of which the cases
     * above reach: they build with {@code ReplanSettings.defaults()} and sample the
     * initial plan alone.
     *
     * <p>Reproduces the {@code drift_replan_blend} fixture case's tick loop through
     * {@link TempoSimulator} (the 50 Hz tick/integrate pattern {@link ShoveRecoveryTest}
     * uses), built with the fixture's non-default {@link ReplanSettings}, and compares
     * per-tick poses, tracking error and completion against the committed fixture at
     * every sampled tick index. A lower {@code trackingErrorThresholdM} makes the same
     * drift trip a replan, so both the field effect and the replan/blend decision it
     * produces have to agree with the Rust core.
     */
    @Test
    void driftReplanCaseMatchesCore(@TempDir Path tempDir) throws IOException {
        String raw = Files.readString(
            CONFORMANCE.resolve("cases.json"), StandardCharsets.UTF_8);
        JsonArray cases = JsonParser.parseString(raw).getAsJsonArray();
        JsonObject caseObj = findCase(cases, "drift_replan_blend");

        double tol = caseObj.get("tolerance").getAsDouble();
        TrajectoryConstraints constraints =
            parseConstraints(caseObj.getAsJsonObject("constraints"));
        ReplanSettings replanSettings =
            parseReplanSettings(caseObj.getAsJsonObject("replan_settings"));

        JsonObject startObj = caseObj.getAsJsonObject("start");
        CorePose startPose = new CorePose(
            startObj.get("x").getAsDouble(),
            startObj.get("y").getAsDouble(),
            startObj.get("heading").getAsDouble());
        JsonObject endObj = caseObj.getAsJsonObject("end");
        Point2d end = new Point2d(
            endObj.get("x").getAsDouble(), endObj.get("y").getAsDouble());
        String packToml = caseObj.get("pack_toml").getAsString();

        JsonObject drift = caseObj.getAsJsonObject("drift");
        double driftDx = drift.get("dx").getAsDouble();
        double driftDy = drift.get("dy").getAsDouble();
        double driftAtS = drift.get("at_s").getAsDouble();

        Path packFile = tempDir.resolve("drift.toml");
        Files.writeString(packFile, packToml);
        Tempo.configureForTesting(makeConfig(constraints, replanSettings), packFile);
        try {
            TempoSimulator sim = new TempoSimulator(
                startPose, end, Alliance.BLUE,
                (edu.wpi.first.math.geometry.Rotation2d) null, 0.0,
                new TempoSimulator.Shove(driftAtS, driftDx, driftDy));
            sim.run();

            List<TempoSimulator.Frame> frames = sim.frames();
            int totalTicks = caseObj.get("total_ticks").getAsInt();
            assertEquals(totalTicks, frames.size(),
                "[drift_replan_blend] recorded " + frames.size()
                    + " frames, fixture expects " + totalTicks);

            JsonArray expectedPoses = caseObj.getAsJsonArray("sampled_poses");
            for (JsonElement el : expectedPoses) {
                JsonObject exp = el.getAsJsonObject();
                int idx = exp.get("tick_index").getAsInt();
                TempoSimulator.Frame f = frames.get(idx);
                assertTrue(
                    Math.abs(f.actualPose().xM() - exp.get("x").getAsDouble()) <= tol,
                    "[drift_replan_blend] frame[" + idx + "].x: got "
                        + f.actualPose().xM() + ", expected " + exp.get("x").getAsDouble());
                assertTrue(
                    Math.abs(f.actualPose().yM() - exp.get("y").getAsDouble()) <= tol,
                    "[drift_replan_blend] frame[" + idx + "].y: got "
                        + f.actualPose().yM() + ", expected " + exp.get("y").getAsDouble());
                assertTrue(
                    Math.abs(f.actualPose().headingRad()
                        - exp.get("heading_rad").getAsDouble()) <= tol,
                    "[drift_replan_blend] frame[" + idx + "].heading_rad: got "
                        + f.actualPose().headingRad() + ", expected "
                        + exp.get("heading_rad").getAsDouble());
                assertTrue(
                    Math.abs(f.trackingErrorM()
                        - exp.get("tracking_error_m").getAsDouble()) <= tol,
                    "[drift_replan_blend] frame[" + idx + "].tracking_error_m: got "
                        + f.trackingErrorM() + ", expected "
                        + exp.get("tracking_error_m").getAsDouble());
                assertEquals(
                    exp.get("complete").getAsBoolean(), f.complete(),
                    "[drift_replan_blend] frame[" + idx + "].complete mismatch");
            }

            TempoSimulator.Frame last = frames.get(frames.size() - 1);
            assertTrue(last.complete(), "drift_replan_blend did not complete");
        } finally {
            Tempo.resetForTesting();
        }
    }

    private static HeadingSpec parseRotation(JsonObject caseObj) {
        double start = caseObj.has("start_heading_rad")
            ? caseObj.get("start_heading_rad").getAsDouble() : 0.0;
        boolean faceTravel = caseObj.has("face_travel")
            && caseObj.get("face_travel").getAsBoolean();
        java.util.List<HeadingSpec.Keyframe> kfs = new java.util.ArrayList<>();
        if (caseObj.has("rotation_keyframes")
                && caseObj.get("rotation_keyframes").isJsonArray()) {
            for (JsonElement e : caseObj.getAsJsonArray("rotation_keyframes")) {
                JsonObject k = e.getAsJsonObject();
                Double cap = (k.has("max_turn_rate_rad_s")
                        && !k.get("max_turn_rate_rad_s").isJsonNull())
                    ? k.get("max_turn_rate_rad_s").getAsDouble() : null;
                kfs.add(new HeadingSpec.Keyframe(
                    k.get("at_fraction").getAsDouble(),
                    k.get("angle_rad").getAsDouble(),
                    cap));
            }
        }
        return new HeadingSpec(start, faceTravel, kfs);
    }

    private static TrajectoryConstraints parseConstraints(JsonObject c) {
        return new TrajectoryConstraints(
            c.get("maxVelocityMps").getAsDouble(),
            c.get("maxAccelerationMps2").getAsDouble(),
            c.get("maxCentripetalMps2").getAsDouble(),
            c.get("startVelocityMps").getAsDouble(),
            c.get("endVelocityMps").getAsDouble());
    }

    /** Parse a fixture case's {@code replan_settings} object, field-for-field. */
    private static ReplanSettings parseReplanSettings(JsonObject rs) {
        return new ReplanSettings(
            rs.get("enabled").getAsBoolean(),
            rs.get("tracking_error_threshold_m").getAsDouble(),
            rs.get("min_interval_s").getAsDouble(),
            rs.get("blend_duration_s").getAsDouble(),
            rs.get("async_replan").getAsBoolean(),
            ReplanMode.REJOIN_PATH);
    }

    /** Find a named case in the parsed {@code cases.json} array. */
    private static JsonObject findCase(JsonArray cases, String name) {
        for (JsonElement el : cases) {
            JsonObject o = el.getAsJsonObject();
            if (name.equals(o.get("name").getAsString())) {
                return o;
            }
        }
        throw new AssertionError("case not found in cases.json: " + name);
    }

    private static List<Point2d> parseVias(JsonObject caseObj) {
        List<Point2d> vias = new ArrayList<>();
        if (caseObj.has("vias") && !caseObj.get("vias").isJsonNull()) {
            for (JsonElement v : caseObj.getAsJsonArray("vias")) {
                JsonObject vo = v.getAsJsonObject();
                vias.add(new Point2d(
                    vo.get("x").getAsDouble(),
                    vo.get("y").getAsDouble()));
            }
        }
        return vias;
    }

    /**
     * build the ordered crossing list for a planner case. If the fixture carries
     * a non-empty {@code cross_order} (the ordered {@code .cross(Terrain)}
     * surface: {@code [{terrainIndex, allowanceM}, ...]} in crossing order),
     * that takes precedence: each entry's {@code terrainIndex} is resolved to the
     * pack's {@code i}-th declared {@code [[terrain]]} id (declaration order),
     * preserving both order and allowance. Otherwise falls back to the legacy
     * {@code cross_terrain_mask} bitmask (unordered, zero-allowance).
     */
    private static List<Composer.Crossing> crossingsFromCase(
            JsonObject caseObj, long mask, String packToml) {
        JsonElement orderEl = caseObj.get("cross_order");
        if (orderEl != null && orderEl.isJsonArray() && orderEl.getAsJsonArray().size() > 0) {
            List<String> terrainIds = parseTerrainIdsInOrder(packToml);
            List<Composer.Crossing> crossings = new ArrayList<>();
            for (JsonElement e : orderEl.getAsJsonArray()) {
                JsonObject o = e.getAsJsonObject();
                int idx = o.get("terrainIndex").getAsInt();
                double allowance = o.get("allowanceM").getAsDouble();
                if (idx >= 0 && idx < terrainIds.size()) {
                    crossings.add(new Composer.Crossing(terrainIds.get(idx), allowance));
                }
            }
            return crossings;
        }
        return crossingsFromMask(mask, packToml);
    }

    /**
     * the fixture format encodes crossable terrain as a {@code u64} bitmask
     * over {@code pack.terrain[]} in TOML declaration order (the legacy
     * conformance-fixture representation, kept stable across languages; see
     * rust/core/tests/conformance.rs's own {@code make_config}). Convert
     * bit {@code i} set -> the {@code i}-th declared {@code [[terrain]]} id, at
     * minimal-clip allowance (0 m), exactly like the Rust test harness does.
     */
    private static List<Composer.Crossing> crossingsFromMask(long mask, String packToml) {
        if (mask == 0) {
            return List.of();
        }
        List<String> terrainIds = parseTerrainIdsInOrder(packToml);
        List<Composer.Crossing> crossings = new ArrayList<>();
        for (int i = 0; i < 64 && i < terrainIds.size(); i++) {
            if ((mask & (1L << i)) != 0) {
                crossings.add(new Composer.Crossing(terrainIds.get(i), 0.0));
            }
        }
        return crossings;
    }

    /** Extract {@code [[terrain]] id = "..."} values from a pack TOML, in declaration order. */
    private static List<String> parseTerrainIdsInOrder(String packToml) {
        List<String> ids = new ArrayList<>();
        java.util.regex.Matcher blockMatcher =
            java.util.regex.Pattern.compile("\\[\\[terrain\\]\\]([\\s\\S]*?)(?=\\[\\[|$)")
                .matcher(packToml);
        while (blockMatcher.find()) {
            java.util.regex.Matcher idMatcher =
                java.util.regex.Pattern.compile("(?m)^id\\s*=\\s*\"([^\"]*)\"")
                    .matcher(blockMatcher.group(1));
            if (idMatcher.find()) {
                ids.add(idMatcher.group(1));
            }
        }
        return ids;
    }
}
