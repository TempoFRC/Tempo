package com.tempo;

import com.tempo.config.TestConfigs;
import edu.wpi.first.math.geometry.Pose2d;

import com.tempo.internal.CorePose;

import com.google.gson.JsonArray;
import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import com.tempo.internal.HeadingSpec;
import com.tempo.internal.Point2d;
import edu.wpi.first.math.geometry.Rotation2d;
import org.junit.jupiter.api.Test;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;

import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * {@code tests/fixtures/api/fractionBasis.json}: an aim's {@code from(fraction)} arms
 * where the robot has covered that fraction of the distance along the planned path,
 * the point the core, the other bindings and the editor place it at. The straight leg
 * accelerates from rest and brakes to a stop, so a fraction of its duration would arm
 * 0.25 and 0.75 well inside the slow ends.
 */
class FractionBasisTest {

    private static final double TICK_S = 0.002;
    private static final double TURNED_RAD = 1.0;

    @Test
    void aimsArmWhereTheSharedFractionsOfThePathLand() throws IOException {
        JsonObject fixture = JsonParser.parseString(Files.readString(
            Path.of("../tests/fixtures/api/fractionBasis.json"))).getAsJsonObject();
        double tolerance = fixture.get("toleranceM").getAsDouble();
        JsonObject leg = fixture.getAsJsonObject("leg");
        JsonArray start = leg.getAsJsonArray("start");
        JsonArray end = leg.getAsJsonArray("end");
        CorePose from = new CorePose(start.get(0).getAsDouble(), start.get(1).getAsDouble(), 0.0);
        Point2d to = new Point2d(end.get(0).getAsDouble(), end.get(1).getAsDouble());
        TempoConfig config = TestConfigs.exact(ReplanSettings.defaults().disabled(),
            new TrajectoryConstraints(4, 2, 8, 0, 0),
            new FollowerGains(3, 0, 0.1, 4, 0, 0.1),
            RobotFootprint.square(0.6));
        try (GamePack pack = GamePack.fromToml(leg.get("packToml").getAsString())) {
            for (var value : leg.getAsJsonArray("cases")) {
                JsonObject testCase = value.getAsJsonObject();
                double fraction = testCase.get("fraction").getAsDouble();
                JsonArray point = testCase.getAsJsonArray("point");
                List<Aim> aims = List.of(
                    Aim.heading(new Rotation2d(TURNED_RAD)).from(fraction));
                try (Replanner r = Replanner.build(
                        pack, config, Alliance.NEUTRAL, HeadingSpec.hold(0.0), from, to, 0.0,
                        pack.defaultAvoidMask(), List.of(), List.of(), List.of(), null,
                        Control.standard(), CurveStyle.SMOOTH, List.of(), aims, null)) {
                    CorePose armed = null;
                    for (double t = 0.0; t < 20.0 && armed == null; t += TICK_S) {
                        CorePose pose = r.coreTargetPose(t);
                        assertNotNull(pose);
                        if (Math.abs(r.tick(pose, t).omegaRadPs()) > 1e-6) {
                            armed = pose;
                            assertTrue(r.legDistanceFraction(pose, t) >= fraction);
                        }
                    }
                    assertNotNull(armed, "the aim at " + fraction + " never armed");
                    double off = Math.hypot(armed.xM() - point.get(0).getAsDouble(),
                        armed.yM() - point.get(1).getAsDouble());
                    assertTrue(off <= tolerance, "the aim at " + fraction + " armed at ("
                        + armed.xM() + ", " + armed.yM() + "), " + off + " m from " + point);
                }
            }
        }
    }
}
