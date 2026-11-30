package com.tempo.internal;

import com.tempo.Speed;
import com.tempo.config.TempoConfig;

import edu.wpi.first.math.geometry.Translation2d;

import java.util.ArrayList;
import java.util.List;

/**
 * the chassis angular limits a route runs under when the robot config names none.
 *
 * <p>A holonomic robot's wheels turn the chassis about its center, so the fastest turn is the
 * one that drives the outermost wheel at its top speed: {@code v / r} rad/s for the robot's
 * {@link Speed#FULL} velocity {@code v} and the drive radius {@code r} (the largest swerve
 * module offset; a mecanum drive's largest {@code |x| + |y|} wheel offset; without module
 * offsets the footprint's: its circumradius for swerve, its largest {@code |x| + |y|} vertex
 * for mecanum, {@code sqrt(2)} times the robot radius without an outline).
 *
 * <p>The angular acceleration is the chassis torque over its moment of inertia. The wheels
 * push with the force that gives {@code Speed.FULL}'s acceleration {@code a}, within the drive
 * current limit and grip, through their mean lever arm {@code r} (the swerve module offset, a
 * mecanum wheel's {@code |x| + |y|}), against a uniform plate over the bumper outline (the
 * drivetrain frame grown by its bumper thicknesses), or over the outline when the footprint
 * names no frame: {@code a r / k^2} rad/s^2 for the squared radius of gyration {@code k^2}.
 * Without wheel positions the drive radius would overstate the lever arm, and the cap is
 * {@code a / r} over the drive radius. A differential drive's
 * turn rate follows its path's curvature and takes no default. A cap the config names is kept
 * as named up to the drivetrain's ceiling, and an infinite one runs at that ceiling, or
 * uncapped where the config has no drive model.
 *
 * <p>{@code tests/fixtures/api/defaultAngularLimits.json} pins the arithmetic for Java,
 * Python and C++.
 */
public final class AngularDefaults {

    private AngularDefaults() {}

    /** the turn-rate cap (rad/s) routes run under: the config's, else the default; 0 for none. */
    public static double velocityRadps(TempoConfig config) {
        // the core resolves both caps of an immutable config once (ConfigHandle)
        return ConfigHandle.of(config).angular()[0];
    }

    /** the angular acceleration cap (rad/s^2) routes run under; 0 for none. */
    public static double accelerationRadps2(TempoConfig config) {
        return ConfigHandle.of(config).angular()[1];
    }

    /**
     * the cap a route runs under given the one the config states and the default: a positive
     * finite statement is kept, positive infinity leaves the turn uncapped (0), and anything
     * else takes the default.
     */
    public static double effective(double stated, double derived) {
        return AuthoringQuery.scalar("effectiveAngular", new String[] {"stated", "derived"}, stated, derived);
    }

    /**
     * the default chassis angular acceleration (rad/s^2) for a drive of {@code kind}
     * ({@code "swerve"}, {@code "mecanum"} or {@code "differential"}) with linear acceleration
     * {@code accelerationMps2}: {@code a r / k^2} for the mean lever arm {@code r} of its wheel
     * offsets and the squared radius of gyration of the bumper outline (or the outline), and
     * {@code a} over the drive radius without wheel offsets; 0 where that is not a finite
     * positive rate. {@code frameAndBumpersM} is
     * {@code {length, width}} or {@code {length, width, front, back, left, right}}, null when no
     * frame is known.
     */
    public static double accelerationRadps2(String kind, List<double[]> moduleOffsets,
            List<double[]> vertices, double[] frameAndBumpersM, Double mecanumTurnRadiusM,
            double robotRadiusM, double accelerationMps2) {
        var request = new com.google.gson.JsonObject();
        request.addProperty("op", "angularAcceleration");
        request.addProperty("kind", kind);
        request.addProperty("robotRadius", robotRadiusM);
        request.addProperty("mecanumTurnRadius", mecanumTurnRadiusM);
        request.add("acceleration", AuthoringQuery.numbers(accelerationMps2).get(0));
        request.add("moduleOffsets", pointsJson(moduleOffsets));
        request.add("vertices", pointsJson(vertices));
        request.add("frame", frameAndBumpersM == null ? com.google.gson.JsonNull.INSTANCE
            : AuthoringQuery.numbers(frameAndBumpersM[0], frameAndBumpersM[1]));
        request.add("bumpers", frameAndBumpersM == null || frameAndBumpersM.length < 6
            ? com.google.gson.JsonNull.INSTANCE
            : AuthoringQuery.numbers(frameAndBumpersM[2], frameAndBumpersM[3],
                frameAndBumpersM[4], frameAndBumpersM[5]));
        return AuthoringQuery.call(request, null).getAsDouble();
    }

    private static com.google.gson.JsonArray pointsJson(List<double[]> points) {
        var out = new com.google.gson.JsonArray();
        if (points != null) {
            for (double[] point : points) out.add(AuthoringQuery.numbers(point));
        }
        return out;
    }

    /** {@code {v / r, a / r}}, each 0 when it is not a finite positive rate. */
    public static double[] caps(double radiusM, double velocityMps, double accelerationMps2) {
        var request = new com.google.gson.JsonObject();
        request.addProperty("op", "angularCaps");
        request.add("radius", AuthoringQuery.numbers(radiusM).get(0));
        request.add("velocity", AuthoringQuery.numbers(velocityMps).get(0));
        request.add("acceleration", AuthoringQuery.numbers(accelerationMps2).get(0));
        var result = AuthoringQuery.call(request, null).getAsJsonArray();
        return new double[] {result.get(0).getAsDouble(), result.get(1).getAsDouble()};
    }

    /** the radius the wheels of {@code config}'s drivetrain turn the chassis about. */
    public static double driveRadiusM(TempoConfig config) {
        switch (config.drivetrainType()) {
            case DIFFERENTIAL:
                return 0.0;
            case MECANUM: {
                List<double[]> vertices = new ArrayList<>();
                for (Translation2d vertex : config.footprint().vertices()) {
                    vertices.add(new double[] {vertex.getX(), vertex.getY()});
                }
                TempoConfig.Mecanum mecanum = config.mecanum();
                Double stated = mecanum == null ? null : mecanum.turnRadiusM();
                return mecanumRadiusM(stated, vertices, config.robotRadiusM());
            }
            default: {
                Translation2d[] offsets = config.moduleOffsets();
                List<double[]> points = null;
                if (offsets != null) {
                    points = new ArrayList<>();
                    for (Translation2d offset : offsets) {
                        points.add(new double[] {offset.getX(), offset.getY()});
                    }
                }
                return swerveRadiusM(points, config.robotRadiusM());
            }
        }
    }

    /** the largest module offset, or {@code robotRadiusM} without offsets. */
    public static double swerveRadiusM(List<double[]> moduleOffsets, double robotRadiusM) {
        return radius("swerve", moduleOffsets, null, null, robotRadiusM);
    }

    /**
     * the stated mecanum turn radius, else the largest {@code |x| + |y|} over the outline's
     * vertices, else {@code sqrt(2)} times the robot radius: the core's mecanum turn radius.
     */
    public static double mecanumRadiusM(Double statedM, List<double[]> vertices,
            double robotRadiusM) {
        return radius("mecanum", null, vertices, statedM, robotRadiusM);
    }

    private static double radius(String kind, List<double[]> offsets, List<double[]> vertices,
            Double stated, double robotRadius) {
        var request = new com.google.gson.JsonObject();
        request.addProperty("op", "radius");
        request.addProperty("kind", kind);
        request.addProperty("robotRadius", robotRadius);
        request.addProperty("mecanumTurnRadius", stated);
        var points = new com.google.gson.JsonArray();
        for (double[] point : offsets != null ? offsets : vertices != null ? vertices : List.<double[]>of()) {
            points.add(AuthoringQuery.numbers(point));
        }
        request.add(offsets != null ? "moduleOffsets" : "vertices", points);
        return AuthoringQuery.call(request, null).getAsDouble();
    }
}
