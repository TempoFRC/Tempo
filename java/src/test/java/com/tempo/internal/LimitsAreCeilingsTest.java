package com.tempo.internal;

import com.tempo.config.ModuleConfigs;
import com.tempo.config.MeasuredConfigs;
import com.tempo.config.MecanumConfigs;
import com.tempo.config.BumperConfigs;
import com.tempo.config.LimitsConfigs;
import com.tempo.config.TestConfigs;
import static org.junit.jupiter.api.Assertions.assertEquals;

import com.google.gson.JsonArray;
import com.google.gson.JsonElement;
import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import com.tempo.Speed;
import com.tempo.TrajectoryConstraints;
import com.tempo.config.TempoConfig;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.Units;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import org.junit.jupiter.api.Test;

/**
 * a stated limit rises to the drivetrain's ceiling and no further, against
 * {@code limitsAreCeilings.json}, which Python, C++ and the core replay too.
 */
class LimitsAreCeilingsTest {

    private static final Path FIXTURE = Path.of("../tests/fixtures/api/limitsAreCeilings.json");

    private static void assertClose(double expected, double actual, String what) {
        assertEquals(expected, actual, Math.abs(expected) * 1e-12, what);
    }

    private static TempoConfig build(JsonObject table, JsonObject c) {
        JsonObject drive = table.getAsJsonObject("drivetrain").deepCopy();
        if (c.has("drive")) {
            for (Map.Entry<String, JsonElement> entry : c.getAsJsonObject("drive").entrySet()) {
                drive.add(entry.getKey(), entry.getValue());
            }
        }
        JsonArray frame = drive.getAsJsonArray("frameWidthLength");
        TempoConfig config = new TempoConfig()
            .withFrame(frame.get(0).getAsDouble(), frame.get(1).getAsDouble())
            .withBumpers(new BumperConfigs().thickness(drive.get("bumpersM").getAsDouble()));
        LimitsConfigs limits = null;
        if (c.has("trajectory")) {
            JsonObject stated = c.getAsJsonObject("trajectory");
            if (stated.has("angularVelocity") || stated.has("angularAcceleration")) {
                // angular values inside whole constraints stay in the trajectory limits
                double acceleration = stated.get("acceleration").getAsDouble();
                limits = LimitsConfigs.of(new TrajectoryConstraints(
                    stated.get("velocity").getAsDouble(), acceleration,
                    stated.has("centripetal") ? stated.get("centripetal").getAsDouble() : acceleration,
                    0.0, 0.0, 0.0,
                    stated.has("angularVelocity") ? stated.get("angularVelocity").getAsDouble() : 0.0,
                    stated.has("angularAcceleration")
                        ? stated.get("angularAcceleration").getAsDouble() : 0.0));
            } else {
                limits = new LimitsConfigs().maxVelocity(
                    Units.MetersPerSecond.of(stated.get("velocity").getAsDouble()));
                if (stated.has("acceleration")) limits.maxAcceleration(
                    Units.MetersPerSecondPerSecond.of(stated.get("acceleration").getAsDouble()));
                if (stated.has("centripetal")) limits.maxCentripetal(
                    Units.MetersPerSecondPerSecond.of(stated.get("centripetal").getAsDouble()));
            }
        }
        if (c.has("trajectoryOf")) {
            JsonArray v = c.getAsJsonArray("trajectoryOf");
            limits = LimitsConfigs.of(new TrajectoryConstraints(v.get(0).getAsDouble(),
                v.get(1).getAsDouble(), v.get(2).getAsDouble(), v.get(3).getAsDouble(),
                v.get(4).getAsDouble(), v.get(5).getAsDouble(), v.get(6).getAsDouble(),
                v.get(7).getAsDouble()));
        }
        if ("swerve".equals(c.get("drivetrain").getAsString())) {
            List<Translation2d> offsets = new ArrayList<>();
            for (JsonElement o : drive.getAsJsonArray("moduleOffsets")) {
                offsets.add(new Translation2d(o.getAsJsonArray().get(0).getAsDouble(),
                    o.getAsJsonArray().get(1).getAsDouble()));
            }
            config.withModule(new ModuleConfigs().wheelRadius(drive.get("wheelRadiusM").getAsDouble()).topSpeed(drive.get("speedAt12VMps").getAsDouble()).cof(drive.get("wheelCof").getAsDouble()).motor(com.tempo.PinnedMotors.krakenX60Foc(1)).ratio(drive.get("gearReduction").getAsDouble()).statorCurrentLimit(drive.get("currentLimitA").getAsDouble()).motorCount(drive.get("motorCount").getAsInt())).withMass(Units.Kilograms.of(drive.get("massKg").getAsDouble())).withModuleOffsets(offsets.toArray(new Translation2d[0]));
            if (c.has("angular")) {
                double velocity = c.getAsJsonArray("angular").get(0).getAsDouble();
                double acceleration = c.getAsJsonArray("angular").get(1).getAsDouble();
                if (limits == null) limits = new LimitsConfigs();
                if (velocity > 0.0) limits.maxAngularVelocity(Units.RadiansPerSecond.of(velocity));
                if (acceleration > 0.0) {
                    limits.maxAngularAcceleration(Units.RadiansPerSecondPerSecond.of(acceleration));
                }
            }
        } else {
            config.withMecanum(new MecanumConfigs());
        }
        if (limits != null) config.withLimits(limits);
        if (c.has("measured")) {
            JsonObject m = c.getAsJsonObject("measured");
            MeasuredConfigs measured = new MeasuredConfigs();
            if (m.has("maxVelocityMps")) measured.maxVelocity(m.get("maxVelocityMps").getAsDouble());
            if (m.has("maxAccelerationMps2")) {
                measured.maxAcceleration(m.get("maxAccelerationMps2").getAsDouble());
            }
            config.withMeasured(measured);
        }
        return config;
    }

    @Test
    void statedLimitsRiseToTheDrivetrainsCeilingsAndNoFurther() throws IOException {
        JsonObject table = JsonParser.parseString(Files.readString(FIXTURE)).getAsJsonObject();
        for (JsonElement element : table.getAsJsonArray("cases")) {
            JsonObject c = element.getAsJsonObject();
            String name = c.get("name").getAsString();
            TempoConfig config = build(table, c);
            TrajectoryConstraints full = Speed.FULL.of(config);
            double[] actual = {full.maxVelocityMps(), full.maxAccelerationMps2(),
                full.maxCentripetalMps2(), full.maxAngularVelocityRadS(),
                full.maxAngularAccelerationRadS2()};
            JsonObject expected = c.getAsJsonObject("expected");
            for (int i = 0; i < actual.length; i++) {
                assertClose(expected.getAsJsonArray("full").get(i).getAsDouble(), actual[i],
                    name + " full " + i);
            }
            double[] angular = {AngularDefaults.velocityRadps(config),
                AngularDefaults.accelerationRadps2(config)};
            double[] ceilings = ConfigHandle.of(config).angularCeilings();
            double[] command = ConfigHandle.of(config).commandCeilings();
            JsonElement wantCommand = expected.get("commandCeilings");
            if (wantCommand.isJsonNull()) {
                assertEquals(null, command, name + " command ceilings");
            } else {
                for (int i = 0; i < 5; i++) {
                    assertClose(wantCommand.getAsJsonArray().get(i).getAsDouble(), command[i],
                        name + " command ceiling " + i);
                }
            }
            double[] robot = ConfigHandle.robotAngularWithinDrivetrain(config);
            double[] stated = {config.maxAngularVelocityRadps(), config.maxAngularAccelerationRadps2()};
            for (int i = 0; i < 2; i++) {
                double want = expected.getAsJsonArray("angular").get(i).getAsDouble();
                assertClose(want, angular[i], name + " angular " + i);
                JsonElement ceiling = expected.getAsJsonArray("angularCeilings").get(i);
                if (ceiling.isJsonNull()) {
                    assertEquals(Double.POSITIVE_INFINITY, ceilings[i], name + " ceiling " + i);
                } else {
                    assertClose(ceiling.getAsDouble(), ceilings[i], name + " ceiling " + i);
                }
                if (stated[i] > 0.0) assertClose(want, robot[i], name + " robot " + i);
            }
            // a standalone replanner takes the same limits a route plans with
            TrajectoryConstraints within = ConfigHandle.withinDrivetrain(config);
            assertClose(actual[0], within.maxVelocityMps(), name + " within velocity");
            assertClose(actual[1], within.maxAccelerationMps2(), name + " within acceleration");
            assertClose(actual[2], within.maxCentripetalMps2(), name + " within centripetal");
        }
    }
}
