package com.tempo;

import com.tempo.config.ModuleConfigs;
import com.tempo.config.TestConfigs;
import static edu.wpi.first.units.Units.Kilograms;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.google.gson.JsonArray;
import com.google.gson.JsonElement;
import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import com.tempo.config.TempoConfig;
import com.tempo.internal.ComposerAccess;
import com.tempo.internal.CorePose;
import com.tempo.internal.CoreSpeeds;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.system.plant.DCMotor;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;

/**
 * a route whose drivetrain reports its motion steps its first command from that motion within
 * the first leg's limits, against {@code tests/fixtures/api/measuredMotion.json}, the table
 * Python and C++ replay too.
 */
class MeasuredMotionTest {
    private static final Path FIXTURE = Path.of("../tests/fixtures/api/measuredMotion.json");

    private static double inches(double value) {
        return value * 0.0254;
    }

    private static void configure(JsonObject robot) {
        JsonArray offsets = robot.getAsJsonArray("moduleOffsets");
        Translation2d[] modules = new Translation2d[offsets.size()];
        for (int i = 0; i < modules.length; i++) {
            JsonArray xy = offsets.get(i).getAsJsonArray();
            modules[i] = new Translation2d(xy.get(0).getAsDouble(), xy.get(1).getAsDouble());
        }
        TestConfigs.Part swerve = c -> c.withModule(new ModuleConfigs().wheelRadius(inches(2)).topSpeed(4.81584).cof(2.0).motor(DCMotor.getKrakenX60Foc(1)).ratio(6.03).statorCurrentLimit(100.0).motorCount(1)).withMass(Kilograms.of(60.6226203)).withModuleOffsets(modules);
        TestConfigs.Part footprint = c -> c.withFrame(inches(27.5), inches(27.0));
        Tempo.configureForTesting(TestConfigs.assemble(swerve, footprint),
            Path.of("../assets/fields/rebuilt-2026.toml"));
    }

    @AfterEach
    void reset() {
        Tempo.resetForTesting();
    }

    @Test
    void aNonFiniteClockDiscardsTheMeasuredReading() throws IOException {
        JsonObject table = JsonParser.parseString(Files.readString(FIXTURE)).getAsJsonObject();
        configure(table.getAsJsonObject("robot"));
        for (boolean started : new boolean[] {false, true}) {
            for (double clock : new double[] {Double.NaN, Double.POSITIVE_INFINITY,
                    Double.NEGATIVE_INFINITY}) {
                Composer route = Composer.startAt(TestPoses.wpiPose(2, 2, 0))
                    .limits(2, 1, 1).to(6, 2);
                try (TempoAuto auto = ComposerAccess.newRuntime(route)) {
                    CorePose pose = new CorePose(2, 2, 0);
                    if (started) auto.tick(pose, 0.0);
                    auto.setMeasuredMotion(1.5, 0, 0);
                    auto.tick(pose, clock);
                    CoreSpeeds resumed = auto.tick(pose, 0.02);
                    // the discarded 1.5 m/s is not what the command steps from: it is
                    // within one loop of the acceleration ceiling of rest
                    double ceiling = com.tempo.internal.ConfigHandle.of(Tempo.config())
                        .commandCeilings()[1];
                    assertTrue(resumed.linearSpeed() <= ceiling * 0.02 + 1e-9,
                        resumed.toString());
                }
            }
        }
    }

    @Test
    void theFirstCommandStepsFromTheMeasuredMotion() throws IOException {
        JsonObject table = JsonParser.parseString(Files.readString(FIXTURE)).getAsJsonObject();
        configure(table.getAsJsonObject("robot"));
        for (JsonElement element : table.getAsJsonArray("cases")) {
            JsonObject c = element.getAsJsonObject();
            String name = c.get("name").getAsString();
            JsonArray start = c.getAsJsonArray("start");
            JsonArray target = c.getAsJsonArray("target");
            JsonArray limits = c.getAsJsonArray("limits");
            double heading = start.get(2).getAsDouble();
            Composer route = Composer.startAt(TestPoses.wpiPose(
                    start.get(0).getAsDouble(), start.get(1).getAsDouble(), heading))
                .limits(limits.get(0).getAsDouble(), limits.get(1).getAsDouble(),
                    limits.get(2).getAsDouble())
                .to(target.get(0).getAsDouble(), target.get(1).getAsDouble());
            double measuredX = 0.0;
            double measuredY = 0.0;
            try (TempoAuto auto = ComposerAccess.newRuntime(route)) {
                if (!c.get("measured").isJsonNull()) {
                    JsonArray measured = c.getAsJsonArray("measured");
                    double vx = measured.get(0).getAsDouble();
                    double vy = measured.get(1).getAsDouble();
                    auto.setMeasuredMotion(vx, vy, measured.get(2).getAsDouble());
                    measuredX = vx * Math.cos(heading) - vy * Math.sin(heading);
                    measuredY = vx * Math.sin(heading) + vy * Math.cos(heading);
                }
                CoreSpeeds first = auto.tick(new CorePose(start.get(0).getAsDouble(),
                    start.get(1).getAsDouble(), heading), 0.0);
                double fieldX = first.vxMps() * Math.cos(heading) - first.vyMps() * Math.sin(heading);
                double fieldY = first.vxMps() * Math.sin(heading) + first.vyMps() * Math.cos(heading);
                double step = Math.hypot(fieldX - measuredX, fieldY - measuredY);
                assertTrue(step <= c.get("maxStep").getAsDouble(),
                    name + ": " + first + " steps " + step + " from the measured motion");
            }
        }
    }
}
