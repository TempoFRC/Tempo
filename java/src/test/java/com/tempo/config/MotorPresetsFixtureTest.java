package com.tempo.config;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;

import com.google.gson.JsonArray;
import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import edu.wpi.first.math.system.plant.DCMotor;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Map;
import org.junit.jupiter.api.Test;

/**
 * WPILib's DCMotor on the WPILib this artifact was built against, against the line of
 * {@code tests/fixtures/api/motorPresets.json} that Python's wpimath and C++'s presets check
 * too, so a robot gets the same motor model in every language on one WPILib release. The
 * table's {@code javaDiffers} holds the fields where WPILib's own Java and C++ DCMotor disagree.
 */
class MotorPresetsFixtureTest {
    @Test void dcMotorMatchesTheTableForThisWpilib() throws IOException {
        JsonObject table = JsonParser.parseString(Files.readString(
            Path.of("../tests/fixtures/api/motorPresets.json"))).getAsJsonObject();
        JsonObject lines = table.getAsJsonObject("lines");
        JsonObject javaDiffers = table.getAsJsonObject("javaDiffers");
        String version = edu.wpi.first.wpilibj.util.WPILibVersion.Version;
        JsonObject line = lines.getAsJsonObject(version.startsWith("2026.") ? "2026" : version);
        assertNotNull(line, "motorPresets.json has no line for WPILib " + version);
        Map<String, DCMotor> motors = Map.of(
            "kraken_x60", DCMotor.getKrakenX60(1),
            "kraken_x60_foc", DCMotor.getKrakenX60Foc(1),
            "falcon500", DCMotor.getFalcon500(1),
            "falcon500_foc", DCMotor.getFalcon500Foc(1),
            "neo", DCMotor.getNEO(1),
            "neo_vortex", DCMotor.getNeoVortex(1),
            "cim", DCMotor.getCIM(1),
            "mini_cim", DCMotor.getMiniCIM(1));
        assertEquals(line.size(), motors.size());
        motors.forEach((name, motor) -> {
            JsonArray expected = line.getAsJsonArray(name);
            double[] got = {motor.nominalVoltageVolts, motor.stallTorqueNewtonMeters,
                motor.stallCurrentAmps, motor.freeCurrentAmps, motor.freeSpeedRadPerSec};
            JsonObject differs = javaDiffers.getAsJsonObject(name);
            for (int i = 0; i < got.length; i++) {
                String field = Integer.toString(i);
                double want = differs != null && differs.has(field)
                    ? differs.get(field).getAsDouble() : expected.get(i).getAsDouble();
                assertEquals(want, got[i], Math.abs(got[i]) * 1e-12,
                    name + " field " + i + " on WPILib " + version);
            }
        });
    }
}
