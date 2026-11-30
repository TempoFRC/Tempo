package com.tempo.config;

import static edu.wpi.first.units.Units.Amps;
import static org.junit.jupiter.api.Assertions.assertEquals;

import com.google.gson.JsonElement;
import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.measure.Current;
import java.io.IOException;
import java.lang.reflect.Method;
import java.lang.reflect.Modifier;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.TreeMap;
import org.junit.jupiter.api.Test;

/**
 * Every {@link SwerveModules} factory and gear, and every {@link WheelTread}, against
 * {@code tests/fixtures/api/swerveModules.json}, the table Python, C++ and the editor check
 * too. The factories and enums are found by reflection, so a preset missing from the table
 * fails as surely as one missing from the class.
 */
class SwerveModulesFixtureTest {
    private static JsonObject table() throws IOException {
        return JsonParser.parseString(Files.readString(
            Path.of("../tests/fixtures/api/swerveModules.json"))).getAsJsonObject();
    }

    @Test void everyFactoryAndGearMatchesTheTable() throws Exception {
        DCMotor motor = DCMotor.getKrakenX60Foc(1);
        Map<String, Map<String, double[]>> built = new TreeMap<>();
        for (Class<?> vendor : SwerveModules.class.getDeclaredClasses()) {
            if (vendor.isEnum()) continue;
            for (Method factory : vendor.getDeclaredMethods()) {
                if (!Modifier.isPublic(factory.getModifiers())
                        || factory.getParameterCount() != 3
                        || factory.getParameterTypes()[2] != Current.class) {
                    continue;
                }
                Class<?> gearEnum = factory.getParameterTypes()[0];
                Map<String, double[]> gears = new LinkedHashMap<>();
                for (Object gear : gearEnum.getEnumConstants()) {
                    ModuleConfigs config = (ModuleConfigs) factory.invoke(
                        null, gear, motor, (Current) Amps.of(60));
                    double ratio = (double) gearEnum.getMethod("driveRatio").invoke(gear);
                    assertEquals(motor.freeSpeedRadPerSec / ratio * config.wheelRadiusM(),
                        config.maxDriveSpeedMps(), 1e-12);
                    gears.put(((Enum<?>) gear).name(),
                        new double[] {ratio, config.wheelRadiusM(), config.wheelCof()});
                }
                built.put(vendor.getSimpleName() + "." + factory.getName() + " "
                    + gearEnum.getSimpleName(), gears);
            }
        }

        Map<String, Map<String, double[]>> expected = new TreeMap<>();
        for (JsonElement element : table().getAsJsonArray("modules")) {
            JsonObject module = element.getAsJsonObject();
            Map<String, double[]> gears = new LinkedHashMap<>();
            for (JsonElement gear : module.getAsJsonArray("gears")) {
                gears.put(gear.getAsJsonObject().get("java").getAsString(), new double[] {
                    gear.getAsJsonObject().get("ratio").getAsDouble(),
                    module.get("wheelRadiusM").getAsDouble(),
                    module.get("defaultCof").getAsDouble()});
            }
            expected.put(module.get("vendor").getAsString() + "." + module.get("factory").getAsString()
                + " " + module.get("gearEnum").getAsString(), gears);
        }

        assertEquals(expected.keySet(), built.keySet());
        for (String name : expected.keySet()) {
            assertEquals(new ArrayList<>(expected.get(name).keySet()),
                new ArrayList<>(built.get(name).keySet()), name);
            for (String gear : expected.get(name).keySet()) {
                double[] want = expected.get(name).get(gear);
                double[] got = built.get(name).get(gear);
                for (int i = 0; i < want.length; i++) {
                    assertEquals(want[i], got[i], 0.0, name + " " + gear + " field " + i);
                }
            }
        }
    }

    @Test void everyTreadMatchesTheTableAndBacksItsModuleDefaults() throws IOException {
        JsonObject table = table();
        List<String> names = new ArrayList<>();
        for (JsonElement element : table.getAsJsonArray("treads")) {
            JsonObject tread = element.getAsJsonObject();
            names.add(tread.get("java").getAsString());
            assertEquals(tread.get("cof").getAsDouble(),
                WheelTread.valueOf(tread.get("java").getAsString()).cof(), 0.0);
        }
        List<String> declared = new ArrayList<>();
        for (WheelTread tread : WheelTread.values()) declared.add(tread.name());
        assertEquals(names, declared);

        for (JsonElement element : table.getAsJsonArray("modules")) {
            JsonObject module = element.getAsJsonObject();
            double want = module.get("defaultTread").isJsonNull()
                ? 1.0 : WheelTread.valueOf(module.get("defaultTread").getAsString()).cof();
            assertEquals(want, module.get("defaultCof").getAsDouble(), 0.0,
                module.get("factory").getAsString());
        }
    }
}
