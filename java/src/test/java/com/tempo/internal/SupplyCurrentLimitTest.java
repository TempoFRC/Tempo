package com.tempo.internal;

import com.tempo.config.ModuleConfigs;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;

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
import org.junit.jupiter.api.Test;

/**
 * a supply current limit reaches the core's drive model and moves no limit from rest,
 * against {@code supplyCurrentLimit.json}, which Python, C++ and the core replay too.
 */
class SupplyCurrentLimitTest {

    private static final Path FIXTURE = Path.of("../tests/fixtures/api/supplyCurrentLimit.json");

    private static JsonObject fixture() throws IOException {
        return JsonParser.parseString(Files.readString(FIXTURE)).getAsJsonObject();
    }

    private static ModuleConfigs module(JsonObject drive) {
        return new ModuleConfigs().wheelRadius(drive.get("wheelRadiusM").getAsDouble()).topSpeed(drive.get("speedAt12VMps").getAsDouble()).cof(drive.get("wheelCof").getAsDouble()).motor(DCMotor.getKrakenX60Foc(1)).ratio(drive.get("gearReduction").getAsDouble()).statorCurrentLimit(drive.get("currentLimitA").getAsDouble()).motorCount(drive.get("motorCount").getAsInt());
    }

    private static TempoConfig robot(JsonObject drive, ModuleConfigs module) {
        List<Translation2d> offsets = new ArrayList<>();
        for (JsonElement o : drive.getAsJsonArray("moduleOffsets")) {
            offsets.add(new Translation2d(o.getAsJsonArray().get(0).getAsDouble(),
                o.getAsJsonArray().get(1).getAsDouble()));
        }
        return new TempoConfig().withModule(module).withMass(Units.Kilograms.of(drive.get("massKg").getAsDouble())).withModuleOffsets(offsets.toArray(new Translation2d[0]));
    }

    private static double[] limits(TrajectoryConstraints c) {
        return new double[] {c.maxVelocityMps(), c.maxAccelerationMps2(), c.maxCentripetalMps2(),
            c.maxAngularVelocityRadS(), c.maxAngularAccelerationRadS2()};
    }

    @Test
    void aSupplyLimitReachesTheDriveModelAndMovesNoLimitFromRest() throws IOException {
        JsonObject table = fixture();
        JsonObject drive = table.getAsJsonObject("drivetrain");
        double[] plain = limits(Speed.FULL.of(robot(drive, module(drive))));
        for (JsonElement element : table.getAsJsonArray("cases")) {
            JsonObject c = element.getAsJsonObject();
            String name = c.get("name").getAsString();
            ModuleConfigs module = module(drive);
            if (c.has("supplyCurrentLimitA")) {
                double amps = c.get("supplyCurrentLimitA").getAsDouble();
                module = c.has("units") && c.get("units").getAsBoolean()
                    ? module.supplyCurrentLimit(Units.Amps.of(amps))
                    : module.supplyCurrentLimit(amps);
                assertEquals(amps, module.supplyCurrentLimitA().getAsDouble(), name);
            } else {
                assertFalse(module.supplyCurrentLimitA().isPresent(), name);
            }
            TempoConfig config = robot(drive, module);
            JsonObject group = JsonParser.parseString(ConfigHandle.blob(config)).getAsJsonObject()
                .getAsJsonObject("physics").getAsJsonArray("groups").get(0).getAsJsonObject();
            JsonElement expected = c.getAsJsonObject("expected").get("supplyCurrent");
            if (expected.isJsonNull()) {
                assertFalse(group.has("supplyCurrent"), name);
            } else {
                assertEquals(expected.getAsDouble(), group.get("supplyCurrent").getAsDouble(), name);
            }
            double[] full = limits(Speed.FULL.of(config));
            for (int i = 0; i < full.length; i++) assertEquals(plain[i], full[i], name + " full " + i);
        }
    }

    @Test
    void aSupplyLimitSurvivesEveryOtherOverrideAndRefusesANonPositiveValue() throws IOException {
        JsonObject table = fixture();
        ModuleConfigs module = module(table.getAsJsonObject("drivetrain")).supplyCurrentLimit(50);
        ModuleConfigs changed = module.statorCurrentLimit(80).cof(1.2).wheelRadius(0.05)
            .topSpeed(4.0).motorCount(2);
        assertEquals(50.0, changed.supplyCurrentLimitA().getAsDouble());
        ModuleConfigs geared = new ModuleConfigs().wheelRadius(0.0508).topSpeed(4.2).cof(1.5).motor(DCMotor.getKrakenX60Foc(1)).ratio(7.03).statorCurrentLimit(120.0).motorCount(1).supplyCurrentLimit(Units.Amps.of(40));
        assertEquals(40.0, geared.ratio(6.75).motor(DCMotor.getKrakenX60(1))
            .supplyCurrentLimitA().getAsDouble());
        for (JsonElement rejected : table.getAsJsonArray("rejected")) {
            double amps = rejected.getAsJsonPrimitive().isString()
                ? Double.parseDouble(rejected.getAsString().replace("inf", "Infinity").replace("nan", "NaN"))
                : rejected.getAsDouble();
            assertThrows(IllegalArgumentException.class, () -> module.supplyCurrentLimit(amps),
                rejected.toString());
        }
        assertThrows(NullPointerException.class,
            () -> module.supplyCurrentLimit((edu.wpi.first.units.measure.Current) null));
    }
}
