package com.tempo.config;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.tempo.PIDConstants;
import com.tempo.Tempo;
import com.tempo.config.SwerveModules.SDS;
import com.tempo.config.SwerveModules.SdsMk4iGear;
import com.tempo.config.TunableSettings.Groups;
import com.tempo.config.TunableSettings.Setting;
import com.tempo.internal.ConfigHandle;
import com.tempo.internal.LiveConfig;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.networktables.DoubleEntry;
import edu.wpi.first.units.Units;
import java.io.ByteArrayOutputStream;
import java.io.PrintStream;
import java.nio.charset.StandardCharsets;
import java.nio.file.Path;
import java.util.function.DoubleSupplier;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;

/**
 * each tunable setting takes a plain SI supplier: a {@code LoggedTunableNumber} or an overloaded
 * {@code entry::get} passes directly, a supplier resolves exactly as its number does, and a
 * supplier that fails leaves the active config in place.
 */
class TunableSettingsTest {
    private static final Path PACK =
        Path.of("../tests/fixtures/planning/fields/rebuilt2026Legacy.toml");

    /** the shape of AdvantageKit's {@code LoggedTunableNumber}. */
    private static final class LoggedTunableNumber implements DoubleSupplier {
        private double value;
        private int reads;

        LoggedTunableNumber(double value) {
            this.value = value;
        }

        double get() {
            reads++;
            return value;
        }

        void set(double next) {
            value = next;
        }

        @Override public double getAsDouble() {
            return get();
        }
    }

    @AfterEach
    void tearDown() {
        Tempo.resetForTesting();
    }

    private static DoubleEntry doubleEntry(double value) {
        return (DoubleEntry) java.lang.reflect.Proxy.newProxyInstance(
            DoubleEntry.class.getClassLoader(), new Class<?>[] {DoubleEntry.class},
            (proxy, method, args) -> {
                if (method.getName().equals("get") && (args == null || args.length == 0)) {
                    return value;
                }
                throw new UnsupportedOperationException(method.getName());
            });
    }

    private static ModuleConfigs preset() {
        return SDS.MK4i(SdsMk4iGear.L3, DCMotor.getKrakenX60Foc(1), 60.0);
    }

    private static TempoConfig robot(TempoConfig top, ModuleConfigs module, LimitsConfigs limits,
            ReplanningConfigs replanning, TerrainConfigs terrain) {
        return top.withModule(module)
            .withModuleOffsets(TunableSettings.offsets())
            .withMass(55.0)
            .withFrame(0.7, 0.7)
            .withLimits(limits)
            .withReplanning(replanning)
            .withTerrain(terrain);
    }

    @Test
    void aLoggedTunableNumberPassesDirectlyToEverySetting() {
        LoggedTunableNumber gain = new LoggedTunableNumber(5.0);
        LoggedTunableNumber small = new LoggedTunableNumber(0.1);
        LoggedTunableNumber lag = new LoggedTunableNumber(0.02);
        LoggedTunableNumber grip = new LoggedTunableNumber(1.1);
        LoggedTunableNumber speed = new LoggedTunableNumber(4.9);
        LoggedTunableNumber amps = new LoggedTunableNumber(55.0);
        LoggedTunableNumber limit = new LoggedTunableNumber(3.0);
        LoggedTunableNumber turn = new LoggedTunableNumber(6.0);
        LoggedTunableNumber drift = new LoggedTunableNumber(0.3);
        LoggedTunableNumber rate = new LoggedTunableNumber(20.0);
        LoggedTunableNumber blend = new LoggedTunableNumber(0.2);
        LoggedTunableNumber cap = new LoggedTunableNumber(2.0);

        TempoConfig config = robot(
            new TempoConfig().withPID(gain, gain).withTolerance(small, small).withLag(lag)
                .withObstacleMargin(small),
            preset().cof(grip).topSpeed(speed).statorCurrentLimit(amps).supplyCurrentLimit(amps),
            new LimitsConfigs().maxVelocity(limit).maxAcceleration(limit).maxCentripetal(limit)
                .maxAngularVelocity(turn).maxAngularAcceleration(turn),
            new ReplanningConfigs().drift(drift).rate(rate).blend(blend),
            new TerrainConfigs().defaultCap(cap).cap("block", cap));

        assertTrue(LiveConfig.isLive(config));
        assertEquals(5.0, config.gains().kpXy());
        assertEquals(0.1, config.defaultTranslationToleranceM());
        assertEquals(0.1, config.obstacleMarginM());
        assertEquals(0.02, config.followerLatencyS());
        assertEquals(1.1, config.moduleConfig().wheelCof());
        assertEquals(4.9, config.moduleConfig().maxDriveSpeedMps());
        assertEquals(55.0, config.moduleConfig().driveCurrentLimitA());
        assertEquals(55.0, config.moduleConfig().supplyCurrentLimitA().getAsDouble());
        assertEquals(3.0, config.constraints().maxVelocityMps());
        assertEquals(6.0, config.maxAngularVelocityRadps());
        assertEquals(0.3, config.replanSettings().trackingErrorThresholdM());
        assertEquals(0.05, config.replanSettings().minIntervalS());
        assertEquals(0.2, config.replanSettings().blendDurationS());
        assertEquals(2.0, config.terrain().defaultCapMps());
        assertEquals(2.0, config.terrain().capFor("block"));
    }

    @Test
    void anOverloadedEntryGetCompilesOnEverySetting() {
        DoubleEntry gain = doubleEntry(5.0);
        DoubleEntry small = doubleEntry(0.1);
        DoubleEntry lag = doubleEntry(0.02);
        DoubleEntry grip = doubleEntry(1.1);
        DoubleEntry speed = doubleEntry(4.9);
        DoubleEntry amps = doubleEntry(55.0);
        DoubleEntry limit = doubleEntry(3.0);
        DoubleEntry turn = doubleEntry(6.0);
        DoubleEntry drift = doubleEntry(0.3);
        DoubleEntry rate = doubleEntry(20.0);
        DoubleEntry blend = doubleEntry(0.2);
        DoubleEntry cap = doubleEntry(2.0);

        TempoConfig config = robot(
            new TempoConfig().withPID(gain::get, gain::get).withTolerance(small::get, small::get)
                .withLag(lag::get).withObstacleMargin(small::get),
            preset().cof(grip::get).topSpeed(speed::get).statorCurrentLimit(amps::get)
                .supplyCurrentLimit(amps::get),
            new LimitsConfigs().maxVelocity(limit::get).maxAcceleration(limit::get)
                .maxCentripetal(limit::get).maxAngularVelocity(turn::get)
                .maxAngularAcceleration(turn::get),
            new ReplanningConfigs().drift(drift::get).rate(rate::get).blend(blend::get),
            new TerrainConfigs().defaultCap(cap::get).cap("block", cap::get));

        assertTrue(LiveConfig.isLive(config));
        assertEquals(5.0, config.gains().kpTheta());
        assertEquals(4.9, config.moduleConfig().maxDriveSpeedMps());
        assertEquals(3.0, config.constraints().maxVelocityMps());
        assertEquals(2.0, config.terrain().capFor("block"));
    }

    @Test
    void aTunablePidTakesSuppliersOfConstants() {
        LoggedTunableNumber kP = new LoggedTunableNumber(6.0);
        LoggedTunableNumber kD = new LoggedTunableNumber(0.2);
        TempoConfig config = new Groups().build().withTunablePID(
            () -> new PIDConstants(kP.get(), 0.0, kD.get()), () -> new PIDConstants(kP.get()));
        assertTrue(LiveConfig.isLive(config));
        assertEquals(6.0, config.gains().kpXy());
        assertEquals(0.2, config.gains().kdXy());
        assertEquals(6.0, config.gains().kpTheta());
    }

    @Test
    void aSupplierResolvesExactlyAsItsNumber() {
        for (Setting setting : TunableSettings.all()) {
            double answer = setting.value();
            assertEquals(ConfigHandle.blob(setting.withNumber(answer)),
                ConfigHandle.blob(setting.withSupplier(() -> answer)), setting.name());
        }
    }

    @Test
    void everySettingSuppliedAtOnceResolvesAsItsNumbers() {
        Groups numbers = new Groups();
        Groups suppliers = new Groups();
        for (Setting setting : TunableSettings.all()) {
            if (setting.name().startsWith("withPID") || setting.name().startsWith("withTolerance")
                    || setting.name().equals("maxAcceleration")
                    || setting.name().equals("maxCentripetal")) {
                continue;
            }
            double answer = setting.value();
            setting.number().accept(numbers, answer);
            setting.supplier().accept(suppliers, () -> answer);
        }
        numbers.top.withPID(6.0, 4.0).withTolerance(0.06, 0.07);
        suppliers.top.withPID(() -> 6.0, () -> 4.0).withTolerance(() -> 0.06, () -> 0.07);
        numbers.limits.maxAcceleration(4.0).maxCentripetal(3.5);
        suppliers.limits.maxAcceleration(() -> 4.0).maxCentripetal(() -> 3.5);
        assertEquals(ConfigHandle.blob(numbers.build()), ConfigHandle.blob(suppliers.build()));
    }

    @Test
    void aChangedSupplierRederivesAsItsNumberWould() {
        for (Setting setting : TunableSettings.all()) {
            Tempo.resetForTesting();
            LoggedTunableNumber tunable = new LoggedTunableNumber(setting.value());
            Tempo.configureForTesting(setting.withSupplier(tunable), PACK);
            String before = ConfigHandle.blob(Tempo.config());
            assertEquals(ConfigHandle.blob(setting.withNumber(setting.value())), before,
                setting.name());

            tunable.set(setting.changed());
            assertTrue(LiveConfig.pollNow(), setting.name());
            String after = ConfigHandle.blob(Tempo.config());
            assertNotEquals(before, after, setting.name());
            assertEquals(ConfigHandle.blob(setting.withNumber(setting.changed())), after,
                setting.name());
        }
    }

    @Test
    void gripTopSpeedAndCurrentLimitsMoveTheLimitsTheyDerive() {
        double[] grip = {1.2};
        double[] speed = {4.9};
        double[] stator = {60.0};
        Groups groups = new Groups();
        groups.module.cof(() -> grip[0]).topSpeed(() -> speed[0])
            .statorCurrentLimit(() -> stator[0]);
        Tempo.configureForTesting(groups.build(), PACK);
        double centripetal = Tempo.config().constraints().maxCentripetalMps2();

        grip[0] = 0.9;
        assertTrue(LiveConfig.pollNow());
        assertEquals(0.9 * 9.81, Tempo.config().constraints().maxCentripetalMps2(), 1e-12);
        assertNotEquals(centripetal, Tempo.config().constraints().maxCentripetalMps2());

        speed[0] = 4.8;
        assertTrue(LiveConfig.pollNow());
        assertEquals(4.8, Tempo.config().constraints().maxVelocityMps(), 1e-12);

        double acceleration = Tempo.config().constraints().maxAccelerationMps2();
        stator[0] = 35.0;
        assertTrue(LiveConfig.pollNow());
        assertTrue(Tempo.config().constraints().maxAccelerationMps2() < acceleration,
            "a lower current limit lowers the derived acceleration");
    }

    @Test
    void aThrowingSupplierKeepsTheActiveConfigAndPrintsOneLine() {
        for (Setting setting : TunableSettings.all()) {
            Tempo.resetForTesting();
            boolean[] throwing = {false};
            double answer = setting.value();
            Tempo.configureForTesting(setting.withSupplier(() -> {
                if (throwing[0]) {
                    throw new IllegalStateException("dashboard offline");
                }
                return answer;
            }), PACK);
            TempoConfig before = Tempo.config();
            throwing[0] = true;
            assertEquals(1, failureLines(before, setting), setting.name());
        }
    }

    @Test
    void anInvalidAnswerKeepsTheActiveConfigAndPrintsOneLine() {
        for (Setting setting : TunableSettings.all()) {
            Tempo.resetForTesting();
            double[] answer = {setting.value()};
            Tempo.configureForTesting(setting.withSupplier(() -> answer[0]), PACK);
            TempoConfig before = Tempo.config();
            answer[0] = setting.invalid();
            assertEquals(1, failureLines(before, setting), setting.name());

            answer[0] = setting.changed();
            assertTrue(LiveConfig.pollNow(), setting.name());
            assertEquals(ConfigHandle.blob(setting.withNumber(setting.changed())),
                ConfigHandle.blob(Tempo.config()), setting.name());
        }
    }

    // polls a failing supplier several times, returning how many lines were printed.
    private static int failureLines(TempoConfig before, Setting setting) {
        PrintStream original = System.err;
        ByteArrayOutputStream captured = new ByteArrayOutputStream();
        System.setErr(new PrintStream(captured, true, StandardCharsets.UTF_8));
        try {
            for (int poll = 0; poll < 4; poll++) {
                assertFalse(LiveConfig.pollNow(), setting.name());
                assertSame(before, Tempo.config(), setting.name());
            }
            com.tempo.internal.TempoConsole.flush();
        } finally {
            System.setErr(original);
        }
        return (int) captured.toString(StandardCharsets.UTF_8).lines()
            .filter(line -> line.startsWith("[Tempo] live config value ignored:")).count();
    }

    private static Setting named(String name) {
        return TunableSettings.all().stream().filter(s -> s.name().equals(name)).findFirst()
            .orElseThrow();
    }

    @Test
    void aLinearLimitSupplierRefusesEveryValueItsNumberRefuses() {
        double[] refused = {0.0, -1.0, Double.NaN, Double.POSITIVE_INFINITY,
            Double.NEGATIVE_INFINITY};
        for (String name : new String[] {"maxVelocity", "maxAcceleration", "maxCentripetal"}) {
            Setting setting = named(name);
            for (double value : refused) {
                assertThrows(IllegalArgumentException.class, () -> setting.withNumber(value),
                    name + " " + value);
                Tempo.resetForTesting();
                double[] answer = {setting.value()};
                Tempo.configureForTesting(setting.withSupplier(() -> answer[0]), PACK);
                TempoConfig before = Tempo.config();
                answer[0] = value;
                assertEquals(1, failureLines(before, setting), name + " " + value);
            }
        }
    }

    @Test
    void anAngularLimitSupplierKeepsItsNumbersRule() {
        for (String name : new String[] {"maxAngularVelocity", "maxAngularAcceleration"}) {
            Setting setting = named(name);
            assertEquals(ConfigHandle.blob(setting.withNumber(Double.POSITIVE_INFINITY)),
                ConfigHandle.blob(setting.withSupplier(() -> Double.POSITIVE_INFINITY)), name);
            for (double value : new double[] {-1.0, Double.NaN}) {
                assertThrows(IllegalArgumentException.class, () -> setting.withNumber(value),
                    name + " " + value);
                Tempo.resetForTesting();
                double[] answer = {setting.value()};
                Tempo.configureForTesting(setting.withSupplier(() -> answer[0]), PACK);
                TempoConfig before = Tempo.config();
                answer[0] = value;
                assertEquals(1, failureLines(before, setting), name + " " + value);
            }
            Tempo.resetForTesting();
            double[] answer = {setting.value()};
            Tempo.configureForTesting(setting.withSupplier(() -> answer[0]), PACK);
            answer[0] = Double.POSITIVE_INFINITY;
            assertTrue(LiveConfig.pollNow(), name);
            assertEquals(ConfigHandle.blob(setting.withNumber(Double.POSITIVE_INFINITY)),
                ConfigHandle.blob(Tempo.config()), name);
        }
    }

    private static final double[] NOT_FINITE =
        {Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY};

    @Test
    void aBadReplanningNumberOrUnitIsRefusedOnItsCall() {
        for (double value : new double[] {0.0, -1.0, NOT_FINITE[0], NOT_FINITE[1], NOT_FINITE[2]}) {
            assertThrows(IllegalArgumentException.class,
                () -> new ReplanningConfigs().drift(value), "drift " + value);
            assertThrows(IllegalArgumentException.class,
                () -> new ReplanningConfigs().drift(Units.Meters.of(value)), "drift " + value);
            assertThrows(IllegalArgumentException.class,
                () -> new ReplanningConfigs().rate(value), "rate " + value);
            assertThrows(IllegalArgumentException.class,
                () -> new ReplanningConfigs().rate(Units.Hertz.of(value)), "rate " + value);
        }
        for (double value : new double[] {-1.0, NOT_FINITE[0], NOT_FINITE[1], NOT_FINITE[2]}) {
            assertThrows(IllegalArgumentException.class,
                () -> new ReplanningConfigs().blend(value), "blend " + value);
            assertThrows(IllegalArgumentException.class,
                () -> new ReplanningConfigs().blend(Units.Seconds.of(value)), "blend " + value);
        }
    }

    @Test
    void aBadReplanningSupplierAnswerKeepsTheActiveConfigAndPrintsOneLine() {
        double[] notPositive = {0.0, -1.0, NOT_FINITE[0], NOT_FINITE[1], NOT_FINITE[2]};
        double[] negative = {-1.0, NOT_FINITE[0], NOT_FINITE[1], NOT_FINITE[2]};
        for (String name : new String[] {"drift", "rate", "blend"}) {
            Setting setting = named(name);
            for (double value : name.equals("blend") ? negative : notPositive) {
                Tempo.resetForTesting();
                double[] answer = {setting.value()};
                Tempo.configureForTesting(setting.withSupplier(() -> answer[0]), PACK);
                TempoConfig before = Tempo.config();
                answer[0] = value;
                assertEquals(1, failureLines(before, setting), name + " " + value);
                answer[0] = setting.changed();
                assertTrue(LiveConfig.pollNow(), name + " " + value);
                assertEquals(ConfigHandle.blob(setting.withNumber(setting.changed())),
                    ConfigHandle.blob(Tempo.config()), name + " " + value);
            }
        }
    }

    @Test
    void aZeroBlendMeansNoBlendInEveryForm() {
        Setting blend = named("blend");
        TempoConfig number = blend.withNumber(0.0);
        assertEquals(0.0, number.replanSettings().blendDurationS());
        assertEquals(ConfigHandle.blob(number), ConfigHandle.blob(blend.withSupplier(() -> 0.0)));
        Groups unit = new Groups();
        unit.replanning.blend(Units.Seconds.of(0.0));
        assertEquals(ConfigHandle.blob(number), ConfigHandle.blob(unit.build()));
    }

    @Test
    void aThrowThenTheSameAnswerAppliesOnTheNextPoll() {
        double[] speed = {3.0};
        boolean[] throwing = {false};
        Groups groups = new Groups();
        groups.limits.maxVelocity(() -> {
            if (throwing[0]) {
                throw new IllegalStateException("dashboard offline");
            }
            return speed[0];
        });
        Tempo.configureForTesting(groups.build(), PACK);
        TempoConfig before = Tempo.config();
        speed[0] = 2.5;
        throwing[0] = true;
        PrintStream original = System.err;
        System.setErr(new PrintStream(new ByteArrayOutputStream(), true, StandardCharsets.UTF_8));
        try {
            assertFalse(LiveConfig.pollNow());
            com.tempo.internal.TempoConsole.flush();
        } finally {
            System.setErr(original);
        }
        assertSame(before, Tempo.config());
        throwing[0] = false;
        assertTrue(LiveConfig.pollNow(), "the answer applies once the supplier answers");
        assertEquals(2.5, Tempo.config().constraints().maxVelocityMps());
    }

    @Test
    void aBadAnswerKeepsItsLastGoodValueWhileTheOthersApply() {
        double[] speed = {3.5};
        boolean[] throwing = {false};
        double[] blend = {0.2};
        double[] drift = {0.3};
        Groups groups = new Groups();
        groups.limits.maxVelocity(() -> {
            if (throwing[0]) {
                throw new IllegalStateException("dashboard offline");
            }
            return speed[0];
        });
        groups.replanning.blend(() -> blend[0]).drift(() -> drift[0]);
        Tempo.configureForTesting(groups.build(), PACK);
        PrintStream original = System.err;
        ByteArrayOutputStream captured = new ByteArrayOutputStream();
        System.setErr(new PrintStream(captured, true, StandardCharsets.UTF_8));
        try {
            speed[0] = Double.NaN;
            blend[0] = 0.3;
            assertTrue(LiveConfig.pollNow(), "the good answer applies beside the bad one");
            assertEquals(3.5, Tempo.config().constraints().maxVelocityMps());
            assertEquals(0.3, Tempo.config().replanSettings().blendDurationS());

            assertFalse(LiveConfig.pollNow(), "the same answer again");
            speed[0] = -2.0;
            assertFalse(LiveConfig.pollNow(), "another bad number with the same cause");
            throwing[0] = true;
            assertFalse(LiveConfig.pollNow(), "a different cause on the same setting");
            drift[0] = -1.0;
            assertFalse(LiveConfig.pollNow(), "a failure on another setting");
            com.tempo.internal.TempoConsole.flush();
        } finally {
            System.setErr(original);
        }
        java.util.List<String> lines = captured.toString(StandardCharsets.UTF_8).lines()
            .filter(line -> line.startsWith("[Tempo] live config value ignored:")).toList();
        assertEquals(3, lines.size(), lines.toString());
        assertTrue(lines.get(0).contains("limits.maxVelocity: ") && lines.get(0).contains("NaN"),
            lines.toString());
        assertTrue(lines.get(1).contains("limits.maxVelocity: dashboard offline"),
            lines.toString());
        assertTrue(lines.get(2).contains("replanning.drift: "), lines.toString());

        throwing[0] = false;
        speed[0] = 2.5;
        assertTrue(LiveConfig.pollNow(), "a supplier that threw is read again at every sample");
        assertEquals(2.5, Tempo.config().constraints().maxVelocityMps());
        drift[0] = 0.4;
        assertTrue(LiveConfig.pollNow());
        assertEquals(0.4, Tempo.config().replanSettings().trackingErrorThresholdM());
    }

    @Test
    void answersRefusedOnlyTogetherKeepTheActiveConfigAndPrintTheReason() {
        double[] stator = {60.0};
        double[] speed = {4.9};
        double[] blend = {0.2};
        Groups groups = new Groups();
        groups.module.statorCurrentLimit(() -> stator[0]).topSpeed(() -> speed[0]);
        groups.replanning.blend(() -> blend[0]);
        Tempo.configureForTesting(groups.build(), PACK);
        TempoConfig before = Tempo.config();
        PrintStream original = System.err;
        ByteArrayOutputStream captured = new ByteArrayOutputStream();
        System.setErr(new PrintStream(captured, true, StandardCharsets.UTF_8));
        try {
            // each is a valid number; together the current cannot cover the losses at that speed
            stator[0] = 1.0;
            speed[0] = 3.0;
            blend[0] = 0.3;
            assertFalse(LiveConfig.pollNow());
            assertFalse(LiveConfig.pollNow(), "not built again until an answer changes");
            assertSame(before, Tempo.config());
            com.tempo.internal.TempoConsole.flush();
        } finally {
            System.setErr(original);
        }
        assertEquals(1, captured.toString(StandardCharsets.UTF_8).lines()
            .filter(line -> line.startsWith("[Tempo] live config value ignored:")
                && line.contains("Drive current budget")).count());
        stator[0] = 60.0;
        speed[0] = 4.9;
        assertTrue(LiveConfig.pollNow());
        assertEquals(0.3, Tempo.config().replanSettings().blendDurationS());
    }

    @Test
    void aLaterPlainNumberDropsTheSupplier() {
        for (Setting setting : TunableSettings.all()) {
            LoggedTunableNumber tunable = new LoggedTunableNumber(setting.value());
            Groups groups = new Groups();
            setting.supplier().accept(groups, tunable);
            setting.number().accept(groups, setting.changed());
            TempoConfig config = groups.build();
            assertFalse(LiveConfig.isLive(config), setting.name());
            assertEquals(ConfigHandle.blob(setting.withNumber(setting.changed())),
                ConfigHandle.blob(config), setting.name());
            assertEquals(0, tunable.reads, setting.name());
        }
    }

    @Test
    void aLaterSupplierReplacesAPlainNumber() {
        for (Setting setting : TunableSettings.all()) {
            Groups groups = new Groups();
            setting.number().accept(groups, setting.changed());
            double answer = setting.value();
            setting.supplier().accept(groups, () -> answer);
            TempoConfig config = groups.build();
            assertTrue(LiveConfig.isLive(config), setting.name());
            assertEquals(ConfigHandle.blob(setting.withNumber(answer)),
                ConfigHandle.blob(config), setting.name());
        }
    }

    @Test
    void oneResolveReadsEachSupplierOnce() {
        for (Setting setting : TunableSettings.all()) {
            LoggedTunableNumber tunable = new LoggedTunableNumber(setting.value());
            TempoConfig config = setting.withSupplier(tunable);
            config.constraints();
            assertEquals(1, tunable.reads, setting.name());
            ConfigHandle.blob(config);
            assertEquals(1, tunable.reads, setting.name() + " is held once resolved");
        }
    }

    @Test
    void aDriftSupplierIsAnExactThresholdEvenAtTheDefaultValue() {
        Groups derived = new Groups();
        assertNotEquals(0.25, derived.build().replanSettings().trackingErrorThresholdM());
        Groups supplied = new Groups();
        supplied.replanning.drift(() -> 0.25);
        assertEquals(0.25, supplied.build().replanSettings().trackingErrorThresholdM());
    }

    @Test
    void aSensitivityDropsADriftSupplier() {
        LoggedTunableNumber drift = new LoggedTunableNumber(0.4);
        Groups groups = new Groups();
        groups.replanning.drift(drift).drift(Sensitivity.HIGH);
        TempoConfig config = groups.build();
        assertFalse(LiveConfig.isLive(config));
        assertEquals(0, drift.reads);
    }

    @Test
    void aNanFromATerrainSupplierIsRefusedWhenResolved() {
        Groups groups = new Groups();
        groups.terrain.defaultCap(() -> Double.NaN);
        assertThrows(IllegalArgumentException.class, () -> groups.build().constraints());
    }

    @Test
    void aGroupChangedAfterTheConfigTookItLeavesTheConfigAsBuilt() {
        LoggedTunableNumber first = new LoggedTunableNumber(1.1);
        LoggedTunableNumber second = new LoggedTunableNumber(0.7);
        ModuleConfigs module = preset().cof(first);
        TempoConfig config = new TempoConfig().withModule(module)
            .withModuleOffsets(TunableSettings.offsets())
            .withMass(55.0).withFrame(0.7, 0.7);
        module.cof(second);
        assertEquals(1.1, config.moduleConfig().wheelCof());
        assertEquals(0, second.reads);
    }
}
