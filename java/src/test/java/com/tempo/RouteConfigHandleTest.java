package com.tempo;

import com.tempo.config.TerrainConfigs;
import com.tempo.config.MecanumConfigs;
import com.tempo.config.LimitsConfigs;
import com.tempo.config.TankConfigs;
import com.tempo.config.TankSideConfigs;
import com.tempo.config.BumperConfigs;
import com.tempo.config.TestConfigs;
import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import com.tempo.config.RobotFootprint;
import com.tempo.config.SwerveModules;
import com.tempo.config.TempoConfig;
import com.tempo.internal.AngularDefaults;
import com.tempo.internal.ComposerAccess;
import com.tempo.internal.ConfigHandle;
import com.tempo.internal.CorePose;
import com.tempo.internal.RouteKey;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.Units;

import java.io.IOException;
import java.lang.ref.WeakReference;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/**
 * routes built from the core's reading of the config ({@link ConfigHandle}) and of the authored
 * route: the speed levels and angular caps resolve or refuse with the core's text, a
 * terrain's own entry wins over the default, every runtime of a route shares its authored
 * route, and the refusals keep their type and text.
 */
class RouteConfigHandleTest {
    private static final String PACK =
        "[meta]\nname=\"T\"\nyear=2026\nversion=1\n\n"
            + "[field]\nlengthM=16.0\nwidthM=8.0\norigin=\"alwaysBlue\"\nsymmetry=\"none\"\n\n"
            + "[[terrain]]\nid=\"block\"\nshape=\"rectangle\"\nminM=[7.0,2.0]\nmaxM=[9.0,6.0]\n"
            + "alliance=\"neutral\"\n"
            + "[[terrain]]\nid=\"small\"\nshape=\"rectangle\"\nminM=[11.0,3.5]\nmaxM=[11.5,4.5]\n"
            + "alliance=\"neutral\"\n";

    private static final TankSideConfigs TANK_SIDE = new TankSideConfigs().motor(DCMotor.getKrakenX60Foc(1)).ratio(8.45).motorCount(2).wheelRadius(0.0762).statorCurrentLimit(60.0);

    private Path pack;

    @BeforeEach
    void setUp(@TempDir Path dir) throws IOException {
        pack = dir.resolve("terrain.toml");
        Files.writeString(pack, PACK);
    }

    @AfterEach
    void tearDown() {
        Tempo.resetForTesting();
    }

    private static TempoConfig bare() {
        return TestConfigs.exact(ReplanSettings.defaults(), TrajectoryConstraints.defaults(),
            FollowerGains.defaults(), RobotFootprint.circle(0.4));
    }

    private static TempoConfig swerve(double currentA) {
        return new TempoConfig().withModule(SwerveModules.SDS.MK4i(SwerveModules.SdsMk4iGear.L2,
                        DCMotor.getKrakenX60Foc(1), Units.Amps.of(currentA))).withMass(Units.Kilograms.of(55)).withModuleOffsets(new Translation2d(0.3, 0.3), new Translation2d(0.3, -0.3), new Translation2d(-0.3, 0.3), new Translation2d(-0.3, -0.3)).withFrame(Units.Meters.of(0.7), Units.Meters.of(0.7)).withBumpers(new BumperConfigs().thickness(Units.Meters.of(0.05)));
    }

    private static Map<String, TempoConfig> configs() {
        Map<String, TempoConfig> out = new LinkedHashMap<>();
        out.put("bare", bare());
        out.put("swerve", swerve(60));
        out.put("swerve, little current", swerve(2));
        out.put("differential", new TempoConfig().withTank(new TankConfigs().left(TANK_SIDE).right(TANK_SIDE).topSpeed(5.5).trackWidth(0.6)).withMass(Units.Kilograms.of(55)).withFootprint(RobotFootprint.circle(0.3)).withLimits(LimitsConfigs.of(TrajectoryConstraints.defaults())));
        for (boolean offsets : new boolean[] {false, true}) {
            MecanumConfigs mecanum = new MecanumConfigs().strafeEfficiency(0.7);
            if (offsets) {
                mecanum.wheelOffsets(new Translation2d(0.25, 0.3), new Translation2d(0.25, -0.3),
                    new Translation2d(-0.25, 0.3), new Translation2d(-0.25, -0.3));
            }
            out.put("mecanum" + (offsets ? ", wheel offsets" : ""), TestConfigs.assemble(c -> c.withMecanum(mecanum), c -> c.withFrame(Units.Meters.of(0.6), Units.Meters.of(0.5)), c -> c.withLimits(LimitsConfigs.of(TrajectoryConstraints.defaults()))));
        }
        return out;
    }

    /** what {@code read} answers, or the type and text it throws. */
    private static Object outcome(java.util.function.Supplier<Object> read) {
        try {
            Object value = read.get();
            return value instanceof double[] array ? List.of(array[0], array[1]) : value;
        } catch (RuntimeException refused) {
            return refused.getClass().getName() + ": " + refused.getMessage();
        }
    }

    @Test
    void everyLevelAndAngularCapResolvesOrRefusesWithTheCoresTypeAndText() {
        String losses = IllegalArgumentException.class.getName()
            + ": Drive current budget cannot overcome calibrated drivetrain losses at 12 V";
        boolean refused = false;
        for (Map.Entry<String, TempoConfig> entry : configs().entrySet()) {
            TempoConfig config = entry.getValue();
            Object full = outcome(() -> Speed.FULL.of(config));
            for (Speed level : Speed.values()) {
                Object handle = outcome(() -> level.of(config));
                if (handle instanceof String refusal) {
                    refused = true;
                    assertEquals(losses, refusal, entry.getKey() + " " + level);
                } else {
                    TrajectoryConstraints limits = (TrajectoryConstraints) handle;
                    assertTrue(limits.maxVelocityMps() > 0.0
                        && limits.maxVelocityMps() <= ((TrajectoryConstraints) full).maxVelocityMps(),
                        entry.getKey() + " " + level + " " + limits);
                }
            }
            Object caps = outcome(() -> new double[] {AngularDefaults.velocityRadps(config),
                AngularDefaults.accelerationRadps2(config)});
            // the default caps read Speed.FULL, and refuse where it does
            assertEquals(full instanceof String, caps instanceof String,
                entry.getKey() + " angular caps " + caps);
        }
        assertTrue(refused, "a drive that cannot give a level refuses it");
    }

    @Test
    void aConfigWhoseBlobMatchesAnEarlierOnesSharesItsHandle() {
        TempoConfig config = bare();
        ConfigHandle handle = ConfigHandle.of(config);
        assertSame(handle, ConfigHandle.of(config));
        assertSame(handle, ConfigHandle.of(TestConfigs.withGains(config, FollowerGains.defaults())));
        ConfigHandle retuned = ConfigHandle.of(TestConfigs.withGains(config, new FollowerGains(
            new PIDConstants(9.0, 0.0, 0.0), new PIDConstants(4.0, 0.0, 0.0))));
        assertNotSame(handle, retuned);
        assertFalse(handle.sameRoute(retuned));
        assertTrue(handle.sameRoute(handle));
    }

    @Test
    void aTerrainsOwnEntryWinsOverTheDefaultEvenWhereItLeavesTheTerrainUncapped() {
        TempoConfig config = bare().withTerrain(new TerrainConfigs()
            .defaultCap(1.0).cap("block", Double.POSITIVE_INFINITY));
        Tempo.configureForTesting(config, pack);
        Composer route = Composer.startAt(new Pose2d(1, 4, new Rotation2d(0.2)))
            .to(10, 4).cross(Terrain.named("block"))
            .to(15, 4).cross(Terrain.named("small"));
        try (TempoAuto auto = route.build()) {
            List<Composer.SegmentSpec> legs = auto.segmentsView();
            JsonObject core = JsonParser.parseString(RouteSerializer.serialize(
                new CorePose(1, 4, 0.2), Alliance.BLUE, legs, 0, List.of(), 0)).getAsJsonObject();
            JsonObject block = core.getAsJsonArray("segments").get(0).getAsJsonObject()
                .getAsJsonArray("crossings").get(0).getAsJsonObject();
            JsonObject small = core.getAsJsonArray("segments").get(1).getAsJsonObject()
                .getAsJsonArray("crossings").get(0).getAsJsonObject();
            assertFalse(block.has("capMps"), block.toString());
            assertEquals(1.0, small.get("capMps").getAsDouble());
        }
    }

    private static double fixtureNumber(com.google.gson.JsonElement value) {
        if (value.getAsJsonPrimitive().isString()) {
            return switch (value.getAsString()) {
                case "inf" -> Double.POSITIVE_INFINITY;
                case "-inf" -> Double.NEGATIVE_INFINITY;
                default -> Double.NaN;
            };
        }
        return value.getAsDouble();
    }

    /**
     * the terrain caps of {@code tests/fixtures/api/terrainCaps.json}, which the Python and C++
     * bindings replay too: {@code capFor} and the {@code capMps} the core writes per crossing.
     */
    @Test
    void everyTerrainCapResolvesAsTheSharedFixture() throws IOException {
        JsonObject fixture = JsonParser.parseString(
            Files.readString(Path.of("../tests/fixtures/api/terrainCaps.json"))).getAsJsonObject();
        for (var element : fixture.getAsJsonArray("cases")) {
            JsonObject c = element.getAsJsonObject();
            String name = c.get("name").getAsString();
            TerrainConfigs terrain = new TerrainConfigs();
            if (!c.get("default").isJsonNull()) {
                terrain = terrain.defaultCap(fixtureNumber(c.get("default")));
            }
            for (String key : List.of("caps", "then")) {
                if (!c.has(key)) continue;
                for (var cap : c.getAsJsonObject(key).entrySet()) {
                    terrain = terrain.cap(cap.getKey(), fixtureNumber(cap.getValue()));
                }
            }
            JsonObject expected = c.getAsJsonObject("expected");
            for (var cap : expected.entrySet()) {
                double resolved = terrain.capFor(cap.getKey());
                if (cap.getValue().isJsonNull()) {
                    assertFalse(Double.isFinite(resolved) && resolved > 0.0,
                        name + " " + cap.getKey() + ": " + resolved);
                } else {
                    assertEquals(cap.getValue().getAsDouble(), resolved, name + " " + cap.getKey());
                }
            }

            Tempo.configureForTesting(bare().withTerrain(terrain), pack);
            Composer route = Composer.startAt(new Pose2d(1, 4, new Rotation2d(0.2)))
                .to(10, 4).cross(Terrain.named("block"))
                .to(15, 4).cross(Terrain.named("small"));
            try (TempoAuto auto = route.build()) {
                JsonObject core = JsonParser.parseString(RouteSerializer.serialize(
                    new CorePose(1, 4, 0.2), Alliance.BLUE, auto.segmentsView(), 0, List.of(), 0))
                    .getAsJsonObject();
                for (var leg : core.getAsJsonArray("segments")) {
                    JsonObject crossing = leg.getAsJsonObject().getAsJsonArray("crossings").get(0)
                        .getAsJsonObject();
                    var cap = expected.get(crossing.get("id").getAsString());
                    if (cap.isJsonNull()) {
                        assertFalse(crossing.has("capMps"), name + " " + crossing);
                    } else {
                        assertEquals(cap.getAsDouble(), crossing.get("capMps").getAsDouble(),
                            name + " " + crossing);
                    }
                }
            }
            Tempo.resetForTesting();
        }
    }

    private static RouteKey builtKey(TempoAuto auto) throws ReflectiveOperationException {
        java.lang.reflect.Field field = TempoAuto.class.getDeclaredField("builtKey");
        field.setAccessible(true);
        return (RouteKey) field.get(auto);
    }

    private static Object field(Object owner, String name) throws ReflectiveOperationException {
        java.lang.reflect.Field field = owner.getClass().getDeclaredField(name);
        field.setAccessible(true);
        return field.get(owner);
    }

    @Test
    void everyRuntimeOfARouteSharesItsAuthoredRouteAcrossConfigs() throws Exception {
        TempoConfig config = bare();
        Tempo.configureForTesting(config, pack);
        Composer route = Composer.startAt(new Pose2d(1, 1, Rotation2d.kZero))
            .speed(Speed.CAREFUL).to(4, 1).speed(Speed.FULL).to(4, 3);
        TempoAuto first = ComposerAccess.newRuntime(route);
        TempoAuto second = ComposerAccess.newRuntime(route);
        first.runtimeStartPose();
        second.runtimeStartPose();
        RouteKey a = builtKey(first);
        RouteKey b = builtKey(second);
        assertSame(field(a, "route"), field(b, "route"));
        assertSame(field(a, "config"), field(b, "config"));
        assertTrue(first.coordination().builds(b));

        Tempo.configureForTesting(TestConfigs.withConstraints(config, new TrajectoryConstraints(
            2.0, 2.0, 2.0, 0.0, 0.0, 10.0, 0.0, 0.0)), pack);
        TempoAuto retuned = ComposerAccess.newRuntime(route);
        retuned.runtimeStartPose();
        RouteKey c = builtKey(retuned);
        assertSame(field(a, "route"), field(c, "route"));
        assertNotSame(field(a, "config"), field(c, "config"));
        assertFalse(first.coordination().builds(c));
        assertEquals(Speed.CAREFUL.of(Tempo.config()),
            retuned.segmentsView().get(0).constraints());
        first.close();
        second.close();
        retuned.close();
    }

    @Test
    void aRuntimeOutlivesTheHandlesItWasBuiltFrom() throws Exception {
        Tempo.configureForTesting(bare(), pack);
        TempoAuto auto = Composer.startAt(new Pose2d(1, 1, Rotation2d.kZero)).to(4, 1).build();
        auto.runtimeStartPose();
        WeakReference<Object> config = new WeakReference<>(field(builtKey(auto), "config"));
        // what the runtime's Java side keeps of its build
        for (String name : new String[] {"builtKey", "routeConfig", "sharedRoute", "livePublisher"}) {
            java.lang.reflect.Field held = TempoAuto.class.getDeclaredField(name);
            held.setAccessible(true);
            held.set(auto, null);
        }
        Tempo.resetForTesting();
        ConfigHandle.forgetForTesting();
        for (int i = 0; i < 50 && config.get() != null; i++) {
            System.gc();
            Thread.sleep(10);
        }
        assertNull(config.get(), "nothing holds the config handle");
        CorePose start = auto.coordination().runtimeStartPose();
        for (int i = 0; i < 20; i++) {
            auto.tick(start, i * 0.02);
        }
        auto.close();
    }

    @Test
    void aLevelTheDriveCannotGiveRefusesAtTheBuildWithTheQueriesTypeAndText() {
        Tempo.configureForTesting(swerve(60), pack);
        Composer route = Composer.startAt(new Pose2d(1, 1, Rotation2d.kZero))
            .speed(Speed.CAREFUL).to(4, 1);
        // CAREFUL budgets 85% of the drive current, which leaves this drive none past its losses
        TempoConfig weak = swerve(2);
        IllegalArgumentException level =
            assertThrows(IllegalArgumentException.class, () -> Speed.CAREFUL.of(weak));
        assertEquals("Drive current budget cannot overcome calibrated drivetrain losses at 12 V",
            level.getMessage());
        Tempo.configureForTesting(weak, pack);
        IllegalArgumentException refused = assertThrows(IllegalArgumentException.class,
            () -> ComposerAccess.newRuntime(route));
        assertEquals(level.getMessage(), refused.getMessage());
    }

    @Test
    void aConfigWhoseRouteSettingsTheCoreRefusesStillResolvesItsLevels() {
        TempoConfig config = TestConfigs.withReplanSettings(bare(), new ReplanSettings(true, Double.NaN, 0.1, 0.25, false, ReplanMode.REJOIN_PATH));
        ConfigHandle handle = ConfigHandle.of(config);
        assertTrue(handle.coreRefusal() != null, "the core refuses a NaN replan threshold");
        // the replan settings take no part in the levels or the caps
        TempoConfig plain = bare();
        for (Speed level : Speed.values()) {
            assertEquals(level.of(plain), level.of(config), level.toString());
        }
        assertArrayEquals(new double[] {AngularDefaults.velocityRadps(plain),
                AngularDefaults.accelerationRadps2(plain)},
            new double[] {AngularDefaults.velocityRadps(config),
                AngularDefaults.accelerationRadps2(config)});
        Tempo.configureForTesting(config, pack);
        TempoAuto auto = Composer.startAt(new Pose2d(1, 1, Rotation2d.kZero)).to(4, 1).build();
        TempoException rejected = assertThrows(TempoException.class, auto::runtimeStartPose);
        assertTrue(rejected.getMessage().startsWith("the Tempo core rejected this route: "),
            rejected.getMessage());
        assertTrue(rejected.getMessage().endsWith(
            "; this is a Tempo bug, please report the route and the log"), rejected.getMessage());
    }

    @Test
    void aFootprintThatIsNotAFiniteSizeStillResolvesTheLevels() {
        TempoConfig config = TestConfigs.exact(ReplanSettings.defaults(),
            TrajectoryConstraints.defaults(), FollowerGains.defaults(),
            RobotFootprint.circle(Double.NaN));
        // the levels of a drive without a model take no part of the footprint
        TempoConfig sized = bare();
        for (Speed level : Speed.values()) {
            assertEquals(level.of(sized), level.of(config), level.toString());
        }
        assertThrows(IllegalStateException.class, () -> AngularDefaults.velocityRadps(config));
        // nor do a differential drive's levels and caps, whose turn follows its path
        java.util.function.DoubleFunction<TempoConfig> tank = radius -> new TempoConfig().withTank(new TankConfigs().left(TANK_SIDE).right(TANK_SIDE).topSpeed(5.5).trackWidth(0.6)).withMass(Units.Kilograms.of(55)).withFootprint(RobotFootprint.circle(radius)).withLimits(LimitsConfigs.of(TrajectoryConstraints.defaults()));
        TempoConfig unsized = tank.apply(Double.NaN);
        TempoConfig round = tank.apply(0.3);
        for (Speed level : Speed.values()) {
            assertEquals(level.of(round), level.of(unsized), "tank " + level);
        }
        assertArrayEquals(new double[] {AngularDefaults.velocityRadps(round),
                AngularDefaults.accelerationRadps2(round)},
            new double[] {AngularDefaults.velocityRadps(unsized),
                AngularDefaults.accelerationRadps2(unsized)});
    }

    @Test
    void aCrossingThePackLacksRefusesAsARuntimeIsMadeUnderANewConfig(@TempDir Path dir)
            throws IOException {
        Tempo.configureForTesting(bare(), pack);
        Composer route = Composer.startAt(new Pose2d(1, 4, Rotation2d.kZero))
            .to(10, 4).cross(Terrain.named("block"));
        ComposerAccess.newRuntime(route).close();
        Path bare = dir.resolve("bare.toml");
        Files.writeString(bare, PACK.substring(0, PACK.indexOf("[[terrain]]")));
        Tempo.configureForTesting(bare(), bare);
        TempoException refused = assertThrows(TempoException.class,
            () -> ComposerAccess.newRuntime(route));
        assertTrue(refused.getMessage().startsWith("crossing terrain 'block'"),
            refused.getMessage());
    }
}
