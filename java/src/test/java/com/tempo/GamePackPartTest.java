package com.tempo;

import com.tempo.config.MecanumConfigs;
import com.tempo.config.LimitsConfigs;
import com.tempo.config.TestConfigs;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import com.tempo.internal.BuildInputs;
import com.tempo.internal.LiveAlliance;
import com.tempo.internal.LiveConfig;
import com.tempo.wpi.Setlist;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.units.Units;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.atomic.AtomicBoolean;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/** a game pack is one optional, order-free setting of a {@link TempoConfig}. */
class GamePackPartTest {
    private static final double DEPLOY_WIDTH_M = 6.0;
    private static final double CUSTOM_WIDTH_M = 7.0;
    private static final String CLOSED_PACK =
        "[Tempo] this game pack was closed when another pack replaced it; load it again";

    @TempDir Path root;

    private String deployToml;
    private String customToml;

    @BeforeEach
    void readPacks() throws IOException {
        Tempo.resetForTesting();
        JsonObject fixture = JsonParser.parseString(Files.readString(
            Path.of("../tests/fixtures/api/packSelection.json"))).getAsJsonObject();
        deployToml = fixture.get("pack").getAsString();
        customToml = fixture.get("customPack").getAsString();
    }

    @AfterEach
    void tearDown() {
        Tempo.fieldPrebakeForTesting(null);
        Tempo.resetForTesting();
    }

    private static TempoConfig robot() {
        return new TempoConfig().withMecanum(new MecanumConfigs())
            .withFootprint(RobotFootprint.square(0.2))
            .withLimits(LimitsConfigs.of(TrajectoryConstraints.defaults()));
    }

    private Path deployDirectoryWithPack() throws IOException {
        Path deploy = root.resolve("deploy");
        Files.createDirectories(deploy.resolve("tempo"));
        Files.writeString(deploy.resolve("tempo").resolve("game.toml"), deployToml);
        return deploy;
    }

    private static double bundledWidthM() {
        try (GamePack bundled = Tempo.bundledGamePack()) {
            return bundled.fieldWidthM();
        }
    }

    private static double shippedWidthM(GamePacks id) {
        try (GamePack shipped = GamePack.bundled(id)) {
            return shipped.fieldWidthM();
        }
    }

    @Test
    void aShippedPackIsParsedOnEachRead() {
        GamePacks id = GamePacks.values()[0];
        TempoConfig config = robot().withGamePack(id);
        try (GamePack first = config.gamePack(); GamePack second = config.gamePack()) {
            assertEquals(shippedWidthM(id), first.fieldWidthM());
            assertNotSame(first, second);
        }
    }

    @Test
    void aLoadedPackIsKept() {
        try (GamePack loaded = GamePack.fromToml(customToml)) {
            assertSame(loaded, robot().withGamePack(loaded).gamePack());
        }
    }

    @Test
    void aConfigWithoutAPackSelectsNone() {
        assertNull(robot().gamePack());
    }

    @Test
    void thePackMeansTheSameFirstMiddleOrLast() {
        GamePacks shipped = GamePacks.values()[0];
        try (GamePack loaded = GamePack.fromToml(customToml)) {
            for (boolean useLoaded : new boolean[] {false, true}) {
                java.util.function.UnaryOperator<TempoConfig> pack =
                    c -> useLoaded ? c.withGamePack(loaded) : c.withGamePack(shipped);
                RobotFootprint outline = RobotFootprint.square(0.2);
                LimitsConfigs limits = LimitsConfigs.of(TrajectoryConstraints.defaults());
                TempoConfig first = pack.apply(new TempoConfig())
                    .withMecanum(new MecanumConfigs()).withFootprint(outline).withLimits(limits);
                TempoConfig middle = pack.apply(new TempoConfig().withMecanum(new MecanumConfigs()))
                    .withFootprint(outline).withLimits(limits);
                TempoConfig last = pack.apply(new TempoConfig().withMecanum(new MecanumConfigs())
                    .withFootprint(outline).withLimits(limits));
                for (TempoConfig config : List.of(first, middle)) {
                    assertTrue(LiveConfig.sameRouteInputs(last, config));
                    if (useLoaded) {
                        assertSame(loaded, config.gamePack());
                    } else {
                        try (GamePack read = config.gamePack(); GamePack other = last.gamePack()) {
                            assertTrue(read.sameContent(other));
                        }
                    }
                }
            }
        }
    }

    @Test
    void theLastPackWinsInEveryMix() {
        GamePacks shipped = GamePacks.values()[0];
        GamePacks otherShipped = GamePacks.values()[1];
        try (GamePack loaded = GamePack.fromToml(customToml);
                GamePack otherLoaded = GamePack.fromToml(deployToml)) {
            assertSame(loaded, robot().withGamePack(shipped).withGamePack(loaded).gamePack());
            assertSame(otherLoaded,
                robot().withGamePack(loaded).withGamePack(otherLoaded).gamePack());
            try (GamePack read = robot().withGamePack(loaded).withGamePack(otherShipped).gamePack()) {
                assertEquals(shippedWidthM(otherShipped), read.fieldWidthM());
            }
            try (GamePack read = robot().withGamePack(shipped).withGamePack(otherShipped).gamePack()) {
                assertEquals(shippedWidthM(otherShipped), read.fieldWidthM());
            }
        }
    }

    @Test
    void aNullPackThrows() {
        assertEquals("pack", assertThrows(NullPointerException.class,
            () -> robot().withGamePack((GamePack) null)).getMessage());
        assertEquals("pack", assertThrows(NullPointerException.class,
            () -> robot().withGamePack((GamePacks) null)).getMessage());
    }

    @Test
    void aPackAloneStillNeedsADrivetrain() {
        RobotFootprint outline = RobotFootprint.square(0.2);
        String noDrivetrain = assertThrows(IllegalArgumentException.class,
            new TempoConfig().withFootprint(outline)::constraints).getMessage();
        assertEquals(noDrivetrain, assertThrows(IllegalArgumentException.class,
            new TempoConfig().withGamePack(GamePacks.values()[0]).withFootprint(outline)::constraints)
            .getMessage());
        try (GamePack loaded = GamePack.fromToml(customToml)) {
            assertEquals(noDrivetrain, assertThrows(IllegalArgumentException.class,
                new TempoConfig().withFootprint(outline).withGamePack(loaded)::constraints)
                .getMessage());
        }
    }

    @Test
    void aChangedConfigKeepsThePack() {
        GamePacks id = GamePacks.values()[0];
        try (GamePack loaded = GamePack.fromToml(customToml)) {
            for (boolean useLoaded : new boolean[] {false, true}) {
                java.util.function.Supplier<TempoConfig> make = () -> useLoaded
                    ? robot().withGamePack(loaded) : robot().withGamePack(id);
                List<TempoConfig> changed = List.of(
                    make.get().withTolerance(0.1, 0.1),
                    make.get().withObstacleMargin(Units.Meters.of(0.2)),
                    make.get().withPID(new PIDConstants(6.0), new PIDConstants(4.0)),
                    make.get().withTolerance(0.1, 0.1).withObstacleMargin(Units.Meters.of(0.2)));
                for (TempoConfig copy : changed) {
                    if (useLoaded) {
                        assertSame(loaded, copy.gamePack());
                    } else {
                        try (GamePack read = copy.gamePack()) {
                            assertEquals(shippedWidthM(id), read.fieldWidthM());
                        }
                    }
                }
            }
        }
    }

    @Test
    void aLiveRebuildKeepsThePack() {
        double[] kp = {5.0};
        GamePack loaded = GamePack.fromToml(customToml);
        Tempo.configure(robot().withPID(() -> kp[0], () -> 3.0).withGamePack(loaded));
        assertSame(loaded, Tempo.pack());

        kp[0] = 7.0;
        assertTrue(LiveConfig.pollNow());

        assertEquals(7.0, Tempo.config().gains().kpXy());
        assertSame(loaded, Tempo.config().gamePack());
        assertSame(loaded, Tempo.pack());
    }

    @Test
    void aConfigAppliedAgainKeepsItsPack() {
        TempoConfig shipped = robot().withGamePack(GamePacks.values()[0]);
        Tempo.configure(shipped);
        GamePack active = Tempo.pack();
        Tempo.configure(shipped);
        assertSame(active, Tempo.pack());
    }

    private static void assertRefusedAsClosed(org.junit.jupiter.api.function.Executable call) {
        assertEquals(CLOSED_PACK, assertThrows(TempoException.class, call).getMessage());
    }

    @Test
    void aConfigWhosePackWasReplacedIsRefusedAndChangesNothing() {
        GamePack first = GamePack.fromToml(customToml);
        GamePack second = GamePack.fromToml(deployToml);
        TempoConfig firstConfig = robot().withGamePack(first);
        TempoConfig secondConfig = robot().withGamePack(second);
        AtomicBoolean red = new AtomicBoolean();
        try {
            Tempo.configure(firstConfig);
            Tempo.configure(Pose2d::new, pose -> { }, ChassisSpeeds::new, speeds -> { },
                secondConfig, red::get);
            TempoConfig installed = Tempo.config();
            Setlist.Bindings wired = Setlist.sharedBindings();
            List<com.sun.jna.Pointer> baked = new ArrayList<>();
            Tempo.fieldPrebakeForTesting((pack, alliance, radius, xy, count, plain, mask) -> {
                baked.add(pack);
                return 0;
            });

            assertRefusedAsClosed(() -> Tempo.configure(firstConfig));
            assertRefusedAsClosed(() -> Tempo.configure(firstConfig, () -> true));
            assertRefusedAsClosed(() -> Tempo.configure(Pose2d::new, pose -> { },
                ChassisSpeeds::new, speeds -> { }, firstConfig, () -> true));

            assertSame(installed, Tempo.config());
            assertSame(second, Tempo.pack());
            assertSame(wired, Setlist.sharedBindings());
            assertEquals(List.of(), baked, "a refused config bakes nothing");
            red.set(true);
            assertEquals(Alliance.RED, LiveAlliance.read());
            red.set(false);
            assertEquals(Alliance.BLUE, LiveAlliance.read());
            assertEquals(DEPLOY_WIDTH_M, Tempo.pack().fieldWidthM());
        } finally {
            Setlist.resetForTesting();
        }
    }

    @Test
    void aPackReplacedWhileABuildHoldsItIsRefused() {
        GamePack first = GamePack.fromToml(customToml);
        GamePack second = GamePack.fromToml(deployToml);
        TempoConfig firstConfig = robot().withGamePack(first);
        Tempo.configure(firstConfig);
        BuildInputs build = BuildInputs.capture();
        Tempo.configure(robot().withGamePack(second));
        assertEquals(CUSTOM_WIDTH_M, first.fieldWidthM(), "the build keeps it open");

        assertRefusedAsClosed(() -> Tempo.configure(firstConfig));
        assertSame(second, Tempo.pack());

        build.release();
        assertSame(second, Tempo.pack());
        assertEquals(DEPLOY_WIDTH_M, Tempo.pack().fieldWidthM());
        assertThrows(IllegalStateException.class, first::handle);
    }

    @Test
    void aLoadedPackAppliedTwiceInARowIsReused() {
        GamePack loaded = GamePack.fromToml(customToml);
        TempoConfig config = robot().withGamePack(loaded);
        Tempo.configure(config);
        Tempo.configure(config);
        assertSame(loaded, Tempo.pack());
        assertEquals(CUSTOM_WIDTH_M, Tempo.pack().fieldWidthM());
    }

    @Test
    void aShippedPackConfigLoadsAgainAfterAnotherPackReplacedIt() {
        GamePacks id = GamePacks.values()[0];
        TempoConfig shipped = robot().withGamePack(id);
        Tempo.configure(shipped);
        Tempo.configure(robot().withGamePack(GamePack.fromToml(customToml)));
        Tempo.configure(shipped);
        assertEquals(shippedWidthM(id), Tempo.pack().fieldWidthM());
    }

    @Test
    void thePackLoadedAgainIsAccepted() {
        GamePack first = GamePack.fromToml(customToml);
        TempoConfig firstConfig = robot().withGamePack(first);
        Tempo.configure(firstConfig);
        Tempo.configure(robot().withGamePack(GamePack.fromToml(deployToml)));
        assertRefusedAsClosed(() -> Tempo.configure(firstConfig));

        GamePack again = GamePack.fromToml(customToml);
        Tempo.configure(robot().withGamePack(again));
        assertSame(again, Tempo.pack());
        assertEquals(CUSTOM_WIDTH_M, Tempo.pack().fieldWidthM());
    }

    @Test
    void theFieldPrebakeRunsOnTheConfigPack() {
        List<com.sun.jna.Pointer> baked = new ArrayList<>();
        Tempo.fieldPrebakeForTesting((pack, alliance, radius, xy, count, plain, mask) -> {
            baked.add(pack);
            return 0;
        });
        GamePack loaded = GamePack.fromToml(customToml);
        Tempo.configure(robot().withGamePack(loaded));
        assertEquals(List.of(loaded.nativeHandle(), loaded.nativeHandle()), baked);
    }

    @Test
    void aConfigPackWinsOverTheTestSeam() {
        GamePack seam = GamePack.fromToml(deployToml);
        GamePack named = GamePack.fromToml(customToml);
        Tempo.useGamePackForTesting(seam);
        Tempo.configure(robot().withGamePack(named));
        assertSame(named, Tempo.pack());
        assertEquals(CUSTOM_WIDTH_M, Tempo.pack().fieldWidthM());
        assertEquals(DEPLOY_WIDTH_M, seam.fieldWidthM(), "the seam's pack stays open");

        Tempo.configure(robot());
        assertSame(seam, Tempo.pack());
    }

    @Test
    void theTestSeamWinsOverDeploy() throws IOException {
        Path deploy = deployDirectoryWithPack();
        GamePack seam = GamePack.fromToml(customToml);
        Tempo.useGamePackForTesting(seam);
        assertSame(seam, Tempo.selectPack(robot(), () -> deploy));
    }

    @Test
    void aConfigPackNeverReadsTheDeployDirectory() {
        try (GamePack loaded = GamePack.fromToml(customToml)) {
            assertSame(loaded, Tempo.selectPack(robot().withGamePack(loaded), () -> {
                throw new AssertionError("a config pack read the deploy directory");
            }));
        }
    }

    @Test
    void noPackFallsThroughToDeployThenTheBundledPack() throws IOException {
        Path deploy = deployDirectoryWithPack();
        try (GamePack fromDeploy = Tempo.selectPack(robot(), () -> deploy)) {
            assertEquals(DEPLOY_WIDTH_M, fromDeploy.fieldWidthM());
        }

        Path empty = Files.createDirectories(root.resolve("empty"));
        try (GamePack fromBundle = Tempo.selectPack(robot(), () -> empty)) {
            assertNotNull(fromBundle);
            assertEquals(bundledWidthM(), fromBundle.fieldWidthM());
        }
    }
}
