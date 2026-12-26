package com.tempo;

import static org.junit.jupiter.api.Assertions.*;

import com.google.gson.JsonParser;
import com.tempo.config.*;
import java.nio.file.Files;
import java.nio.file.Path;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

class PackSelectionTest {
    @TempDir Path root;

    private static TempoConfig robot() {
        return new TempoConfig().withMecanum(new MecanumConfigs())
            .withFootprint(RobotFootprint.square(0.2))
            .withLimits(LimitsConfigs.of(TrajectoryConstraints.defaults()));
    }

    @Test
    void sharedSelectionMatrix() throws Exception {
        var fixture = JsonParser.parseString(Files.readString(
            Path.of("../tests/fixtures/api/packSelection.json"))).getAsJsonObject();
        int index = 0;
        double defaultWidth;
        try (var bundled = Tempo.bundledGamePack()) { defaultWidth = bundled.fieldWidthM(); }
        double namedWidth;
        try (var bundled = GamePack.bundled(GamePacks.values()[0])) { namedWidth = bundled.fieldWidthM(); }
        for (var element : fixture.getAsJsonArray("cases")) {
            Tempo.resetForTesting();
            var c = element.getAsJsonObject();
            Path deploy = root.resolve(Integer.toString(index++));
            Path directory = Files.createDirectories(deploy.resolve("tempo"));
            // a JVM whose file-name encoding is not Unicode cannot make these files; the order
            // of their names is checked without a filesystem in namesAreListedByTheirUtf8Bytes
            if (!c.getAsJsonObject("files").keySet().stream().allMatch(PackSelectionTest::nameable)) {
                continue;
            }
            for (var file : c.getAsJsonObject("files").entrySet()) {
                Path path = directory.resolve(file.getKey());
                switch (file.getValue().getAsString()) {
                    case "valid" -> Files.writeString(path, fixture.get("pack").getAsString());
                    case "invalid" -> Files.writeString(path, "not = [valid");
                    case "directory" -> Files.createDirectory(path);
                }
            }
            String explicit = c.get("explicit").getAsString();
            if (explicit.equals("installed")) {
                Tempo.useGamePackForTesting(GamePack.fromToml(fixture.get("customPack").getAsString()));
            }
            var config = switch (explicit) {
                case "enum" -> robot().withGamePack(GamePacks.values()[0]);
                case "custom" -> robot().withGamePack(GamePack.fromToml(fixture.get("customPack").getAsString()));
                default -> robot();
            };
            java.util.function.Supplier<Path> source = () -> {
                assertEquals("none", explicit, "explicit packs must bypass filesystem discovery");
                return deploy;
            };
            if (explicit.equals("none")) {
                var warnings = new java.util.ArrayList<String>();
                try {
                    PackSelection.load(deploy, warnings::add).close();
                } catch (TempoException refused) {
                    // the refusal is compared below
                }
                assertEquals(c.get("warning").isJsonNull() ? java.util.List.of()
                    : java.util.List.of(c.get("warning").getAsString()), warnings, c.toString());
            }
            if (!c.get("error").isJsonNull()) {
                var error = assertThrows(TempoException.class, () -> Tempo.selectPack(config, source), c.toString());
                if (!c.get("error").getAsString().equals("parse")) assertEquals(c.get("error").getAsString(), error.getMessage());
            } else {
                var selected = Tempo.selectPack(config, source);
                double expected = switch (c.get("expected").getAsString()) {
                    case "deploy" -> 6.0;
                    case "custom" -> 7.0;
                    case "named" -> namedWidth;
                    default -> defaultWidth;
                };
                assertEquals(expected, selected.fieldWidthM(), c.toString());
                if (!explicit.equals("installed")) selected.close();
            }
        }
        Tempo.resetForTesting();
    }

    private static boolean nameable(String name) {
        try {
            return Path.of(name).getFileName().toString().equals(name)
                && java.nio.charset.Charset.forName(System.getProperty("sun.jnu.encoding", "UTF-8"))
                    .newEncoder().canEncode(name);
        } catch (RuntimeException unnameable) {
            return false;
        }
    }

    /** the order every binding lists pack names in, where UTF-16 order differs from it. */
    @Test
    void namesAreListedByTheirUtf8Bytes() throws Exception {
        var fixture = JsonParser.parseString(Files.readString(
            Path.of("../tests/fixtures/api/packSelection.json"))).getAsJsonObject();
        boolean differs = false;
        for (var element : fixture.getAsJsonArray("cases")) {
            var c = element.getAsJsonObject();
            var names = new java.util.ArrayList<>(c.getAsJsonObject("files").keySet());
            names.removeIf(name -> name.equals("game.toml") || !name.toLowerCase().endsWith(".toml"));
            if (names.size() < 2) continue;
            String listed = c.get("error").isJsonNull() ? c.get("warning").getAsString()
                : c.get("error").getAsString();
            names.sort(PackSelection.BY_UTF8);
            assertTrue(listed.contains(String.join(", ", names)), c.toString());
            var byUtf16 = new java.util.ArrayList<>(names);
            java.util.Collections.sort(byUtf16);
            differs |= !byUtf16.equals(names);
        }
        assertTrue(differs, "no case tells UTF-8 order from UTF-16 order");
    }

    @Test
    void explicitConfigOverrideKeepsTheInstalledPackAlive() throws Exception {
        Tempo.resetForTesting();
        var fixture = JsonParser.parseString(Files.readString(
            Path.of("../tests/fixtures/api/packSelection.json"))).getAsJsonObject();
        var installed = GamePack.fromToml(fixture.get("customPack").getAsString());
        try {
            Tempo.useGamePackForTesting(installed);
            Tempo.configure(robot().withGamePack(GamePacks.values()[0]));
            assertEquals(7.0, installed.fieldWidthM());
            Tempo.configure(robot());
            assertSame(installed, Tempo.pack());
        } finally {
            Tempo.resetForTesting();
        }
    }

    @Test
    void everyConfigCopyRetainsExplicitSelection() throws Exception {
        var fixture = JsonParser.parseString(Files.readString(
            Path.of("../tests/fixtures/api/packSelection.json"))).getAsJsonObject();
        try (var custom = GamePack.fromToml(fixture.get("customPack").getAsString())) {
            for (boolean named : new boolean[] {false, true}) {
                var config = named ? robot().withGamePack(GamePacks.values()[0]) : robot().withGamePack(custom);
                for (var copy : java.util.List.of(TestConfigs.withConstraints(config, config.constraints()),
                        TestConfigs.withGains(config, config.gains()), TestConfigs.withReplanSettings(config, config.replanSettings()),
                        TestConfigs.withGains(config, config.gains()).withTerrain(config.terrain()))) {
                    var selected = Tempo.selectPack(copy, () -> { throw new AssertionError("explicit selection lost"); });
                    if (named) selected.close(); else assertSame(custom, selected);
                }
            }
        }
    }

    @Test
    void registeredIdsNeverAliasTheSeasonDefault() {
        for (GamePacks id : GamePacks.values()) {
            try (var byEnum = GamePack.bundled(id); var byId = GamePack.bundled(id.id())) {
                assertEquals(byEnum.fieldLengthM(), byId.fieldLengthM());
                assertEquals(byEnum.fieldWidthM(), byId.fieldWidthM());
                assertSame(id, GamePacks.fromId(id.id()));
            }
        }
        assertThrows(IllegalArgumentException.class, () -> GamePack.bundled("../unknown"));
    }

    /** a WPILib pose goes to Tempo as it is, so the pack uses the origin of that WPILib. */
    @Test
    void theBundledPacksUseThePoseOriginOfTheirWpilib() throws Exception {
        var build = new java.util.Properties();
        try (var stream = GamePack.class.getResourceAsStream("internal/wpilib-build.properties")) {
            build.load(stream);
        }
        String wpilib = build.getProperty("wpilibVersion");
        boolean center = !wpilib.startsWith("2026") && !wpilib.contains("alpha");
        for (GamePacks id : GamePacks.values()) {
            try (var pack = GamePack.bundled(id)) {
                assertEquals(center, pack.isRotationallySymmetric(), id + " on WPILib " + wpilib);
            }
        }
        try (var pack = Tempo.bundledGamePack()) {
            assertEquals(center, pack.isRotationallySymmetric());
        }
        // the blue hub: 4.0 m from the blue wall, which is at x = 0 or at +length/2.
        try (var pack = GamePack.bundled(GamePacks.REBUILT_2026)) {
            assertArrayEquals(center ? new double[] {3.0455, -0.59835, 4.2405, 0.59865}
                : new double[] {4.03, 3.436, 5.225, 4.633}, pack.elementBounds("hub"), 1e-12);
        }
    }
}
