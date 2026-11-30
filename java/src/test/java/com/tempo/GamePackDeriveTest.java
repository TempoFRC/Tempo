package com.tempo;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;

import java.nio.file.Files;
import java.nio.file.Path;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/** neutral element ids and symmetry-derived halves load correctly. */
class GamePackDeriveTest {

    private static final String V2_PACK =
            "[meta]\n"
                    + "name = \"V2 Test\"\n"
                    + "year = 2026\n"
                    + "version = 1\n\n"
                    + "[field]\n"
                    + "lengthM = 16.0\n"
                    + "widthM = 8.0\n"
                    + "origin = \"alwaysBlue\"\n"
                    + "symmetry = \"rotational\"\n\n"
                    + "[[obstacles]]\n"
                    + "id = \"hub\"\n"
                    + "shape = \"rectangle\"\n"
                    + "minM = [3.0, 3.0]\n"
                    + "maxM = [4.0, 5.0]\n";

    /** the bundled/deployed rebuilt pack is v2: neutral element ids. */
    @Test
    void bundledRebuiltPackIsV2() throws Exception {
        String toml = Files.readString(Path.of("../assets/fields/rebuilt-2026.toml"));
        try (GamePack pack = GamePack.fromToml(toml)) {
            assertNotNull(pack.elementBounds("hub"), "v2 neutral id");
            assertArrayEquals(
                    new double[] {0.0, 0.0, 4.0218, 8.0693}, pack.elementBounds("allianceZone"), 1e-9);
            assertArrayEquals(
                    new double[] {5.2291, 0.0, 11.3119, 8.0693}, pack.elementBounds("neutralZone"), 1e-9);
            assertArrayEquals(
                    new double[] {4.03, 1.2793, 5.225, 1.5843}, pack.elementBounds("trenchRight"), 1e-9);
            assertArrayEquals(
                    new double[] {4.061, 1.5843, 5.19, 3.4363}, pack.elementBounds("bumpRight"), 1e-9);
            assertNull(pack.elementBounds("hubBlue"), "old v1 id is gone");
        }
    }

    @Test
    void loadsV2PackFromDisk(@TempDir Path tmp) throws Exception {
        Files.createDirectories(tmp.resolve("sub"));
        Path packPath = tmp.resolve("sub").resolve("pack.toml");
        Files.writeString(packPath, V2_PACK);

        try (GamePack pack = GamePack.load(packPath)) {
            assertNotNull(pack.elementBounds("hub"), "obstacle loaded");
        }
    }
}
