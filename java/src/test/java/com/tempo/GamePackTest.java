package com.tempo;

import org.junit.jupiter.api.Test;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;

import static org.junit.jupiter.api.Assertions.*;

class GamePackTest {

    private static final String MINIMAL_PACK = """
        [meta]
        name = "Test"
        year = 2026
        schemaVersion = 1
        tempoVersion = "^1.0"

        [field]
        lengthM = 10.0
        widthM = 10.0
        origin = "alwaysBlue"

        [mirroring.alliance]
        strategy = "centerRotate"
        fieldCenterM = [5.0, 5.0]

        [mirroring.naming]
        allianceSwaps = []
        symmetrySwaps = []
        """;

    private static final String FIELD_CENTER_PACK = """
        [meta]
        name = "Test 2027"
        year = 2027
        schemaVersion = 1
        tempoVersion = "^1.0"

        [field]
        lengthM = 16.0
        widthM = 8.0
        origin = "fieldCenter"

        [mirroring.alliance]
        strategy = "centerRotate"

        [mirroring.naming]
        allianceSwaps = []
        symmetrySwaps = []
        """;

    @Test
    void fromToml() {
        try (GamePack pack = GamePack.fromToml(MINIMAL_PACK)) {
            assertNotNull(pack);
            assertNull(pack.sourcePath(), "source path should be null when loaded from string");
        }
    }

    @Test
    void loadFromDisk() throws IOException {
        Path tmp = Files.createTempFile("tempo-test-", ".toml");
        Files.writeString(tmp, MINIMAL_PACK);
        try (GamePack pack = GamePack.load(tmp)) {
            assertNotNull(pack);
            assertEquals(tmp, pack.sourcePath());
        } finally {
            Files.deleteIfExists(tmp);
        }
    }

    @Test
    void loadMissingFileThrowsIO() {
        Path missing = Path.of("/this/path/does/not/exist.toml");
        assertThrows(IOException.class, () -> GamePack.load(missing));
    }

    @Test
    void loadInvalidTomlThrowsTempoException() {
        TempoException ex = assertThrows(
            TempoException.class,
            () -> GamePack.fromToml("this is not valid TOML"));
        assertNotNull(ex.getMessage());
    }

    @Test
    void useAfterCloseThrows() {
        GamePack pack = GamePack.fromToml(MINIMAL_PACK);
        pack.close();
        assertThrows(IllegalStateException.class, pack::handle);
    }

    @Test
    void doubleCloseIsSafe() {
        GamePack pack = GamePack.fromToml(MINIMAL_PACK);
        pack.close();
        pack.close(); // should not throw
    }

    @Test
    void alwaysBluePackIsNotRotationallySymmetric() {
        try (GamePack pack = GamePack.fromToml(MINIMAL_PACK)) {
            assertFalse(pack.isRotationallySymmetric(), "alwaysBlue pack should not be rotationally symmetric");
            // fieldCenter() returns the explicit value from TOML
            assertEquals(5.0, pack.fieldCenter().xM(), 1e-6);
            assertEquals(5.0, pack.fieldCenter().yM(), 1e-6);
        }
    }

    @Test
    void fieldCenterPackReportsRotationallySymmetric() {
        try (GamePack pack = GamePack.fromToml(FIELD_CENTER_PACK)) {
            assertTrue(pack.isRotationallySymmetric(), "fieldCenter pack should report isRotationallySymmetric");
            // fieldCenter() returns (0, 0) for fieldCenter packs
            assertEquals(0.0, pack.fieldCenter().xM(), 1e-6);
            assertEquals(0.0, pack.fieldCenter().yM(), 1e-6);
        }
    }

    @Test
    void isRotationallySymmetricResultIsCached() {
        try (GamePack pack = GamePack.fromToml(FIELD_CENTER_PACK)) {
            // Call twice to exercise the cache path
            assertTrue(pack.isRotationallySymmetric());
            assertTrue(pack.isRotationallySymmetric());
        }
    }

    // size limit
    //
    // a pack is hand-authored and read off the deploy directory, and the core
    // peaks at roughly 50x the input while parsing it. Without a limit a pack
    // in the high single-digit megabytes OOM-kills the robot program rather
    // than failing to load. See GamePack.MAX_PACK_BYTES.

    /** Comment lines, so the padding costs the parser nothing to walk past. */
    private static String padding(int bytes) {
        String line = "# padding to the size limit\n";
        StringBuilder sb = new StringBuilder(bytes + line.length());
        while (sb.length() < bytes) {
            sb.append(line);
        }
        sb.setLength(bytes);
        return sb.toString();
    }

    @Test
    void refusesAnOversizedPackString() {
        TempoException ex = assertThrows(
            TempoException.class,
            () -> GamePack.fromToml(padding(GamePack.MAX_PACK_BYTES + 1)));
        assertTrue(ex.getMessage().contains("larger than the"), ex.getMessage());
    }

    @Test
    void refusesAnOversizedPackFile() throws IOException {
        Path tmp = Files.createTempFile("tempo-oversize-", ".toml");
        try {
            Files.writeString(tmp, padding(GamePack.MAX_PACK_BYTES + 1));
            TempoException ex = assertThrows(TempoException.class, () -> GamePack.load(tmp));
            assertTrue(ex.getMessage().contains("larger than the"), ex.getMessage());
        } finally {
            Files.deleteIfExists(tmp);
        }
    }

    @Test
    void aPackExactlyAtTheLimitStillReachesTheParser() {
        // the limit is inclusive: exactly MAX_PACK_BYTES reaches the parser, so
        // what comes back is a parse failure over the padding's missing [meta].
        TempoException ex = assertThrows(
            TempoException.class,
            () -> GamePack.fromToml(padding(GamePack.MAX_PACK_BYTES)));
        assertFalse(ex.getMessage().contains("larger than the"), ex.getMessage());
        assertTrue(ex.getMessage().contains("meta"), ex.getMessage());
    }

    @Test
    void aRefusedPackNamesItsSourceInTheSharedWording(@org.junit.jupiter.api.io.TempDir Path dir)
            throws IOException {
        TempoException text = assertThrows(
            TempoException.class, () -> GamePack.fromToml("not = [valid"));
        assertTrue(text.getMessage().startsWith(
            "[Tempo] failed to load game pack from the supplied TOML: "), text.getMessage());
        Path file = dir.resolve("invalid.toml");
        Files.writeString(file, "not = [valid");
        TempoException fromFile = assertThrows(TempoException.class, () -> GamePack.load(file));
        assertTrue(fromFile.getMessage().startsWith(
            "[Tempo] failed to load game pack from " + file + ": "), fromFile.getMessage());
    }
}
