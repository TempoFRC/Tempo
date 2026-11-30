package com.tempo;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNull;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/**
 * a calibration save syncs its directory after the rename. A sync that fails leaves the file
 * whole: an I/O error is reported, and a platform or filesystem with no directory sync is not.
 */
class CalibrationSaveSyncTest {
    @TempDir Path directory;

    @Test
    void aDirectorySyncThatFailsIsToldApartFromOneThatIsUnsupported() throws IOException {
        Path file = directory.resolve("calibration.json");
        List<String> warnings = new ArrayList<>();
        List<Path> asked = new ArrayList<>();
        TempoCalibration.writeReplacing(file, "one", synced -> {
            asked.add(synced);
            throw new IOException("Input/output error");
        }, warnings::add);
        assertEquals(List.of(directory.toAbsolutePath()), asked);
        assertEquals("one", Files.readString(file));
        assertEquals(List.of("[Tempo] saved the calibration to " + file + ", but its directory could"
            + " not be synced (Input/output error); the save may not survive a power loss"), warnings);

        warnings.clear();
        for (String unsupported : new String[] {"Invalid argument", "Operation not supported"}) {
            TempoCalibration.writeReplacing(file, "two", synced -> {
                throw new IOException(unsupported);
            }, warnings::add);
        }
        TempoCalibration.writeReplacing(file, "two", synced -> { }, warnings::add);
        assertEquals(List.of(), warnings);
        assertEquals("two", Files.readString(file));
        assertFalse(Files.exists(directory.resolve("calibration.json.tmp")));
    }

    @Test
    void windowsHasNoDirectorySyncToFail() {
        assertNull(TempoCalibration.syncFailure(
            new java.nio.file.AccessDeniedException("C:\\robot\\tempo"), "Windows 11"));
        assertEquals("Input/output error",
            TempoCalibration.syncFailure(new IOException("Input/output error"), "Linux"));
    }
}
