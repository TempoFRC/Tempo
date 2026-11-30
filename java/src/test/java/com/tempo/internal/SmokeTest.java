package com.tempo.internal;

import com.sun.jna.Pointer;
import org.junit.jupiter.api.Test;

import java.nio.charset.StandardCharsets;

import static org.junit.jupiter.api.Assertions.*;

/**
 * End-to-end smoke test for the native library loading and the minimal
 * subset of the C ABI needed to verify the plumbing works.
 *
 * <p>passing means Gradle found cargo and built the library, the build copied it where
 * JNA looks, JNA loaded it and resolved the symbols, and Rust's {@code #[no_mangle]}
 * export names match the ones Java calls. It also means byte arrays, longs, pointers
 * and strings cross the boundary intact and a pack loads and frees without crashing.
 */
class SmokeTest {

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

    @Test
    void loadPackAndFreeIt() {
        // this also implicitly triggers NativeLoader's path on first access.
        NativeLoader.ensureLoaded();

        byte[] bytes = MINIMAL_PACK.getBytes(StandardCharsets.UTF_8);
        Pointer pack = TempoNative.INSTANCE.tempo_load_pack(bytes, bytes.length);

        assertNotNull(pack, "tempo_load_pack should return non-null handle for a valid pack");

        // check for null address inside the Pointer (JNA Pointer wraps raw addresses).
        assertNotEquals(Pointer.NULL, pack, "pack pointer should not wrap a null address");

        // tempo_last_error is left unchecked here: it is process-global, so a
        // preceding failed call in the same run leaves a stale message behind.
        // a valid pointer is the whole claim.

        TempoNative.INSTANCE.tempo_free_pack(pack);
        // Reaching the end of the method without a segfault is the free's result.
    }

    @Test
    void loadInvalidPackReturnsNullAndSetsError() {
        NativeLoader.ensureLoaded();

        byte[] bad = "this is not valid TOML".getBytes(StandardCharsets.UTF_8);
        Pointer pack = TempoNative.INSTANCE.tempo_load_pack(bad, bad.length);

        assertNull(pack, "invalid TOML should return null handle");

        String err = TempoNative.INSTANCE.tempo_last_error();
        assertNotNull(err, "tempo_last_error should be non-null after a failed load");
        assertFalse(err.isBlank(), "error message should not be blank");
    }

    @Test
    void freeNullIsNoOp() {
        NativeLoader.ensureLoaded();
        // tempo_free_pack is documented to accept null without crashing.
        TempoNative.INSTANCE.tempo_free_pack(Pointer.NULL);
    }

    @Test
    void nativeLoaderIdempotent() {
        // Repeated ensureLoaded() calls succeed after the library is loaded.
        NativeLoader.ensureLoaded();
        NativeLoader.ensureLoaded();
        NativeLoader.ensureLoaded();
    }
}
