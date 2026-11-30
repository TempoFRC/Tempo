package com.tempo;

import com.sun.jna.Pointer;

/**
 * Test-only bridge to the package-private {@link GamePack#nativeHandle()}, which most
 * tests reach directly because they live in this package. Tests in other packages (the
 * {@code com.tempo.wpi} diagnostics tests) reach it through here, which keeps the
 * production surface as narrow as it is.
 */
public final class TestNativeHandles {
    private TestNativeHandles() {}

    public static Pointer pack(GamePack pack) {
        return pack.nativeHandle();
    }
}
