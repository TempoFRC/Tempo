package com.tempo;

import java.io.IOException;
import java.nio.charset.StandardCharsets;

final class BundledPackLoader {
    private BundledPackLoader() {}

    static GamePack defaultPack() {
        try (var stream = GamePack.class.getResourceAsStream("/com/tempo/packs/DEFAULT")) {
            if (stream == null) throw new TempoException("[Tempo] missing bundled game pack default");
            return GamePack.bundled(new String(stream.readAllBytes(), StandardCharsets.UTF_8).trim());
        } catch (IOException error) {
            throw new TempoException("[Tempo] cannot read bundled game pack default", error);
        }
    }
}
