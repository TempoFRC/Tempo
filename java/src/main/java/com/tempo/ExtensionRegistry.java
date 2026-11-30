package com.tempo;

import java.util.HashMap;
import java.util.Map;
import java.util.Objects;

/**
 * named robot extensions, registered once (typically at robot init) and referenced by name
 * in {@link CommandEffect}.
 */
public final class ExtensionRegistry {
    private final Map<String, RobotExtension> byName = new HashMap<>();

    public ExtensionRegistry define(String name, RobotExtension extension) {
        byName.put(Objects.requireNonNull(name, "name"), Objects.requireNonNull(extension, "extension"));
        return this;
    }

    /** the extension registered under {@code name}, or null if none. */
    public RobotExtension get(String name) {
        return byName.get(name);
    }

    void clear() { byName.clear(); }
}
