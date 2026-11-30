package com.tempo;

import java.util.Objects;

/**
 * the physical footprint effect a command has, used to infer a segment's {@link RobotExtension}.
 * a {@code set}/{@code whileRunning} effect targets either an inline extension or a named one defined
 * via {@link Tempo#extensions()}.
 *
 * <ul>
 *   <li>{@code set}: footprint becomes this extension and persists (sticky) until changed.</li>
 *   <li>{@code clear}: footprint returns to none and persists.</li>
 *   <li>{@code whileRunning}: footprint includes this extension only for the segment where the
 *       command runs, then reverts (transient).</li>
 *   <li>{@code none}: no footprint effect.</li>
 * </ul>
 */
public final class CommandEffect {
    public enum Kind { NONE, SET, CLEAR, WHILE_RUNNING }

    private final Kind kind;
    private final RobotExtension inlineExtension; // nullable
    private final String extensionName;           // nullable

    private CommandEffect(Kind kind, RobotExtension inlineExtension, String extensionName) {
        this.kind = kind;
        this.inlineExtension = inlineExtension;
        this.extensionName = extensionName;
    }

    public static CommandEffect none() { return new CommandEffect(Kind.NONE, null, null); }
    public static CommandEffect clear() { return new CommandEffect(Kind.CLEAR, null, null); }

    public static CommandEffect set(RobotExtension extension) {
        return new CommandEffect(Kind.SET, Objects.requireNonNull(extension, "extension"), null);
    }
    public static CommandEffect set(String extensionName) {
        return new CommandEffect(Kind.SET, null, Objects.requireNonNull(extensionName, "extensionName"));
    }
    public static CommandEffect whileRunning(RobotExtension extension) {
        return new CommandEffect(Kind.WHILE_RUNNING, Objects.requireNonNull(extension, "extension"), null);
    }
    public static CommandEffect whileRunning(String extensionName) {
        return new CommandEffect(Kind.WHILE_RUNNING, null, Objects.requireNonNull(extensionName, "extensionName"));
    }

    Kind kind() { return kind; }
    RobotExtension inlineExtension() { return inlineExtension; }
    String extensionName() { return extensionName; }
}
