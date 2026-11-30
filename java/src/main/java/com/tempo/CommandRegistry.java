package com.tempo;

import com.tempo.internal.commands.Lifecycle;

import java.util.HashMap;
import java.util.IdentityHashMap;
import java.util.Map;
import java.util.Objects;

/**
 * binds commands to footprint effects. Keyed by command object identity, so attaching the same
 * team command instance to a segment/state lets build-time inference recover its effect. A
 * hook written as a {@link Runnable} or {@code BooleanSupplier} is keyed by that object.
 *
 * <p>Named-extension references are resolved lazily at {@link #effectFor} time, so {@code bind()}
 * before {@link ExtensionRegistry#define} works; the name is looked up when the effect is
 * needed, not at bind time.
 */
public final class CommandRegistry extends com.tempo.wpi.CommandResults.Registry {
    /** a command's effect with its extension resolved: null for CLEAR, none() for a dangling name. */
    public record ResolvedEffect(CommandEffect.Kind kind, RobotExtension ext) {}

    // Stores the raw effect (NONE entries excluded); resolution happens lazily in effectFor().
    // keyed by the command, or by the Runnable or BooleanSupplier a hook was written as.
    private final Map<Object, CommandEffect> byCommand = new IdentityHashMap<>();
    private final Map<String, Object> byId = new HashMap<>();
    private final ExtensionRegistry extensions;

    CommandRegistry(ExtensionRegistry extensions) {
        this.extensions = extensions;
    }

    public CommandRegistry bind(String id, Object command, CommandEffect effect) {
        Objects.requireNonNull(id, "id");
        Objects.requireNonNull(command, "command");
        Objects.requireNonNull(effect, "effect");
        byId.put(id, command);
        if (effect.kind() != CommandEffect.Kind.NONE) {
            byCommand.put(command, effect);
        }
        return this;
    }

    /**
     * bind {@code action}, a hook written as a {@link Runnable}, to {@code effect}. The same
     * object passed to a hook carries the effect: keep it in a field, since each evaluation of
     * a method reference such as {@code arm::deploy} makes a new object.
     */
    public CommandRegistry bind(String id, Runnable action, CommandEffect effect) {
        return bindNative(id, action, "action", effect);
    }

    /** bind {@code check}, a wait written as a {@link java.util.function.BooleanSupplier}. */
    public CommandRegistry bind(String id, java.util.function.BooleanSupplier check,
            CommandEffect effect) {
        return bindNative(id, check, "check", effect);
    }

    private CommandRegistry bindNative(String id, Object source, String what, CommandEffect effect) {
        Objects.requireNonNull(id, "id");
        Objects.requireNonNull(source, what);
        Objects.requireNonNull(effect, "effect");
        byId.put(id, source);
        if (effect.kind() != CommandEffect.Kind.NONE) {
            byCommand.put(source, effect);
        }
        return this;
    }

    /** the command registered under {@code id}, or null; null for a Runnable or check too. */
    @Override
    protected Object lookupCommand(String id) {
        Object value = byId.get(id);
        if (value instanceof Lifecycle command) return command.command();
        return com.tempo.internal.commands.Frameworks.accepts(value) ? value : null;
    }

    /**
     * the resolved effect of {@code command}, or null if it was never bound or bound with a NONE
     * effect. Named extensions are resolved against the registry now (lazy), so bind-before-define
     * is safe; a dangling name still resolves to {@link RobotExtension#none()}.
     */
    ResolvedEffect effectFor(Object value) {
        Lifecycle command = Lifecycle.from(value);
        if (command == null) return null;
        CommandEffect effect = byCommand.get(command);
        if (effect == null) effect = byCommand.get(command.source());
        if (effect == null) return null;
        RobotExtension ext;
        if (effect.kind() == CommandEffect.Kind.CLEAR) {
            ext = null;
        } else if (effect.inlineExtension() != null) {
            ext = effect.inlineExtension();
        } else {
            RobotExtension named = extensions.get(effect.extensionName());
            ext = named != null ? named : RobotExtension.none(); // dangling name = no footprint
        }
        return new ResolvedEffect(effect.kind(), ext);
    }

    void clear() { byCommand.clear(); byId.clear(); }
}
