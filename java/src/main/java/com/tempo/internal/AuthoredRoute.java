package com.tempo.internal;

import com.sun.jna.Pointer;

import java.lang.ref.Reference;
import java.lang.ref.WeakReference;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.List;

/**
 * a route as authored, as the core holds it ({@code tempo_route_new_v1},
 * {@code tempo.authored-route/v1}): independent of the robot's configuration, the game pack and
 * the alliance, with each leg's speed level kept as a level. A frozen route writes it once, on
 * its first runtime build, and every later runtime of the route shares it; a runtime is built
 * from it and a {@link ConfigHandle} with {@code tempo_auto_new_v2}. Runtimes built from it keep
 * what they need, so the handle is released once nothing in Java holds it.
 */
public final class AuthoredRoute {

    private static final int CACHED_TEXTS = 4;

    private final Pointer pointer;
    private final String blob;
    // the serialized route this resolves to under each config last asked about, newest first.
    private final List<Resolved> resolved = new ArrayList<>();
    // the builds whose passed-on-arrival lines were asked for, by config and planning mode.
    private final List<Resolved> said = new ArrayList<>();

    private record Resolved(WeakReference<ConfigHandle> config, String text) {}

    private AuthoredRoute(Pointer pointer, String blob) {
        this.pointer = pointer;
        this.blob = blob;
        ConfigHandle.CLEANER.register(this, new Free(pointer));
    }

    private record Free(Pointer pointer) implements Runnable {
        @Override public void run() {
            TempoNative.INSTANCE.tempo_route_free_v1(pointer);
        }
    }

    /**
     * the core's reading of an authored route.
     *
     * @throws com.tempo.TempoException where the core refuses it, a Tempo bug
     */
    public static AuthoredRoute read(String blob) {
        byte[] bytes = blob.getBytes(StandardCharsets.UTF_8);
        Pointer pointer = TempoNative.INSTANCE.tempo_route_new_v1(bytes, bytes.length);
        if (pointer == null) {
            throw coreRejected(TempoNative.INSTANCE.tempo_last_error());
        }
        return new AuthoredRoute(pointer, blob);
    }

    /**
     * the drive a Setlist runs from {@code start}, the robot's pose in {@code next}'s frame, to
     * {@code next}'s start, built under {@code config}: one leg at the config's Speed.FULL
     * limits, arriving on the start heading unless {@code freeHeading} names none and the
     * drivetrain is differential ({@code tempo_route_connector_v1}). {@code leg} receives the
     * leg's target, limits and headings. Null where {@code pack} is not null and the start is
     * more than {@code radiusM} off the field, which the {@code connector} authoring query
     * refuses with its text. A config whose route settings the core refuses still makes the
     * drive, from the speed levels it resolves; a runtime built from the drive refuses.
     *
     * @throws RuntimeException of the type the core's refusal selects ({@link #problem})
     */
    public static AuthoredRoute connector(AuthoredRoute next, ConfigHandle config, Pointer pack,
            double radiusM, CorePose start, boolean freeHeading, double[] leg) {
        if (config.pointer() == null) {
            throw coreRejected(config.coreRefusal());
        }
        byte[] code = new byte[1];
        Pointer pointer;
        try {
            pointer = TempoNative.INSTANCE.tempo_route_connector_v1(next.pointer,
                config.pointer(), pack, new double[] {start.xM(), start.yM(), start.headingRad()},
                radiusM, (byte) (freeHeading ? 1 : 0), leg, code);
        } finally {
            Reference.reachabilityFence(next);
            Reference.reachabilityFence(config);
        }
        if (pointer == null) {
            // read on this thread, before anything else can overwrite it
            String why = TempoNative.INSTANCE.tempo_last_error();
            if (code[0] == START_OFF_FIELD) return null;
            throw problem(code[0], why);
        }
        return new AuthoredRoute(pointer, null);
    }

    // tempo_route_connector_v1's problem code for a start off the field
    private static final byte START_OFF_FIELD = 7;

    /** the native handle. */
    public Pointer pointer() {
        return pointer;
    }

    /** the blob the handle was read from; null for a connecting drive the core made. */
    public String blob() {
        return blob;
    }

    /** keep this route reachable until a native call on its handle has returned. */
    public void reachable() {
        Reference.reachabilityFence(this);
    }

    /**
     * the serialized route ({@code tempo.sequencing-route/v1}) this resolves to under
     * {@code config}, with no planning mode, read once per config. A pair that does not resolve
     * throws what building a runtime from it on {@code pack} throws.
     */
    public String text(ConfigHandle config, Pointer pack) {
        synchronized (resolved) {
            for (Resolved entry : resolved) {
                if (entry.config.get() == config) return entry.text;
            }
        }
        String text = resolve(config, pack);
        synchronized (resolved) {
            resolved.removeIf(entry -> entry.config.get() == null);
            resolved.add(0, new Resolved(new WeakReference<>(config), text));
            if (resolved.size() > CACHED_TEXTS) resolved.remove(resolved.size() - 1);
        }
        return text;
    }

    /** whether {@link #text} has this route's text under {@code config} kept. */
    public boolean holdsText(ConfigHandle config) {
        synchronized (resolved) {
            for (Resolved entry : resolved) {
                if (entry.config.get() == config) return true;
            }
        }
        return false;
    }

    private String resolve(ConfigHandle config, Pointer pack) {
        if (config.coreRefusal() != null || config.pointer() == null) {
            throw coreRejected(config.coreRefusal());
        }
        try {
            byte[] buffer = new byte[4096];
            int length = TempoNative.INSTANCE.tempo_route_json_v1(
                pointer, config.pointer(), buffer, buffer.length);
            if (length > buffer.length) {
                buffer = new byte[length];
                length = TempoNative.INSTANCE.tempo_route_json_v1(
                    pointer, config.pointer(), buffer, buffer.length);
            }
            if (length < 0) {
                // the pair does not resolve: a runtime built from it says why, and of which type
                String reason = TempoNative.INSTANCE.tempo_last_error();
                byte[] code = new byte[1];
                Pointer runtime = TempoNative.INSTANCE.tempo_auto_new_v2(pack, config.pointer(),
                    pointer, (byte) 0, (byte) 0, Double.NaN, code);
                if (runtime != null) {
                    TempoNative.INSTANCE.tempo_auto_free(runtime);
                    throw coreRejected(reason);
                }
                throw problem(code[0], TempoNative.INSTANCE.tempo_last_error());
            }
            return new String(buffer, 0, length, StandardCharsets.UTF_8);
        } finally {
            Reference.reachabilityFence(this);
            Reference.reachabilityFence(config);
        }
    }

    /**
     * whether a build of this route under {@code config} with planning key {@code planning} is the
     * first to ask for its passed-on-arrival lines, remembering that it has.
     */
    public boolean firstToSay(ConfigHandle config, String planning) {
        synchronized (said) {
            for (Resolved entry : said) {
                if (entry.config.get() == config && entry.text.equals(planning)) return false;
            }
            said.removeIf(entry -> entry.config.get() == null);
            said.add(new Resolved(new WeakReference<>(config), planning));
            return true;
        }
    }

    /**
     * what {@code tempo_auto_new_v2} reports: {@code code} 0 is a route the core rejects, else
     * the authoring refusal's type ({@code authoringRefusals.json}) with the core's text.
     */
    public static RuntimeException problem(int code, String why) {
        String message = why == null ? "" : why;
        return switch (code) {
            // missing_start, empty_route, missing_track_width, state
            case 1, 2, 3, 4 -> new IllegalStateException(message);
            case 5 -> new IllegalArgumentException(message);
            case 6 -> new com.tempo.TempoException(message);
            default -> coreRejected(message);
        };
    }

    /** the core refusing a route a binding wrote, which no team input explains. */
    public static com.tempo.TempoException coreRejected(String reason) {
        return new com.tempo.TempoException(
            "the Tempo core rejected this route: "
                + (reason == null || reason.isEmpty() ? "no reason given" : reason)
                + "; this is a Tempo bug, please report the route and the log");
    }
}
