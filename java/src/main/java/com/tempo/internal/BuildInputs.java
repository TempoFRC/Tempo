package com.tempo.internal;

import com.tempo.GamePack;
import com.tempo.Tempo;
import com.tempo.config.TempoConfig;
import java.util.IdentityHashMap;
import java.util.Map;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;

/**
 * The config, game pack and alliance check captured on the robot loop when a route build
 * starts. While the helper thread executes {@link #run}, {@code Tempo.config()},
 * {@code Tempo.pack()}, {@code Tempo.isReady()} and {@link LiveAlliance#read()} use these
 * captured inputs. Route serialization, frame resolution and native runtime construction
 * therefore use the same configuration. The pack remains open until the build releases it. If
 * Tempo replaces the pack during a build, {@link #retire} closes it after the last build
 * releases it, and so does an explicit {@code GamePack.close()} ({@link #closing}). All three
 * inputs are null if Tempo was not configured; the check is also null on a robot that reads
 * the Driver Station.
 */
public final class BuildInputs {
    private static final ThreadLocal<BuildInputs> ACTIVE = new ThreadLocal<>();
    // how many builds hold each pack, and the packs replaced or closed while one did; guarded
    // by HELD.
    private static final Map<GamePack, int[]> HELD = new IdentityHashMap<>();
    private static final Map<GamePack, Boolean> RETIRED = new IdentityHashMap<>();

    private final TempoConfig config;
    private final GamePack pack;
    private final BooleanSupplier isRedAlliance;
    private final AtomicBoolean released = new AtomicBoolean();

    private BuildInputs(TempoConfig config, GamePack pack, BooleanSupplier isRedAlliance) {
        this.config = config;
        this.pack = pack;
        this.isRedAlliance = isRedAlliance;
    }

    /**
     * Capture the config, pack and alliance check on the robot loop, keeping the pack open for
     * the build. Team commands not read yet are read within the loop's budget.
     */
    public static BuildInputs capture() {
        com.tempo.internal.commands.Lifecycle.readNewInputsOnLoop();
        synchronized (HELD) {
            if (!Tempo.isReady()) {
                return new BuildInputs(null, null, null);
            }
            GamePack pack = Tempo.pack();
            HELD.computeIfAbsent(pack, held -> new int[1])[0]++;
            return new BuildInputs(Tempo.config(), pack, LiveAlliance.check());
        }
    }

    /**
     * the same config, pack and check, held again for a second build of the same work. Only while
     * these inputs still hold their pack: once they are released the pack may be closed or
     * closing, and a lease taken then would revive it.
     *
     * @throws IllegalStateException when these inputs have been released
     */
    public BuildInputs again() {
        synchronized (HELD) {
            if (released.get()) {
                throw new IllegalStateException(
                    "[Tempo] build inputs were released; the pack may be closed, so a second "
                        + "build cannot hold it");
            }
            if (pack != null) {
                HELD.get(pack)[0]++;
            }
            return new BuildInputs(config, pack, isRedAlliance);
        }
    }

    /**
     * these inputs with {@code next} in place of their config, held separately: what a helper
     * reads to prepare a config before the loop installs it.
     *
     * @throws IllegalStateException when these inputs have been released
     */
    public BuildInputs under(TempoConfig next) {
        synchronized (HELD) {
            if (released.get()) {
                throw new IllegalStateException(
                    "[Tempo] build inputs were released; the pack may be closed, so a second "
                        + "build cannot hold it");
            }
            if (pack != null) {
                HELD.get(pack)[0]++;
            }
            return new BuildInputs(next, pack, isRedAlliance);
        }
    }

    /** the inputs of the build running on this thread, or null outside one. */
    public static BuildInputs active() {
        return ACTIVE.get();
    }

    /** the config the build reads, or null where Tempo was not configured. */
    public TempoConfig config() {
        return config;
    }

    /** the pack the build reads, or null where Tempo was not configured. */
    public GamePack pack() {
        return pack;
    }

    /** the alliance check the build reads, or null to read the Driver Station. */
    public BooleanSupplier isRedAlliance() {
        return isRedAlliance;
    }

    /** run {@code work} in these inputs on this thread, then let the pack go. */
    public <T> T run(Supplier<T> work) {
        BuildInputs outer = ACTIVE.get();
        ACTIVE.set(this);
        try {
            return work.get();
        } finally {
            if (outer == null) {
                ACTIVE.remove();
            } else {
                ACTIVE.set(outer);
            }
            release();
        }
    }

    /**
     * let the pack go without running a build: one that never runs. Closes a pack Tempo
     * replaced once no build holds it. A second call does nothing.
     */
    public void release() {
        if (pack == null) {
            return;
        }
        boolean close;
        synchronized (HELD) {
            if (!released.compareAndSet(false, true)) {
                return;
            }
            int[] count = HELD.get(pack);
            if (--count[0] > 0) {
                return;
            }
            HELD.remove(pack);
            close = RETIRED.remove(pack) != null;
        }
        if (close) {
            pack.close();
        }
    }

    /**
     * the native handle to free as {@code pack} closes, taken from it by {@code take}, or null
     * where a build holds the pack. A held pack is closed by the last build to let it go: its
     * helper thread can be inside a native call on the pack, and freeing it there writes into
     * freed memory.
     */
    public static <T> T closing(GamePack pack, Supplier<T> take) {
        synchronized (HELD) {
            if (HELD.containsKey(pack)) {
                RETIRED.put(pack, Boolean.TRUE);
                return null;
            }
            return take.get();
        }
    }

    /**
     * Close a pack that Tempo has replaced. If a build still holds it, defer closure until
     * the last build releases it.
     */
    public static void retire(GamePack pack) {
        pack.close();
    }
}
