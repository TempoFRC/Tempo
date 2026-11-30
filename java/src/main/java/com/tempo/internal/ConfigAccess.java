package com.tempo.internal;

import com.tempo.ReplanSettings;
import com.tempo.config.ReplanningConfigs;
import com.tempo.config.TempoConfig;

import java.util.function.UnaryOperator;

/**
 * internal access to the copies the runtime holds. It keeps the resolved, unchanging copy of a
 * {@link TempoConfig} and its own copy of a leg's {@link ReplanningConfigs}, so a later change to
 * what a team wrote reaches a route only through the next {@code Tempo.configure(...)} or
 * {@code Composer.replanning(...)}.
 */
public final class ConfigAccess {
    private static volatile UnaryOperator<TempoConfig> frozen;
    private static volatile UnaryOperator<TempoConfig> reread;
    private static volatile Replanning replanning;

    /** what the runtime asks of a {@link ReplanningConfigs}. */
    public interface Replanning {
        /** a copy that later changes to {@code config} do not reach. */
        ReplanningConfigs copy(ReplanningConfigs config);

        /** the settings {@code config} holds, without reading a supplier. */
        ReplanSettings seed(ReplanningConfigs config);

        /** {@code config} as a route being built holds it, with its suppliers answered. */
        ReplanningConfigs readForRoute(ReplanningConfigs config);

        /** read {@code config}'s suppliers on the robot loop for a freeze on a helper. */
        void readOnLoop(ReplanningConfigs config);

        /** whether {@code config} holds a supplier. */
        boolean hasSuppliers(ReplanningConfigs config);
    }

    private ConfigAccess() {}

    /** installed once by {@link TempoConfig} as it initializes. */
    public static void install(UnaryOperator<TempoConfig> frozenOf,
            UnaryOperator<TempoConfig> rereadOf) {
        frozen = frozenOf;
        reread = rereadOf;
    }

    /** installed once by {@link ReplanningConfigs} as it initializes. */
    public static void installReplanning(Replanning access) {
        replanning = access;
    }

    /**
     * the resolved copy of {@code config}: the same object until {@code config} changes, and
     * {@code config} itself when it is already such a copy.
     *
     * @throws RuntimeException the refusal of a config that cannot be resolved
     */
    public static TempoConfig frozen(TempoConfig config) {
        return frozen.apply(config);
    }

    /**
     * the resolved copy {@code Tempo.configure(...)} installs: {@link #frozen}, except that a
     * config with live values reads its suppliers again, so one configured a second time starts
     * from what they answer now.
     *
     * @throws RuntimeException the refusal of a config that cannot be resolved
     */
    public static TempoConfig reread(TempoConfig config) {
        return reread.apply(config);
    }

    /** a copy of {@code config} that later changes to it do not reach. */
    public static ReplanningConfigs copyOf(ReplanningConfigs config) {
        return replanning.copy(config);
    }

    /**
     * the settings {@code config} holds without reading a supplier, which a route reads when it
     * is built.
     */
    public static ReplanSettings seedOf(ReplanningConfigs config) {
        return replanning.seed(config);
    }

    /**
     * {@code config} as a route being built holds it: each supplier replaced by its answer, and
     * a setting whose supplier failed left to the robot's config. On the robot loop this reads
     * the suppliers. On a helper thread it takes what the loop read ahead of the freeze.
     */
    public static ReplanningConfigs readForRoute(ReplanningConfigs config) {
        return replanning.readForRoute(config);
    }

    /** read {@code config}'s suppliers on the robot loop, ahead of a freeze on a helper. */
    public static void readOnLoop(ReplanningConfigs config) {
        replanning.readOnLoop(config);
    }

    /** whether {@code config} holds a supplier. */
    public static boolean hasSuppliers(ReplanningConfigs config) {
        return replanning.hasSuppliers(config);
    }
}
