package com.tempo.internal;

import com.tempo.Alliance;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;

/**
 * The alliance a route plans for: the {@code isRedAlliance} check given to
 * {@code Tempo.configure} when it had one, else the Driver Station. A helper thread building a
 * route reads the check the robot loop had as the build started.
 */
public final class LiveAlliance {
    private static volatile Supplier<Alliance> forTesting;
    private static volatile BooleanSupplier installed;

    private LiveAlliance() {}

    /** the alliance now; a test's source, when one is set, answers instead. */
    public static Alliance read() {
        Supplier<Alliance> source = forTesting;
        if (source != null) {
            return source.get();
        }
        BooleanSupplier isRedAlliance = check();
        if (isRedAlliance == null) {
            return Alliance.fromDriverStation();
        }
        return isRedAlliance.getAsBoolean() ? Alliance.RED : Alliance.BLUE;
    }

    /** the check this thread reads, or null for the Driver Station. */
    static BooleanSupplier check() {
        BuildInputs build = BuildInputs.active();
        return build != null ? build.isRedAlliance() : installed;
    }

    /** the check that goes with the config being installed; null reads the Driver Station. */
    public static void install(BooleanSupplier isRedAlliance) {
        installed = isRedAlliance;
    }

    /** answer from {@code source} in a test with no Driver Station; null clears it. */
    public static void sourceForTesting(Supplier<Alliance> source) {
        forTesting = source;
    }

    /** the source a test set, or the Driver Station. */
    public static Supplier<Alliance> sourceForTesting() {
        Supplier<Alliance> source = forTesting;
        return source != null ? source : Alliance::fromDriverStation;
    }
}
