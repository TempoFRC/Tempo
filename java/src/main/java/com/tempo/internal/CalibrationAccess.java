package com.tempo.internal;

import com.tempo.Auto;
import com.tempo.internal.commands.Lifecycle;
import java.util.function.Function;
import java.util.function.Supplier;

/**
 * what the auto registry compares two calibration autos under one name by; installed by
 * {@code com.tempo.TempoCalibration}, which lives outside this package.
 */
public final class CalibrationAccess {
    private static volatile Function<Auto, String> fingerprints = auto -> null;
    private static volatile Function<Auto, Supplier<Lifecycle>> runs = auto -> null;

    private CalibrationAccess() {}

    /** install the fingerprint of a calibration auto, null for any other auto. */
    public static void install(Function<Auto, String> fingerprint) {
        fingerprints = fingerprint;
    }

    /** install what makes a chooser option's command for a calibration auto. */
    public static void installRuns(Function<Auto, Supplier<Lifecycle>> run) {
        runs = run;
    }

    /**
     * what makes a command of its own that runs {@code auto}, holding the drivetrain bound as
     * it is made and throwing where a run could not start; null for an auto that is not a
     * calibration auto.
     */
    public static Supplier<Lifecycle> run(Auto auto) {
        return runs.apply(auto);
    }

    /**
     * {@code auto}'s routines and options as a string two calibration autos share exactly when
     * they run the same; null for an auto that is not a calibration auto.
     */
    public static String fingerprint(Auto auto) {
        return fingerprints.apply(auto);
    }
}
