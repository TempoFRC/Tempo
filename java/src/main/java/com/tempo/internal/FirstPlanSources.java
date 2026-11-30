package com.tempo.internal;

/**
 * The words every binding reports for what a route's first leg drove, by the core's
 * {@code tempo_auto_first_plan_source_v1} code. Each binding's table is checked against
 * {@code tests/fixtures/api/firstPlanSource.json}.
 */
public final class FirstPlanSources {
    private FirstPlanSources() {}

    private static final String[] LABELS = {
        null,
        "warm-adopted plan",
        "live plan (no warmed plan)",
        "live plan (start offset beyond tolerance)",
        "live plan (clearance check failed)",
        "live plan (heading beyond tolerance)",
        "live plan (warmed plan did not fit the robot's motion)",
    };

    /** the words for {@code code}; null for 0, not yet decided, and any unknown code. */
    public static String label(int code) {
        return code > 0 && code < LABELS.length ? LABELS[code] : null;
    }
}
