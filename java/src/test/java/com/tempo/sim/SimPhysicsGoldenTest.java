package com.tempo.sim;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;

import com.sun.jna.Pointer;
import com.tempo.internal.TempoNative;
import org.junit.jupiter.api.Test;

/**
 * pins the shared sim-physics session against the Rust golden trace
 * (sim_physics.rs, golden_trace_for_cross_binding_pins), so this binding steps the
 * core integrator rather than a local reimplementation. The same constants are
 * pinned in the Python and C++ suites, and all four are regenerated together by
 * `cargo run -p tempo-core --example golden_sim_trace`.
 */
class SimPhysicsGoldenTest {

    private static final double[][] GOLDEN = {
        {1.00165723505793025, 2.00186857896494041, 0.500514455242757283, 0.0186015685958026353},
        {1.00183309477598792, 2.00978226351195000, 0.500371451515066679, 0.0379864019616324156},
        {1.00831637420474785, 2.01270013248708191, 0.499300825671771309, 0.0593154145894334156},
    };

    private static final double[][] COMMANDS = {
        {1.0, 0.5, 0.25},
        {1.0, 0.5, 0.25},
        {2.0, -0.5, -0.25},
    };

    @Test
    void reportedTraceMatchesTheRustGolden() {
        Pointer sim = TempoNative.INSTANCE.tempo_sim_physics_new(
            1.0, 2.0, 0.5,
            0.02, 0.10, 6.0, 0.002, 0.001, 0.002, 42L);
        assertNotNull(sim);
        try {
            double[] out = new double[8];
            for (int i = 0; i < COMMANDS.length; i++) {
                assertEquals(1, TempoNative.INSTANCE.tempo_sim_physics_step(
                    sim, COMMANDS[i][0], COMMANDS[i][1], COMMANDS[i][2], out));
                assertEquals(GOLDEN[i][0], out[3], 1e-12, "reported x, step " + i);
                assertEquals(GOLDEN[i][1], out[4], 1e-12, "reported y, step " + i);
                assertEquals(GOLDEN[i][2], out[5], 1e-12, "reported heading, step " + i);
                assertEquals(GOLDEN[i][3], out[6], 1e-12, "t_s, step " + i);
            }
        } finally {
            TempoNative.INSTANCE.tempo_sim_physics_free(sim);
        }
    }

    @Test
    void invalidParametersReturnNull() {
        Pointer sim = TempoNative.INSTANCE.tempo_sim_physics_new(
            1.0, 2.0, 0.5,
            0.02, -1.0, 0.0, 0.0, 0.0, 0.0, 42L);
        assertEquals(null, sim, "a negative knob must be rejected");
    }
}
