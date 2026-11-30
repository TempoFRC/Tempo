package com.tempo.internal.sim;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;

import com.sun.jna.Pointer;
import com.tempo.internal.TempoNative;
import org.junit.jupiter.api.Test;

/**
 * holds {@link TempoSimulator}'s chassis step to the core's sim physics step: the field-frame
 * golden trace (sim_physics.rs, field_frame_golden_trace_for_binding_simulators) and a tick by
 * tick replay against a native session. The same trace is pinned in the Python and C++ suites.
 */
class TempoSimulatorChassisTest {

    /** true pose after steps 10, 20, 30, 40 and 50. */
    private static final double[][] FIELD_FRAME_GOLDEN = {
        {1.08723199816462213, 2.09788375462757859, 0.865676437651821673},
        {1.20723337788572360, 2.40254423070842638, 1.43396419197241887},
        {1.15400615602943368, 2.78374953172832829, 2.02967240622132827},
        {0.898561263951201172, 3.07778989265365510, 2.62909157618111333},
        {0.522281691299660178, 3.17770739131921687, 3.22901296938310800},
    };

    private static final double DT = 0.02;
    private static final double LAG_S = 0.10;
    private static final double CLAMP_MPS2 = 6.0;

    @Test
    void theChassisStepReplaysTheFieldFrameGolden() {
        TempoSimulator.Chassis chassis = new TempoSimulator.Chassis();
        double x = 1.0, y = 2.0, h = 0.5;
        for (int step = 1; step <= 50; step++) {
            chassis.step(2.0, 0.5, 3.0, h, DT, LAG_S, CLAMP_MPS2);
            x += chassis.vx * DT;
            y += chassis.vy * DT;
            h += chassis.omega * DT;
            if (step % 10 == 0) {
                double[] golden = FIELD_FRAME_GOLDEN[step / 10 - 1];
                assertEquals(golden[0], x, 1e-12, "x, step " + step);
                assertEquals(golden[1], y, 1e-12, "y, step " + step);
                assertEquals(golden[2], h, 1e-12, "heading, step " + step);
            }
        }
    }

    @Test
    void theChassisStepMatchesTheNativeSessionTickByTick() {
        Pointer sim = TempoNative.INSTANCE.tempo_sim_physics_new(
            1.0, 2.0, 0.5, DT, LAG_S, CLAMP_MPS2, 0.0, 0.0, 0.0, 42L);
        assertNotNull(sim);
        try {
            TempoSimulator.Chassis chassis = new TempoSimulator.Chassis();
            double x = 1.0, y = 2.0, h = 0.5;
            double[] out = new double[8];
            for (int tick = 0; tick < 250; tick++) {
                double t = tick * 0.37;
                double vx = 3.0 * Math.sin(t);
                double vy = 2.0 * Math.cos(1.3 * t);
                double omega = 4.0 * Math.sin(0.7 * t);
                if (tick == 100) {
                    vx = Double.NaN;
                    omega = Double.POSITIVE_INFINITY;
                }
                assertEquals(1, TempoNative.INSTANCE.tempo_sim_physics_step(sim, vx, vy, omega, out));
                chassis.step(vx, vy, omega, h, DT, LAG_S, CLAMP_MPS2);
                x += chassis.vx * DT;
                y += chassis.vy * DT;
                h += chassis.omega * DT;
                assertEquals(out[0], x, 1e-12, "x, tick " + tick);
                assertEquals(out[1], y, 1e-12, "y, tick " + tick);
                assertEquals(out[2], h, 1e-12, "heading, tick " + tick);
            }
        } finally {
            TempoNative.INSTANCE.tempo_sim_physics_free(sim);
        }
    }
}
