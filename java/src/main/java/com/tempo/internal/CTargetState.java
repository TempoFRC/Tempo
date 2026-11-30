package com.tempo.internal;

import com.sun.jna.Structure;

import java.util.Arrays;
import java.util.List;

/**
 * JNA mirror of the Rust {@code CTargetState} struct, the reference pose and
 * velocity a follower is tracking, written by
 * {@link TempoNative#tempo_replanner_target_state}. Six {@code f64} fields.
 */
@Structure.FieldOrder({"x_m", "y_m", "heading_rad", "vx_mps", "vy_mps", "arc_length_m"})
public class CTargetState extends Structure {
    public double x_m;
    public double y_m;
    public double heading_rad;
    public double vx_mps;
    public double vy_mps;
    public double arc_length_m;

    public CTargetState() {
        super();
    }

    @Override
    protected List<String> getFieldOrder() {
        return Arrays.asList("x_m", "y_m", "heading_rad", "vx_mps", "vy_mps", "arc_length_m");
    }
}
