package com.tempo.internal;

import com.sun.jna.Structure;

import java.util.Arrays;
import java.util.List;

/**
 * JNA mirror of the Rust {@code CFollowerGains} struct. PID gains for the
 * linear (xy) and angular (theta) axes.
 */
@Structure.FieldOrder({"kp_xy", "ki_xy", "kd_xy", "kp_theta", "ki_theta", "kd_theta"})
public class CFollowerGains extends Structure {
    public double kp_xy;
    public double ki_xy;
    public double kd_xy;
    public double kp_theta;
    public double ki_theta;
    public double kd_theta;

    public CFollowerGains() {
        super();
    }

    @Override
    protected List<String> getFieldOrder() {
        return Arrays.asList("kp_xy", "ki_xy", "kd_xy", "kp_theta", "ki_theta", "kd_theta");
    }
}
