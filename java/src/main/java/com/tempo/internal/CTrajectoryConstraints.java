package com.tempo.internal;

import com.sun.jna.Structure;

import java.util.Arrays;
import java.util.List;

/**
 * JNA mirror of the Rust {@code CTrajectoryConstraints} struct.
 */
@Structure.FieldOrder({
    "max_velocity_mps",
    "max_acceleration_mps2",
    "max_centripetal_mps2",
    "start_velocity_mps",
    "end_velocity_mps",
    "max_steer_rate_radps"
})
public class CTrajectoryConstraints extends Structure {
    public double max_velocity_mps;
    public double max_acceleration_mps2;
    public double max_centripetal_mps2;
    public double start_velocity_mps;
    public double end_velocity_mps;
    // Appended last to match the Rust struct's ABI-stable field order; 0 = disabled.
    public double max_steer_rate_radps;

    public CTrajectoryConstraints() {
        super();
    }

    @Override
    protected List<String> getFieldOrder() {
        return Arrays.asList(
            "max_velocity_mps",
            "max_acceleration_mps2",
            "max_centripetal_mps2",
            "start_velocity_mps",
            "end_velocity_mps",
            "max_steer_rate_radps"
        );
    }
}
