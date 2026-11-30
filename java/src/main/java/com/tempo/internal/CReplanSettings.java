package com.tempo.internal;

import com.sun.jna.Structure;

import java.util.Arrays;
import java.util.List;

/**
 * JNA mirror of the Rust {@code CReplanSettings} struct.
 *
 * <h2>The {@code enabled} field is {@code byte}, not {@code boolean}</h2>
 * Rust's {@code bool} is 1 byte. JNA's default {@code boolean} marshaling is
 * 4 bytes (to match Windows' {@code BOOL} which is an int). Mixing them
 * corrupts the struct layout. The field is declared {@code byte} here;
 * the higher-level Java API ({@link com.tempo.ReplanSettings}) exposes
 * a {@code boolean} and does the conversion.
 */
@Structure.FieldOrder({
    "enabled",
    "tracking_error_threshold_m",
    "min_interval_s",
    "blend_duration_s",
    "async_replan",
    "mode"
})
public class CReplanSettings extends Structure {
    /** 0 = false, 1 = true. */
    public byte enabled;
    public double tracking_error_threshold_m;
    public double min_interval_s;
    public double blend_duration_s;
    /** 0 = false, 1 = true. Background-thread replans (wait-free control tick). */
    public byte async_replan;
    /** {@link com.tempo.ReplanMode#code()}: 0 = rejoin the planned path, 1 = a new path. */
    public byte mode;

    public CReplanSettings() {
        super();
    }

    @Override
    protected List<String> getFieldOrder() {
        return Arrays.asList(
            "enabled",
            "tracking_error_threshold_m",
            "min_interval_s",
            "blend_duration_s",
            "async_replan",
            "mode"
        );
    }
}
