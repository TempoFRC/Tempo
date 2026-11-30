package com.tempo.internal;

import com.sun.jna.Structure;

import java.util.Arrays;
import java.util.List;

/**
 * JNA mirror of the Rust {@code CCrossing} struct: one ordered terrain
 * crossing ({@code terrain_index} resolved via
 * {@link TempoNative#tempo_pack_terrain_index_by_id}, {@code allowance_m} encodes
 * twice the crossing depth in meters; 0 = minimal clip).
 */
@Structure.FieldOrder({"terrain_index", "allowance_m"})
public class CCrossing extends Structure {
    public int terrain_index;
    public double allowance_m;

    public CCrossing() {
        super();
    }

    /**
     * JNA reads whichever of the two declarations the subclass overrides, so this one
     * drives the layout and the annotation above records the same order for a reader.
     * FfiLayoutParityTest holds them identical.
     */
    @Override
    protected List<String> getFieldOrder() {
        return Arrays.asList("terrain_index", "allowance_m");
    }

    public static class ByReference extends CCrossing implements Structure.ByReference {}
}
