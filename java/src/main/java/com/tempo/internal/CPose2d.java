package com.tempo.internal;

import com.sun.jna.Structure;

import java.util.Arrays;
import java.util.List;

/**
 * JNA mirror of the Rust {@code CPose2d} struct. Three {@code f64} fields
 * for x, y, and heading.
 */
@Structure.FieldOrder({"x_m", "y_m", "heading_rad"})
public class CPose2d extends Structure {
    public double x_m;
    public double y_m;
    public double heading_rad;

    public CPose2d() {
        super();
    }

    public CPose2d(double x, double y, double heading) {
        super();
        this.x_m = x;
        this.y_m = y;
        this.heading_rad = heading;
    }

    @Override
    protected List<String> getFieldOrder() {
        return Arrays.asList("x_m", "y_m", "heading_rad");
    }

    public static class ByValue extends CPose2d implements Structure.ByValue {
        public ByValue() { super(); }
        public ByValue(double x, double y, double h) { super(x, y, h); }
    }
}
