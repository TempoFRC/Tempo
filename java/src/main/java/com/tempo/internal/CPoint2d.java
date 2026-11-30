package com.tempo.internal;

import com.sun.jna.Structure;

import java.util.Arrays;
import java.util.List;

/**
 * JNA mirror of the Rust {@code CPoint2d} struct. Two {@code f64} fields.
 */
@Structure.FieldOrder({"x_m", "y_m"})
public class CPoint2d extends Structure {
    public double x_m;
    public double y_m;

    public CPoint2d() {
        super();
    }

    public CPoint2d(double x, double y) {
        super();
        this.x_m = x;
        this.y_m = y;
    }

    /**
     * JNA reads whichever of the two declarations the subclass overrides, so this one
     * drives the layout and the annotation above records the same order for a reader.
     * FfiLayoutParityTest holds them identical.
     */
    @Override
    protected List<String> getFieldOrder() {
        return Arrays.asList("x_m", "y_m");
    }

    /**
     * needed when passed by value in a function parameter. JNA requires
     * {@link ByValue} and {@link ByReference} marker subclasses for structs
     * that need specific pass-by semantics.
     */
    public static class ByValue extends CPoint2d implements Structure.ByValue {
        public ByValue() { super(); }
        public ByValue(double x, double y) { super(x, y); }
    }
}
