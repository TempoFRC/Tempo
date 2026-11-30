package com.tempo.internal;

import com.sun.jna.Structure;
import java.util.Arrays;
import java.util.List;

/** JNA mirror of Rust {@code CRobotExtension}. */
@Structure.FieldOrder({ "front_m", "back_m", "left_m", "right_m" })
public class CRobotExtension extends Structure {
    public double front_m;
    public double back_m;
    public double left_m;
    public double right_m;

    @Override
    protected List<String> getFieldOrder() {
        return Arrays.asList("front_m", "back_m", "left_m", "right_m");
    }
}
