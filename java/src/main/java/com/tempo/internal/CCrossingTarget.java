package com.tempo.internal;

import com.sun.jna.Structure;

/** target metadata indexed by the position of a crossing in its ordered list. */
@Structure.FieldOrder({"crossing_index", "target_x_m", "target_y_m", "heading_rad"})
public class CCrossingTarget extends Structure {
    public int crossing_index;
    public double target_x_m;
    public double target_y_m;
    /** NaN retains the heading the robot enters with. */
    public double heading_rad = Double.NaN;
}
