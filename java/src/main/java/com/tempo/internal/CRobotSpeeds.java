package com.tempo.internal;

import com.sun.jna.Structure;

import java.util.Arrays;
import java.util.List;

/**
 * JNA mirror of the Rust {@code CChassisSpeeds} struct. Commanded velocity
 * in the robot frame; returned by {@code tempo_replanner_tick} by value.
 *
 * <p>the Java and Rust names differ: the C ABI binds by layout rather than by
 * name, and the Rust side is hash-pinned, so only the Java half tracks
 * {@link CoreSpeeds} out of WPILib's ChassisSpeeds namespace.
 */
@Structure.FieldOrder({"vx_mps", "vy_mps", "omega_rad_ps"})
public class CRobotSpeeds extends Structure {
    public double vx_mps;
    public double vy_mps;
    public double omega_rad_ps;

    public CRobotSpeeds() {
        super();
    }

    @Override
    protected List<String> getFieldOrder() {
        return Arrays.asList("vx_mps", "vy_mps", "omega_rad_ps");
    }

    public static class ByValue extends CRobotSpeeds implements Structure.ByValue {
        public ByValue() { super(); }
    }
}
