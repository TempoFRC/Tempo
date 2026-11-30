package com.tempo.internal;

import com.sun.jna.Structure;

import java.util.Arrays;
import java.util.List;

/**
 * JNA mirror of the Rust {@code CRotationKeyframe} struct. Three {@code f64}
 * fields (24 bytes), one keyframe of a baked heading profile.
 *
 * <p>{@code max_turn_rate_rad_s} is {@code NaN} when there is no angular-velocity
 * cap reaching this keyframe.
 *
 * <p>Arrays of these are marshalled the same way the rest of this package handles
 * variable-length native arrays (see {@code Replanner}'s {@code extra_rects}
 * marshalling): a contiguous {@link com.sun.jna.Memory} block written with
 * {@code setDouble} at 24-byte strides, with the pointer handed to
 * {@code CReplannerConfig.rotation_keyframes_ptr}.
 */
@Structure.FieldOrder({"at_fraction", "angle_rad", "max_turn_rate_rad_s"})
public class CRotationKeyframe extends Structure {
    /** Path fraction in [0, 1] where {@link #angle_rad} applies. */
    public double at_fraction;
    /** Commanded field-frame heading (radians). */
    public double angle_rad;
    /** Angular-velocity cap (rad/s) reaching this keyframe; {@code NaN} = no cap. */
    public double max_turn_rate_rad_s;

    /** size in bytes of one keyframe on the wire (3 x f64). */
    public static final long SIZE = 24L;

    public CRotationKeyframe() {
        super();
    }

    public CRotationKeyframe(double atFraction, double angleRad, double maxTurnRateRadS) {
        super();
        this.at_fraction = atFraction;
        this.angle_rad = angleRad;
        this.max_turn_rate_rad_s = maxTurnRateRadS;
    }

    @Override
    protected List<String> getFieldOrder() {
        return Arrays.asList("at_fraction", "angle_rad", "max_turn_rate_rad_s");
    }

    /** By-value marker for pass-by-value semantics / contiguous struct arrays. */
    public static class ByValue extends CRotationKeyframe implements Structure.ByValue {
        public ByValue() { super(); }
        public ByValue(double atFraction, double angleRad, double maxTurnRateRadS) {
            super(atFraction, angleRad, maxTurnRateRadS);
        }
    }
}
