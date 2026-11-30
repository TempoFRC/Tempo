package com.tempo.config;

/**
 * Starting wheel-to-carpet coefficients of friction for common treads.
 *
 * <p>Each value is a typical starting value for fresh tread on carpet. Grip drops as tread
 * wears and varies with the carpet and the robot's load, so lower the value for worn tread or
 * replace it with a measured {@code cof(...)}. {@link #SPIKE_GRIP} is a planning default.
 */
public enum WheelTread {
    /** SDS Spike Grip tread, the MK5 default, with a planning default of 1.6. */
    SPIKE_GRIP(1.6),
    /** VEX Grip V2 tread. */
    VEX_GRIP_V2(1.916),
    /** Black nitrile tread. */
    BLACK_NITRILE(1.542),
    /** Slick neoprene tread. */
    SLICK_NEOPRENE(0.978),
    /** Colson wheel. */
    COLSON(0.899);

    private final double cof;

    WheelTread(double cof) {
        this.cof = cof;
    }

    /**
     * Returns the starting coefficient of friction for this tread.
     *
     * @return the coefficient of friction
     */
    public double cof() {
        return cof;
    }
}
