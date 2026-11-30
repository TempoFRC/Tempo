package com.tempo;

/**
 * The alliance a route is authored for or runs as. A route authored for
 * {@link #BLUE} or {@link #RED} mirrors when it runs as the other;
 * {@link #NEUTRAL} is the origin for coordinates that need no mirroring.
 * Planning avoids every obstacle in the pack, whichever alliance it is
 * declared for.
 */
public enum Alliance {
    /** the blue alliance. */
    BLUE((byte) 0),
    /** the red alliance. */
    RED((byte) 1),
    /** no alliance: nothing mirrors. */
    NEUTRAL((byte) 2);

    private final byte code;

    Alliance(byte code) {
        this.code = code;
    }

    /**
     * encoded value crossing the FFI boundary; matches the Rust discriminant.
     *
     * @return 0 for blue, 1 for red, 2 for neutral
     */
    public byte code() {
        return code;
    }

    /**
     * read the current alliance from WPILib's DriverStation.
     *
     * <p>returns {@link #BLUE} or {@link #RED} when the alliance is known.
     * returns {@link #BLUE} in all fallback situations: before DS connects,
     * in simulation without a DS, in unit tests without HAL, or any time
     * WPILib is unavailable. This matches PathPlanner's convention; blue
     * is the default frame of reference when no alliance signal is present.
     *
     * @return the Driver Station alliance, or {@link #BLUE} when it is not known
     */
    public static Alliance fromDriverStation() {
        return com.tempo.internal.AllianceSignal.read();
    }

    /**
     * whether this alliance is the opposite of {@code other}.
     *
     * @param other the alliance to compare with
     * @return true for blue against red or red against blue; false whenever either is neutral
     */
    public boolean isOppositeOf(Alliance other) {
        return (this == BLUE && other == RED) || (this == RED && other == BLUE);
    }
}
