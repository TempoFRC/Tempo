package com.tempo;

/**
 * how a segment's path is shaped between its route nodes; set per segment with
 * {@link Composer#curve(CurveStyle)} (sticky, like {@link Control}).
 *
 * <ul>
 *   <li>{@link #SMOOTH}: Catmull-Rom curve through the route (the default).</li>
 *   <li>{@link #STRAIGHT}: straight chord lines through the route nodes (a
 *       polyline), for a direct, predictable path instead of a smoothed one.</li>
 * </ul>
 *
 * <p>this selects the spline style only; obstacle routing is unaffected (a straight
 * segment still bends around the route the pathfinder found, with straight pieces
 * instead of curved ones).
 */
public enum CurveStyle {
    /** Catmull-Rom curve through the route nodes. The default. */
    SMOOTH,
    /** straight chord lines through the route nodes. */
    STRAIGHT;

    /**
     * Native curve-mode code: 0 = Smooth, 1 = Straight.
     *
     * @return 0 for {@link #SMOOTH}, 1 for {@link #STRAIGHT}
     */
    public byte code() {
        return this == STRAIGHT ? (byte) 1 : (byte) 0;
    }
}
