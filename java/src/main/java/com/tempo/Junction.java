package com.tempo;

/**
 * how the robot transitions between consecutive Composer segments.
 *
 * <p>three variants:
 * <ul>
 *   <li>{@link Smooth}: robot maintains velocity through the waypoint. Fast
 *       autos use this almost everywhere. The {@code velocityFraction}
 *       caps the carry speed: {@link #SMOOTH} requests 70%, while Composer's
 *       default {@link Arrival#THROUGH} requests 100%.</li>
 *   <li>{@link Stop}: robot decelerates to a full stop at the waypoint, then
 *       accelerates from rest into the next segment. Use when precise
 *       positioning matters (e.g., aligning to score before driving away).</li>
 *   <li>{@link Wait}: robot stops at the waypoint and waits for the
 *       specified duration before starting the next segment. Use when the
 *       robot needs to do something stationary between segments (e.g.,
 *       wait for a shot to fire).</li>
 * </ul>
 *
 * <h2>Examples</h2>
 * A route sets its junctions with {@link Composer#arrival(Arrival)}:
 * <pre>{@code
 * .arrival(Arrival.THROUGH)                   // Junction.smooth(1.0)
 * .arrival(Arrival.through(0.5))              // Junction.smooth(0.5): 50% blend velocity
 * .arrival(Arrival.STOP)                      // Junction.STOP: come to rest at waypoint
 * .arrival(Arrival.pause(Seconds.of(1.5)))    // Junction.wait(1.5): stop, wait 1.5s, continue
 * }</pre>
 */
public sealed interface Junction permits Junction.Smooth, Junction.Stop, Junction.Wait {

    /**
     * smooth transition through a waypoint. The robot's velocity at the
     * end of segment N equals its velocity at the start of segment N+1,
     * capped by {@code velocityFraction * min(N.maxV, N+1.maxV)}.
     *
     * <p>Geometry and trajectory limits can lower the actual carry speed.
     * Explicit fractions below 1 add a cap; Composer defaults to 1.
     *
     * @param velocityFraction the carry-speed cap, as a fraction of the lower adjacent maximum
     *     velocity, in (0, 1]
     */
    record Smooth(double velocityFraction) implements Junction {
        /**
         * checks the fraction.
         *
         * @param velocityFraction the carry-speed cap, as a fraction of the lower adjacent maximum
         *     velocity, in (0, 1]
         */
        public Smooth {
            if (!(velocityFraction > 0.0 && velocityFraction <= 1.0)) {
                throw new IllegalArgumentException(
                    "velocityFraction must be in (0, 1]; got " + velocityFraction);
            }
        }
    }

    /**
     * Robot decelerates to rest at the waypoint, then accelerates from
     * rest into the next segment. Trajectory N has end velocity 0;
     * trajectory N+1 has start velocity 0.
     */
    record Stop() implements Junction {}

    /**
     * Robot stops at the waypoint and waits for {@code durationS} seconds
     * before starting the next segment. During the wait the chassis speeds
     * are zero, turning included, so an aim does not turn the robot until the
     * next segment starts.
     *
     * @param durationS how long to wait at the waypoint, in seconds; non-negative
     */
    record Wait(double durationS) implements Junction {
        /**
         * checks the duration.
         *
         * @param durationS how long to wait at the waypoint, in seconds; non-negative
         */
        public Wait {
            if (!(durationS >= 0.0)) {
                throw new IllegalArgumentException(
                    "durationS must be non-negative; got " + durationS);
            }
        }
    }

    // constants & factories

    /** Explicit smooth junction with a 70% carry-speed cap. */
    Junction SMOOTH = new Smooth(0.7);

    /** Robot stops at the waypoint. */
    Junction STOP = new Stop();

    /**
     * Custom-velocity smooth junction.
     *
     * @param velocityFraction the carry-speed cap, as a fraction of the lower adjacent maximum
     *     velocity, in (0, 1]
     * @return the smooth junction
     */
    static Junction smooth(double velocityFraction) {
        return new Smooth(velocityFraction);
    }

    /**
     * stop and wait at the waypoint for the given seconds.
     *
     * @param durationS how long to wait at the waypoint, in seconds; non-negative
     * @return the wait junction
     */
    static Junction wait(double durationS) {
        return new Wait(durationS);
    }
}
