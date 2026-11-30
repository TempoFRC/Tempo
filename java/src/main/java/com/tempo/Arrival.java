package com.tempo;

import java.util.Objects;

/**
 * Speed and wait behavior at a leg's target: {@code .arrival(Arrival.STOP)}.
 * Sticky: applies to the leg it follows and every leg after, until changed.
 * Composer defaults to {@link #THROUGH}: the full carry-speed cap of the
 * lower adjacent maximum velocity, subject to geometry and trajectory limits.
 *
 * <pre>{@code
 * .arrival(Arrival.THROUGH)                // default: full carry-speed cap
 * .arrival(Arrival.through(0.9))           // through, carrying 90%
 * .arrival(Arrival.STOP)                   // come to a full stop
 * .arrival(Arrival.pause(Seconds.of(1)))   // stop and hold before the next leg
 * }</pre>
 */
public final class Arrival {

    /**
     * The default: drive through the target with the full carry-speed cap.
     * The centripetal limit constrains cornering, and a corner that nearly
     * reverses direction, or where stopping is faster, stops.
     */
    public static final Arrival THROUGH = new Arrival(Junction.smooth(1.0));

    /** Come to a full stop at the target. */
    public static final Arrival STOP = new Arrival(Junction.STOP);

    private final Junction junction;

    private Arrival(Junction junction) {
        this.junction = junction;
    }

    /**
     * Drive through the target carrying {@code fraction} of the speed.
     *
     * @param fraction the share of the carry-speed cap to carry through the target, in (0, 1]
     * @return an Arrival that drives through the target
     */
    public static Arrival through(double fraction) {
        return new Arrival(Junction.smooth(fraction));
    }

    /**
     * stop at the target and hold for {@code duration} before the next leg starts.
     *
     * @param duration how long to hold at the target; non-negative
     * @return an Arrival that stops and holds
     */
    public static Arrival pause(edu.wpi.first.units.measure.Time duration) {
        Objects.requireNonNull(duration, "duration");
        return new Arrival(Junction.wait(duration.in(edu.wpi.first.units.Units.Seconds)));
    }

    Junction junction() {
        return junction;
    }
}
