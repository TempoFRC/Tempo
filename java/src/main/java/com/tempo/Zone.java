package com.tempo;

import java.util.Objects;

/**
 * a reference to a named region defined in the game pack (a zone, obstacle, or
 * avoid zone), looked up by its TOML {@code id}. Used with the Composer's
 * {@code stayWithin(...)} API:
 *
 * <pre>{@code
 * .stayWithin(Zone.named("neutralZone"))                             // stay inside the zone
 * .stayWithin(Region.near(Zone.named("hubBlue"), Meters.of(0.5)))    // stay within 0.5 m of it
 * }</pre>
 *
 * <p>the geometry is resolved from {@link Tempo#pack()} at composition time, so
 * {@link Tempo#configure} must have run first.
 */
public final class Zone {

    private final String id;

    private Zone(String id) {
        this.id = Objects.requireNonNull(id, "zone id is required");
    }

    /**
     * reference the pack element with the given {@code id}.
     *
     * <p>a blank id throws {@link TempoException}, matching {@link Terrain#named} and the
     * unknown-id throw from {@code stayWithin(...)}: one exception type for every way of
     * getting a pack id wrong.
     *
     * @param id the pack element's TOML {@code id}; not blank
     * @return a reference to the element
     */
    public static Zone named(String id) {
        Objects.requireNonNull(id, "zone id is required");
        if (id.isBlank()) {
            throw new TempoException("zone id must not be blank");
        }
        return new Zone(id);
    }

    /**
     * the element id this references.
     *
     * @return the element id
     */
    public String id() {
        return id;
    }
}
