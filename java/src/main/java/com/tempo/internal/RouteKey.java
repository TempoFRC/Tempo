package com.tempo.internal;

import com.sun.jna.Pointer;

/**
 * what a core runtime is built from, compared before a start adopts a runtime built ahead of
 * it: an authored route and the config it resolves under.
 */
public final class RouteKey {
    private final AuthoredRoute route;
    private final ConfigHandle config;

    private RouteKey(AuthoredRoute route, ConfigHandle config) {
        this.route = route;
        this.config = config;
    }

    /** an authored route under {@code config}. */
    public static RouteKey of(AuthoredRoute route, ConfigHandle config) {
        return new RouteKey(java.util.Objects.requireNonNull(route, "route"),
            java.util.Objects.requireNonNull(config, "config"));
    }

    /** the authored route this builds. */
    public AuthoredRoute route() {
        return route;
    }

    /** the config the authored route resolves under. */
    public ConfigHandle config() {
        return config;
    }

    /**
     * the serialized route this builds, without its planning mode; a pair that does not resolve
     * throws what building a runtime from it on {@code pack} throws.
     */
    public String text(Pointer pack) {
        return route.text(config, pack);
    }

    /**
     * whether {@link #sameRoute} can answer for {@code other} without serializing a route, which
     * on a roboRIO takes tens of milliseconds.
     */
    public boolean comparesNow(RouteKey other) {
        if (other == null) return true;
        if ((route == other.route
                || route.blob() != null && route.blob().equals(other.route.blob()))
                && config.sameRoute(other.config)) {
            return true;
        }
        return route.holdsText(config) && other.route.holdsText(other.config);
    }

    /**
     * whether {@code other} builds the route this does: the same authored route under a config
     * every route resolves the same under, else the same serialized route. The serialized form is
     * read once per route and config, so a config change the route never reads keeps a match.
     */
    public boolean sameRoute(RouteKey other, Pointer pack) {
        if (other == null) return false;
        if ((route == other.route
                || route.blob() != null && route.blob().equals(other.route.blob()))
                && config.sameRoute(other.config)) {
            return true;
        }
        return route.text(config, pack).equals(other.route.text(other.config, pack));
    }
}
