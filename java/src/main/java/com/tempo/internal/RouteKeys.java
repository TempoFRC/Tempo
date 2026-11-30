package com.tempo.internal;

import java.util.function.Supplier;

/**
 * where a frozen route's {@link RouteKey} under the active config is read. {@link #get} makes
 * what the key needs, which can serialize the route; a robot loop about to start a run asks
 * {@link #ifMade} instead.
 */
public interface RouteKeys extends Supplier<RouteKey> {
    /** whether the route has a key at all: false for one a run writes as it starts. */
    boolean keyed();

    /** the key under the active config where it is made already, else null. Writes nothing. */
    RouteKey ifMade();
}
