package com.tempo.internal;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Set;
import java.util.WeakHashMap;

/**
 * the routes whose legs hold replanning suppliers. Team suppliers run only on the robot loop, so
 * before a loop hands a freeze to a helper thread it reads the suppliers of every route not yet
 * frozen, and the freeze takes those answers.
 */
public final class LegSuppliers {

    /** one route's legs. */
    public interface Legs {
        /** whether the route is frozen, so it holds the values it read. */
        boolean frozen();

        /** read each of the route's replanning suppliers once, on the calling loop. */
        void readOnLoop();
    }

    // held weakly: a route nothing else reaches is never read again.
    private static final Set<Legs> ROUTES = Collections.newSetFromMap(new WeakHashMap<>());

    private LegSuppliers() {}

    /** {@code route} holds a replanning supplier. */
    public static void track(Legs route) {
        synchronized (ROUTES) {
            ROUTES.add(route);
        }
    }

    /** on the robot loop, ahead of a freeze on a helper thread: read every unfrozen route's. */
    public static void readOnLoop() {
        List<Legs> routes;
        synchronized (ROUTES) {
            if (ROUTES.isEmpty()) {
                return;
            }
            routes = new ArrayList<>(ROUTES);
        }
        for (Legs route : routes) {
            if (!route.frozen()) {
                route.readOnLoop();
            }
        }
    }
}
