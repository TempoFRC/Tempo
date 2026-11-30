package com.tempo.internal;

import java.util.function.Consumer;

/** internal access to the route-command warm-up, which lives beside the classes it exercises. */
public final class WarmupAccess {
    private static volatile Consumer<double[]> routeCommands;

    private WarmupAccess() {}

    /** installed once by the warm-up class as it initializes. */
    public static void install(Consumer<double[]> warmRouteCommands) {
        routeCommands = warmRouteCommands;
    }

    // the part of the route-command warm-up that loads classes and links call sites without
    // building a route, installed with it.
    private static volatile Runnable prepare;

    /** installed once by the warm-up class as it initializes, beside {@link #install}. */
    public static void installPrepare(Runnable prepareRouteCommands) {
        prepare = prepareRouteCommands;
    }

    /** load the classes route commands use and link the call sites no route reaches. */
    public static void prepareRouteCommands() {
        if (prepare == null) {
            try {
                Class.forName("com.tempo.wpi.RouteWarmup");
            } catch (ClassNotFoundException missing) {
                return;
            }
        }
        Runnable current = prepare;
        if (current != null) current.run();
    }

    // how long a boot warm-up waits for the robot's first pre-planning loop: robot code that
    // runs none starts its routes no sooner.
    private static final long FIRST_LOOP_WAIT_NS = 5_000_000_000L;

    /**
     * on a boot warm-up, wait until {@code ticked} answers true, the robot is enabled, or 5 s
     * have passed; a warm-up robot code started goes on at once.
     */
    public static void awaitFirstLoop(java.util.function.BooleanSupplier ticked) {
        if (KEEP_GOING.get() == null) return;
        long start = System.nanoTime();
        while (!ticked.getAsBoolean() && !stopping()
                && System.nanoTime() - start < FIRST_LOOP_WAIT_NS) {
            try {
                Thread.sleep(20L);
            } catch (InterruptedException interrupted) {
                Thread.currentThread().interrupt();
                return;
            }
        }
    }

    /**
     * run throwaway route commands through initialize, execute and end on this thread, on a
     * route that starts at {@code spot[0], spot[1]} and hops by {@code spot[2], spot[3]}. They
     * command no hardware and publish nothing.
     */
    // on a warm-up thread that stops once the robot is enabled, what says it may keep going.
    private static final ThreadLocal<java.util.function.BooleanSupplier> KEEP_GOING =
        new ThreadLocal<>();

    /**
     * run {@code body} on this thread with {@code keepGoing} as what {@link #stopping()} reads;
     * null keeps going to the end.
     */
    public static void whileTrue(java.util.function.BooleanSupplier keepGoing, Runnable body) {
        java.util.function.BooleanSupplier outer = KEEP_GOING.get();
        KEEP_GOING.set(keepGoing);
        try {
            body.run();
        } finally {
            KEEP_GOING.set(outer);
        }
    }

    /**
     * whether the warm-up on this thread should stop before its next step: the boot warm-up stops
     * once the robot is enabled, so it never holds a lock or a core an auto needs.
     */
    public static boolean stopping() {
        java.util.function.BooleanSupplier keepGoing = KEEP_GOING.get();
        return keepGoing != null && !keepGoing.getAsBoolean();
    }

    public static void warmRouteCommands(double[] spot) {
        Consumer<double[]> current = routeCommands;
        if (current == null) {
            try {
                Class.forName("com.tempo.wpi.RouteWarmup");
            } catch (ClassNotFoundException missing) {
                throw new IllegalStateException("route warm-up unavailable", missing);
            }
            current = routeCommands;
        }
        current.accept(spot);
    }
}
