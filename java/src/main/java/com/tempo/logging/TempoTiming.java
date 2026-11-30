package com.tempo.logging;

/**
 * what one loop of a route cost.
 *
 * @param coreTickSeconds the native tick, seconds
 * @param routeTickSeconds the route command's whole loop, the native tick included, seconds
 * @param plansQueued planning jobs not yet finished
 * @param heldForPlanSeconds how long the current leg has held at rest for its plan, seconds
 * @param droppedEvents logging events this run dropped because more arrived in one loop than
 *     the core's queue holds (64)
 */
public record TempoTiming(
        double coreTickSeconds, double routeTickSeconds, int plansQueued,
        double heldForPlanSeconds, long droppedEvents) {}
