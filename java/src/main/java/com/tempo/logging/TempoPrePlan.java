package com.tempo.logging;

/**
 * how the pre-planning of the auto warmed while disabled stands.
 *
 * @param auto the name of the auto
 * @param ready whether pre-planning has finished
 * @param plansReady the plans that have finished, including any that found no route
 * @param plansTotal the plans the warm-up asked for
 */
public record TempoPrePlan(String auto, boolean ready, int plansReady, int plansTotal) {}
