package com.tempo.logging;

import com.tempo.TempoAuto;

/**
 * where the running auto stands.
 *
 * @param auto the name of the auto running
 * @param step which of the auto's routes runs, counting from 0 in the order they run
 * @param waypoint which leg of that route runs, counting from 0
 * @param phase what the leg is doing
 */
public record TempoState(String auto, int step, int waypoint, TempoAuto.Phase phase) {}
