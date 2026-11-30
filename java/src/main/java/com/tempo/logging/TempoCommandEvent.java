package com.tempo.logging;

/**
 * a command the route started: a {@code runBefore}, {@code run}, {@code runAfter} or
 * {@code runOnFailure} command.
 *
 * @param name the command's name
 * @param leg the leg it started on, counting from 0
 */
public record TempoCommandEvent(String name, int leg) {}
