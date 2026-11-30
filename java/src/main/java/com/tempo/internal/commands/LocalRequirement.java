package com.tempo.internal.commands;

/** A requirement used only by a private or scheduler-free Tempo run. */
public interface LocalRequirement {
    default String getName() { return "Drivetrain"; }
}
