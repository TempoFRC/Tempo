package com.tempo;

/**
 * Setup for a test's child JVM before it touches WPILib. On WPILib 2026 a child
 * without the WPILib natives gets a catchable error, so nothing is needed.
 */
public final class ChildJvm {

    private ChildJvm() {}

    /** call first in a child JVM's main. */
    public static void prepare() {}
}
