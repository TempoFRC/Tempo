package com.tempo;

/**
 * WPILib 2027 replacement for the 2026 file of the same name. A child JVM is not
 * a JUnit launcher session, so {@link WpiNativeBootstrap} has not run in it, and
 * on alpha-7 a WPILib class whose native fails to load ends the process. The
 * child applies the same switch before touching WPILib.
 */
public final class ChildJvm {

    private ChildJvm() {}

    /** call first in a child JVM's main. */
    public static void prepare() {
        new WpiNativeBootstrap().launcherSessionOpened(null);
    }
}
