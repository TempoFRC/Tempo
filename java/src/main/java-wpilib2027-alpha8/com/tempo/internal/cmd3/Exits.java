package com.tempo.internal.cmd3;

/**
 * a wrapped Commands v3 command's exit callback. Alpha-8's scheduler calls
 * {@code Command.onExit()} whenever a command stops, finished or canceled, which is where
 * {@code whenExited(...)} cleanup runs; Tempo's wrappers forward it to the command they wrap.
 */
final class Exits {
    private Exits() {}

    static void exit(org.wpilib.command3.Command raw) {
        raw.onExit();
    }
}
