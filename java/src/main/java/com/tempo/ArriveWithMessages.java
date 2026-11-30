package com.tempo;

/**
 * The text of the arriveWith refusals, shared with the Python and C++ bindings through
 * {@code tests/fixtures/api/arriveWith.json}.
 */
final class ArriveWithMessages {
    private ArriveWithMessages() {}

    static final String TWICE =
        "[Tempo] a waypoint takes one arriveWith command; this one already has one";
    static final String COMMAND_MISSING = "[Tempo] arriveWith needs a command; got none";

    static String fraction(double value) {
        return "[Tempo] arriveWith's fraction must be between 0 and 1; got " + value;
    }
}
