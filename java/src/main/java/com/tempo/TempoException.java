package com.tempo;

/**
 * unchecked exception for Tempo-specific failures: bad configs, pathfinding
 * failures, native library errors. Extends {@link RuntimeException}, so it
 * needs no {@code throws} clause on the API surface robot code calls.
 */
public class TempoException extends RuntimeException {

    public TempoException(String message) {
        super(message);
    }

    public TempoException(String message, Throwable cause) {
        super(message, cause);
    }
}
