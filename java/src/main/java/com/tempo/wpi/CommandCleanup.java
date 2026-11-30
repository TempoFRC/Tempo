package com.tempo.wpi;

/** runs every release operation and preserves the first failure. */
final class CommandCleanup {
    private Throwable failure;

    void run(Runnable operation) {
        try {
            operation.run();
        } catch (RuntimeException | Error error) {
            if (failure == null) failure = error;
            else if (failure != error) failure.addSuppressed(error);
        }
    }

    /** whether an operation has failed. */
    boolean failed() {
        return failure != null;
    }

    void finish() {
        if (failure instanceof RuntimeException runtime) throw runtime;
        if (failure instanceof Error error) throw error;
    }
}
