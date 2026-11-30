package com.tempo;

/**
 * Authoring-time error reporting. This is the one place the two supported WPILib
 * lines disagree: 2026 has {@code DriverStation.reportError} and 2027 does not.
 * Confining the difference to this file keeps the rest of the tree single-sourced.
 */
final class ErrorReport {

    private ErrorReport() {}

    /**
     * Error-severity report: the Driver Station console when the HAL is up,
     * stderr always. Plain-JUnit tests run without the HAL, so the DS call is
     * best effort.
     */
    static void error(String message) {
        System.err.println(message);
        try {
            edu.wpi.first.wpilibj.DriverStation.reportError(message, false);
        } catch (Throwable t) {
            // no HAL (unit tests, desk tools): stderr already carried it.
        }
    }
}
