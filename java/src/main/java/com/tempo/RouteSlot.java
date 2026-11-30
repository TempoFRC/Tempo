package com.tempo;

import com.tempo.internal.AuthoredRoute;

import java.util.function.Supplier;

/**
 * a frozen route's authored route, read by the first runtime build that needs it and shared by
 * every later runtime of that route. A standard control writes the base the configured
 * drivetrain resolves it to, so the route is kept apart for a differential drivetrain and any
 * other. Any thread may ask; reading never takes a lock once the route is kept.
 */
final class RouteSlot {
    private volatile AuthoredRoute other;
    private volatile AuthoredRoute differential;

    /** the route kept for a differential drivetrain or any other, null before it is read. */
    AuthoredRoute held(boolean differentialDrive) {
        return differentialDrive ? differential : other;
    }

    /** the route for a differential drivetrain or any other, read from {@code blob} once. */
    AuthoredRoute get(boolean differentialDrive, Supplier<String> blob) {
        AuthoredRoute held = differentialDrive ? differential : other;
        if (held != null) {
            return held;
        }
        synchronized (this) {
            held = differentialDrive ? differential : other;
            if (held == null) {
                held = AuthoredRoute.read(blob.get());
                if (differentialDrive) {
                    differential = held;
                } else {
                    other = held;
                }
            }
            return held;
        }
    }
}
