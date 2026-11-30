package com.tempo.internal;

import java.util.Objects;
import java.util.function.Supplier;

/** internal shared-secret access to Setlist binding preflight and direct scheduling. */
public final class SetlistAccess {
    private static Supplier<Object> driveOwner;
    private static volatile Supplier<Object> boundDriveOwner;
    private static java.util.function.Function<ComposerAccess.Occurrence,
        com.tempo.internal.commands.Lifecycle> occurrenceScheduler;
    private static java.util.function.BiFunction<String, com.tempo.Composer,
        com.tempo.internal.commands.Lifecycle> anonymousRouteCommandFactory;

    private static java.util.function.BiFunction<String, com.tempo.Composer, com.tempo.Auto>
        anonymousAutoFactory;

    private static java.util.function.DoubleSupplier hookClock;
    private static java.util.function.BiFunction<String, com.tempo.wpi.Setlist,
        com.tempo.internal.commands.Lifecycle> setlistHookFactory;

    private SetlistAccess() {}

    /**
     * installed once by Setlist: the clock its runs read, and the hook command a drive-free
     * Setlist runs as.
     */
    public static synchronized void installHooks(java.util.function.DoubleSupplier clock,
            java.util.function.BiFunction<String, com.tempo.wpi.Setlist,
                com.tempo.internal.commands.Lifecycle> setlistHook) {
        hookClock = Objects.requireNonNull(clock, "clock");
        setlistHookFactory = Objects.requireNonNull(setlistHook, "setlistHook");
    }

    /** the robot clock, in seconds, that this thread's Setlists and their hooks read. */
    public static double clock() {
        if (hookClock == null) loadClass();
        return hookClock.getAsDouble();
    }

    /**
     * {@code setlist} as the {@code hook} hook of a route: it runs the Setlist's steps in place
     * and is refused as its route freezes when one of them drives.
     */
    public static com.tempo.internal.commands.Lifecycle setlistHook(String hook,
            com.tempo.wpi.Setlist setlist) {
        if (setlistHookFactory == null) loadClass();
        return setlistHookFactory.apply(Objects.requireNonNull(hook, "hook"), setlist);
    }

    private static void loadClass() {
        try {
            Class.forName("com.tempo.wpi.Setlist");
        } catch (ClassNotFoundException e) {
            throw new IllegalStateException("Setlist class unavailable", e);
        }
        if (hookClock == null || setlistHookFactory == null) {
            throw new IllegalStateException("Setlist access is not installed");
        }
    }

    /** installed once by Setlist: the one-route auto a Composer schedules and starts. */
    public static synchronized void installAnonymousAuto(
            java.util.function.BiFunction<String, com.tempo.Composer, com.tempo.Auto> factory) {
        anonymousAutoFactory = Objects.requireNonNull(factory, "factory");
    }

    /**
     * a Setlist that drives {@code route} alone and never registers as an auto: the one-route
     * auto behind Composer.schedule() and Composer.start().
     */
    public static com.tempo.Auto anonymousAuto(String name, com.tempo.Composer route) {
        if (anonymousAutoFactory == null) loadSetlist();
        return anonymousAutoFactory.apply(Objects.requireNonNull(name, "name"),
            Objects.requireNonNull(route, "route"));
    }

    private static void loadSetlist() {
        try {
            Class.forName("com.tempo.wpi.Setlist");
        } catch (ClassNotFoundException e) {
            throw new IllegalStateException("Setlist class unavailable", e);
        }
        if (anonymousAutoFactory == null) {
            throw new IllegalStateException("Setlist access is not installed");
        }
    }

    /** installed once by Setlist so its private binding store remains private. */
    public static synchronized void install(
            Supplier<Object> driveOwnerAccess,
            java.util.function.Function<ComposerAccess.Occurrence,
                com.tempo.internal.commands.Lifecycle> scheduleOccurrence,
            java.util.function.BiFunction<String, com.tempo.Composer,
                com.tempo.internal.commands.Lifecycle> anonymousRouteCommand) {
        if (driveOwner != null || occurrenceScheduler != null) {
            throw new IllegalStateException("Setlist access is already installed");
        }
        driveOwner = Objects.requireNonNull(driveOwnerAccess, "driveOwnerAccess");
        occurrenceScheduler = Objects.requireNonNull(scheduleOccurrence, "scheduleOccurrence");
        anonymousRouteCommandFactory =
            Objects.requireNonNull(anonymousRouteCommand, "anonymousRouteCommand");
    }

    /** installed once by Setlist: the drivetrain this thread's Setlists bind, or null. */
    public static synchronized void installBoundDriveOwner(Supplier<Object> access) {
        boundDriveOwner = Objects.requireNonNull(access, "access");
    }

    /**
     * the drivetrain requirement this thread's Setlists use, a private run's own or the one
     * {@code Setlist.configure(...)} bound, or null when neither is bound.
     */
    public static Object boundDriveOwnerIdentity() {
        if (boundDriveOwner == null) {
            try {
                Class.forName("com.tempo.wpi.Setlist");
            } catch (ClassNotFoundException e) {
                throw new IllegalStateException("Setlist class unavailable", e);
            }
            if (boundDriveOwner == null) {
                throw new IllegalStateException("Setlist access is not installed");
            }
        }
        return boundDriveOwner.get();
    }

    /** preflight configured bindings and return the canonical drive-owner identity. */
    public static Object driveOwnerIdentity() {
        Supplier<Object> current = driveOwner;
        if (current == null) {
            throw new IllegalStateException("Setlist access is not installed");
        }
        return current.get();
    }

    /**
     * schedule a fresh direct Composer occurrence through Setlist's private bindings, and
     * return the command scheduled.
     */
    public static com.tempo.internal.commands.Lifecycle scheduleComposer(
            ComposerAccess.Occurrence occurrence) {
        java.util.function.Function<ComposerAccess.Occurrence,
            com.tempo.internal.commands.Lifecycle> current = occurrenceScheduler;
        if (current == null) {
            throw new IllegalStateException("Setlist access is not installed");
        }
        return current.apply(Objects.requireNonNull(occurrence, "occurrence"));
    }

    /**
     * build a fresh-on-initialize command for one route from a Setlist that never registers as
     * an auto: Composer.command()'s backing. A registered one would add a hidden Route@N entry
     * to every chooser and turn a second command() on the same route into a duplicate name.
     */
    public static com.tempo.internal.commands.Lifecycle anonymousRouteCommand(
            String name, com.tempo.Composer route) {
        java.util.function.BiFunction<String, com.tempo.Composer,
            com.tempo.internal.commands.Lifecycle> current = anonymousRouteCommandFactory;
        if (current == null) {
            // the installer runs in Setlist's static initializer; force it if the
            // caller reached here before anything else touched Setlist.
            try {
                Class.forName("com.tempo.wpi.Setlist");
            } catch (ClassNotFoundException e) {
                throw new IllegalStateException("Setlist class unavailable", e);
            }
            current = anonymousRouteCommandFactory;
        }
        if (current == null) {
            throw new IllegalStateException("Setlist access is not installed");
        }
        return current.apply(Objects.requireNonNull(name, "name"),
            Objects.requireNonNull(route, "route"));
    }
}
