package com.tempo.wpi;

import static com.tempo.testcommands.TestCommands.*;

import edu.wpi.first.math.geometry.Pose2d;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Subsystem;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.atomic.AtomicInteger;
import org.junit.jupiter.api.Test;

/** discriminating contract for RouteCommand's universal stalled-or-timeout watchdog. */
class TempoCommandStallParityTest {
    private final Command fallback = new Command() {};

    @Test
    void stallWithoutTimeoutAdvancesOnce() {
        RouteCommand command = command();
        List<String> events = new ArrayList<>();

        driveCompletion(command, false, 0, true, null, 0.0, fallback, events);
        driveCompletion(command, false, 0, true, null, 0.0, fallback, events);

        assertEquals(List.of("fallback", "failed"), events);
    }

    @Test
    void timeoutWithoutStallAdvancesOnce() {
        RouteCommand command = command();
        List<String> events = new ArrayList<>();

        driveCompletion(command, false, 0, false, 2.0, 1.99, null, events);
        driveCompletion(command, false, 0, false, 2.0, 2.0, null, events);
        driveCompletion(command, false, 0, false, 2.0, 3.0, null, events);
        driveCompletion(command, false, 1, false, 2.0, 2.0, null, events);

        assertEquals(List.of("failed", "failed"), events);
    }

    @Test
    void neitherStallNorTimeoutDoesNotAdvance() {
        RouteCommand command = command();
        List<String> events = new ArrayList<>();

        driveCompletion(command, false, 0, false, null, 100.0, fallback, events);
        driveCompletion(command, false, 0, false, 5.0, 4.99, fallback, events);

        assertTrue(events.isEmpty());
    }

    @Test
    void arrivalDoesNotRunFailureWatchdog() {
        RouteCommand command = command();
        List<String> events = new ArrayList<>();
        AtomicInteger stallPolls = new AtomicInteger();
        AtomicInteger elapsedPolls = new AtomicInteger();

        command.handleDrivingCompletion(
                true,
                0,
                () -> {
                    stallPolls.incrementAndGet();
                    return true;
                },
                0.0,
                () -> {
                    elapsedPolls.incrementAndGet();
                    return 10.0;
                },
                lifecycle(fallback),
                10.0,
                () -> events.add("arrived"),
                ignored -> events.add("fallback"),
                ignored -> events.add("failed"));

        assertEquals(List.of("arrived"), events);
        assertEquals(0, stallPolls.get());
        assertEquals(0, elapsedPolls.get());

        driveCompletion(command, false, 0, true, null, 0.0, fallback, events);
        assertEquals(List.of("arrived", "fallback", "failed"), events);
    }

    private static RouteCommand command() {
        return new RouteCommand(
                new Subsystem() {},
                Pose2d::new,
                ignored -> {},
                ignored -> {},
                () -> {
                    throw new AssertionError("watchdog unit tests must not construct a runtime");
                });
    }

    private static void driveCompletion(
            RouteCommand command,
            boolean arrived,
            int segmentIndex,
            boolean stalled,
            Double timeoutS,
            double elapsedS,
            Command fallback,
            List<String> events) {
        command.handleDrivingCompletion(
                arrived,
                segmentIndex,
                () -> stalled,
                timeoutS,
                () -> elapsedS,
                lifecycle(fallback),
                elapsedS,
                () -> events.add("arrived"),
                ignored -> events.add("fallback"),
                ignored -> events.add("failed"));
    }
}
