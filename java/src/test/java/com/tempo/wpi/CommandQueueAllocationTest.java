package com.tempo.wpi;

import static com.tempo.testcommands.TestCommands.*;

import edu.wpi.first.math.geometry.Pose2d;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Subsystem;
import java.lang.invoke.MethodHandle;
import java.lang.invoke.MethodHandles;
import java.lang.invoke.MethodType;
import java.lang.management.ManagementFactory;
import java.util.List;
import org.junit.jupiter.api.Test;

class CommandQueueAllocationTest {
    private static final com.sun.management.ThreadMXBean THREADS =
        (com.sun.management.ThreadMXBean) ManagementFactory.getThreadMXBean();
    private static final int WARM = 20_000;
    private static final int MEASURE = 10_000;

    private static final class Counter extends Command {
        int ticks;
        int ends;
        boolean done;

        @Override public void execute() { ticks++; }
        @Override public boolean isFinished() { return done; }
        @Override public void end(boolean interrupted) { ends++; }
    }

    @FunctionalInterface
    private interface Tick {
        void run() throws Throwable;
    }

    // windows of MEASURE ticks a steady queue gets to show it allocates nothing. The count is
    // the calling thread's, but the JVM can charge that thread a one-off allocation that is
    // no tick's, such as rematerializing a compiled frame another thread's class load
    // invalidated; a queue that allocates on every tick shows it in every window.
    private static final int WINDOWS = 3;

    private static void checkSteadyQueue(Tick tick, Counter[] commands) throws Throwable {
        tick.run();
        for (Counter command : commands) assertEquals(0, command.ticks);
        for (int i = 0; i < WARM; i++) tick.run();
        List<Long> windows = new java.util.ArrayList<>(WINDOWS);
        long allocated = Long.MAX_VALUE;
        while (allocated >= 1024 && windows.size() < WINDOWS) {
            long before = THREADS.getCurrentThreadAllocatedBytes();
            for (int i = 0; i < MEASURE; i++) tick.run();
            allocated = THREADS.getCurrentThreadAllocatedBytes() - before;
            windows.add(allocated);
        }
        assertTrue(allocated < 1024,
            "steady queue allocated, by window of " + MEASURE + " ticks, " + windows + " bytes");
        for (Counter command : commands) {
            assertEquals(WARM + MEASURE * windows.size(), command.ticks);
            assertEquals(0, command.ends);
            command.done = true;
        }
        tick.run();
        tick.run();
        for (Counter command : commands) {
            assertEquals(WARM + MEASURE * windows.size() + 1, command.ticks);
            assertEquals(1, command.ends);
        }
    }

    @Test
    void recoveryQueuesAllocateNothingWithoutNewCommandsForEverySmallPopulation() throws Throwable {
        for (int count = 0; count <= 32; count++) {
            AutoRun run = new AutoRun();
            Counter[] commands = new Counter[count];
            for (int i = 0; i < count; i++) {
                commands[i] = new Counter();
                assertTrue(run.adopt(lifecycle(commands[i])));
            }
            checkSteadyQueue(run::execute, commands);
            assertTrue(run.idle());
        }
    }

    @Test
    @SuppressWarnings("unchecked")
    void hookQueuesAllocateNothingWithoutNewCommandsForEverySmallPopulation() throws Throwable {
        MethodHandle execute = MethodHandles.privateLookupIn(RouteCommand.class, MethodHandles.lookup())
            .findVirtual(RouteCommand.class, "executeHooks", MethodType.methodType(void.class));
        var field = RouteCommand.class.getDeclaredField("startedHooks");
        field.setAccessible(true);
        for (int count = 0; count <= 32; count++) {
            RouteCommand owner = new RouteCommand(new Subsystem() {},
                Pose2d::new, pose -> {}, speeds -> {}, () -> null);
            List<com.tempo.internal.commands.Lifecycle> starting =
                (List<com.tempo.internal.commands.Lifecycle>) field.get(owner);
            Counter[] commands = new Counter[count];
            for (int i = 0; i < count; i++) {
                commands[i] = new Counter();
                starting.add(lifecycle(commands[i]));
            }
            checkSteadyQueue(() -> { execute.invokeExact(owner); }, commands);
        }
    }
}
