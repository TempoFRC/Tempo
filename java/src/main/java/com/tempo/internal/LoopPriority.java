package com.tempo.internal;

import java.util.concurrent.atomic.AtomicBoolean;

/**
 * says once, on a roboRIO, that the robot loop thread does not run at real-time priority. A
 * roboRIO's two cores are shared with NI's services, the JVM's own threads and Tempo's helpers,
 * so a loop at normal priority can wait several milliseconds to run. On a bench robot on
 * 2026-10-08 the worst warmed loop inside Tempo took 9.7 ms at normal priority and 2.9 ms at
 * real-time priority. The check runs on the first loop Tempo does work on after it is
 * configured, since robot code raises its thread at the end of robot init, after configuring
 * Tempo.
 */
public final class LoopPriority {

    /** the line printed for a robot loop thread that is not real-time on a roboRIO. */
    public static final String NOT_REAL_TIME =
        "[Tempo] the robot loop thread is not at real-time priority, so on a roboRIO other"
            + " threads can hold a loop for several milliseconds; raise it at the end of"
            + " robotInit with Threads.setCurrentThreadPriority(true, 99)";

    private static final int SCHED_FIFO = 1;
    private static final int SCHED_RR = 2;

    private static volatile boolean armed;
    private static final AtomicBoolean CHECKED = new AtomicBoolean();
    // where the check reads the hardware and the thread's policy; tests substitute both.
    private static volatile java.util.function.BooleanSupplier roboRio = LoopPriority::onRoboRio;
    private static volatile java.util.function.BooleanSupplier realTime = LoopPriority::realTime;

    private LoopPriority() {}

    /**
     * Tempo was configured: the next loop Tempo does work on is checked. On a roboRIO the C
     * library binding the check reads is loaded here, in robot init: loading it took about 25 ms
     * of the first disabled loop on a roboRIO (2026-11-03).
     */
    public static void arm() {
        armed = true;
        try {
            if (roboRio.getAsBoolean()) realTime.getAsBoolean();
        } catch (RuntimeException | LinkageError unavailable) {
            // the check finds the same and says nothing
        }
    }

    /**
     * check the calling thread, a robot loop, once after {@link #arm()}: on a roboRIO, print
     * {@link #NOT_REAL_TIME} when it is not at real-time priority. Costs a field read after the
     * first call.
     */
    public static void checkOnce() {
        if (!armed || !CHECKED.compareAndSet(false, true)) {
            return;
        }
        try {
            if (roboRio.getAsBoolean() && !realTime.getAsBoolean()) {
                TempoConsole.err(NOT_REAL_TIME);
            }
        } catch (RuntimeException | LinkageError unavailable) {
            // a robot without the HAL or the C library has nothing to check.
        }
    }

    private static boolean onRoboRio() {
        return edu.wpi.first.wpilibj.RobotBase.isReal()
            && String.valueOf(edu.wpi.first.wpilibj.RobotBase.getRuntimeType())
                .startsWith("kRoboRIO");
    }

    /** whether the calling thread runs under a real-time policy, SCHED_FIFO or SCHED_RR. */
    private static boolean realTime() {
        int policy = CLibrary.INSTANCE.sched_getscheduler(0);
        return policy == SCHED_FIFO || policy == SCHED_RR;
    }

    /**
     * answer whether this is a roboRIO from {@code onRoboRio} and whether the calling thread is
     * real-time from {@code isRealTime}, unarmed and unchecked: a test seam.
     */
    public static void seamsForTesting(java.util.function.BooleanSupplier onRoboRio,
            java.util.function.BooleanSupplier isRealTime) {
        roboRio = onRoboRio;
        realTime = isRealTime;
        armed = false;
        CHECKED.set(false);
    }

    /** the hardware and policy reads restored, unarmed and unchecked: a test seam. */
    public static void resetForTesting() {
        seamsForTesting(LoopPriority::onRoboRio, LoopPriority::realTime);
    }

    private interface CLibrary extends com.sun.jna.Library {
        CLibrary INSTANCE = com.sun.jna.Native.load("c", CLibrary.class);

        int sched_getscheduler(int pid);
    }
}
