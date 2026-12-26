package com.tempo.internal;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.ByteArrayOutputStream;
import java.io.PrintStream;
import java.nio.charset.StandardCharsets;
import java.util.concurrent.CountDownLatch;
import java.util.concurrent.TimeUnit;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.concurrent.atomic.AtomicReference;
import org.junit.jupiter.api.Assumptions;
import org.junit.jupiter.api.Test;

/** the helper threads route builds and console lines run on, and what a loop sees of them. */
class BackgroundWorkTest {

    @Test
    void aTaskRunsOnTheBuildThreadAndItsResultIsJoined() {
        AtomicReference<String> ranOn = new AtomicReference<>();
        Background.Task<Integer> task = Background.submit(() -> {
            ranOn.set(Thread.currentThread().getName());
            return 42;
        });
        // wait for the thread itself: a join would take a task it has not started.
        long deadline = System.nanoTime() + 10_000_000_000L;
        while (!task.isDone() && System.nanoTime() < deadline) {
            Thread.onSpinWait();
        }
        assertEquals(42, task.join());
        assertEquals("TempoBuild", ranOn.get());
    }

    @Test
    void aCallerTakesOverATaskTheThreadHasNotStarted() throws Exception {
        CountDownLatch release = new CountDownLatch(1);
        CountDownLatch busy = new CountDownLatch(1);
        // occupy the thread, so the next task is still queued when it is joined.
        Background.submit(() -> {
            busy.countDown();
            try {
                release.await(10, TimeUnit.SECONDS);
            } catch (InterruptedException interrupted) {
                Thread.currentThread().interrupt();
            }
            return null;
        });
        assertTrue(busy.await(10, TimeUnit.SECONDS));
        AtomicReference<Thread> ranOn = new AtomicReference<>();
        Background.Task<Boolean> queued = Background.submit(() -> {
            ranOn.set(Thread.currentThread());
            return true;
        });
        assertTrue(queued.join(), "the loop's join ran the queued task itself");
        assertSame(Thread.currentThread(), ranOn.get());
        release.countDown();
    }

    @Test
    void aFailureIsRethrownToTheJoiner() {
        Background.Task<Void> task = Background.submit(() -> {
            throw new IllegalStateException("no route");
        });
        IllegalStateException failure = assertThrows(IllegalStateException.class, task::join);
        assertEquals("no route", failure.getMessage());
        assertTrue(task.failed());
    }

    @Test
    void aConsoleLineIsMadeAndPrintedOffTheCallingThread() {
        PrintStream real = System.out;
        ByteArrayOutputStream captured = new ByteArrayOutputStream();
        System.setOut(new PrintStream(captured, true, StandardCharsets.UTF_8));
        AtomicReference<String> madeOn = new AtomicReference<>();
        try {
            TempoConsole.out(() -> {
                madeOn.set(Thread.currentThread().getName());
                return "made late";
            });
            TempoConsole.flush();
        } finally {
            System.setOut(real);
        }
        assertEquals("made late" + System.lineSeparator(),
            captured.toString(StandardCharsets.UTF_8));
        assertEquals("TempoConsole", madeOn.get());
    }

    /** occupy the background helper until {@code release} opens; returns once it is busy. */
    private static void occupy(CountDownLatch release) throws InterruptedException {
        CountDownLatch busy = new CountDownLatch(1);
        Background.submit(() -> {
            busy.countDown();
            try {
                release.await(10, TimeUnit.SECONDS);
            } catch (InterruptedException interrupted) {
                Thread.currentThread().interrupt();
            }
            return null;
        });
        assertTrue(busy.await(10, TimeUnit.SECONDS));
    }

    /** spin until {@code task} is done, without taking it over. */
    private static void awaitDone(Background.Task<?> task) {
        long deadline = System.nanoTime() + 10_000_000_000L;
        while (!task.isDone() && System.nanoTime() < deadline) {
            Thread.onSpinWait();
        }
        assertTrue(task.isDone(), "the task never finished");
    }

    @Test
    void aDiscardedQueuedTaskNeverRuns() throws Exception {
        CountDownLatch release = new CountDownLatch(1);
        occupy(release);
        AtomicReference<Thread> ranOn = new AtomicReference<>();
        Background.Task<Boolean> queued = Background.submit(() -> {
            ranOn.set(Thread.currentThread());
            return true;
        });
        AtomicReference<Boolean> cleaned = new AtomicReference<>();
        queued.discard(cleaned::set);
        release.countDown();
        // a task after it shows the helper has passed the discarded one.
        Background.Task<Integer> after = Background.submit(() -> 1);
        awaitDone(after);
        assertNull(ranOn.get(), "a discarded queued task ran");
        assertNull(cleaned.get(), "a task that never ran has no result to clean up");
        assertFalse(queued.isDone());
    }

    @Test
    void aTaskDiscardedWhileItRunsHandsItsResultToTheCleanupOnItsOwnThread() throws Exception {
        CountDownLatch started = new CountDownLatch(1);
        CountDownLatch release = new CountDownLatch(1);
        Background.Task<String> running = Background.submit(() -> {
            started.countDown();
            try {
                release.await(10, TimeUnit.SECONDS);
            } catch (InterruptedException interrupted) {
                Thread.currentThread().interrupt();
            }
            return "built";
        });
        assertTrue(started.await(10, TimeUnit.SECONDS));
        AtomicReference<String> cleaned = new AtomicReference<>();
        AtomicReference<String> cleanedOn = new AtomicReference<>();
        CountDownLatch cleanedUp = new CountDownLatch(1);
        long before = System.nanoTime();
        running.discard(result -> {
            cleaned.set(result);
            cleanedOn.set(Thread.currentThread().getName());
            cleanedUp.countDown();
        });
        long discardNs = System.nanoTime() - before;
        assertTrue(discardNs < 1_000_000_000L, "discarding a running task waited for it");
        assertNull(cleaned.get(), "the cleanup ran before the work ended");
        release.countDown();
        assertTrue(cleanedUp.await(10, TimeUnit.SECONDS));
        assertEquals("built", cleaned.get());
        assertEquals("TempoBuild", cleanedOn.get());
    }

    @Test
    void discardingARunningTaskTwiceKeepsTheFirstCleanup() throws Exception {
        CountDownLatch started = new CountDownLatch(1);
        CountDownLatch release = new CountDownLatch(1);
        Background.Task<String> running = Background.submit(() -> {
            started.countDown();
            try {
                release.await(10, TimeUnit.SECONDS);
            } catch (InterruptedException interrupted) {
                Thread.currentThread().interrupt();
            }
            return "built";
        });
        assertTrue(started.await(10, TimeUnit.SECONDS));
        AtomicReference<String> cleaned = new AtomicReference<>();
        CountDownLatch cleanedUp = new CountDownLatch(1);
        assertFalse(running.discard(result -> {
            cleaned.set(result);
            cleanedUp.countDown();
        }));
        assertFalse(running.discard(null));
        release.countDown();
        assertTrue(cleanedUp.await(10, TimeUnit.SECONDS), "a second discard dropped the cleanup");
        assertEquals("built", cleaned.get());
    }

    @Test
    void aPromotedTaskRunsOnTheUrgentHelper() throws Exception {
        CountDownLatch release = new CountDownLatch(1);
        occupy(release);
        AtomicReference<String> ranOn = new AtomicReference<>();
        Background.Task<Boolean> queued = Background.submit(() -> {
            ranOn.set(Thread.currentThread().getName());
            return true;
        });
        assertTrue(queued.promote(), "a queued task was not promoted");
        awaitDone(queued);
        release.countDown();
        assertEquals("TempoUrgent", ranOn.get());
        assertFalse(queued.promote(), "a finished task was promoted again");
    }

    /**
     * the urgent helper runs under SCHED_BATCH at nice 0 and the background helper under
     * SCHED_BATCH at nice 19, read from the kernel's own record of each thread.
     */
    @Test
    void theHelpersRunInTheirOwnSchedulingClasses() {
        Assumptions.assumeTrue(Files.exists(Path.of("/proc/thread-self/stat")),
            "Linux only");
        Background.Task<long[]> below = Background.submit(BackgroundWorkTest::scheduling);
        Background.Task<long[]> urgent = Background.submitUrgent(BackgroundWorkTest::scheduling);
        awaitDone(below);
        awaitDone(urgent);
        assertEquals(3L, below.result()[0], "the background helper's policy");
        assertEquals(19L, below.result()[1], "the background helper's nice value");
        assertEquals(3L, urgent.result()[0], "the urgent helper's policy");
        assertEquals(0L, urgent.result()[1], "the urgent helper's nice value");
    }

    /** the calling thread's scheduling policy and nice value, from /proc. */
    private static long[] scheduling() {
        try {
            String stat = Files.readString(Path.of("/proc/thread-self/stat"));
            // the fields after the parenthesized command name, from field 3 on.
            String[] fields = stat.substring(stat.lastIndexOf(')') + 2).split(" ");
            return new long[] {Long.parseLong(fields[38]), Long.parseLong(fields[16])};
        } catch (java.io.IOException unreadable) {
            throw new IllegalStateException(unreadable);
        }
    }
}
