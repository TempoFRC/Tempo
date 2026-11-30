package com.tempo.internal;

import java.util.concurrent.ConcurrentLinkedQueue;
import java.util.concurrent.locks.LockSupport;
import java.util.function.Supplier;

/**
 * console lines printed off the robot loop. A loop hands over the numbers or the finished text
 * and this thread formats and prints them, so a line costs the loop a queue insertion, never a
 * format or a write to the console. The thread looks for lines every {@link #POLL_NS} instead
 * of being woken: waking a parked thread takes a lock the parked thread may hold, and this one
 * runs at nice 19, where a busy core can keep it from releasing that lock for milliseconds.
 */
public final class TempoConsole {

    private static final class Line {
        final boolean err;
        final Supplier<String> text;

        Line(boolean err, Supplier<String> text) {
            this.err = err;
            this.text = text;
        }
    }

    /** how often the idle console thread looks for lines: 20 ms. */
    static final long POLL_NS = 20_000_000L;

    private static final ConcurrentLinkedQueue<Line> QUEUE = new ConcurrentLinkedQueue<>();
    private static final Object IDLE = new Object();
    private static volatile Thread printer;
    private static final java.util.concurrent.atomic.AtomicLong QUEUED =
        new java.util.concurrent.atomic.AtomicLong();
    private static final java.util.concurrent.atomic.AtomicLong PRINTED =
        new java.util.concurrent.atomic.AtomicLong();

    private TempoConsole() {}

    /**
     * start the console thread now, so the first line of a robot loop finds it running: the
     * warm-up calls this.
     */
    public static void prepare() {
        // the line type and the queue's insertion are linked on a queue of their own: a line
        // already waiting on the live queue stays there.
        ConcurrentLinkedQueue<Line> scratch = new ConcurrentLinkedQueue<>();
        scratch.add(new Line(false, () -> ""));
        scratch.poll();
        ensurePrinter();
    }

    /**
     * print {@code text} to standard output from the console thread, unless the console is
     * quiet ({@link ConsoleSettings#quiet()}). The same holds for each method below except
     * {@link #fatal(String)}.
     */
    public static void out(String text) {
        add(new Line(false, () -> text));
    }

    /** print {@code text} to standard error from the console thread. */
    public static void err(String text) {
        add(new Line(true, () -> text));
    }

    /** print the text {@code line} makes to standard output; it runs on the console thread. */
    public static void out(Supplier<String> line) {
        add(new Line(false, line));
    }

    /** print the text {@code line} makes to standard error; it runs on the console thread. */
    public static void err(Supplier<String> line) {
        add(new Line(true, line));
    }

    /**
     * print {@code text}, a line about a failure that ends a route, to standard error whatever
     * the console settings.
     */
    public static void fatal(String text) {
        enqueue(new Line(true, () -> text));
    }

    /** how often a line that can recur every loop prints at most: 5 s. */
    static final long REPEAT_NS = 5_000_000_000L;

    /**
     * whether a line that can recur every loop is due, updating {@code lastSaid}, the time it
     * last printed: the first time, and then at most every {@link #REPEAT_NS}.
     */
    public static boolean due(java.util.concurrent.atomic.AtomicLong lastSaid) {
        long now = System.nanoTime();
        long last = lastSaid.get();
        return (last == Long.MIN_VALUE || now - last >= REPEAT_NS)
            && lastSaid.compareAndSet(last, now);
    }

    /** whether a line a binding prints outside this class is to be dropped. */
    public static boolean quiet() {
        return ConsoleSettings.quiet();
    }

    private static void add(Line line) {
        // a line a step ahead of a pick prints waits for robot code's first use of what printed
        // it. The lambda is made only inside a step: one made on every line would link on a
        // run's first line, which costs milliseconds of a roboRIO loop.
        if (FreezeAhead.inStep() && FreezeAhead.hold(() -> add(line))) {
            return;
        }
        if (ConsoleSettings.quiet()) {
            return;
        }
        enqueue(line);
    }

    private static void enqueue(Line line) {
        QUEUE.add(line);
        QUEUED.incrementAndGet();
        if (printer == null) {
            ensurePrinter();
        }
    }

    private static synchronized Thread ensurePrinter() {
        if (printer == null) {
            Thread thread = new Thread(TempoConsole::drain, "TempoConsole");
            thread.setDaemon(true);
            printer = thread;
            thread.start();
        }
        return printer;
    }

    private static void drain() {
        Background.belowTheLoop();
        while (true) {
            Line line = QUEUE.poll();
            if (line == null) {
                LockSupport.parkNanos(IDLE, POLL_NS);
                continue;
            }
            try {
                String text = line.text.get();
                if (line.err) {
                    System.err.println(text);
                } else {
                    System.out.println(text);
                }
            } catch (RuntimeException | Error failed) {
                // a line that cannot be made is dropped; it never ends the thread.
            } finally {
                PRINTED.incrementAndGet();
            }
        }
    }

    /**
     * wait until every line queued so far has been printed. For tests and for a robot program
     * that is about to exit; a loop never calls it.
     */
    public static void flush() {
        long target = QUEUED.get();
        long deadline = System.nanoTime() + 5_000_000_000L;
        while (PRINTED.get() < target && System.nanoTime() < deadline) {
            Thread.onSpinWait();
            LockSupport.parkNanos(200_000L);
        }
    }
}
