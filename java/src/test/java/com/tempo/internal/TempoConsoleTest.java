package com.tempo.internal;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.ByteArrayOutputStream;
import java.io.PrintStream;
import java.nio.charset.StandardCharsets;
import java.util.concurrent.CountDownLatch;
import java.util.concurrent.TimeUnit;
import org.junit.jupiter.api.Test;

/** the console thread: preparing it never touches a line already waiting to print. */
class TempoConsoleTest {

    @Test
    void preparingTheConsoleKeepsALineAlreadyWaiting() throws Exception {
        PrintStream real = System.out;
        ByteArrayOutputStream captured = new ByteArrayOutputStream();
        System.setOut(new PrintStream(captured, true, StandardCharsets.UTF_8));
        CountDownLatch printing = new CountDownLatch(1);
        CountDownLatch release = new CountDownLatch(1);
        try {
            // the console thread is busy making this line while the next one waits.
            TempoConsole.out(() -> {
                printing.countDown();
                try {
                    release.await(10, TimeUnit.SECONDS);
                } catch (InterruptedException interrupted) {
                    Thread.currentThread().interrupt();
                }
                return "first";
            });
            assertTrue(printing.await(10, TimeUnit.SECONDS));
            TempoConsole.out("waiting");
            TempoConsole.prepare();
            release.countDown();
            TempoConsole.flush();
        } finally {
            System.setOut(real);
        }
        String text = captured.toString(StandardCharsets.UTF_8);
        assertTrue(text.contains("waiting"), "preparing the console dropped a waiting line: " + text);
        assertEquals("first" + System.lineSeparator() + "waiting" + System.lineSeparator(), text);
    }
}
