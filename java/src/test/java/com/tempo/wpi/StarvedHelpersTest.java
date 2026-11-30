package com.tempo.wpi;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.tempo.internal.TempoConsole;
import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.PrintStream;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.atomic.AtomicBoolean;
import org.junit.jupiter.api.Assumptions;
import org.junit.jupiter.api.Test;

/**
 * the console helper runs below the loop, at nice 19, and two busy threads at normal priority
 * on a two-core machine starve it. Starvation only delays it: every console line still prints,
 * in order. The scenario runs in a child JVM pinned to two cores, beside two spinning threads
 * at the loop's priority.
 */
class StarvedHelpersTest {

    @Test
    void starvedHelpersDelayButNeverLoseOrFreeze() throws Exception {
        Assumptions.assumeTrue(new File("/usr/bin/taskset").canExecute(), "Linux with taskset");
        Assumptions.assumeTrue(Runtime.getRuntime().availableProcessors() >= 2, "two cores");
        List<String> command = new ArrayList<>(List.of("/usr/bin/taskset", "-c", "0,1",
            Path.of(System.getProperty("java.home"), "bin", "java").toString(),
            "-cp", System.getProperty("java.class.path")));
        String jna = System.getProperty("jna.library.path");
        if (jna != null) {
            command.add("-Djna.library.path=" + jna);
        }
        command.add(StarvedHelpersTest.class.getName());
        Path output = Files.createTempFile("tempo-starved-", ".log");
        try {
            Process child = new ProcessBuilder(command)
                .redirectErrorStream(true).redirectOutput(output.toFile()).start();
            boolean exited = child.waitFor(120, TimeUnit.SECONDS);
            if (!exited) {
                child.destroyForcibly();
            }
            String log = Files.readString(output);
            assertTrue(exited, "the starved helpers froze: " + log);
            assertEquals(0, child.exitValue(), log);
            assertTrue(log.contains("helpers delivered everything"), log);
        } finally {
            Files.deleteIfExists(output);
        }
    }

    /** the child JVM: two hogs at the loop's priority, then the helpers' work. */
    public static void main(String[] args) throws Exception {
        AtomicBoolean spin = new AtomicBoolean(true);
        List<Thread> hogs = new ArrayList<>();
        for (int i = 0; i < 2; i++) {
            Thread hog = new Thread(() -> {
                long sink = 0;
                while (spin.get()) {
                    sink += System.nanoTime();
                }
                if (sink == 42) {
                    System.out.print("");
                }
            }, "hog-" + i);
            hog.setDaemon(true);
            hog.start();
            hogs.add(hog);
        }
        PrintStream real = System.out;
        ByteArrayOutputStream captured = new ByteArrayOutputStream();
        System.setOut(new PrintStream(captured, true, StandardCharsets.UTF_8));
        int lines = 200;
        try {
            for (int tick = 1; tick <= lines; tick++) {
                TempoConsole.out("line " + tick);
                Thread.sleep(2);
            }
            // each flush waits up to five seconds, and returns once every line has printed.
            for (int attempt = 0; attempt < 12; attempt++) {
                TempoConsole.flush();
            }
        } finally {
            System.setOut(real);
            spin.set(false);
        }
        StringBuilder expected = new StringBuilder();
        for (int i = 1; i <= lines; i++) {
            expected.append("line ").append(i).append(System.lineSeparator());
        }
        String printed = captured.toString(StandardCharsets.UTF_8);
        if (!printed.equals(expected.toString())) {
            System.out.println("console lines lost or reordered: " + printed.length()
                + " characters of " + expected.length());
            System.exit(1);
        }
        System.out.println("helpers delivered everything: " + lines + " lines");
        System.exit(0);
    }
}
