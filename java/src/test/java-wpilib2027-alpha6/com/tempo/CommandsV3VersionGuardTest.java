package com.tempo;

import static org.junit.jupiter.api.Assertions.*;

import java.nio.file.Files;
import java.nio.file.Path;
import javax.tools.ToolProvider;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/** Alpha-6 rejects annotated v3 commands while allowing unused framework classes. */
class CommandsV3VersionGuardTest {
    @TempDir Path temporary;

    @Test void unsupportedFrameworkNamesTheRequiredVersion() throws Exception {
        Path scheduler = temporary.resolve("Scheduler.java");
        Files.writeString(scheduler, "package org.wpilib.command3; public class Scheduler {}");
        Path command = temporary.resolve("Command.java");
        Files.writeString(command, "package org.wpilib.command3; public interface Command {}");
        Path robot = temporary.resolve("Robot.java");
        Files.writeString(robot, "class Robot { @com.tempo.TempoCommand org.wpilib.command3.Command shot; }");
        var diagnostics = new java.io.ByteArrayOutputStream();
        int result = ToolProvider.getSystemJavaCompiler().run(null, null, diagnostics,
            "-processor", "com.tempo.internal.bindings.BindingsProcessor",
            "-cp", System.getProperty("java.class.path"), "-d", temporary.toString(),
            scheduler.toString(), command.toString(), robot.toString());
        assertNotEquals(0, result);
        assertTrue(diagnostics.toString().contains(
            "[Tempo] v3 support needs WPILib 2027.0.0-alpha-7 or newer"), diagnostics.toString());
        assertThrows(ClassNotFoundException.class,
            () -> Class.forName("com.tempo.internal.cmd3.Adapter"));
    }

    @Test void anUnusedV3JarDoesNotChangeAnnotationProcessing() throws Exception {
        Path scheduler = temporary.resolve("Scheduler.java");
        Files.writeString(scheduler, "package org.wpilib.command3; public class Scheduler {}");
        var diagnostics = new java.io.ByteArrayOutputStream();
        assertEquals(0, ToolProvider.getSystemJavaCompiler().run(null, null, diagnostics,
            "-processor", "com.tempo.internal.bindings.BindingsProcessor",
            "-cp", System.getProperty("java.class.path"), "-d", temporary.toString(), scheduler.toString()),
            diagnostics.toString());
    }
}
