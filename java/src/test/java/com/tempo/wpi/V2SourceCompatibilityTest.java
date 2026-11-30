package com.tempo.wpi;

import static org.junit.jupiter.api.Assertions.*;

import com.tempo.CommandRegistry;
import com.tempo.Composer;
import com.tempo.Tempo;
import com.tempo.TimedTrigger;
import edu.wpi.first.wpilibj2.command.Command;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import javax.tools.ToolProvider;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/** Public robot call shapes compile against the actual bundle's command facade. */
class V2SourceCompatibilityTest {
    @TempDir Path temporary;

    @Test void anUnscheduledLifecycleNeedsNoFacadeForAStatusRead() {
        var body = new com.tempo.internal.commands.Lifecycle() {};
        var adapter = new com.tempo.internal.cmd2.Adapter();
        assertFalse(adapter.isScheduled(body));
        assertNull(body.exported());
        Object exported = adapter.export(body);
        assertSame(exported, adapter.export(body));
    }

    @Test void coroutineShorthandIsRefusedAtFreezeUnderV2() {
        Setlist.resetForTesting();
        Setlist.configure(new edu.wpi.first.wpilibj2.command.Subsystem() {},
            edu.wpi.first.math.geometry.Pose2d::new, pose -> {}, speeds -> {});
        var calls = new java.util.concurrent.atomic.AtomicInteger();
        Setlist auto = new Setlist().then(Tempo.coroutine(co -> calls.incrementAndGet()));
        var error = assertThrows(IllegalArgumentException.class, auto::command);
        assertEquals("[Tempo] Tempo.coroutine needs Commands v3", error.getMessage());
        assertEquals(0, calls.get());
        Setlist.resetForTesting();
    }

    @Test void canonicalLifecycleProbesUseRealV2Commands() throws Exception {
        if (Boolean.getBoolean("tempo.test.genericResults")) return;
        assertEquals(Command.class, Class.forName("com.tempo.wpi.SetlistHookTest$Probe").getSuperclass());
        assertEquals(Command.class, Class.forName("com.tempo.wpi.SetlistTest$CountingCommand").getSuperclass());
    }

    @Test void v2NamesAndRequirementsReachTheSharedRuntime() {
        var mechanism = new edu.wpi.first.wpilibj2.command.Subsystem() {};
        var body = new com.tempo.internal.commands.Lifecycle() {{ addRequirements(mechanism); }};
        Command command = body.command();
        command.setName("team name");
        assertEquals("team name", body.getName());
        assertEquals(java.util.Set.of(mechanism), command.getRequirements());
        assertSame(command, body.command());
        var extra = new edu.wpi.first.wpilibj2.command.Subsystem() {};
        command.addRequirements(extra);
        command.initialize();
        assertTrue(body.hasRequirement(extra));
    }

    @Test void commandResultsRetainTheBundleReturnContract() throws Exception {
        boolean generic = Boolean.getBoolean("tempo.test.genericResults");
        Class<?> result = generic ? Object.class : Command.class;
        assertEquals(result, Composer.class.getMethod("command").getReturnType());
        assertEquals(result, Setlist.class.getMethod("command").getReturnType());
        assertEquals(result, TimedTrigger.class.getMethod("command").getReturnType());
        assertEquals(result, CommandRegistry.class.getMethod("get", String.class).getReturnType());
        assertEquals(result, Tempo.class.getMethod("warmupCommand").getReturnType());
        assertEquals(result, Pose.class.getMethod("captureCommand",
            java.util.function.Supplier.class, java.util.function.Supplier.class).getReturnType());
        assertEquals(!generic, Command.class.isAssignableFrom(TempoCommand.class));
    }

    @Test void v2RobotCompositionAndMethodReferencesCompile() throws Exception {
        String source = """
            import com.tempo.*;
            import com.tempo.wpi.*;
            import com.tempo.wpi.TempoCommand.ResetPolicy;
            import edu.wpi.first.math.geometry.Pose2d;
            import edu.wpi.first.math.kinematics.ChassisSpeeds;
            import edu.wpi.first.wpilibj2.command.Command;
            import edu.wpi.first.wpilibj2.command.Commands;
            import edu.wpi.first.wpilibj2.command.Subsystem;
            import java.util.concurrent.atomic.AtomicBoolean;
            class V2RobotShapes {
                static class Drive implements Subsystem {
                    public Pose2d pose() { return new Pose2d(); }
                    public void setPose(Pose2d pose) {}
                    public void drive(ChassisSpeeds speeds) {}
                    public ChassisSpeeds speeds() { return new ChassisSpeeds(); }
                    Command shoot() { return Commands.none(); }
                    Command shoot(double seconds) { return Commands.waitSeconds(seconds); }
                }
                void configure(Drive ss, AtomicBoolean sensor, com.tempo.config.TempoConfig config) {
                    Tempo.configure(ss::pose, ss::setPose, ss::speeds, ss::drive, config, ss);
                    Tempo.configure(ss::pose, ss::setPose, ss::speeds, ss::drive, config);
                    var route = Composer.named("Approach").to(3, 2)
                        .run(.8, ss::shoot, ss).run(.2, .8, ss::shoot, ss)
                        .run(Condition.progress(.5), ss::shoot, ss)
                        .runBefore(ss::shoot, ss).runOnFailure(ss::shoot, ss)
                        .runWhile(Condition.when(sensor::get), ss::shoot)
                        .runWhile(Condition.when(sensor::get), new Setlist().then(ss::shoot, ss))
                        .arriveWith(.8, ss::shoot, ss)
                        .runAfter(() -> sensor.set(true)).runAfter(sensor::get)
                        .runAfter(() -> sensor.get()).runAfter(ss::shoot, ss)
                        .runAfter(ss.shoot().withTimeout(2))
                        .runAfter(new Setlist().then(() -> sensor.set(false)));
                    ResetPolicy policy = ResetPolicy.AUTHORED;
                    var actions = new Setlist().then(ss::shoot, ss)
                        .drive(Composer.named("Taxi").startAt(new Pose2d()).to(3, 2))
                        .run(.8, ss::shoot, ss).runBefore(ss::shoot, ss)
                        .runAfter(ss::shoot, ss).runOnFailure(ss::shoot, ss)
                        .runWhile(Condition.when(sensor::get), ss::shoot)
                        .runWhile(Condition.when(sensor::get), new Setlist().then(ss::shoot, ss));
                    var step = Step.drive(Tempo.to(3, 2)).run(.8, ss::shoot, ss)
                        .runBefore(ss::shoot, ss).runAfter(ss::shoot, ss)
                        .runOnFailure(ss::shoot, ss).runWhile(Condition.when(sensor::get), ss::shoot)
                        .runWhile(Condition.when(sensor::get), new Setlist().then(ss::shoot, ss));
                    var groups = new Setlist().sequence(new Setlist().then(ss::shoot, ss), step)
                        .parallel(ss.shoot(), new Setlist().then(ss::shoot, ss))
                        .race(new Setlist().then(ss::shoot, ss), ss.shoot())
                        .deadline(ss.shoot(), new Setlist().then(ss::shoot, ss));
                    Command chained = route.command().withTimeout(3).andThen(Commands.none());
                    Command sequence = Commands.sequence(new Setlist().drive(route).command(), Commands.none());
                    Command parallel = Commands.parallel(route.command(), Commands.none());
                    Command deadline = Commands.deadline(route.command(), Commands.none());
                    Command warmed = Tempo.warmupCommand().withTimeout(2);
                    Command capture = Pose.captureCommand(ss::pose, () -> "start").withTimeout(1);
                    Subsystem requirement = new Setlist.Bindings(ss, ss::pose, ss::setPose, ss::drive).drive();
                    Command stored = Tempo.commands().get("shoot");
                    TempoAutos.chooser().getSelected().schedule();
                }
            }
            """;
        if (Command.class.getName().startsWith("edu.")) {
            source = source.replace("ResetPolicy policy =", "Pose bare = Pose.at(3, 2);\nPose rotated = bare.heading(.4);\nPose named = Pose.named(\"start\");\nPose2d value = bare;\nResetPolicy policy =");
            assertTrue(edu.wpi.first.math.geometry.Pose2d.class.isAssignableFrom(Pose.class));
        }
        if (Boolean.getBoolean("tempo.test.genericResults")) {
            source = source.replace(".command()", ".<Command>command()")
                .replace("Tempo.warmupCommand()", "Tempo.<Command>warmupCommand()")
                .replace("Pose.captureCommand(", "Pose.<Command>captureCommand(")
                .replace("ss::drive).drive()", "ss::drive).<Subsystem>drive()");
        } else {
            source = source.replace("Command stored =", "Command concrete = new com.tempo.wpi.TempoCommand(ss, ss::pose, ss::setPose, ss::drive, () -> null);\nCommand stored =");
        }
        Path file = temporary.resolve("V2RobotShapes.java");
        Files.writeString(file, source);
        var diagnostics = new javax.tools.DiagnosticCollector<javax.tools.JavaFileObject>();
        var compiler = ToolProvider.getSystemJavaCompiler();
        try (var files = compiler.getStandardFileManager(diagnostics, null, null)) {
            boolean success = compiler.getTask(null, files, diagnostics,
                List.of("-proc:none", "-classpath", System.getProperty("tempo.test.compileClasspath"),
                    "-d", temporary.toString()), null, files.getJavaFileObjects(file)).call();
            assertTrue(success, diagnostics.getDiagnostics().toString());
        }
    }
}
