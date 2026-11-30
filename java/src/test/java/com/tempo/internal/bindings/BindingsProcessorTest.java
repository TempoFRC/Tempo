package com.tempo.internal.bindings;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import java.util.stream.Collectors;
import javax.tools.Diagnostic;
import javax.tools.DiagnosticCollector;
import javax.tools.JavaCompiler;
import javax.tools.JavaFileObject;
import javax.tools.StandardJavaFileManager;
import javax.tools.ToolProvider;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/**
 * compiles small robot-code sources with the processor, against the real WPILib classes on
 * the test classpath, and reads back what it wrote or rejected.
 */
class BindingsProcessorTest {

    @Test void declaresOnlyItsOwnAnnotationsForIncrementalProcessing() {
        assertEquals(java.util.Set.of("com.tempo.TempoCommand", "com.tempo.TempoSensor"),
            new BindingsProcessor().getSupportedAnnotationTypes());
    }

    @TempDir
    Path dir;

    private record Result(boolean compiled, List<String> errors, Path out) {
        String manifest() throws IOException {
            return Files.readString(out.resolve(BindingsProcessor.MANIFEST_PATH));
        }

        boolean wroteManifest() {
            return Files.exists(out.resolve(BindingsProcessor.MANIFEST_PATH));
        }
    }

    private Result compile(Map<String, String> sources) throws IOException {
        return compile(sources, new BindingsProcessor());
    }

    private Result compile(Map<String, String> sources, javax.annotation.processing.Processor... processors)
            throws IOException {
        Path src = dir.resolve("src");
        Path out = dir.resolve("out");
        Files.createDirectories(out);
        List<Path> files = new ArrayList<>();
        for (Map.Entry<String, String> source : sources.entrySet()) {
            Path file = src.resolve(source.getKey());
            Files.createDirectories(file.getParent());
            Files.writeString(file, source.getValue());
            files.add(file);
        }
        JavaCompiler compiler = ToolProvider.getSystemJavaCompiler();
        DiagnosticCollector<JavaFileObject> diagnostics = new DiagnosticCollector<>();
        try (StandardJavaFileManager manager =
                 compiler.getStandardFileManager(diagnostics, null, StandardCharsets.UTF_8)) {
            JavaCompiler.CompilationTask task = compiler.getTask(null, manager, diagnostics,
                List.of("-classpath", System.getProperty("java.class.path"),
                    "-d", out.toString()),
                null, manager.getJavaFileObjectsFromPaths(files));
            task.setProcessors(List.of(processors));
            boolean ok = task.call();
            List<String> errors = diagnostics.getDiagnostics().stream()
                .filter(d -> d.getKind() == Diagnostic.Kind.ERROR)
                .map(d -> d.getMessage(null))
                .collect(Collectors.toList());
            return new Result(ok, errors, out);
        }
    }

    @Test
    void writesEveryBindingSortedByNameWithItsOwner() throws IOException {
        Result result = compile(Map.of(
            "frc/robot/Autos.java", """
                package frc.robot;

                import com.tempo.TempoCommand;
                import com.tempo.TempoSensor;
                import edu.wpi.first.wpilibj2.command.Command;
                import edu.wpi.first.wpilibj2.command.Commands;
                import edu.wpi.first.wpilibj2.command.button.Trigger;
                import java.util.function.BooleanSupplier;

                public class Autos {
                    @TempoCommand private final Command score = Commands.none();
                    @TempoCommand private final Command intake = Commands.none();
                    @TempoSensor private final BooleanSupplier hasPiece = () -> true;
                    @TempoSensor final Trigger atSpeed = new Trigger(() -> false);

                    public static class Recovery {
                        @TempoCommand static Command backOff = Commands.none();
                    }
                }
                """));

        assertTrue(result.compiled(), () -> String.join("\n", result.errors()));
        assertEquals("""
            {
              "schema": "tempo.bindings/v1",
              "language": "java",
              "commands": [
                {"name": "backOff", "owner": "frc.robot.Autos.Recovery"},
                {"name": "intake", "owner": "frc.robot.Autos"},
                {"name": "score", "owner": "frc.robot.Autos"}
              ],
              "sensors": [
                {"name": "atSpeed", "owner": "frc.robot.Autos"},
                {"name": "hasPiece", "owner": "frc.robot.Autos"}
              ]
            }
            """, result.manifest());
    }

    @Test
    void methodsAreListedAsCallsNextToFields() throws IOException {
        Result result = compile(Map.of(
            "frc/robot/Autos.java", """
                package frc.robot;

                import com.tempo.TempoCommand;
                import com.tempo.TempoSensor;
                import edu.wpi.first.wpilibj2.command.Command;
                import edu.wpi.first.wpilibj2.command.Commands;

                public class Autos {
                    @TempoCommand private final Command intake = Commands.none();

                    @TempoCommand
                    private Command score() {
                        return Commands.none();
                    }

                    @TempoSensor
                    private boolean hasPiece() {
                        return true;
                    }

                    @TempoSensor
                    static Boolean atSpeed() {
                        return false;
                    }
                }
                """));

        assertTrue(result.compiled(), () -> String.join("\n", result.errors()));
        assertEquals("""
            {
              "schema": "tempo.bindings/v1",
              "language": "java",
              "commands": [
                {"name": "intake", "owner": "frc.robot.Autos"},
                {"name": "score", "owner": "frc.robot.Autos", "call": true}
              ],
              "sensors": [
                {"name": "atSpeed", "owner": "frc.robot.Autos", "call": true},
                {"name": "hasPiece", "owner": "frc.robot.Autos", "call": true}
              ]
            }
            """, result.manifest());
    }

    @Test
    void aMarkedMethodMustTakeNothingAndReturnTheRightType() throws IOException {
        Result result = compile(Map.of(
            "frc/robot/Autos.java", """
                package frc.robot;

                import com.tempo.TempoCommand;
                import com.tempo.TempoSensor;
                import edu.wpi.first.wpilibj2.command.Command;
                import edu.wpi.first.wpilibj2.command.Commands;

                public class Autos {
                    @TempoCommand
                    private void intake() {}

                    @TempoCommand
                    private Command eject(double speed) {
                        return Commands.none();
                    }

                    @TempoSensor
                    private int pieces() {
                        return 0;
                    }
                }
                """));

        String all = String.join("\n", result.errors());
        assertFalse(result.compiled());
        assertEquals(3, result.errors().size(), all);
        assertTrue(all.contains("method intake returns void; it must return a Command"), all);
        assertTrue(all.contains("method eject takes parameters"), all);
        assertTrue(all.contains("method pieces returns int; it must return boolean"), all);
    }

    @Test
    void aFieldAndAMethodWithTheSameNameCollide() throws IOException {
        Result result = compile(Map.of(
            "frc/robot/Autos.java", """
                package frc.robot;

                import com.tempo.TempoCommand;
                import edu.wpi.first.wpilibj2.command.Command;
                import edu.wpi.first.wpilibj2.command.Commands;

                public class Autos {
                    @TempoCommand Command intake = Commands.none();

                    @TempoCommand
                    Command intake() {
                        return Commands.none();
                    }
                }
                """));

        assertFalse(result.compiled());
        assertTrue(String.join("\n", result.errors()).contains("already named intake"),
            () -> String.join("\n", result.errors()));
    }

    @Test
    void aFieldOfTheWrongTypeIsACompileError() throws IOException {
        Result result = compile(Map.of(
            "frc/robot/Autos.java", """
                package frc.robot;

                import com.tempo.TempoCommand;
                import com.tempo.TempoSensor;

                public class Autos {
                    @TempoCommand String intake = "intake";
                    @TempoSensor boolean hasPiece = true;
                }
                """));

        assertFalse(result.compiled());
        String all = String.join("\n", result.errors());
        assertEquals(2, result.errors().size(), all);
        assertTrue(all.contains("intake is a java.lang.String; it must be a Command"), all);
        assertTrue(all.contains("hasPiece is a boolean; it must be a BooleanSupplier"), all);
        assertFalse(result.wroteManifest(), "a rejected compilation leaves no list for the editor");
    }

    @Test
    void aSecondFieldWithTheSameNameIsACompileError() throws IOException {
        Result result = compile(Map.of(
            "frc/robot/Autos.java", """
                package frc.robot;

                import com.tempo.TempoCommand;
                import edu.wpi.first.wpilibj2.command.Command;
                import edu.wpi.first.wpilibj2.command.Commands;

                public class Autos {
                    @TempoCommand Command intake = Commands.none();
                }
                """,
            "frc/robot/Other.java", """
                package frc.robot;

                import com.tempo.TempoCommand;
                import edu.wpi.first.wpilibj2.command.Command;
                import edu.wpi.first.wpilibj2.command.Commands;

                public class Other {
                    @TempoCommand Command intake = Commands.none();
                }
                """));

        assertFalse(result.compiled());
        assertEquals(1, result.errors().size(), () -> String.join("\n", result.errors()));
        assertTrue(result.errors().get(0).contains("already named intake"), result.errors().get(0));
    }

    @Test
    void aFieldNoOtherCodeCanNameIsACompileError() throws IOException {
        Result result = compile(Map.of(
            "frc/robot/Autos.java", """
                package frc.robot;

                import com.tempo.TempoCommand;
                import edu.wpi.first.wpilibj2.command.Command;
                import edu.wpi.first.wpilibj2.command.Commands;

                public class Autos {
                    @TempoCommand Command score = Commands.none();
                    Object holder = new Object() {
                        @TempoCommand Command intake = Commands.none();

                        @TempoCommand
                        Command eject() {
                            return Commands.none();
                        }
                    };
                }
                """));

        assertFalse(result.compiled());
        assertEquals(2, result.errors().size(), () -> String.join("\n", result.errors()));
        assertTrue(result.errors().get(0).contains("sits in an anonymous or local class"),
            result.errors().get(0));
    }

    /**
     * Gradle runs an incremental processor inside its own ProcessingEnvironment, a wrapper
     * that holds javac's in a field. The hidden-field check must see through it.
     */
    @Test
    void theHiddenFieldCheckWorksThroughAWrappedEnvironment() throws IOException {
        BindingsProcessor inner = new BindingsProcessor();
        javax.annotation.processing.Processor wrapping = new javax.annotation.processing.AbstractProcessor() {
            @Override
            public synchronized void init(javax.annotation.processing.ProcessingEnvironment env) {
                super.init(env);
                inner.init(new WrappedEnvironment(env));
            }

            @Override
            public java.util.Set<String> getSupportedAnnotationTypes() {
                return inner.getSupportedAnnotationTypes();
            }

            @Override
            public javax.lang.model.SourceVersion getSupportedSourceVersion() {
                return inner.getSupportedSourceVersion();
            }

            @Override
            public boolean process(java.util.Set<? extends javax.lang.model.element.TypeElement> annotations,
                    javax.annotation.processing.RoundEnvironment round) {
                return inner.process(annotations, round);
            }
        };
        Result result = compile(Map.of(
            "frc/robot/Autos.java", """
                package frc.robot;

                import com.tempo.TempoCommand;
                import edu.wpi.first.wpilibj2.command.Command;
                import edu.wpi.first.wpilibj2.command.Commands;

                public class Autos {
                    @TempoCommand Command score = Commands.none();
                    Object holder = new Object() {
                        @TempoCommand Command intake = Commands.none();
                    };
                }
                """), wrapping);

        assertFalse(result.compiled());
        assertTrue(String.join("\n", result.errors()).contains("sits in an anonymous or local class"),
            () -> String.join("\n", result.errors()));
    }

    /** the shape of Gradle's wrapper: every call forwarded to the javac environment it holds. */
    private static final class WrappedEnvironment implements javax.annotation.processing.ProcessingEnvironment {
        private final javax.annotation.processing.ProcessingEnvironment delegate;

        WrappedEnvironment(javax.annotation.processing.ProcessingEnvironment delegate) {
            this.delegate = delegate;
        }

        @Override public Map<String, String> getOptions() { return delegate.getOptions(); }
        @Override public javax.annotation.processing.Messager getMessager() { return delegate.getMessager(); }
        @Override public javax.annotation.processing.Filer getFiler() { return delegate.getFiler(); }
        @Override public javax.lang.model.util.Elements getElementUtils() { return delegate.getElementUtils(); }
        @Override public javax.lang.model.util.Types getTypeUtils() { return delegate.getTypeUtils(); }
        @Override public javax.lang.model.SourceVersion getSourceVersion() { return delegate.getSourceVersion(); }
        @Override public java.util.Locale getLocale() { return delegate.getLocale(); }
    }

    /**
     * records with compact constructors, in a file with no Tempo annotation, compile with the
     * processor present and a second processing round running. javac behind Gradle's wrapper
     * is the path where resolving elements from the walked trees broke them; the swerve
     * example's build runs that path.
     */
    @Test
    void recordsWithCompactConstructorsStillCompile() throws IOException {
        Result result = compile(Map.of(
            "frc/robot/Autos.java", """
                package frc.robot;

                import com.tempo.TempoCommand;
                import edu.wpi.first.wpilibj2.command.Command;
                import edu.wpi.first.wpilibj2.command.Commands;

                public class Autos {
                    @TempoCommand Command score = Commands.none();

                    public record Limits(double speed, double accel) {
                        public Limits {
                            if (speed <= 0) throw new IllegalArgumentException("speed");
                        }
                    }
                }
                """,
            "frc/robot/PlantConfig.java", """
                package frc.robot;

                public record PlantConfig(double voltage, double massKg) {
                    private static final PlantConfig DEFAULTS = new PlantConfig(12.0, 55.0);

                    public PlantConfig {
                        require(voltage, "voltage");
                        require(massKg, "massKg");
                    }

                    public static PlantConfig defaults() {
                        return DEFAULTS;
                    }

                    private static void require(double value, String name) {
                        if (!Double.isFinite(value)) throw new IllegalArgumentException(name);
                    }
                }
                """), new BindingsProcessor(), new SecondRound());

        assertTrue(result.compiled(), () -> String.join("\n", result.errors()));
    }

    /** generates one source in the first round, so processing runs a second round the way
     *  Lombok and other generating processors make it. */
    private static final class SecondRound extends javax.annotation.processing.AbstractProcessor {
        private boolean generated;

        @Override
        public java.util.Set<String> getSupportedAnnotationTypes() {
            return java.util.Set.of("*");
        }

        @Override
        public javax.lang.model.SourceVersion getSupportedSourceVersion() {
            return javax.lang.model.SourceVersion.latestSupported();
        }

        @Override
        public boolean process(java.util.Set<? extends javax.lang.model.element.TypeElement> annotations,
                javax.annotation.processing.RoundEnvironment round) {
            if (!generated) {
                generated = true;
                try (var out = processingEnv.getFiler().createSourceFile("frc.robot.Generated").openWriter()) {
                    out.write("package frc.robot; class Generated {}");
                } catch (IOException e) {
                    throw new java.io.UncheckedIOException(e);
                }
            }
            return false;
        }
    }

    @Test
    void aCompilationWithoutBindingsWritesNothing() throws IOException {
        Result result = compile(Map.of(
            "frc/robot/Autos.java", """
                package frc.robot;

                public class Autos {}
                """));

        assertTrue(result.compiled());
        assertFalse(result.wroteManifest());
    }
}
