package com.tempo;

import static org.junit.jupiter.api.Assertions.*;

import com.google.gson.JsonParser;
import java.io.File;
import java.net.JarURLConnection;
import java.net.URL;
import java.net.URLClassLoader;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.jar.JarFile;
import javax.tools.ToolProvider;
import javax.xml.parsers.DocumentBuilderFactory;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/** Loads the published artifact as a robot with either framework, or no command framework. */
class CommandFrameworkIsolationTest {
    @TempDir Path temporary;
    private Path artifact() { return Path.of(System.getProperty("tempo.test.jar")); }

    private List<Path> classpath(String selected) {
        List<Path> result = new ArrayList<>();
        result.add(artifact());
        for (String name : System.getProperty("tempo.test.classpath").split(File.pathSeparator)) {
            Path path = Path.of(name);
            if (!name.endsWith(".jar")) continue;
            if (path.getFileName().toString().startsWith("commandsv2-java-")
                    && !selected.equals("2") && !selected.equals("both")) continue;
            if (path.getFileName().toString().startsWith("commandsv3-java-")
                    && !selected.equals("3") && !selected.equals("both")) continue;
            result.add(path);
        }
        return result;
    }

    private URLClassLoader loader(String selected) throws Exception {
        List<URL> urls = new ArrayList<>();
        for (Path path : classpath(selected)) urls.add(path.toUri().toURL());
        return new URLClassLoader(urls.toArray(URL[]::new), ClassLoader.getPlatformClassLoader());
    }

    @Test void v2RobotDoesNotLoadV3() throws Exception { check("2"); }
    @Test void v3RobotDoesNotLoadV2() throws Exception { check("3"); }
    @Test void schedulerFreeRobotLoadsWithoutEitherFramework() throws Exception { check(""); }

    private Object teamCommand(ClassLoader robot, String framework) throws Exception {
        if (framework.equals("2")) {
            return Class.forName("org.wpilib.command2.Commands", true, robot).getMethod("none").invoke(null);
        }
        Class<?> type = Class.forName("org.wpilib.command3.Command", false, robot);
        return java.lang.reflect.Proxy.newProxyInstance(robot, new Class<?>[]{type},
            (proxy, method, args) -> switch (method.getName()) {
                case "name" -> "team";
                case "requirements" -> java.util.Set.of();
                case "priority" -> 0;
                case "hashCode" -> System.identityHashCode(proxy);
                case "equals" -> proxy == args[0];
                default -> null;
            });
    }

    @Test void bothFrameworksSelectFromCommandObjectsAfterAnEarlyClasspathProbe() throws Exception {
        for (String selected : List.of("2", "3")) {
            try (URLClassLoader robot = loader("both")) {
                Class<?> frameworks = Class.forName("com.tempo.internal.commands.Frameworks", true, robot);
                frameworks.getMethod("get").invoke(null);
                Object team = teamCommand(robot, selected);
                Class<?> command = Class.forName("com.tempo.internal.commands.Lifecycle", true, robot);
                Object input = command.getMethod("from", Object.class).invoke(null, team);
                assertSame(team, command.getMethod("command").invoke(input));
                assertEquals("com.tempo.internal.cmd" + selected + ".Adapter",
                    frameworks.getMethod("get").invoke(null).getClass().getName());
            }
        }
    }

    @Test void bothFrameworksSelectTheDrivetrainAndRejectConflictingCommands() throws Exception {
        for (String selected : List.of("2", "3")) {
            try (URLClassLoader robot = loader("both")) {
                Class<?> requirement = Class.forName(selected.equals("2")
                    ? "org.wpilib.command2.Subsystem" : "org.wpilib.command3.Mechanism", false, robot);
                Object drive = java.lang.reflect.Proxy.newProxyInstance(robot, new Class<?>[]{requirement},
                    (proxy, method, args) -> switch (method.getName()) {
                        case "hashCode" -> System.identityHashCode(proxy);
                        case "equals" -> proxy == args[0];
                        default -> null;
                    });
                Class<?> tempo = Class.forName("com.tempo.Tempo", true, robot);
                Class.forName("com.tempo.wpi.Setlist", true, robot).getMethod("configure", Object.class, java.util.function.Supplier.class,
                    java.util.function.Consumer.class, java.util.function.Consumer.class).invoke(null,
                        drive, (java.util.function.Supplier<Object>) () -> null,
                        (java.util.function.Consumer<Object>) value -> {}, (java.util.function.Consumer<Object>) value -> {});
                Class<?> frameworks = Class.forName("com.tempo.internal.commands.Frameworks", true, robot);
                assertEquals("com.tempo.internal.cmd" + selected + ".Adapter",
                    frameworks.getMethod("get").invoke(null).getClass().getName());
                String other = selected.equals("2") ? "3" : "2";
                Class<?> otherRequirement = Class.forName(other.equals("2")
                    ? "org.wpilib.command2.Subsystem" : "org.wpilib.command3.Mechanism", false, robot);
                Object conflict = java.lang.reflect.Proxy.newProxyInstance(robot, new Class<?>[]{otherRequirement},
                    (proxy, method, args) -> null);
                var error = assertThrows(java.lang.reflect.InvocationTargetException.class, () -> frameworks
                    .getMethod("validateRequirements", java.util.Collection.class).invoke(null, List.of(conflict)));
                assertTrue(error.getCause().getMessage().contains("Commands v2"));
                assertTrue(error.getCause().getMessage().contains("Commands v3"));
                Class<?> command = Class.forName("com.tempo.internal.commands.Lifecycle", true, robot);
                Object input = command.getMethod("from", Object.class).invoke(null, teamCommand(robot, other));
                var hookError = assertThrows(java.lang.reflect.InvocationTargetException.class,
                    () -> command.getMethod("prepareAtFreeze").invoke(input));
                assertTrue(hookError.getCause().getMessage().contains("Commands v2"));
                assertTrue(hookError.getCause().getMessage().contains("Commands v3"));
            }
        }
    }

    @Test void populateRefusesARobotWithoutACommandFramework() throws Exception {
        try (URLClassLoader robot = loader("")) {
            for (String wrapper : List.of("org.wpilib.hardware.hal.JNIWrapper",
                    "org.wpilib.util.WPIUtilJNI", "org.wpilib.networktables.NetworkTablesJNI")) {
                Class<?> helper = java.util.Arrays.stream(Class.forName(wrapper, false, robot).getClasses())
                    .filter(type -> type.getSimpleName().equals("Helper")).findFirst().orElseThrow();
                helper.getMethod("setExtractOnStaticLoad", boolean.class).invoke(null, false);
            }
            var populate = Class.forName("com.tempo.TempoAutos", true, robot).getMethod("populate",
                java.util.function.BiConsumer.class, java.util.function.Supplier.class);
            var error = assertThrows(java.lang.reflect.InvocationTargetException.class,
                () -> populate.invoke(null, (java.util.function.BiConsumer<String, Object>) (name, option) -> {},
                    (java.util.function.Supplier<Object>) () -> null));
            assertEquals("[Tempo] no command framework is installed; use TempoAutos.chooser()",
                error.getCause().getMessage());
        }
    }

    @Test void nativeActionsRunThroughTempoUpdateWithoutEitherFramework() throws Exception {
        try (URLClassLoader robot = loader("")) {
            for (String wrapper : List.of("org.wpilib.hardware.hal.JNIWrapper",
                    "org.wpilib.util.WPIUtilJNI", "org.wpilib.networktables.NetworkTablesJNI")) {
                Class<?> helper = java.util.Arrays.stream(Class.forName(wrapper, false, robot).getClasses())
                    .filter(type -> type.getSimpleName().equals("Helper")).findFirst().orElseThrow();
                helper.getMethod("setExtractOnStaticLoad", boolean.class).invoke(null, false);
            }
            Class<?> setlist = Class.forName("com.tempo.wpi.Setlist", true, robot);
            var clock = setlist.getDeclaredMethod("setClockForTesting", java.util.function.DoubleSupplier.class);
            clock.setAccessible(true);
            clock.invoke(null, (java.util.function.DoubleSupplier) () -> 100);
            Class.forName("com.tempo.internal.AutoRegistry", true, robot)
                .getMethod("setDisabledForTesting", java.util.function.BooleanSupplier.class)
                .invoke(null, (java.util.function.BooleanSupplier) () -> false);
            Class.forName("com.tempo.internal.DirectRuns", true, robot)
                .getMethod("disabledSourceForTesting", java.util.function.BooleanSupplier.class)
                .invoke(null, (java.util.function.BooleanSupplier) () -> false);
            var calls = new java.util.concurrent.atomic.AtomicInteger();
            Class<?> tempo = Class.forName("com.tempo.Tempo", true, robot);
            assertDoesNotThrow(() -> tempo.getMethod("warmup").invoke(null));
            Object pose = Class.forName("org.wpilib.math.geometry.Pose2d", true, robot).getConstructor().newInstance();
            Class.forName("com.tempo.wpi.Setlist", true, robot).getMethod("configure", java.util.function.Supplier.class,
                java.util.function.Consumer.class, java.util.function.Consumer.class).invoke(null,
                    (java.util.function.Supplier<Object>) () -> pose,
                    (java.util.function.Consumer<Object>) value -> {}, (java.util.function.Consumer<Object>) value -> {});
            Object auto = setlist.getMethod("named", String.class).invoke(null, "Native actions");
            setlist.getMethod("then", Runnable.class).invoke(auto, (Runnable) calls::incrementAndGet);
            setlist.getMethod("start").invoke(auto);
            tempo.getMethod("update").invoke(null);
            assertEquals(1, calls.get());
            tempo.getMethod("resetForTesting").invoke(null);
        }
    }

    private void check(String selected) throws Exception {
        try (URLClassLoader robot = loader(selected); JarFile jar = new JarFile(artifact().toFile())) {
            for (String framework : List.of("2", "3")) {
                if (!framework.equals(selected)) {
                    assertThrows(ClassNotFoundException.class,
                        () -> Class.forName("org.wpilib.command" + framework + ".Command", false, robot));
                }
            }
            Class<?> frameworks = Class.forName("com.tempo.internal.commands.Frameworks", true, robot);
            Object adapter = frameworks.getMethod("get").invoke(null);
            assertEquals(selected.isEmpty() ? "com.tempo.internal.commands.NoFramework"
                : "com.tempo.internal.cmd" + selected + ".Adapter", adapter.getClass().getName());
            for (var entry : Collections.list(jar.entries())) {
                String name = entry.getName();
                assertFalse(name.startsWith("frc/robot/"), "OpModeRobot scans the robot package");
                if (!name.startsWith("com/tempo/") || !name.endsWith(".class")
                        || name.startsWith("com/tempo/internal/cmd2/")
                        || name.startsWith("com/tempo/internal/cmd3/")) continue;
                Class<?> type = Class.forName(name.substring(0, name.length() - 6).replace('/', '.'), false, robot);
                assertDoesNotThrow(type::getDeclaredMethods, name);
                assertDoesNotThrow(type::getDeclaredFields, name);
                assertDoesNotThrow(type::getDeclaredConstructors, name);
            }
            assertEquals(List.of(), opModeScanFailures(robot));
        }
    }

    /** OpModeRobot.addAnnotatedOpModeClasses loads robot-package classes before checking their base. */
    private List<String> opModeScanFailures(ClassLoader robot) throws Exception {
        Class<?> opMode = Class.forName("org.wpilib.opmode.OpMode", false, robot);
        List<String> failures = new ArrayList<>();
        for (URL resource : Collections.list(robot.getResources("frc/robot"))) {
            if (!resource.getProtocol().equals("jar")) continue;
            JarURLConnection connection = (JarURLConnection) resource.openConnection();
            connection.setUseCaches(false);
            try (JarFile jar = connection.getJarFile()) {
                for (var entry : Collections.list(jar.entries())) {
                    String name = entry.getName();
                    if (!name.startsWith("frc/robot/") || !name.endsWith(".class")) continue;
                    try {
                        Class.forName(name.substring(0, name.length() - 6).replace('/', '.'), false, robot)
                            .asSubclass(opMode);
                    } catch (ClassNotFoundException | ClassCastException ignored) {
                        // OpModeRobot skips unrelated classes and names unavailable to its loader.
                    } catch (LinkageError error) { failures.add(name + ": " + error); }
                }
            }
        }
        return failures;
    }

    @Test void publishedPomAndVendordepLeaveFrameworkSelectionToTheRobot() throws Exception {
        var pom = DocumentBuilderFactory.newInstance().newDocumentBuilder()
            .parse(Path.of("build/publications/maven/pom-default.xml").toFile());
        var artifacts = pom.getElementsByTagName("artifactId");
        for (int i = 0; i < artifacts.getLength(); i++) {
            assertFalse(artifacts.item(i).getTextContent().matches("commands(v?[23])-java"));
        }
        String bundle = System.getProperty("tempo.test.wpilib2027Bundle");
        var vendor = JsonParser.parseString(Files.readString(
            Path.of("build/vendordep-stage/Tempo-wpilib2027-" + bundle + ".json"))).getAsJsonObject();
        assertFalse(vendor.has("conflictsWith"));
        // GradleRIO reads wpilibYear up to alpha 8, and from beta 1 refuses it for wpilibVersion.
        boolean alpha = bundle.startsWith("alpha");
        assertEquals(alpha ? "2027_alpha7" : "2027.1-1",
            vendor.get(alpha ? "wpilibYear" : "wpilibVersion").getAsString());
        assertFalse(vendor.has(alpha ? "wpilibVersion" : "wpilibYear"));
        for (var element : vendor.getAsJsonArray("javaDependencies")) {
            assertFalse(element.getAsJsonObject().get("artifactId").getAsString().startsWith("commands"));
        }
    }

    @Test void commonCallShapesCompileWithEitherFrameworkJarMissing() throws Exception {
        for (String selected : List.of("2", "3")) {
            String command = "org.wpilib.command" + selected + ".Command";
            String requirement = selected.equals("2") ? "org.wpilib.command2.Subsystem" : "org.wpilib.command3.Mechanism";
            String other = selected.equals("2") ? "org.wpilib.command2.Commands.none()"
                : "Command.noRequirements(co -> {}).named(\"other\")";
            String sequence = selected.equals("2") ? "org.wpilib.command2.Commands.sequence(list.command(), other)"
                : "Command.sequence(list.command(), other).named(\"sequence\")";
            String source = """
                import com.tempo.*;
                import com.tempo.wpi.*;
                import %s;
                class RobotShapes {
                    static class Team implements %s {
                        Command shootCommand() { return %s; }
                    }
                    void author(Team ss, java.util.concurrent.atomic.AtomicBoolean sensor) {
                        var route = Tempo.to(3, 2);
                        var namedRoute = Composer.named("Taxi")
                            .startAt(new org.wpilib.math.geometry.Pose2d()).to(3, 2);
                        route.runAfter(() -> sensor.set(true));
                        route.runAfter(sensor::get);
                        route.runAfter(() -> sensor.get());
                        route.runAfter(ss::shootCommand, ss);
                        route.runAfter(ss::shootCommand);
                        route.runAfter(ss.shootCommand());
                        route.runAfter(new Setlist().then(() -> sensor.set(false)));
                        route.run(.5, ss.shootCommand());
                        route.runWhile(Condition.when(sensor::get), ss.shootCommand());
                        route.arriveWith(.5, ss.shootCommand());
                        var list = new Setlist().drive(route).then(ss.shootCommand());
                        Command c = list.command();
                        Command other = ss.shootCommand();
                        Command composed = %s;
                        Command point = Tempo.to(3, 2).command();
                        Command namedPoint = Composer.named("Approach").to(3, 2).command();
                        Command namedPath = namedRoute.command();
                        Command warm = Tempo.warmupCommand();
                        Command capture = Pose.captureCommand(() -> null, () -> "captured");
                        Command timed = new TimedTrigger(other, .5,
                            TimedTrigger.TimingMode.AUTO_SECONDS).command();
                        Command recovery = new TempoAuto.TargetFailure(0, "failure", other).recovery();
                        Setlist.configure(ss, () -> null, p -> {}, v -> {});
                    }
                }
                """.formatted(command, requirement, other, sequence);
            String coroutine = selected.equals("3") ? "org.wpilib.command3.Coroutine" : "Object";
            StringBuilder shorthand = new StringBuilder("class CoroutineShapes { void author() {\n");
            for (String receiver : List.of("com.tempo.Tempo.to(3, 2)", "new com.tempo.wpi.Setlist()",
                    "com.tempo.wpi.Step.drive(com.tempo.Tempo.to(3, 2))")) {
                String body = "com.tempo.Tempo.coroutine((" + coroutine + " co) -> {})";
                for (String method : List.of("runBefore", "runAfter", "runOnFailure")) {
                    shorthand.append(receiver).append('.').append(method).append('(').append(body).append(");\n");
                }
                for (String prefix : List.of("run(.2, ", "run(.2, .8, ",
                        "run(com.tempo.Condition.progress(.2), ",
                        "runWhile(com.tempo.Condition.when(() -> true), ")) {
                    shorthand.append(receiver).append('.').append(prefix).append(body).append(");\n");
                }
            }
            for (String prefix : List.of("arriveWith(", "arriveWith(.8, ")) {
                shorthand.append("com.tempo.Tempo.to(3, 2).").append(prefix)
                    .append("com.tempo.Tempo.coroutine((").append(coroutine).append(" co) -> {}));\n");
            }
            for (String group : List.of("sequence", "parallel", "race", "deadline")) {
                String body = "com.tempo.Tempo.coroutine((" + coroutine + " co) -> {})";
                for (String members : List.of(body + ", " + body,
                        body + ", new com.tempo.wpi.Setlist()", "new com.tempo.wpi.Setlist(), " + body)) {
                    shorthand.append("new com.tempo.wpi.Setlist().").append(group)
                        .append('(').append(members).append(");\n");
                }
            }
            shorthand.append("new com.tempo.wpi.Setlist().then(com.tempo.Tempo.coroutine(co -> {})).when(() -> true, com.tempo.Tempo.coroutine(co -> {})).otherwise(com.tempo.Tempo.coroutine(co -> {}));\n}}\n");
            source += shorthand;
            Path file = temporary.resolve("RobotShapes.java");
            Files.writeString(file, source);
            Path out = temporary.resolve("v" + selected);
            Files.createDirectories(out);
            String cp = String.join(File.pathSeparator, classpath(selected).stream().map(Path::toString).toList());
            var errors = new java.io.ByteArrayOutputStream();
            assertEquals(0, ToolProvider.getSystemJavaCompiler().run(null, null, errors,
                "-proc:none", "-cp", cp, "-d", out.toString(), file.toString()), errors.toString());
        }
    }

    @Test void implicitCoroutineParameterExplainsWhyCoroutineMethodsNeedAType() throws Exception {
        Path file = temporary.resolve("ImplicitCoroutine.java");
        Files.writeString(file, "class ImplicitCoroutine { void author() { "
            + "com.tempo.Tempo.to(3, 2).runAfter(com.tempo.Tempo.coroutine(co -> co.yield())); } }");
        String cp = String.join(File.pathSeparator, classpath("3").stream().map(Path::toString).toList());
        var errors = new java.io.ByteArrayOutputStream();
        assertNotEquals(0, ToolProvider.getSystemJavaCompiler().run(null, null, errors,
            "-proc:none", "-cp", cp, "-d", temporary.toString(), file.toString()));
        assertTrue(errors.toString().contains("Object"), errors.toString());
        assertTrue(errors.toString().contains("yield"), errors.toString());
    }

    @Test void theV3GuideExamplesCompileWithOnlyV3Installed() throws Exception {
        String guide = Files.readString(Path.of("../website/src/content/docs/getting-started/commands-v3.mdx"));
        var fences = java.util.regex.Pattern.compile("```java\\n(.*?)```", java.util.regex.Pattern.DOTALL)
            .matcher(guide);
        String cp = String.join(File.pathSeparator, classpath("3").stream().map(Path::toString).toList());
        int examples = 0;
        while (fences.find()) {
            String snippet = fences.group(1);
            if (!snippet.contains("org.wpilib.command3")) continue;
            String imports = snippet.lines().filter(line -> line.startsWith("import "))
                .collect(java.util.stream.Collectors.joining("\n"));
            String body = snippet.lines().filter(line -> !line.startsWith("import "))
                .collect(java.util.stream.Collectors.joining("\n"));
            String name = "GuideExample" + examples++;
            Path file = temporary.resolve(name + ".java");
            Files.writeString(file, imports + "\nclass " + name + " {\n" + body + "\n}\n");
            var errors = new java.io.ByteArrayOutputStream();
            assertEquals(0, ToolProvider.getSystemJavaCompiler().run(null, null, errors,
                "-proc:none", "-cp", cp, "-d", temporary.toString(), file.toString()), errors.toString());
        }
        assertTrue(examples > 0, "the guide shows no v3 example");
    }

    @Test void annotatedV3CommandsCompileWhenBothFrameworksArePresent() throws Exception {
        Path file = temporary.resolve("Bindings.java");
        Files.writeString(file, "class Bindings { @com.tempo.TempoCommand org.wpilib.command3.Command shot; }");
        String cp = String.join(File.pathSeparator, classpath("both").stream().map(Path::toString).toList());
        var errors = new java.io.ByteArrayOutputStream();
        assertEquals(0, ToolProvider.getSystemJavaCompiler().run(null, null, errors,
            "-processor", "com.tempo.internal.bindings.BindingsProcessor", "-cp", cp,
            "-d", temporary.toString(), file.toString()), errors.toString());
        assertTrue(Files.readString(temporary.resolve("META-INF/tempo/bindings.json")).contains("shot"));
    }
}
