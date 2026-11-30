package com.tempo.wpi;

import com.tempo.config.TestConfigs;
import static com.tempo.TestPoses.wpiPose;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertInstanceOf;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.google.gson.JsonElement;
import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import com.tempo.Auto;
import com.tempo.CommandEffect;
import com.tempo.Composer;
import com.tempo.ComposerTestAccess;
import com.tempo.Condition;
import com.tempo.FollowerGains;
import com.tempo.ReplanSettings;
import com.tempo.RobotExtension;
import com.tempo.Tempo;
import com.tempo.TrajectoryConstraints;
import com.tempo.config.RobotFootprint;
import com.tempo.config.TempoConfig;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import java.io.IOException;
import java.lang.reflect.Method;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Set;
import java.util.TreeSet;
import java.util.function.BooleanSupplier;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

/**
 * every hook takes a team's own actions and checks as well as commands: which overload a
 * lambda or method reference picks, the methods {@code runnableAcceptance.json} lists, and the
 * identity a footprint effect is bound by.
 */
class NativeHooksAuthoringTest {
    private static final Path TABLE = Path.of("../tests/fixtures/api/runnableAcceptance.json");
    private static final String PACK = """
        [meta]
        name = "NativeHooks"
        year = 2026
        schemaVersion = 1
        tempoVersion = "^1.0"
        [field]
        lengthM = 20.0
        widthM = 20.0
        origin = "alwaysBlue"
        [mirroring.alliance]
        strategy = "centerRotate"
        fieldCenterM = [10.0, 10.0]
        [mirroring.naming]
        allianceSwaps = []
        symmetrySwaps = []
        """;

    @TempDir Path tempDirectory;

    /** a subsystem-free stand-in for team code: a void action and a boolean check. */
    static final class Intake {
        final List<String> calls = new ArrayList<>();
        void stop() { calls.add("stop"); }
        boolean hasPiece() { return true; }
    }

    @BeforeEach
    void setUp() throws IOException {
        Path pack = tempDirectory.resolve("pack.toml");
        Files.writeString(pack, PACK);
        Tempo.configureForTesting(TestConfigs.exact(ReplanSettings.defaults(),
            TrajectoryConstraints.defaults(), FollowerGains.defaults(),
            RobotFootprint.circle(0.2)), pack);
        Setlist.configure(() -> null, pose -> { }, speeds -> { });
        // these tests make several Setlists under one name; none is meant as a chooser entry.
        com.tempo.TempoAutos.autoRegister(false);
    }

    @AfterEach
    void tearDown() {
        Setlist.resetForTesting();
        Tempo.resetForTesting();
    }

    private static Composer route() {
        return Composer.startAt(wpiPose(1, 1, 0)).to(2, 1);
    }

    private static List<String> names(List<Command> commands) {
        return commands.stream().map(Command::getName).toList();
    }

    /** the commands of a leg's {@code run} triggers, in declaration order. */
    private static List<Command> runs(ComposerTestAccess.Leg leg) {
        return leg.runs();
    }

    @Test
    void aBooleanMethodReferenceWaitsAndAVoidOneRunsOnce() {
        Intake intake = new Intake();
        Composer path = route()
            .runBefore(intake::stop)
            .runBefore(intake::hasPiece)
            .runAfter(() -> intake.stop())
            .runAfter(() -> intake.hasPiece())
            .run(0, 1, intake::stop)
            .run(0, 1, () -> intake.stop(), () -> intake.stop());
        ComposerTestAccess.Leg leg = ComposerTestAccess.segments(path).get(0);
        assertEquals(List.of("runOnce", "waitUntil"), names(leg.runBefore()));
        // a lambda whose body calls a void method is a Runnable; one whose body is a boolean
        // expression is a BooleanSupplier, the more specific of the two.
        assertEquals(List.of("runOnce", "waitUntil"), names(leg.runAfter()));
        assertEquals(List.of("runOnce", "startEnd"), names(runs(leg)));
        Command command = Commands.none();
        Composer commanded = route().runBefore(command);
        assertEquals(List.of(command), ComposerTestAccess.segments(commanded).get(0).runBefore());
    }

    /** a stand-in whose command factory reads as team code does. */
    static final class Arm implements edu.wpi.first.wpilibj2.command.Subsystem {
        Command deployCommand() { return Commands.none(); }
    }

    @Test
    void aMethodReferenceReturningACommandIsAFactory() {
        Arm arm = new Arm();
        Composer path = route().runBefore(arm::deployCommand, arm)
            .run(0, 1, () -> arm.deployCommand(), arm);
        ComposerTestAccess.Leg leg = ComposerTestAccess.segments(path).get(0);
        assertEquals(List.of("commandFactory"), names(leg.runBefore()));
        assertEquals(List.of("commandFactory"), names(runs(leg)));
    }

    @Test
    void anActionRunsOnceAndRequiresNothing() {
        Intake intake = new Intake();
        Composer path = route().runAfter(intake::stop);
        Command hook = ComposerTestAccess.segments(path).get(0).runAfter().get(0);
        assertTrue(hook.getRequirements().isEmpty());
        hook.initialize();
        assertTrue(hook.isFinished());
        hook.end(false);
        assertEquals(List.of("stop"), intake.calls);
    }

    @Test
    void aWindowRunsItsStartAndItsEnd() {
        List<String> calls = new ArrayList<>();
        Composer path = route().run(0, 1, () -> calls.add("start"), () -> calls.add("end"));
        Command hook = runs(ComposerTestAccess.segments(path).get(0)).get(0);
        hook.initialize();
        assertEquals(false, hook.isFinished());
        hook.end(true);
        assertEquals(List.of("start", "end"), calls);
    }

    @Test
    void anEffectBoundToAnActionFollowsTheSameObject() {
        Tempo.extensions().define("Front", RobotExtension.front(0.2));
        Runnable deploy = () -> { };
        BooleanSupplier deployed = () -> true;
        Tempo.commands().bind("deploy", deploy, CommandEffect.set("Front"))
            .bind("deployed", deployed, CommandEffect.clear());
        Composer path = Composer.startAt(wpiPose(1, 1, 0))
            .to(2, 1).runBefore(deploy)
            .to(3, 1)
            .to(4, 1).runBefore(deployed);
        List<ComposerTestAccess.Leg> legs = ComposerTestAccess.built(path);
        assertEquals(RobotExtension.front(0.2), legs.get(0).extension());
        assertEquals(RobotExtension.front(0.2), legs.get(1).extension());
        assertEquals(RobotExtension.none(), legs.get(2).extension());
        org.junit.jupiter.api.Assertions.assertNull(Tempo.commands().get("deploy"));
    }

    @Test
    void composerAndSetlistAreAutos() throws NoSuchMethodException {
        JsonObject table = table();
        for (Class<?> type : List.of(Composer.class, Setlist.class)) {
            assertTrue(Auto.class.isAssignableFrom(type), type.getSimpleName());
            for (JsonElement name : table.getAsJsonObject("autoMethods").getAsJsonArray("java")) {
                assertEquals(Auto.class, Auto.class.getMethod(name.getAsString())
                    .getDeclaringClass());
                type.getMethod(name.getAsString());
            }
        }
    }

    /**
     * every method the shared table lists takes every form it lists, with the overload Java
     * resolves for it; a group or branch member takes a Runnable as a step.
     */
    @Test
    void everyListedMethodTakesEveryListedForm() throws Exception {
        Set<String> covered = new TreeSet<>();
        Set<String> listed = new TreeSet<>();
        for (JsonElement element : table().getAsJsonArray("methods")) {
            JsonObject entry = element.getAsJsonObject();
            String owner = entry.get("owner").getAsString();
            String method = entry.get("java").getAsString();
            boolean member = entry.has("member") && entry.get("member").getAsBoolean();
            boolean condition = entry.get("condition").getAsBoolean();
            String lead = entry.has("lead") ? entry.get("lead").getAsString() : "";
            for (JsonElement form : entry.getAsJsonArray("accepts")) {
                String key = owner + "." + method + "@" + lead + ":" + form.getAsString();
                listed.add(key);
                if (member) {
                    callMember(method, sample(form.getAsString()));
                } else {
                    callHook(owner, method, condition, lead, form.getAsString());
                }
                covered.add(key);
            }
        }
        assertEquals(listed, covered);
        assertEquals(listedMethods(), commandTakingMethods());
        assertEquals(Set.of("command", "runnable", "booleanSupplier", "window", "commandSupplier",
            "declaredFactory", "setlist"),
            new HashSet<>(names(table().getAsJsonArray("forms"))));
    }

    /** every owner.method the table lists. */
    private static Set<String> listedMethods() {
        Set<String> methods = new TreeSet<>();
        for (JsonElement element : table().getAsJsonArray("methods")) {
            JsonObject entry = element.getAsJsonObject();
            methods.add(entry.get("owner").getAsString() + "." + entry.get("java").getAsString());
        }
        return methods;
    }

    /**
     * every public method of Composer, Setlist and DriveStep that takes a command, a step, an
     * action or a command factory, so a method added later cannot go unlisted.
     */
    private static Set<String> commandTakingMethods() {
        Set<String> methods = new TreeSet<>();
        for (Class<?> owner : List.of(Composer.class, Setlist.class, DriveStep.class)) {
            for (Method method : owner.getDeclaredMethods()) {
                if (!java.lang.reflect.Modifier.isPublic(method.getModifiers())
                        || method.getName().equals("equals")) {
                    continue;
                }
                for (java.lang.reflect.Type parameter : method.getGenericParameterTypes()) {
                    assertNoCoroutineParameter(parameter, method);
                    if (method.getName().equals("configure")) continue;
                    if (parameter == Command.class || parameter == Object.class
                            || parameter == Object[].class || parameter == Runnable.class
                            || makesCommands(parameter)) {
                        methods.add(owner.getSimpleName() + "." + method.getName());
                    }
                }
            }
        }
        return methods;
    }

    private static void assertNoCoroutineParameter(java.lang.reflect.Type type, Method method) {
        if (type instanceof java.lang.reflect.ParameterizedType generic) {
            assertNoCoroutineParameter(generic.getRawType(), method);
            for (var argument : generic.getActualTypeArguments()) assertNoCoroutineParameter(argument, method);
        } else if (type instanceof java.lang.reflect.GenericArrayType array) {
            assertNoCoroutineParameter(array.getGenericComponentType(), method);
        } else if (type instanceof Class<?> raw) {
            if (raw.isArray()) assertNoCoroutineParameter(raw.getComponentType(), method);
            org.junit.jupiter.api.Assertions.assertNotEquals(com.tempo.CoroutineBody.class, raw,
                method.toGenericString());
        }
    }

    /** whether {@code type} is a {@code Supplier} of commands. */
    private static boolean makesCommands(java.lang.reflect.Type type) {
        if (!(type instanceof java.lang.reflect.ParameterizedType supplier)
                || supplier.getRawType() != java.util.function.Supplier.class) {
            return false;
        }
        java.lang.reflect.Type made = supplier.getActualTypeArguments()[0];
        if (made instanceof java.lang.reflect.WildcardType wildcard) {
            made = wildcard.getUpperBounds()[0];
        }
        return made == Command.class || made == Object.class;
    }

    private static List<String> names(com.google.gson.JsonArray array) {
        List<String> names = new ArrayList<>();
        array.forEach(element -> names.add(element.getAsString()));
        return names;
    }

    private static Object sample(String form) {
        return switch (form) {
            case "command" -> Commands.none();
            case "runnable" -> (Runnable) () -> { };
            default -> throw new AssertionError("no member form " + form);
        };
    }

    private static void callHook(String owner, String method, boolean condition, String lead,
            String form) throws Exception {
        Object target = switch (owner) {
            case "Composer" -> route();
            case "Setlist" -> Setlist.named("hooks").drive(route());
            case "DriveStep" -> Step.drive(route());
            default -> throw new AssertionError("no owner " + owner);
        };
        List<Class<?>> types = new ArrayList<>();
        List<Object> arguments = new ArrayList<>();
        if (condition) {
            types.add(Condition.class);
            arguments.add(Condition.matchTime(edu.wpi.first.units.Units.Seconds.of(1)));
        }
        switch (lead) {
            case "fraction" -> { types.add(double.class); arguments.add(0.5); }
            case "window" -> {
                types.add(double.class);
                types.add(double.class);
                arguments.add(0.2);
                arguments.add(0.8);
            }
            default -> { }
        }
        switch (form) {
            case "command" -> { types.add(Object.class); arguments.add(Commands.none()); }
            case "runnable" -> { types.add(Runnable.class); arguments.add((Runnable) () -> { }); }
            case "booleanSupplier" -> {
                types.add(BooleanSupplier.class);
                arguments.add((BooleanSupplier) () -> true);
            }
            case "commandSupplier" -> {
                types.add(java.util.function.Supplier.class);
                arguments.add((java.util.function.Supplier<Command>) Commands::none);
            }
            case "declaredFactory" -> {
                types.add(java.util.function.Supplier.class);
                types.add(Object[].class);
                arguments.add((java.util.function.Supplier<Command>) Commands::none);
                arguments.add(new edu.wpi.first.wpilibj2.command.Subsystem[] {
                    new edu.wpi.first.wpilibj2.command.Subsystem() { }});
            }
            case "window" -> {
                types.add(Runnable.class);
                types.add(Runnable.class);
                arguments.add((Runnable) () -> { });
                arguments.add((Runnable) () -> { });
            }
            case "setlist" -> {
                types.add(Setlist.class);
                arguments.add(new Setlist().then(() -> { }));
            }
            default -> throw new AssertionError("no form " + form);
        }
        Method found = target.getClass().getMethod(method, types.toArray(Class<?>[]::new));
        assertInstanceOf(target.getClass(), found.invoke(target, arguments.toArray()));
    }

    private static void callMember(String method, Object step) {
        Setlist list = Setlist.named("members").drive(route());
        Object other = Commands.none();
        switch (method) {
            case "sequence" -> list.sequence(step, other);
            case "parallel" -> list.parallel(step, other);
            case "race" -> list.race(step, other);
            case "deadline" -> list.deadline(step, other);
            case "when" -> list.when(() -> true, step);
            case "otherwise" -> list.when(() -> true, other).otherwise(step);
            default -> throw new AssertionError("no member verb " + method);
        }
    }

    private static JsonObject table() {
        try {
            return JsonParser.parseString(Files.readString(TABLE)).getAsJsonObject();
        } catch (IOException e) {
            throw new AssertionError("read " + TABLE, e);
        }
    }
}
