package com.tempo.internal.bindings;

import java.io.IOException;
import java.io.Writer;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.TreeMap;
import java.lang.reflect.Field;
import javax.annotation.processing.AbstractProcessor;
import javax.annotation.processing.ProcessingEnvironment;
import javax.annotation.processing.RoundEnvironment;
import javax.lang.model.SourceVersion;
import com.sun.source.tree.AnnotationTree;
import com.sun.source.tree.ClassTree;
import com.sun.source.tree.CompilationUnitTree;
import com.sun.source.tree.MethodTree;
import com.sun.source.tree.ModifiersTree;
import com.sun.source.tree.Tree;
import com.sun.source.tree.VariableTree;
import com.sun.source.util.TreePath;
import com.sun.source.util.TreePathScanner;
import com.sun.source.util.Trees;
import javax.lang.model.element.Element;
import javax.lang.model.element.ElementKind;
import javax.lang.model.element.ExecutableElement;
import javax.lang.model.element.TypeElement;
import javax.lang.model.type.TypeMirror;
import javax.tools.Diagnostic;
import javax.tools.FileObject;
import javax.tools.StandardLocation;

/**
 * checks {@code @TempoCommand} and {@code @TempoSensor} fields and methods and writes the list
 * the Tempo editor imports, {@code META-INF/tempo/bindings.json} in the class output:
 *
 * <pre>{@code
 * {
 *   "schema": "tempo.bindings/v1",
 *   "language": "java",
 *   "commands": [{"name": "intake", "owner": "frc.robot.Autos"},
 *                {"name": "score", "owner": "frc.robot.Autos", "call": true}],
 *   "sensors": [{"name": "hasPiece", "owner": "frc.robot.Autos", "call": true}]
 * }
 * }</pre>
 *
 * <p>{@code call} marks a method: generated code calls a command method for its command and
 * polls a sensor method through a supplier. A marked method takes no parameters; a command
 * method returns a {@code Command} and a sensor method a {@code boolean}.
 *
 * <p>each list is sorted by name, so the file changes only when a binding does. The
 * processor loads no WPILib class; it names {@code Command} and resolves it against the
 * classpath of the compilation it runs in.
 */
public final class BindingsProcessor extends AbstractProcessor {

    static final String COMMAND_ANNOTATION = "com.tempo.TempoCommand";
    static final String SENSOR_ANNOTATION = "com.tempo.TempoSensor";
    static final String COMMAND_TYPE = "edu.wpi.first.wpilibj2.command.Command";
    static final String SENSOR_TYPE = "java.util.function.BooleanSupplier";
    static final String MANIFEST_PATH = "META-INF/tempo/bindings.json";
    static final String SCHEMA = "tempo.bindings/v1";

    /** name -> binding, per kind; a name appears once or the compilation fails. */
    private final Map<String, Binding> commands = new TreeMap<>();
    private final Map<String, Binding> sensors = new TreeMap<>();
    private boolean failed;

    @Override
    public Set<String> getSupportedAnnotationTypes() {
        return Set.of(COMMAND_ANNOTATION, SENSOR_ANNOTATION);
    }

    @Override
    public SourceVersion getSupportedSourceVersion() {
        return SourceVersion.latestSupported();
    }

    @Override
    public boolean process(Set<? extends TypeElement> annotations, RoundEnvironment round) {
        rejectHiddenFields(round);
        for (TypeElement annotation : annotations) {
            String name = annotation.getQualifiedName().toString();
            boolean command = COMMAND_ANNOTATION.equals(name);
            if (!command && !SENSOR_ANNOTATION.equals(name)) {
                continue;
            }
            for (Element element : round.getElementsAnnotatedWith(annotation)) {
                record(element, command);
            }
        }
        if (round.processingOver() && !failed && !(commands.isEmpty() && sensors.isEmpty())) {
            writeManifest();
        }
        return false;
    }

    private static boolean supportsV3() {
        return BindingsProcessor.class.getClassLoader().getResource("com/tempo/internal/cmd3/Adapter.class") != null;
    }

    /** what the list records per name: the owning class, and whether generated code calls it. */
    private record Binding(String owner, boolean call) {}

    private void record(Element element, boolean command) {
        String annotation = command ? "@TempoCommand" : "@TempoSensor";
        boolean method = element.getKind() == ElementKind.METHOD;
        if (!method && element.getKind() != ElementKind.FIELD) {
            error(element, annotation + " marks a field or a method; " + element.getSimpleName()
                + " is a " + element.getKind().toString().toLowerCase(java.util.Locale.ROOT));
            return;
        }
        String name = element.getSimpleName().toString();
        String what = (method ? " method " : " field ") + name;
        TypeMirror type = element.asType();
        if (method) {
            ExecutableElement executable = (ExecutableElement) element;
            if (!executable.getParameters().isEmpty()) {
                error(element, annotation + what + " takes parameters; generated code calls it with"
                    + " none");
                return;
            }
            type = executable.getReturnType();
        }
        if (!command && method) {
            TypeMirror boxed = type.getKind().isPrimitive()
                ? processingEnv.getTypeUtils().boxedClass((javax.lang.model.type.PrimitiveType) type).asType()
                : type;
            if (!processingEnv.getTypeUtils().isSameType(boxed,
                    processingEnv.getElementUtils().getTypeElement("java.lang.Boolean").asType())) {
                error(element, annotation + what + " returns " + type + "; it must return boolean,"
                    + " the answer generated code polls");
                return;
            }
        } else {
            String required = command ? COMMAND_TYPE : SENSOR_TYPE;
            TypeElement coroutineCommand = processingEnv.getElementUtils().getTypeElement("org.wpilib.command3.Command");
            if (command && coroutineCommand != null && processingEnv.getTypeUtils().isAssignable(
                    processingEnv.getTypeUtils().erasure(type),
                    processingEnv.getTypeUtils().erasure(coroutineCommand.asType()))) {
                if (!supportsV3()) {
                    error(element, "[Tempo] v3 support needs WPILib 2027.0.0-alpha-7 or newer");
                    return;
                }
                required = coroutineCommand.getQualifiedName().toString();
            }
            TypeElement requiredType = processingEnv.getElementUtils().getTypeElement(required);
            if (requiredType == null) {
                error(element, annotation + " needs " + required + " on the classpath, and this"
                    + " compilation cannot see it");
                return;
            }
            TypeMirror wanted = processingEnv.getTypeUtils().erasure(requiredType.asType());
            if (!processingEnv.getTypeUtils().isAssignable(processingEnv.getTypeUtils().erasure(type), wanted)) {
                error(element, annotation + what + (method ? " returns " : " is a ") + type
                    + "; it must " + (method ? "return" : "be") + " a " + requiredType.getSimpleName()
                    + " (" + required + ")"
                    + (command ? ", the command generated code schedules"
                               : ", the predicate generated code polls"));
                return;
            }
        }
        Map<String, Binding> names = command ? commands : sensors;
        String owner = ((TypeElement) element.getEnclosingElement()).getQualifiedName().toString();
        Binding earlier = names.putIfAbsent(name, new Binding(owner, method));
        if (earlier != null) {
            error(element, "another " + annotation + " is already named " + name + " (in "
                + earlier.owner() + "); the editor names " + (command ? "commands" : "sensors")
                + " by field or method name, so each must be unique");
        }
    }

    private void writeManifest() {
        StringBuilder json = new StringBuilder();
        json.append("{\n  \"schema\": \"").append(SCHEMA).append("\",\n")
            .append("  \"language\": \"java\",\n");
        appendList(json, "commands", commands);
        json.append(",\n");
        appendList(json, "sensors", sensors);
        json.append("\n}\n");
        try {
            FileObject file = processingEnv.getFiler().createResource(
                StandardLocation.CLASS_OUTPUT, "", MANIFEST_PATH);
            try (Writer out = file.openWriter()) {
                out.write(json.toString());
            }
        } catch (IOException e) {
            processingEnv.getMessager().printMessage(Diagnostic.Kind.ERROR,
                "Tempo could not write " + MANIFEST_PATH + ": " + e.getMessage());
        }
    }

    private static void appendList(StringBuilder json, String key, Map<String, Binding> names) {
        json.append("  \"").append(key).append("\": [");
        List<Map.Entry<String, Binding>> entries = List.copyOf(names.entrySet());
        for (int i = 0; i < entries.size(); i++) {
            // names are Java identifiers and owners qualified names: nothing to escape.
            Binding binding = entries.get(i).getValue();
            json.append(i == 0 ? "\n" : ",\n").append("    {\"name\": \"")
                .append(entries.get(i).getKey()).append("\", \"owner\": \"")
                .append(binding.owner()).append('"')
                .append(binding.call() ? ", \"call\": true}" : "}");
        }
        json.append(entries.isEmpty() ? "]" : "\n  ]");
    }

    /**
     * annotation processing never reaches members of anonymous and local classes, so a Tempo
     * annotation there would be dropped without a word. javac's tree API does reach them;
     * this walks each new source and rejects one. javac runs the processor only when a Tempo
     * annotation appears where processing can see it, so a compilation whose only ones are
     * hidden this way is not checked, and neither is one on a compiler without the tree API
     * (an IDE's own). Such a field is then missing from the editor's list.
     */
    private void rejectHiddenFields(RoundEnvironment round) {
        Trees trees = javacTrees();
        if (trees == null) {
            return;
        }
        for (Element root : round.getRootElements()) {
            TreePath path = trees.getPath(root);
            if (path == null) {
                continue;
            }
            CompilationUnitTree unit = path.getCompilationUnit();
            // read-only and syntactic: resolving elements from these trees before javac has
            // attributed them disturbs its own later passes (a record's compact constructor
            // then fails to compile), so a class counts as hidden when its parent is neither
            // a class nor the file, and a marker is matched by its written name.
            new TreePathScanner<Void, Void>() {
                @Override
                public Void visitClass(ClassTree tree, Void unused) {
                    Tree parent = getCurrentPath().getParentPath().getLeaf();
                    boolean hidden = !(parent instanceof ClassTree || parent instanceof CompilationUnitTree);
                    if (hidden) {
                        for (Tree member : tree.getMembers()) {
                            if (member instanceof VariableTree field) {
                                reportHidden(trees, unit, member, field.getModifiers(), field.getName());
                            } else if (member instanceof MethodTree method) {
                                reportHidden(trees, unit, member, method.getModifiers(), method.getName());
                            }
                        }
                    }
                    return super.visitClass(tree, unused);
                }
            }.scan(path, null);
        }
    }

    private void reportHidden(Trees trees, CompilationUnitTree unit, Tree member,
            ModifiersTree modifiers, CharSequence name) {
        for (AnnotationTree annotation : modifiers.getAnnotations()) {
            String written = annotation.getAnnotationType().toString();
            String simple = written.substring(written.lastIndexOf('.') + 1);
            boolean tempo = written.equals(simple) || written.startsWith("com.tempo.");
            if (tempo && (simple.equals("TempoCommand") || simple.equals("TempoSensor"))) {
                failed = true;
                trees.printMessage(Diagnostic.Kind.ERROR, "@" + simple + " " + name
                    + " sits in an anonymous or local class, which no other code can name; move it"
                    + " to the class that holds the generated autos", member, unit);
            }
        }
    }

    /**
     * the tree API for this compilation. Gradle hands an incremental processor its own
     * environment wrapped around javac's, which {@code Trees.instance} refuses; the javac
     * environment is found by following the wrapper's {@code ProcessingEnvironment} field,
     * a few levels at most. Null on a compiler that has no tree API.
     */
    private Trees javacTrees() {
        ProcessingEnvironment env = processingEnv;
        for (int depth = 0; depth < 4 && env != null; depth++) {
            try {
                return Trees.instance(env);
            } catch (IllegalArgumentException wrapped) {
                env = wrappedEnvironment(env);
            }
        }
        return null;
    }

    private static ProcessingEnvironment wrappedEnvironment(ProcessingEnvironment env) {
        for (Class<?> type = env.getClass(); type != null; type = type.getSuperclass()) {
            for (Field field : type.getDeclaredFields()) {
                if (ProcessingEnvironment.class.isAssignableFrom(field.getType())) {
                    try {
                        field.setAccessible(true);
                        return (ProcessingEnvironment) field.get(env);
                    } catch (ReflectiveOperationException | RuntimeException inaccessible) {
                        return null;
                    }
                }
            }
        }
        return null;
    }

    private void error(Element element, String message) {
        failed = true;
        processingEnv.getMessager().printMessage(Diagnostic.Kind.ERROR, message, element);
    }
}
