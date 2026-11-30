package com.tempo.internal.commands;

/** Selects an adapter from the robot's commands and requirements without linking the other framework. */
public final class Frameworks {
    private static Framework selected;
    private static Framework v2;
    private static Framework v3;
    private static final Framework NONE = new NoFramework();

    private Frameworks() {}

    public static synchronized Framework get() {
        if (selected != null) return selected;
        if (present("edu.wpi.first.wpilibj2.command.CommandScheduler")) return adapter(false);
        if (present("org.wpilib.command3.Scheduler")) return adapter(true);
        return NONE;
    }

    /** A classpath fallback does not commit the robot to a framework before it supplies a type. */
    public static synchronized Framework forValue(Object value) {
        boolean isV2 = instance(value, "edu.wpi.first.wpilibj2.command.Command")
            || instance(value, "edu.wpi.first.wpilibj2.command.Subsystem");
        boolean isV3 = instance(value, "org.wpilib.command3.Command")
            || instance(value, "org.wpilib.command3.Mechanism");
        if (isV2 && isV3) throw conflict(value);
        if (!isV2 && !isV3) return get();
        Framework candidate = adapter(isV3);
        if (selected != null && selected != candidate) throw conflict(value);
        selected = candidate;
        return candidate;
    }

    public static synchronized Framework forCoroutine() {
        if (selected != null) return selected;
        if (present("org.wpilib.command3.Scheduler")) {
            selected = adapter(true);
            return selected;
        }
        return get();
    }

    private static IllegalArgumentException conflict(Object value) {
        return new IllegalArgumentException("[Tempo] Commands v2 and Commands v3 inputs conflict; got "
            + value.getClass().getName() + "; commands and drivetrain requirements must use one framework");
    }

    private static Framework adapter(boolean useV3) {
        Framework result = useV3 ? v3 : v2;
        if (result != null) return result;
        if (useV3) requireV3Api();
        String name = useV3 ? "com.tempo.internal.cmd3.Adapter" : "com.tempo.internal.cmd2.Adapter";
        try {
            result = (Framework) Class.forName(name).getConstructor().newInstance();
            if (useV3) v3 = result;
            else v2 = result;
            return result;
        } catch (ReflectiveOperationException e) {
            throw new IllegalStateException("[Tempo] command adapter unavailable: " + name, e);
        }
    }

    private static void requireV3Api() {
        try {
            Class<?> mechanism = Class.forName("org.wpilib.command3.Mechanism", false,
                Frameworks.class.getClassLoader());
            if (mechanism.isInterface() && Frameworks.class.getClassLoader()
                    .getResource("com/tempo/internal/cmd3/Adapter.class") != null) return;
        } catch (ClassNotFoundException ignored) {
            // Alpha-7 defines the requirement contract as an interface.
        }
        throw new IllegalStateException(
            "[Tempo] v3 support needs WPILib 2027.0.0-alpha-7 or newer");
    }

    private static boolean instance(Object value, String name) {
        try {
            return Class.forName(name, false, Frameworks.class.getClassLoader()).isInstance(value);
        } catch (ClassNotFoundException e) {
            return false;
        }
    }

    private static boolean present(String name) {
        try {
            Class.forName(name, false, Frameworks.class.getClassLoader());
            return true;
        } catch (ClassNotFoundException e) {
            return false;
        }
    }

    public static boolean accepts(Object command) {
        return command instanceof Lifecycle || forValue(command).accepts(command);
    }

    public static String requirementName(Object requirement) {
        // a subsystem's name is team code: a freeze on a helper stops, and the loop's says it
        if (com.tempo.internal.Background.onHelper()
                && !(requirement instanceof LocalRequirement)) {
            throw Lifecycle.notReadOnLoop();
        }
        return forValue(requirement).requirementName(requirement);
    }

    /**
     * whether {@code value} is of a type a command framework takes as a requirement. Selects no
     * framework, so asking about a plain function leaves the robot's framework undecided.
     */
    public static boolean isRequirement(Object value) {
        return value instanceof LocalRequirement
            || instance(value, "edu.wpi.first.wpilibj2.command.Subsystem")
            || instance(value, "org.wpilib.command3.Mechanism");
    }

    public static void validateRequirements(java.util.Collection<?> requirements) {
        for (Object requirement : requirements) {
            Framework framework = forValue(requirement);
            if (requirement == null || !framework.acceptsRequirement(requirement)) {
                throw new IllegalArgumentException("[Tempo] expected a requirement of the selected framework; got "
                    + (requirement == null ? "null" : requirement.getClass().getName()));
            }
        }
    }

    public static IllegalArgumentException wrongCommand(Object value) {
        return new IllegalArgumentException("[Tempo] expected a command of the selected framework; got "
            + (value == null ? "null" : value.getClass().getName()));
    }
}
