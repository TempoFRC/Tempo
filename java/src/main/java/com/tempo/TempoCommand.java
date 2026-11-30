package com.tempo;

import java.lang.annotation.Documented;
import java.lang.annotation.ElementType;
import java.lang.annotation.Retention;
import java.lang.annotation.RetentionPolicy;
import java.lang.annotation.Target;

/**
 * marks a {@code Command} field, or a method that returns one, as a command the Tempo editor
 * offers by name. The field or method name is the name: generated code refers to a field by
 * that identifier and calls a method, so a rename or typo is a compile error.
 *
 * <pre>{@code
 * private final Superstructure superstructure = new Superstructure();
 * @TempoCommand private final Command intake = superstructure.intake();
 *
 * @TempoCommand
 * private Command score() {
 *     return superstructure.score();
 * }
 * }</pre>
 *
 * <p>give a marked field an initializer, as above. Generated autos placed as class fields or
 * at the top of a constructor run while the object is built, before a constructor body
 * assigns a field; a field assigned in the constructor is usable only from generated autos
 * placed in a method. A marked method is called where the generated autos use it, so it
 * returns a fresh command each time.
 *
 * <p>with Tempo's annotation processor on the build, the compiler rejects the annotation on
 * a field that is not a {@code Command}, on a method that takes parameters or returns
 * something else, and on a second field or method with the same name. The
 * processor writes the list the editor imports to {@code META-INF/tempo/bindings.json} in
 * the build output. Declare the field or method in the class that holds the generated autos,
 * where generated code can see it. Enable the processor in the robot project's
 * {@code build.gradle}:
 *
 * <pre>{@code
 * def tempoJson = new groovy.json.JsonSlurper().parseText(file("vendordeps/Tempo.json").text)
 * annotationProcessor "com.tempo:tempo-java:$tempoJson.version"
 * }</pre>
 */
@Documented
@Retention(RetentionPolicy.CLASS)
@Target({ElementType.FIELD, ElementType.METHOD})
public @interface TempoCommand {}
