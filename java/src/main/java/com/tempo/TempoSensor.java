package com.tempo;

import java.lang.annotation.Documented;
import java.lang.annotation.ElementType;
import java.lang.annotation.Retention;
import java.lang.annotation.RetentionPolicy;
import java.lang.annotation.Target;

/**
 * marks a {@code BooleanSupplier} field, or a method that returns {@code boolean}, as a
 * sensor the Tempo editor offers by name: a robot-code condition that generated paths and
 * autos check, such as the one a leg ends early on through {@code Composer.endWhen(...)}. A
 * WPILib {@code Trigger} is a {@code BooleanSupplier} and qualifies. Generated code passes a
 * marked field as it is and polls a marked method through {@code () -> hasPiece()}.
 *
 * <pre>{@code
 * @TempoSensor private final BooleanSupplier atSpeed = shooter::atSpeed;
 *
 * @TempoSensor
 * private boolean hasPiece() {
 *     return intake.hasPiece();
 * }
 * }</pre>
 *
 * <p>the field or method name is the name, and the processor checks the type, the empty
 * parameter list and uniqueness the way it does for {@link TempoCommand}.
 */
@Documented
@Retention(RetentionPolicy.CLASS)
@Target({ElementType.FIELD, ElementType.METHOD})
public @interface TempoSensor {}
