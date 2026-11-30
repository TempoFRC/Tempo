package com.tempo;

import edu.wpi.first.math.geometry.Rotation2d;
import java.util.function.Supplier;

/**
 * a field-frame heading read fresh every loop, such as a shot solver's answer, for
 * {@link Composer#aimTarget(HeadingSupplier)}. A lambda or method reference that
 * returns a {@link Rotation2d} converts to it:
 *
 * <pre>{@code
 * .aimTarget(0.2, 0.8, () -> shooter.solveHeading())
 * }</pre>
 *
 * <p>an existing {@code Supplier<Rotation2d>} variable is not a {@code HeadingSupplier},
 * but its {@code get} method converts as a method reference:
 *
 * <pre>{@code
 * Supplier<Rotation2d> solver = shooter::solveHeading;
 * .aimTarget(solver::get)
 * }</pre>
 *
 * <p>its own type, rather than {@code Supplier<Rotation2d>}, lets the same method
 * name also take a {@code Supplier<Translation2d>} live point: both suppliers erase
 * to one Java type. A {@code null} result leaves the leg's planned heading in charge
 * for that loop.
 */
@FunctionalInterface
public interface HeadingSupplier extends Supplier<Rotation2d> {
}
