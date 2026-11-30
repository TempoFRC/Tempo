package com.tempo;

import edu.wpi.first.math.geometry.Pose2d;
import java.util.function.Supplier;

/**
 * a field-frame pose read once as a route's command starts, such as the scoring pose nearest
 * the robot, for {@link Composer#to(PoseSupplier)} and {@link Tempo#to(PoseSupplier)}. A lambda
 * or method reference that returns a {@link Pose2d} converts to it:
 *
 * <pre>{@code
 * Tempo.to(() -> Reef.nearestBranch(drive.getPose()))
 * }</pre>
 *
 * <p>an existing {@code Supplier<Pose2d>} variable is not a {@code PoseSupplier}, but its
 * {@code get} method converts as a method reference ({@code .to(pose::get)}).
 *
 * <p>its own type, rather than {@code Supplier<Pose2d>}, lets the same method name also take
 * a {@code Supplier<Translation2d>} point: both suppliers erase to one Java type. A {@code null}
 * answer, or a supplier that throws, fails the drive.
 */
@FunctionalInterface
public interface PoseSupplier extends Supplier<Pose2d> {
}
