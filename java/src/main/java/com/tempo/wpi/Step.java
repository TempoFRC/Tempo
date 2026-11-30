package com.tempo.wpi;

import com.tempo.Bias;
import com.tempo.Composer;
import com.tempo.PoseSupplier;
import com.tempo.Tempo;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import java.util.function.Supplier;

/**
 * one step of a {@link Setlist}: a {@link Composer} path, a nested {@code Setlist}, a path
 * run with its own commands, {@link #drive(Composer)}, or a drive to one target,
 * {@link #to(Pose2d)}. Group and branch verbs also take an ordinary WPILib command as it is.
 */
public interface Step {

    /**
     * a path run with commands of its own, for a group or a branch; the same commands
     * {@link Setlist#drive(Composer)} takes, written after this.
     *
     * <pre>{@code
     * .deadline(Step.drive(toCoralMark).at(1).run(Condition.progress(0.75), intake.deploy()),
     *           superstructure.stow())
     * }</pre>
     *
     * <p>A group or branch fixes the step when it is passed; it can be passed again, and a
     * command added to it afterwards throws.
     *
     * @param path the path to drive
     * @return a new DriveStep that drives {@code path}
     */
    static DriveStep drive(Composer path) {
        return new DriveStep(path);
    }

    /**
     * a drive from wherever the robot is to {@code target}, arriving facing its heading, for a
     * group or a branch; the step {@link Setlist#to(Pose2d)} adds, with the same commands
     * written after this.
     *
     * <pre>{@code
     * .deadline(Step.to(STATION).run(0.75, intake.deploy()), superstructure.stow())
     * }</pre>
     *
     * @param target the pose to drive to
     * @return a new DriveStep that drives to {@code target}
     */
    static DriveStep to(Pose2d target) {
        return new DriveStep(Tempo.to(target));
    }

    /**
     * a drive from wherever the robot is to {@code target}, with no heading required there. See
     * {@link #to(Pose2d)}.
     *
     * @param target the point to drive to, in meters
     * @return a new DriveStep that drives to {@code target}
     */
    static DriveStep to(Translation2d target) {
        return new DriveStep(Tempo.to(target));
    }

    /**
     * a drive from wherever the robot is to ({@code x}, {@code y}), with no heading required
     * there. See {@link #to(Pose2d)}.
     *
     * @param x the target's x, in meters
     * @param y the target's y, in meters
     * @return a new DriveStep that drives to the point
     */
    static DriveStep to(double x, double y) {
        return new DriveStep(Tempo.to(x, y));
    }

    /**
     * a drive from wherever the robot is to ({@code x}, {@code y}), arriving facing
     * {@code heading}. See {@link #to(Pose2d)}.
     *
     * @param x the target's x, in meters
     * @param y the target's y, in meters
     * @param heading the heading to arrive facing
     * @return a new DriveStep that drives to the pose
     */
    static DriveStep to(double x, double y, Rotation2d heading) {
        return new DriveStep(Tempo.to(x, y, heading));
    }

    /**
     * {@link #to(Pose2d)} with the curve shaped by {@code bias}.
     *
     * @param target the pose to drive to
     * @param bias the direction the robot arrives from, and its reach
     * @return a new DriveStep that drives to {@code target}
     */
    static DriveStep to(Pose2d target, Bias bias) {
        return new DriveStep(Tempo.to(target, bias));
    }

    /**
     * {@link #to(Translation2d)} with the curve shaped by {@code bias}.
     *
     * @param target the point to drive to, in meters
     * @param bias the direction the robot arrives from, and its reach
     * @return a new DriveStep that drives to {@code target}
     */
    static DriveStep to(Translation2d target, Bias bias) {
        return new DriveStep(Tempo.to(target, bias));
    }

    /**
     * {@link #to(double, double)} with the curve shaped by {@code bias}.
     *
     * @param x the target's x, in meters
     * @param y the target's y, in meters
     * @param bias the direction the robot arrives from, and its reach
     * @return a new DriveStep that drives to the point
     */
    static DriveStep to(double x, double y, Bias bias) {
        return new DriveStep(Tempo.to(x, y, bias));
    }

    /**
     * {@link #to(double, double, Rotation2d)} with the curve shaped by {@code bias}.
     *
     * @param x the target's x, in meters
     * @param y the target's y, in meters
     * @param heading the heading to arrive facing
     * @param bias the direction the robot arrives from, and its reach
     * @return a new DriveStep that drives to the pose
     */
    static DriveStep to(double x, double y, Rotation2d heading, Bias bias) {
        return new DriveStep(Tempo.to(x, y, heading, bias));
    }

    /**
     * a drive from wherever the robot is to the pose {@code target} answers as the step starts,
     * read once, in the field frame. See {@link Setlist#to(PoseSupplier)}.
     *
     * @param target answers the field-frame pose to drive to, read once as the step starts
     * @return a new DriveStep that drives to the supplied pose
     */
    static DriveStep to(PoseSupplier target) {
        return new DriveStep(Tempo.to(target));
    }

    /**
     * a drive from wherever the robot is to the point {@code target} answers as the step
     * starts, with no heading required there. See {@link Setlist#to(PoseSupplier)}.
     *
     * @param target answers the field-frame point to drive to, read once as the step starts
     * @return a new DriveStep that drives to the supplied point
     */
    static DriveStep to(Supplier<Translation2d> target) {
        return new DriveStep(Tempo.to(target));
    }
}
