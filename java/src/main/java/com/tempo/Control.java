package com.tempo;

import edu.wpi.first.math.kinematics.ChassisSpeeds;

import java.util.Objects;
import java.util.function.UnaryOperator;
import java.util.function.Supplier;

/**
 * standard trajectory control with optional custom-controller and output-filter hooks.
 *
 * <p>Holonomic drivetrains use timed velocity feedforward and PID. Tank drivetrains
 * resolve to RAMSETE when the route is lowered. Tempo owns planning, replanning,
 * and completion even when a hook supplies the output command.
 */
public final class Control {
    /** Drivetrain-specific native implementations; names are serialized. */
    public enum Base {
        /** timed feedforward and PID, for holonomic drivetrains. */
        TRAJECTORY,
        /** RAMSETE, for differential drivetrains. */
        DIFFERENTIAL
    }

    private final Base base;
    private final boolean resolveDrivetrain;
    private final double trackM;
    private final PathFollower hook;
    private final Supplier<? extends PathFollower> factory;

    private Control(Base base, boolean resolveDrivetrain, double trackM, PathFollower hook) {
        this(base, resolveDrivetrain, trackM, hook, null);
    }

    private Control(Base base, boolean resolveDrivetrain, double trackM, PathFollower hook,
                    Supplier<? extends PathFollower> factory) {
        this.base = Objects.requireNonNull(base, "base");
        this.resolveDrivetrain = resolveDrivetrain;
        this.trackM = trackM;
        this.hook = hook;
        this.factory = factory;
    }

    static Control ofBase(Base base, double reservedScalar, double trackM) {
        return new Control(base, false, trackM, null);
    }

    /**
     * timed feedforward and PID, with automatic RAMSETE resolution for tank drivetrains.
     *
     * @return the standard control
     */
    public static Control standard() {
        return new Control(Base.TRAJECTORY, true, 0.0, null);
    }

    /**
     * Replace the output command with a caller-supplied robot-relative controller.
     * Its output is exempt from Tempo's leg limits. Motion prediction and native
     * commands use that output; suggestions keep their own slew history.
     * The controller is responsible for its own bounds.
     *
     * @param follower computes the robot-relative command each tick
     * @return a control that drives with {@code follower}
     */
    public static Control custom(PathFollower follower) {
        return new Control(Base.TRAJECTORY, false, 0.0,
                           Objects.requireNonNull(follower, "follower"));
    }

    /**
     * Create an independent controller for each driving leg, including repeated runs.
     * Its output has the same limit exemption as {@link #custom(PathFollower)}.
     *
     * @param factory called for each driving leg, and each run, to make its controller
     * @return a control that makes a fresh controller for each leg
     */
    public static Control custom(Supplier<? extends PathFollower> factory) {
        return new Control(Base.TRAJECTORY, false, 0.0, null, Objects.requireNonNull(factory, "factory"));
    }

    /**
     * Transform the built-in or custom controller's robot-relative output each tick.
     * The result is exempt from Tempo's leg limits. Motion prediction and native
     * commands use that output; suggestions keep their own slew history.
     * The filter is responsible for its own bounds.
     *
     * @param filter transforms the robot-relative output each tick
     * @return a new control with {@code filter} applied to its output
     */
    public Control thenFilter(UnaryOperator<ChassisSpeeds> filter) {
        Objects.requireNonNull(filter, "filter");
        if (factory == null) {
            return new Control(base, resolveDrivetrain, trackM, filtered(hook, filter));
        }
        return new Control(base, resolveDrivetrain, trackM, null, () -> filtered(hook(), filter));
    }

    private static PathFollower filtered(PathFollower inner, UnaryOperator<ChassisSpeeds> filter) {
        return new PathFollower() {
            @Override public void initialize(ControlContext ctx) { if (inner != null) inner.initialize(ctx); }
            @Override public void reset(ControlContext ctx) { if (inner != null) inner.reset(ctx); }
            @Override public void end(boolean interrupted) { if (inner != null) inner.end(interrupted); }
            @Override public ChassisSpeeds compute(ControlContext ctx) {
                return filter.apply(inner == null ? ctx.suggested() : inner.compute(ctx));
            }
        };
    }

    Base resolvedBase() {
        return resolvedBase(Tempo.isReady() && Tempo.config().isDifferential());
    }

    /** the base this control runs on a differential drivetrain or, when false, any other. */
    Base resolvedBase(boolean differentialDrive) {
        return resolveDrivetrain && differentialDrive ? Base.DIFFERENTIAL : base;
    }

    /** Tank heading follows the path tangent instead of the authored rotation profile. */
    boolean isHeadingCoupled() {
        return resolvedBase() == Base.DIFFERENTIAL;
    }

    /** Native codes retain their original values across the C ABI. */
    byte kindCode() {
        return switch (resolvedBase()) {
            case TRAJECTORY -> (byte) 0;
            case DIFFERENTIAL -> (byte) 2;
        };
    }

    /** Reserved scalar in the serialized route and native configuration. */
    double scalar() { return 0.0; }

    double trackM() { return trackM; }
    Base base() { return base; }
    boolean hasHook() { return hook != null || factory != null; }

    /**
     * Acquire a controller for one activation, or null for built-in control.
     *
     * @return the controller for this activation, or {@code null} for built-in control
     */
    public PathFollower hook() {
        return factory == null ? hook : Objects.requireNonNull(factory.get(),
            "controller factory must return a follower");
    }
}
