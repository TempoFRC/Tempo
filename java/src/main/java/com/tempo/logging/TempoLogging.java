package com.tempo.logging;

import com.tempo.internal.LogWiring;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import java.util.EnumSet;
import java.util.Objects;
import java.util.Set;
import java.util.function.Consumer;

/**
 * what Tempo logs, and where it goes. Nothing is logged until a team asks: each item goes to a
 * consumer the team gives it, and an item with no consumer costs nothing, since Tempo neither
 * computes it nor hands it across from the core.
 *
 * <pre>{@code
 * TempoLogging.pose(p -> Logger.recordOutput("Tempo/Pose", p))
 *     .path(p -> Logger.recordOutput("Tempo/Path", p))
 *     .warnings(w -> alert.setText(w.message()))
 *     .apply();
 * }</pre>
 *
 * <p>{@link #everything(String, TempoLogSink)} wires every item to one sink under a prefix,
 * with the keys the key table documents; {@link Builder#except(Item...)} leaves items out, and
 * consumers added on top run beside the sink:
 *
 * <pre>{@code
 * TempoLogging.everything("Tempo", sink).except(TempoLogging.TIMING).apply();
 * }</pre>
 *
 * <p>Values arrive as WPILib types or small Tempo records, on the robot loop, except
 * {@code calibration}, which arrives on the calibration's worker thread. Per-loop items
 * ({@code pose}, {@code plannedPose}, {@code target}, {@code error}, {@code speeds},
 * {@code plannedSpeeds}, {@code timing}) arrive once each loop a route runs; {@code path}
 * when the plan changes; {@code zones} when the leg changes; {@code state} when it changes;
 * {@code prePlan} when the warmed auto's pre-planning moves; {@code calibration} as each
 * calibration routine ends; the rest as they happen.
 * {@link Builder#apply()} takes effect for routes that start after it; {@code connects},
 * {@code prePlan} and {@code calibration} belong to no route and use the consumers installed
 * when each event happens.
 */
public final class TempoLogging {

    private TempoLogging() {}

    /** one thing Tempo can log. */
    public enum Item {
        /** the robot's pose. */
        POSE,
        /** where the plan expects the robot now. */
        PLANNED_POSE,
        /** the planned path. */
        PATH,
        /** the current leg's target. */
        TARGET,
        /** the planned pose seen from the robot. */
        ERROR,
        /** the commanded speeds. */
        SPEEDS,
        /** the planned speeds. */
        PLANNED_SPEEDS,
        /** replans, and why. */
        REPLANS,
        /** connecting drives. */
        CONNECTS,
        /** legs that gave up. */
        GIVE_UPS,
        /** commands the route started. */
        COMMANDS,
        /** rotation rules taking over the heading. */
        ROTATION_EVENTS,
        /** legs ending, with their final error. */
        ARRIVALS,
        /** warnings. */
        WARNINGS,
        /** the running auto, route and leg. */
        STATE,
        /** the zones the current leg's plan was made around. */
        ZONES,
        /** what each loop cost. */
        TIMING,
        /** the warmed auto's pre-planning. */
        PRE_PLAN,
        /** what a calibration measured. */
        CALIBRATION
    }

    /** the robot's pose. */
    public static final Item POSE = Item.POSE;
    /** where the plan expects the robot now. */
    public static final Item PLANNED_POSE = Item.PLANNED_POSE;
    /** the planned path. */
    public static final Item PATH = Item.PATH;
    /** the current leg's target. */
    public static final Item TARGET = Item.TARGET;
    /** the planned pose seen from the robot. */
    public static final Item ERROR = Item.ERROR;
    /** the commanded speeds. */
    public static final Item SPEEDS = Item.SPEEDS;
    /** the planned speeds. */
    public static final Item PLANNED_SPEEDS = Item.PLANNED_SPEEDS;
    /** replans, and why. */
    public static final Item REPLANS = Item.REPLANS;
    /** connecting drives. */
    public static final Item CONNECTS = Item.CONNECTS;
    /** legs that gave up. */
    public static final Item GIVE_UPS = Item.GIVE_UPS;
    /** commands the route started. */
    public static final Item COMMANDS = Item.COMMANDS;
    /** rotation rules taking over the heading. */
    public static final Item ROTATION_EVENTS = Item.ROTATION_EVENTS;
    /** legs ending, with their final error. */
    public static final Item ARRIVALS = Item.ARRIVALS;
    /** warnings. */
    public static final Item WARNINGS = Item.WARNINGS;
    /** the running auto, route and leg. */
    public static final Item STATE = Item.STATE;
    /** the zones the current leg's plan was made around. */
    public static final Item ZONES = Item.ZONES;
    /** what each loop cost. */
    public static final Item TIMING = Item.TIMING;
    /** the warmed auto's pre-planning. */
    public static final Item PRE_PLAN = Item.PRE_PLAN;
    /** what a calibration measured. */
    public static final Item CALIBRATION = Item.CALIBRATION;

    /**
     * log the robot's pose each loop, as the pose getter answered it.
     *
     * @param consumer receives the robot's field-frame pose
     * @return a new Builder with this item added
     */
    public static Builder pose(Consumer<Pose2d> consumer) {
        return new Builder().pose(consumer);
    }

    /**
     * log where the plan expects the robot each loop while a leg drives.
     *
     * @param consumer receives the planned field-frame pose
     * @return a new Builder with this item added
     */
    public static Builder plannedPose(Consumer<Pose2d> consumer) {
        return new Builder().plannedPose(consumer);
    }

    /**
     * log the planned path each time the plan changes, 250 poses.
     *
     * @param consumer receives the planned path, field frame
     * @return a new Builder with this item added
     */
    public static Builder path(Consumer<Pose2d[]> consumer) {
        return new Builder().path(consumer);
    }

    /**
     * log the current leg's target each loop.
     *
     * @param consumer receives the current leg's target, field frame
     * @return a new Builder with this item added
     */
    public static Builder target(Consumer<Pose2d> consumer) {
        return new Builder().target(consumer);
    }

    /**
     * log the planned pose seen from the robot each loop while a leg drives.
     *
     * @param consumer receives the planned pose relative to the robot's pose
     * @return a new Builder with this item added
     */
    public static Builder error(Consumer<Transform2d> consumer) {
        return new Builder().error(consumer);
    }

    /**
     * log the robot-relative speeds Tempo commands each loop.
     *
     * @param consumer receives the commanded robot-relative speeds
     * @return a new Builder with this item added
     */
    public static Builder speeds(Consumer<ChassisSpeeds> consumer) {
        return new Builder().speeds(consumer);
    }

    /**
     * log the planned speeds each loop a route runs, robot-relative, zero while it holds the robot at rest.
     *
     * @param consumer receives the planned robot-relative speeds
     * @return a new Builder with this item added
     */
    public static Builder plannedSpeeds(Consumer<ChassisSpeeds> consumer) {
        return new Builder().plannedSpeeds(consumer);
    }

    /**
     * log each replan, why it was asked for, and whether its plan installed.
     *
     * @param consumer receives each replan
     * @return a new Builder with this item added
     */
    public static Builder replans(Consumer<TempoReplan> consumer) {
        return new Builder().replans(consumer);
    }

    /**
     * log each connecting drive before a Setlist route.
     *
     * @param consumer receives each connecting drive
     * @return a new Builder with this item added
     */
    public static Builder connects(Consumer<TempoConnect> consumer) {
        return new Builder().connects(consumer);
    }

    /**
     * log each leg that gives up.
     *
     * @param consumer receives each leg that gives up
     * @return a new Builder with this item added
     */
    public static Builder giveUps(Consumer<TempoGiveUp> consumer) {
        return new Builder().giveUps(consumer);
    }

    /**
     * log each command the route starts.
     *
     * @param consumer receives each command the route starts
     * @return a new Builder with this item added
     */
    public static Builder commands(Consumer<TempoCommandEvent> consumer) {
        return new Builder().commands(consumer);
    }

    /**
     * log each rotation rule that takes over the heading.
     *
     * @param consumer receives each rotation event
     * @return a new Builder with this item added
     */
    public static Builder rotationEvents(Consumer<TempoRotationEvent> consumer) {
        return new Builder().rotationEvents(consumer);
    }

    /**
     * log each leg's end with its final error.
     *
     * @param consumer receives each leg's end
     * @return a new Builder with this item added
     */
    public static Builder arrivals(Consumer<TempoArrival> consumer) {
        return new Builder().arrivals(consumer);
    }

    /**
     * log each warning the route's runtime prints.
     *
     * @param consumer receives each warning
     * @return a new Builder with this item added
     */
    public static Builder warnings(Consumer<TempoWarning> consumer) {
        return new Builder().warnings(consumer);
    }

    /**
     * log the running auto, route, leg and phase each time one changes.
     *
     * @param consumer receives the auto's state as it changes
     * @return a new Builder with this item added
     */
    public static Builder state(Consumer<TempoState> consumer) {
        return new Builder().state(consumer);
    }

    /**
     * log the zones the current leg's plan was made around each time the leg changes.
     *
     * @param consumer receives the zones, field frame
     * @return a new Builder with this item added
     */
    public static Builder zones(Consumer<TempoZone[]> consumer) {
        return new Builder().zones(consumer);
    }

    /**
     * log what each loop of a route cost.
     *
     * @param consumer receives each loop's timing
     * @return a new Builder with this item added
     */
    public static Builder timing(Consumer<TempoTiming> consumer) {
        return new Builder().timing(consumer);
    }

    /**
     * log how the warmed auto's pre-planning stands each time it moves while disabled.
     *
     * @param consumer receives the pre-planning progress
     * @return a new Builder with this item added
     */
    public static Builder prePlan(Consumer<TempoPrePlan> consumer) {
        return new Builder().prePlan(consumer);
    }

    /**
     * log what a calibration measured each time one of its routines ends, and as it ends.
     *
     * @param consumer receives the calibration result
     * @return a new Builder with this item added
     */
    public static Builder calibration(Consumer<com.tempo.TempoCalibrationResult> consumer) {
        return new Builder().calibration(consumer);
    }

    /**
     * stop printing, or print again, the console lines of warnings with {@code code}, such as
     * {@link TempoWarning.Code#CROSSING_FAILED}. A silenced warning still arrives at
     * {@link Builder#warnings(Consumer)} and at a sink. A {@link TempoWarning.Code#WORKER_FAULT}
     * line prints regardless, since the auto stops. Takes effect at once, for every route.
     *
     * @param code the kind of warning
     * @param silence true to stop printing its lines, false to print them again
     */
    public static void silence(TempoWarning.Code code, boolean silence) {
        com.tempo.internal.ConsoleSettings.setSilenced(Objects.requireNonNull(code, "code"), silence);
    }

    /**
     * stop printing, or print again, every {@code [Tempo]} console line except errors that end a
     * route or the auto, the calibration report, and the refusals Tempo prints at start-up when
     * the robot runs another WPILib. Logged items, warnings among them, still arrive at their consumers and sinks.
     * Takes effect at once.
     *
     * @param silence true to stop printing, false to print again
     */
    public static void silenceConsole(boolean silence) {
        com.tempo.internal.ConsoleSettings.setQuiet(silence);
    }

    /**
     * log every item to {@code sink} under {@code prefix}, with the keys the key table
     * documents, such as {@code <prefix>/Pose} and {@code <prefix>/Replans/Reason}.
     *
     * @param prefix the key prefix, such as {@code Tempo}; a trailing slash is dropped
     * @param sink where every item is written
     * @return a new Builder logging every item to {@code sink}
     */
    public static Builder everything(String prefix, TempoLogSink sink) {
        Objects.requireNonNull(prefix, "prefix");
        Objects.requireNonNull(sink, "sink");
        Builder builder = new Builder();
        builder.prefix = prefix.endsWith("/") ? prefix.substring(0, prefix.length() - 1) : prefix;
        builder.sink = sink;
        builder.sinkItems = EnumSet.allOf(Item.class);
        return builder;
    }

    /** stop logging: routes that start from now on log nothing. */
    public static void off() {
        LogWiring.install(LogWiring.NONE);
    }

    /**
     * the items to log and where each goes. Each item method adds a consumer; an item given two
     * runs both, in the order they were added.
     */
    public static final class Builder {
        private final Consumer<?>[] consumers = new Consumer<?>[LogWiring.ITEMS];
        private String prefix;
        private TempoLogSink sink;
        private Set<Item> sinkItems = EnumSet.noneOf(Item.class);

        private Builder() {}

        @SuppressWarnings({"unchecked", "rawtypes"})
        private Builder add(Item item, Consumer<?> consumer) {
            Objects.requireNonNull(consumer, "consumer");
            Consumer existing = consumers[item.ordinal()];
            consumers[item.ordinal()] = existing == null ? consumer : existing.andThen(consumer);
            return this;
        }

        /**
         * also log the robot's pose to {@code consumer}.
         *
         * @param consumer receives the robot's field-frame pose
         * @return this Builder, for chaining
         */
        public Builder pose(Consumer<Pose2d> consumer) {
            return add(Item.POSE, consumer);
        }

        /**
         * also log the planned pose to {@code consumer}.
         *
         * @param consumer receives the planned field-frame pose
         * @return this Builder, for chaining
         */
        public Builder plannedPose(Consumer<Pose2d> consumer) {
            return add(Item.PLANNED_POSE, consumer);
        }

        /**
         * also log the planned path to {@code consumer}.
         *
         * @param consumer receives the planned path, field frame
         * @return this Builder, for chaining
         */
        public Builder path(Consumer<Pose2d[]> consumer) {
            return add(Item.PATH, consumer);
        }

        /**
         * also log the current leg's target to {@code consumer}.
         *
         * @param consumer receives the current leg's target, field frame
         * @return this Builder, for chaining
         */
        public Builder target(Consumer<Pose2d> consumer) {
            return add(Item.TARGET, consumer);
        }

        /**
         * also log the tracking error to {@code consumer}.
         *
         * @param consumer receives the planned pose relative to the robot's pose
         * @return this Builder, for chaining
         */
        public Builder error(Consumer<Transform2d> consumer) {
            return add(Item.ERROR, consumer);
        }

        /**
         * also log the commanded speeds to {@code consumer}.
         *
         * @param consumer receives the commanded robot-relative speeds
         * @return this Builder, for chaining
         */
        public Builder speeds(Consumer<ChassisSpeeds> consumer) {
            return add(Item.SPEEDS, consumer);
        }

        /**
         * also log the planned speeds to {@code consumer}.
         *
         * @param consumer receives the planned robot-relative speeds
         * @return this Builder, for chaining
         */
        public Builder plannedSpeeds(Consumer<ChassisSpeeds> consumer) {
            return add(Item.PLANNED_SPEEDS, consumer);
        }

        /**
         * also log replans to {@code consumer}.
         *
         * @param consumer receives each replan
         * @return this Builder, for chaining
         */
        public Builder replans(Consumer<TempoReplan> consumer) {
            return add(Item.REPLANS, consumer);
        }

        /**
         * also log connecting drives to {@code consumer}.
         *
         * @param consumer receives each connecting drive
         * @return this Builder, for chaining
         */
        public Builder connects(Consumer<TempoConnect> consumer) {
            return add(Item.CONNECTS, consumer);
        }

        /**
         * also log legs that give up to {@code consumer}.
         *
         * @param consumer receives each leg that gives up
         * @return this Builder, for chaining
         */
        public Builder giveUps(Consumer<TempoGiveUp> consumer) {
            return add(Item.GIVE_UPS, consumer);
        }

        /**
         * also log the commands the route starts to {@code consumer}.
         *
         * @param consumer receives each command the route starts
         * @return this Builder, for chaining
         */
        public Builder commands(Consumer<TempoCommandEvent> consumer) {
            return add(Item.COMMANDS, consumer);
        }

        /**
         * also log rotation events to {@code consumer}.
         *
         * @param consumer receives each rotation event
         * @return this Builder, for chaining
         */
        public Builder rotationEvents(Consumer<TempoRotationEvent> consumer) {
            return add(Item.ROTATION_EVENTS, consumer);
        }

        /**
         * also log leg ends to {@code consumer}.
         *
         * @param consumer receives each leg's end
         * @return this Builder, for chaining
         */
        public Builder arrivals(Consumer<TempoArrival> consumer) {
            return add(Item.ARRIVALS, consumer);
        }

        /**
         * also log warnings to {@code consumer}.
         *
         * @param consumer receives each warning
         * @return this Builder, for chaining
         */
        public Builder warnings(Consumer<TempoWarning> consumer) {
            return add(Item.WARNINGS, consumer);
        }

        /**
         * also log the auto's state to {@code consumer}.
         *
         * @param consumer receives the auto's state as it changes
         * @return this Builder, for chaining
         */
        public Builder state(Consumer<TempoState> consumer) {
            return add(Item.STATE, consumer);
        }

        /**
         * also log the zones in use to {@code consumer}.
         *
         * @param consumer receives the zones, field frame
         * @return this Builder, for chaining
         */
        public Builder zones(Consumer<TempoZone[]> consumer) {
            return add(Item.ZONES, consumer);
        }

        /**
         * also log loop timing to {@code consumer}.
         *
         * @param consumer receives each loop's timing
         * @return this Builder, for chaining
         */
        public Builder timing(Consumer<TempoTiming> consumer) {
            return add(Item.TIMING, consumer);
        }

        /**
         * also log pre-planning to {@code consumer}.
         *
         * @param consumer receives the pre-planning progress
         * @return this Builder, for chaining
         */
        public Builder prePlan(Consumer<TempoPrePlan> consumer) {
            return add(Item.PRE_PLAN, consumer);
        }

        /**
         * also log what a calibration measured to {@code consumer}: the result so far each time
         * one of its routines ends, and once more as it ends.
         *
         * @param consumer receives the calibration result
         * @return this Builder, for chaining
         */
        public Builder calibration(Consumer<com.tempo.TempoCalibrationResult> consumer) {
            return add(Item.CALIBRATION, consumer);
        }

        /**
         * leave {@code items} out of what {@link TempoLogging#everything(String, TempoLogSink)}
         * writes to its sink. Consumers added for those items still run.
         *
         * @param items the items to leave out of the sink
         * @return this Builder, for chaining
         */
        public Builder except(Item... items) {
            for (Item item : items) {
                sinkItems.remove(Objects.requireNonNull(item, "item"));
            }
            return this;
        }

        /**
         * log these items from now on, in place of anything applied before. Routes already
         * running keep what they started with.
         */
        public void apply() {
            Consumer<?>[] wired = consumers.clone();
            if (sink != null) {
                SinkWiring.wire(prefix, sink, sinkItems, wired);
            }
            LogWiring.install(new LogWiring(wired));
        }
    }
}
