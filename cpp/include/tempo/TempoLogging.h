#pragma once

// what Tempo logs, and where it goes. No WPILib include: a consumer of poses
// or speeds takes WPILib types, matched by shape, and tempo/wpi/TempoLogging.h
// adds the WPILib sink. The poses and outlines an event carries read through
// tempo/wpi/Geometry.h. Mirrors Java `com.tempo.logging.TempoLogging`.

#include <cstdint>
#include <functional>
#include <initializer_list>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "tempo/TempoAuto.h"
#include "tempo/TempoCalibrationResult.h"
#include "tempo/Types.h"

namespace tempo {

/// a pose seen from another: `x_m` ahead, `y_m` to the left, `rotation_rad`
/// counterclockwise, the three numbers of a WPILib `Transform2d`.
struct Transform2d {
    /// how far ahead, in meters.
    double x_m = 0.0;
    /// how far to the left, in meters.
    double y_m = 0.0;
    /// the rotation, counterclockwise, in radians.
    double rotation_rad = 0.0;
    bool operator==(const Transform2d&) const = default;
};

/// a replan one of the route's legs asked for, and how it ended.
struct TempoReplan {
    /// why a leg asked for a new plan.
    enum class Reason {
        /// the robot was farther from the planned path than the replan threshold.
        OffPath,
        /// the robot was on its path but more than twice the replan threshold
        /// behind schedule.
        BehindSchedule,
        /// the pose estimate jumped farther than the robot can move in one loop.
        Relocalized,
        /// the leg started on a partial route made for speed and asked for its
        /// full route.
        FullRoute,
        /// the robot reached a point of a terrain crossing while a plan was
        /// being made.
        Crossing,
    };
    /// the leg, counting from 0.
    int leg = 0;
    /// why the leg asked for a new plan.
    Reason reason = Reason::OffPath;
    /// whether the new plan replaced the old one; false when no route was found.
    bool installed = false;
    /// how far the robot was from the planned path when the replan was asked
    /// for, meters; NaN for a replan that drift did not ask for.
    double tracking_error_m = 0.0;
    bool operator==(const TempoReplan&) const = default;
};

/// a connecting drive: before a Setlist route after the auto's first, the robot
/// stood outside the arrival tolerance of the route's start, so it drove there
/// first.
struct TempoConnect {
    /// the route the drive connects to, counting the auto's routes from 0 in
    /// the order they run.
    int step = 0;

private:
    friend struct detail::GeometryAccess;
    /// where the robot stood.
    detail::Pose2d from;
    /// the route's start.
    detail::Pose2d to;
};

/// one of the route's legs gave up.
struct TempoGiveUp {
    /// why a leg gave up.
    enum class Cause {
        /// the leg's `give_up_after` time ran out.
        Timeout,
        /// no route to the leg's target exists; the leg was skipped.
        NoRoute,
        /// the leg's plan did not finish within the planning watchdog; the leg
        /// was skipped.
        PlanStuck,
        /// the stall watchdog ended the leg.
        Stalled,
        /// a terrain crossing the leg named failed or was not driven.
        Crossing,
    };
    /// the leg, counting from 0.
    int leg = 0;
    /// why it gave up.
    Cause cause = Cause::Timeout;

private:
    friend struct detail::GeometryAccess;
    /// where the robot was, or empty when no pose was known.
    std::optional<detail::Pose2d> pose;
};

/// a command the route started: a run_before, run, run_after or
/// run_on_failure command.
struct TempoCommandEvent {
    /// the command's name.
    std::string name;
    /// the leg it started on, counting from 0.
    int leg = 0;
    bool operator==(const TempoCommandEvent&) const = default;
};

/// a rotation rule took over the robot's heading.
struct TempoRotationEvent {
    /// the kind of rotation rule.
    enum class Kind {
        /// a leg's aim.
        Aim,
    };
    /// the leg, counting from 0.
    int leg = 0;
    /// the kind of rule.
    Kind kind = Kind::Aim;
    /// which of the leg's rules of that kind, counting from 0.
    int index = 0;
    /// the heading it commanded first, radians, or empty where none resolved.
    std::optional<double> heading_rad;
};

/// one of the route's legs ended, and how close it got.
struct TempoArrival {
    /// the leg, counting from 0.
    int leg = 0;
    /// whether the robot ended within the leg's translation tolerance of its
    /// target with every terrain crossing it named driven. Heading is not part
    /// of it. False for a leg an end_when condition ended short of its target,
    /// one handed over into the next leg while moving on a course that passes
    /// outside it, and one that stopped closing on its target and ended within
    /// the settle band past its tolerance, which the route counts as arrived.
    bool reached = false;
    /// the robot's distance from the leg's target, meters; for a leg handed
    /// over while moving, which ends up to a loop's travel before or past its
    /// target, the least distance its course passes the target at.
    double translation_error_m = 0.0;
    /// the robot's heading minus the leg's end heading, radians in (-pi, pi];
    /// NaN for a leg with no end heading.
    double rotation_error_rad = 0.0;
};

/// a warning the route's runtime printed to the console.
struct TempoWarning {
    /// what kind of warning it is.
    enum class Code {
        /// a leg's accepted narrow-turn exception.
        NarrowTurn,
        /// a leg held at rest for its plan.
        PlanWait,
        /// a leg gave up while it held for its plan.
        LegGaveUp,
        /// a planning worker failed; the auto stops.
        WorkerFault,
        /// the route's junctions were not worked out in time; every leg plans
        /// to a stop.
        Junctions,
        /// a coast toward a stop was slowed to stay clear of an obstacle.
        Coast,
        /// an arrival(through) corner carries no speed, or a stopping leg misses its arrival.
        Arrival,
        /// the follower holds its path but not its planned speed.
        SpeedDeficit,
        /// a terrain crossing was left out of its leg's plan, left the leg
        /// without a route, failed, or was still owed when the leg ended.
        CrossingFailed,
        /// the pose getter did not show the route's odometry reset in time.
        PoseReset,
        /// a waypoint's bias was shortened or left out to clear an obstacle.
        Bias,
        /// a replan found no clear way back onto the planned path ahead and
        /// drove a new path to the target.
        Rejoin,
    };
    /// what kind of warning it is.
    Code code = Code::NarrowTurn;
    /// the console line.
    std::string message;
};

/// where the running auto stands.
struct TempoState {
    /// the name of the auto running.
    std::string auto_name;
    /// which of the auto's routes runs, counting from 0 in the order they run.
    int step = 0;
    /// which leg of that route runs, counting from 0.
    int waypoint = 0;
    /// what the leg is doing.
    TempoAuto::Phase phase = TempoAuto::Phase::NotStarted;
    bool operator==(const TempoState&) const = default;
};

/// a zone the current leg's plan was made around.
struct TempoZone {
    /// what kind of zone it is.
    enum class Kind {
        /// permanent field structure.
        Obstacle,
        /// a game pack avoid zone the route keeps out of.
        Avoid,
        /// an obstacle the route added.
        Custom,
        /// a region the leg's route stays inside.
        KeepIn,
        /// terrain, an obstacle unless the leg crosses it.
        Terrain,
    };
    /// what kind of zone it is.
    Kind kind = Kind::Obstacle;
    /// its name in the game pack, or `keepIn<i>` for a leg's keep-in region.
    std::string name;

private:
    friend struct detail::GeometryAccess;
    /// its corners in order, in the field frame; a circle is drawn with 24.
    std::vector<detail::Point2d> outline;
};

/// what one loop of a route cost.
struct TempoTiming {
    /// the native tick, seconds.
    double core_tick_s = 0.0;
    /// the route command's whole loop, the native tick included, seconds.
    double route_tick_s = 0.0;
    /// planning jobs not yet finished.
    int plans_queued = 0;
    /// how long the current leg has held at rest for its plan, seconds.
    double held_for_plan_s = 0.0;
    /// logging events this run dropped because more arrived in one loop than
    /// the core's queue holds (64).
    long long dropped_events = 0;
};

/// how the pre-planning of the auto warmed while disabled stands.
struct TempoPrePlan {
    /// the name of the auto.
    std::string auto_name;
    /// whether pre-planning has finished.
    bool ready = false;
    /// the plans that have finished, including any that found no route.
    int plans_ready = 0;
    /// the plans the warm-up asked for.
    int plans_total = 0;
    bool operator==(const TempoPrePlan&) const = default;
};

/// the name the `Replans/Reason` key carries, such as `offPath`.
///
/// @param reason the reason to name
/// @return its name
std::string_view to_string(TempoReplan::Reason reason);
/// the name the `GiveUps/Cause` key carries, such as `timeout`.
///
/// @param cause the cause to name
/// @return its name
std::string_view to_string(TempoGiveUp::Cause cause);
/// the name the `RotationEvents/Kind` key carries, such as `aim`.
///
/// @param kind the kind to name
/// @return its name
std::string_view to_string(TempoRotationEvent::Kind kind);
/// the name the `Warnings/Code` key carries, such as `planWait`.
///
/// @param code the code to name
/// @return its name
std::string_view to_string(TempoWarning::Code code);
/// the name the `Zones/Names` key carries, such as `obstacle`.
///
/// @param kind the kind to name
/// @return its name
std::string_view to_string(TempoZone::Kind kind);
/// the name `State/Phase` carries, such as `driving`.
///
/// @param phase the phase to name
/// @return its name
std::string_view to_string(TempoAuto::Phase phase);

/// where `TempoLogging::everything` writes: one method per kind of value, each
/// given the full key, such as `Tempo/Pose`. Calls arrive on the robot
/// loop.
class TempoLogSink {
public:
    virtual ~TempoLogSink() = default;
    /// a number, in the unit the key table gives.
    ///
    /// @param key the full key, such as `Tempo/Replans/Count`
    /// @param value the number
    virtual void number(const std::string& key, double value) = 0;
    /// a piece of text.
    ///
    /// @param key the full key, such as `Tempo/Replans/Reason`
    /// @param value the text
    virtual void text(const std::string& key, const std::string& value) = 0;
    /// a true or false value.
    ///
    /// @param key the full key, such as `Tempo/Replans/Installed`
    /// @param value the value
    virtual void flag(const std::string& key, bool value) = 0;

private:
    friend struct detail::GeometryAccess;
    // poses reach a WPILib robot's sink as WPILib types through
    // tempo::wpi::TempoLogSink.
    /// a pose.
    virtual void pose(const std::string& key, const detail::Pose2d& value) = 0;
    /// a list of poses, such as a path or a zone's outline.
    virtual void poses(const std::string& key, const std::vector<detail::Pose2d>& value) = 0;
};

namespace detail {

/// one consumer per logging item, empty where an item has none.
struct LogConsumers {
    std::function<void(const detail::Pose2d&)> pose;
    std::function<void(const detail::Pose2d&)> planned_pose;
    std::function<void(const std::vector<detail::Pose2d>&)> path;
    std::function<void(const detail::Pose2d&)> target;
    std::function<void(const Transform2d&)> error;
    std::function<void(const detail::RobotSpeeds&)> speeds;
    std::function<void(const detail::RobotSpeeds&)> planned_speeds;
    std::function<void(const TempoReplan&)> replans;
    std::function<void(const TempoConnect&)> connects;
    std::function<void(const TempoGiveUp&)> give_ups;
    std::function<void(const TempoCommandEvent&)> commands;
    std::function<void(const TempoRotationEvent&)> rotation_events;
    std::function<void(const TempoArrival&)> arrivals;
    std::function<void(const TempoWarning&)> warnings;
    std::function<void(const TempoState&)> state;
    std::function<void(const std::vector<TempoZone>&)> zones;
    std::function<void(const TempoTiming&)> timing;
    std::function<void(const TempoPrePlan&)> pre_plan;
    std::function<void(const TempoCalibrationResult&)> calibration;
};

}  // namespace detail

/// what Tempo logs, and where it goes. Nothing is logged until a team asks:
/// each item goes to a consumer the team gives it, and an item with no consumer
/// costs nothing, since Tempo neither computes it nor hands it across from the
/// core.
///
/// ```cpp
/// tempo::TempoLogging::pose([](const frc::Pose2d& p) { log("Tempo/Pose", p); })
///     .warnings([](const tempo::TempoWarning& w) { alert.SetText(w.message); })
///     .apply();
/// tempo::TempoLogging::everything("Tempo", sink)
///     .except({tempo::TempoLogging::Item::Timing})
///     .apply();
/// ```
///
/// Per-loop items (pose, planned_pose, target, error, speeds, planned_speeds,
/// timing) arrive once each loop a route runs; path when the plan changes;
/// zones when the leg changes; state when it changes; pre_plan when the warmed
/// auto's pre-planning moves; calibration as each calibration routine ends;
/// the rest as they happen. `apply()` takes effect for routes that start after
/// it; connects, pre_plan and calibration belong to no route and use the
/// consumers installed when each event happens. Consumers run on the robot
/// loop, except calibration, which runs on the calibration's worker thread.
class TempoLogging {
public:
    TempoLogging() = delete;

    /// one thing Tempo can log, in the bit order of the core's mask.
    enum class Item {
        /// the robot's pose.
        Pose,
        /// where the plan expects the robot now.
        PlannedPose,
        /// the planned path.
        Path,
        /// the current leg's target.
        Target,
        /// the planned pose seen from the robot.
        Error,
        /// the commanded speeds.
        Speeds,
        /// the planned speeds.
        PlannedSpeeds,
        /// replans, and why.
        Replans,
        /// connecting drives.
        Connects,
        /// legs that gave up.
        GiveUps,
        /// commands the route started.
        Commands,
        /// rotation rules taking over the heading.
        RotationEvents,
        /// legs ending, with their final error.
        Arrivals,
        /// warnings.
        Warnings,
        /// the running auto, route and leg.
        State,
        /// the zones the current leg's plan was made around.
        Zones,
        /// what each loop cost.
        Timing,
        /// the warmed auto's pre-planning.
        PrePlan,
        /// what a calibration measured.
        Calibration,
    };
    /// how many items there are.
    static constexpr int kItems = 19;

    /// the items to log and where each goes. Each item method adds a consumer;
    /// an item given two runs both, in the order they were added.
    class Builder {
    public:
        /// also log the robot's pose to `consumer`.
        ///
        /// @param consumer receives the robot's field-frame pose, a WPILib Pose2d
        /// @return this Builder, for chaining
        template <detail::PoseConsumer F>
        Builder& pose(F consumer) {
            return pose(detail::pose_consumer(std::move(consumer)));
        }
        /// also log the planned pose to `consumer`.
        ///
        /// @param consumer receives the planned field-frame pose, a WPILib Pose2d
        /// @return this Builder, for chaining
        template <detail::PoseConsumer F>
        Builder& planned_pose(F consumer) {
            return planned_pose(detail::pose_consumer(std::move(consumer)));
        }
        /// also log the planned path to `consumer`.
        ///
        /// @param consumer receives the planned path, field-frame WPILib Pose2d values
        /// @return this Builder, for chaining
        template <detail::PosesConsumer F>
        Builder& path(F consumer) {
            return path(detail::poses_consumer(std::move(consumer)));
        }
        /// also log the current leg's target to `consumer`.
        ///
        /// @param consumer receives the current leg's target, a field-frame WPILib Pose2d
        /// @return this Builder, for chaining
        template <detail::PoseConsumer F>
        Builder& target(F consumer) {
            return target(detail::pose_consumer(std::move(consumer)));
        }
        /// also log the tracking error to `consumer`.
        ///
        /// @param consumer receives the planned pose relative to the robot's pose
        /// @return this Builder, for chaining
        Builder& error(std::function<void(const Transform2d&)> consumer);
        /// also log the commanded speeds to `consumer`.
        ///
        /// @param consumer receives the commanded robot-relative WPILib ChassisSpeeds
        /// @return this Builder, for chaining
        template <detail::SpeedsConsumer F>
        Builder& speeds(F consumer) {
            return speeds(detail::speeds_consumer(std::move(consumer)));
        }
        /// also log the planned speeds to `consumer`.
        ///
        /// @param consumer receives the planned robot-relative WPILib ChassisSpeeds
        /// @return this Builder, for chaining
        template <detail::SpeedsConsumer F>
        Builder& planned_speeds(F consumer) {
            return planned_speeds(detail::speeds_consumer(std::move(consumer)));
        }
        /// also log replans to `consumer`.
        ///
        /// @param consumer receives each replan
        /// @return this Builder, for chaining
        Builder& replans(std::function<void(const TempoReplan&)> consumer);
        /// also log connecting drives to `consumer`.
        ///
        /// @param consumer receives each connecting drive
        /// @return this Builder, for chaining
        Builder& connects(std::function<void(const TempoConnect&)> consumer);
        /// also log legs that give up to `consumer`.
        ///
        /// @param consumer receives each leg that gives up
        /// @return this Builder, for chaining
        Builder& give_ups(std::function<void(const TempoGiveUp&)> consumer);
        /// also log the commands the route starts to `consumer`.
        ///
        /// @param consumer receives each command the route starts
        /// @return this Builder, for chaining
        Builder& commands(std::function<void(const TempoCommandEvent&)> consumer);
        /// also log rotation events to `consumer`.
        ///
        /// @param consumer receives each rotation event
        /// @return this Builder, for chaining
        Builder& rotation_events(std::function<void(const TempoRotationEvent&)> consumer);
        /// also log leg ends to `consumer`.
        ///
        /// @param consumer receives each leg's end
        /// @return this Builder, for chaining
        Builder& arrivals(std::function<void(const TempoArrival&)> consumer);
        /// also log warnings to `consumer`.
        ///
        /// @param consumer receives each warning
        /// @return this Builder, for chaining
        Builder& warnings(std::function<void(const TempoWarning&)> consumer);
        /// also log the auto's state to `consumer`.
        ///
        /// @param consumer receives the auto's state as it changes
        /// @return this Builder, for chaining
        Builder& state(std::function<void(const TempoState&)> consumer);
        /// also log the zones in use to `consumer`.
        ///
        /// @param consumer receives the zones, field frame
        /// @return this Builder, for chaining
        Builder& zones(std::function<void(const std::vector<TempoZone>&)> consumer);
        /// also log loop timing to `consumer`.
        ///
        /// @param consumer receives each loop's timing
        /// @return this Builder, for chaining
        Builder& timing(std::function<void(const TempoTiming&)> consumer);
        /// also log pre-planning to `consumer`.
        ///
        /// @param consumer receives the pre-planning progress
        /// @return this Builder, for chaining
        Builder& pre_plan(std::function<void(const TempoPrePlan&)> consumer);
        /// also log what a calibration measured to `consumer`: the result so
        /// far each time one of its routines ends, and once more as it ends.
        ///
        /// @param consumer receives the calibration result
        /// @return this Builder, for chaining
        Builder& calibration(std::function<void(const TempoCalibrationResult&)> consumer);
        /// leave `items` out of what `everything` writes to its sink. Consumers
        /// added for those items still run.
        ///
        /// @param items the items to leave out of the sink
        /// @return this Builder, for chaining
        Builder& except(std::initializer_list<Item> items);
        /// log these items from now on, in place of anything applied before.
        /// Routes already running keep what they started with.
        void apply() const;

    private:
        friend class TempoLogging;
        friend struct detail::GeometryAccess;
        // the consumers above, as the core calls them.
        Builder& pose(std::function<void(const detail::Pose2d&)> consumer);
        Builder& planned_pose(std::function<void(const detail::Pose2d&)> consumer);
        Builder& path(std::function<void(const std::vector<detail::Pose2d>&)> consumer);
        Builder& target(std::function<void(const detail::Pose2d&)> consumer);
        Builder& speeds(std::function<void(const detail::RobotSpeeds&)> consumer);
        Builder& planned_speeds(std::function<void(const detail::RobotSpeeds&)> consumer);

        detail::LogConsumers consumers_;
        std::string prefix_;
        std::shared_ptr<TempoLogSink> sink_;
        std::vector<bool> sink_items_ = std::vector<bool>(kItems, false);
    };

    /// log the robot's pose each loop, as the pose getter answered it.
    ///
    /// @param consumer receives the robot's field-frame pose, a WPILib Pose2d
    /// @return a new Builder with this item added
    template <detail::PoseConsumer F>
    static Builder pose(F consumer) {
        return Builder{}.pose(std::move(consumer));
    }
    /// log where the plan expects the robot each loop while a leg drives.
    ///
    /// @param consumer receives the planned field-frame pose, a WPILib Pose2d
    /// @return a new Builder with this item added
    template <detail::PoseConsumer F>
    static Builder planned_pose(F consumer) {
        return Builder{}.planned_pose(std::move(consumer));
    }
    /// log the planned path each time the plan changes, 250 poses.
    ///
    /// @param consumer receives the planned path, field-frame WPILib Pose2d values
    /// @return a new Builder with this item added
    template <detail::PosesConsumer F>
    static Builder path(F consumer) {
        return Builder{}.path(std::move(consumer));
    }
    /// log the current leg's target each loop.
    ///
    /// @param consumer receives the current leg's target, a field-frame WPILib Pose2d
    /// @return a new Builder with this item added
    template <detail::PoseConsumer F>
    static Builder target(F consumer) {
        return Builder{}.target(std::move(consumer));
    }
    /// log the planned pose seen from the robot each loop while a leg drives.
    ///
    /// @param consumer receives the planned pose relative to the robot's pose
    /// @return a new Builder with this item added
    static Builder error(std::function<void(const Transform2d&)> consumer);
    /// log the robot-relative speeds Tempo commands each loop.
    ///
    /// @param consumer receives the commanded robot-relative WPILib ChassisSpeeds
    /// @return a new Builder with this item added
    template <detail::SpeedsConsumer F>
    static Builder speeds(F consumer) {
        return Builder{}.speeds(std::move(consumer));
    }
    /// log the planned speeds each loop a route runs, robot-relative, zero while it holds the robot at rest.
    ///
    /// @param consumer receives the planned robot-relative WPILib ChassisSpeeds
    /// @return a new Builder with this item added
    template <detail::SpeedsConsumer F>
    static Builder planned_speeds(F consumer) {
        return Builder{}.planned_speeds(std::move(consumer));
    }
    /// log each replan, why it was asked for, and whether its plan installed.
    ///
    /// @param consumer receives each replan
    /// @return a new Builder with this item added
    static Builder replans(std::function<void(const TempoReplan&)> consumer);
    /// log each connecting drive before a Setlist route.
    ///
    /// @param consumer receives each connecting drive
    /// @return a new Builder with this item added
    static Builder connects(std::function<void(const TempoConnect&)> consumer);
    /// log each leg that gives up.
    ///
    /// @param consumer receives each leg that gives up
    /// @return a new Builder with this item added
    static Builder give_ups(std::function<void(const TempoGiveUp&)> consumer);
    /// log each command the route starts.
    ///
    /// @param consumer receives each command the route starts
    /// @return a new Builder with this item added
    static Builder commands(std::function<void(const TempoCommandEvent&)> consumer);
    /// log each rotation rule that takes over the heading.
    ///
    /// @param consumer receives each rotation event
    /// @return a new Builder with this item added
    static Builder rotation_events(std::function<void(const TempoRotationEvent&)> consumer);
    /// log each leg's end with its final error.
    ///
    /// @param consumer receives each leg's end
    /// @return a new Builder with this item added
    static Builder arrivals(std::function<void(const TempoArrival&)> consumer);
    /// log each warning the route's runtime prints.
    ///
    /// @param consumer receives each warning
    /// @return a new Builder with this item added
    static Builder warnings(std::function<void(const TempoWarning&)> consumer);
    /// log the running auto, route, leg and phase each time one changes.
    ///
    /// @param consumer receives the auto's state as it changes
    /// @return a new Builder with this item added
    static Builder state(std::function<void(const TempoState&)> consumer);
    /// log the zones the current leg's plan was made around each time the leg
    /// changes.
    ///
    /// @param consumer receives the zones, field frame
    /// @return a new Builder with this item added
    static Builder zones(std::function<void(const std::vector<TempoZone>&)> consumer);
    /// log what each loop of a route cost.
    ///
    /// @param consumer receives each loop's timing
    /// @return a new Builder with this item added
    static Builder timing(std::function<void(const TempoTiming&)> consumer);
    /// log how the warmed auto's pre-planning stands each time it moves while
    /// disabled.
    ///
    /// @param consumer receives the pre-planning progress
    /// @return a new Builder with this item added
    static Builder pre_plan(std::function<void(const TempoPrePlan&)> consumer);
    /// log what a calibration measured each time one of its routines ends,
    /// and as it ends.
    ///
    /// @param consumer receives the calibration result
    /// @return a new Builder with this item added
    static Builder calibration(std::function<void(const TempoCalibrationResult&)> consumer);
    /// log every item to `sink` under `prefix`, with the keys the key table
    /// documents, such as `<prefix>/Pose` and `<prefix>/Replans/Reason`.
    /// Throws `std::invalid_argument` on a null sink.
    ///
    /// @param prefix the key prefix, such as `Tempo`
    /// @param sink where every item is written
    /// @return a new Builder logging every item to `sink`
    static Builder everything(std::string prefix, std::shared_ptr<TempoLogSink> sink);
    /// stop logging: routes that start from now on log nothing.
    static void off();

    /// stop printing, or print again, the console lines of warnings with
    /// `code`, such as TempoWarning::Code::CrossingFailed. A silenced warning
    /// still reaches the warnings consumer and a sink. A WorkerFault line
    /// prints regardless, since the auto stops. Takes effect at once, for
    /// every route.
    ///
    /// @param code the kind of warning
    /// @param silence true to stop printing its lines, false to print them
    ///     again
    static void silence(TempoWarning::Code code, bool silence);
    /// stop printing, or print again, every [Tempo] console line except
    /// errors that end a route or the auto, the calibration report, and the
    /// refusal Tempo prints at start-up when the robot runs another WPILib. Logged items, warnings
    /// among them, still reach their consumers and sinks. Takes effect at
    /// once.
    ///
    /// @param silence true to stop printing, false to print again
    static void silence_console(bool silence);
};

namespace detail {

/// the consumers `TempoLogging` installed, and the mask the core takes: one
/// bit per item with a consumer. A route command reads the installed wiring
/// once as each run starts.
struct LogWiring {
    LogConsumers consumers;
    uint32_t mask = 0;
};

/// the wiring installed now; never null.
std::shared_ptr<const LogWiring> active_log_wiring();

}  // namespace detail

}  // namespace tempo
