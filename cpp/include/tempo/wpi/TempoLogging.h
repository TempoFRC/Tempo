#pragma once

// WPILib adapter. `tempo::TempoLogging` with the per-loop values handed over as
// WPILib types: poses as Pose2d, the path and zone outlines as Pose2d lists,
// the error as Transform2d and speeds as ChassisSpeeds (ChassisVelocities in
// 2027), and a sink that receives poses as WPILib types. Events and records
// stay Tempo's own structs; the poses and outlines an event carries read through
// tempo/wpi/Geometry.h (`tempo::wpi::from(connect)`, `pose(give_up)`,
// `outline(zone)`). Build it only inside a robot project that links wpimath
// (see cpp/README.md, TEMPO_BUILD_WPILIB).

#include <functional>
#include <initializer_list>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "tempo/wpi/WpiCompat.h"

#include "tempo/TempoLogging.h"
#include "tempo/wpi/Geometry.h"

namespace tempo::wpi {

/// where `TempoLogging::everything` writes: one method per kind of value, each
/// given the full key, such as `Tempo/Pose`. Calls arrive on the robot
/// loop. A sink for NetworkTables, DataLog or SmartDashboard is a few lines.
class TempoLogSink {
public:
    virtual ~TempoLogSink() = default;
    /// a pose.
    ///
    /// @param key the full key, such as `Tempo/Pose`
    /// @param value the pose, in meters and radians
    virtual void pose(const std::string& key, const wpilib::Pose2d& value) = 0;
    /// a list of poses, such as a path or a zone's outline.
    ///
    /// @param key the full key, such as `Tempo/Path`
    /// @param value the poses, in meters and radians
    virtual void poses(const std::string& key, const std::vector<wpilib::Pose2d>& value) = 0;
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
};

/// `tempo::TempoLogging` for robot code: the same items, keys and timing, with
/// the per-loop values as WPILib types.
///
/// ```cpp
/// tempo::wpi::TempoLogging::pose([this](const frc::Pose2d& p) { field.SetRobotPose(p); })
///     .path([this](const std::vector<frc::Pose2d>& p) {
///         field.GetObject("path")->SetPoses(p);
///     })
///     .apply();
/// ```
class TempoLogging {
public:
    TempoLogging() = delete;
    /// one thing Tempo can log.
    using Item = ::tempo::TempoLogging::Item;

    /// the items to log and where each goes; see `tempo::TempoLogging::Builder`.
    class Builder {
    public:
        /// a WPILib-typed builder over `inner`.
        ///
        /// @param inner the core builder to add consumers to
        explicit Builder(::tempo::TempoLogging::Builder inner) : inner_(std::move(inner)) {}

        /// also log the robot's pose to `consumer`.
        ///
        /// @param consumer receives the robot's field-frame pose
        /// @return this Builder, for chaining
        Builder& pose(std::function<void(const wpilib::Pose2d&)> consumer) {
            inner_.pose(std::move(consumer));
            return *this;
        }
        /// also log the planned pose to `consumer`.
        ///
        /// @param consumer receives the planned field-frame pose
        /// @return this Builder, for chaining
        Builder& planned_pose(std::function<void(const wpilib::Pose2d&)> consumer) {
            inner_.planned_pose(std::move(consumer));
            return *this;
        }
        /// also log the planned path to `consumer`.
        ///
        /// @param consumer receives the planned path, field frame
        /// @return this Builder, for chaining
        Builder& path(std::function<void(const std::vector<wpilib::Pose2d>&)> consumer) {
            inner_.path(std::move(consumer));
            return *this;
        }
        /// also log the current leg's target to `consumer`.
        ///
        /// @param consumer receives the current leg's target, field frame
        /// @return this Builder, for chaining
        Builder& target(std::function<void(const wpilib::Pose2d&)> consumer) {
            inner_.target(std::move(consumer));
            return *this;
        }
        /// also log the tracking error to `consumer`.
        ///
        /// @param consumer receives the planned pose relative to the robot's pose
        /// @return this Builder, for chaining
        Builder& error(std::function<void(const wpilib::Transform2d&)> consumer) {
            inner_.error([consumer = std::move(consumer)](const Transform2d& e) {
                consumer(wpilib::Transform2d{wpilib::units::meter_t{e.x_m},
                                             wpilib::units::meter_t{e.y_m},
                                             wpilib::Rotation2d{wpilib::units::radian_t{
                                                 e.rotation_rad}}});
            });
            return *this;
        }
        /// also log the commanded speeds to `consumer`.
        ///
        /// @param consumer receives the commanded robot-relative speeds
        /// @return this Builder, for chaining
        Builder& speeds(std::function<void(const wpilib::ChassisSpeeds&)> consumer) {
            inner_.speeds(std::move(consumer));
            return *this;
        }
        /// also log the planned speeds to `consumer`.
        ///
        /// @param consumer receives the planned robot-relative speeds
        /// @return this Builder, for chaining
        Builder& planned_speeds(std::function<void(const wpilib::ChassisSpeeds&)> consumer) {
            inner_.planned_speeds(std::move(consumer));
            return *this;
        }
        /// also log replans to `consumer`.
        ///
        /// @param consumer receives each replan
        /// @return this Builder, for chaining
        Builder& replans(std::function<void(const TempoReplan&)> consumer) {
            inner_.replans(std::move(consumer));
            return *this;
        }
        /// also log connecting drives to `consumer`.
        ///
        /// @param consumer receives each connecting drive
        /// @return this Builder, for chaining
        Builder& connects(std::function<void(const TempoConnect&)> consumer) {
            inner_.connects(std::move(consumer));
            return *this;
        }
        /// also log legs that give up to `consumer`.
        ///
        /// @param consumer receives each leg that gives up
        /// @return this Builder, for chaining
        Builder& give_ups(std::function<void(const TempoGiveUp&)> consumer) {
            inner_.give_ups(std::move(consumer));
            return *this;
        }
        /// also log the commands the route starts to `consumer`.
        ///
        /// @param consumer receives each command the route starts
        /// @return this Builder, for chaining
        Builder& commands(std::function<void(const TempoCommandEvent&)> consumer) {
            inner_.commands(std::move(consumer));
            return *this;
        }
        /// also log rotation events to `consumer`.
        ///
        /// @param consumer receives each rotation event
        /// @return this Builder, for chaining
        Builder& rotation_events(std::function<void(const TempoRotationEvent&)> consumer) {
            inner_.rotation_events(std::move(consumer));
            return *this;
        }
        /// also log leg ends to `consumer`.
        ///
        /// @param consumer receives each leg's end
        /// @return this Builder, for chaining
        Builder& arrivals(std::function<void(const TempoArrival&)> consumer) {
            inner_.arrivals(std::move(consumer));
            return *this;
        }
        /// also log warnings to `consumer`.
        ///
        /// @param consumer receives each warning
        /// @return this Builder, for chaining
        Builder& warnings(std::function<void(const TempoWarning&)> consumer) {
            inner_.warnings(std::move(consumer));
            return *this;
        }
        /// also log the auto's state to `consumer`.
        ///
        /// @param consumer receives the auto's state as it changes
        /// @return this Builder, for chaining
        Builder& state(std::function<void(const TempoState&)> consumer) {
            inner_.state(std::move(consumer));
            return *this;
        }
        /// also log the zones in use to `consumer`.
        ///
        /// @param consumer receives the zones, field frame
        /// @return this Builder, for chaining
        Builder& zones(std::function<void(const std::vector<TempoZone>&)> consumer) {
            inner_.zones(std::move(consumer));
            return *this;
        }
        /// also log loop timing to `consumer`.
        ///
        /// @param consumer receives each loop's timing
        /// @return this Builder, for chaining
        Builder& timing(std::function<void(const TempoTiming&)> consumer) {
            inner_.timing(std::move(consumer));
            return *this;
        }
        /// also log pre-planning to `consumer`.
        ///
        /// @param consumer receives the pre-planning progress
        /// @return this Builder, for chaining
        Builder& pre_plan(std::function<void(const TempoPrePlan&)> consumer) {
            inner_.pre_plan(std::move(consumer));
            return *this;
        }
        /// also log what a calibration measured to `consumer`: the result so far each time one
        /// of its routines ends, and once more as it ends.
        ///
        /// @param consumer receives the calibration result
        /// @return this Builder, for chaining
        Builder& calibration(std::function<void(const TempoCalibrationResult&)> consumer) {
            inner_.calibration(std::move(consumer));
            return *this;
        }
        /// leave `items` out of what `everything` writes to its sink. Consumers
        /// added for those items still run.
        ///
        /// @param items the items to leave out of the sink
        /// @return this Builder, for chaining
        Builder& except(std::initializer_list<Item> items) {
            inner_.except(items);
            return *this;
        }
        /// log these items from now on, in place of anything applied before.
        /// Routes already running keep what they started with.
        void apply() const { inner_.apply(); }

    private:
        ::tempo::TempoLogging::Builder inner_;
    };

    /// log the robot's pose each loop, as the pose getter answered it.
    ///
    /// @param c receives the robot's field-frame pose
    /// @return a new Builder with this item added
    static Builder pose(std::function<void(const wpilib::Pose2d&)> c) { return empty().pose(std::move(c)); }
    /// log where the plan expects the robot each loop while a leg drives.
    ///
    /// @param c receives the planned field-frame pose
    /// @return a new Builder with this item added
    static Builder planned_pose(std::function<void(const wpilib::Pose2d&)> c) { return empty().planned_pose(std::move(c)); }
    /// log the planned path each time the plan changes, 250 poses.
    ///
    /// @param c receives the planned path, field frame
    /// @return a new Builder with this item added
    static Builder path(std::function<void(const std::vector<wpilib::Pose2d>&)> c) { return empty().path(std::move(c)); }
    /// log the current leg's target each loop.
    ///
    /// @param c receives the current leg's target, field frame
    /// @return a new Builder with this item added
    static Builder target(std::function<void(const wpilib::Pose2d&)> c) { return empty().target(std::move(c)); }
    /// log the planned pose seen from the robot each loop while a leg drives.
    ///
    /// @param c receives the planned pose relative to the robot's pose
    /// @return a new Builder with this item added
    static Builder error(std::function<void(const wpilib::Transform2d&)> c) { return empty().error(std::move(c)); }
    /// log the robot-relative speeds Tempo commands each loop.
    ///
    /// @param c receives the commanded robot-relative speeds
    /// @return a new Builder with this item added
    static Builder speeds(std::function<void(const wpilib::ChassisSpeeds&)> c) { return empty().speeds(std::move(c)); }
    /// log the planned speeds each loop while a leg drives, robot-relative.
    ///
    /// @param c receives the planned robot-relative speeds
    /// @return a new Builder with this item added
    static Builder planned_speeds(std::function<void(const wpilib::ChassisSpeeds&)> c) { return empty().planned_speeds(std::move(c)); }
    /// log each replan, why it was asked for, and whether its plan installed.
    ///
    /// @param c receives each replan
    /// @return a new Builder with this item added
    static Builder replans(std::function<void(const TempoReplan&)> c) { return empty().replans(std::move(c)); }
    /// log each connecting drive before a Setlist route.
    ///
    /// @param c receives each connecting drive
    /// @return a new Builder with this item added
    static Builder connects(std::function<void(const TempoConnect&)> c) { return empty().connects(std::move(c)); }
    /// log each leg that gives up.
    ///
    /// @param c receives each leg that gives up
    /// @return a new Builder with this item added
    static Builder give_ups(std::function<void(const TempoGiveUp&)> c) { return empty().give_ups(std::move(c)); }
    /// log each command the route starts.
    ///
    /// @param c receives each command the route starts
    /// @return a new Builder with this item added
    static Builder commands(std::function<void(const TempoCommandEvent&)> c) { return empty().commands(std::move(c)); }
    /// log each rotation rule that takes over the heading.
    ///
    /// @param c receives each rotation event
    /// @return a new Builder with this item added
    static Builder rotation_events(std::function<void(const TempoRotationEvent&)> c) { return empty().rotation_events(std::move(c)); }
    /// log each leg's end with its final error.
    ///
    /// @param c receives each leg's end
    /// @return a new Builder with this item added
    static Builder arrivals(std::function<void(const TempoArrival&)> c) { return empty().arrivals(std::move(c)); }
    /// log each warning the route's runtime prints.
    ///
    /// @param c receives each warning
    /// @return a new Builder with this item added
    static Builder warnings(std::function<void(const TempoWarning&)> c) { return empty().warnings(std::move(c)); }
    /// log the running auto, route, leg and phase each time one changes.
    ///
    /// @param c receives the auto's state as it changes
    /// @return a new Builder with this item added
    static Builder state(std::function<void(const TempoState&)> c) { return empty().state(std::move(c)); }
    /// log the zones the current leg's plan was made around each time the leg changes.
    ///
    /// @param c receives the zones, field frame
    /// @return a new Builder with this item added
    static Builder zones(std::function<void(const std::vector<TempoZone>&)> c) { return empty().zones(std::move(c)); }
    /// log what each loop of a route cost.
    ///
    /// @param c receives each loop's timing
    /// @return a new Builder with this item added
    static Builder timing(std::function<void(const TempoTiming&)> c) { return empty().timing(std::move(c)); }
    /// log how the warmed auto's pre-planning stands each time it moves while disabled.
    ///
    /// @param c receives the pre-planning progress
    /// @return a new Builder with this item added
    static Builder pre_plan(std::function<void(const TempoPrePlan&)> c) { return empty().pre_plan(std::move(c)); }
    /// log what a calibration measured each time one of its routines ends, and as it ends.
    ///
    /// @param c receives the calibration result
    /// @return a new Builder with this item added
    static Builder calibration(std::function<void(const TempoCalibrationResult&)> c) { return empty().calibration(std::move(c)); }

    /// log every item to `sink` under `prefix`, with the documented keys.
    /// Throws `std::invalid_argument` on a null sink.
    ///
    /// @param prefix the key prefix, such as `Tempo`
    /// @param sink where every item is written
    /// @return a new Builder logging every item to `sink`
    static Builder everything(std::string prefix, std::shared_ptr<TempoLogSink> sink) {
        return Builder(::tempo::TempoLogging::everything(
            std::move(prefix), sink ? std::make_shared<Adapter>(std::move(sink)) : nullptr));
    }
    /// stop logging: routes that start from now on log nothing.
    static void off() { ::tempo::TempoLogging::off(); }
    /// stop printing, or print again, the console lines of warnings with
    /// `code`; see ::tempo::TempoLogging::silence.
    ///
    /// @param code the kind of warning
    /// @param silence true to stop printing its lines, false to print them
    ///     again
    static void silence(::tempo::TempoWarning::Code code, bool silence) {
        ::tempo::TempoLogging::silence(code, silence);
    }
    /// stop printing, or print again, every [Tempo] console line but fatal
    /// ones; see ::tempo::TempoLogging::silence_console.
    ///
    /// @param silence true to stop printing, false to print again
    static void silence_console(bool silence) { ::tempo::TempoLogging::silence_console(silence); }

private:
    /// a Tempo-typed sink over a WPILib-typed one.
    class Adapter final : public ::tempo::TempoLogSink {
    public:
        explicit Adapter(std::shared_ptr<::tempo::wpi::TempoLogSink> sink)
            : sink_(std::move(sink)) {}
        void number(const std::string& key, double value) override { sink_->number(key, value); }
        void text(const std::string& key, const std::string& value) override {
            sink_->text(key, value);
        }
        void flag(const std::string& key, bool value) override { sink_->flag(key, value); }

    private:
        void pose(const std::string& key, const ::tempo::detail::Pose2d& value) override {
            sink_->pose(key, ::tempo::detail::wpi_pose(value));
        }
        void poses(const std::string& key,
                   const std::vector<::tempo::detail::Pose2d>& value) override {
            sink_->poses(key, ::tempo::detail::wpi_poses(value));
        }

        std::shared_ptr<::tempo::wpi::TempoLogSink> sink_;
    };

    /// a builder with no consumer yet.
    static Builder empty() { return Builder(::tempo::TempoLogging::Builder{}); }
};

}  // namespace tempo::wpi
