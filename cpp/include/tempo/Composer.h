#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "Alliance.h"
#include "Facade.h"
#include "Arrival.h"
#include "Bias.h"
#include "CurveStyle.h"
#include "Terrain.h"
#include "Control.h"
#include "Junction.h"
#include "KeepIn.h"
#include "Auto.h"
#include "Condition.h"
#include "Hooks.h"
#include "Region.h"
#include "Speed.h"
#include "Replanner.h"   // AvoidRegion
#include "RobotExtension.h"
#include "detail/Aim.h"
#include "detail/HeadingSpec.h"
#include "Types.h"
#include "ReplanningConfigs.h"

namespace tempo {

class TempoAuto;
class Setlist;
struct Step;
namespace detail { class ComposerAccess; class FreezeTransaction; class DirectAuto; class TreeSlotLayout; }

/// a command attached to a moment within a segment.
struct TimedTrigger {
    /// `Fraction` is legacy: a fraction of the segment's planned duration,
    /// which no authoring call writes. `SpatialProgress` is a fraction of
    /// distance along the segment's planned path (Condition::progress).
    enum class Mode {
        Fraction, SegmentSeconds, AutoSeconds,
        NominalTrajectorySeconds, NominalTrajectoryFraction, SpatialProgress, PathProgress, DriveProgress,
        /// fires when a Condition goes true, evaluated by the core each tick;
        /// a `when` leaf reads the host's answer for that tick.
        Condition
    };
    /// the command the trigger starts.
    CommandHandle command = nullptr;
    /// when the trigger fires, read in the unit `mode` names.
    double value = 0.0;
    /// how `value` is read. Defaults to `Fraction`.
    Mode mode = Mode::Fraction;
    /// the trigger's 1-based position among all triggers on its segment, which
    /// explicit modes carry as a stable identity; 0 when unset.
    uint32_t declaration_id = 0;
    /// the end of a window trigger, a fraction of the leg's path distance;
    /// empty for a trigger with no end.
    std::optional<double> end_fraction;
    /// set only for Mode::Condition triggers.
    std::optional<tempo::Condition> condition;

    /// whether `mode` is one of the explicit modes the core owns:
    /// `NominalTrajectorySeconds`, `NominalTrajectoryFraction`, `SpatialProgress`,
    /// `PathProgress` or `DriveProgress`.
    ///
    /// @return true for an explicit mode
    bool is_explicit() const {
        return mode == Mode::NominalTrajectorySeconds
            || mode == Mode::NominalTrajectoryFraction
            || mode == Mode::SpatialProgress
            || mode == Mode::PathProgress
            || mode == Mode::DriveProgress;
    }
};

namespace detail {
/// `setlist` as the `hook` hook of a route: it runs the Setlist's steps in
/// place and is refused as its route freezes when one of them drives. Defined
/// with `Setlist`.
OwnedHook setlist_hook(const char* hook, const Setlist& setlist);

/// a leg's target chosen as its run starts: robot code's callable, read once
/// on the robot loop as the route's command starts, after which the leg drives
/// to that value as to any fixed target. Its value is in the field frame the
/// robot drives in, so it is never mirrored; a pose also names the heading the
/// leg arrives at, a point names none. One of `pose` and `point` is set.
struct TargetSupplier {
    std::function<std::optional<detail::Pose2d>()> pose;
    std::function<std::optional<detail::Point2d>()> point;
    /// read the supplier once into `out`: x and y in meters and the heading
    /// in radians, NaN for a point's heading. Answers nothing, or the console
    /// line saying why the drive to waypoint `waypoint` (counting from 1)
    /// fails: the supplier answered no target, or threw. Never throws what
    /// the supplier threw.
    std::optional<std::string> read(double out[3], int waypoint) const;
};

/// a supplied target that could not be read as its run started: the leg
/// (counting from 0), the console line, and the leg's `run_on_failure`
/// recovery, or none.
struct TargetFailure {
    int leg = 0;
    std::string line;
    CommandHandle recovery = nullptr;
};
}  // namespace detail

namespace detail {
/// immutable snapshot of one finalized segment. Keep this layout stable: the
/// loader, serializer, extension inference, and TempoAuto consume it directly.
struct SegmentSpec {
    detail::Point2d target;
    TrajectoryConstraints constraints;
    detail::HeadingSpec rotation;
    /// reactive (non-bakeable) aims for this segment. Empty for the common
    /// static case.
    std::vector<detail::Aim> aims;
    std::optional<double> timeout_s;
    std::vector<CommandHandle> run_before;
    std::vector<CommandHandle> run_during;
    std::vector<CommandHandle> run_after;
    std::vector<TimedTrigger> timed_triggers;
    std::optional<double> fail_case_timeout_s;
    CommandHandle fail_case_fallback = nullptr;
    std::optional<double> translation_tolerance_m;
    std::optional<double> rotation_tolerance_rad;
    std::optional<Junction> junction_from_previous;  // nullopt for the first segment
    std::vector<KeepIn> keep_in;
    Control follow_mode = Control::standard();  // controller for this segment
    std::optional<FollowerGains> follower_gains;        // nullopt = use global config gains
    std::vector<Condition> until;                        // empty = none; ends segment early when true
    CurveStyle curve_style = CurveStyle::Smooth;        // spline style for this segment
    RobotExtension extension = RobotExtension::none();   // effective extension for this segment
    std::optional<ReplanSettings> replan_settings;      // nullopt = use global config replanning
    // a leg's ReplanningConfigs, resolved against the robot's settings into
    // replan_settings when the route freezes. Legs of one `replanning` call share
    // it. A frozen leg's holds numbers only, and its route is serialized against
    // the robot's settings of that build.
    std::shared_ptr<const ReplanningConfigs> replan_config;
    /// ordered terrain crossing for this segment.
    struct Crossing {
        std::string id;
        double allowance_m;
        std::optional<detail::Point2d> target = std::nullopt;
        std::optional<double> heading_rad = std::nullopt;
    };
    /// ordered terrain crossings for this segment. Empty = route around terrain.
    std::vector<Crossing> crossings;
    /// the command that performs this leg's arrival, or null when Tempo drives it.
    CommandHandle arrive_with = nullptr;
    /// the progress at which `arrive_with` takes over; empty hands over at the
    /// arrival itself.
    std::optional<double> arrive_with_fraction;
    /// the curve shape at this segment's target. nullopt = none.
    std::optional<Bias> bias;
    /// the supplier the leg's target is read from as a run starts, or null for
    /// a fixed target; the target is NaN until a run reads it.
    std::shared_ptr<const detail::TargetSupplier> target_supplier;
};
}  // namespace detail

/// fluent builder for multi-segment autos. Construct via `Composer::start_at(...)`.
///
/// Leg-option handles borrow this Composer. Every handle carries a weak
/// lifetime sentinel and validates it before touching its raw parent pointer,
/// plus the active draft token, so a handle used after another segment opens
/// or after its Composer is destroyed throws `std::logic_error` instead of
/// touching stale state. Composer is non-copyable. Moving is allowed only
/// between completed segment operations; a successful move invalidates all
/// previously issued handles and resets the source to a fresh Composer that
/// requires a new start and segment before it can be frozen.
class Composer : public Auto {
public:
    /// an empty Composer with no start pose. A route starts with `start_at(...)`,
    /// `named(...)` or `Tempo::to(...)`.
    Composer();
    ~Composer() override;
    Composer(const Composer&) = delete;
    Composer& operator=(const Composer&) = delete;
    /// move a Composer between completed segment operations; invalidates every
    /// handle issued before the move and resets `other` to a fresh Composer.
    ///
    /// @param other the Composer to move from
    Composer(Composer&&);
    /// move-assign a Composer between completed segment operations; invalidates
    /// every handle issued before the move and resets `other` to a fresh Composer.
    ///
    /// @param other the Composer to move from
    /// @return this Composer
    Composer& operator=(Composer&&);

    // routine options.
    /// a route starting at `pose`, a WPILib Pose2d (`frc::Pose2d` on 2026,
    /// `wpi::math::Pose2d` on 2027).
    ///
    /// @param pose the start pose, in the authored field frame
    /// @return a new Composer starting at `pose`
    template <detail::PoseLike P>
    static Composer start_at(const P& pose) {
        return start_at(detail::pose_of(pose));
    }
    /// a route starting at (x, y) in meters, facing `heading_rad`.
    ///
    /// @param x x of the start, in meters
    /// @param y y of the start, in meters
    /// @param heading_rad the start heading, in radians
    /// @return a new Composer starting there
    static Composer start_at(double x, double y, double heading_rad);
    /// a route starting at `pose`, a WPILib Pose2d, leaving it in the direction
    /// `bias` names. The start bias shapes the first leg as a waypoint's bias
    /// does on the leaving side, and applies when the robot starts the route
    /// from rest; a moving robot leaves along its velocity. A differential drive
    /// leaves along its heading, so its start bias points along the start
    /// heading or straight back from it, and any other direction fails the
    /// freeze with `std::logic_error`.
    ///
    /// @param pose the start pose, in the authored field frame
    /// @param bias the direction the first leg leaves the start in, from rest
    /// @return a new Composer starting at `pose`
    template <detail::PoseLike P>
    static Composer start_at(const P& pose, const Bias& bias) {
        return start_at(detail::pose_of(pose), bias);
    }
    /// a route starting at (x, y) in meters, facing `heading_rad`, leaving it in
    /// the direction `bias` names.
    ///
    /// @param x x of the start, in meters
    /// @param y y of the start, in meters
    /// @param heading_rad the start heading, in radians
    /// @param bias the direction the first leg leaves the start in, from rest
    /// @return a new Composer starting there
    static Composer start_at(double x, double y, double heading_rad, const Bias& bias);
    /// declare the alliance frame this routine was authored in, the frame its
    /// coordinates are read in, and the only thing mirroring needs to know.
    ///
    /// `Blue`/`Red` means "authored for that alliance, mirrored when the robot
    /// runs as the other one". The runtime alliance is read when the route is
    /// built: on the robot loop while disabled, as the selected auto is planned
    /// ahead, or else as the route starts. A route planned ahead for one alliance
    /// is planned again if the answer changes before it starts. It comes from the
    /// `is_red_alliance` given to `configure`, else the DriverStation after
    /// `tempo::wpi::configure(...)`, else `Blue`. `Neutral` means the routine is
    /// frame-agnostic and never
    /// mirrors. A routine that never calls this is authored for `Blue` and
    /// mirrors, the same default as Java and Python.
    ///
    /// @param origin the alliance the coordinates were authored for, or `Neutral`
    /// @return this Composer, for chaining
    Composer& origin_alliance(Alliance origin) &;
    /// declare the alliance frame this routine was authored in.
    ///
    /// @param origin the alliance the coordinates were authored for, or `Neutral`
    /// @return this Composer, for chaining
    Composer&& origin_alliance(Alliance origin) &&;
    /// a name awaiting a start pose or a point-to-point target; see `named`.
    class NamedBuilder;
    /// name an auto before its start: `Composer::named("Taxi").start_at(pose)`.
    /// The builder's start methods register the route with `TempoAutos`;
    /// its command carries the name. Blank names throw `std::invalid_argument`.
    /// Another auto under the same name is compared when the registry is read.
    ///
    /// @param name the auto's name, shown in the auto chooser and on its command
    /// @return the builder whose start methods make the named route
    /// @throws std::invalid_argument if `name` is blank
    static NamedBuilder named(std::string name);
    /// run `action` once as this route ends, however it ends: it arrived, it
    /// was interrupted, a leg gave up and the route ran out, or the auto
    /// holding it ended. Several run in the order written, after the route's
    /// last `run_after`. It belongs to the whole route, wherever it is written.
    ///
    /// @param action called once as the route ends
    /// @return this Composer, for chaining
    /// @throws std::invalid_argument if `action` is empty
    Composer& finally_do(std::function<void()> action) &;
    /// run `action` once as this route ends, however it ends.
    ///
    /// @param action called once as the route ends
    /// @return this Composer, for chaining
    /// @throws std::invalid_argument if `action` is empty
    Composer&& finally_do(std::function<void()> action) &&;
    /// configure whether the runtime resets odometry to the authored start as the
    /// route starts. A route resets nothing unless this is called.
    ///
    /// @param reset true to reset odometry to the start pose; defaults to true
    /// @return this Composer, for chaining
    Composer& reset_odometry(bool reset = true) &;
    /// configure whether the runtime resets odometry to the authored start as the
    /// route starts. A route resets nothing unless this is called.
    ///
    /// @param reset true to reset odometry to the start pose; defaults to true
    /// @return this Composer, for chaining
    Composer&& reset_odometry(bool reset = true) &&;
    /// keep up to `n` future planning units ready while driving, for this route
    /// only, overriding the config-level default (`PlanningConfigs`'s
    /// `preplan_ahead`, which defaults to 2). Negative values clamp to zero.
    ///
    /// @param n how many future planning units to keep ready while driving
    /// @return this Composer, for chaining
    Composer& preplan_ahead(int n) &;
    /// keep up to `n` future planning units ready while driving, for this route
    /// only. Negative values clamp to zero.
    ///
    /// @param n how many future planning units to keep ready while driving
    /// @return this Composer, for chaining
    Composer&& preplan_ahead(int n) &&;

    // Speed and limits apply to the next leg and persist until changed; on a route a
    // Tempo::to(...) starter began, they also reach the leg it opened until the next
    // to(...). Control, gains, replanning, curve, extension and arrival also update
    // the open leg.
    // Hooks, rotation and aim targets, routing and give_up_after apply to the
    // open leg only.
    /// drive to a WPILib Translation2d with no heading required there, or to a
    /// WPILib Pose2d arriving facing its rotation; either may be followed by a
    /// Bias. A function answering `std::optional` of either is read as the
    /// route's command starts: its value is in the field frame the robot
    /// drives in, computed from the robot's field-relative pose, so it never
    /// mirrors. The function is called once, on the robot loop, and the leg
    /// then drives to that value as to any fixed waypoint. An empty answer or
    /// an exception fails the drive: the console says why, the leg's
    /// `run_on_failure` recovery runs, and the route's command ends without
    /// driving. An empty function throws `std::invalid_argument`.
    ///
    /// ```cpp
    /// .to(frc::Translation2d{3_m, 4_m})
    /// .to(frc::Pose2d{5_m, 2_m, 90_deg}, Bias::Toward(0.0, 0.5))
    /// Tempo::to([&] { return reef.nearest_branch(drive.pose()); })
    /// ```
    ///
    /// @param args a WPILib Translation2d or Pose2d, or a function answering
    ///     `std::optional` of either, optionally followed by a Bias
    /// @return this Composer, for chaining
    /// @throws std::invalid_argument if a supplied function is empty
    template <class... Args>
        requires detail::AuthoredGeometry<Args...>
    Composer& to(Args&&... args) & {
        return to(detail::lower(std::forward<Args>(args))...);
    }
    /// drive to a WPILib Translation2d with no heading required there, or to a
    /// WPILib Pose2d arriving facing its rotation; either may be followed by a
    /// Bias. A function answering `std::optional` of either is read once as the
    /// route's command starts.
    ///
    /// @param args a WPILib Translation2d or Pose2d, or a function answering
    ///     `std::optional` of either, optionally followed by a Bias
    /// @return this Composer, for chaining
    /// @throws std::invalid_argument if a supplied function is empty
    template <class... Args>
        requires detail::AuthoredGeometry<Args...>
    Composer&& to(Args&&... args) && {
        return std::move(to(detail::lower(std::forward<Args>(args))...));
    }
    /// drive to (x, y) with no heading required there. Tempo picks the
    /// heading that is fastest for the whole route: the robot keeps the
    /// heading it has when nothing later requires one, and otherwise starts
    /// turning toward the next waypoint heading or rotation target here. A
    /// Rotation Lock still holds its stretch. A differential drive faces its
    /// travel, as on every leg; a mecanum drive turns to face its travel,
    /// where its wheels are fastest. A Translation2d target is the same.
    ///
    /// @param x x of the target, in meters
    /// @param y y of the target, in meters
    /// @return this Composer, for chaining
    Composer& to(double x, double y) &;
    /// drive to (x, y) with no heading required there.
    ///
    /// @param x x of the target, in meters
    /// @param y y of the target, in meters
    /// @return this Composer, for chaining
    Composer&& to(double x, double y) &&;
    /// drive to (x, y) and arrive facing `heading_rad`, the waypoint heading.
    ///
    /// @param x x of the target, in meters
    /// @param y y of the target, in meters
    /// @param heading_rad the heading to arrive facing, in radians
    /// @return this Composer, for chaining
    Composer& to(double x, double y, double heading_rad) &;
    /// drive to (x, y) and arrive facing `heading_rad`, the waypoint heading.
    ///
    /// @param x x of the target, in meters
    /// @param y y of the target, in meters
    /// @param heading_rad the heading to arrive facing, in radians
    /// @return this Composer, for chaining
    Composer&& to(double x, double y, double heading_rad) &&;
    /// drive to (x, y), shaping the curve through it with `bias`. A trailing
    /// Bias shapes the curve through the target without moving it.
    /// On the last leg it is the direction the robot arrives from.
    ///
    /// @param x x of the target, in meters
    /// @param y y of the target, in meters
    /// @param bias the curve shape through the target; on the last leg, the direction
    ///     the robot arrives from
    /// @return this Composer, for chaining
    Composer& to(double x, double y, const Bias& bias) &;
    /// drive to (x, y), shaping the curve through it with `bias`.
    ///
    /// @param x x of the target, in meters
    /// @param y y of the target, in meters
    /// @param bias the curve shape through the target; on the last leg, the direction
    ///     the robot arrives from
    /// @return this Composer, for chaining
    Composer&& to(double x, double y, const Bias& bias) &&;
    /// drive to (x, y), arrive facing `heading_rad`, and shape the curve through
    /// the target with `bias` without moving it.
    ///
    /// @param x x of the target, in meters
    /// @param y y of the target, in meters
    /// @param heading_rad the heading to arrive facing, in radians
    /// @param bias the curve shape through the target; on the last leg, the direction
    ///     the robot arrives from
    /// @return this Composer, for chaining
    Composer& to(double x, double y, double heading_rad, const Bias& bias) &;
    /// drive to (x, y), arrive facing `heading_rad`, and shape the curve through
    /// the target with `bias` without moving it.
    ///
    /// @param x x of the target, in meters
    /// @param y y of the target, in meters
    /// @param heading_rad the heading to arrive facing, in radians
    /// @param bias the curve shape through the target; on the last leg, the direction
    ///     the robot arrives from
    /// @return this Composer, for chaining
    Composer&& to(double x, double y, double heading_rad, const Bias& bias) &&;

    /// what happens on arrival at leg targets: one option, named values, used
    /// like `Speed`. Sticky: applies to the leg it follows and every leg after,
    /// until changed.
    ///
    /// ```cpp
    /// .to(PICKUP).arrival(Arrival::Stop())   // stop at PICKUP (and each later target)
    /// .to(HUB).arrival(Arrival::Through())   // back to driving through
    /// .arrival(Arrival::through(0.9))        // explicit carry fraction
    /// .arrival(Arrival::pause(1.0))          // stop and hold
    /// ```
    ///
    /// @param arrival what the robot does at each target from this leg on
    /// @return this Composer, for chaining
    Composer& arrival(const Arrival& arrival) &;
    /// what happens on arrival at leg targets. Sticky: applies to the leg it
    /// follows and every leg after, until changed.
    ///
    /// @param arrival what the robot does at each target from this leg on
    /// @return this Composer, for chaining
    Composer&& arrival(const Arrival& arrival) &&;

    /// run `command` before this leg starts driving, and wait for it. Several
    /// run one after another in the order written: each starts once the one
    /// before it has ended.
    ///
    /// @param command the command to run and wait for
    /// @return this Composer, for chaining
    /// @throws std::invalid_argument if `command` is null
    Composer& run_before(CommandHandle command) &;
    /// run `command` before this leg starts driving, and wait for it.
    ///
    /// @param command the command to run and wait for
    /// @return this Composer, for chaining
    /// @throws std::invalid_argument if `command` is null
    Composer&& run_before(CommandHandle command) &&;
    /// before this leg starts driving, call `f` once; or, when `f` returns
    /// `bool`, wait with the robot holding still until it returns true.
    ///
    /// @param f called once, or, when it returns `bool`, each loop until it returns true
    /// @return this Composer, for chaining
    template <detail::NativeHookCallable F>
    Composer& run_before(F&& f) & {
        return run_before(adopt_hook(detail::native_once_or_wait(std::forward<F>(f))));
    }
    /// before this leg starts driving, call `f` once; or, when `f` returns
    /// `bool`, wait with the robot holding still until it returns true.
    ///
    /// @param f called once, or, when it returns `bool`, each loop until it returns true
    /// @return this Composer, for chaining
    template <detail::NativeHookCallable F>
    Composer&& run_before(F&& f) && {
        return std::move(*this).run_before(adopt_hook(detail::native_once_or_wait(std::forward<F>(f))));
    }
    /// run `command` once the robot has covered `fraction` of this leg's path
    /// distance, as `run(Condition::progress(fraction), command)`. It runs until
    /// it finishes or the route ends. The trigger fires before the waypoint
    /// counts as reached: an arrival within tolerance short of `fraction` fires
    /// it then. A leg that ends without arriving (`give_up_after`, `end_when`, a
    /// timeout) does not fire it.
    ///
    /// @param fraction how much of this leg's path distance the robot covers first,
    ///     from 0 to 1
    /// @param command the command to start; it runs until it finishes or the route ends
    /// @return this Composer, for chaining
    Composer& run(double fraction, CommandHandle command) & {
        return run(Condition::progress(fraction), command);
    }
    /// run `command` once the robot has covered `fraction` of this leg's path
    /// distance, as `run(Condition::progress(fraction), command)`.
    ///
    /// @param fraction how much of this leg's path distance the robot covers first,
    ///     from 0 to 1
    /// @param command the command to start; it runs until it finishes or the route ends
    /// @return this Composer, for chaining
    Composer&& run(double fraction, CommandHandle command) && {
        return std::move(*this).run(Condition::progress(fraction), command);
    }
    /// call `f` once when the robot has covered `fraction` of this leg's path
    /// distance, as `run(fraction, command)` starts its command.
    ///
    /// @param fraction how much of this leg's path distance the robot covers first,
    ///     from 0 to 1
    /// @param f the action to call once
    /// @return this Composer, for chaining
    template <detail::NativeHookCallable F>
    Composer& run(double fraction, F&& f) & {
        return run(Condition::progress(fraction), std::forward<F>(f));
    }
    /// call `f` once when the robot has covered `fraction` of this leg's path
    /// distance, as `run(fraction, command)` starts its command.
    ///
    /// @param fraction how much of this leg's path distance the robot covers first,
    ///     from 0 to 1
    /// @param f the action to call once
    /// @return this Composer, for chaining
    template <detail::NativeHookCallable F>
    Composer&& run(double fraction, F&& f) && {
        return std::move(*this).run(Condition::progress(fraction), std::forward<F>(f));
    }
    /// run `command` over a window of this leg: start it once the robot has
    /// covered `from` of the leg's path distance and end it, interrupted, at
    /// `to`, with 0 <= from <= to <= 1. A window also ends when the leg ends any
    /// other way: by arriving, `give_up_after`, `end_when` or a timeout.
    /// `run(0, 1, command)` runs it for the whole drive to this waypoint.
    ///
    /// @param from where the window starts, a fraction of this leg's path distance
    ///     from 0 to 1
    /// @param to where the window ends, a fraction from `from` to 1
    /// @param command the command to run over the window
    /// @return this Composer, for chaining
    Composer& run(double from, double to, CommandHandle command) &;
    /// run `command` over the window of this leg from `from` to `to`, fractions
    /// of its path distance, ending it, interrupted, at `to`.
    ///
    /// @param from where the window starts, a fraction of this leg's path distance
    ///     from 0 to 1
    /// @param to where the window ends, a fraction from `from` to 1
    /// @param command the command to run over the window
    /// @return this Composer, for chaining
    Composer&& run(double from, double to, CommandHandle command) &&;
    /// call `f` once as the window from `from` to `to` starts.
    ///
    /// @param from where the window starts, a fraction of this leg's path distance
    ///     from 0 to 1
    /// @param to where the window ends, a fraction from `from` to 1
    /// @param f the action to call once as the window starts
    /// @return this Composer, for chaining
    template <detail::NativeHookCallable F>
    Composer& run(double from, double to, F&& f) & {
        return run(from, to, adopt_hook(detail::native_once(std::forward<F>(f))));
    }
    /// call `f` once as the window from `from` to `to` starts.
    ///
    /// @param from where the window starts, a fraction of this leg's path distance
    ///     from 0 to 1
    /// @param to where the window ends, a fraction from `from` to 1
    /// @param f the action to call once as the window starts
    /// @return this Composer, for chaining
    template <detail::NativeHookCallable F>
    Composer&& run(double from, double to, F&& f) && {
        return std::move(*this).run(from, to, adopt_hook(detail::native_once(std::forward<F>(f))));
    }
    /// call `on_start` as the window from `from` to `to` starts, with no end
    /// action: `on_end` is optional, written `nullptr` where Java passes null
    /// and Python leaves it out.
    ///
    /// @param from where the window starts, a fraction of this leg's path distance
    ///     from 0 to 1
    /// @param to where the window ends, a fraction from `from` to 1
    /// @param on_start called once as the window starts; returns void
    /// @return this Composer, for chaining
    template <detail::NativeHookCallable Start>
    Composer& run(double from, double to, Start&& on_start, std::nullptr_t) & {
        static_assert(std::is_void_v<detail::HookResult<Start>>,
                      "[Tempo] a window action returns void");
        return run(from, to, adopt_hook(detail::make_window(
            std::function<void()>(std::forward<Start>(on_start)), {},
            detail::kStatelessCallable<Start>)));
    }
    /// call `on_start` as the window from `from` to `to` starts, with no end
    /// action: the last argument is `nullptr`.
    ///
    /// @param from where the window starts, a fraction of this leg's path distance
    ///     from 0 to 1
    /// @param to where the window ends, a fraction from `from` to 1
    /// @param on_start called once as the window starts; returns void
    /// @return this Composer, for chaining
    template <detail::NativeHookCallable Start>
    Composer&& run(double from, double to, Start&& on_start, std::nullptr_t) && {
        static_cast<Composer&>(*this).run(from, to, std::forward<Start>(on_start), nullptr);
        return std::move(*this);
    }
    /// call `on_start` as the window from `from` to `to` starts and `on_end`
    /// when it ends: at `to`, when the leg ends, or when something that needs
    /// the same hook takes over.
    ///
    /// @param from where the window starts, a fraction of this leg's path distance
    ///     from 0 to 1
    /// @param to where the window ends, a fraction from `from` to 1
    /// @param on_start called once as the window starts
    /// @param on_end called once as the window ends
    /// @return this Composer, for chaining
    template <detail::NativeHookCallable Start, detail::NativeHookCallable End>
    Composer& run(double from, double to, Start&& on_start, End&& on_end) & {
        return run(from, to, adopt_hook(detail::native_window(std::forward<Start>(on_start),
                                                std::forward<End>(on_end))));
    }
    /// call `on_start` as the window from `from` to `to` starts and `on_end`
    /// when it ends: at `to`, when the leg ends, or when something that needs
    /// the same hook takes over.
    ///
    /// @param from where the window starts, a fraction of this leg's path distance
    ///     from 0 to 1
    /// @param to where the window ends, a fraction from `from` to 1
    /// @param on_start called once as the window starts
    /// @param on_end called once as the window ends
    /// @return this Composer, for chaining
    template <detail::NativeHookCallable Start, detail::NativeHookCallable End>
    Composer&& run(double from, double to, Start&& on_start, End&& on_end) && {
        return std::move(*this).run(from, to, adopt_hook(detail::native_window(
            std::forward<Start>(on_start), std::forward<End>(on_end))));
    }
    /// run `command` once this leg reaches its target, and wait for it. Several
    /// run one after another in the order written, with `wait_until` among
    /// them. A leg that fails (its give-up time, a stall, a crossing it never
    /// drove) skips its `run_after` hooks; `run_on_failure` covers that ending.
    ///
    /// @param command the command to run and wait for
    /// @return this Composer, for chaining
    /// @throws std::invalid_argument if `command` is null
    Composer& run_after(CommandHandle command) &;
    /// run `command` once this leg reaches its target, and wait for it.
    ///
    /// @param command the command to run and wait for
    /// @return this Composer, for chaining
    /// @throws std::invalid_argument if `command` is null
    Composer&& run_after(CommandHandle command) &&;
    /// once this leg reaches its target, call `f` once; or, when `f` returns
    /// `bool`, wait with the robot holding still until it returns true.
    ///
    /// @param f called once, or, when it returns `bool`, each loop until it returns true
    /// @return this Composer, for chaining
    template <detail::NativeHookCallable F>
    Composer& run_after(F&& f) & {
        return run_after(adopt_hook(detail::native_once_or_wait(std::forward<F>(f))));
    }
    /// once this leg reaches its target, call `f` once; or, when `f` returns
    /// `bool`, wait with the robot holding still until it returns true.
    ///
    /// @param f called once, or, when it returns `bool`, each loop until it returns true
    /// @return this Composer, for chaining
    template <detail::NativeHookCallable F>
    Composer&& run_after(F&& f) && {
        return std::move(*this).run_after(adopt_hook(detail::native_once_or_wait(std::forward<F>(f))));
    }


    /// once this leg reaches its target, hold the robot still until `check`
    /// returns true, in order with the leg's `run_after` hooks. A check that
    /// never comes true holds the robot here; a timeout bounds the wait.
    ///
    /// @param check called each loop; the wait ends when it returns true
    /// @return this Composer, for chaining
    template <detail::NativeHookCallable F>
        requires std::same_as<detail::HookResult<F>, bool>
    Composer& wait_until(F&& check) & {
        return run_after(adopt_hook(detail::make_until(
            std::function<bool()>(std::forward<F>(check)), detail::kStatelessCallable<F>)));
    }
    /// once this leg reaches its target, hold the robot still until `check`
    /// returns true, in order with the leg's `run_after` hooks.
    ///
    /// @param check called each loop; the wait ends when it returns true
    /// @return this Composer, for chaining
    template <detail::NativeHookCallable F>
        requires std::same_as<detail::HookResult<F>, bool>
    Composer&& wait_until(F&& check) && {
        static_cast<Composer&>(*this).wait_until(std::forward<F>(check));
        return std::move(*this);
    }
    /// once this leg reaches its target, hold the robot still until `check`
    /// returns true or `timeout` has passed, whichever comes first, in order
    /// with the leg's `run_after` hooks. Running out of time is not a failure:
    /// the route goes on. `timeout` is a WPILib time such as `2_s`, or a
    /// `std::chrono` duration.
    ///
    /// @param check called each loop; the wait ends when it returns true
    /// @param timeout the longest wait, a WPILib time such as `2_s` or a
    ///     `std::chrono` duration
    /// @return this Composer, for chaining
    template <detail::NativeHookCallable F, detail::SetlistTime Duration>
        requires std::same_as<detail::HookResult<F>, bool>
    Composer& wait_until(F&& check, const Duration& timeout) & {
        return run_after(adopt_hook(detail::make_timed_until(
            std::function<bool()>(std::forward<F>(check)),
            detail::SetlistDuration<std::remove_cvref_t<Duration>>::seconds(timeout),
            detail::kStatelessCallable<F>)));
    }
    /// once this leg reaches its target, hold the robot still until `check`
    /// returns true or `timeout` has passed, whichever comes first. Running out
    /// of time is not a failure: the route goes on.
    ///
    /// @param check called each loop; the wait ends when it returns true
    /// @param timeout the longest wait, a WPILib time such as `2_s` or a
    ///     `std::chrono` duration
    /// @return this Composer, for chaining
    template <detail::NativeHookCallable F, detail::SetlistTime Duration>
        requires std::same_as<detail::HookResult<F>, bool>
    Composer&& wait_until(F&& check, const Duration& timeout) && {
        static_cast<Composer&>(*this).wait_until(std::forward<F>(check), timeout);
        return std::move(*this);
    }

    /// run `command` while `condition` holds, from the start of the drive to
    /// this waypoint until the route ends. It starts on the loop the condition
    /// comes to hold and is interrupted on the loop it stops holding or when
    /// the route ends, however it ends; it starts again each time the
    /// condition comes to hold again. One that finishes on its own waits for
    /// the next time. The condition is a state: `Condition::near`, `inside`,
    /// `match_time`, `when` or a combination; another throws
    /// `std::invalid_argument`.
    ///
    /// @param condition the state that gates it: `Condition::near`, `inside`,
    ///     `match_time`, `when` or a combination
    /// @param command the command to run while `condition` holds
    /// @return this Composer, for chaining
    /// @throws std::invalid_argument if `condition` is not a state
    Composer& run_while(const Condition& condition, CommandHandle command) &;
    /// run `command` while `condition` holds, from the start of the drive to
    /// this waypoint until the route ends.
    ///
    /// @param condition the state that gates it: `Condition::near`, `inside`,
    ///     `match_time`, `when` or a combination
    /// @param command the command to run while `condition` holds
    /// @return this Composer, for chaining
    /// @throws std::invalid_argument if `condition` is not a state
    Composer&& run_while(const Condition& condition, CommandHandle command) &&;
    /// call `on_start` each time `condition` comes to hold.
    ///
    /// @param condition the state that gates it: `Condition::near`, `inside`,
    ///     `match_time`, `when` or a combination
    /// @param on_start called each time `condition` comes to hold; returns void
    /// @return this Composer, for chaining
    template <detail::NativeHookCallable Start>
    Composer& run_while(const Condition& condition, Start&& on_start) & {
        static_assert(std::is_void_v<detail::HookResult<Start>>,
                      "[Tempo] a run_while action returns void");
        return run_while(condition, adopt_hook(detail::make_window(
            std::function<void()>(std::forward<Start>(on_start)), {},
            detail::kStatelessCallable<Start>)));
    }
    /// call `on_start` each time `condition` comes to hold.
    ///
    /// @param condition the state that gates it: `Condition::near`, `inside`,
    ///     `match_time`, `when` or a combination
    /// @param on_start called each time `condition` comes to hold; returns void
    /// @return this Composer, for chaining
    template <detail::NativeHookCallable Start>
    Composer&& run_while(const Condition& condition, Start&& on_start) && {
        static_cast<Composer&>(*this).run_while(condition, std::forward<Start>(on_start));
        return std::move(*this);
    }
    /// call `on_start` each time `condition` comes to hold and `on_end` each
    /// time it stops holding, and as the route ends while it holds, however
    /// the route ends.
    ///
    /// @param condition the state that gates it: `Condition::near`, `inside`,
    ///     `match_time`, `when` or a combination
    /// @param on_start called each time `condition` comes to hold
    /// @param on_end called each time `condition` stops holding, and as the route
    ///     ends while it holds
    /// @return this Composer, for chaining
    template <detail::NativeHookCallable Start, detail::NativeHookCallable End>
    Composer& run_while(const Condition& condition, Start&& on_start, End&& on_end) & {
        return run_while(condition, adopt_hook(detail::native_window(
            std::forward<Start>(on_start), std::forward<End>(on_end))));
    }
    /// call `on_start` each time `condition` comes to hold and `on_end` each
    /// time it stops holding, and as the route ends while it holds.
    ///
    /// @param condition the state that gates it: `Condition::near`, `inside`,
    ///     `match_time`, `when` or a combination
    /// @param on_start called each time `condition` comes to hold
    /// @param on_end called each time `condition` stops holding, and as the route
    ///     ends while it holds
    /// @return this Composer, for chaining
    template <detail::NativeHookCallable Start, detail::NativeHookCallable End>
    Composer&& run_while(const Condition& condition, Start&& on_start, End&& on_end) && {
        static_cast<Composer&>(*this).run_while(condition, std::forward<Start>(on_start),
                                                std::forward<End>(on_end));
        return std::move(*this);
    }

    /// run `setlist`'s steps in place as a hook: before this leg drives, in
    /// order with its other `run_before` hooks. The Setlist must not drive: one
    /// with a drive or a drivetrain command fails the freeze with
    /// `std::invalid_argument`. Its `finally_do` actions run as it ends.
    ///
    /// @param setlist the Setlist whose steps run; it must not drive
    /// @return this Composer, for chaining
    Composer& run_before(const Setlist& setlist) & {
        return run_before(adopt_hook(detail::setlist_hook("runBefore", setlist)));
    }
    /// run `setlist`'s steps in place before this leg drives, in order with its
    /// other `run_before` hooks.
    ///
    /// @param setlist the Setlist whose steps run; it must not drive
    /// @return this Composer, for chaining
    Composer&& run_before(const Setlist& setlist) && {
        static_cast<Composer&>(*this).run_before(setlist);
        return std::move(*this);
    }
    /// run `setlist`'s steps once this leg reaches its target, in order with
    /// its other `run_after` hooks: `.to(HUB).run_after(shot)`.
    ///
    /// @param setlist the Setlist whose steps run; it must not drive
    /// @return this Composer, for chaining
    Composer& run_after(const Setlist& setlist) & {
        return run_after(adopt_hook(detail::setlist_hook("runAfter", setlist)));
    }
    /// run `setlist`'s steps once this leg reaches its target, in order with its
    /// other `run_after` hooks.
    ///
    /// @param setlist the Setlist whose steps run; it must not drive
    /// @return this Composer, for chaining
    Composer&& run_after(const Setlist& setlist) && {
        static_cast<Composer&>(*this).run_after(setlist);
        return std::move(*this);
    }
    /// run `setlist`'s steps at `fraction` of this leg's path distance while
    /// the robot keeps driving: `.run(0.8, shot)`.
    ///
    /// @param fraction how much of this leg's path distance the robot covers first,
    ///     from 0 to 1
    /// @param setlist the Setlist whose steps run; it must not drive
    /// @return this Composer, for chaining
    Composer& run(double fraction, const Setlist& setlist) & {
        return run(fraction, adopt_hook(detail::setlist_hook("run", setlist)));
    }
    /// run `setlist`'s steps at `fraction` of this leg's path distance while the
    /// robot keeps driving.
    ///
    /// @param fraction how much of this leg's path distance the robot covers first,
    ///     from 0 to 1
    /// @param setlist the Setlist whose steps run; it must not drive
    /// @return this Composer, for chaining
    Composer&& run(double fraction, const Setlist& setlist) && {
        static_cast<Composer&>(*this).run(fraction, setlist);
        return std::move(*this);
    }
    /// run `setlist`'s steps over the window from `from` to `to`.
    ///
    /// @param from where the window starts, a fraction of this leg's path distance
    ///     from 0 to 1
    /// @param to where the window ends, a fraction from `from` to 1
    /// @param setlist the Setlist whose steps run; it must not drive
    /// @return this Composer, for chaining
    Composer& run(double from, double to, const Setlist& setlist) & {
        return run(from, to, adopt_hook(detail::setlist_hook("run", setlist)));
    }
    /// run `setlist`'s steps over the window from `from` to `to`.
    ///
    /// @param from where the window starts, a fraction of this leg's path distance
    ///     from 0 to 1
    /// @param to where the window ends, a fraction from `from` to 1
    /// @param setlist the Setlist whose steps run; it must not drive
    /// @return this Composer, for chaining
    Composer&& run(double from, double to, const Setlist& setlist) && {
        static_cast<Composer&>(*this).run(from, to, setlist);
        return std::move(*this);
    }
    /// run `setlist`'s steps when `when` fires along this leg.
    ///
    /// @param when the Condition that starts the steps
    /// @param setlist the Setlist whose steps run; it must not drive
    /// @return this Composer, for chaining
    Composer& run(const Condition& when, const Setlist& setlist) & {
        return run(when, adopt_hook(detail::setlist_hook("run", setlist)));
    }
    /// run `setlist`'s steps when `when` fires along this leg.
    ///
    /// @param when the Condition that starts the steps
    /// @param setlist the Setlist whose steps run; it must not drive
    /// @return this Composer, for chaining
    Composer&& run(const Condition& when, const Setlist& setlist) && {
        static_cast<Composer&>(*this).run(when, setlist);
        return std::move(*this);
    }
    /// run `setlist`'s steps each time `condition` comes to hold, and end them,
    /// interrupted, each time it stops holding.
    ///
    /// @param condition the state that gates it: `Condition::near`, `inside`,
    ///     `match_time`, `when` or a combination
    /// @param setlist the Setlist whose steps run; it must not drive
    /// @return this Composer, for chaining
    Composer& run_while(const Condition& condition, const Setlist& setlist) & {
        return run_while(condition, adopt_hook(detail::setlist_hook("runWhile", setlist)));
    }
    /// run `setlist`'s steps each time `condition` comes to hold, and end them,
    /// interrupted, each time it stops holding.
    ///
    /// @param condition the state that gates it: `Condition::near`, `inside`,
    ///     `match_time`, `when` or a combination
    /// @param setlist the Setlist whose steps run; it must not drive
    /// @return this Composer, for chaining
    Composer&& run_while(const Condition& condition, const Setlist& setlist) && {
        static_cast<Composer&>(*this).run_while(condition, setlist);
        return std::move(*this);
    }

    /// give up on this leg after `duration_s` and move on.
    ///
    /// @param duration_s how long the leg may drive before it gives up, in seconds;
    ///     positive
    /// @return this Composer, for chaining
    /// @throws std::invalid_argument if `duration_s` is not positive and finite
    Composer& give_up_after(double duration_s) &;
    /// give up on this leg after `duration_s` and move on.
    ///
    /// @param duration_s how long the leg may drive before it gives up, in seconds;
    ///     positive
    /// @return this Composer, for chaining
    /// @throws std::invalid_argument if `duration_s` is not positive and finite
    Composer&& give_up_after(double duration_s) &&;
    /// end this leg early when `check` goes true, however far along it is.
    ///
    /// @param check a `Condition::when` check
    /// @return this Composer, for chaining
    /// @throws std::invalid_argument if `check` is not a `Condition::when` check
    Composer& end_when(const Condition& check) &;
    /// end this leg early when `check` goes true, however far along it is.
    ///
    /// @param check a `Condition::when` check
    /// @return this Composer, for chaining
    /// @throws std::invalid_argument if `check` is not a `Condition::when` check
    Composer&& end_when(const Condition& check) &&;
    /// end this leg early when `trigger` returns true, however far along it is.
    /// An empty function clears the leg's end check.
    ///
    /// @param trigger called each loop while the leg drives
    /// @return this Composer, for chaining
    Composer& end_when(std::function<bool()> trigger) &;
    /// end this leg early when `trigger` returns true, however far along it is.
    /// An empty function clears the leg's end check.
    ///
    /// @param trigger called each loop while the leg drives
    /// @return this Composer, for chaining
    Composer&& end_when(std::function<bool()> trigger) &&;
    /// end this leg and run `fallback` if the robot stalls, or if the leg
    /// outlives a `give_up_after` deadline set on it. A stall is a robot
    /// commanded above 0.15 m/s that closes less than 5 cm on its path for
    /// 0.75 s. The route continues with the next leg once the fallback starts.
    /// The fallback outlives the route: the auto that runs the route keeps
    /// running it until it finishes.
    ///
    /// @param fallback the command to run when the leg fails; it outlives the route
    /// @return this Composer, for chaining
    /// @throws std::invalid_argument if `fallback` is null
    Composer& run_on_failure(CommandHandle fallback) &;
    /// end this leg and run `fallback` if the robot stalls, or if the leg
    /// outlives a `give_up_after` deadline set on it.
    ///
    /// @param fallback the command to run when the leg fails; it outlives the route
    /// @return this Composer, for chaining
    /// @throws std::invalid_argument if `fallback` is null
    Composer&& run_on_failure(CommandHandle fallback) &&;
    /// call `f` once where `run_on_failure(command)` would start its command.
    ///
    /// @param f the action to call once if the leg fails
    /// @return this Composer, for chaining
    template <detail::NativeHookCallable F>
    Composer& run_on_failure(F&& f) & {
        return run_on_failure(adopt_hook(detail::native_once(std::forward<F>(f))));
    }
    /// call `f` once where `run_on_failure(command)` would start its command.
    ///
    /// @param f the action to call once if the leg fails
    /// @return this Composer, for chaining
    template <detail::NativeHookCallable F>
    Composer&& run_on_failure(F&& f) && {
        return std::move(*this).run_on_failure(adopt_hook(detail::native_once(std::forward<F>(f))));
    }
    /// hand this waypoint's arrival to `command`, the team's own drivetrain
    /// command such as a vision align. Tempo drives the leg until it would
    /// arrive, then stops commanding the drivetrain and runs `command`; when it
    /// ends, the robot has arrived. The waypoint's `run_after` commands run
    /// next, and the next leg starts from wherever the command left the robot:
    /// on the leg planned from this waypoint when the robot stands near it, and
    /// planned afresh otherwise. `command` may require the drivetrain; it is the
    /// one hook that can. `give_up_after` still ends the leg, interrupting
    /// `command` and running `run_on_failure`, and `end_when` ends it too. The
    /// stall check does not judge the leg while `command` drives.
    /// After the command ends, Tempo steps from the drivetrain's measured
    /// speeds within the leg's limits. Without a measured-speed supplier it
    /// steps from rest; a final leg with no remaining hooks completes after
    /// one zero tick. Braking from motion left by the arrival command requires
    /// a finite measured-speed reading.
    ///
    /// @param command the drivetrain command that performs the arrival
    /// @return this Composer, for chaining
    /// @throws std::invalid_argument if `command` is null
    /// @throws std::logic_error if this waypoint already has an `arrive_with` command
    Composer& arrive_with(CommandHandle command) &;
    /// hand this waypoint's arrival to `command`, the team's own drivetrain
    /// command such as a vision align. Tempo drives the leg until it would
    /// arrive, then runs `command`; when it ends, the robot has arrived.
    ///
    /// @param command the drivetrain command that performs the arrival
    /// @return this Composer, for chaining
    /// @throws std::invalid_argument if `command` is null
    /// @throws std::logic_error if this waypoint already has an `arrive_with` command
    Composer&& arrive_with(CommandHandle command) &&;
    /// hand this waypoint's arrival to `command` from `fraction` of the way
    /// here, between 0 (leaving the previous waypoint) and 1 (arriving),
    /// measured as `Condition::progress` measures it.
    ///
    /// @param fraction where `command` takes over, a fraction of this leg's path
    ///     distance from 0 to 1
    /// @param command the drivetrain command that performs the arrival
    /// @return this Composer, for chaining
    /// @throws std::invalid_argument if `fraction` is outside [0, 1] or `command` is null
    /// @throws std::logic_error if this waypoint already has an `arrive_with` command
    Composer& arrive_with(double fraction, CommandHandle command) &;
    /// hand this waypoint's arrival to `command` from `fraction` of the way
    /// here, between 0 (leaving the previous waypoint) and 1 (arriving).
    ///
    /// @param fraction where `command` takes over, a fraction of this leg's path
    ///     distance from 0 to 1
    /// @param command the drivetrain command that performs the arrival
    /// @return this Composer, for chaining
    /// @throws std::invalid_argument if `fraction` is outside [0, 1] or `command` is null
    /// @throws std::logic_error if this waypoint already has an `arrive_with` command
    Composer&& arrive_with(double fraction, CommandHandle command) &&;
    /// how close counts as arrived, for this leg only.
    ///
    /// The tolerance both ends the leg sooner when the robot arrives ahead of
    /// its trajectory clock and holds the leg open when it has not: a leg does
    /// not finish on that clock while the robot is outside this tolerance.
    ///
    /// @param translation_m distance from the waypoint that counts as arrived, in meters
    /// @param rotation_rad heading error that counts as arrived, in radians
    /// @return this Composer, for chaining
    /// @throws std::invalid_argument if either tolerance is negative or not finite
    Composer& arrive_within(double translation_m, double rotation_rad) &;
    /// how close counts as arrived, for this leg only.
    ///
    /// @param translation_m distance from the waypoint that counts as arrived, in meters
    /// @param rotation_rad heading error that counts as arrived, in radians
    /// @return this Composer, for chaining
    /// @throws std::invalid_argument if either tolerance is negative or not finite
    Composer&& arrive_within(double translation_m, double rotation_rad) &&;

    /// Hardware-derived limits for the next to(...) and every later leg until
    /// changed. The open leg keeps its limits, except the leg a `Tempo::to(...)`
    /// starter opened, which takes them until the route's next to(...):
    /// `Tempo::to(kHub).speed(Speed::Half)` drives to the hub at half speed.
    ///
    /// @param level the named limits to drive at
    /// @return this Composer, for chaining
    Composer& speed(Speed level) &;
    /// hardware-derived limits for the next to(...) and every later leg until
    /// changed, and for the leg a `Tempo::to(...)` starter opened.
    ///
    /// @param level the named limits to drive at
    /// @return this Composer, for chaining
    Composer&& speed(Speed level) &&;
    /// SI limits for the next to(...) and every later leg until changed, and for
    /// the leg a `Tempo::to(...)` starter opened until the route's next to(...).
    /// Values are finite and positive: m/s, m/s^2 and m/s^2. Boundary velocities
    /// default to zero and the optional steering-rate cap is disabled. The leg's
    /// plan keeps within them, and the speed Tempo commands stays within the
    /// velocity. Feedback that makes up a lag or a push may ask for more
    /// acceleration than these, up to the drivetrain's ceilings: its wheel free
    /// speed, the motor force at the current limit and wheel grip. A value above
    /// the robot's Speed::Full is lowered to it.
    ///
    /// @param max_velocity_mps maximum velocity, in meters per second
    /// @param max_acceleration_mps2 maximum acceleration, in meters per second squared
    /// @param max_centripetal_mps2 maximum centripetal acceleration, in meters per
    ///     second squared
    /// @return this Composer, for chaining
    /// @throws std::invalid_argument if a limit is not positive and finite
    Composer& limits(double max_velocity_mps, double max_acceleration_mps2,
                     double max_centripetal_mps2) &;
    /// SI limits for the next to(...) and every later leg until changed, and for
    /// the leg a `Tempo::to(...)` starter opened until the route's next to(...).
    ///
    /// @param max_velocity_mps maximum velocity, in meters per second
    /// @param max_acceleration_mps2 maximum acceleration, in meters per second squared
    /// @param max_centripetal_mps2 maximum centripetal acceleration, in meters per
    ///     second squared
    /// @return this Composer, for chaining
    /// @throws std::invalid_argument if a limit is not positive and finite
    Composer&& limits(double max_velocity_mps, double max_acceleration_mps2,
                      double max_centripetal_mps2) &&;
    /// Sticky SI limits including chassis rotation in rad/s and rad/s^2.
    ///
    /// @param max_velocity_mps maximum velocity, in meters per second
    /// @param max_acceleration_mps2 maximum acceleration, in meters per second squared
    /// @param max_centripetal_mps2 maximum centripetal acceleration, in meters per
    ///     second squared
    /// @param max_angular_velocity_rad_s maximum chassis rotation rate, in radians per
    ///     second; 0 inherits the robot's
    /// @param max_angular_acceleration_rad_s2 maximum chassis angular acceleration, in
    ///     radians per second squared; 0 inherits the robot's
    /// @return this Composer, for chaining
    /// @throws std::invalid_argument if a linear limit is not positive and finite, or
    ///     an angular limit is negative or not finite
    Composer& limits(double max_velocity_mps, double max_acceleration_mps2,
                     double max_centripetal_mps2, double max_angular_velocity_rad_s,
                     double max_angular_acceleration_rad_s2) &;
    /// Sticky SI limits including chassis rotation in rad/s and rad/s^2.
    ///
    /// @param max_velocity_mps maximum velocity, in meters per second
    /// @param max_acceleration_mps2 maximum acceleration, in meters per second squared
    /// @param max_centripetal_mps2 maximum centripetal acceleration, in meters per
    ///     second squared
    /// @param max_angular_velocity_rad_s maximum chassis rotation rate, in radians per
    ///     second; 0 inherits the robot's
    /// @param max_angular_acceleration_rad_s2 maximum chassis angular acceleration, in
    ///     radians per second squared; 0 inherits the robot's
    /// @return this Composer, for chaining
    /// @throws std::invalid_argument if a linear limit is not positive and finite, or
    ///     an angular limit is negative or not finite
    Composer&& limits(double max_velocity_mps, double max_acceleration_mps2,
                      double max_centripetal_mps2, double max_angular_velocity_rad_s,
                      double max_angular_acceleration_rad_s2) &&;
    /// Full constraints for the next to(...) and every later leg until changed,
    /// including boundary velocities and the optional steering-rate cap.
    /// The open leg keeps its limits, except the leg a `Tempo::to(...)` starter
    /// opened, which takes them until the route's next to(...).
    ///
    /// @param constraints the limits, in SI units
    /// @return this Composer, for chaining
    /// @throws std::invalid_argument if a linear limit is not positive and finite, or
    ///     another value is negative or not finite
    Composer& limits(const TrajectoryConstraints& constraints) &;
    /// Full constraints for the next to(...) and every later leg until changed,
    /// including boundary velocities and the optional steering-rate cap.
    ///
    /// @param constraints the limits, in SI units
    /// @return this Composer, for chaining
    /// @throws std::invalid_argument if a linear limit is not positive and finite, or
    ///     another value is negative or not finite
    Composer&& limits(const TrajectoryConstraints& constraints) &&;
    /// keep the planned path inside `region` for this leg.
    ///
    /// @param region the convex area the path stays inside, in the authored field frame
    /// @return this Composer, for chaining
    Composer& stay_within(const Region& region) &;
    /// keep the planned path inside `region` for this leg.
    ///
    /// @param region the convex area the path stays inside, in the authored field frame
    /// @return this Composer, for chaining
    Composer&& stay_within(const Region& region) &&;
    /// keep the planned path inside a game-pack element, for this leg.
    ///
    /// @param zone the pack element whose bounds the path stays inside
    /// @return this Composer, for chaining
    Composer& stay_within(const Zone& zone) &;
    /// keep the planned path inside a game-pack element, for this leg.
    ///
    /// @param zone the pack element whose bounds the path stays inside
    /// @return this Composer, for chaining
    Composer&& stay_within(const Zone& zone) &&;
    /// keep the planned path out of `region`, for the whole route.
    ///
    /// @param region the area the path stays out of, in the authored field frame
    /// @return this Composer, for chaining
    Composer& avoid(const Region& region) &;
    /// keep the planned path out of `region`, for the whole route.
    ///
    /// @param region the area the path stays out of, in the authored field frame
    /// @return this Composer, for chaining
    Composer&& avoid(const Region& region) &&;
    /// re-enable a pack avoid zone this route had turned off.
    ///
    /// @param zone the pack avoid zone to enable again
    /// @return this Composer, for chaining
    Composer& allow(const Zone& zone) &;
    /// re-enable a pack avoid zone this route had turned off.
    ///
    /// @param zone the pack avoid zone to enable again
    /// @return this Composer, for chaining
    Composer&& allow(const Zone& zone) &&;
    /// turn off a pack avoid zone for this route.
    ///
    /// @param zone the pack avoid zone to turn off
    /// @return this Composer, for chaining
    Composer& ignore(const Zone& zone) &;
    /// turn off a pack avoid zone for this route.
    ///
    /// @param zone the pack avoid zone to turn off
    /// @return this Composer, for chaining
    Composer&& ignore(const Zone& zone) &&;
    /// cross `terrain` on this leg. The terrain id is resolved against the
    /// loaded game pack when the route is built; an unknown id throws instead
    /// of silently skipping the crossing.
    ///
    /// @param terrain the game-pack terrain to cross
    /// @return this Composer, for chaining
    Composer& cross(const Terrain& terrain) &;
    /// cross `terrain` on this leg. An unknown terrain id throws instead of
    /// silently skipping the crossing.
    ///
    /// @param terrain the game-pack terrain to cross
    /// @return this Composer, for chaining
    Composer&& cross(const Terrain& terrain) &&;

    /// Turn to `heading_rad` by `fraction` of the distance along this leg, 0
    /// leaving the previous waypoint and 1 arriving. It bakes into the leg's
    /// planned heading profile; several targets on one leg stack. A trailing
    /// `turn_rate_rad_s` caps how fast the robot turns to reach it.
    ///
    /// ```cpp
    /// .to(4.0, 2.0).rotation_target(0.5, std::numbers::pi / 2)
    /// .to(6.0, 2.0, 0.0).rotation_target(0.25, 1.0, rates::deg_per_sec(180))
    /// ```
    ///
    /// A fraction outside [0, 1], a non-finite heading, or a rate that is not
    /// positive and finite throws `std::invalid_argument`. A differential
    /// drivetrain faces along its path, so a leg it drives refuses a rotation
    /// target when the route freezes.
    ///
    /// @param fraction where along this leg the heading is reached, a fraction of its
    ///     path distance from 0 to 1
    /// @param heading_rad the heading to face there, in radians in the field frame
    /// @return this Composer, for chaining
    /// @throws std::invalid_argument if `fraction` is outside [0, 1], the heading is
    ///     not finite, or a rate is not positive and finite
    Composer& rotation_target(double fraction, double heading_rad) &;
    /// turn to `heading_rad` by `fraction` of the distance along this leg, 0
    /// leaving the previous waypoint and 1 arriving.
    ///
    /// @param fraction where along this leg the heading is reached, a fraction of its
    ///     path distance from 0 to 1
    /// @param heading_rad the heading to face there, in radians in the field frame
    /// @return this Composer, for chaining
    /// @throws std::invalid_argument if `fraction` is outside [0, 1], the heading is
    ///     not finite, or a rate is not positive and finite
    Composer&& rotation_target(double fraction, double heading_rad) &&;
    /// turn to `heading_rad` by `fraction` of the distance along this leg,
    /// turning no faster than `turn_rate_rad_s`. The target is reached late when
    /// the cap prevents reaching it by its position.
    ///
    /// @param fraction where along this leg the heading is reached, a fraction of its
    ///     path distance from 0 to 1
    /// @param heading_rad the heading to face there, in radians in the field frame
    /// @param turn_rate_rad_s the fastest the robot turns to reach it, in radians per
    ///     second; positive
    /// @return this Composer, for chaining
    /// @throws std::invalid_argument if `fraction` is outside [0, 1], the heading is
    ///     not finite, or a rate is not positive and finite
    Composer& rotation_target(double fraction, double heading_rad, double turn_rate_rad_s) &;
    /// turn to `heading_rad` by `fraction` of the distance along this leg,
    /// turning no faster than `turn_rate_rad_s`. The target is reached late when
    /// the cap prevents reaching it by its position.
    ///
    /// @param fraction where along this leg the heading is reached, a fraction of its
    ///     path distance from 0 to 1
    /// @param heading_rad the heading to face there, in radians in the field frame
    /// @param turn_rate_rad_s the fastest the robot turns to reach it, in radians per
    ///     second; positive
    /// @return this Composer, for chaining
    /// @throws std::invalid_argument if `fraction` is outside [0, 1], the heading is
    ///     not finite, or a rate is not positive and finite
    Composer&& rotation_target(double fraction, double heading_rad, double turn_rate_rad_s) &&;

    /// Aim at a target while driving this leg. The target is a fixed field
    /// point, a fixed pose's translation, a live point (a function answering
    /// `std::optional<Translation2d>`) or a live heading in radians
    /// (`std::function<std::optional<double>()>`); a live value of
    /// `std::nullopt` falls back to the planned heading for that tick. Fixed
    /// points mirror with the alliance; live ones are read as given.
    ///
    /// ```cpp
    /// .aim_target(kHub)                                   // the whole leg
    /// .aim_target(0.5, kHub)                              // from halfway to the end
    /// .aim_target(0.2, 0.8, kHub)                         // a window along the leg
    /// .aim_target(Condition::entered("shootingZone"), kHub)
    /// .aim_target([] { return vision.target(); })         // a live point
    /// .aim_target(kHub, rates::deg_per_sec(180))          // turn rate cap
    /// ```
    ///
    /// The whole-leg form replaces an earlier whole-leg aim on the leg and the
    /// leg's waypoint heading. A fraction arms the aim once the robot has
    /// covered that much of the leg's distance; a window retires it at `to`,
    /// and the heading returns to the aim armed most recently that is still in
    /// its window, else the planned heading. A `to` of 1 holds the aim to the
    /// end. A state condition (`inside`, `when`, `always`) steers only while
    /// it holds: the aim releases when the condition stops holding and arms
    /// again, as the most recent aim, when it holds again. An edge condition
    /// (`entered`, `exited`, `passed`) arms the aim at the event, and the aim
    /// then holds to the end of the leg. A change from one aim to another, or
    /// back to the planned heading, turns at the incoming aim's rate cap, else
    /// the outgoing one's, else the robot's angular-velocity limit.
    /// Conditions that time a command (progress, remaining, match_time) cannot
    /// arm an aim and throw `std::invalid_argument`, as do positions outside
    /// [0, 1], a window that does not start before it ends, and a turn rate
    /// that is not positive and finite. A differential drivetrain faces along
    /// its path, so a leg it drives refuses an aim target when the route
    /// freezes.
    /// the aim forms taking a target: a WPILib Translation2d, a WPILib
    /// Pose2d's translation, or a function answering
    /// `std::optional<Translation2d>`, after nothing, a fraction, a `from, to`
    /// window or a Condition, and before an optional turn rate cap.
    ///
    /// @param args the optional fraction, window or Condition, then the target, then
    ///     an optional turn rate cap in radians per second
    /// @return this Composer, for chaining
    /// @throws std::invalid_argument for a position outside [0, 1], a window that does
    ///     not start before it ends, a Condition that times a command, or a turn rate
    ///     that is not positive and finite
    template <class... Args>
        requires detail::AuthoredGeometry<Args...>
    Composer& aim_target(Args&&... args) & {
        return aim_target(detail::lower(std::forward<Args>(args))...);
    }
    /// aim at a target while driving this leg: a WPILib Translation2d, a WPILib
    /// Pose2d's translation, or a function answering `std::optional<Translation2d>`,
    /// after nothing, a fraction, a `from, to` window or a Condition, and before an
    /// optional turn rate cap.
    ///
    /// @param args the optional fraction, window or Condition, then the target, then
    ///     an optional turn rate cap in radians per second
    /// @return this Composer, for chaining
    /// @throws std::invalid_argument for a position outside [0, 1], a window that does
    ///     not start before it ends, a Condition that times a command, or a turn rate
    ///     that is not positive and finite
    template <class... Args>
        requires detail::AuthoredGeometry<Args...>
    Composer&& aim_target(Args&&... args) && {
        return std::move(aim_target(detail::lower(std::forward<Args>(args))...));
    }
    /// hold a field-frame heading read fresh every loop, such as a shot solver's,
    /// for the whole leg.
    ///
    /// @param heading_rad answers the heading to face each loop, in radians in the
    ///     field frame and never mirrored, or `std::nullopt` for the planned heading
    /// @return this Composer, for chaining
    Composer& aim_target(std::function<std::optional<double>()> heading_rad) &;
    /// hold a field-frame heading read fresh every loop, such as a shot solver's,
    /// for the whole leg.
    ///
    /// @param heading_rad answers the heading to face each loop, in radians in the
    ///     field frame and never mirrored, or `std::nullopt` for the planned heading
    /// @return this Composer, for chaining
    Composer&& aim_target(std::function<std::optional<double>()> heading_rad) &&;
    /// hold a field-frame heading read fresh every loop for the whole leg,
    /// turning no faster than `turn_rate_rad_s`.
    ///
    /// @param heading_rad answers the heading to face each loop, in radians in the
    ///     field frame and never mirrored, or `std::nullopt` for the planned heading
    /// @param turn_rate_rad_s the fastest the robot turns toward the aim, in radians
    ///     per second; positive
    /// @return this Composer, for chaining
    /// @throws std::invalid_argument if `turn_rate_rad_s` is not positive and finite
    Composer& aim_target(std::function<std::optional<double>()> heading_rad, double turn_rate_rad_s) &;
    /// hold a field-frame heading read fresh every loop for the whole leg,
    /// turning no faster than `turn_rate_rad_s`.
    ///
    /// @param heading_rad answers the heading to face each loop, in radians in the
    ///     field frame and never mirrored, or `std::nullopt` for the planned heading
    /// @param turn_rate_rad_s the fastest the robot turns toward the aim, in radians
    ///     per second; positive
    /// @return this Composer, for chaining
    /// @throws std::invalid_argument if `turn_rate_rad_s` is not positive and finite
    Composer&& aim_target(std::function<std::optional<double>()> heading_rad, double turn_rate_rad_s) &&;

    /// hold a live heading from `fraction` of the way along the leg to its end.
    ///
    /// @param fraction where the aim arms, a fraction of this leg's path distance
    ///     from 0 to 1
    /// @param heading_rad answers the heading to face each loop, in radians in the
    ///     field frame and never mirrored, or `std::nullopt` for the planned heading
    /// @return this Composer, for chaining
    /// @throws std::invalid_argument if `fraction` is outside [0, 1]
    Composer& aim_target(double fraction, std::function<std::optional<double>()> heading_rad) &;
    /// hold a live heading from `fraction` of the way along the leg to its end.
    ///
    /// @param fraction where the aim arms, a fraction of this leg's path distance
    ///     from 0 to 1
    /// @param heading_rad answers the heading to face each loop, in radians in the
    ///     field frame and never mirrored, or `std::nullopt` for the planned heading
    /// @return this Composer, for chaining
    /// @throws std::invalid_argument if `fraction` is outside [0, 1]
    Composer&& aim_target(double fraction, std::function<std::optional<double>()> heading_rad) &&;
    /// hold a live heading from `fraction` of the way along the leg to its end,
    /// turning no faster than `turn_rate_rad_s`.
    ///
    /// @param fraction where the aim arms, a fraction of this leg's path distance
    ///     from 0 to 1
    /// @param heading_rad answers the heading to face each loop, in radians in the
    ///     field frame and never mirrored, or `std::nullopt` for the planned heading
    /// @param turn_rate_rad_s the fastest the robot turns toward the aim, in radians
    ///     per second; positive
    /// @return this Composer, for chaining
    /// @throws std::invalid_argument if `fraction` is outside [0, 1] or
    ///     `turn_rate_rad_s` is not positive and finite
    Composer& aim_target(double fraction, std::function<std::optional<double>()> heading_rad,
                         double turn_rate_rad_s) &;
    /// hold a live heading from `fraction` of the way along the leg to its end,
    /// turning no faster than `turn_rate_rad_s`.
    ///
    /// @param fraction where the aim arms, a fraction of this leg's path distance
    ///     from 0 to 1
    /// @param heading_rad answers the heading to face each loop, in radians in the
    ///     field frame and never mirrored, or `std::nullopt` for the planned heading
    /// @param turn_rate_rad_s the fastest the robot turns toward the aim, in radians
    ///     per second; positive
    /// @return this Composer, for chaining
    /// @throws std::invalid_argument if `fraction` is outside [0, 1] or
    ///     `turn_rate_rad_s` is not positive and finite
    Composer&& aim_target(double fraction, std::function<std::optional<double>()> heading_rad,
                          double turn_rate_rad_s) &&;

    /// hold a live heading only between `from` and `to` of the way along the
    /// leg. At `to` the aim ends and the planned heading, or an aim armed before
    /// this one, takes over again.
    ///
    /// @param from where the aim arms, a fraction of this leg's path distance from 0 to 1
    /// @param to where the aim retires, a fraction greater than `from`, up to 1
    /// @param heading_rad answers the heading to face each loop, in radians in the
    ///     field frame and never mirrored, or `std::nullopt` for the planned heading
    /// @return this Composer, for chaining
    /// @throws std::invalid_argument if a position is outside [0, 1] or the window does not
    ///     start before it ends
    Composer& aim_target(double from, double to,
                         std::function<std::optional<double>()> heading_rad) &;
    /// hold a live heading only between `from` and `to` of the way along the
    /// leg. At `to` the aim ends and the planned heading, or an aim armed before
    /// this one, takes over again.
    ///
    /// @param from where the aim arms, a fraction of this leg's path distance from 0 to 1
    /// @param to where the aim retires, a fraction greater than `from`, up to 1
    /// @param heading_rad answers the heading to face each loop, in radians in the
    ///     field frame and never mirrored, or `std::nullopt` for the planned heading
    /// @return this Composer, for chaining
    /// @throws std::invalid_argument if a position is outside [0, 1] or the window does not
    ///     start before it ends
    Composer&& aim_target(double from, double to,
                          std::function<std::optional<double>()> heading_rad) &&;
    /// hold a live heading only between `from` and `to` of the way along the
    /// leg, turning no faster than `turn_rate_rad_s`.
    ///
    /// @param from where the aim arms, a fraction of this leg's path distance from 0 to 1
    /// @param to where the aim retires, a fraction greater than `from`, up to 1
    /// @param heading_rad answers the heading to face each loop, in radians in the
    ///     field frame and never mirrored, or `std::nullopt` for the planned heading
    /// @param turn_rate_rad_s the fastest the robot turns toward the aim, in radians
    ///     per second; positive
    /// @return this Composer, for chaining
    /// @throws std::invalid_argument if a position is outside [0, 1], the window does not
    ///     start before it ends, or `turn_rate_rad_s` is not positive and finite
    Composer& aim_target(double from, double to, std::function<std::optional<double>()> heading_rad,
                         double turn_rate_rad_s) &;
    /// hold a live heading only between `from` and `to` of the way along the
    /// leg, turning no faster than `turn_rate_rad_s`.
    ///
    /// @param from where the aim arms, a fraction of this leg's path distance from 0 to 1
    /// @param to where the aim retires, a fraction greater than `from`, up to 1
    /// @param heading_rad answers the heading to face each loop, in radians in the
    ///     field frame and never mirrored, or `std::nullopt` for the planned heading
    /// @param turn_rate_rad_s the fastest the robot turns toward the aim, in radians
    ///     per second; positive
    /// @return this Composer, for chaining
    /// @throws std::invalid_argument if a position is outside [0, 1], the window does not
    ///     start before it ends, or `turn_rate_rad_s` is not positive and finite
    Composer&& aim_target(double from, double to, std::function<std::optional<double>()> heading_rad,
                          double turn_rate_rad_s) &&;

    /// hold a live heading while `condition` calls for it.
    ///
    /// @param condition the Condition that arms the aim: `passed`, `entered`,
    ///     `exited`, `inside`, `when` or `always`
    /// @param heading_rad answers the heading to face each loop, in radians in the
    ///     field frame and never mirrored, or `std::nullopt` for the planned heading
    /// @return this Composer, for chaining
    /// @throws std::invalid_argument if `condition` times a command (`progress`,
    ///     `remaining`, `match_time`)
    Composer& aim_target(const Condition& condition,
                         std::function<std::optional<double>()> heading_rad) &;
    /// hold a live heading while `condition` calls for it.
    ///
    /// @param condition the Condition that arms the aim: `passed`, `entered`,
    ///     `exited`, `inside`, `when` or `always`
    /// @param heading_rad answers the heading to face each loop, in radians in the
    ///     field frame and never mirrored, or `std::nullopt` for the planned heading
    /// @return this Composer, for chaining
    /// @throws std::invalid_argument if `condition` times a command (`progress`,
    ///     `remaining`, `match_time`)
    Composer&& aim_target(const Condition& condition,
                          std::function<std::optional<double>()> heading_rad) &&;
    /// hold a live heading while `condition` calls for it, turning no faster
    /// than `turn_rate_rad_s`.
    ///
    /// @param condition the Condition that arms the aim: `passed`, `entered`,
    ///     `exited`, `inside`, `when` or `always`
    /// @param heading_rad answers the heading to face each loop, in radians in the
    ///     field frame and never mirrored, or `std::nullopt` for the planned heading
    /// @param turn_rate_rad_s the fastest the robot turns toward the aim, in radians
    ///     per second; positive
    /// @return this Composer, for chaining
    /// @throws std::invalid_argument if `condition` times a command (`progress`,
    ///     `remaining`, `match_time`) or `turn_rate_rad_s` is not positive and finite
    Composer& aim_target(const Condition& condition,
                         std::function<std::optional<double>()> heading_rad,
                         double turn_rate_rad_s) &;
    /// hold a live heading while `condition` calls for it, turning no faster
    /// than `turn_rate_rad_s`.
    ///
    /// @param condition the Condition that arms the aim: `passed`, `entered`,
    ///     `exited`, `inside`, `when` or `always`
    /// @param heading_rad answers the heading to face each loop, in radians in the
    ///     field frame and never mirrored, or `std::nullopt` for the planned heading
    /// @param turn_rate_rad_s the fastest the robot turns toward the aim, in radians
    ///     per second; positive
    /// @return this Composer, for chaining
    /// @throws std::invalid_argument if `condition` times a command (`progress`,
    ///     `remaining`, `match_time`) or `turn_rate_rad_s` is not positive and finite
    Composer&& aim_target(const Condition& condition,
                          std::function<std::optional<double>()> heading_rad,
                          double turn_rate_rad_s) &&;

    /// Hold whatever heading the robot has from `position` on this leg, a
    /// fraction of the leg's path distance from 0 (leaving the previous
    /// waypoint) to 1 (arriving). The hold lasts across waypoints until a
    /// rotation_key(). Inside it a rotation target, waypoint heading or aim is
    /// ignored, with a warning; a Lock no Key releases is also reported. While
    /// locked the planner uses the robot's real footprint, so a stretch too
    /// narrow to turn in can still be passed.
    ///
    /// @param position where the hold starts, a fraction of this leg's path distance
    ///     from 0 to 1
    /// @return this Composer, for chaining
    /// @throws std::invalid_argument if `position` is outside [0, 1]
    Composer& rotation_lock(double position) &;
    /// hold whatever heading the robot has from `position` on this leg until a
    /// `rotation_key()`, across waypoints.
    ///
    /// @param position where the hold starts, a fraction of this leg's path distance
    ///     from 0 to 1
    /// @return this Composer, for chaining
    /// @throws std::invalid_argument if `position` is outside [0, 1]
    Composer&& rotation_lock(double position) &&;
    /// Let the robot turn again from `position` on this leg, releasing the
    /// rotation_lock() in force there. A Key with no Lock before it changes nothing.
    ///
    /// @param position where the robot may turn again, a fraction of this leg's path
    ///     distance from 0 to 1
    /// @return this Composer, for chaining
    /// @throws std::invalid_argument if `position` is outside [0, 1]
    Composer& rotation_key(double position) &;
    /// let the robot turn again from `position` on this leg, releasing the
    /// `rotation_lock()` in force there.
    ///
    /// @param position where the robot may turn again, a fraction of this leg's path
    ///     distance from 0 to 1
    /// @return this Composer, for chaining
    /// @throws std::invalid_argument if `position` is outside [0, 1]
    Composer&& rotation_key(double position) &&;
    /// Couple heading to the path tangent, the differential-drive case. A
    /// rotation target or waypoint heading on this leg takes priority: the leg
    /// faces its travel until the first one, turns to each by its fraction and
    /// holds the last.
    ///
    /// @return this Composer, for chaining
    Composer& facing_travel() &;
    /// couple heading to the path tangent on this leg, the differential-drive
    /// case, until its first rotation target or waypoint heading.
    ///
    /// @return this Composer, for chaining
    Composer&& facing_travel() &&;

    /// which control law drives the path. Sticky: applies from here until changed.
    ///
    /// @param mode the control law for this leg and the legs after it
    /// @return this Composer, for chaining
    Composer& control(const Control& mode) &;
    /// which control law drives the path. Sticky: applies from here until changed.
    ///
    /// @param mode the control law for this leg and the legs after it
    /// @return this Composer, for chaining
    Composer&& control(const Control& mode) &&;
    /// tracking gains. Sticky: apply from here until changed. `gains(std::nullopt)`
    /// returns to the global gains.
    ///
    /// @param gains the tracking gains for this leg and the legs after it
    /// @return this Composer, for chaining
    Composer& gains(const FollowerGains& gains) &;
    /// tracking gains. Sticky: apply from here until changed.
    ///
    /// @param gains the tracking gains for this leg and the legs after it
    /// @return this Composer, for chaining
    Composer&& gains(const FollowerGains& gains) &&;
    /// tracking gains from a translation and a rotation PID. Sticky: apply from
    /// here until changed.
    ///
    /// @param translation PID gains on position error
    /// @param rotation PID gains on heading error
    /// @return this Composer, for chaining
    Composer& gains(const PidConstants& translation, const PidConstants& rotation) &;
    /// tracking gains from a translation and a rotation PID. Sticky: apply from
    /// here until changed.
    ///
    /// @param translation PID gains on position error
    /// @param rotation PID gains on heading error
    /// @return this Composer, for chaining
    Composer&& gains(const PidConstants& translation, const PidConstants& rotation) &&;
    /// return to the global tracking gains from here on: `gains(std::nullopt)`.
    /// Sticky.
    ///
    /// @return this Composer, for chaining
    Composer& gains(std::nullopt_t) &;
    /// return to the global tracking gains from here on: `gains(std::nullopt)`.
    /// Sticky.
    ///
    /// @return this Composer, for chaining
    Composer&& gains(std::nullopt_t) &&;
    /// Replanning policy. Sticky: applies from here until changed. See `Replanning`.
    ///
    /// @param settings the replanning policy for this leg and the legs after it
    /// @return this Composer, for chaining
    Composer& replanning(const ReplanSettings& settings) &;
    /// replanning policy from raw runtime settings. Sticky: applies from here
    /// until changed.
    ///
    /// @param settings the replanning policy for this leg and the legs after it
    /// @return this Composer, for chaining
    Composer&& replanning(const ReplanSettings& settings) &&;
    /// Replanning policy as a `ReplanningConfigs`. Sticky. Every setting
    /// the config does not name comes from the robot's config each time the
    /// route is built (`ReplanningConfigs::resolve_against`). A supplier it
    /// names is read once, as the route first freezes, and the route keeps that
    /// value; one that fails leaves its setting to the robot and prints one line.
    ///
    /// @param config the replanning policy for this leg and the legs after it
    /// @return this Composer, for chaining
    Composer& replanning(const ReplanningConfigs& config) &;
    /// replanning policy as a `ReplanningConfigs`. Sticky. Every setting the
    /// config does not name comes from the robot's config each time the route
    /// is built. A supplier it names is read once, as the route first freezes, and
    /// the route keeps that value; one that fails leaves its setting to the robot
    /// and prints one line.
    ///
    /// @param config the replanning policy for this leg and the legs after it
    /// @return this Composer, for chaining
    Composer&& replanning(const ReplanningConfigs& config) &&;
    /// return to the robot's configured replanning policy from here on:
    /// `replanning(std::nullopt)`. Sticky.
    ///
    /// @return this Composer, for chaining
    Composer& replanning(std::nullopt_t) &;
    /// return to the robot's configured replanning policy from here on:
    /// `replanning(std::nullopt)`. Sticky.
    ///
    /// @return this Composer, for chaining
    Composer&& replanning(std::nullopt_t) &&;
    /// never reroute from here on; a detour is worse than falling behind. Sticky.
    ///
    /// @return this Composer, for chaining
    Composer& no_replanning() &;
    /// never reroute from here on; a detour is worse than falling behind. Sticky.
    ///
    /// @return this Composer, for chaining
    Composer&& no_replanning() &&;
    /// how the path through targets is smoothed. Sticky: applies from here until changed.
    ///
    /// @param style the spline style for this leg and the legs after it
    /// @return this Composer, for chaining
    Composer& curve(CurveStyle style) &;
    /// how the path through targets is smoothed. Sticky: applies from here until
    /// changed. Defaults to `CurveStyle::Smooth`.
    ///
    /// @param style the spline style for this leg and the legs after it
    /// @return this Composer, for chaining
    Composer&& curve(CurveStyle style) &&;
    /// what the robot sticks out past its frame. Sticky: applies from here until changed.
    ///
    /// @param extension the extension for this leg and the legs after it
    /// @return this Composer, for chaining
    Composer& extension(RobotExtension extension) &;
    /// what the robot sticks out past its frame. Sticky: applies from here until
    /// changed. Defaults to `RobotExtension::none()`.
    ///
    /// @param extension the extension for this leg and the legs after it
    /// @return this Composer, for chaining
    Composer&& extension(RobotExtension extension) &&;

    /// Run `command` when a `Condition` fires along this leg:
    ///
    /// ```cpp
    /// .run(Condition::progress(0.75), deploy)          // 75% of the path; survives a replan
    /// .run(Condition::remaining(1.0), raise_arm)       // a meter of path left
    /// .run(Condition::match_time(5.0), spin_up)        // the auto's clock
    /// .run(Condition::passed("centerLine"), shoot)     // a named pack element
    /// .run(Condition::entered("shootingZone"), aim)    // a named zone
    /// .run(Condition::when([] { return hasPiece(); }), idx)
    /// ```
    ///
    /// `Condition::always()` arms aims only and throws when used here.
    ///
    /// @param when the Condition that starts the command
    /// @param command the command to start
    /// @return this Composer, for chaining
    /// @throws std::invalid_argument if `command` is null or `when` is `Condition::always()`
    Composer& run(const Condition& when, CommandHandle command) &;
    /// run `command` when a `Condition` fires along this leg.
    ///
    /// @param when the Condition that starts the command
    /// @param command the command to start
    /// @return this Composer, for chaining
    /// @throws std::invalid_argument if `command` is null or `when` is `Condition::always()`
    Composer&& run(const Condition& when, CommandHandle command) &&;
    /// call `f` once when `when` fires along this leg.
    ///
    /// @param when the Condition that calls `f`
    /// @param f the action to call once
    /// @return this Composer, for chaining
    template <detail::NativeHookCallable F>
    Composer& run(const Condition& when, F&& f) & {
        return run(when, adopt_hook(detail::native_once(std::forward<F>(f))));
    }
    /// call `f` once when `when` fires along this leg.
    ///
    /// @param when the Condition that calls `f`
    /// @param f the action to call once
    /// @return this Composer, for chaining
    template <detail::NativeHookCallable F>
    Composer&& run(const Condition& when, F&& f) && {
        return std::move(*this).run(when, adopt_hook(detail::native_once(std::forward<F>(f))));
    }

    /// True after the first successful schedule, nesting preparation, or runtime
    /// snapshot. Mirrors Java `Composer.isFrozen` and Python `Composer.is_frozen`.
    ///
    /// @return true once the route is frozen and takes no more authoring calls
    bool is_frozen() const;

    /// schedule this route with the command scheduler, as a one-route auto.
    void schedule() override;
    /// start this route as a one-route auto; see `Auto`.
    void start() override;
    /// whether the latest run, from `start()` or `schedule()`, has ended; see `Auto`.
    ///
    /// @return true once the latest run has ended
    bool is_finished() const override;
    /// end the latest run and cancel the command `schedule()` scheduled; see `Auto`.
    void cancel() override;
    /// build ahead of the next `start()`; see `Auto`.
    void warmup() override;
    /// whether the command `schedule()` scheduled is still scheduled.
    ///
    /// @return true while that command is scheduled; false before any `schedule()`
    bool is_scheduled() const;


private:
    // the authoring forms above, as the core reads them.
    static Composer start_at(const detail::Pose2d& pose);
    static Composer start_at(const detail::Pose2d& pose, const Bias& bias);
    Composer& to(const detail::Point2d& target) &;
    Composer&& to(const detail::Point2d& target) &&;
    Composer& to(const detail::Pose2d& target) &;
    Composer&& to(const detail::Pose2d& target) &&;
    Composer& to(const detail::Point2d& target, const Bias& bias) &;
    Composer&& to(const detail::Point2d& target, const Bias& bias) &&;
    Composer& to(const detail::Pose2d& target, const Bias& bias) &;
    Composer&& to(const detail::Pose2d& target, const Bias& bias) &&;
    Composer& to(std::function<std::optional<detail::Pose2d>()> target) &;
    Composer&& to(std::function<std::optional<detail::Pose2d>()> target) &&;
    Composer& to(std::function<std::optional<detail::Point2d>()> target) &;
    Composer&& to(std::function<std::optional<detail::Point2d>()> target) &&;
    Composer& aim_target(const detail::Point2d& point) &;
    Composer&& aim_target(const detail::Point2d& point) &&;
    Composer& aim_target(const detail::Pose2d& pose) &;
    Composer&& aim_target(const detail::Pose2d& pose) &&;
    Composer& aim_target(std::function<std::optional<detail::Point2d>()> point) &;
    Composer&& aim_target(std::function<std::optional<detail::Point2d>()> point) &&;
    Composer& aim_target(const detail::Point2d& point, double turn_rate_rad_s) &;
    Composer&& aim_target(const detail::Point2d& point, double turn_rate_rad_s) &&;
    Composer& aim_target(const detail::Pose2d& pose, double turn_rate_rad_s) &;
    Composer&& aim_target(const detail::Pose2d& pose, double turn_rate_rad_s) &&;
    Composer& aim_target(std::function<std::optional<detail::Point2d>()> point, double turn_rate_rad_s) &;
    Composer&& aim_target(std::function<std::optional<detail::Point2d>()> point, double turn_rate_rad_s) &&;
    Composer& aim_target(double fraction, const detail::Point2d& point) &;
    Composer&& aim_target(double fraction, const detail::Point2d& point) &&;
    Composer& aim_target(double fraction, const detail::Pose2d& pose) &;
    Composer&& aim_target(double fraction, const detail::Pose2d& pose) &&;
    Composer& aim_target(double fraction, std::function<std::optional<detail::Point2d>()> point) &;
    Composer&& aim_target(double fraction, std::function<std::optional<detail::Point2d>()> point) &&;
    Composer& aim_target(double fraction, const detail::Point2d& point, double turn_rate_rad_s) &;
    Composer&& aim_target(double fraction, const detail::Point2d& point, double turn_rate_rad_s) &&;
    Composer& aim_target(double fraction, const detail::Pose2d& pose, double turn_rate_rad_s) &;
    Composer&& aim_target(double fraction, const detail::Pose2d& pose, double turn_rate_rad_s) &&;
    Composer& aim_target(double fraction, std::function<std::optional<detail::Point2d>()> point,
                         double turn_rate_rad_s) &;
    Composer&& aim_target(double fraction, std::function<std::optional<detail::Point2d>()> point,
                          double turn_rate_rad_s) &&;
    Composer& aim_target(double from, double to, const detail::Point2d& point) &;
    Composer&& aim_target(double from, double to, const detail::Point2d& point) &&;
    Composer& aim_target(double from, double to, const detail::Pose2d& pose) &;
    Composer&& aim_target(double from, double to, const detail::Pose2d& pose) &&;
    Composer& aim_target(double from, double to, std::function<std::optional<detail::Point2d>()> point) &;
    Composer&& aim_target(double from, double to, std::function<std::optional<detail::Point2d>()> point) &&;
    Composer& aim_target(double from, double to, const detail::Point2d& point, double turn_rate_rad_s) &;
    Composer&& aim_target(double from, double to, const detail::Point2d& point, double turn_rate_rad_s) &&;
    Composer& aim_target(double from, double to, const detail::Pose2d& pose, double turn_rate_rad_s) &;
    Composer&& aim_target(double from, double to, const detail::Pose2d& pose, double turn_rate_rad_s) &&;
    Composer& aim_target(double from, double to, std::function<std::optional<detail::Point2d>()> point,
                         double turn_rate_rad_s) &;
    Composer&& aim_target(double from, double to, std::function<std::optional<detail::Point2d>()> point,
                          double turn_rate_rad_s) &&;
    Composer& aim_target(const Condition& condition, const detail::Point2d& point) &;
    Composer&& aim_target(const Condition& condition, const detail::Point2d& point) &&;
    Composer& aim_target(const Condition& condition, const detail::Pose2d& pose) &;
    Composer&& aim_target(const Condition& condition, const detail::Pose2d& pose) &&;
    Composer& aim_target(const Condition& condition,
                         std::function<std::optional<detail::Point2d>()> point) &;
    Composer&& aim_target(const Condition& condition,
                          std::function<std::optional<detail::Point2d>()> point) &&;
    Composer& aim_target(const Condition& condition, const detail::Point2d& point,
                         double turn_rate_rad_s) &;
    Composer&& aim_target(const Condition& condition, const detail::Point2d& point,
                          double turn_rate_rad_s) &&;
    Composer& aim_target(const Condition& condition, const detail::Pose2d& pose,
                         double turn_rate_rad_s) &;
    Composer&& aim_target(const Condition& condition, const detail::Pose2d& pose,
                          double turn_rate_rad_s) &&;
    Composer& aim_target(const Condition& condition,
                         std::function<std::optional<detail::Point2d>()> point, double turn_rate_rad_s) &;
    Composer&& aim_target(const Condition& condition,
                          std::function<std::optional<detail::Point2d>()> point, double turn_rate_rad_s) &&;

    friend class detail::ComposerAccess;
    friend class detail::FreezeTransaction;
    friend class Setlist;
    friend struct Step;
    friend class Tempo;

    /// a Composer with no start pose: `Tempo::to(...)`, and the `to(...)` step of a Setlist.
    static Composer startless();

    /// hold `hook` for as long as this route, and give back its handle.
    CommandHandle adopt_hook(detail::OwnedHook hook);

    /// resolve a `.cross()` id against the loaded game pack, at authoring time
    /// and again at freeze. A member because the terrain lookup is
    /// package-internal and Composer is the friend that may see it.
    static void require_crossable_terrain(const std::string& id);
    /// check at freeze that a leg's control law can drive the configured robot.

    /// the start-pose check `start_at` applies, for internal routes that start
    /// somewhere other than an authored pose.
    static void require_start_on_field(const detail::Pose2d& pose);

    class Definition;
    struct AuthorState;
    /// the authoring state a new Composer starts from: Blue origin, mirrored
    /// against the live alliance source.
    static std::shared_ptr<AuthorState> fresh_author_state();
    /// a Composer over an existing author state, for internal routes built by
    /// ComposerAccess.
    explicit Composer(std::shared_ptr<AuthorState> state);
    struct
    RouteSection {
    private:
        friend class Composer;
        friend class detail::ComposerAccess;
        RouteSection() = default;
        RouteSection(detail::Pose2d entry, detail::Point2d exit,
                     std::optional<double> exit_heading, Alliance alliance,
                     std::shared_ptr<const void> flip_identity,
                     const void* definition_identity_value)
            : authored_entry(entry), final_translation(exit),
              static_exit_heading_rad(exit_heading), origin_alliance(alliance),
              flip_source_identity(std::move(flip_identity)),
              definition_identity(definition_identity_value) {}
        detail::Pose2d authored_entry;
        detail::Point2d final_translation;
        std::optional<double> static_exit_heading_rad;
        Alliance origin_alliance = Alliance::Blue;
        std::shared_ptr<const void> flip_source_identity;
        const void* definition_identity = nullptr;
    };

private:

    struct LifetimeSentinel {};
    struct BuilderState { bool closed = false; };

    struct
    SegmentDefaults {
        // nullopt means "not said": resolved to Speed::Full at commit, so composing
        // a route does not require Tempo::configure() to have run yet.
        std::optional<TrajectoryConstraints> constraints;
        // the Speed `constraints` came from, empty for explicit limits; an unstated
        // speed is Speed::Full.
        std::optional<Speed> speed_level = Speed::Full;
        Junction junction = Arrival::Through().junction();
        Control follow = Control::standard();
        std::optional<FollowerGains> gains;
        std::optional<ReplanSettings> replan;
        std::shared_ptr<const ReplanningConfigs> replan_config;
        CurveStyle curve = CurveStyle::Smooth;
        RobotExtension extension = RobotExtension::none();
    };

private:

    struct
    SegmentDraft {
        detail::Point2d target;
        SegmentDefaults values;
        std::vector<detail::HeadingSpec::Keyframe> keyframes;
        std::optional<double> end_angle_rad;
        std::optional<double> end_turn_rate_rad_s;
        bool face_travel = false;
        std::vector<detail::HeadingSpec::LockMarker> rotation_locks;
        std::vector<detail::Aim> aims;
        std::optional<std::size_t> reactive_end;  // index into aims, if a whole-segment one is set
        // whether the leg has a rotation_target or an aim_target call, which a
        // differential drivetrain refuses at freeze.
        bool has_rotation_target = false;
        bool has_aim_target = false;
        std::optional<double> timeout_s;
        std::vector<CommandHandle> run_before;
        std::vector<CommandHandle> run_during;
        std::vector<CommandHandle> run_after;
        std::vector<TimedTrigger> timed_triggers;
        std::optional<double> fail_case_timeout_s;
        CommandHandle fail_case_fallback = nullptr;
        std::optional<double> translation_tolerance_m;
        std::optional<double> rotation_tolerance_rad;
        std::vector<KeepIn> keep_in;
        std::vector<Condition> until;
        std::vector<detail::SegmentSpec::Crossing> crossings;
        CommandHandle arrive_with = nullptr;
        std::optional<double> arrive_with_fraction;
        std::optional<Bias> bias;
        std::shared_ptr<const detail::TargetSupplier> target_supplier;
    };

private:

    uint64_t open_draft(const detail::Point2d& target);
    uint64_t open_draft(const detail::Pose2d& target_pose);
    Composer& to_supplied(std::shared_ptr<const detail::TargetSupplier> supplier);
    /// make the draft `token` the open leg, entered through the junction the
    /// previous leg said to leave it by.
    void adopt_leg(uint64_t token);
    void validate_draft(uint64_t token) const;
    SegmentDraft& draft(uint64_t token);
    void set_end_heading(uint64_t token, double heading_rad);
    void add_aim(detail::Aim aim, bool whole_leg);
    Composer& aim_whole_leg(detail::Aim aim, std::optional<double> turn_rate_rad_s);
    Composer& aim_from(double fraction, detail::Aim aim, std::optional<double> turn_rate_rad_s);
    Composer& aim_window(double from, double to, detail::Aim aim,
                         std::optional<double> turn_rate_rad_s);
    Composer& aim_when(const Condition& condition, detail::Aim aim,
                       std::optional<double> turn_rate_rad_s);
    Composer& add_rotation_target(double fraction, double heading_rad,
                                  std::optional<double> turn_rate_rad_s);
    /// the leg an option applies to: the one most recently named by to(...).
    SegmentDraft& leg_draft();
    /// the open leg, or nullptr before the first to(...), sticky options write
    /// route defaults either way.
    SegmentDraft* open_leg_or_null();
    /// commit the open leg, if any. Called by the next to(...) and by freezing.
    void close_open_leg();
    static void clear_reactive_end(SegmentDraft& value);
    static detail::SegmentSpec snapshot(const AuthorState& state, const SegmentDraft& value);
    static detail::HeadingSpec draft_rotation(const SegmentDraft& value, double start_heading);
    void commit_segment(uint64_t token);
    static void commit_segment_on(AuthorState& state, uint64_t token);
    static KeepIn element_region(const std::string& id, double margin);
    static void require_known_trigger_element(const Condition& condition);
    static void require_known_leaf_element(const Condition& when);
    /// complete every hook of `spec` for the freeze, before anything reads
    /// what they require.
    static void prepare_hooks(const detail::SegmentSpec& spec);

    std::shared_ptr<LifetimeSentinel> lifetime_ = std::make_shared<LifetimeSentinel>();
    uint64_t next_draft_token_ = 0;


    std::shared_ptr<AuthorState> author_state_;
    // the one-route auto start() runs, made on its first start or warm-up. Held
    // here rather than in the author state, which the auto's Setlist holds.
    std::shared_ptr<detail::DirectAuto> direct_auto_;
    std::optional<detail::Pose2d> start_pose_value() const override;
    std::optional<detail::Pose2d> end_pose_value() const override;
    std::shared_ptr<detail::DirectAuto> direct_auto();

    void ensure_authorable() const;
    static std::shared_ptr<const Definition> prepare_definition(
        const std::shared_ptr<AuthorState>& state);
    std::shared_ptr<const Definition> freeze();
    std::unique_ptr<TempoAuto> new_runtime(std::optional<bool> reset_override = std::nullopt);
};

/// A name awaiting a start pose or a point-to-point target. Each call makes a fresh route.
class Composer::NamedBuilder final {
public:
    /// start the named route at a WPILib Pose2d in the authored field frame.
    ///
    /// @param pose the start pose, in the authored field frame
    /// @return the named route, registered with `TempoAutos`
    template <detail::PoseLike P>
    Composer start_at(const P& pose) const {
        return register_route(Composer::start_at(pose));
    }
    /// start at (x, y) in meters, facing `heading_rad`.
    ///
    /// @param x x of the start, in meters
    /// @param y y of the start, in meters
    /// @param heading_rad the start heading, in radians
    /// @return the named route, registered with `TempoAutos`
    Composer start_at(double x, double y, double heading_rad) const {
        return register_route(Composer::start_at(x, y, heading_rad));
    }
    /// start the named route at a WPILib Pose2d, leaving it along `bias`.
    ///
    /// @param pose the start pose, in the authored field frame
    /// @param bias the direction the first leg leaves the start in, from rest
    /// @return the named route, registered with `TempoAutos`
    template <detail::PoseLike P>
    Composer start_at(const P& pose, const Bias& bias) const {
        return register_route(Composer::start_at(pose, bias));
    }
    /// start at (x, y) in meters, facing `heading_rad`, leaving it along `bias`.
    ///
    /// @param x x of the start, in meters
    /// @param y y of the start, in meters
    /// @param heading_rad the start heading, in radians
    /// @param bias the direction the first leg leaves the start in, from rest
    /// @return the named route, registered with `TempoAutos`
    Composer start_at(double x, double y, double heading_rad, const Bias& bias) const {
        return register_route(Composer::start_at(x, y, heading_rad, bias));
    }
    /// drive from the live pose to a WPILib pose, point or supplied target,
    /// with the same geometry and Bias forms as `Tempo::to`.
    ///
    /// @param args a WPILib Translation2d or Pose2d, or a function answering
    ///     `std::optional` of either, optionally followed by a Bias
    /// @return the named route, registered with `TempoAutos`
    template <class... Args>
        requires detail::AuthoredGeometry<Args...>
    Composer to(Args&&... args) const {
        return register_route(Composer::startless().to(std::forward<Args>(args)...));
    }
    /// drive from the live pose to (x, y) with no required heading.
    ///
    /// @param x x of the target, in meters
    /// @param y y of the target, in meters
    /// @return the named route, registered with `TempoAutos`
    Composer to(double x, double y) const {
        return register_route(Composer::startless().to(x, y));
    }
    /// drive from the live pose to (x, y), arriving facing `heading_rad`.
    ///
    /// @param x x of the target, in meters
    /// @param y y of the target, in meters
    /// @param heading_rad the heading to arrive facing, in radians
    /// @return the named route, registered with `TempoAutos`
    Composer to(double x, double y, double heading_rad) const {
        return register_route(Composer::startless().to(x, y, heading_rad));
    }
    /// drive from the live pose to (x, y), shaping the curve with `bias`.
    ///
    /// @param x x of the target, in meters
    /// @param y y of the target, in meters
    /// @param bias the direction the robot arrives from
    /// @return the named route, registered with `TempoAutos`
    Composer to(double x, double y, const Bias& bias) const {
        return register_route(Composer::startless().to(x, y, bias));
    }
    /// drive from the live pose to a heading at (x, y) with `bias`.
    ///
    /// @param x x of the target, in meters
    /// @param y y of the target, in meters
    /// @param heading_rad the heading to arrive facing, in radians
    /// @param bias the direction the robot arrives from
    /// @return the named route, registered with `TempoAutos`
    Composer to(double x, double y, double heading_rad, const Bias& bias) const {
        return register_route(Composer::startless().to(x, y, heading_rad, bias));
    }

private:
    friend class Composer;
    explicit NamedBuilder(std::string name);
    Composer register_route(Composer composer) const;
    std::string name_;
};

namespace detail {
class AuthoredRouteSlot;
struct AuthoredRoute;
struct ResolvedConfig;
/// a frozen route's authored-route slot (internal/RouteConfig.h). A copy of a
/// definition starts with an empty slot of its own: a definition is copied
/// only to change its legs.
struct RouteSlotRef {
    RouteSlotRef();
    RouteSlotRef(const RouteSlotRef&);
    RouteSlotRef& operator=(const RouteSlotRef&);
    std::shared_ptr<AuthoredRouteSlot> slot;
};
}  // namespace detail

class Composer::Definition final {
private:
    friend class Composer;
    friend class detail::ComposerAccess;
    std::unique_ptr<TempoAuto> new_runtime(std::optional<bool> reset_override,
        std::optional<Alliance> fallback_alliance = std::nullopt) const;
    const RouteSection& route_section() const { return route_; }
    detail::Pose2d start_pose_;
    // the bias on the start pose, written as the route's startBias.
    std::optional<Bias> start_bias_;
    // the route starts wherever the robot is; start_pose_ is unused.
    bool starts_at_live_pose_ = false;
    // a leg reads its target from a supplier as each run starts.
    bool reads_targets_at_start_ = false;
    Alliance origin_alliance_ = Alliance::Blue;
    std::function<Alliance()> runtime_alliance_supplier_;
    bool reset_odometry_ = false;
    int preplan_ahead_ = 2;
    std::vector<detail::SegmentSpec> segments_;
    std::shared_ptr<const detail::TreeSlotLayout> tree_layout_;
    uint64_t avoid_mask_ = 0;
    std::vector<AvoidRegion> custom_avoid_zones_;
    RouteSection route_;
    // true for a Setlist connector's definition; its runtimes report skips as the
    // drive to the next route's start.
    bool connector_ = false;
    // a connector's route and the configuration it was made under.
    std::shared_ptr<const detail::AuthoredRoute> connector_route_;
    std::shared_ptr<const detail::ResolvedConfig> connector_config_;
    // the planning mode the configuration decided as the connector was made
    // (0 route default, 1 replay, 2 robot), which its runtimes plan in unless a
    // test or a simulation names one.
    std::uint8_t connector_planning_mode_ = 0;
    // the through share of the arrival in force at the last waypoint, 0 where it
    // arrives stopped: a Setlist join after the route carries speed only where it
    // is positive.
    double exit_through_fraction_ = 0.0;
    // the legs before footprint inference, which a Setlist run's own commands merge into.
    std::vector<detail::SegmentSpec> authored_segments_;
    // per leg, the Speed its limits came from, or empty for explicit limits: a
    // level is resolved again against the config each runtime is built from, so
    // live limits reach the route.
    std::vector<std::optional<Speed>> speed_levels_;
    // what keeps alive the recovery pairs a run's merged legs name.
    std::vector<std::shared_ptr<const void>> recoveries_;
    // the native hooks its legs name, which a run of it keeps alive.
    std::vector<std::shared_ptr<const void>> native_hooks_;
    // the finally_do actions, run in written order however the route ends.
    std::vector<std::function<void()>> finally_actions_;
    // the authored route its runtimes are built from, read by the first build.
    detail::RouteSlotRef route_slot_;
};

template <detail::PoseLike P>
Composer Tempo::composer(const P& start_pose) {
    return composer(detail::pose_of(start_pose));
}

template <class... Args>
    requires detail::AuthoredGeometry<Args...>
Composer Tempo::to(Args&&... args) {
    return to(detail::lower(std::forward<Args>(args))...);
}

} // namespace tempo
