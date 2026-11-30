#pragma once

#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <span>
#include <utility>
#include <vector>

#include "Alliance.h"
#include "CurveStyle.h"
#include "Control.h"
#include "GamePack.h"
#include "KeepIn.h"
#include "AimEvaluator.h"
#include "RobotExtension.h"
#include "detail/HeadingSpec.h"
#include "detail/ControlSession.h"
#include "TempoConfig.h"
#include "Types.h"

namespace tempo {
namespace detail { class TempoSimulator; struct ReplannerTestAccess; }

/// a user-defined keep-out region added to a plan (the Composer's
/// `avoid(...)`). Same geometry as KeepIn but opposite meaning.
struct AvoidRegion {
    enum class Kind { Rect, Circle };

    Kind kind = Kind::Rect;
    double min_x = 0.0, min_y = 0.0, max_x = 0.0, max_y = 0.0;
    double center_x = 0.0, center_y = 0.0, radius_m = 0.0;

    static AvoidRegion rectangle(double min_x, double min_y, double max_x, double max_y) {
        AvoidRegion a;
        a.kind = Kind::Rect;
        a.min_x = min_x; a.min_y = min_y; a.max_x = max_x; a.max_y = max_y;
        return a;
    }
    static AvoidRegion circle(double center_x, double center_y, double radius_m) {
        AvoidRegion a;
        a.kind = Kind::Circle;
        a.center_x = center_x; a.center_y = center_y; a.radius_m = radius_m;
        return a;
    }
};

/// One ordered terrain crossing, resolved to a pack terrain index (the
/// Composer's `.cross(Terrain)` after id resolution). `allowance_m` is twice
/// the automatic crossing depth in meters (0 = minimal clip).
namespace detail {
struct Crossing {
    uint32_t terrain_index = 0;
    double allowance_m = 0.0;
    std::optional<detail::Point2d> target = std::nullopt;
    std::optional<double> heading_rad = std::nullopt;
};
}  // namespace detail

/// RAII wrapper around a native replanner. Plans a route at construction
/// (throws if no path exists), then is ticked every 20 ms. Move-only.
class Replanner {
public:
    /// Construct a replanner driving to `end_position` and turning to
    /// `end_heading_rad` (radians) on the way. Pass `std::nullopt` to hold the
    /// start heading.
    ///
    /// Lifetime: when the rotation or the reactive targets use field-event
    /// triggers, the returned Replanner borrows `pack` (a non-owning pointer
    /// into it) and dereferences it on every tick, so `pack` must outlive the
    /// returned Replanner. The facade (`Tempo::pack()`) is a process-lifetime
    /// global that satisfies this; a direct `build` call must keep the GamePack
    /// alive and not moved-from for as long as the Replanner is ticked.
    template <detail::PoseLike P, detail::TranslationLike T>
    static Replanner build(const GamePack& pack, const TempoConfig& config, Alliance alliance,
                           std::optional<double> end_heading_rad, const P& start_pose,
                           const T& end_position, double start_time_s) {
        return build(pack, detail::resolve(config), alliance, end_heading_rad, detail::pose_of(start_pose),
                     detail::point_of(end_position), start_time_s);
    }

    /// `build` above for a config already resolved.
    template <detail::PoseLike P, detail::TranslationLike T>
    static Replanner build(const GamePack& pack, const detail::RobotConfig& config, Alliance alliance,
                           std::optional<double> end_heading_rad, const P& start_pose,
                           const T& end_position, double start_time_s) {
        return build(pack, config, alliance, end_heading_rad, detail::pose_of(start_pose),
                     detail::point_of(end_position), start_time_s);
    }

private:
    friend class TempoAuto;
    friend class detail::TempoSimulator;
    friend struct detail::ReplannerTestAccess;
    friend struct detail::GeometryAccess;

    /// `build` above with the internal geometry types.
    static Replanner build(
        const GamePack& pack,
        const detail::RobotConfig& config,
        Alliance alliance,
        std::optional<double> end_heading_rad,
        const detail::Pose2d& start_pose,
        const detail::Point2d& end_position,
        double start_time_s) {
        return build(pack, config, alliance,
                     end_heading_rad
                         ? detail::HeadingSpec::to_angle(start_pose.heading_rad, *end_heading_rad)
                         : detail::HeadingSpec::hold(start_pose.heading_rad),
                     start_pose, end_position, start_time_s,
                     pack.default_avoid_mask());
    }

    /// the lowering entry point: the baked profile a Composer segment already
    /// produced. Not part of the authoring surface; robot code writes a Composer leg.
    static Replanner build(
        const GamePack& pack,
        const detail::RobotConfig& config,
        Alliance alliance,
        const detail::HeadingSpec& rotation,
        const detail::Pose2d& start_pose,
        const detail::Point2d& end_position,
        double start_time_s,
        uint64_t avoid_zone_mask,
        std::span<const AvoidRegion> avoid = {},
        std::span<const KeepIn> keep_in = {},
        // ordered terrain crossings (Composer::cross(...)): the route
        // threads through each listed terrain index in order; terrain not
        // listed is a hard obstacle (routed around). Empty (default) = cross
        // nothing. Resolve ids to indices via GamePack::terrain_index.
        std::span<const detail::Crossing> cross_order = {},
        // per-terrain cross-speed caps (m/s), indexed like the pack's terrain[].
        // a non-finite value or <= 0 means "no cap, cross at full speed". Empty
        // (default) = no caps. Sourced from TerrainConfigs. Read only for
        // terrain present in `cross_order`.
        std::span<const double> terrain_cross_speed = {},
        Control follow = Control::standard(),
        CurveStyle curve = CurveStyle::Smooth,
        // interior waypoints: route flows through these points in order before
        // reaching end_position. Empty = standard two-point plan (default).
        const std::vector<detail::Point2d>& via_points = {},
        // per-segment reactive rotation targets, evaluated each tick on the C++
        // side and fed through the native heading-override channel. Empty
        // (default) = baked deterministic heading only. A `passed` aim on an
        // element at or past end_position, or closer to it than the config's
        // default translation tolerance, arms once the robot's projection
        // onto the segment comes within that tolerance of the end (see
        // AimEvaluator).
        const std::vector<detail::Aim>& aims = {},
        // Field center used to mirror reactive pack queries (zone/element
        // triggers) back to the authored frame; std::nullopt (default) when the
        // auto is not mirrored (same alliance as authored).
        std::optional<detail::Point2d> reactive_flip_center = std::nullopt,
        RobotExtension extension = RobotExtension::none(),
        // per-via speed caps (m/s), parallel to via_points: the author's
        // flow-through fraction (f * min(maxV of the two legs)) made real at
        // the waypoint it was written on. A merged group is ONE spline and ONE
        // profile, so an interior via is a bare knot in the middle of it and
        // the fraction had no segment boundary to bind at. A non-finite entry
        // (or an empty span) means "no cap", which is what f = 1.0 amounts to.
        std::span<const double> via_speed_caps = {});

public:
    /// how far `pose`, a WPILib Pose2d, is from where the plan expects the
    /// robot at `now_s`. The chassis command for a tick is `tempo::wpi::tick`.
    template <detail::PoseLike P>
    double tracking_error_m(const P& pose, double now_s) const {
        return tracking_error_m(detail::pose_of(pose), now_s);
    }

    /// rebase this replanner's wall-clock time origin to @p now_s.
    ///
    /// Call at activation for a cached replanner so its follower starts at
    /// t_into = 0. Otherwise, time spent cached advances the follower along the
    /// path before the first tick. Preserves the route, follower strategy,
    /// and via progress.
    void rebase(double now_s);

    bool is_complete(double now_s) const;

    /// True once the robot is wedged: commanded to move but not progressing.
    /// latches until a new segment (new Replanner) is built. Treat it as a
    /// segment failure (run the fail-case) rather than waiting out the
    /// time-based is_complete() clock, which never fires while the replanner
    /// re-routes in place.
    bool is_stalled() const;

    /// True after the robot drives through every crossing authored by this leg.
    /// Unfinished crossings hold the leg in Driving. True for legs without crossings.
    bool crossings_traversed() const;

    /// Replanning observability: replans that installed a new trajectory, when
    /// the last one landed (NaN = none yet), and whether any attempt failed
    /// outright (latched for this replanner's lifetime). TempoAuto folds these
    /// into routine-level totals.
    struct ReplanStats {
        uint32_t completed = 0;
        double last_replan_s = std::numeric_limits<double>::quiet_NaN();
        bool failed = false;
    };
    ReplanStats replan_stats() const;

    /// replace the follower gains live: on the running follower and across
    /// future replans. TempoAuto's hook behind live tuning.
    void set_gains(const FollowerGains& gains);
    /// how many via points the plan has crossed (monotonic across replans).
    int via_points_passed(double now_s) const;
    /// the fraction of this drive's path distance the robot at `pose` has
    /// covered, 0 leaving the previous waypoint and 1 arriving, measured along
    /// the active plan from the robot's foot point. After a replan it reads
    /// against the new plan and keeps the distance already covered. NaN when
    /// the core cannot read it.
    template <detail::PoseLike P>
    double leg_distance_fraction(const P& pose, double now_s) {
        return leg_distance_fraction(detail::pose_of(pose), now_s);
    }

    /// sample the baked rotation heading profile (target heading, not the path
    /// tangent) at `count` evenly-spaced points across the trajectory. Used by
    /// conformance/rotation tests to verify keyframes flow through the ABI.
    std::vector<double> sampled_rotation_headings(int count) const;


    const Control& follow_mode() const { return follow_; }
    /// True if this replanner carries reactive rotation targets.
    bool has_reactive_rotation() const { return eval_ != nullptr; }

    ~Replanner();
    Replanner(Replanner&& other) noexcept;
    Replanner& operator=(Replanner&& other) noexcept;
    Replanner(const Replanner&) = delete;
    Replanner& operator=(const Replanner&) = delete;

private:
    detail::RobotSpeeds tick(const detail::Pose2d& pose, double now_s);
    double tracking_error_m(const detail::Pose2d& pose, double now_s) const;
    double leg_distance_fraction(const detail::Pose2d& pose, double now_s);
    /// sample the planned path for visualization; count is clamped to [2, 65,536]
    /// (`tempo::wpi::planned_poses`).
    std::vector<detail::Pose2d> planned_poses(int count = 50) const;
    /// the time-indexed reference pose the follower is tracking right now (where the robot is
    /// expected to be along the planned trajectory), or std::nullopt if unavailable
    /// (`tempo::wpi::target_pose`).
    std::optional<detail::Pose2d> target_pose(double now_s) const;

    Replanner(void* handle, detail::HeadingSpec rotation, Control follow,
              std::unique_ptr<detail::AimEvaluator> eval)
        : handle_(handle),
          rotation_(std::move(rotation)),
          follow_(std::move(follow)),
          eval_(std::move(eval)) {}

    /// True if this segment has a C++-side follower hook (custom or filter).
    /// package-internal: only TempoAuto needs this.
    bool has_hook() const { return follow_.has_hook(); }

    /// Drive one tick through a Control hook (custom follower or output
    /// filter): compute the built-in command and the planned reference, then
    /// hand both to the hook and return the command it produces.
    /// package-internal: only TempoAuto needs this.
    detail::RobotSpeeds tick_hooked(const detail::Pose2d& pose, double now_s, double segment_elapsed_s);

    friend class TempoAuto;

    /// per-tick reactive heading override (radians), or NaN when none active
    /// (the baked deterministic heading applies). Mutates the evaluator's
    /// latched-arm + slew state.
    double heading_override(const detail::Pose2d& pose, double now_s);
    void check_legacy_open() const;

    void* handle_;
    detail::HeadingSpec rotation_;
    Control follow_;
    std::unique_ptr<detail::ControlSession> control_session_;
    std::unique_ptr<detail::AimEvaluator> eval_;  // null when no reactive targets
    // a mecanum replanner: the wheels bound its aims' turn, read from the core
    // every tick an aim is evaluated.
    bool aim_turn_limited_ = false;

    /// Angular request limits before joint wheel desaturation:
    /// (rate rad/s, acceleration rad/s^2), or std::nullopt for none.
    std::optional<std::pair<double, double>> aim_turn_limit(double now_s) const;
};

namespace detail {
/// unit tests' analog of Java package-private access to `Replanner::build`'s
/// lowering entry point. Robot code reaches the same behavior through a Composer leg.
struct ReplannerTestAccess {
    /// the heading override this tick, NaN while the plan steers.
    static double heading_override(Replanner& r, const detail::Pose2d& pose, double now_s) {
        return r.heading_override(pose, now_s);
    }
    /// A mecanum replanner's angular request limits before joint wheel desaturation.
    static std::optional<std::pair<double, double>> aim_turn_limit(const Replanner& r,
                                                                   double now_s) {
        return r.aim_turn_limit(now_s);
    }
    /// Field-frame reference velocity returned by the native target-state query.
    static std::optional<std::pair<double, double>> target_velocity(const Replanner& r, double now_s);

    static Replanner build(
        const GamePack& pack,
        const detail::RobotConfig& config,
        Alliance alliance,
        const detail::HeadingSpec& rotation,
        const detail::Pose2d& start_pose,
        const detail::Point2d& end_position,
        double start_time_s,
        uint64_t avoid_zone_mask,
        std::span<const AvoidRegion> avoid = {},
        std::span<const KeepIn> keep_in = {},
        // ordered terrain crossings (Composer::cross(...)): the route
        // threads through each listed terrain index in order; terrain not
        // listed is a hard obstacle (routed around). Empty (default) = cross
        // nothing. Resolve ids to indices via GamePack::terrain_index.
        std::span<const Crossing> cross_order = {},
        // per-terrain cross-speed caps (m/s), indexed like the pack's terrain[].
        // a non-finite value or <= 0 means "no cap, cross at full speed". Empty
        // (default) = no caps. Sourced from TerrainConfigs. Read only for
        // terrain present in `cross_order`.
        std::span<const double> terrain_cross_speed = {},
        Control follow = Control::standard(),
        CurveStyle curve = CurveStyle::Smooth,
        // interior waypoints: route flows through these points in order before
        // reaching end_position. Empty = standard two-point plan (default).
        const std::vector<detail::Point2d>& via_points = {},
        // per-segment reactive rotation targets, evaluated each tick on the C++
        // side and fed through the native heading-override channel. Empty
        // (default) = baked deterministic heading only. `passed` aims arm as
        // in the overload above.
        const std::vector<detail::Aim>& aims = {},
        // Field center used to mirror reactive pack queries (zone/element
        // triggers) back to the authored frame; std::nullopt (default) when the
        // auto is not mirrored (same alliance as authored).
        std::optional<detail::Point2d> reactive_flip_center = std::nullopt,
        RobotExtension extension = RobotExtension::none(),
        std::span<const double> via_speed_caps = {}) {
        return Replanner::build(pack, config, alliance, rotation, start_pose, end_position, start_time_s, avoid_zone_mask, avoid, keep_in, cross_order, terrain_cross_speed, follow, curve, via_points, aims, reactive_flip_center, extension, via_speed_caps);
    }

    /// Forwarder for the package-internal hooked tick, so tests can pin its
    /// guard behavior (closed/moved-from handle, missing hook) without being
    /// TempoAuto.
    static detail::RobotSpeeds tick_hooked(Replanner& r, const detail::Pose2d& pose, double now_s,
                                     double segment_elapsed_s) {
        return r.tick_hooked(pose, now_s, segment_elapsed_s);
    }
};

}  // namespace detail

} // namespace tempo
