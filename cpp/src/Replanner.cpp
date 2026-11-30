#include "tempo/Replanner.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>

#include "internal/ResolvedFootprint.h"
#include "internal/RouteConfig.h"
#include "internal/PoseSampling.h"
#include "Native.h"

namespace tempo {

namespace {

void split_avoid(std::span<const AvoidRegion> avoid,
                 std::vector<native::CExtraRect>& rects,
                 std::vector<native::CExtraCircle>& circles) {
    for (const auto& a : avoid) {
        if (a.kind == AvoidRegion::Kind::Rect) {
            rects.push_back({a.min_x, a.min_y, a.max_x, a.max_y});
        } else {
            circles.push_back({a.center_x, a.center_y, a.radius_m});
        }
    }
}

void split_keep_in(std::span<const KeepIn> keep_in,
                   std::vector<native::CExtraRect>& rects,
                   std::vector<native::CExtraCircle>& circles) {
    for (const auto& k : keep_in) {
        if (k.kind == KeepIn::Kind::Rect) {
            rects.push_back({k.min_x, k.min_y, k.max_x, k.max_y});
        } else {
            circles.push_back({k.center_x, k.center_y, k.radius_m});
        }
    }
}

} // namespace

Replanner Replanner::build(
    const GamePack& pack,
    const detail::RobotConfig& config,
    Alliance alliance,
    const detail::HeadingSpec& rotation,
    const detail::Pose2d& start_pose,
    const detail::Point2d& end_position,
    double start_time_s,
    uint64_t avoid_zone_mask,
    std::span<const AvoidRegion> avoid,
    std::span<const KeepIn> keep_in,
    std::span<const detail::Crossing> cross_order,
    std::span<const double> terrain_cross_speed,
    Control follow,
    CurveStyle curve,
    const std::vector<detail::Point2d>& via_points,
    const std::vector<detail::Aim>& aims,
    std::optional<detail::Point2d> reactive_flip_center,
    RobotExtension extension,
    std::span<const double> via_speed_caps) {
    if (std::isnan(config.max_angular_acceleration_rad_s2) || config.max_angular_acceleration_rad_s2 < 0.0) {
        throw std::invalid_argument("max_angular_acceleration_rad_s2 must not be negative or NaN");
    }
    const auto& sym = native::symbols();

    native::CReplannerConfig cfg{};
    cfg.pack = pack.handle();
    cfg.alliance = alliance_code(alliance);
    cfg.robot_radius_m = config.robot_radius_m;
    cfg.extension = {extension.front_m, extension.back_m, extension.left_m, extension.right_m};
    std::vector<native::CPoint2d> footprintVertices;
    const bool extensionNone = extension == RobotExtension::none();
    // a plain circle with no extension is the radius the core already has,
    // so only a shaped outline or an extended one is worth marshalling.
    const std::vector<detail::Point2d> footprint = detail::resolved_footprint_vertices(config);
    if (!aims.empty() && !footprint.empty()
        && std::all_of(footprint.begin(), footprint.end(), [](const detail::Point2d& p) {
            return std::isfinite(p.x_m) && std::isfinite(p.y_m);
        })) {
        // host-evaluated aims can choose any yaw. Bound the core's extension
        // slabs by the outline's cross-axis extent, then sweep their disk.
        double min_x = std::numeric_limits<double>::infinity(), max_x = -min_x;
        double min_y = min_x, max_y = -min_x;
        for (const auto& point : footprint) {
            min_x = std::min(min_x, point.x_m); max_x = std::max(max_x, point.x_m);
            min_y = std::min(min_y, point.y_m); max_y = std::max(max_y, point.y_m);
            cfg.robot_radius_m = std::max(cfg.robot_radius_m, detail::core_hypot(point.x_m, point.y_m));
        }
        const double reach_x = std::max(std::abs(min_x), std::abs(max_x));
        const double reach_y = std::max(std::abs(min_y), std::abs(max_y));
        if (extension.front_m > 0) cfg.robot_radius_m = std::max(cfg.robot_radius_m,
            detail::core_hypot(max_x + extension.front_m, reach_y));
        if (extension.back_m > 0) cfg.robot_radius_m = std::max(cfg.robot_radius_m,
            detail::core_hypot(min_x - extension.back_m, reach_y));
        if (extension.left_m > 0) cfg.robot_radius_m = std::max(cfg.robot_radius_m,
            detail::core_hypot(max_y + extension.left_m, reach_x));
        if (extension.right_m > 0) cfg.robot_radius_m = std::max(cfg.robot_radius_m,
            detail::core_hypot(min_y - extension.right_m, reach_x));
    } else if (!footprint.empty()
        && (!extensionNone || !detail::is_plain_circular_footprint(footprint, config.robot_radius_m))) {
        footprintVertices.reserve(footprint.size());
        for (const auto& p : footprint) {
            footprintVertices.push_back({p.x_m, p.y_m});
        }
        cfg.footprint_vertices_ptr = footprintVertices.data();
        cfg.footprint_vertex_count = static_cast<uint32_t>(footprintVertices.size());
    }

    // the limits a route's plan takes, within the drivetrain's ceilings
    const TrajectoryConstraints limits = detail::within_drivetrain(config);
    const auto robot_angular = detail::robot_angular_within_drivetrain(config);
    cfg.constraints = {
        limits.max_velocity_mps,
        limits.max_acceleration_mps2,
        limits.max_centripetal_mps2,
        limits.start_velocity_mps,
        limits.end_velocity_mps,
        limits.max_steer_rate_radps,
    };
    cfg.gains = {
        config.gains.translation.kp, config.gains.translation.ki, config.gains.translation.kd,
        config.gains.rotation.kp, config.gains.rotation.ki, config.gains.rotation.kd,
    };

    // Rotation: bake the detail::HeadingSpec's heading profile into the config.
    // start_heading_rad + face_travel are scalars; the keyframes are marshalled
    // into a contiguous CRotationKeyframe array, kept alive for the FFI call
    // (the Rust side copies during construction).
    cfg.start_heading_rad = rotation.start_heading_rad;
    cfg.face_travel = rotation.face_travel;
    std::vector<native::CRotationKeyframe> rotationKfs;
    if (!rotation.keyframes.empty()) {
        rotationKfs.reserve(rotation.keyframes.size());
        for (const auto& kf : rotation.keyframes) {
            rotationKfs.push_back({
                kf.at_fraction,
                kf.angle_rad,
                // nullopt cap -> NaN sentinel on the wire.
                kf.max_turn_rate_rad_s ? *kf.max_turn_rate_rad_s
                                       : std::numeric_limits<double>::quiet_NaN(),
            });
        }
        cfg.rotation_keyframes_ptr = rotationKfs.data();
        cfg.rotation_keyframe_count = static_cast<uint32_t>(rotationKfs.size());
    }

    cfg.end_position = {end_position.x_m, end_position.y_m};
    cfg.settings = {
        config.replan.enabled,
        config.replan.tracking_error_threshold_m,
        config.replan.min_interval_s,
        config.replan.blend_duration_s,
        config.replan.async_replan,
        static_cast<uint8_t>(config.replan.mode),
    };
    cfg.start_pose = {start_pose.x_m, start_pose.y_m, start_pose.heading_rad};
    cfg.start_time_s = start_time_s;
    cfg.avoid_zone_mask = avoid_zone_mask;
    // ordered terrain crossings: marshal to the C ABI's CCrossing array. The
    // backing vector must outlive the FFI call (the Rust side copies during
    // construction).
    std::vector<native::CCrossing> crossOrder;
    std::vector<native::CCrossingTarget> crossTargets;
    if (!cross_order.empty()) {
        crossOrder.reserve(cross_order.size());
        for (const auto& c : cross_order) {
            if (c.heading_rad && !c.target) {
                throw std::invalid_argument("[Tempo] crossing heading requires a target");
            }
            if (c.target) {
                if (!std::isfinite(c.target->x_m) || !std::isfinite(c.target->y_m)) {
                    throw std::invalid_argument("[Tempo] crossing target coordinates must be finite");
                }
                if (c.heading_rad && !std::isfinite(*c.heading_rad)) {
                    throw std::invalid_argument("[Tempo] crossing heading must be finite");
                }
                crossTargets.push_back({static_cast<uint32_t>(crossOrder.size()),
                    c.target->x_m, c.target->y_m,
                    c.heading_rad.value_or(std::numeric_limits<double>::quiet_NaN())});
            }
            crossOrder.push_back({c.terrain_index, c.allowance_m});
        }
        cfg.cross_order_ptr = crossOrder.data();
        cfg.cross_order_count = static_cast<uint32_t>(crossOrder.size());
    }
    // per-terrain cross-speed caps: the backing span must outlive the FFI call
    // (the Rust side copies during construction).
    if (!terrain_cross_speed.empty()) {
        cfg.terrain_cross_speed_ptr = terrain_cross_speed.data();
        cfg.terrain_cross_speed_count = static_cast<uint32_t>(terrain_cross_speed.size());
    }
    cfg.curve_mode = static_cast<uint8_t>(curve);
    cfg.follower_kind = follow.kind_code();
    cfg.lookahead_m = follow.scalar();
    // differential track width: an explicit one wins; otherwise (Control::standard() with no
    // arg) read it from the configured differential drivetrain.
    double track = follow.track_m();
    if (follow.resolved_base() == Control::Base::Differential && track <= 0.0) {
        track = config.track_width_m;
        if (track <= 0.0) {
            throw std::logic_error(
                "Control::standard() needs a differential drivetrain configured via "
                "TempoConfig::with_tank(...), or an explicit track width");
        }
    }
    cfg.track_m = track;
    // Authored angular limits can lower the robot-wide caps; zero inherits them.
    const auto angular_limit = [](double authored, double robot) {
        if (!std::isfinite(authored) || authored < 0.0) {
            throw std::invalid_argument("angular limits must be finite and non-negative");
        }
        return authored > 0.0
            ? std::min(authored, robot > 0.0 ? robot : std::numeric_limits<double>::infinity())
            : robot;
    };
    cfg.max_angular_velocity_rad_s = angular_limit(limits.max_angular_velocity_rad_s,
        robot_angular[0]);
    const double angular_acceleration = angular_limit(limits.max_angular_acceleration_rad_s2,
        robot_angular[1]);
    // Robot-wide follower latency lead (s); 0 = none. Leads the time-controlled
    // follower's feedforward so the robot sits on the commanded position.
    cfg.follower_latency_s = config.follower_latency_s;

    // Marshal avoid and keep-in regions. The backing vectors must outlive the
    // tempo_replanner_new call (the native side copies during construction).
    std::vector<native::CExtraRect> avoidRects, keepInRects;
    std::vector<native::CExtraCircle> avoidCircles, keepInCircles;
    split_avoid(avoid, avoidRects, avoidCircles);
    split_keep_in(keep_in, keepInRects, keepInCircles);

    if (!avoidRects.empty()) {
        cfg.extra_rects_ptr = avoidRects.data();
        cfg.extra_rect_count = static_cast<uint32_t>(avoidRects.size());
    }
    if (!avoidCircles.empty()) {
        cfg.extra_circles_ptr = avoidCircles.data();
        cfg.extra_circle_count = static_cast<uint32_t>(avoidCircles.size());
    }
    if (!keepInRects.empty()) {
        cfg.keep_in_rects_ptr = keepInRects.data();
        cfg.keep_in_rect_count = static_cast<uint32_t>(keepInRects.size());
    }
    if (!keepInCircles.empty()) {
        cfg.keep_in_circles_ptr = keepInCircles.data();
        cfg.keep_in_circle_count = static_cast<uint32_t>(keepInCircles.size());
    }

    void* handle;
    std::vector<native::CPoint2d> vias_arr;
    std::vector<double> caps_arr;
    bool any_cap = false;
    if (!via_points.empty()) {
        // Build a CPoint2d array from the via-point list and keep it alive
        // through the FFI call (the Rust side copies the data immediately).
        vias_arr.reserve(via_points.size());
        for (const auto& vp : via_points) {
            vias_arr.push_back({vp.x_m, vp.y_m});
        }
        // Each via must carry its flow-through cap. A merged group has one spline
        // and one profile, so an interior via is a knot with no segment boundary
        // at which to apply the speed fraction.
        caps_arr.assign(via_points.size(), std::numeric_limits<double>::infinity());
        for (size_t i = 0; i < via_points.size() && i < via_speed_caps.size(); ++i) {
            if (std::isfinite(via_speed_caps[i])) {
                caps_arr[i] = via_speed_caps[i];
                any_cap = true;
            }
        }
    }
    const native::CPoint2d* vias = vias_arr.empty() ? nullptr : vias_arr.data();
    const double* caps = any_cap ? caps_arr.data() : nullptr;
    const auto via_count = static_cast<uint32_t>(vias_arr.size());
    const native::CCrossingTarget* targets = crossTargets.empty() ? nullptr : crossTargets.data();
    const auto target_count = static_cast<uint32_t>(crossTargets.size());
    if (config.mecanum.has_value()) {
        std::vector<double> planned_aims;
        const double none = std::numeric_limits<double>::quiet_NaN();
        for (const auto& aim : aims) {
            if (!detail::AimEvaluator::is_planned(aim)) continue;
            const auto point = aim.kind() == detail::Aim::Kind::TowardPoint ? aim.point()
                : aim.kind() == detail::Aim::Kind::TowardPose
                    ? std::optional<detail::Point2d>(aim.pose()->to_point()) : std::nullopt;
            planned_aims.insert(planned_aims.end(), {point ? point->x_m : none, point ? point->y_m : none,
                point ? 0.0 : aim.heading_rad(), aim.at_fraction().value_or(0.0),
                aim.until_fraction().value_or(none), aim.turn_rate_rad_s().value_or(none)});
        }
        const std::optional<double> turn_radius = config.mecanum->turn_radius_m();
        handle = sym.replanner_new_mecanum(&cfg, vias, caps, via_count, targets, target_count,
            angular_acceleration, config.obstacle_margin_m, config.mecanum->strafe_efficiency,
            turn_radius.value_or(std::numeric_limits<double>::quiet_NaN()),
            static_cast<uint8_t>(aims.empty() ? 0 : 1), config.mecanum->mecanum_margin,
            planned_aims.data(), static_cast<uint32_t>(planned_aims.size() / 6));
    } else {
        handle = sym.replanner_new_with_margin(&cfg, vias, caps, via_count, targets, target_count,
            angular_acceleration, config.obstacle_margin_m);
    }
    if (handle == nullptr) {
        const char* err = sym.last_error();
        throw std::runtime_error(
            std::string("tempo: failed to build replanner: ") + (err ? err : "unknown error"));
    }

    std::unique_ptr<detail::AimEvaluator> eval;
    if (!aims.empty()) {
        eval = std::make_unique<detail::AimEvaluator>(
            aims, &pack, start_pose.to_point(), end_position,
            reactive_flip_center, config.default_translation_tolerance_m,
            cfg.max_angular_velocity_rad_s);
    }
    if (config.mecanum && eval) eval->plan_fixed_aims(config.default_rotation_tolerance_rad, !rotation.face_travel);
    Replanner replanner(handle, rotation, std::move(follow), std::move(eval));
    // the wheels bound a mecanum robot's turn, so its aims steer under that bound.
    replanner.aim_turn_limited_ = config.mecanum.has_value() && replanner.eval_ != nullptr;
    return replanner;
}

Replanner::~Replanner() {
    if (handle_ != nullptr) {
        native::symbols().replanner_free(handle_);
        handle_ = nullptr;
    }
}

Replanner::Replanner(Replanner&& other) noexcept
    : handle_(std::exchange(other.handle_, nullptr)),
      rotation_(std::move(other.rotation_)),
      follow_(std::move(other.follow_)),
      control_session_(std::move(other.control_session_)),
      eval_(std::move(other.eval_)),
      aim_turn_limited_(other.aim_turn_limited_) {}

Replanner& Replanner::operator=(Replanner&& other) noexcept {
    if (this != &other) {
        if (handle_ != nullptr) {
            native::symbols().replanner_free(handle_);
        }
        handle_ = std::exchange(other.handle_, nullptr);
        rotation_ = std::move(other.rotation_);
        follow_ = std::move(other.follow_);
        control_session_ = std::move(other.control_session_);
        eval_ = std::move(other.eval_);
        aim_turn_limited_ = other.aim_turn_limited_;
    }
    return *this;
}

double Replanner::heading_override(const detail::Pose2d& pose, double now_s) {
    if (eval_ == nullptr) {
        return std::numeric_limits<double>::quiet_NaN();
    }
    return eval_->override_rad(
        pose, now_s, [&] { return leg_distance_fraction(pose, now_s); },
        [&] {
            const std::optional<detail::Pose2d> planned = target_pose(now_s);
            return planned ? planned->heading_rad : std::numeric_limits<double>::quiet_NaN();
        },
        [&] {
            return aim_turn_limited_ ? aim_turn_limit(now_s)
                                     : std::optional<std::pair<double, double>>{};
        }, native::symbols().replanner_target_angular_velocity(handle_, now_s));
}

std::optional<std::pair<double, double>> Replanner::aim_turn_limit(double now_s) const {
    check_legacy_open();
    double out[2] = {0.0, 0.0};
    if (native::symbols().replanner_aim_turn_limit(handle_, now_s, out) == 0) {
        return std::nullopt;
    }
    return std::pair<double, double>{out[0], out[1]};
}

detail::RobotSpeeds Replanner::tick(const detail::Pose2d& pose, double now_s) {
    check_legacy_open();
    native::CPose2d cpose{pose.x_m, pose.y_m, pose.heading_rad};
    native::CRobotSpeeds cmd =
        native::symbols().replanner_tick(handle_, cpose, now_s, heading_override(pose, now_s));
    return {cmd.vx_mps, cmd.vy_mps, cmd.omega_rad_ps};
}

detail::RobotSpeeds Replanner::tick_hooked(const detail::Pose2d& pose, double now_s, double segment_elapsed_s) {
    check_legacy_open();
    if (!follow_.has_hook()) {
        // Java parity (Replanner.tickHooked): a missing hook is a programming
        // bug, not a quiet zero-speed tick.
        throw std::logic_error("tick_hooked called on a Replanner without a hook");
    }
    const auto& sym = native::symbols();
    native::CPose2d cpose{pose.x_m, pose.y_m, pose.heading_rad};

    // the command Tempo's built-in follower would issue.
    native::CRobotSpeeds bc =
        sym.replanner_compute(handle_, cpose, now_s, heading_override(pose, now_s));
    detail::RobotSpeeds tempo_command{bc.vx_mps, bc.vy_mps, bc.omega_rad_ps};

    double reference[7]{};
    int status = sym.replanner_control_reference(handle_, now_s, reference);
    if (!control_session_) control_session_ = std::make_unique<detail::ControlSession>();
    try {
        return control_session_->compute(follow_, 0, pose, now_s, segment_elapsed_s,
                                         tempo_command, reference, status);
    } catch (...) {
        sym.replanner_free(std::exchange(handle_, nullptr));
        try { control_session_->end(true); } catch (...) { }
        throw;
    }
}

void Replanner::rebase(double now_s) {
    check_legacy_open();
    native::symbols().replanner_rebase_time(handle_, now_s);
}

bool Replanner::is_complete(double now_s) const {
    check_legacy_open();
    return native::symbols().replanner_is_complete(handle_, now_s) != 0;
}

bool Replanner::crossings_traversed() const {
    check_legacy_open();
    return native::symbols().replanner_crossings_traversed(handle_) != 0;
}

bool Replanner::is_stalled() const {
    check_legacy_open();
    return native::symbols().replanner_is_stalled(handle_) != 0;
}

void Replanner::set_gains(const FollowerGains& gains) {
    check_legacy_open();
    // the pinned FFI type, so the layout the core reads is the one Native.h's
    // static_asserts hold against the Rust repr(C) struct.
    native::CFollowerGains c_gains{gains.translation.kp, gains.translation.ki,
                                   gains.translation.kd, gains.rotation.kp,
                                   gains.rotation.ki, gains.rotation.kd};
    native::symbols().replanner_set_gains(handle_, &c_gains);
}

Replanner::ReplanStats Replanner::replan_stats() const {
    check_legacy_open();
    ReplanStats stats;
    native::symbols().replanner_replan_stats(
        handle_, &stats.completed, &stats.last_replan_s, &stats.failed);
    return stats;
}

int Replanner::via_points_passed(double now_s) const {
    check_legacy_open();
    return static_cast<int>(native::symbols().replanner_vias_passed(handle_, now_s));
}

double Replanner::tracking_error_m(const detail::Pose2d& pose, double now_s) const {
    check_legacy_open();
    native::CPose2d cpose{pose.x_m, pose.y_m, pose.heading_rad};
    return native::symbols().replanner_tracking_error(handle_, cpose, now_s);
}

double Replanner::leg_distance_fraction(const detail::Pose2d& pose, double now_s) {
    check_legacy_open();
    return native::symbols().replanner_leg_distance_fraction(handle_, pose.x_m, pose.y_m, now_s);
}

std::vector<detail::Pose2d> Replanner::planned_poses(int count) const {
    check_legacy_open();
    const int n = detail::bounded_pose_count(count, 2);
    std::vector<double> buf(static_cast<size_t>(n) * 3);
    int actual = native::symbols().replanner_planned_poses(handle_, n, buf.data());
    std::vector<detail::Pose2d> out;
    out.reserve(static_cast<size_t>(actual));
    for (int i = 0; i < actual; ++i) {
        out.emplace_back(buf[i * 3], buf[i * 3 + 1], buf[i * 3 + 2]);
    }
    return out;
}

std::optional<detail::Pose2d> Replanner::target_pose(double now_s) const {
    check_legacy_open();
    native::CTargetState ts{};
    if (native::symbols().replanner_target_state(handle_, now_s, &ts) != 0) {
        return detail::Pose2d{ts.x_m, ts.y_m, ts.heading_rad};
    }
    return std::nullopt;
}

std::optional<std::pair<double, double>> detail::ReplannerTestAccess::target_velocity(
    const Replanner& r, double now_s) {
    r.check_legacy_open();
    native::CTargetState target{};
    if (native::symbols().replanner_target_state(r.handle_, now_s, &target)) {
        return std::pair{target.vx_mps, target.vy_mps};
    }
    return std::nullopt;
}

std::vector<double> Replanner::sampled_rotation_headings(int count) const {
    check_legacy_open();
    int n = count < 2 ? 2 : count;
    std::vector<double> out(static_cast<size_t>(n));
    uint32_t actual = native::symbols().replanner_sample_headings(
        handle_, static_cast<uint32_t>(n), out.data());
    out.resize(actual);
    return out;
}

void Replanner::check_legacy_open() const {
    if (handle_ == nullptr) throw std::logic_error("replanner is closed or moved-from");
}


} // namespace tempo
