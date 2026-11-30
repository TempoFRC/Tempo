#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <optional>
#include <utility>
#include <vector>

#include "GamePack.h"
#include "Mirroring.h"
#include "detail/Aim.h"
#include "Condition.h"
#include "Types.h"

namespace tempo {

class Replanner;

namespace detail {

/// per-tick evaluator for a segment's reactive aims: the `Replanner` calls
/// it with the live pose to produce the `heading_override_rad` fed to the
/// native follower. It follows the core's `AimState` (rust/core/src/aim.rs)
/// step for step. An aim arms once and stays armed until its window ends (it
/// retires and never arms again) or, for an aim that follows a state
/// condition (`inside`, `when`), until the condition stops holding (it
/// releases and arms again, as the most recent, when the condition holds
/// again). Edge conditions (`entered`, `exited`, `passed`) arm at the event
/// and hold to the end of the segment. The most recently armed aim steers.
///
/// A change of steering never steps the heading: a handoff between aims slews
/// at the incoming aim's cap, else the outgoing aim's cap, else the robot's
/// angular-velocity limit; when the last aim stops steering, the heading slews
/// back to the planned heading at the outgoing cap or that limit, and the plan
/// takes over once it is reached. An aim that starts while the plan steers,
/// arms again, or gets its live value back slews in from the planned heading at
/// its cap, else that limit; a live aim with no value slews back to the planned
/// heading the same way and stays armed. With no planned heading, or no cap and
/// no limit, the aim takes its heading at once. With the plan steering,
/// `override_rad` returns NaN, the sentinel for "use the baked heading profile".
///
/// On a mecanum robot the wheels bound the turn. The heading then follows that
/// command one limited step at a time, as the core's
/// `AimState::command_limited` does: from the heading last commanded or, when
/// the plan was steering, from the planned heading and rate, through the core's
/// own `tempo_aim_limited_step_v1`. While a limited heading has not yet
/// returned to the planned heading it keeps steering there.
///
/// `from(fraction)` arms once the robot has covered that fraction of the
/// distance along the planned path, 0 leaving the previous waypoint and 1
/// arriving, measured by the core from the robot's foot point on the active
/// plan (`Replanner` passes its own reading). After a replan it reads against
/// the new plan; an armed aim stays armed. An aim with an `until_fraction`
/// retires once the same reading reaches it and never arms again. The auto
/// runtime arms and retires on the same measure, read from the same function.
///
/// Field-event conditions (`passed`/`entered`/`exited`) consult the pack in
/// the authored frame: on a mirrored run (`flip_center` set) query inputs are
/// mirrored back to the pack frame first, so they fire on both alliances.
///
/// `passed(id)` arms once the robot's projection onto the segment's straight
/// line, 0 at `seg_start` and 1 at `seg_end`, reaches the element's
/// bounding-box center projected onto the same line, the measure a route's
/// `run(passed(...))` uses. A route also arms it when its leg arrives. This
/// evaluator sees no arrival, so it stands in the point where the robot's
/// projection comes within `end_tolerance_m` of the end: an element at or
/// past the end, or closer to it than `end_tolerance_m`, arms there.
/// `Replanner::build` passes the config's default translation tolerance.
class AimEvaluator {
public:
    AimEvaluator(std::vector<detail::Aim> aims, const GamePack* pack,
                              detail::Point2d seg_start, detail::Point2d seg_end,
                              std::optional<detail::Point2d> flip_center = std::nullopt,
                              double end_tolerance_m = 0.0,
                              double max_rate_rad_s = 0.0)
        : aims_(std::move(aims)),
          pack_(pack),
          seg_start_(seg_start),
          seg_end_(seg_end),
          flip_center_(flip_center),
          flip_symmetry_(flip_center && pack ? pack->symmetry_code() : 0),
          seg_len_m_(distance(seg_start, seg_end)),
          end_tolerance_m_(end_tolerance_m),
          max_rate_rad_s_(max_rate_rad_s),
          armed_order_(aims_.size(), 0),
          retired_(aims_.size(), false),
          holds_(aims_.size(), -1),
          was_inside_zone_(aims_.size(), false) {
        // seed the entered/exited latches from the pose the plan starts at, so an
        // aim armed on entered(zone) arms on the crossing and not on the leg merely
        // beginning inside the zone. Condition::inside(zone) is the leaf for that,
        // and it keeps no state.
        if (pack_ != nullptr) {
            bool have_at = false;
            detail::Point2d at{0.0, 0.0};
            for (std::size_t i = 0; i < aims_.size(); ++i) {
                const auto& cond = aims_[i].condition();
                if (!cond) continue;
                if (cond->kind() != Condition::Kind::Entered
                        && cond->kind() != Condition::Kind::Exited) {
                    continue;
                }
                if (!have_at) {
                    at = pack_frame_point(seg_start_);
                    have_at = true;
                }
                was_inside_zone_[i] = pack_->point_in_zone(at, cond->event_name());
            }
        }
    }

    /// True if there are no reactive aims to evaluate.
    bool empty() const { return aims_.empty(); }

    /// the heading override (radians) for this tick, or NaN while the plan
    /// steers. With no progress reading, the robot stands at the start of the
    /// drive, and with no planned heading a released aim hands back at once.
    double override_rad(const detail::Pose2d& pose, double now_s) {
        return override_rad(pose, now_s, [] { return 0.0; });
    }

    /// `override_rad`, reading progress from `progress()`: the fraction of the
    /// drive's path distance covered, or NaN when it cannot be read. Called
    /// only while an aim waits on `from(fraction)` or holds a window open.
    template <typename Progress>
    double override_rad(const detail::Pose2d& pose, double now_s, Progress&& progress) {
        return override_rad(pose, now_s, std::forward<Progress>(progress),
                            [] { return std::numeric_limits<double>::quiet_NaN(); });
    }

    /// `override_rad`, also reading the plan's own heading now from
    /// `planned()` (NaN when unknown), which a released aim slews back to.
    template <typename Progress, typename Planned>
    double override_rad(const detail::Pose2d& pose, double now_s, Progress&& progress,
                        Planned&& planned) {
        return override_rad(pose, now_s, std::forward<Progress>(progress),
                            std::forward<Planned>(planned),
                            [] { return std::optional<std::pair<double, double>>{}; });
    }

    /// `override_rad`, also reading the bound the wheels leave the turn this
    /// tick from `turn_limit()`: (rate rad/s, acceleration rad/s^2), or
    /// `std::nullopt` for none.
    template <typename Progress, typename Planned, typename TurnLimit>
    double override_rad(const detail::Pose2d& pose, double now_s, Progress&& progress,
                        Planned&& planned, TurnLimit&& turn_limit,
                        double planned_rate = 0.0, double rotation_tolerance_rad = std::numeric_limits<double>::quiet_NaN()) {
        const double kNaN = std::numeric_limits<double>::quiet_NaN();
        if (aims_.empty()) {
            return kNaN;
        }
        double covered = kNaN;
        for (std::size_t i = 0; i < aims_.size(); ++i) {
            if (retired_[i]) continue;
            const bool waits = armed_order_[i] == 0 && aims_[i].at_fraction();
            const bool window = armed_order_[i] > 0 && aims_[i].until_fraction();
            if (waits || window) {
                covered = progress();
                break;
            }
        }
        // a state condition is read once a tick, for arming and for release.
        std::fill(holds_.begin(), holds_.end(), static_cast<signed char>(-1));

        // arm, in authoring order; later activations take precedence.
        for (std::size_t i = 0; i < aims_.size(); ++i) {
            if (armed_order_[i] == 0 && !retired_[i] && fires(aims_[i], i, pose, covered)) {
                armed_order_[i] = next_order_++;
            }
        }
        // retire every armed window the robot has covered; it never arms again.
        for (std::size_t i = 0; i < aims_.size(); ++i) {
            const std::optional<double>& until = aims_[i].until_fraction();
            if (armed_order_[i] > 0 && until && covered >= *until) {
                armed_order_[i] = 0;
                retired_[i] = true;
            }
        }
        // release every armed aim whose state condition stopped holding.
        for (std::size_t i = 0; i < aims_.size(); ++i) {
            if (armed_order_[i] > 0 && is_state_condition(aims_[i])
                    && !condition_holds(i, pose)) {
                armed_order_[i] = 0;
            }
        }
        if (planned_aims_) {
            if (std::isnan(rotation_tolerance_rad)) rotation_tolerance_rad = rotation_tolerance_rad_;
            int active = -1;
            int best = 0;
            for (std::size_t i = 0; i < aims_.size(); ++i) {
                if (armed_order_[i] > best) { best = armed_order_[i]; active = static_cast<int>(i); }
            }
            const double heading = planned();
            const double rate = planned_rate;
            const double dt = std::isnan(last_tick_s_) ? 0.0 : std::max(0.0, now_s - last_tick_s_);
            const auto bound = turn_limit();
            const double rate_tolerance = bound ? bound->second * dt : std::numeric_limits<double>::infinity();
            if ((active < 0 || (fixed_aims_planned_ && is_planned(aims_[active]))) && (following_plan_
                    || (std::abs(wrap_pi(last_commanded_rad_ - heading)) <= rotation_tolerance_rad
                        && std::abs(last_rate_rad_s_ - rate) <= rate_tolerance + 1e-9))) {
                following_plan_ = true;
                last_commanded_rad_ = heading;
                last_rate_rad_s_ = rate;
                last_tick_s_ = now_s;
                last_active_ = active;
                last_cap_ = active < 0 ? std::nullopt : aims_[active].turn_rate_rad_s();
                handoff_rate_.reset();
                return std::numeric_limits<double>::quiet_NaN();
            }
            following_plan_ = false;
        }
        const std::optional<std::pair<double, double>> limit = turn_limit();
        if (!limit) {
            return command(pose, now_s, planned);
        }
        return command_limited(pose, now_s, planned, *limit);
    }

private:
    friend class ::tempo::Replanner;
    friend struct AimEvaluatorTestAccess;
    static bool is_planned(const detail::Aim& aim) {
        return (!aim.condition() || aim.condition()->kind() == Condition::Kind::Always) && (aim.kind() == detail::Aim::Kind::Heading
            || aim.kind() == detail::Aim::Kind::TowardPoint || aim.kind() == detail::Aim::Kind::TowardPose);
    }
    void plan_fixed_aims(double tolerance_rad = 0.05235987755982989, bool fixed = true) {
        planned_aims_ = true;
        fixed_aims_planned_ = fixed;
        rotation_tolerance_rad_ = tolerance_rad;
    }


    /// `inside(zone)` and `when(predicate)` steer only while they hold. A
    /// near and a combination are tested by the auto runtime's core inside a
    /// route; this evaluator has no core to ask and never arms on them.
    static bool is_state_condition(const detail::Aim& aim) {
        if (!aim.condition()) return false;
        const Condition::Kind kind = aim.condition()->kind();
        return kind == Condition::Kind::Inside || kind == Condition::Kind::Predicate;
    }

    /// whether aim `idx`'s state condition holds this tick, read once a tick.
    bool condition_holds(std::size_t idx, const detail::Pose2d& pose) {
        if (holds_[idx] < 0) {
            const Condition& c = *aims_[idx].condition();
            bool holds = false;
            if (c.kind() == Condition::Kind::Predicate) {
                holds = static_cast<bool>(c.predicate()) && c.predicate()();
            } else if (c.kind() == Condition::Kind::Inside) {
                holds = pack_ != nullptr
                    && pack_->point_in_zone(pack_frame_point(pose), c.event_name());
            }
            holds_[idx] = holds ? 1 : 0;
        }
        return holds_[idx] == 1;
    }

    /// `from` moved toward `target` by at most `rate * dt`, and whether it got
    /// there. A rate that is not positive and finite is no limit.
    static std::pair<double, bool> slew(double from, double target, double rate, double dt) {
        if (!(rate > 0.0 && std::isfinite(rate))) {
            return {target, true};
        }
        const double max_step = rate * dt;
        const double error = wrap_pi(target - from);
        if (std::abs(error) <= max_step) {
            return {target, true};
        }
        return {wrap_pi(from + std::max(-max_step, std::min(max_step, error))), false};
    }

    /// the core's `AimState::command`: the heading for this tick, or NaN while
    /// the plan steers.
    template <typename Planned>
    double command(const detail::Pose2d& pose, double now_s, Planned& planned) {
        const double kNaN = std::numeric_limits<double>::quiet_NaN();
        int active = -1;
        int best = 0;
        for (std::size_t i = 0; i < aims_.size(); ++i) {
            if (armed_order_[i] > best) {
                best = armed_order_[i];
                active = static_cast<int>(i);
            }
        }
        const double dt = std::isnan(last_tick_s_) ? 0.0 : std::max(0.0, now_s - last_tick_s_);
        const double previous = last_commanded_rad_;
        if (active < 0) {
            // the last aim stopped steering: slew back to the plan's heading.
            const double planned_rad = std::isnan(previous) ? kNaN : static_cast<double>(planned());
            if (std::isnan(previous) || std::isnan(planned_rad)) {
                hand_back(now_s);
                return kNaN;
            }
            if (last_active_ >= 0) {
                handoff_rate_ = last_cap_.value_or(max_rate_rad_s_);
                last_active_ = -1;
                last_cap_.reset();
            }
            const auto [commanded, reached] =
                slew(previous, planned_rad, handoff_rate_.value_or(max_rate_rad_s_), dt);
            if (reached) {
                hand_back(now_s);
                return kNaN;
            }
            last_commanded_rad_ = commanded;
            last_tick_s_ = now_s;
            return commanded;
        }
        const detail::Aim& aim = aims_[static_cast<std::size_t>(active)];
        const std::optional<double> target = planned_aims_ && fixed_aims_planned_ && is_planned(aim)
            ? std::optional<double>(planned()) : aim.resolve_heading_rad(pose);
        std::optional<double> cap = aim.turn_rate_rad_s();
        if (cap && !(*cap > 0.0)) cap.reset();
        if (!target) {
            // no value this tick: slew back to the plan's heading as a retiring
            // aim does, keeping the aim armed for when its value returns.
            const double planned_rad = std::isnan(previous) ? kNaN : static_cast<double>(planned());
            if (std::isnan(previous) || std::isnan(planned_rad)) {
                last_tick_s_ = now_s;
                return kNaN;
            }
            last_active_ = active;
            last_cap_ = cap;
            const double rate = cap.value_or(max_rate_rad_s_);
            handoff_rate_ = rate;
            const auto [commanded, reached] = slew(previous, planned_rad, rate, dt);
            last_tick_s_ = now_s;
            if (reached) {
                last_commanded_rad_ = kNaN;
                return kNaN;
            }
            last_commanded_rad_ = commanded;
            return commanded;
        }
        double start = previous;
        if (std::isnan(previous)) {
            // the plan was steering: start from its heading, at the aim's cap
            // or the robot's limit.
            const double planned_rad = static_cast<double>(planned());
            if (std::isnan(planned_rad)) {
                handoff_rate_.reset();
                start = *target;
            } else {
                handoff_rate_ = cap.value_or(max_rate_rad_s_);
                start = planned_rad;
            }
        } else if (last_active_ != active) {
            handoff_rate_ = cap ? *cap : last_cap_.value_or(max_rate_rad_s_);
        }
        const double rate = handoff_rate_
            ? *handoff_rate_
            : cap.value_or(std::numeric_limits<double>::infinity());
        const auto [commanded, reached] = slew(start, *target, rate, dt);
        if (reached) handoff_rate_.reset();
        last_active_ = active;
        last_cap_ = cap;
        last_commanded_rad_ = commanded;
        last_tick_s_ = now_s;
        return commanded;
    }

    /// the core's `AimState::command_limited` under `limit` (rate rad/s,
    /// acceleration rad/s^2).
    template <typename Planned>
    double command_limited(const detail::Pose2d& pose, double now_s, Planned& planned,
                           std::pair<double, double> limit) {
        const double kNaN = std::numeric_limits<double>::quiet_NaN();
        const double previous = last_commanded_rad_;
        const double dt = std::isnan(last_tick_s_) ? 0.0 : std::max(0.0, now_s - last_tick_s_);
        const double commanded = command(pose, now_s, planned);
        const double planned_rad = std::isnan(previous) || std::isnan(commanded)
            ? static_cast<double>(planned()) : kNaN;
        const double from = std::isnan(previous) ? planned_rad : previous;
        const double last_rate = std::isnan(previous) ? 0.0 : last_rate_rad_s_;
        double target = commanded;
        if (std::isnan(commanded)) {
            // the plan steers again once the limited heading reaches it.
            if (std::isnan(from) || std::isnan(planned_rad)
                    || (std::abs(wrap_pi(planned_rad - from)) <= 1e-9
                        && std::abs(last_rate) <= 1e-9)) {
                last_rate_rad_s_ = 0.0;
                return kNaN;
            }
            target = planned_rad;
        }
        if (std::isnan(from)) {
            last_rate_rad_s_ = 0.0;
            return commanded;
        }
        const auto [heading, rate] =
            limited_step(from, target, last_rate, dt, limit.first, limit.second);
        last_commanded_rad_ = heading;
        last_rate_rad_s_ = rate;
        last_tick_s_ = now_s;
        return heading;
    }

    // defined in the library (src/AimEvaluator.cpp): the core's own limited
    // step, tempo_aim_limited_step_v1, as (heading rad, rate rad/s).
    static std::pair<double, double> limited_step(double from, double target, double last_rate,
                                                  double dt, double rate, double acceleration);

    void hand_back(double now_s) {
        last_active_ = -1;
        last_cap_.reset();
        handoff_rate_.reset();
        last_commanded_rad_ = std::numeric_limits<double>::quiet_NaN();
        last_tick_s_ = now_s;
    }

    bool fires(const detail::Aim& aim, std::size_t idx, const detail::Pose2d& pose, double progress) {
        if (aim.at_fraction()) {
            return progress >= *aim.at_fraction();
        }
        if (!aim.condition()) {
            return true;
        }
        const Condition& c = *aim.condition();
        switch (c.kind()) {
            case Condition::Kind::Always:
                return true;
            case Condition::Kind::Predicate:
                return condition_holds(idx, pose);
            case Condition::Kind::Entered: {
                if (pack_ == nullptr) return false;
                bool inside = pack_->point_in_zone(pack_frame_point(pose), c.event_name());
                bool rose = !was_inside_zone_[idx] && inside;
                was_inside_zone_[idx] = inside;
                return rose;
            }
            case Condition::Kind::Inside:
                return condition_holds(idx, pose);
            case Condition::Kind::Exited: {
                if (pack_ == nullptr) return false;
                bool inside = pack_->point_in_zone(pack_frame_point(pose), c.event_name());
                bool fell = was_inside_zone_[idx] && !inside;
                was_inside_zone_[idx] = inside;
                return fell;
            }
            case Condition::Kind::Passed:
                return passed_element(c.event_name(), pose);
            default:
                // rejected at authoring time by Composer::aim_target(...).
                return false;
        }
    }

    // defined in the library (src/AimEvaluator.cpp), built with -ffp-contract=off, so
    // the projections round each product before its sum whatever flags a program
    // including this header compiles under.
    bool passed_element(const std::string& id, const detail::Pose2d& pose) const;

    /// a runtime-frame point mirrored back into the pack (authored) frame when
    /// the auto is flipped; pass-through otherwise.
    detail::Point2d pack_frame_point(const detail::Point2d& p) const {
        return flip_center_ ? detail::mirror(p, *flip_center_, flip_symmetry_) : p;
    }

    /// the runtime-frame robot translation mirrored back into the pack frame.
    detail::Point2d pack_frame_point(const detail::Pose2d& pose) const {
        return pack_frame_point(detail::Point2d{pose.x_m, pose.y_m});
    }

    static double distance(const detail::Point2d& a, const detail::Point2d& b);

    // the wrap Mirroring uses, the core's wrap_pi arithmetic: an in-range
    // angle comes back unchanged, and a finite one outside takes std::fmod by
    // 2π and one correction.
    static double wrap_pi(double a) {
        if (a >= -std::numbers::pi && a <= std::numbers::pi) {
            return a;
        }
        if (!std::isfinite(a)) {
            return std::numeric_limits<double>::quiet_NaN();
        }
        constexpr double tau = 2.0 * std::numbers::pi;
        const double r = std::fmod(a, tau);
        if (r > std::numbers::pi) {
            return r - tau;
        }
        if (r < -std::numbers::pi) {
            return r + tau;
        }
        return r;
    }

    std::vector<detail::Aim> aims_;
    const GamePack* pack_;
    detail::Point2d seg_start_;
    detail::Point2d seg_end_;
    std::optional<detail::Point2d> flip_center_;
    int flip_symmetry_ = 0;  // pack symmetry code (C5)  // set only on a mirrored (opposite-alliance) run
    double seg_len_m_;
    // how close to the end the robot's projection stands in for an arrival.
    double end_tolerance_m_;
    // the robot's angular-velocity limit; not positive or not finite is none.
    double max_rate_rad_s_;

    // 0 while unarmed, else the arm order; the largest steers.
    std::vector<int> armed_order_;
    std::vector<bool> retired_;
    // this tick's reading of each state condition: -1 unread, 0 or 1.
    std::vector<signed char> holds_;
    int next_order_ = 1;
    std::vector<bool> was_inside_zone_;

    double last_commanded_rad_ = std::numeric_limits<double>::quiet_NaN();
    int last_active_ = -1;
    std::optional<double> last_cap_;
    std::optional<double> handoff_rate_;
    double last_tick_s_ = std::numeric_limits<double>::quiet_NaN();
    // the turn rate (rad/s) of the last limited command.
    double last_rate_rad_s_ = 0.0;
    double rotation_tolerance_rad_ = 0.05235987755982989;
    bool planned_aims_ = false;
    bool fixed_aims_planned_ = true;
    bool following_plan_ = true;
};

}  // namespace detail

} // namespace tempo
