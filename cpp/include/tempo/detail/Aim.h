#pragma once

#include <cmath>
#include <functional>
#include <optional>
#include <stdexcept>
#include <utility>

#include "../Condition.h"
#include "CoreMath.h"
#include "../Mirroring.h"
#include "../Types.h"

namespace tempo {

class TempoAuto;

namespace detail {

/// one rotation rule on a leg: its target, when it arms, when its window ends,
/// and its turn rate cap. Robot code writes these through
/// `Composer::rotation_target(...)` and `Composer::aim_target(...)`; the
/// Composer lowers them to this carrier.
///
/// A `Kind::Heading` aim with no `condition()` is static: it bakes into the
/// segment's deterministic heading profile and costs nothing at run time.
/// Everything else resolves per tick against the live robot pose and feeds the
/// follower's heading-override channel.
///
/// Angles are plain radians and suppliers are `std::function`s. Immutable;
/// every modifier returns a new `Aim`.
class Aim {
public:
    enum class Kind {
        Heading,          ///< a fixed field-frame angle
        SuppliedHeading,  ///< a dynamically-supplied angle
        TowardPoint,      ///< point at a fixed field point
        TowardPose,       ///< point at a fixed pose's translation
        TowardSupplier    ///< point at a dynamically-supplied point
    };

    // targets

    /// a fixed field-frame heading in radians.
    static Aim heading(double angle_rad) {
        Aim a;
        a.kind_ = Kind::Heading;
        a.angle_rad_ = angle_rad;
        return a;
    }

    /// a heading in radians supplied fresh each tick. The supplier may return
    /// `std::nullopt` to fall back to the baked heading for that tick.
    static Aim heading(std::function<std::optional<double>()> angle_supplier) {
        Aim a;
        a.kind_ = Kind::SuppliedHeading;
        a.angle_supplier_ = std::move(angle_supplier);
        return a;
    }

    /// Point at a fixed field point.
    static Aim toward(const detail::Point2d& point) {
        Aim a;
        a.kind_ = Kind::TowardPoint;
        a.point_ = point;
        return a;
    }

    /// Point at a fixed pose's translation.
    static Aim toward(const detail::Pose2d& pose) {
        Aim a;
        a.kind_ = Kind::TowardPose;
        a.pose_ = pose;
        return a;
    }

    /// Point at a field point supplied fresh each tick.
    static Aim toward(std::function<std::optional<detail::Point2d>()> point_supplier) {
        Aim a;
        a.kind_ = Kind::TowardSupplier;
        a.point_supplier_ = std::move(point_supplier);
        return a;
    }

    // modifiers

    /// place a fixed-heading keyframe at this fraction of the distance along the
    /// planned path (0 leaving the previous waypoint, 1 arriving). The profile
    /// turns toward the requested angle to reach it there. Point and supplier
    /// aims activate once the robot has covered this fraction of the path.
    /// Clears any condition set by when().
    Aim from(double fraction) const {
        if (!std::isfinite(fraction) || fraction < 0.0 || fraction > 1.0) {
            throw std::invalid_argument("fraction must be in [0, 1]");
        }
        Aim a = *this;
        a.at_fraction_ = fraction;
        a.condition_.reset();
        return a;
    }

    /// end this aim's window at `fraction` of the distance along the planned
    /// path. Once the robot covers it the aim retires for the rest of the leg,
    /// and the heading returns to the most recently armed aim still inside its
    /// window, else the baked profile. Only an aim armed by `from(...)` has a
    /// window; `fraction` is after its start and at most 1.
    Aim until(double fraction) const {
        if (!at_fraction_ || !std::isfinite(fraction) || fraction <= *at_fraction_
                || fraction > 1.0) {
            throw std::invalid_argument("a window ends after it starts and at most at 1");
        }
        Aim a = *this;
        a.until_fraction_ = fraction;
        return a;
    }

    /// arm this aim on `condition`. A state condition (`inside`, `when`) steers
    /// only while it holds and arms again when it holds again; an edge
    /// condition (`entered`, `exited`, `passed`) arms at the event and stays
    /// armed for the segment.
    Aim when(const Condition& condition) const {
        Aim a = *this;
        a.at_fraction_.reset();
        a.until_fraction_.reset();
        a.condition_ = condition;
        return a;
    }

    /// cap the heading reference's angular speed. A static keyframe can be
    /// reached late when the cap prevents reaching its angle at the requested
    /// fraction. A reactive aim takes its resolved heading on first activation;
    /// the cap applies to subsequent reference changes while that aim is active.
    Aim turning_at(double rate_rad_s) const {
        if (!std::isfinite(rate_rad_s) || rate_rad_s <= 0.0) {
            throw std::invalid_argument("turn rate must be positive");
        }
        Aim a = *this;
        a.turn_rate_rad_s_ = rate_rad_s;
        return a;
    }

    // queries

    Kind kind() const { return kind_; }

    /// True when this is a fixed angle not gated on a `Condition`, the only
    /// case that bakes into the deterministic heading profile.
    bool is_static() const { return kind_ == Kind::Heading && !condition_.has_value(); }

    /// the fixed heading in radians. Throws unless this is a `Kind::Heading` aim.
    double heading_rad() const {
        if (kind_ != Kind::Heading) {
            throw std::logic_error("heading_rad() is only valid for a fixed-heading Aim");
        }
        return angle_rad_;
    }

    /// false only for a live target built from an empty `std::function`.
    bool has_target() const {
        switch (kind_) {
            case Kind::SuppliedHeading: return static_cast<bool>(angle_supplier_);
            case Kind::TowardSupplier: return static_cast<bool>(point_supplier_);
            default: return true;
        }
    }

    const std::optional<detail::Point2d>& point() const { return point_; }
    const std::optional<detail::Pose2d>& pose() const { return pose_; }
    const std::optional<double>& at_fraction() const { return at_fraction_; }
    /// where the window ends, or empty for an aim that holds to the leg's end.
    const std::optional<double>& until_fraction() const { return until_fraction_; }
    const std::optional<Condition>& condition() const { return condition_; }
    const std::optional<double>& turn_rate_rad_s() const { return turn_rate_rad_s_; }

    /// the commanded field-frame heading (radians) this aim implies for
    /// `robot_pose`, resolved this tick. `std::nullopt` only when a supplier
    /// yields no value, which tells the caller to fall back to the baked profile.
    std::optional<double> resolve_heading_rad(const detail::Pose2d& robot_pose) const {
        switch (kind_) {
            case Kind::Heading:
                return angle_rad_;
            case Kind::SuppliedHeading:
                return angle_supplier_ ? angle_supplier_() : std::nullopt;
            case Kind::TowardPoint:
                return aim_at(point_->x_m, point_->y_m, robot_pose);
            case Kind::TowardPose:
                return aim_at(pose_->x_m, pose_->y_m, robot_pose);
            case Kind::TowardSupplier: {
                if (!point_supplier_) return std::nullopt;
                std::optional<detail::Point2d> p = point_supplier_();
                return p ? std::optional<double>(aim_at(p->x_m, p->y_m, robot_pose))
                         : std::nullopt;
            }
        }
        return std::nullopt;
    }

    /// the heading a fixed target implies when standing at `from_point`, how a
    /// `toward(...)` aim bakes for a drive whose end position is known ahead of
    /// time (the simulator). `std::nullopt` for supplier-backed aims.
    std::optional<double> baked_heading_rad(const detail::Point2d& from_point) const {
        switch (kind_) {
            case Kind::Heading:
                return angle_rad_;
            case Kind::TowardPoint:
                return core_atan2(point_->y_m - from_point.y_m, point_->x_m - from_point.x_m);
            case Kind::TowardPose:
                return core_atan2(pose_->y_m - from_point.y_m, pose_->x_m - from_point.x_m);
            default:
                return std::nullopt;
        }
    }

    /// this aim armed from the start of the segment when it carries no
    /// activation of its own.
    Aim armed_by_default() const {
        if (!at_fraction_.has_value() && !condition_.has_value()) return from(0.0);
        return *this;
    }

    /// Alliance-mirror this aim about `center`. Fixed angles and fixed
    /// points/poses flip; supplier-backed aims are returned as-is, since a
    /// supplier computes its value live and owns the alliance question.
    Aim flipped(const detail::Point2d& center, int symmetry = 0) const {
        Aim a = *this;
        switch (kind_) {
            case Kind::Heading:
                a.angle_rad_ = Mirroring::flip_heading(angle_rad_, symmetry);
                return a;
            case Kind::TowardPoint:
                a.point_ = detail::mirror(*point_, center, symmetry);
                return a;
            case Kind::TowardPose:
                a.pose_ = detail::mirror(*pose_, center, symmetry);
                return a;
            case Kind::SuppliedHeading:
            case Kind::TowardSupplier:
            default:
                return *this;
        }
    }

private:
    static double aim_at(double tx, double ty, const detail::Pose2d& robot_pose) {
        return core_atan2(ty - robot_pose.y_m, tx - robot_pose.x_m);
    }

    Kind kind_ = Kind::Heading;
    double angle_rad_ = 0.0;
    std::optional<detail::Point2d> point_;
    std::optional<detail::Pose2d> pose_;
    std::function<std::optional<detail::Point2d>()> point_supplier_;
    std::function<std::optional<double>()> angle_supplier_;

    // the core-sequencer shell feeds supplier values into tempo_auto_tick's
    // per-aim slots each tick (the suppliers themselves never cross).
    friend class ::tempo::TempoAuto;

    // Activation: at most one of these is set. Neither = whole segment.
    std::optional<double> at_fraction_;
    std::optional<Condition> condition_;
    // the window end; set only alongside at_fraction_.
    std::optional<double> until_fraction_;

    std::optional<double> turn_rate_rad_s_;
};

} // namespace detail
} // namespace tempo
