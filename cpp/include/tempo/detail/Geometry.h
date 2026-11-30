#pragma once

// geometry at the public boundary. Robot code passes WPILib geometry: frc::
// on 2026, wpi::math:: on 2027. The core library includes no WPILib header, so
// each public entry point is a template constrained by the shape the two
// seasons share (X() and Y() in meter units, Rotation().Radians() in radian
// units, each with value()) and converts at once to the value types below,
// which are what the core and the C ABI read. Those types are internal: no
// public signature names them.
//
// A conversion reads x, y and every speed component bit for bit, and a heading
// as the radians its Rotation2d reports (tests/fixtures/api/wpilibGeometry.json).

#include <concepts>
#include <functional>
#include <optional>
#include <tuple>
#include <type_traits>
#include <utility>
#include <vector>

namespace tempo {
namespace detail {

/// a field position in meters.
struct Point2d {
    double x_m = 0.0;
    double y_m = 0.0;
    Point2d() = default;
    Point2d(double x, double y) : x_m(x), y_m(y) {}
};

/// a field pose: position in meters, heading in radians.
struct Pose2d {
    double x_m = 0.0;
    double y_m = 0.0;
    double heading_rad = 0.0;
    Pose2d() = default;
    Pose2d(double x, double y, double heading) : x_m(x), y_m(y), heading_rad(heading) {}
    Point2d to_point() const { return {x_m, y_m}; }
};

/// a robot-relative velocity: vx and vy in m/s, omega in rad/s.
struct RobotSpeeds {
    double vx_mps = 0.0;
    double vy_mps = 0.0;
    double omega_rad_ps = 0.0;
};

/// a WPILib Rotation2d: Radians() in a radian unit, with Cos() and Sin().
/// Rotation3d has no Radians().
template <class T>
concept RotationLike = requires(const T& r) {
    { r.Radians().value() } -> std::convertible_to<double>;
    { r.Cos() } -> std::convertible_to<double>;
    { r.Sin() } -> std::convertible_to<double>;
};

/// what Translation2d::Angle() returns: a Rotation2d on 2026 and 2027 alpha-6,
/// a std::optional<Rotation2d> on 2027 alpha-7, empty for the zero vector.
template <class T>
concept AngleLike = RotationLike<T> || requires(const T& angle) {
    { angle.has_value() } -> std::convertible_to<bool>;
    { *angle } -> RotationLike;
};

/// a WPILib Translation2d: X() and Y() in a meter unit, Norm() and Angle(), and
/// neither a rotation nor a Z(), so Transform2d and Translation3d do not match.
template <class T>
concept TranslationLike = requires(const T& t) {
    { t.X().value() } -> std::convertible_to<double>;
    { t.Y().value() } -> std::convertible_to<double>;
    { t.Norm().value() } -> std::convertible_to<double>;
    { t.Angle() } -> AngleLike;
} && !requires(const T& t) { t.Rotation(); } && !requires(const T& t) { t.Z(); };

/// a WPILib Pose2d: X() and Y() in a meter unit, a Rotation2d, and
/// RelativeTo() another pose of its type. Transform2d has no RelativeTo(), and
/// Pose3d has a Z() and a Rotation3d.
template <class T>
concept PoseLike = requires(const T& p) {
    { p.X().value() } -> std::convertible_to<double>;
    { p.Y().value() } -> std::convertible_to<double>;
    { p.Rotation() } -> RotationLike;
    { p.RelativeTo(p) } -> std::same_as<T>;
} && !requires(const T& p) { p.Z(); };

/// WPILib chassis speeds (2026 ChassisSpeeds, 2027 ChassisVelocities): vx, vy
/// and omega members in velocity units.
template <class T>
concept SpeedsLike = requires(const T& s) {
    { s.vx.value() } -> std::convertible_to<double>;
    { s.vy.value() } -> std::convertible_to<double>;
    { s.omega.value() } -> std::convertible_to<double>;
};

/// the value a supplier answers: `T` itself, or the `T` inside a
/// `std::optional<T>`.
template <class R>
struct supplied {
    using type = R;
};
template <class T>
struct supplied<std::optional<T>> {
    using type = T;
};

/// true for an empty std::function or a null function pointer. A lambda is
/// never empty; testing one would take the address of its conversion function.
template <class F>
struct is_std_function : std::false_type {};
template <class R, class... A>
struct is_std_function<std::function<R(A...)>> : std::true_type {};

template <class F>
bool empty_callable(const F& f) {
    if constexpr (is_std_function<F>::value || std::is_pointer_v<F> ||
                  std::is_member_pointer_v<F>) {
        return !static_cast<bool>(f);
    } else {
        return false;
    }
}

/// a function of no arguments answering a WPILib pose, or an optional one.
template <class F>
concept PoseSupplier = std::invocable<F&>
    && PoseLike<typename supplied<std::remove_cvref_t<std::invoke_result_t<F&>>>::type>;

/// a function of no arguments answering a WPILib translation, or an optional one.
template <class F>
concept TranslationSupplier = std::invocable<F&>
    && TranslationLike<typename supplied<std::remove_cvref_t<std::invoke_result_t<F&>>>::type>;

/// `value` as an optional, whether or not it already is one.
template <class R>
auto as_optional(R&& value) {
    using U = std::remove_cvref_t<R>;
    if constexpr (std::is_same_v<U, std::optional<typename supplied<U>::type>>) {
        return U(std::forward<R>(value));
    } else {
        return std::optional<U>(std::forward<R>(value));
    }
}

template <PoseLike P>
Pose2d pose_of(const P& pose) {
    return Pose2d{static_cast<double>(pose.X().value()), static_cast<double>(pose.Y().value()),
                  static_cast<double>(pose.Rotation().Radians().value())};
}

template <TranslationLike T>
Point2d point_of(const T& point) {
    return Point2d{static_cast<double>(point.X().value()),
                   static_cast<double>(point.Y().value())};
}

template <SpeedsLike S>
RobotSpeeds speeds_of(const S& speeds) {
    return RobotSpeeds{static_cast<double>(speeds.vx.value()),
                       static_cast<double>(speeds.vy.value()),
                       static_cast<double>(speeds.omega.value())};
}

/// measured speeds a supplier answered, empty where it answered an empty optional.
template <SpeedsLike S>
std::optional<RobotSpeeds> measured_speeds_of(const S& speeds) {
    return speeds_of(speeds);
}
template <SpeedsLike S>
std::optional<RobotSpeeds> measured_speeds_of(const std::optional<S>& speeds) {
    if (!speeds) return std::nullopt;
    return speeds_of(*speeds);
}

/// a `P` holding `pose`, built through P's own unit types so both seasons'
/// spellings work: P{meters, meters, Rotation2d{radians}}.
template <PoseLike P>
P make_pose(const Pose2d& pose) {
    using Meters = std::remove_cvref_t<decltype(std::declval<const P&>().X())>;
    using Rotation = std::remove_cvref_t<decltype(std::declval<const P&>().Rotation())>;
    using Radians = std::remove_cvref_t<decltype(std::declval<const Rotation&>().Radians())>;
    return P{Meters{pose.x_m}, Meters{pose.y_m}, Rotation{Radians{pose.heading_rad}}};
}

/// a `T` holding `point`, built through T's own unit type.
template <TranslationLike T>
T make_point(const Point2d& point) {
    using Meters = std::remove_cvref_t<decltype(std::declval<const T&>().X())>;
    return T{Meters{point.x_m}, Meters{point.y_m}};
}

/// the supplier `f` as one answering the internal pose; empty when `f` is an
/// empty function, so the authoring call refuses it.
template <PoseSupplier F>
std::function<std::optional<Pose2d>()> pose_supplier(F f) {
    if (empty_callable(f)) return {};
    return [f = std::move(f)]() mutable -> std::optional<Pose2d> {
        auto value = as_optional(f());
        if (!value.has_value()) return std::nullopt;
        return pose_of(*value);
    };
}

/// the supplier `f` as one answering the internal point; empty when `f` is an
/// empty function, so the authoring call refuses it.
template <TranslationSupplier F>
std::function<std::optional<Point2d>()> point_supplier(F f) {
    if (empty_callable(f)) return {};
    return [f = std::move(f)]() mutable -> std::optional<Point2d> {
        auto value = as_optional(f());
        if (!value.has_value()) return std::nullopt;
        return point_of(*value);
    };
}

/// a WPILib pose or translation, or a function answering an optional one.
template <class T>
concept Geometric = PoseLike<T> || TranslationLike<T> || PoseSupplier<T> || TranslationSupplier<T>;

/// an argument list naming WPILib geometry at least once.
template <class... Args>
concept AuthoredGeometry = (Geometric<std::remove_cvref_t<Args>> || ...);

/// the call signature of a function pointer, a function type, or an object
/// with one non-template call operator (a lambda that names its parameter
/// types, or a std::function): `result` and `args`. Generic lambdas have none.
template <class T>
struct member_signature {};
template <class C, class R, class... A>
struct member_signature<R (C::*)(A...)> {
    using result = R;
    using args = std::tuple<A...>;
};
template <class C, class R, class... A>
struct member_signature<R (C::*)(A...) const> : member_signature<R (C::*)(A...)> {};
template <class C, class R, class... A>
struct member_signature<R (C::*)(A...) noexcept> : member_signature<R (C::*)(A...)> {};
template <class C, class R, class... A>
struct member_signature<R (C::*)(A...) const noexcept> : member_signature<R (C::*)(A...)> {};

template <class F>
struct call_signature {};
template <class F>
    requires requires { &F::operator(); }
struct call_signature<F> : member_signature<decltype(&F::operator())> {};
template <class R, class... A>
struct call_signature<R (*)(A...)> {
    using result = R;
    using args = std::tuple<A...>;
};
template <class R, class... A>
struct call_signature<R(A...)> : call_signature<R (*)(A...)> {};

/// the decayed type of the single parameter `F` takes.
template <class F>
using sole_arg_t = std::remove_cvref_t<
    std::tuple_element_t<0, typename call_signature<std::remove_cvref_t<F>>::args>>;

template <class F>
concept OneArgument = requires {
    typename call_signature<std::remove_cvref_t<F>>::args;
} && std::tuple_size_v<typename call_signature<std::remove_cvref_t<F>>::args> == 1;

template <class T>
struct is_pose_vector : std::false_type {};
template <class P, class A>
struct is_pose_vector<std::vector<P, A>> : std::bool_constant<PoseLike<P>> {};

/// a function taking one WPILib pose.
template <class F>
concept PoseConsumer = OneArgument<F> && PoseLike<sole_arg_t<F>>;
/// a function taking a std::vector of WPILib poses.
template <class F>
concept PosesConsumer = OneArgument<F> && is_pose_vector<sole_arg_t<F>>::value;
/// a function taking WPILib chassis speeds.
template <class F>
concept SpeedsConsumer = OneArgument<F> && SpeedsLike<sole_arg_t<F>>;
/// a function from WPILib chassis speeds to the same type.
template <class F>
concept SpeedsFilter = SpeedsConsumer<F> && std::same_as<
    std::remove_cvref_t<std::invoke_result_t<F&, const sole_arg_t<F>&>>, sole_arg_t<F>>;

template <SpeedsLike S>
S make_speeds(const RobotSpeeds& speeds);

template <PoseConsumer F>
std::function<void(const Pose2d&)> pose_consumer(F f) {
    if (empty_callable(f)) return {};
    return [f = std::move(f)](const Pose2d& pose) mutable { f(make_pose<sole_arg_t<F>>(pose)); };
}

template <PosesConsumer F>
std::function<void(const std::vector<Pose2d>&)> poses_consumer(F f) {
    if (empty_callable(f)) return {};
    using P = typename sole_arg_t<F>::value_type;
    return [f = std::move(f)](const std::vector<Pose2d>& poses) mutable {
        sole_arg_t<F> out;
        out.reserve(poses.size());
        for (const Pose2d& pose : poses) out.push_back(make_pose<P>(pose));
        f(out);
    };
}

template <SpeedsConsumer F>
std::function<void(const RobotSpeeds&)> speeds_consumer(F f) {
    if (empty_callable(f)) return {};
    return [f = std::move(f)](const RobotSpeeds& speeds) mutable {
        f(make_speeds<sole_arg_t<F>>(speeds));
    };
}

/// one authoring argument as the core reads it: WPILib geometry and functions
/// answering it become the internal types, and anything else passes through.
template <class T>
decltype(auto) lower(T&& value) {
    using U = std::remove_cvref_t<T>;
    if constexpr (PoseLike<U>) {
        return pose_of(value);
    } else if constexpr (TranslationLike<U>) {
        return point_of(value);
    } else if constexpr (PoseSupplier<U>) {
        return pose_supplier(U(std::forward<T>(value)));
    } else if constexpr (TranslationSupplier<U>) {
        return point_supplier(U(std::forward<T>(value)));
    } else {
        return std::forward<T>(value);
    }
}

/// a `S` holding `speeds`, built through S's own unit types.
template <SpeedsLike S>
S make_speeds(const RobotSpeeds& speeds) {
    S out{};
    out.vx = decltype(out.vx){speeds.vx_mps};
    out.vy = decltype(out.vy){speeds.vy_mps};
    out.omega = decltype(out.omega){speeds.omega_rad_ps};
    return out;
}

/// the one way into the members that carry the internal geometry types.
/// Classes whose pose, point or speeds members are internal befriend it;
/// tempo/wpi/Geometry.h reads them through it as WPILib types, and the core's
/// own code and tests reach them the same way. `GeometryAccess::m(obj, args...)`
/// calls `obj.m(args...)`, or reads the data member `obj.m` when given no
/// arguments.
struct GeometryAccess {
#define TEMPO_DETAIL_GEOMETRY_MEMBER(name)                                        \
    template <class Self>                                                         \
    static constexpr bool is_data_member_##name = requires {                      \
        requires std::is_member_object_pointer_v<                                 \
            decltype(&std::remove_cvref_t<Self>::name)>;                          \
    };                                                                            \
    template <class Self, class... Args>                                          \
    static decltype(auto) name(Self&& self, Args&&... args) {                      \
        if constexpr (sizeof...(Args) == 0 && is_data_member_##name<Self>) {     \
            return (std::forward<Self>(self).name);                                \
        } else {                                                                   \
            return std::forward<Self>(self).name(std::forward<Args>(args)...);    \
        }                                                                          \
    }
    TEMPO_DETAIL_GEOMETRY_MEMBER(tick)
    TEMPO_DETAIL_GEOMETRY_MEMBER(start_pose)
    TEMPO_DETAIL_GEOMETRY_MEMBER(runtime_start_pose)
    TEMPO_DETAIL_GEOMETRY_MEMBER(expected_pose)
    TEMPO_DETAIL_GEOMETRY_MEMBER(planned_path)
    TEMPO_DETAIL_GEOMETRY_MEMBER(planned_poses)
    TEMPO_DETAIL_GEOMETRY_MEMBER(planned_poses_ahead)
    TEMPO_DETAIL_GEOMETRY_MEMBER(current_segment_target)
    TEMPO_DETAIL_GEOMETRY_MEMBER(target_pose)
    TEMPO_DETAIL_GEOMETRY_MEMBER(final_pose)
    TEMPO_DETAIL_GEOMETRY_MEMBER(last_target)
    TEMPO_DETAIL_GEOMETRY_MEMBER(field_center)
    TEMPO_DETAIL_GEOMETRY_MEMBER(vertices)
    TEMPO_DETAIL_GEOMETRY_MEMBER(frame_and_bumpers_m)
    TEMPO_DETAIL_GEOMETRY_MEMBER(target_point)
    TEMPO_DETAIL_GEOMETRY_MEMBER(robot_pose)
    TEMPO_DETAIL_GEOMETRY_MEMBER(setpoint_pose)
    TEMPO_DETAIL_GEOMETRY_MEMBER(suggested)
    TEMPO_DETAIL_GEOMETRY_MEMBER(pose)
    TEMPO_DETAIL_GEOMETRY_MEMBER(poses)
    TEMPO_DETAIL_GEOMETRY_MEMBER(reference_pose)
    TEMPO_DETAIL_GEOMETRY_MEMBER(planned_pose)
    TEMPO_DETAIL_GEOMETRY_MEMBER(path)
    TEMPO_DETAIL_GEOMETRY_MEMBER(target)
    TEMPO_DETAIL_GEOMETRY_MEMBER(speeds)
    TEMPO_DETAIL_GEOMETRY_MEMBER(planned_speeds)
    TEMPO_DETAIL_GEOMETRY_MEMBER(from)
    TEMPO_DETAIL_GEOMETRY_MEMBER(to)
    TEMPO_DETAIL_GEOMETRY_MEMBER(outline)
    TEMPO_DETAIL_GEOMETRY_MEMBER(command)
    TEMPO_DETAIL_GEOMETRY_MEMBER(measured_motion)
    TEMPO_DETAIL_GEOMETRY_MEMBER(legacy_velocity)
    TEMPO_DETAIL_GEOMETRY_MEMBER(achieved_velocity)
    TEMPO_DETAIL_GEOMETRY_MEMBER(field_position)
    TEMPO_DETAIL_GEOMETRY_MEMBER(field_velocity)
    TEMPO_DETAIL_GEOMETRY_MEMBER(robot_velocity)
    TEMPO_DETAIL_GEOMETRY_MEMBER(field_acceleration)
    TEMPO_DETAIL_GEOMETRY_MEMBER(robot_acceleration)
    TEMPO_DETAIL_GEOMETRY_MEMBER(compute)
    TEMPO_DETAIL_GEOMETRY_MEMBER(arrived_by_tolerance)
    TEMPO_DETAIL_GEOMETRY_MEMBER(leg_distance_fraction)
    TEMPO_DETAIL_GEOMETRY_MEMBER(tracking_error_m)
    TEMPO_DETAIL_GEOMETRY_MEMBER(point_in_zone)
    TEMPO_DETAIL_GEOMETRY_MEMBER(point_in_obstacle)
    TEMPO_DETAIL_GEOMETRY_MEMBER(then_filter)
#undef TEMPO_DETAIL_GEOMETRY_MEMBER

    /// `T(args...)` through a constructor only this struct may call.
    template <class T, class... Args>
    static T make(Args&&... args) {
        return T(std::forward<Args>(args)...);
    }
};

}  // namespace detail
}  // namespace tempo
