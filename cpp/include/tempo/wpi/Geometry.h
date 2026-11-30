#pragma once

// WPILib adapter. The values Tempo answers that carry a pose, a point or
// chassis speeds, read as the season's WPILib types through WpiCompat.h:
// Pose2d, Translation2d and ChassisSpeeds on 2026, their wpi::math
// counterparts (ChassisVelocities for the speeds) on 2027. Authoring calls
// take WPILib geometry directly and need nothing from here. Build it only
// inside a robot project that links wpimath (see cpp/README.md,
// TEMPO_BUILD_WPILIB).
//
// ```cpp
// frc::ChassisSpeeds command = tempo::wpi::tick(route, drive.GetPose(), now_s);
// std::optional<frc::Pose2d> where = tempo::wpi::expected_pose(route, now_s);
// frc::Translation2d hub_side = tempo::wpi::field_center();
// ```

#include <optional>
#include <vector>

#include "tempo/wpi/WpiCompat.h"

#include "tempo/Tempo.h"
#include "tempo/TempoLogging.h"

namespace tempo {
namespace detail {

inline wpilib::Pose2d wpi_pose(const Pose2d& p) {
    return make_pose<wpilib::Pose2d>(p);
}

inline wpilib::Translation2d wpi_point(const Point2d& p) {
    return make_point<wpilib::Translation2d>(p);
}

inline wpilib::ChassisSpeeds wpi_speeds(const RobotSpeeds& s) {
    return make_speeds<wpilib::ChassisSpeeds>(s);
}

template <class T>
std::optional<wpilib::Pose2d> wpi_pose(const std::optional<T>& p) {
    if (!p) return std::nullopt;
    return wpi_pose(*p);
}

template <class T>
std::optional<wpilib::Translation2d> wpi_point(const std::optional<T>& p) {
    if (!p) return std::nullopt;
    return wpi_point(*p);
}

template <class T>
std::optional<wpilib::ChassisSpeeds> wpi_speeds(const std::optional<T>& s) {
    if (!s) return std::nullopt;
    return wpi_speeds(*s);
}

inline std::vector<wpilib::Pose2d> wpi_poses(const std::vector<Pose2d>& in) {
    std::vector<wpilib::Pose2d> out;
    out.reserve(in.size());
    for (const auto& p : in) out.push_back(wpi_pose(p));
    return out;
}

inline std::vector<wpilib::Translation2d> wpi_points(const std::vector<Point2d>& in) {
    std::vector<wpilib::Translation2d> out;
    out.reserve(in.size());
    for (const auto& p : in) out.push_back(wpi_point(p));
    return out;
}

}  // namespace detail
}  // namespace tempo

namespace tempo::wpi {

// the field

/// the mirroring center of the loaded game pack's field.
inline wpilib::Translation2d field_center() {
    return detail::wpi_point(detail::GeometryAccess::field_center(Tempo::pack()));
}

/// the mirroring center of `pack`'s field.
inline wpilib::Translation2d field_center(const GamePack& pack) {
    return detail::wpi_point(detail::GeometryAccess::field_center(pack));
}

// the robot outline

/// the outline the planner reads, robot-frame corners in order.
inline std::vector<wpilib::Translation2d> vertices(const RobotFootprint& footprint) {
    return detail::wpi_points(detail::GeometryAccess::vertices(footprint));
}

/// a crossing's required position, or empty when it names none.
inline std::optional<wpilib::Translation2d> target_point(const Terrain& terrain) {
    return detail::wpi_point(detail::GeometryAccess::target_point(terrain));
}

// a running route

/// the robot-relative command for this tick from the robot at `pose`. A
/// predicate, aim supplier or other robot-code callback that throws propagates
/// to the caller. A pose with a non-finite coordinate is a loop without a
/// pose: the command is zero, the legs hold, and the auto clock, match_time
/// moments and give-up times run.
inline wpilib::ChassisSpeeds tick(TempoAuto& route, const wpilib::Pose2d& pose, double now_s) {
    return detail::wpi_speeds(detail::GeometryAccess::tick(route, detail::pose_of(pose), now_s));
}

/// the authored start pose.
inline wpilib::Pose2d start_pose(const TempoAuto& route) {
    return detail::wpi_pose(detail::GeometryAccess::start_pose(route));
}

/// the start pose in the runtime (actual-alliance) frame, mirrored when flipped.
/// Resolves the flip on its first call, so odometry can be seeded where the
/// robot physically sits.
inline wpilib::Pose2d runtime_start_pose(TempoAuto& route) {
    return detail::wpi_pose(detail::GeometryAccess::runtime_start_pose(route));
}

/// the time-indexed reference pose the follower is tracking, or empty when not
/// driving.
inline std::optional<wpilib::Pose2d> expected_pose(const TempoAuto& route, double now_s) {
    return detail::wpi_pose(detail::GeometryAccess::expected_pose(route, now_s));
}

/// the remaining planned path, sampled densely enough to draw (250 samples).
inline std::vector<wpilib::Pose2d> planned_path(const TempoAuto& route) {
    return detail::wpi_poses(detail::GeometryAccess::planned_path(route));
}

/// the current path sampled at `count` points, clamped to [1, 65,536].
inline std::vector<wpilib::Pose2d> planned_poses(const TempoAuto& route, int count) {
    return detail::wpi_poses(detail::GeometryAccess::planned_poses(route, count));
}

/// every pre-generated upcoming planning unit, concatenated in drive order.
/// Empty when pre-generation is off or nothing is cached.
inline std::vector<wpilib::Pose2d> planned_poses_ahead(const TempoAuto& route,
                                                        int count_per_unit) {
    return detail::wpi_poses(detail::GeometryAccess::planned_poses_ahead(route, count_per_unit));
}

/// the active leg's target in the runtime frame, mirrored when flipped.
inline std::optional<wpilib::Translation2d> current_segment_target(const TempoAuto& route) {
    return detail::wpi_point(detail::GeometryAccess::current_segment_target(route));
}

// a single-leg replanner

/// the robot-relative command for this tick from the robot at `pose`.
inline wpilib::ChassisSpeeds tick(Replanner& replanner, const wpilib::Pose2d& pose,
                                  double now_s) {
    return detail::wpi_speeds(detail::GeometryAccess::tick(replanner, detail::pose_of(pose), now_s));
}

/// the planned path sampled at `count` points, clamped to [2, 65,536].
inline std::vector<wpilib::Pose2d> planned_poses(const Replanner& replanner, int count = 50) {
    return detail::wpi_poses(detail::GeometryAccess::planned_poses(replanner, count));
}

/// the time-indexed reference pose the follower is tracking, or empty when
/// unavailable.
inline std::optional<wpilib::Pose2d> target_pose(const Replanner& replanner, double now_s) {
    return detail::wpi_pose(detail::GeometryAccess::target_pose(replanner, now_s));
}

// a headless simulation

/// where the simulated robot ended.
inline wpilib::Pose2d final_pose(const SimRun& run) {
    return detail::wpi_pose(detail::GeometryAccess::final_pose(run));
}

/// the last driving target the run saw, the route's final destination; empty
/// if the route never reached a driving phase.
inline std::optional<wpilib::Translation2d> last_target(const SimRun& run) {
    return detail::wpi_point(detail::GeometryAccess::last_target(run));
}

/// the reported pose of one recorded tick.
inline wpilib::Pose2d pose(const SimRun::Frame& frame) {
    return detail::wpi_pose(detail::GeometryAccess::pose(frame));
}

/// the command of one recorded tick.
inline wpilib::ChassisSpeeds command(const SimRun::Frame& frame) {
    return detail::wpi_speeds(detail::GeometryAccess::command(frame));
}

// a custom controller's tick

/// the measured pose.
inline wpilib::Pose2d robot_pose(const ControlContext& ctx) {
    return detail::wpi_pose(detail::GeometryAccess::robot_pose(ctx));
}

/// the pose the plan expects the robot at now.
inline wpilib::Pose2d setpoint_pose(const ControlContext& ctx) {
    return detail::wpi_pose(detail::GeometryAccess::setpoint_pose(ctx));
}

/// the command Tempo's own follower would send this tick.
inline wpilib::ChassisSpeeds suggested(const ControlContext& ctx) {
    return detail::wpi_speeds(detail::GeometryAccess::suggested(ctx));
}

// logged events

/// where the robot stood as a connecting drive began.
inline wpilib::Pose2d from(const TempoConnect& event) {
    return detail::wpi_pose(detail::GeometryAccess::from(event));
}

/// the start of the route the connecting drive reaches.
inline wpilib::Pose2d to(const TempoConnect& event) {
    return detail::wpi_pose(detail::GeometryAccess::to(event));
}

/// where the robot was as the leg gave up, or empty when no pose was known.
inline std::optional<wpilib::Pose2d> pose(const TempoGiveUp& event) {
    return detail::wpi_pose(detail::GeometryAccess::pose(event));
}

/// a zone's corners in order, in the field frame; a circle is drawn with 24.
inline std::vector<wpilib::Translation2d> outline(const TempoZone& zone) {
    return detail::wpi_points(detail::GeometryAccess::outline(zone));
}

}  // namespace tempo::wpi
