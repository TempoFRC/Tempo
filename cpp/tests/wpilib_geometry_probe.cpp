// compiles the public geometry surface against one season's real WPILib
// headers: frc:: on 2026, wpi::math:: on 2027. The core-only test build reads
// WPILib-shaped stand-ins (tests/geometry.h); this translation unit checks that
// the real types satisfy the concepts, that the authoring calls and the
// tempo/wpi/Geometry.h accessors instantiate with them and answer the season's
// own types, and that the other WPILib shapes with X() and Y() are refused.
//
// It is compiled, never run: CMakeLists.txt adds it as a ctest per season when
// TEMPO_WPILIB_HEADERS_2026 or TEMPO_WPILIB_HEADERS_2027 names a directory of
// that season's unpacked WPILib C++ headers (see docs/contributing/testing.md).
#include <optional>
#include <type_traits>
#include <vector>

#include "tempo/Tempo.h"
#include "tempo/wpi/Geometry.h"

#if TEMPO_WPILIB_YEAR >= 2027
#include <wpi/math/geometry/Pose3d.hpp>
#include <wpi/math/geometry/Rotation3d.hpp>
#include <wpi/math/geometry/Translation3d.hpp>
namespace season = ::wpi::math;
namespace season_units = ::wpi::units;
#else
#include <frc/geometry/Pose3d.h>
#include <frc/geometry/Rotation3d.h>
#include <frc/geometry/Translation3d.h>
namespace season = ::frc;
namespace season_units = ::units;
#endif

using Pose = season::Pose2d;
using Translation = season::Translation2d;
using Rotation = season::Rotation2d;
using Speeds = tempo::wpilib::ChassisSpeeds;

static_assert(std::is_same_v<tempo::wpilib::Pose2d, Pose>);
static_assert(std::is_same_v<tempo::wpilib::Translation2d, Translation>);
static_assert(std::is_same_v<tempo::wpilib::Rotation2d, Rotation>);

static_assert(tempo::detail::PoseLike<Pose>);
static_assert(tempo::detail::TranslationLike<Translation>);
static_assert(tempo::detail::RotationLike<Rotation>);
static_assert(tempo::detail::SpeedsLike<Speeds>);

// shapes that carry X() and Y() but are not a field pose or position.
static_assert(!tempo::detail::PoseLike<season::Transform2d>);
static_assert(!tempo::detail::TranslationLike<season::Transform2d>);
static_assert(!tempo::detail::TranslationLike<season::Translation3d>);
static_assert(!tempo::detail::PoseLike<season::Pose3d>);
static_assert(!tempo::detail::TranslationLike<Pose>);
static_assert(!tempo::detail::RotationLike<season::Rotation3d>);

template <class P>
concept StartsAt = requires(const P& pose) { tempo::Composer::start_at(pose); };
template <class T>
concept DrivesTo = requires(tempo::Composer& route, const T& target) { route.to(target); };
template <class T>
concept AimsAt = requires(tempo::Composer& route, const T& point) { route.aim_target(point); };
static_assert(StartsAt<Pose>);
static_assert(!StartsAt<season::Transform2d>);
static_assert(!StartsAt<season::Pose3d>);
static_assert(DrivesTo<Pose> && DrivesTo<Translation>);
static_assert(!DrivesTo<season::Transform2d> && !DrivesTo<season::Translation3d>);
static_assert(AimsAt<Pose> && AimsAt<Translation>);
static_assert(!AimsAt<season::Translation3d>);

template <class Expected, class Actual>
void same(const Actual&) {
    static_assert(std::is_same_v<Expected, Actual>);
}

[[maybe_unused]] void authoring() {
    const Pose start{season_units::meter_t{1.5}, season_units::meter_t{6.5},
                     Rotation{season_units::radian_t{0.5}}};
    const Translation point{season_units::meter_t{2.5}, season_units::meter_t{4.0}};

    auto route = tempo::Composer::start_at(start);
    route.to(point);
    route.to(start);
    route.to(point, tempo::Bias::Toward(0.5, 0.6));
    route.to([] { return std::optional<Pose>{}; });
    route.to([] { return Translation{}; });
    route.aim_target(point);
    route.aim_target(start);
    route.aim_target(0.5, point);
    route.aim_target(0.2, 0.8, point, 3.0);
    route.aim_target([] { return std::optional<Translation>{}; });
    tempo::Composer::start_at(1.5, 6.5, 0.5).to(point);
    tempo::Tempo::composer(start).to(point);
    tempo::Tempo::to(point);
    tempo::Tempo::to(start);

    same<Pose>(tempo::Field::mirror(start));
    same<Translation>(tempo::Field::mirror(point));
    tempo::Region::circle(point, 0.5);
    tempo::Region::square(point, 0.5);
    tempo::RobotFootprint::polygon({point, point, point});
    tempo::Tempo::configure([] { return Pose{}; }, [](const Pose&) {}, [] { return Speeds{}; },
                            [](const Speeds&) {}, tempo::TempoConfig{});
}

[[maybe_unused]] void reads(tempo::TempoAuto& route, tempo::Replanner& replanner,
                            const tempo::SimRun& run, const tempo::ControlContext& ctx) {
    const Pose at{};
    same<Speeds>(tempo::wpi::tick(route, at, 0.0));
    same<Pose>(tempo::wpi::start_pose(route));
    same<std::optional<Pose>>(tempo::wpi::expected_pose(route, 0.0));
    same<std::vector<Pose>>(tempo::wpi::planned_path(route));
    same<std::vector<Pose>>(tempo::wpi::planned_poses(route, 10));
    same<std::optional<Translation>>(tempo::wpi::current_segment_target(route));
    same<Speeds>(tempo::wpi::tick(replanner, at, 0.0));
    same<std::vector<Pose>>(tempo::wpi::planned_poses(replanner));
    same<std::optional<Pose>>(tempo::wpi::target_pose(replanner, 0.0));
    same<Pose>(tempo::wpi::final_pose(run));
    same<std::optional<Translation>>(tempo::wpi::last_target(run));
    same<Pose>(tempo::wpi::robot_pose(ctx));
    same<Pose>(tempo::wpi::setpoint_pose(ctx));
    same<Speeds>(tempo::wpi::suggested(ctx));
    same<Translation>(tempo::wpi::field_center());
}
