#include <concepts>
#include <type_traits>
#include <utility>

#include <tempo/Composer.h>
#include <tempo/Setlist.h>
#include <tempo/TempoConfig.h>
#include <tempo/BumperConfigs.h>
#include <tempo/TerrainConfigs.h>
#include <tempo/TempoLogging.h>
// nothing else in the tree includes the simulation regression helper, so this
// is where it is compiled at all.
#include <tempo/sim/Regression.h>
#include "geometry.h"

template <typename T>
concept DirectlySchedulable = requires(T& value, const T& const_value) {
    { value.schedule() } -> std::same_as<void>;
    { value.cancel() } -> std::same_as<void>;
    { const_value.is_scheduled() } -> std::same_as<bool>;
};

static_assert(DirectlySchedulable<tempo::Composer>);
static_assert(DirectlySchedulable<tempo::Setlist>);

// the logging chain starts at a static item method and continues on the builder.
static_assert(requires {
    tempo::TempoLogging::pose([](const Pose2d&) {})
        .path([](const std::vector<Pose2d>&) {})
        .except({tempo::TempoLogging::Item::Timing})
        .apply();
});

template <typename T>
concept HasBuild = requires(T& value) { value.build(); };

// a config is installed by `Tempo::configure(...)`, never by a method of its own.
template <typename T>
concept HasApply = requires(const T& value) { value.apply(); };

// a config is one chain with no build step. Every call on a named object changes
// it and returns it; a call on a temporary returns the object by value, so a
// chain that starts on a temporary holds no reference into it.
static_assert(!HasBuild<tempo::TempoConfig>);
static_assert(!HasBuild<tempo::BumperConfigs>);
static_assert(!HasBuild<tempo::TerrainConfigs>);
static_assert(!HasApply<tempo::TempoConfig>);
static_assert(std::default_initializable<tempo::TempoConfig>);
static_assert(std::copy_constructible<tempo::TempoConfig>);
static_assert(std::copy_constructible<tempo::BumperConfigs>);
static_assert(requires(tempo::BumperConfigs& value) {
    { value.thickness(0.09) } -> std::same_as<tempo::BumperConfigs&>;
    { value.front_thickness(0.12) } -> std::same_as<tempo::BumperConfigs&>;
    { value.back_thickness(0.09) } -> std::same_as<tempo::BumperConfigs&>;
    { value.left_thickness(0.09) } -> std::same_as<tempo::BumperConfigs&>;
    { value.right_thickness(0.09) } -> std::same_as<tempo::BumperConfigs&>;
    { value.round_corners(0.02) } -> std::same_as<tempo::BumperConfigs&>;
    { value.chamfer_corners(0.02) } -> std::same_as<tempo::BumperConfigs&>;
    { value.round_corner(tempo::Corner::FrontLeft, 0.02) } -> std::same_as<tempo::BumperConfigs&>;
    { value.chamfer_corner(tempo::Corner::FrontLeft, 0.02) } -> std::same_as<tempo::BumperConfigs&>;
    { value.square_corner(tempo::Corner::FrontLeft) } -> std::same_as<tempo::BumperConfigs&>;
    { tempo::BumperConfigs{}.thickness(0.09) } -> std::same_as<tempo::BumperConfigs>;
    { tempo::BumperConfigs{}.round_corner(tempo::Corner::BackLeft, 0.02) }
        -> std::same_as<tempo::BumperConfigs>;
});
static_assert(requires(tempo::TempoConfig& value) {
    { value.with_mass(54) } -> std::same_as<tempo::TempoConfig&>;
    { value.with_obstacle_margin(0.1) } -> std::same_as<tempo::TempoConfig&>;
    { value.with_tolerance(0.05, 0.05) } -> std::same_as<tempo::TempoConfig&>;
    { tempo::TempoConfig{}.with_mass(54) } -> std::same_as<tempo::TempoConfig>;
    { tempo::TempoConfig{}.with_mass(54).with_frame(0.6, 0.6) } -> std::same_as<tempo::TempoConfig>;
});
template <typename T>
concept ChainsOnConst = requires(const T& value) { value.with_mass(54); };
static_assert(!ChainsOnConst<tempo::TempoConfig>);

// the game pack reaches a config through `with_game_pack`, shipped or loaded.
// `GamePack` is move-only, so a named one is given with `std::move`.
template <typename Config, typename Facade, typename Pack>
concept SelectsPackElsewhere = requires(Config& config, Pack pack) {
    config.game_pack(tempo::GamePacks::kRebuilt2026);
} || requires(Config& config, Pack pack) {
    config.game_pack(std::move(pack));
} || requires(Pack pack) {
    Facade::use_game_pack(std::move(pack));
} || requires(const Config& config, Pack pack) {
    Facade::configure(config, std::move(pack));
} || requires(const Config& config, Pack pack, bool (*check)()) {
    Facade::configure(config, std::move(pack), check);
};
static_assert(!SelectsPackElsewhere<tempo::TempoConfig, tempo::Tempo, tempo::GamePack>);
static_assert(requires(tempo::GamePack pack) {
    tempo::Tempo::use_game_pack_for_testing(std::move(pack));
});
static_assert(requires(tempo::TempoConfig& config, tempo::GamePack pack) {
    config.with_game_pack(tempo::GamePacks::kRebuilt2026);
    config.with_game_pack(std::move(pack));
    tempo::TempoConfig{}.with_game_pack(std::move(pack));
});
template <typename Config, typename Pack>
concept CopiesAPack = requires(Config& config, Pack& pack) { config.with_game_pack(pack); };
static_assert(!CopiesAPack<tempo::TempoConfig, tempo::GamePack>);
static_assert(!CopiesAPack<tempo::TempoConfig, const tempo::GamePack>);
static_assert(requires(tempo::TerrainConfigs& value) {
    { tempo::TerrainConfigs{} } -> std::same_as<tempo::TerrainConfigs>;
    { value.default_cap(1.5) } -> std::same_as<tempo::TerrainConfigs&>;
    { value.cap("bump", 2.0) } -> std::same_as<tempo::TerrainConfigs&>;
    { tempo::TerrainConfigs{}.default_cap(1.5).cap("bump", 2.0) } -> std::same_as<tempo::TerrainConfigs>;
});

static_assert(requires(const Pose2d& start, const Translation2d& end) {
    { tempo::detail::assert_path(start, end, tempo::Alliance::Blue, {}) }
        -> std::same_as<tempo::detail::TempoSimulator>;
});

// Tempo's own pose, point and speeds types live in tempo::detail. Qualified
// lookup of tempo::X reaches the probe below only when namespace tempo
// declares no X of its own.
namespace tempo {
namespace public_geometry_probe {
struct Pose2d {};
struct Point2d {};
struct RobotSpeeds {};
}  // namespace public_geometry_probe
using namespace public_geometry_probe;
}  // namespace tempo
static_assert(std::is_same_v<tempo::Pose2d, tempo::public_geometry_probe::Pose2d>,
              "tempo::Pose2d is public again; the public API takes WPILib Pose2d");
static_assert(std::is_same_v<tempo::Point2d, tempo::public_geometry_probe::Point2d>,
              "tempo::Point2d is public again; the public API takes WPILib Translation2d");
static_assert(std::is_same_v<tempo::RobotSpeeds, tempo::public_geometry_probe::RobotSpeeds>,
              "tempo::RobotSpeeds is public again; the public API takes WPILib ChassisSpeeds");

// authoring takes the WPILib shape, and the internal types only through
// tempo::detail::GeometryAccess.
template <class P>
concept StartsAt = requires(const P& pose) { tempo::Composer::start_at(pose); };
static_assert(StartsAt<Pose2d>);
static_assert(!StartsAt<tempo::detail::Pose2d>);
static_assert(requires { tempo::Composer::start_at(1.0, 2.0, 0.5); });

template <class T>
concept DrivesTo = requires(tempo::Composer& route, const T& target) { route.to(target); };
static_assert(DrivesTo<Pose2d>);
static_assert(DrivesTo<Translation2d>);
static_assert(!DrivesTo<tempo::detail::Pose2d>);
static_assert(!DrivesTo<tempo::detail::Point2d>);

template <class T>
concept AimsAt = requires(tempo::Composer& route, const T& point) {
    route.aim_target(point);
    route.aim_target(0.5, point);
    route.aim_target(0.2, 0.8, point, 3.0);
};
static_assert(AimsAt<Translation2d>);
static_assert(AimsAt<Pose2d>);
static_assert(!AimsAt<tempo::detail::Point2d>);

// the other WPILib shapes that carry X() and Y() are not positions on the
// field: a Transform2d is a relative offset (no RelativeTo()), and the 3D
// types carry a Z() the core would drop.
namespace not_field_geometry {
struct Transform2d {
    tempo_test::Meters X() const { return {}; }
    tempo_test::Meters Y() const { return {}; }
    tempo_test::Meters Norm() const { return {}; }
    Rotation2d Rotation() const { return {}; }
    Transform2d Inverse() const { return {}; }
};
struct Translation3d {
    tempo_test::Meters X() const { return {}; }
    tempo_test::Meters Y() const { return {}; }
    tempo_test::Meters Z() const { return {}; }
    tempo_test::Meters Norm() const { return {}; }
    Rotation2d Angle() const { return {}; }
};
struct Pose3d {
    tempo_test::Meters X() const { return {}; }
    tempo_test::Meters Y() const { return {}; }
    tempo_test::Meters Z() const { return {}; }
    Rotation2d Rotation() const { return {}; }
    Pose3d RelativeTo(const Pose3d&) const { return {}; }
};
}  // namespace not_field_geometry
static_assert(tempo::detail::PoseLike<Pose2d>);
static_assert(tempo::detail::TranslationLike<Translation2d>);
static_assert(tempo::detail::RotationLike<Rotation2d>);
static_assert(!tempo::detail::PoseLike<not_field_geometry::Transform2d>);
static_assert(!tempo::detail::TranslationLike<not_field_geometry::Transform2d>);
static_assert(!tempo::detail::TranslationLike<not_field_geometry::Translation3d>);
static_assert(!tempo::detail::PoseLike<not_field_geometry::Pose3d>);
static_assert(!tempo::detail::TranslationLike<Pose2d>);
static_assert(!StartsAt<not_field_geometry::Transform2d>);
static_assert(!DrivesTo<not_field_geometry::Transform2d>);
static_assert(!DrivesTo<not_field_geometry::Translation3d>);
static_assert(!AimsAt<not_field_geometry::Translation3d>);

int main() { return 0; }
