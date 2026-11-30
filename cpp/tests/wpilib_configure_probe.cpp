// compiles every form of `tempo::wpi::configure` against one season's real
// WPILib headers. A braced list cannot convert to the alliance check, so `{}`
// and `{this}` right after the config are the requirements; the check is a
// function, function pointer, lambda or `std::function`, with or without
// requirements after it.
//
// It is compiled, never run: CMakeLists.txt adds it as a ctest per season when
// TEMPO_WPILIB_HEADERS_2026 or TEMPO_WPILIB_HEADERS_2027 names a directory of
// that season's unpacked WPILib C++ headers (see docs/contributing/testing.md).
#include <functional>
#include <optional>
#include <span>
#include <type_traits>
#include <vector>

#include "tempo/wpi/Setlist.h"

namespace {

namespace wpilib = tempo::wpilib;
using Check = tempo::detail::AllianceCheck;
using Requirements = wpilib::commands::Requirements;
using Subsystem = wpilib::commands::Subsystem;

bool is_red() { return true; }

class Drive : public Subsystem {
public:
    bool operator()() const { return true; }

    void configure_all(const tempo::TempoConfig& config) {
        const auto pose = [] { return wpilib::Pose2d{}; };
        const auto reset = [](const wpilib::Pose2d&) {};
        const auto speeds = [] { return std::optional<wpilib::ChassisSpeeds>{}; };
        const auto drive = [](const wpilib::ChassisSpeeds&) {};

        tempo::wpi::configure(pose, reset, speeds, drive, config);
        tempo::wpi::configure(pose, reset, speeds, drive, config, {});
        tempo::wpi::configure(pose, reset, speeds, drive, config, {this});
        tempo::wpi::configure(pose, reset, speeds, drive, config, {this, this});
        const Requirements requirements{this};
        tempo::wpi::configure(pose, reset, speeds, drive, config, requirements);
        std::vector<Subsystem*> subsystems{this};
        tempo::wpi::configure(pose, reset, speeds, drive, config,
                              std::span<Subsystem* const>(subsystems));

        tempo::wpi::configure(pose, reset, speeds, drive, config, is_red);
        tempo::wpi::configure(pose, reset, speeds, drive, config, is_red, {});
        tempo::wpi::configure(pose, reset, speeds, drive, config, is_red, {this});
        tempo::wpi::configure(pose, reset, speeds, drive, config, &is_red, {this});
        tempo::wpi::configure(pose, reset, speeds, drive, config, [] { return true; });
        tempo::wpi::configure(pose, reset, speeds, drive, config, [this] { return is_on_red(); },
                              {this});
        std::function<bool()> function = is_red;
        tempo::wpi::configure(pose, reset, speeds, drive, config, function);
        tempo::wpi::configure(pose, reset, speeds, drive, config, function, {this});
        tempo::wpi::configure(pose, reset, speeds, drive, config, function, requirements);
    }

private:
    bool is_on_red() const { return true; }
};

// a callable subsystem is the check only when passed as an object; its
// pointer is never one.
static_assert(!std::is_constructible_v<Check, Drive*>);
static_assert(!std::is_constructible_v<Check, Subsystem*>);
static_assert(!std::is_constructible_v<Check, Requirements>);
static_assert(!std::is_constructible_v<Check, const Requirements&>);
static_assert(!std::is_default_constructible_v<Check>);

}  // namespace
