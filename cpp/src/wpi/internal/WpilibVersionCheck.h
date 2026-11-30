#pragma once

#include <cstdio>
#include <string>

#include "../../internal/WpilibVersion.h"

// WPILib's WPILibVersion header declares this at global scope on 2026 and on
// the 2027 alphas, with the same signature; it is defined in the wpilibc the
// robot program links, so it reports the version the robot runs.
extern const char* GetWPILibVersion();

namespace tempo::wpi::internal {

/// refuse to run on a WPILib other than the one this archive was compiled
/// against. The first call compares the versions and prints a note or the
/// mismatch on stdout; on a mismatch, every call throws std::runtime_error
/// with the same text.
///
/// The error reaches the Driver Station through WPILib's own RunRobot, which
/// is compiled into the robot program and reports an escaping exception's
/// what() with HAL_SendError. A HAL_SendError call made from this archive
/// would use the signature of the WPILib it was compiled against, and that
/// signature differs between alpha-6 and alpha-7, the case being reported.
///
/// TEMPO_WPILIB_BUILT_VERSION and TEMPO_WPILIB_SUPPORTED come from the Gradle
/// build that packages the archive; a build without them skips the check.
inline void require_wpilib_version() {
#if defined(TEMPO_WPILIB_BUILT_VERSION) && defined(TEMPO_WPILIB_SUPPORTED)
    static detail::WpilibVersionGate gate(
        TEMPO_WPILIB_BUILT_VERSION, detail::parse_wpilib_lines(TEMPO_WPILIB_SUPPORTED),
        [](const std::string& line) {
            std::printf("%s\n", line.c_str());
            std::fflush(stdout);
        });
    gate.require(::GetWPILibVersion());
#endif
}

}  // namespace tempo::wpi::internal
