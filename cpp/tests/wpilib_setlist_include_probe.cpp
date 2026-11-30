// compiles a Setlist with a WPILib command step and a units wait against one
// season's real WPILib headers, through the header the docs have a team
// include for such a Setlist: tempo/wpi/Setlist.h. The core header
// tempo/Setlist.h stays free of WPILib, so a command step and a units wait come
// from the adapter's header.
//
// It is compiled, never run: CMakeLists.txt adds it as a ctest per season when
// TEMPO_WPILIB_HEADERS_2026 or TEMPO_WPILIB_HEADERS_2027 names a directory of
// that season's unpacked WPILib C++ headers (see docs/contributing/testing.md).
#include <utility>

#include "tempo/wpi/Setlist.h"

void author_setlist() {
    using namespace tempo::wpilib::units::literals;
    tempo::wpilib::commands::CommandPtr score = tempo::wpilib::cmd::None();
    tempo::Setlist shot = tempo::Setlist::named("Probe");
    shot.then(std::move(score)).wait(1.5_s).then(tempo::wpilib::cmd::None());
}
