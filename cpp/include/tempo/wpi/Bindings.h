#pragma once

#include <functional>

#include "tempo/wpi/WpiCompat.h"

/// Marks the commands and sensors the Tempo editor offers by name. Each marker
/// is the type the generated autos need, written where the declaration's type
/// goes:
///
/// ```cpp
/// TEMPO_COMMAND Intake();                                   // a factory
/// TEMPO_SENSOR hasPiece = [this] { return intake.HasPiece(); };
///
/// TEMPO_COMMAND                                             // or on the line above
/// Score();
/// ```
///
/// `TEMPO_COMMAND` is the season's `CommandPtr` (`frc2::` for 2026, `wpi::cmd::`
/// for 2027), so it marks a zero-argument factory the generated autos call once
/// per use for a fresh command. `TEMPO_SENSOR` is `std::function<bool()>`, the
/// condition `Composer::end_when` takes, so it marks a predicate variable that
/// generated paths and autos check. Being the type, a marker cannot sit on a
/// function that returns anything else: `TEMPO_COMMAND void Intake();` does not
/// compile, and neither does a body that returns something other than a command.
/// Above the declaration it is still the type, so the line after it names no
/// second one. The declared name is the name the generated code uses, and the
/// editor's import reads it from the source; declare marked names where the
/// generated autos can see them.
#define TEMPO_COMMAND ::tempo::wpilib::commands::CommandPtr
#define TEMPO_SENSOR ::std::function<bool()>
