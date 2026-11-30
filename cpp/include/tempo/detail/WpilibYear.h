#pragma once

// the WPILib season the headers on the include path belong to, as
// TEMPO_WPILIB_YEAR. wpi/commands2/Command.hpp exists only in 2027; without it,
// including desktop builds without WPILib, the season is 2026.
// -DTEMPO_WPILIB_YEAR=2027 overrides detection. No WPILib header is included.

#ifndef TEMPO_WPILIB_YEAR
#  if defined(__has_include)
#    if __has_include(<wpi/commands2/Command.hpp>)
#      define TEMPO_WPILIB_YEAR 2027
#    else
#      define TEMPO_WPILIB_YEAR 2026
#    endif
#  else
#    define TEMPO_WPILIB_YEAR 2026
#  endif
#endif
