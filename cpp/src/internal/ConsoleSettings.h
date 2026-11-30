#pragma once

#include <nlohmann/json.hpp>

namespace tempo::detail {

/// the console settings the core answered it holds after the last
/// TempoLogging::silence or silence_console call; null before one.
nlohmann::json console_core_settings();

}  // namespace tempo::detail
