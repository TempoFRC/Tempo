#pragma once

#include <atomic>

// whether Tempo's console lines print. TempoLogging::silence_console sets it,
// and the core drops its own lines by the same setting; errors that end a
// route or the auto, and the start-up refusal of WpilibVersionCheck.h, print
// regardless.
namespace tempo::detail {

inline std::atomic<bool>& console_quiet_flag() {
    static std::atomic<bool> quiet{false};
    return quiet;
}

/// whether every console line but a fatal one is dropped.
inline bool console_quiet() {
    return console_quiet_flag().load(std::memory_order_relaxed);
}

}  // namespace tempo::detail
