#pragma once

// standard error as a test reads it. Tempo prints most of its lines from its
// console thread (internal/ConsoleLines.h), so a capture begins once the lines
// handed over before it have printed and ends once its own have.

#include <gtest/gtest.h>

#include <string>

#include "internal/ConsoleLines.h"

namespace tempo::testing {

inline void capture_stderr() {
    ::tempo::detail::console_flush();
    ::testing::internal::CaptureStderr();
}

inline std::string captured_stderr() {
    ::tempo::detail::console_flush();
    return ::testing::internal::GetCapturedStderr();
}

}  // namespace tempo::testing
