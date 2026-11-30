#pragma once

// Probe filesystem capabilities at run time so the hardened-persistence suites
// can skip tests that require capabilities the platform does not provide.
//
// Creating a symbolic link on Windows requires Developer Mode or an elevated
// process; without it std::filesystem::create_symlink throws, so a test that
// builds a symlink-escape attack cannot construct its fixture there. The
// non-symlink cases exercise the library's containment checks independently.

#include <gtest/gtest.h>

#include <filesystem>
#include <system_error>

namespace tempo::testing {

/// True when this process may create symbolic links.
inline bool symlinks_available() {
    std::error_code error;
    const std::filesystem::path directory =
        std::filesystem::temp_directory_path(error) / "tempo-symlink-probe";
    if (error) return false;
    std::filesystem::remove_all(directory, error);
    std::filesystem::create_directories(directory, error);
    if (error) return false;
    const std::filesystem::path target = directory / "target";
    const std::filesystem::path link = directory / "link";
    std::filesystem::create_directories(target, error);
    if (error) return false;
    std::filesystem::create_directory_symlink(target, link, error);
    const bool supported = !error;
    std::error_code cleanup;
    std::filesystem::remove_all(directory, cleanup);
    return supported;
}

} // namespace tempo::testing

/// skip the current test when symlink creation is unavailable.
#define TEMPO_REQUIRE_SYMLINKS()                                                  \
    do {                                                                          \
        if (!::tempo::testing::symlinks_available()) {                            \
            GTEST_SKIP() << "creating symlinks is not permitted on this "         \
                            "platform/account (Windows needs Developer Mode "     \
                            "or elevation)";                                      \
        }                                                                         \
    } while (false)
