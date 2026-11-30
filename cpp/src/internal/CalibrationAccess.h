#pragma once

// what the WPILib adapter reads of a calibration routine to give it a command.

#include <filesystem>
#include <functional>
#include <memory>
#include <string>

#include "RouteSteps.h"
#include "tempo/TempoCalibration.h"

namespace tempo::detail {

struct CalibrationAccess {
    /// the step that runs `routine`, shared by its starts and every command
    /// made for it.
    static std::shared_ptr<RouteStep> step(const TempoCalibration::Routine& routine);
    /// what two calibration autos under one name share exactly when they run
    /// the same: the routines and options, a wheel position function by
    /// identity.
    static std::string fingerprint(const TempoCalibration::Routine& routine);
};

/// writes a sibling file, forces it to storage and renames it over `file`, so
/// that a write or a power cut leaves either the file saved before or the new
/// one, each whole. A rename that reaches storage ahead of the data it names
/// leaves an empty or cut-short file. The rename itself is durable once its
/// directory is synced, which `sync` does and answers with 0 or an errno; an
/// empty `sync` is the platform's own.
///
/// @return empty where the directory was synced or the platform or the
///     filesystem has no directory sync, else why the sync failed: the file is
///     whole but may not outlast a power loss
/// @throws std::runtime_error or std::filesystem::filesystem_error where the
///     file could not be written
std::string write_replacing(const std::filesystem::path& file, const std::string& text,
                            const std::function<int(const std::filesystem::path&)>& sync = {});

}  // namespace tempo::detail
