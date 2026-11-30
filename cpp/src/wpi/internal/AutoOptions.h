#pragma once

// the commands `TempoAutos::populate` lists on a chooser robot code owns. Each
// belongs to one chooser and one name, and finds the auto registered under that
// name when it runs, so the chooser's value stays the same as the auto moves. Tempo owns them for the
// life of the program. Defined beside the cached roots they run.

#include <string>

#include "tempo/wpi/WpiCompat.h"

#include "tempo/Auto.h"

namespace tempo::detail {
class RootRunCore;
}

namespace tempo::wpi::internal {

/// `chooser`'s option command for the auto registered under `name`, made on
/// first use.
wpilib::commands::Command* auto_option(const void* chooser, const std::string& name);

/// the auto `command` is the option of, or nullptr for any other command and
/// for an option whose auto is gone.
tempo::Auto* auto_of_option(const wpilib::commands::Command* command);

/// the core root `command`, an option, drives or would drive next; nullptr for
/// any other command: a test seam.
detail::RootRunCore* auto_option_root_for_testing(wpilib::commands::Command* command);

}  // namespace tempo::wpi::internal
