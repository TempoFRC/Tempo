#pragma once

// what an auto is made of, as a string two autos under one name are compared
// by: equal strings are the same auto authored twice. The strings are this
// binding's own and are never compared with another language's.

#include <optional>
#include <string>

#include "tempo/Auto.h"

namespace tempo::detail {

/// the content of `routine`, freezing it when it has not been. A Composer is
/// its route as the core receives it and each hook's kind, leg and key; a
/// Setlist its frozen step tree, each drive with its run's commands, waits and
/// branch checks. Empty for an auto Tempo did not build, which then matches
/// nothing, and before `Tempo::configure(...)`, when a route has no core form.
std::optional<std::string> auto_fingerprint(Auto& routine);

/// whether `routine` is a Setlist or a Composer that has frozen.
bool auto_frozen(const Auto& routine);

}  // namespace tempo::detail
