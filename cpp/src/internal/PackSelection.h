#pragma once

#include <functional>
#include <string>

#include "tempo/GamePack.h"

namespace tempo::detail {
/// the pack in `deploy/tempo`, else the bundled default. `game.toml` is the
/// pack whenever it is there: a deploy that does not delete old files leaves
/// earlier packs on the robot beside it, so the others are named to `warn`
/// and ignored. A lone pack under another name loads with a warning. Several
/// packs with no `game.toml` among them give no way to choose and are
/// refused. An empty `warn` prints each warning once per process.
GamePack load_active_pack(const std::filesystem::path& deploy,
                          const std::function<void(const std::string&)>& warn = {});
}  // namespace tempo::detail
