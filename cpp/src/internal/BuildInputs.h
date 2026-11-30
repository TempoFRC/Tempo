#pragma once

#include <cstdint>
#include <functional>
#include <memory>

#include "tempo/Facade.h"

namespace tempo::detail {

/// what a route build on a helper thread reads of Tempo's configuration: the
/// config, the alliance check and the game pack Tempo had as the loop started
/// the build. The config and check are copies and the pack is owned, so a
/// `configure` on the loop while the build runs neither changes the first two
/// nor frees the third, and the pack's lazily read field center and symmetry
/// are resolved as it is captured, so the build only reads them. All are empty
/// where Tempo was not configured.
struct BuildInputs {
    std::shared_ptr<const detail::RobotConfig> config;
    // empty where `configure` was given none.
    std::function<bool()> is_red_alliance;
    std::shared_ptr<GamePack> pack;
    // the generation of `config` (`config_generation`).
    std::uint64_t generation = 0;
};

/// for the life of a scope, `Tempo::config()`, `Tempo::pack()` and
/// `Tempo::is_ready()` answer `inputs` on this thread. A route build runs in
/// one on its helper thread, so everything it reads of Tempo, serializing the
/// route, resolving the frame and building the native runtime, is what the
/// loop captured. Scopes nest.
class BuildScope {
public:
    explicit BuildScope(std::shared_ptr<const BuildInputs> inputs);
    ~BuildScope();
    BuildScope(const BuildScope&) = delete;
    BuildScope& operator=(const BuildScope&) = delete;

private:
    std::shared_ptr<const BuildInputs> inputs_;
    const BuildInputs* outer_;
};

/// the inputs of the build running on this thread, or nullptr outside one.
const BuildInputs* active_build_inputs();

/// a number that changes each time the active config is replaced, by a
/// configure, a live rebuild or a reset; inside a `BuildScope`, the number of
/// the config the build captured. Two runtimes built under one number were
/// serialized from the same config.
std::uint64_t config_generation();

/// the active config was replaced.
void note_config_changed();

/// Tempo was configured: registered autos build ahead and the robot loop's
/// priority is checked once (`Tempo::configure`, both overloads).
void configured();

}  // namespace tempo::detail
