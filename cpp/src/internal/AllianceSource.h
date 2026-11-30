#pragma once

#include <functional>
#include <optional>

#include "tempo/Alliance.h"
#include "tempo/Facade.h"

namespace tempo::detail {

/// what a `configure` with no `is_red_alliance` reads: the Driver Station once
/// the WPILib layer has installed it in `tempo::wpi::configure(...)`, or
/// nothing, which answers Blue.
void alliance_fallback(std::function<Alliance()> source);
const std::function<Alliance()>& alliance_fallback();

/// answers the alliance in a test with no Driver Station, ahead of the
/// configured `is_red_alliance`. Empty clears it.
void alliance_source_for_testing(std::function<Alliance()> source);
const std::function<Alliance()>& alliance_source_for_testing();

/// the alliance a route plans for now: a test's source, else what the
/// configured `is_red_alliance` answers, else `alliance_fallback()`. A route
/// build on a helper thread reads the `is_red_alliance` it captured.
Alliance live_alliance();

/// the runtime-alliance supplier a mirroring routine resolves its frame
/// against. It reads the alliance when it is called, not when the routine is
/// composed, so the order of robot init does not matter. With nothing to read
/// the answer is Blue, which is what Java's `Alliance.fromDriverStation()`
/// answers when no DriverStation is present: a Blue-authored routine runs
/// unmirrored and a Red-authored one flips.
inline std::function<Alliance()> live_runtime_alliance_supplier() {
    return [] { return live_alliance(); };
}

struct AuthoredAllianceFrame {
    std::optional<Alliance> first_path;
    bool blue = false;
    bool red = false;

    void add_origin(Alliance origin) {
        blue |= origin == Alliance::Blue;
        red |= origin == Alliance::Red;
    }

    void add_path(Alliance origin) {
        if (!first_path) first_path = origin;
        add_origin(origin);
    }

    std::optional<Alliance> fallback() const {
        return blue && red ? first_path : std::nullopt;
    }
};

} // namespace tempo::detail
