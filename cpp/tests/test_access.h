#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string_view>

#include <tempo/Control.h>
#include <tempo/GamePack.h>
#include <tempo/LimitsConfigs.h>
#include <tempo/Types.h>
#include <tempo/sim/SimRun.h>

namespace tempo {

/// test-only accessor for GamePack's package-internal queries, the C++ analog
/// of Java's same-package test access. Friended by GamePack; production code
/// must go through the Composer / facade paths instead.
struct GamePackTestAccess {
    static uint64_t default_avoid_mask(const GamePack& pack) {
        return pack.default_avoid_mask();
    }
    static uint64_t avoid_zone_mask(const GamePack& pack, std::string_view id) {
        return pack.avoid_zone_mask(id);
    }
    static std::optional<std::array<double, 4>> element_bounds(const GamePack& pack,
                                                               std::string_view id) {
        return pack.element_bounds(id);
    }
};

/// test-only accessor for Control's package-internal follower_kind encoding,
/// same rationale as GamePackTestAccess above. Friended by Control; production
/// code (Replanner/TempoAuto) reads kind_code() directly since they are already
/// friends.
struct ControlTestAccess {
    static Control of_base(Control::Base base, double scalar = 0.0, double track_m = 0.0) {
        return Control(base, Control::Family::Fixed, scalar, track_m, nullptr);
    }
    static uint8_t kind_code(const Control& mode) { return mode.kind_code(); }
};

/// test-only accessor for SimRun's private native-status check, same rationale
/// as GamePackTestAccess above. Friended by SimRun; the status it takes comes
/// from tempo_sim_physics_step, which no public path can make fail.
struct SimRunTestAccess {
    static void require_stepped(uint8_t status) { SimRun::require_stepped(status); }
};

/// test-only accessor for LimitsConfigs's resolution against a drivetrain-derived
/// constraint set, same rationale as GamePackTestAccess above. Friended by
/// LimitsConfigs; production code reaches it by resolving a TempoConfig. Lets a
/// test supply boundary velocities and a steer-rate cap that no hardware model
/// derives.
struct LimitsConfigsTestAccess {
    static TrajectoryConstraints resolve_against(
        const LimitsConfigs& section,
        const std::optional<TrajectoryConstraints>& hardware) {
        return section.resolve_against(hardware, false);
    }
};

} // namespace tempo
