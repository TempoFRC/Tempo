#pragma once

#include <cstdint>
#include <functional>

#include "tempo/GamePack.h"
#include "tempo/TempoConfig.h"

namespace tempo::detail {

/// the core's field bake for one alliance, `tempo_auto_prebake_field`: `pack`'s
/// static plan graph for the clearance radius, the footprint outline as x/y
/// pairs with its plain-circle flag, and the avoid mask. Returns -1 with the
/// error slot set when it fails.
using PrebakeField = std::function<int32_t(void* pack, uint8_t alliance, double robot_radius_m,
                                           const double* footprint_xy, uint32_t footprint_len,
                                           uint8_t footprint_plain_circle, uint64_t avoid_mask)>;

/// bake `pack`'s plan graph for `config` on both alliances, blue then red, so
/// the first route built on it and that route's first plan find the field
/// already indexed. The outline and avoid mask are the ones a route sends: the
/// resolved footprint and the pack's default avoid zones. The core bakes the
/// terrain-crossing variants on a thread of its own. A failure prints
/// `[Tempo] field prebake skipped: <reason>` and bakes nothing more; it never
/// throws, since a route bakes what it needs as its runtime is built.
/// Mirrors Java `Tempo.configure`'s prebake.
void prebake_field(const detail::RobotConfig& config, const GamePack& pack) noexcept;

/// replace the core call `prebake_field` makes; an empty function restores it.
/// Tests only.
void set_prebake_field_for_testing(PrebakeField prebake);

}  // namespace tempo::detail
