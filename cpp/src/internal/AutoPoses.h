#pragma once

#include <atomic>
#include <cstdint>
#include <optional>
#include "tempo/Alliance.h"
#include "tempo/detail/Geometry.h"

namespace tempo::detail {

// authoring happens on the robot thread; readers also observe edits to nested autos.
inline std::atomic<std::uint64_t> auto_pose_revision{0};

inline void auto_pose_changed() {
    auto_pose_revision.fetch_add(1, std::memory_order_relaxed);
}

struct AutoPoseCache {
    const void* config = nullptr;
    const void* pack = nullptr;
    std::uint64_t generation = 0;
    std::uint64_t revision = 0;
    Alliance alliance = Alliance::Neutral;
    std::optional<Pose2d> start;
    std::optional<Pose2d> end;

    bool matches(const void* config, const void* pack, std::uint64_t generation,
                 std::uint64_t revision, Alliance alliance) const {
        return this->config == config && this->pack == pack && this->generation == generation
            && this->revision == revision && this->alliance == alliance;
    }
};

}  // namespace tempo::detail
