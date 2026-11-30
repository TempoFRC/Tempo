#pragma once

#include <optional>

namespace tempo::wpi::internal {

/// State-only, occurrence-local decision for a stalled or timed-out segment.
///
/// the helper has no WPILib dependency and lives under cpp/src, so
/// TempoCommand's failure policy is not replaceable from an application.
class SegmentFailureWatchdog final {
public:
    void Reset() noexcept {
        segment_index_ = -1;
        fired_ = false;
    }

    bool ShouldFire(int segment_index, bool stalled,
                    std::optional<double> fail_timeout_s,
                    double elapsed_s) noexcept {
        if (segment_index != segment_index_) {
            segment_index_ = segment_index;
            fired_ = false;
        }

        const bool timed_out = fail_timeout_s && elapsed_s >= *fail_timeout_s;
        if (fired_ || (!stalled && !timed_out)) {
            return false;
        }

        fired_ = true;
        return true;
    }

private:
    int segment_index_ = -1;
    bool fired_ = false;
};

} // namespace tempo::wpi::internal
