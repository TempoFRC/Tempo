#include <gtest/gtest.h>

#include <limits>
#include <optional>

#include "wpi/internal/SegmentFailureWatchdog.h"

namespace {

using tempo::wpi::internal::SegmentFailureWatchdog;

TEST(TempoCommandStallPolicy, StallWithoutTimeoutAdvancesExactlyOnce) {
    SegmentFailureWatchdog watchdog;

    EXPECT_TRUE(watchdog.ShouldFire(
        0, true, std::nullopt, std::numeric_limits<double>::quiet_NaN()));
    EXPECT_FALSE(watchdog.ShouldFire(
        0, true, std::nullopt, std::numeric_limits<double>::quiet_NaN()));
}

TEST(TempoCommandStallPolicy, TimeoutWithoutStallAdvancesExactlyOnce) {
    SegmentFailureWatchdog watchdog;

    EXPECT_FALSE(watchdog.ShouldFire(0, false, 2.0, 1.99));
    EXPECT_TRUE(watchdog.ShouldFire(0, false, 2.0, 2.0));
    EXPECT_FALSE(watchdog.ShouldFire(0, false, 2.0, 3.0));
}

TEST(TempoCommandStallPolicy, NeitherStallNorTimeoutDoesNotAdvance) {
    SegmentFailureWatchdog watchdog;

    EXPECT_FALSE(watchdog.ShouldFire(
        0, false, std::nullopt, std::numeric_limits<double>::quiet_NaN()));
    EXPECT_FALSE(watchdog.ShouldFire(0, false, 5.0, 4.99));
}

TEST(TempoCommandStallPolicy, ArrivalBypassesWatchdogAndSegmentIdentityResets) {
    SegmentFailureWatchdog watchdog;

    // TempoCommand's arrival branch does not poll or update the watchdog. The
    // first subsequent non-arrived tick for the same segment therefore still
    // gets its one failure decision.
    EXPECT_TRUE(watchdog.ShouldFire(
        0, true, std::nullopt, std::numeric_limits<double>::quiet_NaN()));
    EXPECT_FALSE(watchdog.ShouldFire(
        0, true, std::nullopt, std::numeric_limits<double>::quiet_NaN()));

    EXPECT_TRUE(watchdog.ShouldFire(1, false, 0.0, 0.0));
    EXPECT_FALSE(watchdog.ShouldFire(1, false, 0.0, 0.0));
}

} // namespace
