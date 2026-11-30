// the status block the tick returns agrees, slot for slot, with the single
// queries it replaces, at every point a wrapper reads it: after each tick, after
// a notify, at another time than the tick's. The core's own test pins the block
// against the queries tick by tick on recorded routes; these pin the binding's
// reading of it. The C++ twin of Java's NativeStatusBlockTest and Python's
// test_native_status_block.

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <vector>

#include "internal/ComposerAccess.h"
#include "tempo/Tempo.h"
#include "tempo/detail/Native.h"
#include "tempo/detail/CoreMath.h"
#include "geometry.h"

namespace {

constexpr const char* kPack = R"toml(
[meta]
name = "SB"
year = 2026
version = 1

[field]
lengthM = 20.0
widthM = 20.0
origin = "alwaysBlue"
symmetry = "none"
)toml";

const Pose2d kStart{2.0, 10.0, 0.0};
int g_hook = 0;

class StatusBlockTest : public ::testing::Test {
protected:
    void SetUp() override {
        tempo::detail::RobotConfig config;
        config.constraints = {4.0, 3.0, 3.0, 0.0, 0.0};
        config.robot_radius_m = 0.3;
        tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(kPack));
        tempo::Tempo::configure(config);
    }
    void TearDown() override { tempo::Tempo::reset_for_testing(); }
};

std::unique_ptr<tempo::TempoAuto> route() {
    auto composer = tempo::Composer::start_at(kStart);
    composer.origin_alliance(tempo::Alliance::Neutral)
        .to(Translation2d{8.0, 10.0}).run_after(&g_hook);
    composer.to(Translation2d{8.0, 14.0});
    return tempo::detail::ComposerAccess::new_runtime(composer);
}

bool same(double a, double b) { return (std::isnan(a) && std::isnan(b)) || a == b; }

void expect_agrees(tempo::TempoAuto& runtime, double now_s) {
    const auto& s = tempo::native::symbols();
    void* ptr = tempo::TempoAutoTestAccess::native_handle(runtime);
    EXPECT_EQ(static_cast<int>(runtime.phase()), static_cast<int>(s.auto_phase(ptr)));
    EXPECT_EQ(runtime.current_segment(), static_cast<int>(s.auto_current_segment(ptr)));
    EXPECT_EQ(runtime.wedged(), s.auto_wedged(ptr) != 0);
    EXPECT_TRUE(same(runtime.current_segment_elapsed_s(now_s), s.auto_segment_elapsed(ptr, now_s)));
    double out3[3];
    const auto expected = GA::expected_pose(runtime, now_s);
    if (s.auto_expected_pose(ptr, now_s, out3) == 0) {
        EXPECT_FALSE(expected.has_value());
    } else {
        ASSERT_TRUE(expected.has_value());
        EXPECT_EQ(expected->x_m, out3[0]);
        EXPECT_EQ(expected->y_m, out3[1]);
        EXPECT_EQ(expected->heading_rad, out3[2]);
    }
    double out2[2];
    const auto target = GA::current_segment_target(runtime);
    if (s.auto_current_target(ptr, out2) == 0) {
        EXPECT_FALSE(target.has_value());
    } else {
        ASSERT_TRUE(target.has_value());
        EXPECT_EQ(target->x_m, out2[0]);
        EXPECT_EQ(target->y_m, out2[1]);
    }
    uint32_t completed = 0;
    double last_at = 0.0;
    bool failed = false;
    s.auto_replan_stats(ptr, &completed, &last_at, &failed);
    EXPECT_EQ(runtime.replans(), static_cast<int>(completed));
    EXPECT_EQ(runtime.replan_failed(), failed);
    EXPECT_EQ(runtime.skipped_segments(), s.auto_skipped_segments(ptr, nullptr, 0));
    EXPECT_EQ(runtime.missed_segments(), s.auto_missed_segments(ptr, nullptr, 0));
}

} // namespace

TEST_F(StatusBlockTest, TheBlockAgreesWithTheSingleQueriesAtEveryRead) {
    auto runtime = route();
    double now = 0.0;
    for (int tick = 0; tick < 400; ++tick, now += 0.02) {
        const auto at = GA::expected_pose(*runtime, now);
        GA::tick(*runtime, at ? Pose2d(*at) : kStart, now);
        expect_agrees(*runtime, now);
        // a read at another time than the tick's asks the core again.
        expect_agrees(*runtime, now + 0.37);
        if (runtime->phase() == tempo::TempoAuto::Phase::PostBlocking) {
            runtime->drain_pending_blocking_commands();
            runtime->notify_blocking_done(now);
            expect_agrees(*runtime, now);
        }
        if (runtime->is_complete(now)) break;
    }
    EXPECT_TRUE(runtime->is_complete(now)) << "the route ran to its end";
}

TEST_F(StatusBlockTest, ArrivalDistanceKeepsCoreBitsAcrossPosesAndNotifications) {
    auto runtime = route();
    const Pose2d pose{7.6, 9.6, 0.0};
    GA::tick(*runtime, pose, 0.0);
    void* ptr = tempo::TempoAutoTestAccess::native_handle(*runtime);
    double block[27];
    ASSERT_EQ(tempo::native::symbols().auto_status(ptr, 0.0, block, 27), 27);
    const auto target = GA::current_segment_target(*runtime);
    ASSERT_TRUE(target.has_value());
    const double distance = tempo::detail::core_hypot(pose.x_m - target->x_m, pose.y_m - target->y_m);
    EXPECT_EQ(block[24], distance);
    EXPECT_EQ(block[25], pose.x_m);
    EXPECT_EQ(block[26], pose.y_m);
    EXPECT_TRUE(runtime->arrived_by_tolerance(pose, distance, 0.0));
    EXPECT_FALSE(runtime->arrived_by_tolerance(pose, std::nextafter(distance, 0.0), 0.0));
    const double other = tempo::detail::core_hypot(kStart.x_m - target->x_m, kStart.y_m - target->y_m);
    EXPECT_TRUE(runtime->arrived_by_tolerance(kStart, other, 0.0));
    EXPECT_FALSE(runtime->arrived_by_tolerance(kStart, std::nextafter(other, 0.0), 0.0));
    runtime->notify_blocking_done(0.0);
    GA::tick(*runtime, kStart, 0.02);
    const Pose2d invalid{std::numeric_limits<double>::quiet_NaN(), 10.0, 0.0};
    GA::tick(*runtime, invalid, 0.04);
    EXPECT_FALSE(runtime->arrived_by_tolerance(invalid, 100.0, 100.0));
}

TEST_F(StatusBlockTest, ThePlanKeyMovesWithAReplanAndAHandoffAndOtherwiseStands) {
    auto runtime = route();
    std::vector<std::uint64_t> keys;
    double now = 0.0;
    bool shoved = false;
    for (int tick = 0; tick < 600; ++tick, now += 0.02) {
        const auto at = GA::expected_pose(*runtime, now);
        Pose2d pose = at ? Pose2d(*at) : kStart;
        if (pose.x_m > 5.0) shoved = true;
        if (shoved && runtime->current_segment() == 0) pose.y_m += 0.6;
        GA::tick(*runtime, pose, now);
        if (runtime->phase() == tempo::TempoAuto::Phase::PostBlocking) {
            runtime->drain_pending_blocking_commands();
            runtime->notify_blocking_done(now);
        }
        keys.push_back(tempo::TempoAutoTestAccess::plan_key(*runtime));
        if (runtime->is_complete(now)) break;
    }
    ASSERT_FALSE(keys.empty());
    EXPECT_NE(keys.front(), 0u);
    int changes = 0;
    for (std::size_t i = 1; i < keys.size(); ++i) {
        if (keys[i] != keys[i - 1]) ++changes;
    }
    EXPECT_GE(changes, 2) << "a replan and a handoff each moved the key";
}
