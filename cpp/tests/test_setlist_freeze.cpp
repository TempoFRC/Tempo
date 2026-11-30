#include <gtest/gtest.h>

#include <array>
#include <utility>

#include "tempo/Tempo.h"
#include "internal/ComposerAccess.h"
#include "tempo/Setlist.h"
#include "internal/SetlistAccess.h"
#include "test_time.h"
#include "geometry.h"

namespace {
class FakeDefinition final {};
auto step(const void* id) {
    return tempo::detail::SetlistAccess::make_opaque(
        std::make_shared<FakeDefinition>(), id, std::vector<const void*>{}, false);
}

TEST(SetlistFreezeTest, BlankNameMatrixIsRejected) {
    constexpr std::array<const char*, 4> invalid_names{"", "   ", "\t", "\n"};
    for (const char* name : invalid_names) {
        EXPECT_THROW(tempo::Setlist::named(name), std::invalid_argument) << name;
    }
}

TEST(SetlistFreezeTest, MovedFromListRefusesFurtherAuthoring) {
    int identity = 0;
    auto original = tempo::Setlist::named("Moved from");
    tempo::detail::SetlistAccess::run(original, step(&identity));
    tempo::Setlist moved = std::move(original);
    // NOLINTBEGIN(bugprone-use-after-move), the moved-from state is the subject
    EXPECT_THROW(original.wait(tempo_test::Seconds{0.1}), std::logic_error);
    EXPECT_THROW(tempo::detail::SetlistAccess::run(original, step(&identity)),
                 std::logic_error);
    // NOLINTEND(bugprone-use-after-move)
    EXPECT_NO_THROW(moved.wait(tempo_test::Seconds{0.1}));

    auto target = tempo::Setlist::named("Move assign target");
    target = std::move(moved);
    // NOLINTBEGIN(bugprone-use-after-move)
    EXPECT_THROW(moved.wait(tempo_test::Seconds{0.1}), std::logic_error);
    // NOLINTEND(bugprone-use-after-move)
    EXPECT_NO_THROW(target.wait(tempo_test::Seconds{0.1}));
}

TEST(SetlistFreezeTest, FailedFreezeLeavesGraphsAuthorable) {
    int identity = 0;
    auto child = tempo::Setlist::named("Freeze child");
    tempo::detail::SetlistAccess::run(child, step(&identity));
    auto valid = tempo::Setlist::named("Freeze valid");
    valid.then(child);
    auto invalid = tempo::Setlist::named("Freeze invalid");
    EXPECT_THROW(tempo::detail::SetlistAccess::freeze(invalid), std::logic_error);
    EXPECT_NO_THROW(child.wait(tempo_test::Seconds{0.1}));
    EXPECT_NO_THROW(valid.wait(tempo_test::Seconds{0.1}));
    EXPECT_NO_THROW(tempo::detail::SetlistAccess::run(invalid, step(&identity)));
}

TEST(SetlistFreezeTest, FreezeCapturesLatestComposerPayload) {
    constexpr const char* pack = R"toml(
[meta]
name = "Freeze capture"
year = 2026
schemaVersion = 1
tempoVersion = "^1.0"
[field]
lengthM = 20.0
widthM = 10.0
origin = "alwaysBlue"
[mirroring.alliance]
strategy = "centerRotate"
fieldCenterM = [10.0, 5.0]
[mirroring.naming]
allianceSwaps = []
symmetrySwaps = []
)toml";
    tempo::detail::RobotConfig config;
    config.robot_radius_m = 0.2;
    tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(pack));
    tempo::Tempo::configure(config);

    auto stale_accept = tempo::Composer::start_at(0, 0, 0)
                            .to(Pose2d{1, 0, 0});
    auto stale_join = tempo::Composer::start_at(1, 0, 0)
                          .to(Pose2d{3, 0, 0});
    auto stale = tempo::Setlist::named("Stale accepted route");
    stale.drive(stale_accept);
    stale_accept.to(Pose2d{2, 0, 0});
    stale.drive(stale_join);
    // the frozen tree holds the two routes as written; whether the robot drives
    // to the second one's start is decided when it starts.
    const auto stale_frozen = tempo::detail::SetlistAccess::freeze(stale);
    const auto& stale_steps = tempo::detail::SetlistAccess::children(
        *tempo::detail::SetlistAccess::root(*stale_frozen));
    ASSERT_EQ(stale_steps.size(), 2u);
    EXPECT_EQ(tempo::detail::SetlistAccess::kind(*stale_steps[1]),
              tempo::detail::SetlistAccess::NodeKind::Composer);
    EXPECT_DOUBLE_EQ(tempo::detail::ComposerAccess::route_section(
        tempo::detail::SetlistAccess::composer(*stale_steps[0])).final_translation.x_m, 2.0);
    EXPECT_THROW(stale_accept.to(Pose2d{2.5, 0, 0}), std::logic_error);

    auto latest = tempo::Composer::start_at(0, 0, 0).to(Pose2d{1, 0, 0});
    auto valid = tempo::Setlist::named("Latest freeze payload");
    valid.drive(latest);
    latest.to(Pose2d{2, 0, 0});
    auto frozen = tempo::detail::SetlistAccess::freeze(valid);
    ASSERT_NE(frozen, nullptr);
    const auto& root = tempo::detail::SetlistAccess::root(*frozen);
    const auto& definition = tempo::detail::SetlistAccess::composer(
        *tempo::detail::SetlistAccess::children(*root).front());
    auto runtime = tempo::detail::ComposerAccess::new_runtime(
        definition, tempo::detail::OccurrenceResetPolicy::Authored);
    EXPECT_EQ(runtime->segment_count(), 2);
    EXPECT_DOUBLE_EQ(
        tempo::detail::ComposerAccess::route_section(definition).final_translation.x_m, 2.0);
    EXPECT_THROW(latest.to(Translation2d{3, 0}), std::logic_error);

    tempo::Tempo::reset_for_testing();
}

TEST(SetlistFreezeTest, IsFrozenReportsTheAuthoringLifecycle) {
    // mirrors Java Composer.isFrozen and Python Composer.is_frozen: the
    // lifecycle is readable without provoking the throw.
    constexpr const char* pack = R"toml(
[meta]
name = "Frozen lifecycle"
year = 2026
schemaVersion = 1
tempoVersion = "^1.0"
[field]
lengthM = 20.0
widthM = 10.0
origin = "alwaysBlue"
[mirroring.alliance]
strategy = "centerRotate"
fieldCenterM = [10.0, 5.0]
[mirroring.naming]
allianceSwaps = []
symmetrySwaps = []
)toml";
    tempo::detail::RobotConfig config;
    config.robot_radius_m = 0.2;
    tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(pack));
    tempo::Tempo::configure(config);

    auto route = tempo::Composer::start_at(0, 0, 0).to(Pose2d{1, 0, 0});
    EXPECT_FALSE(route.is_frozen());

    auto list = tempo::Setlist::named("Frozen lifecycle");
    list.drive(route);
    ASSERT_NE(tempo::detail::SetlistAccess::freeze(list), nullptr);

    EXPECT_TRUE(route.is_frozen());
    // the accessor must agree with the guard that already existed.
    EXPECT_THROW(route.to(Translation2d{2, 0}), std::logic_error);

    tempo::Tempo::reset_for_testing();
}
}  // namespace
