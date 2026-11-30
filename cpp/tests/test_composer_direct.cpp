#include <gtest/gtest.h>

#include <array>
#include <fstream>
#include <memory>
#include <sstream>
#include <string>
#include <unordered_set>
#include <vector>

#include "tempo/Tempo.h"
#include "internal/ComposerAccess.h"
#include "internal/DirectScheduler.h"
#include "internal/SetlistAccess.h"
#include "geometry.h"

namespace {
constexpr const char* kPack = R"toml(
[meta]
name = "Direct"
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

class ComposerDirectTest : public ::testing::Test {
protected:
    void SetUp() override {
        tempo::detail::RobotConfig config;
        config.robot_radius_m = 0.2;
        tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(kPack));
        tempo::Tempo::configure(config);
        active.clear();
        scheduled.clear();
        runtimes.clear();
        tempo::detail::install_direct_scheduler({
            [this](std::shared_ptr<const void> value, tempo::detail::RunnableKind kind,
                   tempo::detail::OccurrenceResetPolicy policy) {
                // a route schedules as a one-route auto: a Setlist driving it alone.
                EXPECT_EQ(kind, tempo::detail::RunnableKind::Setlist);
                active.insert(value.get());
                scheduled.push_back(value.get());
                using Access = tempo::detail::SetlistAccess;
                const auto& root = Access::root(*Access::definition(value));
                runtimes.push_back(tempo::detail::ComposerAccess::new_runtime(
                    Access::composer(*Access::children(*root).front()), policy));
            },
            [this](const void* value) { active.erase(value); },
            [this](const void* value) { return active.contains(value); }});
    }
    void TearDown() override {
        tempo::detail::reset_direct_scheduler_for_testing();
        tempo::Tempo::reset_for_testing();
    }
    std::unordered_set<const void*> active;
    std::vector<const void*> scheduled;
    std::vector<std::unique_ptr<tempo::TempoAuto>> runtimes;
};

TEST_F(ComposerDirectTest, CanonicalChainMoveConstructsWithoutTerminalConversion) {
    int during = 0;
    auto two_piece = tempo::Composer::start_at(1, 2, 0)
        .to(Pose2d{2, 2, 0})
        .run(0, 1, &during)   // binds to the leg it follows, not to the route
        .to(Pose2d{3, 2, 0});
    two_piece.schedule();
    ASSERT_EQ(runtimes.size(), 1u);
    EXPECT_EQ(runtimes[0]->segment_count(), 2);
    ASSERT_EQ(runtimes[0]->segments_view()[0].timed_triggers.size(), 1u);
    EXPECT_EQ(runtimes[0]->segments_view()[0].timed_triggers[0].command,
              tempo::CommandHandle{&during});
    EXPECT_TRUE(runtimes[0]->segments_view()[1].timed_triggers.empty());
    EXPECT_TRUE(two_piece.is_scheduled());
    two_piece.cancel();
    EXPECT_FALSE(two_piece.is_scheduled());
}

TEST_F(ComposerDirectTest, RepeatedSchedulesCreateFreshOccurrencesAndFreezeMutation) {
    auto route = tempo::Composer::start_at(0, 0, 0).to(Translation2d{1, 0});
    route.schedule();
    route.schedule();
    ASSERT_EQ(runtimes.size(), 2u);
    EXPECT_NE(runtimes[0].get(), runtimes[1].get());
    // one root, which compiles a fresh tree on every run and keeps what pre-planning warmed.
    ASSERT_EQ(scheduled.size(), 2u);
    EXPECT_EQ(scheduled[0], scheduled[1]);
    EXPECT_THROW(route.to(Translation2d{2, 0}), std::logic_error);
}

TEST_F(ComposerDirectTest, IsFinishedAndCancelFollowARunScheduleBegan) {
    auto route = tempo::Composer::start_at(0, 0, 0).to(Translation2d{1, 0});
    EXPECT_FALSE(route.is_finished()) << "not finished before it runs";
    route.schedule();
    EXPECT_FALSE(route.is_finished()) << "the scheduled run is going";
    active.clear();  // the scheduler finished it
    EXPECT_TRUE(route.is_finished());
    route.schedule();
    EXPECT_FALSE(route.is_finished()) << "a fresh schedule runs again";
    route.cancel();
    EXPECT_TRUE(route.is_finished()) << "cancel() ended the scheduled run";

    tempo::Setlist autonomous = tempo::Setlist::named("scheduled");
    autonomous.drive(tempo::Composer::start_at(0, 0, 0).to(Translation2d{2, 0}));
    EXPECT_FALSE(autonomous.is_finished());
    autonomous.schedule();
    EXPECT_FALSE(autonomous.is_finished());
    autonomous.cancel();
    EXPECT_TRUE(autonomous.is_finished());
}

TEST_F(ComposerDirectTest, MissingPortFailsBeforeFreezing) {
    tempo::detail::reset_direct_scheduler_for_testing();
    auto route = tempo::Composer::start_at(0, 0, 0).to(Translation2d{1, 0});
    EXPECT_THROW(route.schedule(), std::logic_error);
    EXPECT_NO_THROW(route.to(Translation2d{2, 0}));
}

TEST(CppPublicSurfaceTest, ExcludesEveryFrozenRuntimeTreeAndAdapterBridge) {
    std::ifstream input(std::string(TEMPO_REPO_ROOT) + "/tests/fixtures/api/cpp.txt");
    ASSERT_TRUE(input.good());
    std::ostringstream relevant;
    for (std::string line; std::getline(input, line);) {
        if (line.starts_with("Composer.h ::") || line.starts_with("Setlist.h ::") ||
            line.starts_with("wpi/Setlist.h ::")) {
            relevant << line << '\n';
        }
    }
    const std::string surface = relevant.str();
    constexpr std::array forbidden{
        "class Definition", "struct RouteSection", " freeze(", "new_runtime(",
        "AuthorState", "NodeKind", "struct Metadata", "struct Node", "RegistryEntry",
        "registry_snapshot", "reset_registry_for_testing", "OpaqueRunnable",
        "run(OpaqueRunnable", "SetlistStepAdapter", "AdapterSetlistStep", " convert(",
        "runtime_factory", "runtime_bridge", "tree_snapshot", "registry_snapshot"};
    for (const char* token : forbidden) {
        EXPECT_EQ(surface.find(token), std::string::npos) << token;
    }
}
}  // namespace
