// entered/exited are boundary crossings; inside is the state test.
//
// the repro route starts at (3.00, 7.40), inside allianceZone (rect
// [0,0]..[4.0219, 8.069]). Its entered("allianceZone") must not fire on tick 0,
// since no boundary is crossed: a zone latch defaulting to "outside" reads
// being inside on the first tick as a false-to-true transition, while exited()
// is a real edge either way.

#include <gtest/gtest.h>

#include <string>
#include <vector>

#include "tempo/Tempo.h"
#include "internal/ComposerAccess.h"
#include "geometry.h"

namespace {

constexpr const char* kPack = R"toml(
[meta]
name = "ZoneEdges"
year = 2026
version = 1
tempoVersion = "^1.0"
[field]
lengthM = 16.541
widthM = 8.069
origin = "alwaysBlue"
symmetry = "none"

[[regions]]
id = "allianceZone"
shape = "rectangle"
minM = [0.0, 0.0]
maxM = [4.0219, 8.069]
alliance = "neutral"

[[obstacles]]
id = "pillar"
shape = "rectangle"
minM = [8.0, 3.0]
maxM = [9.0, 5.0]
alliance = "neutral"

[[regions]]
id = "keepOut"
shape = "rectangle"
minM = [14.0, 0.5]
maxM = [15.0, 1.5]
alliance = "neutral"
effect = "avoid"
)toml";

// the repro route's start pose, verbatim.
const Pose2d kInside{3.00, 7.40, 0.0};
const Pose2d kOutside{5.50, 7.40, 0.0};

class ZoneTriggerEdgeTest : public ::testing::Test {
protected:
    void SetUp() override {
        tempo::detail::RobotConfig config;
        config.robot_radius_m = 0.46;
        tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(kPack));
        tempo::Tempo::configure(config);
    }
    void TearDown() override { tempo::Tempo::reset_for_testing(); }

    // Drive the route along its own expected pose so the run is deterministic,
    // and return the tick index of every scheduled hook.
    static std::vector<int> run(const Pose2d& start, double target_x,
                                const tempo::Condition& when) {
        int dummy = 0;
        auto composer = tempo::Composer::start_at(start)
            .origin_alliance(tempo::Alliance::Blue)
            .to(target_x, 7.40)
            .run(when, &dummy);
        auto runtime = tempo::detail::ComposerAccess::new_runtime(composer);

        std::vector<int> fired;
        Pose2d pose = start;
        double t = 0.0;
        for (int i = 0; i < 400 && !runtime->is_complete(t); ++i) {
            GA::tick(*runtime, pose, t);
            for (std::size_t k = runtime->drain_pending_schedule_commands().size(); k > 0; --k) {
                fired.push_back(i);
            }
            auto phase = runtime->phase();
            if (phase == tempo::TempoAuto::Phase::PreBlocking
                    || phase == tempo::TempoAuto::Phase::PostBlocking) {
                runtime->drain_pending_blocking_commands();
                runtime->notify_blocking_done(t);
            }
            if (auto expected = GA::expected_pose(*runtime, t)) {
                pose = *expected;
            }
            t += 0.02;
        }
        return fired;
    }
};

// the repro. A leg that begins inside the zone crossed nothing, so nothing fires.
TEST_F(ZoneTriggerEdgeTest, ALegThatStartsInsideTheZoneDoesNotFireEntered) {
    auto fired = run(kInside, 2.00, tempo::Condition::entered("allianceZone"));
    EXPECT_TRUE(fired.empty())
        << "entered() is a crossing: a leg that begins inside the zone entered nothing";
}

// inside() is the state test: true on every tick the robot is in the zone.
TEST_F(ZoneTriggerEdgeTest, ALegThatStartsInsideTheZoneFiresInsideOnTickZero) {
    auto fired = run(kInside, 2.00, tempo::Condition::inside("allianceZone"));
    ASSERT_EQ(fired.size(), 1u);
    EXPECT_EQ(fired[0], 0) << "inside() is a state test: true on the first tick";
}

TEST_F(ZoneTriggerEdgeTest, CrossingIntoTheZoneStillFiresEnteredExactlyOnce) {
    auto fired = run(kOutside, 3.00, tempo::Condition::entered("allianceZone"));
    ASSERT_EQ(fired.size(), 1u);
    EXPECT_GT(fired[0], 0) << "the crossing is mid-leg, not tick 0";
}

TEST_F(ZoneTriggerEdgeTest, LeavingTheZoneStillFiresExited) {
    auto fired = run(kInside, 5.50, tempo::Condition::exited("allianceZone"));
    ASSERT_EQ(fired.size(), 1u);
    EXPECT_GT(fired[0], 0) << "the crossing is mid-leg, not tick 0";
}

// an [[obstacles]] id handed to entered/exited/inside passes the unknown-id
// check, because the id exists, yet zone containment searches [[regions]]
// alone. Same policy as cross(): refuse it, and name the bucket found.
TEST_F(ZoneTriggerEdgeTest, AWrongBucketZoneTriggerIsRejectedAndNamesTheBucket) {
    int dummy = 0;
    auto author = [&](const tempo::Condition& when) {
        tempo::Composer::start_at(kInside)
            .origin_alliance(tempo::Alliance::Blue)
            .to(6.0, 7.40)
            .run(when, &dummy);
    };

    try {
        author(tempo::Condition::entered("pillar"));
        FAIL() << "an [[obstacles]] id can never fire a zone trigger";
    } catch (const std::invalid_argument& e) {
        EXPECT_NE(std::string(e.what()).find("as an [[obstacles]] entry,"), std::string::npos)
            << e.what();
    }

    // an avoid zone is named by the table and key the pack declares it with.
    try {
        author(tempo::Condition::inside("keepOut"));
        FAIL() << "an avoid zone can never fire a zone trigger";
    } catch (const std::invalid_argument& e) {
        EXPECT_NE(std::string(e.what()).find(
                      "as a [[regions]] entry with effect = \"avoid\","),
                  std::string::npos)
            << e.what();
    }

    try {
        author(tempo::Condition::inside("nope"));
        FAIL() << "an id the pack does not declare can never fire";
    } catch (const std::invalid_argument& e) {
        EXPECT_NE(std::string(e.what()).find("can never fire"), std::string::npos) << e.what();
    }

    // a real region authors on all three leaves, and passed() takes any bucket.
    EXPECT_NO_THROW(author(tempo::Condition::entered("allianceZone")));
    EXPECT_NO_THROW(author(tempo::Condition::exited("allianceZone")));
    EXPECT_NO_THROW(author(tempo::Condition::inside("allianceZone")));
    EXPECT_NO_THROW(author(tempo::Condition::passed("pillar")));
}

} // namespace
