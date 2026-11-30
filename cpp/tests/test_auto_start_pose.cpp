#include <gtest/gtest.h>

#include <memory>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <utility>

#include "geometry.h"
#include "internal/AllianceSource.h"
#include "internal/DirectRuns.h"
#include "internal/RouteSteps.h"
#include "setlist_harness.h"
#include "internal/ComposerAccess.h"
#include "internal/SetlistAccess.h"
#include "tempo/TempoCalibration.h"
#include "test_time.h"

namespace {

using tempo::Auto;
using tempo::Composer;
using tempo::Setlist;
using tempo::Tempo;
using tempo_test::Seconds;
constexpr double kPi = std::numbers::pi;
constexpr const char* kPack = R"toml(
[meta]
name = "AutoStartPose"
year = 2026
version = 1
[field]
lengthM = 20.0
widthM = 20.0
origin = "alwaysBlue"
symmetry = "rotational"
fieldCenterM = [10.0, 10.0]
)toml";

static_assert(std::is_same_v<decltype(std::declval<const Auto&>().get_start_pose<Pose2d>()),
                             std::optional<Pose2d>>);
static_assert(std::is_same_v<decltype(std::declval<const Auto&>().get_end_pose<Pose2d>()),
                             std::optional<Pose2d>>);

Composer route(double x = 1) {
    return Composer::start_at(Pose2d{x, 2, 0.25}).reset_odometry(true).to(Pose2d{3, 2, 0.75});
}

void pose(const std::optional<Pose2d>& actual, double x = 1, double y = 2,
          double heading = 0.25) {
    ASSERT_TRUE(actual.has_value());
    EXPECT_NEAR(actual->x_m, x, 1e-12);
    EXPECT_NEAR(actual->y_m, y, 1e-12);
    EXPECT_NEAR(actual->heading_rad, heading, 1e-12);
}

class AutoStartPoseTest : public ::testing::Test {
protected:
    std::unique_ptr<setlist_test::Harness> harness;
    bool red = false;

    void SetUp() override {
        harness = std::make_unique<setlist_test::Harness>();
        configure(kPack);
        tempo::detail::reset_command_ops_for_testing();
        tempo::detail::set_drive_clock_for_testing(harness->io().clock);
    }

    void configure(const std::string& toml) {
        tempo::detail::RobotConfig config;
        config.robot_radius_m = 0.2;
        config.selected_game_pack = std::make_shared<tempo::GamePack>(
            tempo::GamePack::from_toml(toml));
        Tempo::configure([this] { return harness->pose(); }, [this](const Pose2d& p) {
            harness->resets.push_back(p);
            harness->place(p);
        }, &tempo_test::no_measured_speeds, [](const ChassisSpeeds&) {}, config,
            [this] { return red; });
    }

    void TearDown() override {
        Tempo::stop();
        harness.reset();
        Tempo::reset_for_testing();
        tempo::detail::reset_command_ops_for_testing();
    }

    void starts_red(Auto& auto_) {
        auto_.start();
        for (int i = 0; i < 10 && harness->resets.empty(); ++i) {
            Tempo::update();
            harness->advance();
        }
        ASSERT_EQ(harness->resets.size(), 1u);
        pose(harness->resets.front(), 19, 18, 0.25 - kPi);
    }
};

TEST_F(AutoStartPoseTest, ComposerReadsFreshAllianceWithoutFreezingOrLatching) {
    auto path = route();
    const Auto& auto_ = path;
    pose(auto_.get_start_pose<Pose2d>());
    EXPECT_FALSE(tempo::detail::ComposerAccess::frozen(path));
    red = true;
    pose(auto_.get_start_pose<Pose2d>(), 19, 18, 0.25 - kPi);
    EXPECT_FALSE(tempo::detail::ComposerAccess::frozen(path));
    path.to(4, 2);
    starts_red(path);
}

TEST_F(AutoStartPoseTest, SetlistSkipsWaitAndCommandAndDoesNotLatch) {
    auto first = route();
    Setlist list;
    list.wait(Seconds{0}).then([] {}).drive(first);
    pose(list.get_start_pose<Pose2d>());
    EXPECT_FALSE(tempo::detail::SetlistAccess::frozen(list));
    EXPECT_FALSE(tempo::detail::SetlistAccess::compiled(list));
    EXPECT_FALSE(tempo::detail::ComposerAccess::frozen(first));
    red = true;
    pose(list.get_start_pose<Pose2d>(), 19, 18, 0.25 - kPi);
    list.wait(Seconds{0});
    starts_red(list);
}

TEST_F(AutoStartPoseTest, NestedAndEmptyAndLiveStarts) {
    Setlist inner;
    inner.wait(Seconds{0.1}).drive(route());
    pose(Setlist{}.then(inner).get_start_pose<Pose2d>());
    EXPECT_FALSE(Composer::named("Live").to(3, 2).get_start_pose<Pose2d>());
    EXPECT_FALSE(Setlist{}.drive(Tempo::to(3, 2)).drive(route()).get_start_pose<Pose2d>());
    EXPECT_FALSE(Setlist{}.wait(Seconds{0.1}).get_start_pose<Pose2d>());
    EXPECT_FALSE(Setlist{}.get_start_pose<Pose2d>());
    EXPECT_FALSE(tempo::TempoCalibration::top_speed().get_start_pose<Pose2d>());
}

TEST_F(AutoStartPoseTest, BranchesRequireEveryPathAndIdenticalFirstStarts) {
    const auto check = [] { ADD_FAILURE() << "predicate was evaluated"; return false; };
    EXPECT_FALSE(Setlist{}.when(check, route()).otherwise(route(2)).get_start_pose<Pose2d>());
    pose(Setlist{}.when(check, route()).otherwise(route()).get_start_pose<Pose2d>());
    EXPECT_FALSE(Setlist{}.when(check, route()).get_start_pose<Pose2d>());
    pose(Setlist{}.when(check, route()).drive(route()).get_start_pose<Pose2d>());
    EXPECT_FALSE(Setlist{}.when(check, route()).otherwise(Tempo::to(3, 2)).get_start_pose<Pose2d>());
}

TEST_F(AutoStartPoseTest, GroupsUseTheExistingFirstRouteRules) {
    pose(Setlist{}.parallel(route(), Setlist{}.wait(Seconds{0.1})).get_start_pose<Pose2d>());
    EXPECT_FALSE(Setlist{}.race(route(), Setlist{}.wait(Seconds{0.1})).get_start_pose<Pose2d>());
    pose(Setlist{}.deadline(route(), Setlist{}.wait(Seconds{0.1})).get_start_pose<Pose2d>());
    EXPECT_FALSE(Setlist{}.deadline(Setlist{}.wait(Seconds{0.1}), route()).get_start_pose<Pose2d>());
}

TEST_F(AutoStartPoseTest, BranchStartsAreComparedInTheRuntimeFrame) {
    auto red_route = Composer::start_at(Pose2d{19, 18, 0.25 - kPi})
        .origin_alliance(tempo::Alliance::Red).to(Pose2d{17, 18, 0.75 - kPi});
    Setlist list;
    list.when([] { return true; }, route()).otherwise(red_route);
    pose(list.get_start_pose<Pose2d>());
    red = true;
    pose(list.get_start_pose<Pose2d>(), 19, 18, 0.25 - kPi);
    tempo::detail::alliance_source_for_testing([] { return tempo::Alliance::Neutral; });
    pose(list.get_start_pose<Pose2d>());
    pose(list.get_end_pose<Pose2d>(), 3, 2, 0.75);
    pose(Setlist().drive(route()).drive(red_route).get_end_pose<Pose2d>(), 3, 2, 0.75);
}

TEST_F(AutoStartPoseTest, OriginAndPackSymmetryMatchTheRuntimeFrame) {
    red = true;
    pose(route().origin_alliance(tempo::Alliance::Red).get_start_pose<Pose2d>());
    pose(route().origin_alliance(tempo::Alliance::Neutral).get_start_pose<Pose2d>());
    std::string mirror = kPack;
    mirror.replace(mirror.find("rotational"), std::string("rotational").size(), "mirror");
    configure(mirror);
    pose(route().get_start_pose<Pose2d>(), 19, 2, kPi - 0.25);
}

TEST_F(AutoStartPoseTest, EveryKindRequiresConfigurationEvenWithoutAStart) {
    auto path = route();
    auto live = Tempo::to(3, 2);
    Setlist empty;
    Setlist driven;
    driven.drive(route());
    Setlist waits;
    waits.wait(Seconds{0.1});
    auto calibration = tempo::TempoCalibration::top_speed();
    Tempo::reset_for_testing();
    for (const Auto* auto_ : {static_cast<Auto*>(&path), static_cast<Auto*>(&live),
             static_cast<Auto*>(&empty), static_cast<Auto*>(&driven),
             static_cast<Auto*>(&waits)}) {
        for (bool end : {false, true}) {
            try {
                (void)(end ? auto_->get_end_pose<Pose2d>() : auto_->get_start_pose<Pose2d>());
                FAIL() << "unconfigured getter succeeded";
            } catch (const std::logic_error& error) {
                EXPECT_EQ(std::string(error.what()),
                    "[Tempo] no config is applied yet; call Tempo::configure(...) first");
            }
        }
    }
    EXPECT_FALSE(calibration.get_start_pose<Pose2d>());
    EXPECT_FALSE(calibration.get_end_pose<Pose2d>());
}

TEST_F(AutoStartPoseTest, FixedEndsAreFreshInBothFrames) {
    auto path = route();
    Setlist list;
    list.drive(route());
    for (const Auto* auto_ : {static_cast<Auto*>(&path), static_cast<Auto*>(&list)}) {
        pose(auto_->get_end_pose<Pose2d>(), 3, 2, 0.75);
        pose(auto_->get_end_pose<Pose2d>(), 3, 2, 0.75);
        red = true;
        pose(auto_->get_start_pose<Pose2d>(), 19, 18, 0.25 - kPi);
        pose(auto_->get_end_pose<Pose2d>(), 17, 18, 0.75 - kPi);
        red = false;
        pose(auto_->get_start_pose<Pose2d>());
        pose(auto_->get_end_pose<Pose2d>(), 3, 2, 0.75);
    }
}

TEST_F(AutoStartPoseTest, EndsRequireFixedTargetsAndHeadings) {
    auto supplied = Tempo::to([]() -> Pose2d {
        ADD_FAILURE() << "target supplier was evaluated";
        return {3, 2, 0.75};
    });
    EXPECT_FALSE(supplied.get_end_pose<Pose2d>());
    EXPECT_FALSE(route().aim_target([]() -> std::optional<double> {
        ADD_FAILURE() << "aim supplier was evaluated";
        return std::nullopt;
    }).get_end_pose<Pose2d>());
    EXPECT_FALSE(Composer::start_at(Pose2d{1, 2, 0.25}).to(3, 2).get_end_pose<Pose2d>());
    auto fixed_start = Composer::start_at(Pose2d{1, 2, 0.25}).reset_odometry(true).to(3, 2);
    pose(fixed_start.get_end_pose<Pose2d>(), 3, 2, 0.25);
    pose(route().to(4, 2).get_end_pose<Pose2d>(), 4, 2, 0.75);
    pose(Tempo::to(3, 2).rotation_target(0.5, 0.75).get_end_pose<Pose2d>(), 3, 2, 0.75);
    pose(route().rotation_lock(0).to(4, 2).get_end_pose<Pose2d>(), 4, 2, 0.25);
    EXPECT_FALSE(Tempo::to(3, 2).get_end_pose<Pose2d>());
    pose(Tempo::to(Pose2d{3, 2, 0.75}).get_end_pose<Pose2d>(), 3, 2, 0.75);
    setlist_test::FakeCommand handoff;
    EXPECT_FALSE(route().arrive_with(handoff.handle()).get_end_pose<Pose2d>());
    auto config = Tempo::config();
    config.mecanum = tempo::detail::RobotConfig::Mecanum{};
    config.drivetrain_type = tempo::DrivetrainType::Mecanum;
    Tempo::configure(config);
    EXPECT_FALSE(fixed_start.get_end_pose<Pose2d>());
}

TEST_F(AutoStartPoseTest, SetlistEndsIgnoreTrailingStepsAndRecurse) {
    pose(Setlist().drive(route()).wait(Seconds{0.1}).then([] {}).get_end_pose<Pose2d>(), 3, 2, 0.75);
    pose(Setlist().then(Setlist().drive(route())).get_end_pose<Pose2d>(), 3, 2, 0.75);
    EXPECT_FALSE(Setlist().wait(Seconds{0.1}).get_end_pose<Pose2d>());
    EXPECT_FALSE(Setlist().get_end_pose<Pose2d>());
    pose(Setlist().drive(Tempo::to(Pose2d{3, 2, 0.75})).get_end_pose<Pose2d>(), 3, 2, 0.75);
}

TEST_F(AutoStartPoseTest, BranchEndsAndInterruptedGroupsMustAgree) {
    auto check = [] { ADD_FAILURE() << "predicate was evaluated"; return false; };
    EXPECT_FALSE(Setlist().when(check, route()).otherwise(route().to(Pose2d{4, 2, 0.75}))
                 .get_end_pose<Pose2d>());
    pose(Setlist().when(check, route()).otherwise(route()).get_end_pose<Pose2d>(), 3, 2, 0.75);
    EXPECT_FALSE(Setlist().when(check, route()).get_end_pose<Pose2d>());
    pose(Setlist().drive(route()).when(check, route()).get_end_pose<Pose2d>(), 3, 2, 0.75);
    EXPECT_FALSE(Setlist().race(route(), Setlist().wait(Seconds{0.1})).get_end_pose<Pose2d>());
    EXPECT_FALSE(Setlist().deadline(Setlist().wait(Seconds{0.1}), route()).get_end_pose<Pose2d>());
    pose(Setlist().deadline(route(), Setlist().wait(Seconds{0.1})).get_end_pose<Pose2d>(), 3, 2, 0.75);
    pose(Setlist().race(route(), Setlist().wait(Seconds{0.1})).drive(route())
         .get_end_pose<Pose2d>(), 3, 2, 0.75);
}

TEST_F(AutoStartPoseTest, NestedEditsAndPackChangesInvalidateAnswers) {
    auto path = route();
    Setlist inner;
    inner.drive(path);
    Setlist outer;
    outer.then(inner);
    pose(outer.get_end_pose<Pose2d>(), 3, 2, 0.75);
    path.to(Pose2d{4, 2, 0.75});
    pose(outer.get_end_pose<Pose2d>(), 4, 2, 0.75);
    inner.drive(Tempo::to(Pose2d{3, 2, 0.75}));
    pose(outer.get_end_pose<Pose2d>(), 3, 2, 0.75);
    path.origin_alliance(tempo::Alliance::Red);
    pose(outer.get_start_pose<Pose2d>(), 19, 18, 0.25 - kPi);
    red = true;
    pose(outer.get_end_pose<Pose2d>(), 17, 18, 0.75 - kPi);
    std::string mirror = kPack;
    mirror.replace(mirror.find("rotational"), std::string("rotational").size(), "mirror");
    configure(mirror);
    pose(outer.get_end_pose<Pose2d>(), 17, 2, kPi - 0.75);
}

TEST_F(AutoStartPoseTest, MissingAllianceUsesBlueUntilRedIsReported) {
    const auto config = Tempo::config();
    Tempo::configure(config);
    tempo::detail::alliance_fallback({});
    Setlist list;
    list.drive(route());
    EXPECT_EQ(tempo::detail::live_alliance(), tempo::Alliance::Blue);
    pose(list.get_start_pose<Pose2d>());
    pose(list.get_end_pose<Pose2d>(), 3, 2, 0.75);
    tempo::detail::alliance_fallback([] { return tempo::Alliance::Red; });
    pose(list.get_start_pose<Pose2d>(), 19, 18, 0.25 - kPi);
    pose(list.get_end_pose<Pose2d>(), 17, 18, 0.75 - kPi);
}

TEST_F(AutoStartPoseTest, GettersPreserveTheRuntimeAndPlanAdoptedAfterWarmup) {
    for (bool standalone : {true, false}) {
        auto path = route();
        Setlist list;
        list.drive(path);
        Auto& auto_ = standalone ? static_cast<Auto&>(path) : static_cast<Auto&>(list);
        auto_.warmup();
        auto direct = standalone ? tempo::detail::ComposerAccess::made_direct_auto(path)
            : tempo::detail::SetlistAccess::made_direct_auto(list);
        ASSERT_NE(direct, nullptr);
        auto* root = tempo::detail::direct_root_for_testing(*direct);
        ASSERT_NE(root, nullptr);
        ASSERT_EQ(root->upcoming_routes().size(), 1u);
        auto* command = root->upcoming_routes().front();
        const auto* warmed = command->upcoming_runtime();
        ASSERT_NE(warmed, nullptr);
        ASSERT_GT(tempo::detail::GeometryAccess::planned_path(*warmed).size(), 1u);
        const auto plan = tempo::detail::ComposerAccess::plan_key(*warmed);
        pose(auto_.get_start_pose<Pose2d>());
        pose(auto_.get_end_pose<Pose2d>(), 3, 2, 0.75);
        const auto& cached = standalone
            ? static_cast<const tempo::detail::ComposerAccess::AuthorState*>(
                  tempo::detail::ComposerAccess::author_state(path))->cached_poses
            : static_cast<const tempo::detail::SetlistAccess::AuthorState*>(
                  tempo::detail::SetlistAccess::author_state(list))->cached_poses;
        ASSERT_TRUE(cached.start.has_value());
        ASSERT_TRUE(cached.end.has_value());
        const auto before = cached;
        for (int i = 0; i < 5; ++i) {
            pose(auto_.get_start_pose<Pose2d>());
            pose(auto_.get_end_pose<Pose2d>(), 3, 2, 0.75);
            auto_.warmup();
            ASSERT_EQ(root, tempo::detail::direct_root_for_testing(*direct));
            ASSERT_EQ(root->upcoming_routes().size(), 1u);
            ASSERT_EQ(command, root->upcoming_routes().front());
            ASSERT_EQ(warmed, command->upcoming_runtime());
            EXPECT_EQ(plan, tempo::detail::ComposerAccess::plan_key(*warmed));
            pose(auto_.get_start_pose<Pose2d>());
            pose(auto_.get_end_pose<Pose2d>(), 3, 2, 0.75);
            EXPECT_TRUE(cached.matches(before.config, before.pack, before.generation,
                                       before.revision, before.alliance));
            ASSERT_TRUE(cached.start.has_value());
            ASSERT_TRUE(cached.end.has_value());
            EXPECT_DOUBLE_EQ(cached.start->x_m, before.start->x_m);
            EXPECT_DOUBLE_EQ(cached.start->y_m, before.start->y_m);
            EXPECT_DOUBLE_EQ(cached.start->heading_rad, before.start->heading_rad);
            EXPECT_DOUBLE_EQ(cached.end->x_m, before.end->x_m);
            EXPECT_DOUBLE_EQ(cached.end->y_m, before.end->y_m);
            EXPECT_DOUBLE_EQ(cached.end->heading_rad, before.end->heading_rad);
        }
        auto_.start();
        Tempo::update();
        EXPECT_EQ(warmed, command->runtime());
        Tempo::stop();
    }
}

TEST_F(AutoStartPoseTest, FreeEndsRespectWhetherTheirRouteCanReset) {
    auto path = Composer::start_at(Pose2d{1, 2, 0.25}).reset_odometry(true).to(3, 2);
    pose(Setlist().drive(path).get_end_pose<Pose2d>(), 3, 2, 0.25);
    EXPECT_FALSE(Setlist().drive(route()).drive(path).get_end_pose<Pose2d>());
    auto other = Composer::start_at(Pose2d{1, 2, 0.25}).reset_odometry(true).to(3, 2);
    pose(Setlist().when([] { return true; }, path).otherwise(other).get_end_pose<Pose2d>(),
         3, 2, 0.25);
}

TEST_F(AutoStartPoseTest, RuntimeHeadingsCarryUntilAStaticTargetOverridesThem) {
    auto path = Composer::start_at(Pose2d{1, 2, 0.25}).reset_odometry(true)
        .to(2, 2).facing_travel().to(3, 2);
    EXPECT_FALSE(path.get_end_pose<Pose2d>());
    path.to(Pose2d{3, 2, 0.75});
    pose(path.get_end_pose<Pose2d>(), 3, 2, 0.75);
}

}  // namespace
