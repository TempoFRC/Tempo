// the legs one occurrence of a route drives when a Setlist run adds commands to
// them: each run's commands join the path's own on their leg, for that
// occurrence alone. Mirrors Java RunMergeTest.

#include <gtest/gtest.h>

#include <memory>
#include <vector>

#include "tempo/CommandEffect.h"
#include "tempo/Composer.h"
#include "tempo/Setlist.h"
#include "tempo/Tempo.h"
#include "internal/ComposerAccess.h"
#include "internal/TreeSlots.h"
#include "setlist_harness.h"

namespace {

using tempo::detail::ComposerAccess;
using setlist_test::FakeCommand;

class RunMergeTest : public ::testing::Test {
protected:
    void SetUp() override {
        tempo::detail::RobotConfig config;
        config.robot_radius_m = 0.2;
        tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(setlist_test::kPack));
        tempo::Tempo::configure(config);
    }
    void TearDown() override {
        tempo::Tempo::commands().clear();
        tempo::Tempo::extensions().clear();
        tempo::Tempo::reset_for_testing();
    }

    /// the legs one occurrence of `path` carrying `run` drives.
    static std::vector<tempo::detail::SegmentSpec> occurrence(tempo::Composer& path,
                                                      const tempo::detail::RunCommands& run) {
        auto merged = ComposerAccess::occurrence(ComposerAccess::freeze(path), run);
        return ComposerAccess::new_runtime(merged, tempo::detail::OccurrenceResetPolicy::Authored)
            ->segments_view();
    }

    static std::vector<tempo::detail::SegmentSpec> own(tempo::Composer& path) {
        return ComposerAccess::new_runtime(ComposerAccess::freeze(path),
                                           tempo::detail::OccurrenceResetPolicy::Authored)
            ->segments_view();
    }
};

TEST_F(RunMergeTest, FrozenLayoutsAreSharedByRunsWarmupsAndExtensionCopies) {
    int reads = 0;
    auto path = tempo::Composer::start_at(1, 2, 0);
    path.to(3, 2).run_while(tempo::Condition::when([&] { ++reads; return false; }), [] {});
    auto definition = ComposerAccess::freeze(path);
    auto first = ComposerAccess::new_runtime(definition, tempo::detail::OccurrenceResetPolicy::Authored);
    auto second = ComposerAccess::new_runtime(definition, tempo::detail::OccurrenceResetPolicy::Authored);
    auto extended = first->with_extension(tempo::RobotExtension::front(0.1));
    const auto layout = ComposerAccess::tree_layout(*first);
    EXPECT_EQ(layout, ComposerAccess::tree_layout(*second));
    EXPECT_EQ(layout, ComposerAccess::tree_layout(*extended));
    first->warm();
    second->warm();
    EXPECT_EQ(layout, ComposerAccess::tree_layout(*first));
    EXPECT_EQ(layout, ComposerAccess::tree_layout(*second));
    EXPECT_EQ(reads, 0);

    tempo::detail::RunCommands run;
    run.at(1);
    run.end_when([] { return true; });
    auto merged = ComposerAccess::occurrence(definition, run);
    auto third = ComposerAccess::new_runtime(merged, tempo::detail::OccurrenceResetPolicy::Authored);
    auto fourth = ComposerAccess::new_runtime(merged, tempo::detail::OccurrenceResetPolicy::Authored);
    EXPECT_NE(layout, ComposerAccess::tree_layout(*third));
    EXPECT_EQ(ComposerAccess::tree_layout(*third), ComposerAccess::tree_layout(*fourth));
    tempo::detail::TreeSlots slots(ComposerAccess::tree_layout(*third));
    slots.ask(0);
    EXPECT_TRUE(slots.until());
}

TEST_F(RunMergeTest, LayoutOwnsPlainChecksAndKeepsRuntimeAnswersSeparate) {
    std::weak_ptr<bool> lifetime;
    auto layout = [&] {
        auto answer = std::make_shared<bool>(true);
        lifetime = answer;
        auto path = tempo::Composer::start_at(1, 2, 0);
        auto check = tempo::Condition::when([answer] { return *answer; });
        path.to(3, 2).run(check, [] {}).end_when(check);
        return std::make_shared<const tempo::detail::TreeSlotLayout>(own(path));
    }();
    ASSERT_FALSE(lifetime.expired());
    tempo::detail::TreeSlots first(layout), second(layout);
    first.ask(0);
    EXPECT_EQ(first.when_bits(), 1u);
    EXPECT_TRUE(first.until());
    EXPECT_EQ(second.when_bits(), 0u);
    EXPECT_FALSE(second.until());
    *lifetime.lock() = false;
    second.ask(0);
    EXPECT_EQ(second.when_bits(), 0u);
    EXPECT_FALSE(second.until());
    EXPECT_EQ(first.when_bits(), 1u);
    EXPECT_TRUE(first.until());
}

TEST_F(RunMergeTest, ARunsLegCommandsFollowThePathsOwnOnTheirLegAlone) {
    FakeCommand path_before{"path before"}, path_trigger{"path trigger"};
    FakeCommand run_before{"run before"}, run_window{"run window"}, run_after{"run after"},
        run_trigger{"run trigger"};
    auto path = tempo::Composer::start_at(1, 2, 0);
    path.to(3, 2);
    path.to(5, 2).run_before(path_before.handle())
        .run(tempo::Condition::progress(0.2), path_trigger.handle());
    path.to(5, 4);

    tempo::detail::RunCommands run;
    run.at(2);
    run.run_before(run_before.handle());
    run.run(0, 1, run_window.handle());
    run.run_after(run_after.handle());
    run.run(tempo::Condition::progress(0.75), run_trigger.handle());
    const auto merged = occurrence(path, run);

    const tempo::detail::SegmentSpec& second = merged[1];
    EXPECT_EQ(second.run_before, (std::vector<tempo::CommandHandle>{path_before.handle(),
                                                                    run_before.handle()}));
    EXPECT_EQ(second.run_after, (std::vector<tempo::CommandHandle>{run_after.handle()}));
    ASSERT_EQ(second.timed_triggers.size(), 3u);
    const tempo::TimedTrigger& window = second.timed_triggers[1];
    EXPECT_EQ(window.command, run_window.handle());
    EXPECT_EQ(window.mode, tempo::TimedTrigger::Mode::PathProgress);
    EXPECT_EQ(window.declaration_id, 2u) << "numbered after the path's own trigger";
    EXPECT_DOUBLE_EQ(window.value, 0.0);
    EXPECT_EQ(window.end_fraction, std::optional<double>{1.0});
    const tempo::TimedTrigger& added = second.timed_triggers[2];
    EXPECT_EQ(added.command, run_trigger.handle());
    EXPECT_EQ(added.mode, tempo::TimedTrigger::Mode::PathProgress);
    EXPECT_EQ(added.declaration_id, 3u) << "numbered in declaration order";
    EXPECT_FALSE(added.end_fraction.has_value());
    EXPECT_DOUBLE_EQ(added.value, 0.75);
    EXPECT_TRUE(merged[0].run_before.empty());
    EXPECT_TRUE(merged[2].run_after.empty());

    const auto path_own = own(path);
    EXPECT_EQ(path_own[1].run_before, (std::vector<tempo::CommandHandle>{path_before.handle()}))
        << "the path itself changed";
    EXPECT_EQ(path_own[1].timed_triggers.size(), 1u);
    EXPECT_EQ(ComposerAccess::occurrence(ComposerAccess::freeze(path), {}),
              ComposerAccess::freeze(path))
        << "a run with no commands drives the path's own legs";
}

TEST_F(RunMergeTest, EndWhenEitherEndsTheLegAndTheShorterGiveUpWins) {
    bool path_check = false;
    bool run_check = false;
    auto path = tempo::Composer::start_at(1, 2, 0);
    path.to(5, 2).end_when([&path_check] { return path_check; }).give_up_after(4);
    tempo::detail::RunCommands run;
    run.at(1);
    run.end_when([&run_check] { return run_check; });
    run.give_up_after(2);
    const tempo::detail::SegmentSpec leg = occurrence(path, run)[0];
    EXPECT_EQ(leg.timeout_s, std::optional<double>(2.0));
    const std::vector<tempo::detail::SegmentSpec> legs{leg};
    tempo::detail::TreeSlots slots(
        std::make_shared<const tempo::detail::TreeSlotLayout>(legs));
    slots.ask(0);
    EXPECT_FALSE(slots.until());
    run_check = true;
    slots.ask(0);
    EXPECT_TRUE(slots.until());
    run_check = false;
    path_check = true;
    slots.ask(0);
    EXPECT_TRUE(slots.until());
}

TEST_F(RunMergeTest, ARunsRecoveryJoinsThePathsOrStandsAloneWithTheLegsDeadline) {
    FakeCommand path_recovery{"path recovery"}, run_recovery{"run recovery"};
    auto alone = tempo::Composer::start_at(1, 2, 0);
    alone.to(5, 2).give_up_after(3);
    tempo::detail::RunCommands run;
    run.at(1);
    run.run_on_failure(run_recovery.handle());
    const tempo::detail::SegmentSpec single = occurrence(alone, run)[0];
    EXPECT_EQ(single.fail_case_fallback, run_recovery.handle());
    EXPECT_EQ(single.fail_case_timeout_s, std::optional<double>(3.0));
    EXPECT_TRUE(ComposerAccess::recovery_members(single.fail_case_fallback).empty());

    auto both = tempo::Composer::start_at(1, 2, 0);
    both.to(5, 2).run_on_failure(path_recovery.handle());
    auto merged = ComposerAccess::occurrence(ComposerAccess::freeze(both), run);
    const auto legs =
        ComposerAccess::new_runtime(merged, tempo::detail::OccurrenceResetPolicy::Authored)
            ->segments_view();
    EXPECT_EQ(ComposerAccess::recovery_members(legs[0].fail_case_fallback),
              (std::vector<tempo::CommandHandle>{path_recovery.handle(), run_recovery.handle()}));
    const auto hooks = ComposerAccess::hooks(merged);
    ASSERT_EQ(hooks.size(), 2u);
    EXPECT_EQ(hooks[0].command, path_recovery.handle());
    EXPECT_EQ(hooks[1].command, run_recovery.handle());
}

TEST_F(RunMergeTest, ARunsCommandsCountTowardTheFootprintItPlansWith) {
    FakeCommand deploy{"deploy"}, spin{"spin"};
    tempo::Tempo::extensions().define("Front", tempo::RobotExtension::front(0.3));
    tempo::Tempo::commands()
        .bind("deploy", deploy.handle(), tempo::CommandEffect::while_running("Front"))
        .bind("spin", spin.handle(), tempo::CommandEffect::while_running("Front"));
    auto path = tempo::Composer::start_at(1, 2, 0);
    path.to(3, 2);
    path.to(5, 2);
    EXPECT_TRUE(own(path)[0].extension.is_none());

    tempo::detail::RunCommands leg_two;
    leg_two.at(2);
    leg_two.run(0, 1, deploy.handle());
    const auto on_leg = occurrence(path, leg_two);
    EXPECT_TRUE(on_leg[0].extension.is_none());
    EXPECT_EQ(on_leg[1].extension, tempo::RobotExtension::front(0.3));

    tempo::detail::RunCommands whole;
    whole.run(0, 1, spin.handle());
    const auto everywhere = occurrence(path, whole);
    EXPECT_EQ(everywhere[0].extension, tempo::RobotExtension::front(0.3));
    EXPECT_EQ(everywhere[1].extension, tempo::RobotExtension::front(0.3));
    EXPECT_TRUE(own(path)[1].extension.is_none()) << "the path itself changed";
}

}  // namespace
