#include <gtest/gtest.h>

#include <chrono>
#include <stdexcept>
#include <type_traits>
#include <typeinfo>
#include <utility>

#include "tempo/Setlist.h"
#include "tempo/Tempo.h"
#include "internal/ComposerAccess.h"
#include "internal/SetlistAccess.h"
#include "test_time.h"
#include "geometry.h"

namespace {
struct Unsupported {};
static_assert(std::is_default_constructible_v<tempo::Setlist>);
static_assert(!std::is_constructible_v<tempo::Setlist, std::string>);
static_assert(std::is_same_v<decltype(tempo::Setlist::named("Auto")), tempo::Setlist>);
static_assert(tempo::detail::SetlistStep<tempo::Composer&>);
static_assert(tempo::detail::SetlistStep<tempo::Setlist&>);
static_assert(tempo::detail::SetlistStep<tempo::DriveStep&>);
static_assert(!tempo::detail::SetlistStep<Unsupported>);
// a Setlist retains a path or Setlist and locks a step it is given, so a const
// one is refused where it is passed.
static_assert(!tempo::detail::SetlistStep<const tempo::Composer&>);
static_assert(!tempo::detail::SetlistStep<const tempo::Setlist&>);
static_assert(!tempo::detail::SetlistStep<const tempo::DriveStep&>);
template <typename T>
concept TakesAConstPath = requires(T& list, const tempo::Composer& path) {
    list.parallel(path, path);
};
static_assert(!TakesAConstPath<tempo::Setlist>);

// steps may be temporaries: a path, a Setlist and Step::drive(...) built in place.
static_assert(requires(tempo::Setlist& list, tempo::Composer& path, tempo::CommandHandle command) {
    list.parallel(tempo::Step::drive(path).at(1).run(tempo::Condition::progress(0.5), command),
                  tempo::Setlist::named("x").drive(path));
    list.sequence(tempo::Composer::start_at(0, 0, 0).to(1, 0),
                  tempo::Step::drive(tempo::Composer::start_at(0, 0, 0).to(1, 0)));
    list.deadline(tempo::Setlist::named("leader").drive(path), tempo::Step::drive(path));
    list.when([] { return true; }, tempo::Setlist::named("yes")).otherwise(tempo::Step::drive(path));
    list.then(tempo::Setlist::named("nested"));
});

// one branch, and no other reactive grammar: the static `sequence(name)`
// factory, loops, repeats, conditions, states and transitions are absent.
template <typename T>
concept HasSequenceFactory = requires { T::sequence(std::string{}); };
template <typename T>
concept HasRepeat = requires(T& list) { list.repeat(); };
template <typename T>
concept HasLoop = requires(T& list) { list.loop(); };
template <typename T>
concept HasUntil = requires(T& list) { list.until([] { return true; }); };
template <typename T>
concept HasTransition = requires(T& list) { list.transition(); };
template <typename T>
concept HasCondition = requires(T& list) { list.condition([] { return true; }); };
template <typename T>
concept HasState = requires(T& list) { list.state(std::string{}); };
static_assert(requires(tempo::Setlist& list, tempo::Composer& path) {
    list.when([] { return true; }, path).otherwise(path);
});
static_assert(!HasSequenceFactory<tempo::Setlist>);
static_assert(!HasRepeat<tempo::Setlist>);
static_assert(!HasLoop<tempo::Setlist>);
static_assert(!HasUntil<tempo::Setlist>);
static_assert(!HasTransition<tempo::Setlist>);
static_assert(!HasCondition<tempo::Setlist>);
static_assert(!HasState<tempo::Setlist>);
// a path is drive(...), never then(...), and a Setlist is then(...), never drive(...).
template <typename T>
concept ThensAPath = requires(T& list, tempo::Composer& path) { list.then(path); };
template <typename T>
concept DrivesASetlist = requires(T& list, T& other) { list.drive(other); };
static_assert(!ThensAPath<tempo::Setlist>);
static_assert(!DrivesASetlist<tempo::Setlist>);

// steps are then(...), wait(time) and at(n); the one-argument step run(...),
// wait_seconds(...) and leg(n) are gone.
template <typename T>
concept HasRunStep = requires(T& list) { list.run([] {}); };
template <typename T>
concept HasWaitSeconds = requires(T& list) { list.wait_seconds(1.0); };
template <typename T>
concept HasLeg = requires(T& list) { list.leg(1); };
template <typename T, typename Time>
concept WaitsOn = requires(T& list, Time time) { list.wait(time); };
static_assert(requires(tempo::Setlist& list, tempo::Setlist& nested) {
    list.then([] {}).wait(tempo_test::Seconds{0.5}).then(nested);
    list.at(1);
});
static_assert(requires(tempo::DriveStep& step) { step.at(1); });
static_assert(!HasRunStep<tempo::Setlist>);
static_assert(!HasWaitSeconds<tempo::Setlist>);
static_assert(!HasLeg<tempo::Setlist>);
static_assert(!HasLeg<tempo::DriveStep>);
static_assert(WaitsOn<tempo::Setlist, tempo_test::Seconds>);
static_assert(WaitsOn<tempo::Setlist, std::chrono::milliseconds>);
static_assert(tempo::detail::SetlistTime<std::chrono::milliseconds>);
// a bare number reaches only the overload whose static_assert names a time;
// tests/compile_fail/wait_takes_a_time.cpp checks its text.
static_assert(!tempo::detail::SetlistTime<double>);
static_assert(!tempo::detail::SetlistTime<int>);

class FakeDefinition final {};

auto opaque(const void* identity,
        std::optional<std::vector<const void*>> requirements = std::vector<const void*>{},
        std::optional<bool> drive = false) {
    return tempo::detail::SetlistAccess::make_opaque(
        std::make_shared<FakeDefinition>(), identity, std::move(requirements), drive);
}

constexpr const char* kTransactionPack = R"toml(
[meta]
name = "Transaction"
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

class TransactionSetlistTest : public ::testing::Test {
protected:
    void SetUp() override {
        tempo::detail::RobotConfig config;
        config.robot_radius_m = 0.2;
        tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(kTransactionPack));
        tempo::Tempo::configure(config);
        // these tests make several Setlists under one name.
        tempo::TempoAutos::auto_register(false);
    }
    void TearDown() override { tempo::Tempo::reset_for_testing(); }
};

tempo::Setlist composer_source_survivor() {
    auto composer = tempo::Composer::start_at(0, 0, 0).to(Pose2d{1, 0, 0});
    auto parent = tempo::Setlist::named("Composer source survivor");
    parent.drive(composer);
    return parent;
}

TEST(SetlistTest, TypedGroupsWaitsAndSequentialIdentityFreeze) {
    int command = 0;
    auto list = tempo::Setlist::named("Typed");
    tempo::detail::SetlistAccess::run(list, opaque(&command));
    list.wait(tempo_test::Seconds{0.25});
    tempo::detail::SetlistAccess::run(list, opaque(&command));
    auto frozen = tempo::detail::SetlistAccess::freeze(list);
    ASSERT_EQ(tempo::detail::SetlistAccess::children(
                  *tempo::detail::SetlistAccess::root(*frozen)).size(), 3u);
    EXPECT_THROW(list.wait(tempo_test::Seconds{1.0}), std::logic_error);
}

TEST(SetlistTest, ConcurrentConflictAndMissingMetadataFailClosed) {
    int command = 0;
    int requirement = 0;
    auto conflict = tempo::Setlist::named("Conflict");
    conflict.parallel(
        opaque(&command, std::vector<const void*>{&requirement}),
        opaque(&command, std::vector<const void*>{&requirement}));
    EXPECT_THROW(tempo::detail::SetlistAccess::freeze(conflict), std::invalid_argument);

    int a = 1, b = 2;
    auto unknown = tempo::Setlist::named("Unknown");
    unknown.race(opaque(&a, std::nullopt, std::nullopt), opaque(&b));
    EXPECT_THROW(tempo::detail::SetlistAccess::freeze(unknown), std::invalid_argument);
}

TEST(SetlistTest, DeferredDriveMetadataResolvesAtFreezeAndRemainsRetryable) {
    constexpr const char* pack = R"toml(
[meta]
name = "Deferred"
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
    bool configured = false;
    int command_identity = 0;
    auto deferred = [&] {
        auto runnable = tempo::detail::SetlistAccess::make_opaque(
            std::make_shared<FakeDefinition>(), &command_identity,
            std::vector<const void*>{&command_identity}, std::nullopt);
        runnable.resolve_metadata = [&] {
            if (!configured) throw std::runtime_error("drive mapping unavailable");
            return tempo::detail::OpaqueMetadata{
                std::vector<const void*>{
                    &command_identity, tempo::detail::SetlistAccess::drive_requirement_token()},
                true, true, tempo::detail::InterruptionBehavior::CancelSelf};
        };
        return runnable;
    };

    auto drive = tempo::Composer::start_at(0, 0, 0).to(Pose2d{1, 0, 0});
    auto conflict = tempo::Setlist::named("Deferred concurrent drive");
    conflict.parallel(drive, deferred());
    EXPECT_THROW(tempo::detail::SetlistAccess::freeze(conflict), std::runtime_error);
    configured = true;
    EXPECT_THROW(tempo::detail::SetlistAccess::freeze(conflict), std::invalid_argument);

    auto first = tempo::Composer::start_at(0, 0, 0).to(Pose2d{1, 0, 0});
    auto second = tempo::Composer::start_at(1, 0, 0).to(Pose2d{2, 0, 0});
    auto sequential = tempo::Setlist::named("Deferred route break");
    sequential.drive(first);
    tempo::detail::SetlistAccess::run(sequential, deferred());
    sequential.drive(second);
    // the resolved drive ownership is kept on the step, which marks the heading
    // as counting when it runs; the join itself is decided on the robot.
    const auto frozen = tempo::detail::SetlistAccess::freeze(sequential);
    const auto& steps = tempo::detail::SetlistAccess::children(
        *tempo::detail::SetlistAccess::root(*frozen));
    ASSERT_EQ(steps.size(), 3u);
    EXPECT_TRUE(*tempo::detail::SetlistAccess::opaque(*steps[1]).drive_owning);
    EXPECT_EQ(tempo::detail::SetlistAccess::kind(*steps[2]),
              tempo::detail::SetlistAccess::NodeKind::Composer);
    tempo::Tempo::reset_for_testing();
}

TEST(SetlistTest, DirectSchedulingCancelsOnlyThisDefinitionAndRepeatsFreshly) {
    int command = 0;
    int schedules = 0;
    const void* active = nullptr;
    tempo::detail::install_direct_scheduler({
        [&](std::shared_ptr<const void> definition, tempo::detail::RunnableKind kind,
            tempo::detail::OccurrenceResetPolicy) {
            EXPECT_EQ(kind, tempo::detail::RunnableKind::Setlist);
            ++schedules;
            active = definition.get();
        },
        [&](const void* definition) {
            if (active == definition) active = nullptr;
        },
        [&](const void* definition) {
            return active == definition;
        }});
    auto list = tempo::Setlist::named("Direct");
    tempo::detail::SetlistAccess::run(list, opaque(&command));
    list.schedule();
    list.schedule();
    EXPECT_EQ(schedules, 2);
    EXPECT_TRUE(list.is_scheduled());
    list.cancel();
    EXPECT_FALSE(list.is_scheduled());
    tempo::detail::reset_direct_scheduler_for_testing();
}

tempo::Setlist nested_survivor() {
    static int static_identity = 0;
    auto nested = tempo::Setlist::named("ShortLivedChild");
    tempo::detail::SetlistAccess::run(nested, opaque(&static_identity));
    auto parent = tempo::Setlist::named("SurvivingParent");
    parent.then(nested);
    return parent;
}

TEST(SetlistTest, FrozenNestedDefinitionSurvivesSourceDestruction) {
    auto parent = nested_survivor();
    EXPECT_NO_THROW(tempo::detail::SetlistAccess::freeze(parent));
}

TEST_F(TransactionSetlistTest, FrozenParentPreflightsEveryComposerEntryBeforePreparation) {
    int identity = 0;
    auto frozen_parent = [&] {
        auto value = tempo::Setlist::named("Frozen parent");
        tempo::detail::SetlistAccess::run(value, opaque(&identity));
        tempo::detail::SetlistAccess::freeze(value);
        return value;
    };
    auto assert_child_survives = [](tempo::Composer& child) {
        EXPECT_NO_THROW(child.to(Translation2d{2, 0}));
    };

    auto run_parent = frozen_parent();
    auto run_child = tempo::Composer::start_at(0, 0, 0).to(Translation2d{1, 0});
    EXPECT_THROW(run_parent.drive(run_child), std::logic_error);
    assert_child_survives(run_child);

    auto parallel_parent = frozen_parent();
    auto parallel_a = tempo::Composer::start_at(0, 0, 0).to(Translation2d{1, 0});
    auto parallel_b = tempo::Composer::start_at(0, 1, 0).to(Translation2d{1, 1});
    EXPECT_THROW(parallel_parent.parallel(parallel_a, parallel_b), std::logic_error);
    assert_child_survives(parallel_a);
    assert_child_survives(parallel_b);

    auto race_parent = frozen_parent();
    auto race_a = tempo::Composer::start_at(0, 0, 0).to(Translation2d{1, 0});
    auto race_b = tempo::Composer::start_at(0, 1, 0).to(Translation2d{1, 1});
    EXPECT_THROW(race_parent.race(race_a, race_b), std::logic_error);
    assert_child_survives(race_a);
    assert_child_survives(race_b);

    auto deadline_parent = frozen_parent();
    auto deadline_a = tempo::Composer::start_at(0, 0, 0).to(Translation2d{1, 0});
    auto deadline_b = tempo::Composer::start_at(0, 1, 0).to(Translation2d{1, 1});
    EXPECT_THROW(deadline_parent.deadline(deadline_a, deadline_b), std::logic_error);
    assert_child_survives(deadline_a);
    assert_child_survives(deadline_b);
}

TEST_F(TransactionSetlistTest, LateFailurePublishesNoComposerOrNestedParticipant) {
    bool metadata_ready = false;
    int identity = 0;
    auto failing = opaque(&identity, std::vector<const void*>{&identity}, std::nullopt);
    failing.resolve_metadata = [&] {
        if (!metadata_ready) throw std::runtime_error("metadata unavailable");
        return tempo::detail::OpaqueMetadata{
            std::vector<const void*>{&identity}, false, true,
            tempo::detail::InterruptionBehavior::CancelSelf};
    };
    auto child = tempo::Composer::start_at(0, 0, 0).to(Translation2d{1, 0});
    auto nested = tempo::Setlist::named("Transactional nested");
    nested.drive(child);
    auto outer = tempo::Setlist::named("Transactional outer");
    outer.then(nested);
    tempo::detail::SetlistAccess::run(outer, std::move(failing));

    EXPECT_THROW(tempo::detail::SetlistAccess::freeze(outer), std::runtime_error);
    EXPECT_NO_THROW(child.to(Translation2d{2, 0}));
    EXPECT_NO_THROW(nested.wait(tempo_test::Seconds{0.1}));
    EXPECT_NO_THROW(outer.wait(tempo_test::Seconds{0.1}));
}

TEST_F(TransactionSetlistTest, SuccessfulGraphCommitFreezesAllSharedParticipantsOnce) {
    auto shared = tempo::Composer::start_at(0, 0, 0).to(Pose2d{0, 0, 0});
    auto nested = tempo::Setlist::named("Shared transactional nested");
    nested.drive(shared);
    auto outer = tempo::Setlist::named("Shared transactional outer");
    outer.then(nested).then(nested);
    EXPECT_NO_THROW(tempo::detail::SetlistAccess::freeze(outer));
    EXPECT_THROW(shared.to(Translation2d{1, 0}), std::logic_error);
    EXPECT_THROW(nested.wait(tempo_test::Seconds{0.1}), std::logic_error);
    EXPECT_THROW(outer.wait(tempo_test::Seconds{0.1}), std::logic_error);

    auto surviving = composer_source_survivor();
    EXPECT_NO_THROW(tempo::detail::SetlistAccess::freeze(surviving));
}

TEST_F(TransactionSetlistTest, ComposerCaptureUsesFinalPayloadAndTruthfulRoute) {
    auto captured = tempo::Composer::start_at(0, 0, 0).to(Pose2d{1, 0, 0});
    auto following = tempo::Composer::start_at(2, 0, 0).to(Pose2d{3, 0, 0});
    auto list = tempo::Setlist::named("Freeze-time payload");
    list.drive(captured);
    captured.to(Pose2d{2, 0, 0});
    list.drive(following);

    auto frozen = tempo::detail::SetlistAccess::freeze(list);
    const auto& children = tempo::detail::SetlistAccess::children(
        *tempo::detail::SetlistAccess::root(*frozen));
    ASSERT_EQ(children.size(), 2u);
    const auto& definition = tempo::detail::SetlistAccess::composer(*children.front());
    auto runtime = tempo::detail::ComposerAccess::new_runtime(
        definition, tempo::detail::OccurrenceResetPolicy::Authored);
    ASSERT_EQ(runtime->segment_count(), 2);
    EXPECT_DOUBLE_EQ(runtime->segments_view().back().target.x_m, 2.0);
    EXPECT_DOUBLE_EQ(
        tempo::detail::ComposerAccess::route_section(definition).final_translation.x_m, 2.0);
}

TEST_F(TransactionSetlistTest, SharedComposerFreezesCompletelyWhenAFreezesBeforeB) {
    auto shared = tempo::Composer::start_at(0, 0, 0).to(Pose2d{1, 0, 0});
    auto a = tempo::Setlist::named("Freeze A first");
    auto b = tempo::Setlist::named("Freeze B second");
    a.drive(shared);
    b.drive(shared);
    shared.to(Pose2d{2, 0, 0});

    auto frozen_a = tempo::detail::SetlistAccess::freeze(a);
    auto frozen_b = tempo::detail::SetlistAccess::freeze(b);
    const auto& a_definition = tempo::detail::SetlistAccess::composer(
        *tempo::detail::SetlistAccess::children(
            *tempo::detail::SetlistAccess::root(*frozen_a)).front());
    const auto& b_definition = tempo::detail::SetlistAccess::composer(
        *tempo::detail::SetlistAccess::children(
            *tempo::detail::SetlistAccess::root(*frozen_b)).front());
    EXPECT_EQ(a_definition.get(), b_definition.get());
    auto runtime = tempo::detail::ComposerAccess::new_runtime(
        a_definition, tempo::detail::OccurrenceResetPolicy::Authored);
    EXPECT_EQ(runtime->segment_count(), 2);
    EXPECT_DOUBLE_EQ(
        tempo::detail::ComposerAccess::route_section(a_definition).final_translation.x_m, 2.0);
    EXPECT_THROW(shared.to(Translation2d{3, 0}), std::logic_error);
}

TEST_F(TransactionSetlistTest, SharedComposerFreezesCompletelyWhenBFreezesBeforeA) {
    auto shared = tempo::Composer::start_at(0, 0, 0).to(Pose2d{1, 0, 0});
    auto a = tempo::Setlist::named("Freeze A second");
    auto b = tempo::Setlist::named("Freeze B first");
    a.drive(shared);
    b.drive(shared);
    shared.to(Pose2d{2, 0, 0});

    auto frozen_b = tempo::detail::SetlistAccess::freeze(b);
    auto frozen_a = tempo::detail::SetlistAccess::freeze(a);
    const auto& b_definition = tempo::detail::SetlistAccess::composer(
        *tempo::detail::SetlistAccess::children(
            *tempo::detail::SetlistAccess::root(*frozen_b)).front());
    const auto& a_definition = tempo::detail::SetlistAccess::composer(
        *tempo::detail::SetlistAccess::children(
            *tempo::detail::SetlistAccess::root(*frozen_a)).front());
    EXPECT_EQ(b_definition.get(), a_definition.get());
    auto runtime = tempo::detail::ComposerAccess::new_runtime(
        b_definition, tempo::detail::OccurrenceResetPolicy::Authored);
    EXPECT_EQ(runtime->segment_count(), 2);
    EXPECT_DOUBLE_EQ(
        tempo::detail::ComposerAccess::route_section(b_definition).final_translation.x_m, 2.0);
    EXPECT_THROW(shared.to(Translation2d{3, 0}), std::logic_error);
}

TEST_F(TransactionSetlistTest, CapturedComposerPayloadSurvivesMoveAndSourceDestruction) {
    auto parent = tempo::Setlist::named("Moved Composer source");
    {
        auto source = tempo::Composer::start_at(0, 0, 0).to(Pose2d{1, 0, 0});
        parent.drive(source);
        source.to(Pose2d{2, 0, 0});
        auto moved = std::move(source);
        moved.to(Pose2d{3, 0, 0});
    }

    auto frozen = tempo::detail::SetlistAccess::freeze(parent);
    const auto& definition = tempo::detail::SetlistAccess::composer(
        *tempo::detail::SetlistAccess::children(
            *tempo::detail::SetlistAccess::root(*frozen)).front());
    auto runtime = tempo::detail::ComposerAccess::new_runtime(
        definition, tempo::detail::OccurrenceResetPolicy::Authored);
    ASSERT_EQ(runtime->segment_count(), 3);
    EXPECT_DOUBLE_EQ(runtime->segments_view().back().target.x_m, 3.0);

    // a leg opened after run(...) and left open is still captured: the open leg
    // lives on the shared AuthorState, and freezing commits it rather than
    // dropping the leg the author wrote.
    auto late_parent = tempo::Setlist::named("Leg opened after capture");
    {
        auto source = tempo::Composer::start_at(0, 0, 0).to(Pose2d{1, 0, 0});
        late_parent.drive(source);
        source.to(Translation2d{2, 0});
    }
    auto late_frozen = tempo::detail::SetlistAccess::freeze(late_parent);
    const auto& late_definition = tempo::detail::SetlistAccess::composer(
        *tempo::detail::SetlistAccess::children(
            *tempo::detail::SetlistAccess::root(*late_frozen)).front());
    auto late_runtime = tempo::detail::ComposerAccess::new_runtime(
        late_definition, tempo::detail::OccurrenceResetPolicy::Authored);
    EXPECT_EQ(late_runtime->segment_count(), 2);
}

// a Setlist built in one expression and held with auto&& is a value, not a
// reference to the temporary the expression made.
TEST_F(TransactionSetlistTest, ASetlistHeldWithAutoRefRefIsAValue) {
    static_assert(std::is_same_v<decltype(std::declval<tempo::Setlist>().wait(tempo_test::Seconds{1.0})),
                                 tempo::Setlist>);
    auto path = tempo::Composer::start_at(0, 0, 0).to(Pose2d{1, 0, 0});
    auto&& list = tempo::Setlist::named("Held").drive(path);
    static_assert(std::is_same_v<decltype(list), tempo::Setlist&&>);
    EXPECT_NO_THROW(list.at(1));
    EXPECT_NO_THROW(list.wait(tempo_test::Seconds{0.1}));
    auto frozen = tempo::detail::SetlistAccess::freeze(list);
    EXPECT_EQ(tempo::detail::SetlistAccess::children(
                  *tempo::detail::SetlistAccess::root(*frozen)).size(), 2u);
}

TEST(SetlistTest, CyclicPreparationPublishesNothing) {
    auto left = tempo::Setlist::named("Cycle left");
    auto right = tempo::Setlist::named("Cycle right");
    left.then(right);
    right.then(left);
    // every freeze of the loop names it, the first and any after it.
    for (tempo::Setlist* list : {&left, &left, &right}) {
        try {
            tempo::detail::SetlistAccess::freeze(*list);
            ADD_FAILURE() << "a cyclic Setlist froze";
        } catch (const std::logic_error& error) {
            EXPECT_EQ(typeid(error), typeid(std::logic_error));
            EXPECT_STREQ(error.what(), "cyclic Setlist nesting is not allowed");
        }
    }
    EXPECT_NO_THROW(left.wait(tempo_test::Seconds{0.1}));
    EXPECT_NO_THROW(right.wait(tempo_test::Seconds{0.1}));
}
}  // namespace
