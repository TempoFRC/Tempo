#include <gtest/gtest.h>
#include <cmath>
#include <stdexcept>
#include "tempo/RobotExtension.h"
#include "tempo/CommandEffect.h"
#include "tempo/CommandRegistry.h"
#include "tempo/Facade.h"
#include "tempo/Tempo.h"  // full header: Composer, TempoAuto, GamePack, etc.
#include "internal/ComposerAccess.h"
#include "geometry.h"

using tempo::RobotExtension;

TEST(RobotExtensionUnion, PerDirectionMax) {
    EXPECT_EQ(RobotExtension::rect(0.2, 0.3, 0, 0),
              RobotExtension::front(0.2).united_with(RobotExtension::back(0.3)));
}
// a braced extension is checked like one from a factory, and the refusal
// names the value as Java's and Python's do.
TEST(RobotExtensionUnion, ABracedExtensionIsChecked) {
    EXPECT_EQ(RobotExtension::rect(0.2, 0.3, 0.0, 0.1), (RobotExtension{0.2, 0.3, 0.0, 0.1}));
    EXPECT_THROW((RobotExtension{0.2, std::nan(""), 0.0, 0.0}), std::invalid_argument);
    try {
        RobotExtension{-1.0, 0.0, 0.0, 0.0};
        FAIL() << "a negative extension was taken";
    } catch (const std::invalid_argument& refused) {
        EXPECT_STREQ("front_m must be finite and >= 0; got -1.0", refused.what());
    }
}

// bind takes the command's own address. A pointer to an owner of the command,
// such as a WPILib CommandPtr, does not compile.
namespace {
struct OwnsACommand {
    int* get() const { return nullptr; }
};
template <typename Command>
concept Bindable = requires(tempo::CommandRegistry& registry, Command* command) {
    registry.bind("id", command, tempo::CommandEffect::clear());
};
static_assert(Bindable<int>);
static_assert(!Bindable<OwnsACommand>);
}  // namespace

TEST(RobotExtensionUnion, NoneIsIdentity) {
    auto f = RobotExtension::front(0.2);
    EXPECT_EQ(f, f.united_with(RobotExtension::none()));
    EXPECT_EQ(f, RobotExtension::none().united_with(f));
}
TEST(RobotExtensionUnion, IsNone) {
    EXPECT_TRUE(RobotExtension::none().is_none());
    EXPECT_FALSE(RobotExtension::front(0.2).is_none());
}

using tempo::CommandEffect;

TEST(CommandEffectFactories, CarryKindAndTarget) {
    auto s = CommandEffect::set(RobotExtension::front(0.2));
    EXPECT_EQ(CommandEffect::Kind::Set, s.kind());
    EXPECT_TRUE(s.inline_extension().has_value());
    EXPECT_EQ(RobotExtension::front(0.2), *s.inline_extension());
    EXPECT_FALSE(s.extension_name().has_value());

    auto w = CommandEffect::while_running("Front");
    EXPECT_EQ(CommandEffect::Kind::WhileRunning, w.kind());
    EXPECT_EQ("Front", *w.extension_name());
    EXPECT_FALSE(w.inline_extension().has_value());

    EXPECT_EQ(CommandEffect::Kind::Clear, CommandEffect::clear().kind());
    EXPECT_EQ(CommandEffect::Kind::None, CommandEffect::none().kind());
}

TEST(CommandRegistryResolve, NamedInlineClearDangling) {
    tempo::Tempo::extensions().clear();
    tempo::Tempo::commands().clear();
    tempo::Tempo::extensions().define("Front", RobotExtension::front(0.2));

    int deploy{}, retract{}, dangling{}, unbound{};
    tempo::Tempo::commands()
        .bind("deploy", &deploy, CommandEffect::set("Front"))
        .bind("retract", &retract, CommandEffect::clear())
        .bind("dangling", &dangling, CommandEffect::set("Missing"));

    auto d = tempo::Tempo::commands().effect_for(&deploy);
    ASSERT_TRUE(d.has_value());
    EXPECT_EQ(CommandEffect::Kind::Set, d->kind);
    EXPECT_EQ(RobotExtension::front(0.2), d->ext);

    EXPECT_EQ(CommandEffect::Kind::Clear, tempo::Tempo::commands().effect_for(&retract)->kind);
    EXPECT_EQ(RobotExtension::none(), tempo::Tempo::commands().effect_for(&dangling)->ext);
    EXPECT_FALSE(tempo::Tempo::commands().effect_for(&unbound).has_value());
    EXPECT_EQ(&deploy, tempo::Tempo::commands().get("deploy"));

    tempo::Tempo::extensions().clear();
    tempo::Tempo::commands().clear();
}

// segment inference integration tests

namespace {
const char* kEffPack = R"([meta]
name = "Eff"
year = 2026
schemaVersion = 1
tempoVersion = "^1.0"
[field]
lengthM = 20.0
widthM = 20.0
origin = "alwaysBlue"
[mirroring.alliance]
strategy = "centerRotate"
fieldCenterM = [10.0, 10.0]
[mirroring.naming]
allianceSwaps = []
symmetrySwaps = []
)";
}  // namespace

class CppSegmentInference : public ::testing::Test {
protected:
    void SetUp() override {
        tempo::detail::RobotConfig config;
        config.robot_radius_m = 0.46;
        tempo::Tempo::configure(config);
        tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(kEffPack));
        tempo::Tempo::extensions().define("Front", RobotExtension::front(0.2));
    }
    void TearDown() override { tempo::Tempo::reset_for_testing(); }
};

TEST_F(CppSegmentInference, DuringSetPersistsThenClearReverts) {
    int deploy{}, retract{}, run{};
    tempo::Tempo::commands()
        .bind("deploy", &deploy, CommandEffect::set("Front"))
        .bind("retract", &retract, CommandEffect::clear())
        .bind("run", &run, CommandEffect::while_running("Front"));

    auto auto_ = tempo::Composer::start_at(1.0, 1.0, 0.0)
        .to(Translation2d{2.0, 1.0})
            .run(0, 1, &deploy)       // seg0 -> F
        .to(Translation2d{3.0, 1.0})            // seg1 -> F (carried)
        .to(Translation2d{4.0, 1.0})
            .run_before(&retract)      // seg2 -> none
        .to(Translation2d{5.0, 1.0})
            .run(0, 1, &run)          // seg3 transient -> F
        .to(Translation2d{6.0, 1.0})            // seg4 -> none
        | tempo::detail::new_runtime;

    const auto& s = auto_->segments_view();
    auto F = RobotExtension::front(0.2);
    EXPECT_EQ(F, s[0].extension);
    EXPECT_EQ(F, s[1].extension);
    EXPECT_EQ(RobotExtension::none(), s[2].extension);
    EXPECT_EQ(F, s[3].extension);
    EXPECT_EQ(RobotExtension::none(), s[4].extension);
}

TEST_F(CppSegmentInference, ExplicitWinsAndNoEffectsStaysNone) {
    int deploy{};
    tempo::Tempo::commands().bind("deploy", &deploy, CommandEffect::set("Front"));
    auto auto_ = tempo::Composer::start_at(1.0, 1.0, 0.0)
        .to(Translation2d{2.0, 1.0})
            .extension(RobotExtension::back(0.3))
            .run(0, 1, &deploy)
        | tempo::detail::new_runtime;
    EXPECT_EQ(RobotExtension::back(0.3), auto_->segments_view()[0].extension);
}

TEST_F(CppSegmentInference, AfterPhaseSetPersistsToNextSegment) {
    int deploy{};
    tempo::Tempo::commands().bind("deploy", &deploy, CommandEffect::set("Front"));
    auto auto_ = tempo::Composer::start_at(1.0, 1.0, 0.0)
        .to(Translation2d{2.0, 1.0})
            .run_after(&deploy)       // seg0: deploy runs after
        .to(Translation2d{3.0, 1.0})          // seg1: inherits Front
        | tempo::detail::new_runtime;
    const auto& s = auto_->segments_view();
    EXPECT_EQ(RobotExtension::none(), s[0].extension);
    EXPECT_EQ(RobotExtension::front(0.2), s[1].extension);
}

// lazy resolution, null handles, and multi-effect segments

TEST_F(CppSegmentInference, BindBeforeDefineResolvesOnLookup) {
    // bind "Late" before the extension is defined; lazy resolution must pick it up.
    int cmd{};
    tempo::Tempo::commands().bind("late_cmd", &cmd, CommandEffect::set("Late"));
    // define after bind
    tempo::Tempo::extensions().define("Late", RobotExtension::back(0.3));

    auto r = tempo::Tempo::commands().effect_for(&cmd);
    ASSERT_TRUE(r.has_value());
    EXPECT_EQ(CommandEffect::Kind::Set, r->kind);
    EXPECT_EQ(RobotExtension::back(0.3), r->ext);
}

TEST_F(CppSegmentInference, NullptrCommandBindIsNoOp) {
    // Binding nullptr must be silently ignored; effect_for(nullptr) returns nullopt.
    tempo::Tempo::commands().bind("null_cmd", nullptr, CommandEffect::set("Front"));
    EXPECT_FALSE(tempo::Tempo::commands().effect_for(nullptr).has_value());
}

// a null command handle is refused at the verb, as Java (NullPointerException)
// and Python (ValueError) refuse it: bound, it would count as a placeholder
// the wrapper cannot schedule, or a trigger that fires nothing.
TEST_F(CppSegmentInference, NullCommandHandleIsRejectedByEveryVerb) {
    auto leg = [] {
        return tempo::Composer::start_at(1.0, 1.0, 0.0).to(Translation2d{2.0, 1.0});
    };
    EXPECT_THROW(leg().run(tempo::Condition::progress(0.5), nullptr), std::invalid_argument);
    EXPECT_THROW(leg().run_before(nullptr), std::invalid_argument);
    EXPECT_THROW(leg().run(0, 1, nullptr), std::invalid_argument);
    EXPECT_THROW(leg().run_after(nullptr), std::invalid_argument);
    EXPECT_THROW(leg().give_up_after(1.0).run_on_failure(nullptr), std::invalid_argument);
}

// a segment whose only command is a whileRunning one attached with run_before
// or run_after leaves both that segment and the next inferred as none(): the
// extension is out only while the command runs, which is not while driving.
TEST_F(CppSegmentInference, WhileRunningBeforeDoesNotPersist) {
    int cmd{};
    tempo::Tempo::commands().bind("transient", &cmd, CommandEffect::while_running("Front"));
    auto auto_ = tempo::Composer::start_at(1.0, 1.0, 0.0)
        .to(Translation2d{2.0, 1.0})
            .run_before(&cmd)
        .to(Translation2d{3.0, 1.0})
        | tempo::detail::new_runtime;
    const auto& s = auto_->segments_view();
    EXPECT_EQ(RobotExtension::none(), s[0].extension);
    EXPECT_EQ(RobotExtension::none(), s[1].extension);
}

TEST_F(CppSegmentInference, WhileRunningAfterDoesNotPersist) {
    int cmd{};
    tempo::Tempo::commands().bind("transient", &cmd, CommandEffect::while_running("Front"));
    auto auto_ = tempo::Composer::start_at(1.0, 1.0, 0.0)
        .to(Translation2d{2.0, 1.0})
            .run_after(&cmd)
        .to(Translation2d{3.0, 1.0})
        | tempo::detail::new_runtime;
    const auto& s = auto_->segments_view();
    EXPECT_EQ(RobotExtension::none(), s[0].extension);
    EXPECT_EQ(RobotExtension::none(), s[1].extension);
}

TEST_F(CppSegmentInference, MultipleDuringSetUnion) {
    // two run_during commands on one segment: set(front 0.2) + set(back 0.3) -> rect(0.2, 0.3, 0, 0).
    int cmd_front{}, cmd_back{};
    tempo::Tempo::commands()
        .bind("set_front", &cmd_front, CommandEffect::set(RobotExtension::front(0.2)))
        .bind("set_back",  &cmd_back,  CommandEffect::set(RobotExtension::back(0.3)));
    auto auto_ = tempo::Composer::start_at(1.0, 1.0, 0.0)
        .to(Translation2d{2.0, 1.0})
            .run(0, 1, &cmd_front).run(0, 1, &cmd_back)
        | tempo::detail::new_runtime;
    EXPECT_EQ(RobotExtension::rect(0.2, 0.3, 0.0, 0.0),
              auto_->segments_view()[0].extension);
}
