// Setlists in the auto registry: they list in the order they are made, a
// chooser's default is named where the chooser is built, a second Setlist under
// a taken name with other content is refused as the registry is read without
// touching the first, a blank name never
// enters the registry, and the registry holds the Setlist itself, so its freeze
// takes the latest legs of the paths it drives.

#include <gtest/gtest.h>

#include <array>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "fake_chooser.h"
#include "internal/ComposerAccess.h"
#include "internal/SetlistAccess.h"
#include "setlist_harness.h"
#include "test_time.h"
#include "tempo/TempoAutos.h"
#include "geometry.h"

namespace {

using tempo::TempoAutos;
using tempo::detail::AutoRegistry;

class FakeDefinition final {};

auto step(const void* id) {
    return tempo::detail::SetlistAccess::make_opaque(std::make_shared<FakeDefinition>(), id,
                                                     std::vector<const void*>{}, false);
}

class SetlistRegistryTest : public ::testing::Test {
protected:
    void SetUp() override {
        tempo::detail::RobotConfig config;
        config.robot_radius_m = 0.2;
        tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(setlist_test::kPack));
        tempo::Tempo::configure(config);
    }
    void TearDown() override { tempo::Tempo::reset_for_testing(); }
};

TEST_F(SetlistRegistryTest, PreservesDeclarationOrderAndDefault) {
    int a = 0, b = 0;
    tempo::Setlist safe = tempo::Setlist::named("Safe");
    tempo::detail::SetlistAccess::run(safe, step(&a));
    tempo::Setlist aggressive = tempo::Setlist::named("Aggressive");
    tempo::detail::SetlistAccess::run(aggressive, step(&b));
    // the default is named where the chooser is built, not flagged on a Setlist.
    auto_registry_test::FakeChooser chooser;
    auto_registry_test::build(chooser, &safe);
    EXPECT_EQ(AutoRegistry::options_for_testing(&chooser),
              (std::vector<std::string>{"Safe", "Aggressive"}));
    EXPECT_EQ(chooser.selected(), &safe);
    EXPECT_EQ(TempoAutos::all(), (std::vector<tempo::Auto*>{&safe, &aggressive}));
}

TEST_F(SetlistRegistryTest, ADuplicateNameIsRefusedAndADefaultMustBeRegistered) {
    int a = 0, b = 0;
    tempo::Setlist one = tempo::Setlist::named("Same");
    tempo::detail::SetlistAccess::run(one, step(&a));
    tempo::Setlist two = tempo::Setlist::named("Same");
    tempo::detail::SetlistAccess::run(two, step(&b));
    EXPECT_THROW(TempoAutos::names(), std::logic_error);
    EXPECT_EQ(TempoAutos::get("Same"), &one);

    // a Setlist kept out of the registry cannot be a chooser's default.
    TempoAutos::auto_register(false);
    tempo::Setlist stale = tempo::Setlist::named("Stale");
    auto_registry_test::FakeChooser chooser;
    EXPECT_THROW(auto_registry_test::build(chooser, &stale), std::invalid_argument);
}

TEST_F(SetlistRegistryTest, BlankNameMatrixNeverEntersRegistry) {
    constexpr std::array<const char*, 4> invalid_names{"", "   ", "\t", "\n"};
    for (const char* name : invalid_names) {
        EXPECT_THROW(tempo::Setlist::named(name), std::invalid_argument) << name;
    }
    EXPECT_TRUE(TempoAutos::names().empty());
}

TEST_F(SetlistRegistryTest, ARefusedNameLeavesEarlierSetlistsAuthorable) {
    int identity = 0;
    tempo::Setlist child = tempo::Setlist::named("Registry child");
    tempo::detail::SetlistAccess::run(child, step(&identity));
    tempo::Setlist valid = tempo::Setlist::named("Registry valid");
    valid.then(child);
    tempo::Setlist twin = tempo::Setlist::named("Registry child");
    // the second auto under the name waits, and freezes nothing while it does.
    EXPECT_NO_THROW(child.wait(tempo_test::Seconds{0.1}));
    EXPECT_NO_THROW(valid.wait(tempo_test::Seconds{0.1}));
    EXPECT_THROW(TempoAutos::names(), std::logic_error);
    EXPECT_EQ(TempoAutos::names(),
              (std::vector<std::string>{"Registry child", "Registry valid"}));
}

TEST_F(SetlistRegistryTest, ARegisteredSetlistFreezesTheLatestComposerPayload) {
    auto latest = tempo::Composer::start_at(0, 0, 0).to(Pose2d{1, 0, 0});
    tempo::Setlist valid = tempo::Setlist::named("Latest registry payload");
    valid.drive(latest);
    latest.to(Pose2d{2, 0, 0});
    auto* registered = dynamic_cast<tempo::Setlist*>(TempoAutos::get("Latest registry payload"));
    ASSERT_EQ(registered, &valid);
    const auto frozen = tempo::detail::SetlistAccess::freeze(*registered);
    const auto& root = tempo::detail::SetlistAccess::root(*frozen);
    const auto& definition = tempo::detail::SetlistAccess::composer(
        *tempo::detail::SetlistAccess::children(*root).front());
    auto runtime = tempo::detail::ComposerAccess::new_runtime(
        definition, tempo::detail::OccurrenceResetPolicy::Authored);
    EXPECT_EQ(runtime->segment_count(), 2);
    EXPECT_DOUBLE_EQ(
        tempo::detail::ComposerAccess::route_section(definition).final_translation.x_m, 2.0);
    EXPECT_THROW(latest.to(Translation2d{3, 0}), std::logic_error);
}

}  // namespace
