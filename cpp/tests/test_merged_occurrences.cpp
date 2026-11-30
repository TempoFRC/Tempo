// the planning input of a route occurrence that carries a Setlist run's own
// commands, pinned by the fixture the Java and Python bindings check as well:
// each merged leg's hooks, triggers, end and give-up settings, failure
// deadline and inferred footprint as the core receives them, and the
// footprint of the run's connecting drive. Mirrors Java
// MergedOccurrenceConformanceTest.

#include <gtest/gtest.h>

#include <fstream>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "tempo/CommandEffect.h"
#include "tempo/Composer.h"
#include "tempo/Setlist.h"
#include "tempo/Tempo.h"
#include "tempo/TempoAuto.h"
#include "internal/ComposerAccess.h"
#include "geometry.h"

namespace {

using json = nlohmann::json;
using tempo::detail::ComposerAccess;

class MergedOccurrenceConformanceTest : public ::testing::Test {
protected:
    void TearDown() override {
        tempo::Tempo::commands().clear();
        tempo::Tempo::extensions().clear();
        tempo::Tempo::reset_for_testing();
    }

    tempo::CommandHandle command(const std::string& name) { return &commands_.at(name); }

    std::vector<tempo::CommandHandle> named(const json& scope, const std::string& key) {
        std::vector<tempo::CommandHandle> handles;
        if (!scope.contains(key)) return handles;
        for (const auto& name : scope.at(key)) handles.push_back(command(name.get<std::string>()));
        return handles;
    }

    struct Trigger {
        tempo::Condition condition;
        tempo::CommandHandle command;
        std::optional<double> to;
    };

    std::vector<Trigger> triggers(const json& scope) {
        std::vector<Trigger> result;
        if (!scope.contains("run")) return result;
        for (const auto& trigger : scope.at("run")) {
            const tempo::Condition condition =
                trigger.contains("from")
                    ? tempo::Condition::progress(trigger.at("from").get<double>())
                : trigger.contains("progress")
                    ? tempo::Condition::progress(trigger.at("progress").get<double>())
                    : tempo::Condition::match_time(trigger.at("matchTime").get<double>());
            std::optional<double> to;
            if (trigger.contains("to")) to = trigger.at("to").get<double>();
            result.push_back({condition, command(trigger.at("command").get<std::string>()), to});
        }
        return result;
    }

    /// the case's path, each leg's own commands applied in the fixture's order.
    tempo::Composer path(const json& item, const json& order) {
        const auto& start = item.at("start");
        auto composer = tempo::Composer::start_at(start.at(0).get<double>(), start.at(1).get<double>(), start.at(2).get<double>());
        for (const auto& leg : item.at("legs")) {
            composer.to(leg.at("target").at(0).get<double>(),
                        leg.at("target").at(1).get<double>());
            for (const auto& key : order) {
                const std::string hook = key.get<std::string>();
                if (hook == "runBefore") {
                    for (auto handle : named(leg, hook)) composer.run_before(handle);
                } else if (hook == "run") {
                    for (const Trigger& trigger : triggers(leg)) {
                        if (trigger.to) {
                            composer.run(trigger.condition.trigger_value(), *trigger.to,
                                         trigger.command);
                        } else {
                            composer.run(trigger.condition, trigger.command);
                        }
                    }
                } else if (hook == "runAfter") {
                    for (auto handle : named(leg, hook)) composer.run_after(handle);
                } else if (hook == "endWhen" && leg.contains(hook)) {
                    composer.end_when([] { return false; });
                } else if (hook == "giveUpAfterS" && leg.contains(hook)) {
                    composer.give_up_after(leg.at(hook).get<double>());
                } else if (hook == "runOnFailure" && leg.contains(hook)) {
                    composer.run_on_failure(command(leg.at(hook).get<std::string>()));
                }
            }
        }
        return composer;
    }

    /// one scope of the run's commands.
    void apply(tempo::detail::RunCommands& run, const json& scope) {
        for (auto handle : named(scope, "runBefore")) run.run_before(handle);
        for (const Trigger& trigger : triggers(scope)) {
            if (trigger.to) {
                run.run(trigger.condition.trigger_value(), *trigger.to, trigger.command);
            } else {
                run.run(trigger.condition, trigger.command);
            }
        }
        for (auto handle : named(scope, "runAfter")) run.run_after(handle);
        if (scope.contains("endWhen")) run.end_when([] { return false; });
        if (scope.contains("giveUpAfterS")) run.give_up_after(scope.at("giveUpAfterS").get<double>());
        if (scope.contains("runOnFailure")) {
            run.run_on_failure(command(scope.at("runOnFailure").get<std::string>()));
        }
    }

    tempo::detail::RunCommands run_commands(const json& item) {
        tempo::detail::RunCommands run;
        if (!item.contains("run")) return run;
        const auto& spec = item.at("run");
        // the whole run's commands come before any leg(n), as a Setlist writes them.
        if (spec.contains("whole")) apply(run, spec.at("whole"));
        if (spec.contains("legs")) {
            for (const auto& [leg, scope] : spec.at("legs").items()) {
                run.at(std::stoi(leg));
                apply(run, scope);
            }
        }
        return run;
    }

    /// the segments of the route document a runtime of `definition` hands the core.
    static json segments(const std::shared_ptr<const void>& definition,
                         tempo::detail::OccurrenceResetPolicy policy) {
        auto runtime = ComposerAccess::new_runtime(definition, policy);
        const auto text = tempo::TempoAutoTestAccess::route_json(*runtime);
        EXPECT_TRUE(text.has_value());
        return json::parse(*text).at("segments");
    }

    static json extension(const json& segment) {
        return segment.contains("extension") ? segment.at("extension") : json(nullptr);
    }

    static void expect_segment(const std::string& where, const json& wanted, const json& segment) {
        EXPECT_EQ(segment.at("target"), wanted.at("target")) << where << " target";
        for (const char* list : {"runBefore", "runDuring", "runAfter"}) {
            EXPECT_EQ(segment.at(list).size(), wanted.at(list).get<std::size_t>()) << where << " " << list;
        }
        const auto& wanted_triggers = wanted.at("triggers");
        const auto& have = segment.at("triggers");
        ASSERT_EQ(have.size(), wanted_triggers.size()) << where << " triggers";
        for (std::size_t i = 0; i < have.size(); ++i) {
            for (const char* field : {"value", "mode", "declarationId", "endFraction"}) {
                const json have_field = have[i].contains(field) ? have[i].at(field) : json(nullptr);
                const json want_field = wanted_triggers[i].contains(field)
                    ? wanted_triggers[i].at(field) : json(nullptr);
                EXPECT_EQ(have_field, want_field) << where << " trigger " << i << " " << field;
            }
        }
        EXPECT_EQ(segment.at("hasUntil").get<bool>(), wanted.at("hasUntil").get<bool>())
            << where << " hasUntil";
        for (const char* field : {"timeoutS", "failCaseTimeoutS"}) {
            const json have_field = segment.contains(field) ? segment.at(field) : json(nullptr);
            EXPECT_EQ(have_field, wanted.at(field)) << where << " " << field;
        }
        EXPECT_EQ(segment.contains("failCaseLabel"), wanted.at("failCase").get<bool>())
            << where << " failCase";
        EXPECT_EQ(extension(segment), wanted.at("extension")) << where << " extension";
    }

    std::map<std::string, int> commands_;
};

TEST_F(MergedOccurrenceConformanceTest, MergedOccurrencesLowerToThePinnedPlanningInput) {
    std::ifstream file(std::string(TEMPO_REPO_ROOT) +
                       "/tests/fixtures/planning/mergedOccurrences.json");
    ASSERT_TRUE(file.good()) << "tests/fixtures/planning/mergedOccurrences.json is missing";
    const json fixture = json::parse(file);
    ASSERT_EQ(fixture.at("schema"), "tempo.merged-occurrence/v1");
    tempo::detail::RobotConfig config;
    config.robot_radius_m = fixture.at("robotRadiusM").get<double>();
    tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(fixture.at("packToml").get<std::string>()));
    tempo::Tempo::configure(config);
    for (const auto& [name, sides] : fixture.at("extensions").items()) {
        tempo::Tempo::extensions().define(
            name, tempo::RobotExtension::rect(sides.at(0).get<double>(), sides.at(1).get<double>(),
                                              sides.at(2).get<double>(),
                                              sides.at(3).get<double>()));
    }
    for (const auto& [name, effect] : fixture.at("commands").items()) commands_[name] = 0;
    for (const auto& [name, effect] : fixture.at("commands").items()) {
        if (!effect.is_object()) continue;
        tempo::Tempo::commands().bind(
            name, command(name),
            effect.contains("set")
                ? tempo::CommandEffect::set(effect.at("set").get<std::string>())
                : tempo::CommandEffect::while_running(effect.at("whileRunning").get<std::string>()));
    }
    const auto& from = fixture.at("connectorFrom");
    const Pose2d connector_from{from.at(0).get<double>(), from.at(1).get<double>(),
                                       from.at(2).get<double>()};

    for (const auto& item : fixture.at("cases")) {
        const std::string name = item.at("name").get<std::string>();
        auto composer = path(item, fixture.at("pathHookOrder"));
        const tempo::detail::RunCommands run = run_commands(item);
        const auto occurrence = ComposerAccess::occurrence(ComposerAccess::freeze(composer), run);
        const auto& expected = item.at("expected");
        const json have = segments(occurrence, tempo::detail::OccurrenceResetPolicy::Authored);
        const auto& wanted = expected.at("segments");
        ASSERT_EQ(have.size(), wanted.size()) << name;
        for (std::size_t i = 0; i < wanted.size(); ++i) {
            expect_segment(name + " leg " + std::to_string(i + 1), wanted[i], have[i]);
        }
        const auto connector = ComposerAccess::connector(occurrence, connector_from, run.whole());
        const json connecting =
            segments(connector.definition, tempo::detail::OccurrenceResetPolicy::ForceNoReset);
        EXPECT_EQ(extension(connecting.at(0)), expected.at("connectorExtension"))
            << name << " connecting drive";
    }
}

}  // namespace
