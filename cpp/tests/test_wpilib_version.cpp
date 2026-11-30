// the WPILib version check against tests/fixtures/api/wpilibVersionGuard.json,
// the table the Java and Python checks read too.

#include <gtest/gtest.h>

#include <fstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "internal/WpilibVersion.h"

namespace {

nlohmann::json fixture() {
    std::ifstream input(std::string(TEMPO_REPO_ROOT) + "/tests/fixtures/api/wpilibVersionGuard.json");
    EXPECT_TRUE(input.good()) << "tests/fixtures/api/wpilibVersionGuard.json is missing";
    return nlohmann::json::parse(input);
}

const char* kind_name(tempo::detail::WpilibVerdictKind kind) {
    switch (kind) {
        case tempo::detail::WpilibVerdictKind::Match:
            return "match";
        case tempo::detail::WpilibVerdictKind::Note:
            return "note";
        case tempo::detail::WpilibVerdictKind::Mismatch:
            return "mismatch";
        case tempo::detail::WpilibVerdictKind::Unreadable:
            return "unreadable";
    }
    return "?";
}

}  // namespace

TEST(WpilibVersion, ParsesEveryFixtureVersion) {
    const auto table = fixture();
    ASSERT_FALSE(table["parse"].empty());
    for (const auto& row : table["parse"]) {
        const std::string text = row["text"].get<std::string>();
        SCOPED_TRACE(text);
        const auto parsed = tempo::detail::parse_wpilib_version(text);
        if (row["version"].is_null()) {
            EXPECT_FALSE(parsed.has_value());
            continue;
        }
        ASSERT_TRUE(parsed.has_value());
        EXPECT_EQ(parsed->release(), row["version"].get<std::string>());
        EXPECT_EQ(parsed->dev_build, row["devBuild"].get<bool>());
    }
}

TEST(WpilibVersion, ComparesEveryFixturePair) {
    const auto table = fixture();
    std::vector<tempo::detail::WpilibLine> supported;
    for (const auto& line : table["supported"]) {
        supported.push_back({line["version"].get<std::string>(), line["vendordep"].get<std::string>()});
    }
    ASSERT_FALSE(table["compare"].empty());
    for (const auto& row : table["compare"]) {
        const std::string built = row["built"].get<std::string>();
        const std::string running = row["running"].get<std::string>();
        SCOPED_TRACE(built + " built, " + running + " running");
        const auto verdict = tempo::detail::compare_wpilib_versions(built, running, supported);
        EXPECT_EQ(kind_name(verdict.kind), row["verdict"].get<std::string>());
        EXPECT_EQ(verdict.message, row["message"].is_null() ? std::string() : row["message"].get<std::string>());
    }
}

TEST(WpilibVersion, ReadsTheSupportedTableAsTheBuildPassesIt) {
    const auto lines = tempo::detail::parse_wpilib_lines(
        "2026.2.1=Tempo.json,2027.0.0-alpha-7=Tempo-wpilib2027-alpha7.json");
    ASSERT_EQ(lines.size(), 2u);
    EXPECT_EQ(lines[0].version, "2026.2.1");
    EXPECT_EQ(lines[0].vendordep, "Tempo.json");
    EXPECT_EQ(lines[1].version, "2027.0.0-alpha-7");
    EXPECT_EQ(lines[1].vendordep, "Tempo-wpilib2027-alpha7.json");
    EXPECT_TRUE(tempo::detail::parse_wpilib_lines("").empty());
}

// the check an artifact runs: a mismatch prints once and refuses every call
// after, with the same text each time; a match prints nothing.
TEST(WpilibVersionGate, AMismatchRefusesEveryCallAndPrintsOnce) {
    const std::string refusal =
        "[Tempo] This Tempo build targets WPILib 2027.0.0-alpha-7; the robot runs WPILib "
        "2027.0.0-alpha-6. Install Tempo's vendordep for WPILib 2027.0.0-alpha-6 "
        "(Tempo-wpilib2027-alpha6.json) in place of this one, or install WPILib "
        "2027.0.0-alpha-7. Tempo does not run until the two match.";
    std::vector<std::string> printed;
    tempo::detail::WpilibVersionGate gate(
        "2027.0.0-alpha-7",
        tempo::detail::parse_wpilib_lines(
            "2027.0.0-alpha-6=Tempo-wpilib2027-alpha6.json,2027.0.0-alpha-7=Tempo-wpilib2027-alpha7.json"),
        [&printed](const std::string& line) { printed.push_back(line); });
    for (int i = 0; i < 3; ++i) {
        try {
            gate.require("2027.0.0-alpha-6");
            ADD_FAILURE() << "call " << i << " ran";
        } catch (const std::runtime_error& e) {
            EXPECT_EQ(std::string(e.what()), refusal);
        }
    }
    ASSERT_EQ(printed.size(), 1u);
    EXPECT_EQ(printed[0], refusal);
}

TEST(WpilibVersionGate, AMatchOrNoWpilibRunsInSilence) {
    std::vector<std::string> printed;
    auto print = [&printed](const std::string& line) { printed.push_back(line); };
    tempo::detail::WpilibVersionGate matching("2027.0.0-alpha-7", {}, print);
    EXPECT_NO_THROW(matching.require("2027.0.0-alpha-7"));
    EXPECT_NO_THROW(matching.require("2027.0.0-alpha-7"));
    tempo::detail::WpilibVersionGate absent("2027.0.0-alpha-7", {}, print);
    EXPECT_NO_THROW(absent.require(nullptr));
    EXPECT_TRUE(printed.empty());
}

TEST(WpilibVersionGate, ADevelopmentBuildPrintsOneNoteAndRuns) {
    std::vector<std::string> printed;
    tempo::detail::WpilibVersionGate gate(
        "2027.0.0-alpha-7", {}, [&printed](const std::string& line) { printed.push_back(line); });
    EXPECT_NO_THROW(gate.require("2027.0.0-alpha-7-120-g985dea119"));
    EXPECT_NO_THROW(gate.require("2027.0.0-alpha-7-120-g985dea119"));
    ASSERT_EQ(printed.size(), 1u);
    EXPECT_NE(printed[0].find("a development build after 2027.0.0-alpha-7"), std::string::npos);
}
