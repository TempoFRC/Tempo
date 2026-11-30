#pragma once

// The shared text of a TempoConfig refusal from tests/fixtures/api/configParts.json,
// with each call and setting in its C++ spelling.

#include <gtest/gtest.h>

#include <fstream>
#include <initializer_list>
#include <string>
#include <utility>

#include <nlohmann/json.hpp>

namespace tempo_test {

inline void fill_slot(std::string& text, const std::string& key, const std::string& value) {
    const std::string slot = "{" + key + "}";
    for (auto at = text.find(slot); at != std::string::npos; at = text.find(slot)) {
        text.replace(at, slot.size(), value);
    }
}

/// @param name the key under `messages`
/// @param values the placeholders that are not calls, such as `missing`
/// @return the message as C++ words it
inline std::string config_refusal(
    const std::string& name,
    std::initializer_list<std::pair<std::string, std::string>> values = {}) {
    std::ifstream file(std::string(TEMPO_REPO_ROOT) + "/tests/fixtures/api/configParts.json");
    EXPECT_TRUE(file.good()) << "tests/fixtures/api/configParts.json is missing";
    const auto fixture = nlohmann::json::parse(file);
    std::string text = fixture["messages"][name].get<std::string>();
    for (const auto& [call, spelling] : fixture["calls"]["cpp"].items()) {
        fill_slot(text, call, spelling.get<std::string>());
    }
    for (const auto& [key, value] : values) fill_slot(text, key, value);
    return text;
}

}  // namespace tempo_test
