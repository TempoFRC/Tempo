#include "internal/PackSelection.h"

#include <algorithm>
#include <cctype>
#include <cstdio>
#include <mutex>
#include <set>
#include <stdexcept>
#include <vector>
#include "tempo/detail/Console.h"
#include "tempo/Facade.h"

namespace tempo::detail {
namespace {
void say(const std::string& warning) {
    static std::mutex mutex;
    static std::set<std::string> said;
    {
        std::lock_guard lock(mutex);
        if (!said.insert(warning).second) return;
    }
    if (!console_quiet()) std::fprintf(stderr, "%s\n", warning.c_str());
}

std::string joined(const std::vector<std::string>& names, const std::string& skip = {}) {
    std::string out;
    for (const auto& name : names) {
        if (name == skip) continue;
        if (!out.empty()) out += ", ";
        out += name;
    }
    return out;
}
}  // namespace

GamePack load_active_pack(const std::filesystem::path& deploy,
                          const std::function<void(const std::string&)>& warn) {
    const auto directory = deploy / "tempo";
    if (!std::filesystem::exists(directory)) return Tempo::bundled_game_pack();
    if (!std::filesystem::is_directory(directory)) {
        throw std::runtime_error("[Tempo] deploy/tempo must be a directory");
    }
    std::vector<std::string> names;
    for (const auto& entry : std::filesystem::directory_iterator(directory)) {
        // UTF-8 on every platform: string() is the ANSI code page on Windows
        const auto utf8 = entry.path().filename().u8string();
        const std::string name(utf8.begin(), utf8.end());
        auto lower = name;
        std::transform(lower.begin(), lower.end(), lower.begin(),
                       [](unsigned char c) { return std::tolower(c); });
        if (lower.ends_with(".toml")) names.push_back(name);
    }
    if (names.empty()) return Tempo::bundled_game_pack();
    // by UTF-8 bytes, the order Java and Python list them in
    std::sort(names.begin(), names.end());
    const auto file_named = [&directory](const std::string& name) {
        return directory / std::filesystem::path(std::u8string(name.begin(), name.end()));
    };
    const auto tell = [&warn](const std::string& warning) { warn ? warn(warning) : say(warning); };
    std::string name;
    if (std::find(names.begin(), names.end(), "game.toml") != names.end()) {
        name = "game.toml";
        if (!std::filesystem::is_regular_file(file_named(name))) {
            throw std::runtime_error("[Tempo] deploy/tempo/game.toml must be a regular file");
        }
        if (names.size() > 1) {
            tell("[Tempo] ignoring extra game packs in deploy/tempo: " + joined(names, "game.toml")
                 + ". Only game.toml is loaded. Delete them from the project; if they are only on"
                   " the robot, set deleteOldFiles = true in build.gradle and deploy again.");
        }
    } else if (names.size() > 1) {
        throw std::runtime_error(
            "[Tempo] deploy/tempo holds several game packs and none is named game.toml ("
            + joined(names) + "); name the one to load game.toml and delete the others. If they"
              " are only on the robot, set deleteOldFiles = true in build.gradle and deploy again.");
    } else {
        name = names.front();
        if (!std::filesystem::is_regular_file(file_named(name))) {
            throw std::runtime_error("[Tempo] deploy/tempo/" + name + " must be a regular file");
        }
        tell("[Tempo] loaded the game pack deploy/tempo/" + name + "; name it game.toml. If the"
             " project has no such file, it is an old one left on the robot: set deleteOldFiles ="
             " true in build.gradle and deploy again.");
    }
    return GamePack::load(file_named(name));
}
}  // namespace tempo::detail
