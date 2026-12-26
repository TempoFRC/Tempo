// the public C++ API takes and returns WPILib geometry: frc:: on 2026 and
// wpi::math:: on 2027, through tempo::wpilib. Tempo's own pose, point and
// speeds types are internal, and no public declaration names them.
//
// the banned names come from tests/fixtures/api/wpilibGeometry.json, which the
// Java and Python surface tests and the API snapshot extractor read too.
#include <gtest/gtest.h>

#include <algorithm>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <regex>
#include <sstream>
#include <string>
#include <type_traits>
#include <vector>

#include <nlohmann/json.hpp>

#include "tempo/Tempo.h"
#include "geometry.h"
#include "internal/ComposerAccess.h"

namespace {

bool word_char(char c) {
    return (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '_';
}

struct Rule {
    std::vector<std::string> names;
    std::vector<std::string> allowed_qualifiers;
    std::vector<std::string> exempt_prefixes;

    bool violates(const std::string& line) const {
        for (const auto& prefix : exempt_prefixes) {
            if (line.starts_with(prefix)) return false;
        }
        for (const auto& name : names) {
            for (std::size_t at = line.find(name); at != std::string::npos;
                 at = line.find(name, at + 1)) {
                const std::size_t end = at + name.size();
                if ((at > 0 && word_char(line[at - 1])) ||
                    (end < line.size() && word_char(line[end]))) {
                    continue;
                }
                bool qualified = false;
                for (const auto& q : allowed_qualifiers) {
                    if (at >= q.size() && line.compare(at - q.size(), q.size(), q) == 0) {
                        qualified = true;
                    }
                }
                if (!qualified) return true;
            }
        }
        return false;
    }
};

Rule cpp_rule() {
    std::ifstream file(std::string(TEMPO_REPO_ROOT) + "/tests/fixtures/api/wpilibGeometry.json");
    EXPECT_TRUE(file.good()) << "tests/fixtures/api/wpilibGeometry.json is missing";
    const auto doc = nlohmann::json::parse(file);
    const auto& cpp = doc.at("bannedPublicTypes").at("cpp");
    return Rule{cpp.at("names").get<std::vector<std::string>>(),
                cpp.at("allowedQualifiers").get<std::vector<std::string>>(),
                cpp.at("exemptPrefixes").get<std::vector<std::string>>()};
}

TEST(WpilibGeometrySurfaceTest, RuleMatchesWholeUnqualifiedNamesOnly) {
    const Rule rule = cpp_rule();
    EXPECT_TRUE(rule.violates("Composer.h :: Composer& to(const Pose2d& pose)"));
    EXPECT_TRUE(rule.violates("Composer.h :: Composer& to(const Pose2d& pose)"));
    EXPECT_FALSE(rule.violates("wpi/Pose.h :: wpilib::Pose2d ToWpi() const"));
    EXPECT_FALSE(rule.violates("detail/Native.h :: CPose2d pose"));
    EXPECT_FALSE(rule.violates("wpi/WpiCompat.h :: using Pose2d = ::frc::Pose2d"));
}

TEST(WpilibGeometrySurfaceTest, SnapshotNamesNoTempoGeometry) {
    const Rule rule = cpp_rule();
    std::ifstream input(std::string(TEMPO_REPO_ROOT) + "/tests/fixtures/api/cpp.txt");
    ASSERT_TRUE(input.good());
    std::string bad;
    for (std::string line; std::getline(input, line);) {
        if (rule.violates(line)) bad += "\n  " + line;
    }
    EXPECT_TRUE(bad.empty()) << "public C++ lines name a Tempo geometry type:" << bad;
}

// the public declarations of every header under cpp/include/tempo, read the
// way tests/fixtures/api/cpp.txt is written: comments and `namespace detail`
// blocks removed, a declaration joined across lines until its parentheses
// close, private and protected class sections and inline bodies skipped. Each
// line is "<header path> :: <declaration>". Reading the headers themselves
// fails a leak before the snapshot is regenerated.
std::string strip_comments(const std::string& text) {
    std::string out;
    for (std::size_t i = 0; i < text.size();) {
        if (text.compare(i, 2, "/*") == 0) {
            const std::size_t end = text.find("*/", i + 2);
            i = end == std::string::npos ? text.size() : end + 2;
        } else if (text.compare(i, 2, "//") == 0) {
            i = text.find('\n', i);
            if (i == std::string::npos) i = text.size();
        } else {
            out += text[i++];
        }
    }
    return out;
}

std::string remove_detail_blocks(const std::string& text) {
    static const std::regex opener(R"(namespace\s+detail\s*\{)");
    std::string out;
    std::size_t i = 0;
    std::smatch m;
    while (true) {
        const std::string rest = text.substr(i);
        if (!std::regex_search(rest, m, opener)) {
            out += rest;
            break;
        }
        out += rest.substr(0, static_cast<std::size_t>(m.position(0)));
        std::size_t j = i + static_cast<std::size_t>(m.position(0) + m.length(0));
        for (int depth = 1; j < text.size() && depth; ++j) {
            if (text[j] == '{') ++depth;
            if (text[j] == '}') --depth;
        }
        i = j;
    }
    return out;
}

// net open parentheses outside string and character literals.
int paren_delta(const std::string& s) {
    int delta = 0;
    char quote = 0;
    for (std::size_t i = 0; i < s.size(); ++i) {
        const char c = s[i];
        if (quote) {
            if (c == '\\') ++i;
            else if (c == quote) quote = 0;
        } else if (c == '"' || c == '\'') {
            quote = c;
        } else if (c == '(') {
            ++delta;
        } else if (c == ')') {
            --delta;
        }
    }
    return delta;
}

std::string trim(const std::string& s) {
    const auto first = s.find_first_not_of(" \t\r\n");
    if (first == std::string::npos) return "";
    return s.substr(first, s.find_last_not_of(" \t\r\n") - first + 1);
}

std::vector<std::string> logical_lines(const std::string& text) {
    std::vector<std::string> out;
    std::vector<std::string> pending;
    int depth = 0;
    auto flush = [&] {
        std::string joined;
        for (const auto& part : pending) joined += (joined.empty() ? "" : " ") + part;
        out.push_back(joined);
        pending.clear();
        depth = 0;
    };
    std::istringstream lines(text);
    for (std::string raw; std::getline(lines, raw);) {
        const std::string line = trim(raw);
        if (line.empty()) {
            if (pending.empty()) out.emplace_back();
            continue;
        }
        if (line.starts_with("#") || line.starts_with("public:") ||
            line.starts_with("private:") || line.starts_with("protected:") || line == "};") {
            if (!pending.empty()) flush();
            out.push_back(line);
            continue;
        }
        depth += paren_delta(line);
        pending.push_back(line);
        if (depth <= 0) flush();
    }
    if (!pending.empty()) flush();
    return out;
}

std::vector<std::string> public_declarations() {
    namespace fs = std::filesystem;
    static const std::regex spaces(R"(\s+)");
    static const std::regex class_open(R"(^class\s+\w+)");
    static const std::regex struct_open(R"(^struct\s+\w+)");
    static const std::regex ends_declaration(R"([;{]\s*$)");
    static const std::regex one_line_body(R"(\)\s*(const\s*)?\{.*\}\s*$)");
    static const std::regex not_declaration(
        R"(^([}{]|using\s+namespace|namespace\s|return\b|else\b|if\s*\(|for\s*\(|while\s*\())");
    static const std::regex body_open(R"(\)\s*(const\s*|noexcept\s*|override\s*)*\{\s*$)");
    static const std::regex brace_default(R"(=\s*\{[^{}]+\})");
    static const std::regex body(R"(\s*\{(?!\s*\}).*)");
    static const std::regex trailing_braces(R"(\s*\{\s*\}?\s*$)");

    const fs::path root = fs::path(TEMPO_REPO_ROOT) / "cpp" / "include" / "tempo";
    std::vector<fs::path> headers;
    for (const auto& entry : fs::recursive_directory_iterator(root)) {
        if (entry.is_regular_file() && entry.path().extension() == ".h") {
            headers.push_back(entry.path());
        }
    }
    std::sort(headers.begin(), headers.end());

    std::vector<std::string> out;
    for (const auto& header : headers) {
        const std::string rel = header.lexically_relative(root).generic_string();
        std::ifstream file(header);
        const std::string text{std::istreambuf_iterator<char>(file), {}};
        bool hidden = false;
        int body_depth = 0;
        for (std::string line : logical_lines(remove_detail_blocks(strip_comments(text)))) {
            line = trim(std::regex_replace(line, spaces, " "));
            if (body_depth) {
                body_depth += static_cast<int>(std::count(line.begin(), line.end(), '{')) -
                              static_cast<int>(std::count(line.begin(), line.end(), '}'));
                continue;
            }
            if (std::regex_search(line, class_open) && line.ends_with("{")) hidden = true;
            else if (std::regex_search(line, struct_open) && line.ends_with("{")) hidden = false;
            if (line.starts_with("private:") || line.starts_with("protected:")) {
                hidden = true;
                continue;
            }
            if (line.starts_with("public:") || line == "};") {
                hidden = false;
                if (line == "};") continue;
            }
            if (hidden || line.empty() || line.starts_with("#")) continue;
            if (!std::regex_search(line, ends_declaration) && !std::regex_search(line, one_line_body)) {
                continue;
            }
            if (std::regex_search(line, not_declaration)) continue;
            if (std::regex_search(line, body_open)) body_depth = 1;
            std::string decl = std::regex_replace(line, brace_default, "");
            decl = std::regex_replace(decl, body, "");
            while (!decl.empty() && decl.back() == ';') decl.pop_back();
            decl = std::regex_replace(trim(decl), trailing_braces, "");
            decl = trim(decl);
            if (!decl.empty()) out.push_back(rel + " :: " + decl);
        }
    }
    std::sort(out.begin(), out.end());
    out.erase(std::unique(out.begin(), out.end()), out.end());
    return out;
}

TEST(WpilibGeometrySurfaceTest, PublicHeadersNameNoTempoGeometry) {
    const Rule rule = cpp_rule();
    const auto declarations = public_declarations();
    ASSERT_GT(declarations.size(), 1000u) << "the header scan found no public surface";
    std::string bad;
    for (const auto& line : declarations) {
        if (rule.violates(line)) bad += "\n  " + line;
    }
    EXPECT_TRUE(bad.empty()) << "public C++ declarations name a Tempo geometry type:" << bad;
}

const nlohmann::json& geometry_fixture() {
    static const auto parsed = [] {
        std::ifstream file(std::string(TEMPO_REPO_ROOT) + "/tests/fixtures/api/wpilibGeometry.json");
        EXPECT_TRUE(file.good());
        return nlohmann::json::parse(file);
    }();
    return parsed;
}

double from_bits(const std::string& hex) {
    return std::bit_cast<double>(static_cast<std::uint64_t>(std::stoull(hex, nullptr, 16)));
}

std::uint64_t bits(double value) { return std::bit_cast<std::uint64_t>(value); }

constexpr const char* kPack = R"toml(
[meta]
name = "Geometry"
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

class WpilibGeometryFixtureTest : public ::testing::Test {
protected:
    void SetUp() override {
        tempo::detail::RobotConfig config;
        config.robot_radius_m = 0.2;
        tempo::Tempo::use_game_pack_for_testing(tempo::GamePack::from_toml(kPack));
        tempo::Tempo::configure(config);
    }
    void TearDown() override { tempo::Tempo::reset_for_testing(); }
};

TEST_F(WpilibGeometryFixtureTest, AWpilibStartPoseReachesTheCoreBitForBit) {
    for (const auto& c : geometry_fixture().at("poses")) {
        const double x = from_bits(c.at("xBits")), y = from_bits(c.at("yBits"));
        const double heading = from_bits(c.at("headingBits"));
        auto route = tempo::Composer::start_at(Pose2d{x, y, heading})
                         .origin_alliance(tempo::Alliance::Neutral)
                         .to(Translation2d{10.0, 5.0});
        auto runtime = tempo::detail::ComposerAccess::new_runtime(route);
        const tempo::detail::Pose2d start = GA::start_pose(*runtime);
        EXPECT_EQ(bits(start.x_m), bits(x)) << c.dump();
        EXPECT_EQ(bits(start.y_m), bits(y)) << c.dump();
        // C++ keeps the radians it was given and the core wraps them.
        EXPECT_EQ(bits(start.heading_rad), bits(heading)) << c.dump();
        EXPECT_EQ(bits(tempo::detail::mirror_wrap_pi(start.heading_rad)),
                  bits(from_bits(c.at("wrappedBits"))))
            << c.dump();

        auto numeric = tempo::detail::ComposerAccess::new_runtime(
            tempo::Composer::start_at(x, y, heading)
                .origin_alliance(tempo::Alliance::Neutral)
                .to(10.0, 5.0));
        EXPECT_EQ(bits(GA::start_pose(*numeric).heading_rad), bits(heading)) << c.dump();
    }
}

TEST_F(WpilibGeometryFixtureTest, AWpilibTargetReachesTheCoreBitForBit) {
    for (const auto& c : geometry_fixture().at("points")) {
        const double x = from_bits(c.at("xBits")), y = from_bits(c.at("yBits"));
        auto route = tempo::Composer::start_at(Pose2d{5.0, 5.0, 0.0})
                         .origin_alliance(tempo::Alliance::Neutral)
                         .to(Translation2d{x, y});
        const auto definition = tempo::detail::ComposerAccess::freeze(route);
        const auto& target = tempo::detail::ComposerAccess::segments(definition).front().target;
        EXPECT_EQ(bits(target.x_m), bits(x)) << c.dump();
        EXPECT_EQ(bits(target.y_m), bits(y)) << c.dump();
    }
}

TEST(WpilibGeometrySurfaceTest, WpilibSpeedsConvertBitForBit) {
    for (const auto& c : geometry_fixture().at("speeds")) {
        const ChassisSpeeds wpilib{from_bits(c.at("vxBits")), from_bits(c.at("vyBits")),
                                   from_bits(c.at("omegaBits"))};
        const tempo::detail::RobotSpeeds internal = tempo::detail::speeds_of(wpilib);
        EXPECT_EQ(bits(internal.vx_mps), bits(from_bits(c.at("vxBits"))));
        EXPECT_EQ(bits(internal.vy_mps), bits(from_bits(c.at("vyBits"))));
        EXPECT_EQ(bits(internal.omega_rad_ps), bits(from_bits(c.at("omegaBits"))));
        const auto back = tempo::detail::make_speeds<ChassisSpeeds>(internal);
        EXPECT_EQ(bits(back.vx.value()), bits(internal.vx_mps));
        EXPECT_EQ(bits(back.omega.value()), bits(internal.omega_rad_ps));
    }
}

}  // namespace
