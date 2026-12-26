#include "WpilibVersion.h"

#include <regex>
#include <stdexcept>
#include <utility>

namespace tempo::detail {

namespace {

bool runs_on(const WpilibVersion& built, const WpilibVersion& running) {
    if (built.year != running.year || built.image != running.image) return false;
    if (built.image != 0) return built.minor == running.minor && running.patch >= built.patch;
    if (built.pre_kind.empty() && running.pre_kind.empty()) {
        return running.minor > built.minor || (running.minor == built.minor && running.patch >= built.patch);
    }
    return built.minor == running.minor && built.patch == running.patch &&
           built.pre_kind == running.pre_kind && built.pre_number == running.pre_number;
}

std::string join_and(const std::vector<std::string>& items) {
    std::string out;
    for (std::size_t i = 0; i < items.size(); ++i) {
        if (i > 0) out += i + 1 == items.size() ? " and " : ", ";
        out += items[i];
    }
    return out;
}

std::string trim(std::string_view text) {
    const auto first = text.find_first_not_of(" \t");
    if (first == std::string_view::npos) return {};
    const auto last = text.find_last_not_of(" \t");
    return std::string(text.substr(first, last - first + 1));
}

}  // namespace

std::string WpilibVersion::release() const {
    if (image != 0) {
        const std::string base = std::to_string(year) + "." + std::to_string(image) + "-" +
                                 std::to_string(minor) + "." + std::to_string(patch);
        return pre_kind.empty() ? base : base + "-" + pre_kind;
    }
    std::string base = std::to_string(year) + "." + std::to_string(minor) + "." + std::to_string(patch);
    if (pre_kind.empty()) return base;
    return base + "-" + pre_kind + "-" + std::to_string(pre_number);
}

std::optional<WpilibVersion> parse_wpilib_version(std::string_view text) {
    // the same patterns as Java's WpilibVersionGuard.
    static const std::regex local(R"((\d{4})\.424242\.(\d+)(?:\.\d+)?(?:[-+.].*)?)");
    static const std::regex wpilib(
        R"((\d{4})\.(\d+)\.(\d+)(?:-(alpha|beta|rc)-(\d+))?(-\d+-g[0-9a-f]+)?(-dirty)?)");
    static const std::regex with_image(
        R"((\d{4})\.([1-9]\d*)-([1-9]\d*)\.(\d+)(?:-(alpha|beta|rc))?(-\d+-g[0-9a-f]+)?(-dirty)?)");
    static const std::regex robotpy(
        R"((\d{4})\.(\d+)\.(\d+)(?:(a|b|rc)(\d+)|\.\d+)?(?:\.post\d+)?)");
    const std::string s(text);
    std::smatch m;
    if (std::regex_match(s, m, local)) {
        WpilibVersion v;
        v.year = std::stoi(m[1].str());
        v.minor = kLocalWpilibMinor;
        v.patch = std::stoi(m[2].str());
        v.dev_build = true;
        return v;
    }
    if (std::regex_match(s, m, with_image)) {
        WpilibVersion v;
        v.year = std::stoi(m[1].str());
        v.image = std::stoi(m[2].str());
        v.minor = std::stoi(m[3].str());
        v.patch = std::stoi(m[4].str());
        v.pre_kind = m[5].str();
        v.dev_build = m[6].matched || m[7].matched;
        return v;
    }
    if (std::regex_match(s, m, wpilib)) {
        WpilibVersion v;
        v.year = std::stoi(m[1].str());
        v.minor = std::stoi(m[2].str());
        v.patch = std::stoi(m[3].str());
        v.pre_kind = m[4].str();
        v.pre_number = m[5].matched ? std::stoi(m[5].str()) : 0;
        v.dev_build = m[6].matched || m[7].matched;
        return v;
    }
    if (std::regex_match(s, m, robotpy)) {
        WpilibVersion v;
        v.year = std::stoi(m[1].str());
        v.minor = std::stoi(m[2].str());
        v.patch = std::stoi(m[3].str());
        if (m[4].matched) {
            v.pre_kind = m[4].str() == "a" ? "alpha" : m[4].str() == "b" ? "beta" : "rc";
            v.pre_number = std::stoi(m[5].str());
        }
        return v;
    }
    return std::nullopt;
}

WpilibVerdict compare_wpilib_versions(std::string_view built, std::string_view running,
                                      const std::vector<WpilibLine>& supported) {
    const auto target = parse_wpilib_version(built);
    const auto actual = parse_wpilib_version(running);
    if (!target || !actual) {
        return {WpilibVerdictKind::Unreadable,
                "[Tempo] Cannot read the robot's WPILib version \"" + std::string(running) +
                    "\"; this Tempo build targets WPILib " + std::string(built) +
                    ". Tempo runs without the version check."};
    }
    if (actual->local_build() && actual->year == target->year) {
        return {WpilibVerdictKind::Note, "[Tempo] The robot runs WPILib " + std::string(running) +
                                             ", a local development build of WPILib " +
                                             std::to_string(actual->year) +
                                             "; Tempo cannot tell which release it follows and runs "
                                             "without checking it against " +
                                             std::string(built) + "."};
    }
    if (runs_on(*target, *actual)) {
        if (!actual->dev_build) return {WpilibVerdictKind::Match, {}};
        return {WpilibVerdictKind::Note, "[Tempo] The robot runs WPILib " + std::string(running) +
                                             ", a development build after " + actual->release() +
                                             "; Tempo checks it as " + actual->release() + "."};
    }
    std::string message = "[Tempo] This Tempo build targets WPILib " + std::string(built) +
                          "; the robot runs WPILib " + std::string(running) + ". ";
    const WpilibLine* fit = nullptr;
    for (const WpilibLine& line : supported) {
        const auto candidate = parse_wpilib_version(line.version);
        if (candidate && runs_on(*candidate, *actual)) {
            fit = &line;
            break;
        }
    }
    if (fit != nullptr) {
        message += "Install Tempo's vendordep for WPILib " + fit->version + " (" + fit->vendordep +
                   ") in place of this one, or install WPILib " + std::string(built) + ".";
    } else {
        std::vector<std::string> versions;
        for (const WpilibLine& line : supported) versions.push_back(line.version);
        message += "No Tempo build supports WPILib " +
                   (actual->local_build() ? std::string(running) : actual->release()) +
                   ". Tempo has builds for WPILib " + join_and(versions) +
                   "; move the robot project to one of those and install its Tempo vendordep.";
    }
    message += " Tempo does not run until the two match.";
    return {WpilibVerdictKind::Mismatch, message};
}

WpilibVersionGate::WpilibVersionGate(std::string built, std::vector<WpilibLine> supported,
                                     std::function<void(const std::string&)> print)
    : built_(std::move(built)), supported_(std::move(supported)), print_(std::move(print)) {}

void WpilibVersionGate::require(const char* running) {
    std::call_once(once_, [&] {
        if (running == nullptr) return;
        const WpilibVerdict verdict = compare_wpilib_versions(built_, running, supported_);
        if (verdict.kind == WpilibVerdictKind::Match) return;
        print_(verdict.message);
        if (verdict.kind == WpilibVerdictKind::Mismatch) refusal_ = verdict.message;
    });
    if (!refusal_.empty()) throw std::runtime_error(refusal_);
}

std::vector<WpilibLine> parse_wpilib_lines(std::string_view text) {
    std::vector<WpilibLine> lines;
    std::size_t start = 0;
    while (start <= text.size()) {
        std::size_t end = text.find(',', start);
        if (end == std::string_view::npos) end = text.size();
        const std::string_view entry = text.substr(start, end - start);
        const std::size_t eq = entry.find('=');
        if (eq != std::string_view::npos && eq > 0) {
            lines.push_back({trim(entry.substr(0, eq)), trim(entry.substr(eq + 1))});
        }
        start = end + 1;
    }
    return lines;
}

}  // namespace tempo::detail
