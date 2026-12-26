#pragma once

#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace tempo::detail {

/// the minor version WPILib's build gives a local, untagged build.
inline constexpr int kLocalWpilibMinor = 424242;

/// a WPILib version: the release it names and whether the text names commits
/// after that release. A local WPILib build (2027.424242.0.0) names no release;
/// it carries minor version kLocalWpilibMinor and is a development build. Reads
/// WPILib's spellings (2027.0.0-alpha-7, and 2027.1-1.0-beta for
/// year.image-major.minor and the stage, each with an optional -<commits>-g<hash>
/// and -dirty) and RobotPy's (2027.0.0a7, with an optional .postN or a fourth
/// release component).
struct WpilibVersion {
    int year = 0;
    /// the SystemCore image version of a 2027.1-1.0-beta spelling, whose major and
    /// minor versions are `minor` and `patch`; 0 for every other spelling.
    int image = 0;
    int minor = 0;
    int patch = 0;
    /// "alpha", "beta" or "rc"; empty for a release.
    std::string pre_kind;
    int pre_number = 0;
    bool dev_build = false;

    /// the release in WPILib's spelling, e.g. "2027.0.0-alpha-7".
    std::string release() const;

    /// whether this is a local WPILib build, which names no release.
    bool local_build() const { return minor == kLocalWpilibMinor; }
};

/// the version `text` names, or nothing when it is not a version.
std::optional<WpilibVersion> parse_wpilib_version(std::string_view text);

/// a WPILib version a Tempo artifact exists for, and the vendordep installing it.
struct WpilibLine {
    std::string version;
    std::string vendordep;
};

enum class WpilibVerdictKind {
    /// the versions match; nothing is printed.
    Match,
    /// the versions match through a development build; the message is printed.
    Note,
    /// the versions differ; the message is an error and Tempo refuses to run.
    Mismatch,
    /// a version cannot be read; the message is printed and Tempo runs unchecked.
    Unreadable,
};

struct WpilibVerdict {
    WpilibVerdictKind kind = WpilibVerdictKind::Match;
    /// empty for Match.
    std::string message;
};

/// check an artifact built for `built` against a robot running `running`, naming
/// the fix from `supported`. A release runs on the same or a later release of its
/// year; a pre-release matches only the same pre-release. A version that names a
/// SystemCore image runs on the same year, image and major version from its own minor
/// version up, whatever the stage. The rules and messages match Java's WpilibVersionGuard through tests/fixtures/api/wpilibVersionGuard.json.
WpilibVerdict compare_wpilib_versions(std::string_view built, std::string_view running,
                                      const std::vector<WpilibLine>& supported);

/// the check one artifact runs: on the first require() it compares the running
/// version and prints a note or the mismatch through `print`; after a mismatch
/// every require() throws std::runtime_error with the same text. A null running
/// version, a program without WPILib, has nothing to check.
class WpilibVersionGate {
public:
    WpilibVersionGate(std::string built, std::vector<WpilibLine> supported,
                      std::function<void(const std::string&)> print);

    void require(const char* running);

private:
    std::string built_;
    std::vector<WpilibLine> supported_;
    std::function<void(const std::string&)> print_;
    std::once_flag once_;
    std::string refusal_;
};

/// `version=vendordep` pairs, comma separated, as the Gradle build passes them.
std::vector<WpilibLine> parse_wpilib_lines(std::string_view text);

}  // namespace tempo::detail
