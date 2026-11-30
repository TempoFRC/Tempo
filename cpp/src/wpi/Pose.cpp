#include "tempo/wpi/Pose.h"
#include "tempo/detail/Console.h"

#include <cstdio>
#include <filesystem>
#include <fstream>
#include <map>
#include <optional>
#include <sstream>
#include <stdexcept>

#include <nlohmann/json.hpp>

#include "tempo/wpi/WpiCompat.h"
#include "internal/WpilibVersionCheck.h"

namespace fs = std::filesystem;
using json = nlohmann::json;

namespace tempo {
namespace {

constexpr int kSchemaVersion = 1;
constexpr const char* kFileName = "tempo-poses.json";

fs::path file_location() {
    return fs::path(wpilib::filesystem::GetDeployDirectory()) / kFileName;
}

/// on-disk pose registry. The file is read once per process, on the first
/// lookup or capture; a capture rewrites it from the in-memory cache, so an
/// edit made to the file after that first read is not picked up until the
/// program restarts. Mirrors the Java `Pose.PoseRegistry`.
class PoseRegistry {
public:
    static std::optional<Pose> Get(const std::string& name) {
        EnsureLoaded();
        auto it = cache_.find(name);
        if (it == cache_.end()) return std::nullopt;
        return it->second;
    }

    static void Put(const std::string& name, const Pose& pose) {
        EnsureLoaded();
        cache_.insert_or_assign(name, pose);
        WriteOut();
    }

    static std::string KnownNames() {
        EnsureLoaded();
        std::string out = "[";
        bool first = true;
        for (const auto& [name, _] : cache_) {
            if (!first) out += ", ";
            out += name;
            first = false;
        }
        return out + "]";
    }

private:
    static void EnsureLoaded() {
        if (loaded_) return;
        loaded_ = true;
        fs::path f = file_location();
        std::ifstream in(f);
        if (!in) return;
        try {
            std::stringstream buf;
            buf << in.rdbuf();
            json root = json::parse(buf.str());
            // the object must outlive the loop: items() on the temporary that
            // value() returns leaves the range dangling (every entry reads as
            // null) and the whole registry silently fails to load.
            json poses = root.value("poses", json::object());
            for (auto& [name, p] : poses.items()) {
                cache_.emplace(name, Pose::At(p.at("x").get<double>(), p.at("y").get<double>())
                                         .Heading(p.at("headingRad").get<double>()));
            }
        } catch (const std::exception& e) {
            if (!::tempo::detail::console_quiet()) std::fprintf(stderr, "[Tempo] failed to load %s: %s\n", f.string().c_str(), e.what());
        }
    }

    static void WriteOut() {
        fs::path f = file_location();
        json poses = json::object();
        for (const auto& [name, p] : cache_) {
            poses[name] = {{"x", p.X()}, {"y", p.Y()}, {"headingRad", p.HeadingRad()}};
        }
        json root = {{"schemaVersion", kSchemaVersion}, {"poses", std::move(poses)}};
        try {
            fs::create_directories(f.parent_path());
            std::ofstream out(f);
            out << root.dump(2);
        } catch (const std::exception& e) {
            if (!::tempo::detail::console_quiet()) std::fprintf(stderr, "[Tempo] failed to write %s: %s\n", f.string().c_str(), e.what());
        }
    }

    static inline std::map<std::string, Pose> cache_;
    static inline bool loaded_ = false;
};

} // namespace

Pose Pose::Named(std::string_view name) {
    ::tempo::wpi::internal::require_wpilib_version();
    auto p = PoseRegistry::Get(std::string(name));
    if (!p) {
        throw std::invalid_argument("no pose named '" + std::string(name) + "' in "
                                 + file_location().string()
                                 + " (known: " + PoseRegistry::KnownNames() + ")");
    }
    return *p;
}

void Pose::Capture(std::string_view name, const wpilib::Pose2d& pose) {
    ::tempo::wpi::internal::require_wpilib_version();
    Pose p = Pose::At(pose.X().value(), pose.Y().value()).Heading(pose.Rotation().Radians().value());
    PoseRegistry::Put(std::string(name), p);
    if (!::tempo::detail::console_quiet()) std::printf("[Tempo] captured pose '%s' = (%.3f, %.3f, %.1f deg) -> %s\n",
                std::string(name).c_str(), p.X(), p.Y(), p.HeadingRad() * 180.0 / 3.14159265358979,
                file_location().string().c_str());
}

} // namespace tempo
