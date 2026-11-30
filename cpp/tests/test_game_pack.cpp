#include <gtest/gtest.h>

#include <cstddef>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>
#include <utility>

#include "tempo/Tempo.h"

#include "test_access.h"
#include "geometry.h"

namespace {

// minimal pack: 20x20 field centered at (10,10), no obstacles/zones.
constexpr const char* kMinimalPack = R"toml(
[meta]
name = "Test"
year = 2026
schemaVersion = 1
tempoVersion = "^1.0"

[field]
lengthM = 20.0
widthM = 20.0
origin = "alwaysBlue"

[[field.zones]]
id = "midZone"
type = "rectangle"
minM = [5.0, 5.0]
maxM = [15.0, 15.0]

[mirroring.alliance]
strategy = "centerRotate"
fieldCenterM = [10.0, 10.0]

[mirroring.naming]
allianceSwaps = []
symmetrySwaps = []
)toml";

TEST(GamePackTest, LoadsFromStringAndReportsFieldCenter) {
    auto pack = tempo::GamePack::from_toml(kMinimalPack);
    auto center = GA::field_center(pack);
    EXPECT_NEAR(center.x_m, 10.0, 1e-9);
    EXPECT_NEAR(center.y_m, 10.0, 1e-9);
    EXPECT_FALSE(pack.is_rotationally_symmetric());  // alwaysBlue origin
    EXPECT_EQ(pack.avoid_zone_count(), 0);
}

// A symmetric pack holds the authored avoid zone and its derived copy on the
// other alliance half under one id, at two mask bits. Mirrors the Java and
// Python tests.
TEST(GamePackTest, AvoidZoneMaskNamesTheDerivedCopyToo) {
    const std::string toml = R"toml(
[meta]
name = "Symmetric avoid"
year = 2026
version = 1

[field]
lengthM = 16.0
widthM = 8.0
origin = "alwaysBlue"
symmetry = "rotational"

[[regions]]
id = "keepOut"
shape = "rectangle"
minM = [3.0, 2.0]
maxM = [5.0, 6.0]
effect = "avoid"
)toml";
    auto pack = tempo::GamePack::from_toml(toml);
    EXPECT_EQ(pack.avoid_zone_count(), 2);
    EXPECT_EQ(tempo::GamePackTestAccess::avoid_zone_mask(pack, "keepOut"), 0b11u);
    EXPECT_EQ(tempo::GamePackTestAccess::avoid_zone_mask(pack, "nope"), 0u);
    EXPECT_EQ(tempo::GamePackTestAccess::default_avoid_mask(pack), 0b11u);

    std::string single_toml = toml;
    const std::string rotational = "symmetry = \"rotational\"";
    single_toml.replace(single_toml.find(rotational), rotational.size(),
                        "symmetry = \"none\"");
    auto single = tempo::GamePack::from_toml(single_toml);
    EXPECT_EQ(tempo::GamePackTestAccess::avoid_zone_mask(single, "keepOut"), 0b1u);
}

TEST(GamePackTest, InvalidTomlThrows) {
    EXPECT_THROW(tempo::GamePack::from_toml("not = [valid"), std::runtime_error);
}

TEST(GamePackTest, ElementBoundsResolvesNamedZone) {
    auto pack = tempo::GamePack::from_toml(kMinimalPack);
    auto bounds = tempo::GamePackTestAccess::element_bounds(pack, "midZone");
    ASSERT_TRUE(bounds.has_value());
    EXPECT_NEAR((*bounds)[0], 5.0, 1e-9);
    EXPECT_NEAR((*bounds)[1], 5.0, 1e-9);
    EXPECT_NEAR((*bounds)[2], 15.0, 1e-9);
    EXPECT_NEAR((*bounds)[3], 15.0, 1e-9);
}

TEST(GamePackTest, HasElementMatchesJavaSemantics) {
    auto pack = tempo::GamePack::from_toml(kMinimalPack);
    EXPECT_TRUE(pack.has_element("midZone"));
    EXPECT_FALSE(pack.has_element("noSuchId"));
    EXPECT_EQ(tempo::GamePack::ElementKind::Region, pack.element_kind("midZone"));
    EXPECT_EQ(std::nullopt, pack.element_kind("noSuchId"));
}

TEST(GamePackTest, ElementBoundsReturnsNulloptForUnknown) {
    auto pack = tempo::GamePack::from_toml(kMinimalPack);
    EXPECT_FALSE(tempo::GamePackTestAccess::element_bounds(pack, "doesNotExist").has_value());
}

// same field as kMinimalPack, declared mirror-symmetric so symmetry_code()
// answers 1 where kMinimalPack answers 0.
constexpr const char* kMirrorPack = R"toml(
[meta]
name = "Mirror"
year = 2026
version = 1

[field]
lengthM = 20.0
widthM = 20.0
origin = "alwaysBlue"
symmetry = "mirror"
fieldCenterM = [10.0, 10.0]
)toml";

TEST(GamePackTest, MoveLeavesSourceEmpty) {
    auto pack = tempo::GamePack::from_toml(kMinimalPack);
    void* h = pack.handle();
    tempo::GamePack moved = std::move(pack);
    EXPECT_EQ(moved.handle(), h);
    EXPECT_EQ(pack.handle(), nullptr);  // NOLINT(bugprone-use-after-move), intentional
}

TEST(GamePackTest, MoveAssignmentReportsTheIncomingPacksSymmetry) {
    auto rotational = tempo::GamePack::from_toml(kMinimalPack);
    auto mirror = tempo::GamePack::from_toml(kMirrorPack);
    ASSERT_EQ(rotational.symmetry_code(), 0);
    ASSERT_EQ(mirror.symmetry_code(), 1);

    auto destination = tempo::GamePack::from_toml(kMinimalPack);
    // read the cacheable queries before the assignment: the answers must follow
    // the handle, not stay with the object that used to own one.
    EXPECT_EQ(destination.symmetry_code(), 0);
    EXPECT_NEAR(GA::field_center(destination).x_m, 10.0, 1e-9);
    destination = tempo::GamePack::from_toml(kMirrorPack);
    EXPECT_EQ(destination.symmetry_code(), 1);

    tempo::GamePack constructed = std::move(destination);
    EXPECT_EQ(constructed.symmetry_code(), 1);
}

// spatial queries: field dims, point-in-obstacle/zone.
constexpr const char* kQueryPack = R"toml(
[meta]
name = "Queries"
year = 2026
schemaVersion = 1
tempoVersion = "^1.0"

[field]
lengthM = 16.54
widthM = 8.07
origin = "alwaysBlue"

[[field.obstacles]]
id = "hubBlue"
type = "rectangle"
minM = [2.0, 3.0]
maxM = [2.6, 5.07]
alliance = "blue"

[[field.obstacles]]
id = "pole"
type = "circle"
centerM = [8.27, 4.035]
radiusM = 0.2
alliance = "neutral"

[[field.zones]]
id = "allianceZoneBlue"
type = "rectangle"
minM = [0.0, 0.0]
maxM = [4.0, 8.07]

[mirroring.alliance]
strategy = "centerRotate"
fieldCenterM = [8.27, 4.035]

[mirroring.naming]
allianceSwaps = []
symmetrySwaps = []
)toml";

TEST(GamePackQueries, FieldDimensions) {
    auto pack = tempo::GamePack::from_toml(kQueryPack);
    EXPECT_DOUBLE_EQ(pack.field_length_m(), 16.54);
    EXPECT_DOUBLE_EQ(pack.field_width_m(), 8.07);
}

TEST(GamePackQueries, PointInObstacle) {
    auto pack = tempo::GamePack::from_toml(kQueryPack);
    EXPECT_TRUE(pack.point_in_obstacle(Translation2d{2.3, 4.0}, tempo::Alliance::Blue));
    // physical structures are active for both alliances (§5.1), including the blue hub.
    EXPECT_TRUE(pack.point_in_obstacle(Translation2d{2.3, 4.0}, tempo::Alliance::Red));   // blue hub
    EXPECT_TRUE(pack.point_in_obstacle(Translation2d{8.27, 4.035}, tempo::Alliance::Red)); // neutral pole
    EXPECT_FALSE(pack.point_in_obstacle(Translation2d{12.0, 1.0}, tempo::Alliance::Blue));
}

TEST(GamePackQueries, PointInZone) {
    auto pack = tempo::GamePack::from_toml(kQueryPack);
    EXPECT_TRUE(pack.point_in_zone(Translation2d{1.0, 4.0}, "allianceZoneBlue"));
    EXPECT_FALSE(pack.point_in_zone(Translation2d{10.0, 4.0}, "allianceZoneBlue"));
    EXPECT_FALSE(pack.point_in_zone(Translation2d{1.0, 4.0}, "noSuchZone"));
}

// Size limit
//
// a pack is hand-authored and read off the deploy directory, and the core
// peaks at roughly 50x the input while parsing it. Without a limit a pack in
// the high single-digit megabytes kills the robot program rather than failing
// to load. The limit itself lives in GamePack.cpp's anonymous namespace, so
// this test restates it; if the two ever disagree these cases fail.
constexpr std::size_t kMaxPackBytes = 4u * 1024u * 1024u;

/// Comment lines, so the padding costs the parser nothing to walk past.
std::string padding(std::size_t bytes) {
    const std::string line = "# padding to the size limit\n";
    std::string out;
    out.reserve(bytes + line.size());
    while (out.size() < bytes) {
        out += line;
    }
    out.resize(bytes);
    return out;
}

bool mentions_the_limit(const std::runtime_error& error) {
    return std::string(error.what()).find("larger than the") != std::string::npos;
}

TEST(GamePackSizeLimit, RefusesAnOversizedPackString) {
    try {
        tempo::GamePack::from_toml(padding(kMaxPackBytes + 1));
        FAIL() << "an oversized pack string was accepted";
    } catch (const std::runtime_error& error) {
        EXPECT_TRUE(mentions_the_limit(error)) << error.what();
    }
}

TEST(GamePackSizeLimit, RefusesAnOversizedPackFile) {
    const auto path = std::filesystem::temp_directory_path() / "tempo-oversize-cpp.toml";
    {
        std::ofstream out(path, std::ios::binary);
        const auto text = padding(kMaxPackBytes + 1);
        out.write(text.data(), static_cast<std::streamsize>(text.size()));
    }
    try {
        tempo::GamePack::load(path);
        std::filesystem::remove(path);
        FAIL() << "an oversized pack file was accepted";
    } catch (const std::runtime_error& error) {
        EXPECT_TRUE(mentions_the_limit(error)) << error.what();
    }
    std::filesystem::remove(path);
}

TEST(GamePackSizeLimit, APackExactlyAtTheLimitStillReachesTheParser) {
    // the limit is inclusive: exactly kMaxPackBytes is handed on, and the
    // complaint that comes back is the parser's, not the size check's.
    try {
        tempo::GamePack::from_toml(padding(kMaxPackBytes));
        FAIL() << "a pack of nothing but comments was accepted";
    } catch (const std::runtime_error& error) {
        EXPECT_FALSE(mentions_the_limit(error)) << error.what();
        EXPECT_NE(std::string(error.what()).find("meta"), std::string::npos) << error.what();
    }
}

// Java, Python and C++ word a pack the core refused alike, naming where it
// came from.
TEST(GamePackLoadFailure, NamesTheSourceInTheSharedWording) {
    try {
        tempo::GamePack::from_toml("not = [valid");
        FAIL() << "invalid TOML was accepted";
    } catch (const std::runtime_error& error) {
        EXPECT_EQ(std::string(error.what()).rfind(
                      "[Tempo] failed to load game pack from the supplied TOML: ", 0), 0u)
            << error.what();
    }
    const auto path = std::filesystem::temp_directory_path() / "tempo-invalid-cpp.toml";
    {
        std::ofstream out(path, std::ios::binary);
        out << "not = [valid";
    }
    try {
        tempo::GamePack::load(path);
        std::filesystem::remove(path);
        FAIL() << "an invalid pack file was accepted";
    } catch (const std::runtime_error& error) {
        std::filesystem::remove(path);
        EXPECT_EQ(std::string(error.what()).rfind(
                      "[Tempo] failed to load game pack from " + path.string() + ": ", 0), 0u)
            << error.what();
    }
}

} // namespace
