#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>

#include "tempo/Tempo.h"

namespace {
namespace fs = std::filesystem;

void write_file(const fs::path& p, const char* s) {
    fs::create_directories(p.parent_path());
    std::ofstream(p) << s;
}

constexpr const char* kV2Pack = R"toml(
[meta]
name = "V2 Test"
year = 2026
version = 1

[field]
lengthM = 16.0
widthM = 8.0
origin = "alwaysBlue"
symmetry = "rotational"

[[obstacles]]
id = "hub"
shape = "rectangle"
minM = [3.0, 3.0]
maxM = [4.0, 5.0]
)toml";

// a v2 pack loads from a file on disk.
TEST(GamePackV2, LoadsFromFile) {
    fs::path base = fs::temp_directory_path() / "tempo_v2_test";
    fs::remove_all(base);
    write_file(base / "tempo" / "pack.toml", kV2Pack);

    auto pack = tempo::GamePack::load(base / "tempo" / "pack.toml");
    EXPECT_TRUE(pack.handle() != nullptr);
    fs::remove_all(base);
}

} // namespace
