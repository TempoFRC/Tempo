# Tempo C++ bindings

The C++23 wrapper over the Tempo Rust core and the WPILib adapter for 2026 and
2027. It calls the same C ABI as the Java and Python bindings.

## Use in a robot project

Install the Tempo vendordep for the project's WPILib version, following
[Installation](https://docs.tempofrc.com/getting-started/installation/). The
vendordep brings the wrapper, the headers, the WPILib adapter and the shared
Rust library.

| WPILib | Artifact version |
| --- | --- |
| 2026 | `0.9.0` |
| 2027 alpha-6 | `0.9.0-wpilib2027-alpha6` |
| 2027 alpha-7 | `0.9.0-wpilib2027-alpha7` |
| 2027 alpha-8 | `0.9.0-wpilib2027-alpha8` |

The C++ robot projects in [`examples/cpp`](../examples/README.md) are public
templates with Tempo added. The API is on the
[docs site](https://docs.tempofrc.com).

## Build and test the wrapper

This needs Rust, CMake 3.21 or later, a C++23 compiler and Python 3, because
configure runs `tools/packs/sync-bundled-pack.py`. CMake fetches nlohmann/json and
GoogleTest. From the repository root on Linux:

```bash
cargo build --manifest-path rust/Cargo.toml --release -p tempo-core
cmake -S cpp -B cpp/build -DCMAKE_BUILD_TYPE=Release
cmake --build cpp/build
cmake -E copy_if_different rust/target/release/libtempo_core.so cpp/build/libtempo_core.so
ctest --test-dir cpp/build --output-on-failure
```

The tests load `libtempo_core` at runtime. CMake looks for it in
`rust/target/release` at configure time and copies it next to the tests after
each build. Pass `-DTEMPO_CORE_DIR=<dir>` to test a core built somewhere else.
Configure fails when the directory has no `libtempo_core`. A Rust-only rebuild
can leave the test target up to date, and the `copy_if_different` line
refreshes the library in that case.

macOS uses `libtempo_core.dylib`. On Windows, run `.\cpp\build.ps1` from
PowerShell. It builds the core, configures CMake with the Visual Studio 2022
generator, builds and runs CTest, and `Get-Help .\cpp\build.ps1` lists its
switches. [Windows testing](../docs/contributing/windows.md) has the full setup.
With CMake 4.x, add `-DCMAKE_POLICY_VERSION_MINIMUM=3.5` at configure time
because nlohmann/json declares an older policy minimum.

## WPILib adapter

The default CMake build leaves the adapter out. To build and run its tests,
follow the [packaged consumer commands](../docs/contributing/testing.md#the-packaged-c-consumer-gate).
They publish local C++ artifacts, install the generated vendordep in
`tests/robot/cpp_docs`, and run the adapter tests there. `sh gradlew build` in
`java/` runs `checkWpiAdapter`, which compiles the adapter against real WPILib
headers but runs no tests.

To build the adapter from source, add `cpp/` to a CMake project that provides
the WPILib targets:

```cmake
set(TEMPO_BUILD_WPILIB ON)
add_subdirectory(path/to/tempo/cpp)
target_link_libraries(tempo PRIVATE wpilibc wpimath ntcore wpiutil)
target_link_libraries(tempo_wpi PUBLIC wpilibc wpimath ntcore wpiutil)
```

`TEMPO_WPILIB_YEAR` is `2026` or `2027` (default `2026`), and
`TEMPO_WPILIB_INCLUDE_DIRS` adds header directories that aren't on the
compiler's search path. In a robot project, `include/tempo/wpi/WpiCompat.h`
detects the season from the WPILib headers, and `-DTEMPO_WPILIB_YEAR=2027`
overrides that. The headers and the prebuilt archives must be the same season.

Setting `TEMPO_WPILIB_HEADERS_<year>` at configure time to a season's unpacked
WPILib headers adds tests that compile the adapter headers against them.
[Building and testing](../docs/contributing/testing.md#per-language-suites) says
how to stage those headers.

## Lifetimes

- `GamePack` and `Replanner` are move-only, and their destructors release the
  native handles. `Replanner::build` can keep a pointer into the pack it was
  given, so keep that pack alive and unmoved while the replanner runs.
- An auto must outlive every chooser that lists it, because chooser options
  point at the autos.
- The C structs in `include/tempo/detail/Native.h` mirror
  `rust/core/src/ffi.rs`, and `static_assert`s check their layouts.

The differences between the C++, Java and Python wrappers are in
[wrapper conventions](../docs/contributing/wrappers.md), and the C ABI is in the
[FFI contract](../docs/contributing/ffi-contract.md).

<a id="shipping-it-the-vendordep"></a>

## Build the vendordep

`Tempo.json` names two C++ dependencies:

| Artifact | Contents |
| --- | --- |
| `com.tempo:tempo-cpp` | Static wrapper archive with the WPILib adapter, headers and sources |
| `com.tempo:tempo-core` | Shared Rust library loaded at runtime |

The wrapper archive links into the robot program, and the shared Rust library
is deployed with it. The public headers don't include nlohmann/json.
[Building and testing](../docs/contributing/testing.md#building-the-vendordep-and-robot-natives)
covers the toolchains, the platform matrix and checking the packaged artifacts.
