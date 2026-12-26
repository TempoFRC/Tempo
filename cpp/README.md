# Tempo C++ bindings

## Use in a robot project

Check the GradleRIO version in `build.gradle` and install the matching
[Tempo vendordep](https://docs.tempofrc.com/getting-started/installation/).
It includes the C++23 wrapper, headers, WPILib adapter and shared Rust library.

| WPILib | Artifact version |
| --- | --- |
| 2026 | `0.10.0` |
| 2027 alpha-6 | `0.10.0-wpilib2027-alpha6` |
| 2027 alpha-7 | `0.10.0-wpilib2027-alpha7` |
| 2027 alpha-8 | `0.10.0-wpilib2027-alpha8` |
| 2027 beta 1 | `0.10.0-wpilib2027-beta1` |

Next, [configure the robot](https://docs.tempofrc.com/getting-started/robot-setup/)
or open a [C++ example](../examples/README.md). For simulation, set
`includeDesktopSupport = true` in the robot project's `build.gradle`.

## Build and test the wrapper

Use Rust, CMake 3.21 or later, a C++23 compiler and Python 3. CMake runs
`tools/packs/sync-bundled-pack.py` and fetches nlohmann/json and GoogleTest.
With CMake 4.x, add `-DCMAKE_POLICY_VERSION_MINIMUM=3.5` to the configure
command because nlohmann/json declares an older policy minimum.

From the repository root on Linux:

```bash
cargo build --manifest-path rust/Cargo.toml --release -p tempo-core
cmake -S cpp -B cpp/build -DCMAKE_BUILD_TYPE=Release
cmake --build cpp/build
cmake -E copy_if_different rust/target/release/libtempo_core.so cpp/build/libtempo_core.so
ctest --test-dir cpp/build --output-on-failure
```

CMake looks for `libtempo_core` in `rust/target/release` at configure time.
Use `-DTEMPO_CORE_DIR=<dir>` for another location. Configuration fails if
the library is missing.

After a Rust-only change, rerun the Cargo build and the `copy_if_different`
command before CTest. CMake copies the library next to the tests only when
it rebuilds the target.

macOS uses `libtempo_core.dylib`. On Windows, run `.\cpp\build.ps1` from
PowerShell. It builds the core, configures CMake with the Visual Studio 2022
generator, builds and runs CTest, and `Get-Help .\cpp\build.ps1` lists its
switches. [Windows testing](../docs/contributing/windows.md) has the full setup.

## WPILib adapter

The default CMake build leaves the adapter out. To build and run its tests,
follow the [packaged consumer commands](../docs/contributing/testing.md#the-packaged-c-consumer-gate).
They publish local C++ artifacts and install the generated vendordep in
`tests/robot/cpp_docs`. That project tests the adapter and runs C++ examples
from the [docs site](https://docs.tempofrc.com).

In `java/`, `sh gradlew build` runs `checkWpiAdapter`, which compiles the
adapter against WPILib headers but runs no adapter tests.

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

A `2027` build bundles game packs that measure from the field center, as WPILib
does from 2027 beta 1. The 2027 alphas measure from the blue corner, so a build
for one also needs `-DTEMPO_PACK_CENTER=OFF`.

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
