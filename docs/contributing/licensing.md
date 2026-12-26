# Licenses and notices

Tempo's source licenses are [MIT](../../LICENSE-MIT) and
[Apache-2.0](../../LICENSE-APACHE). Keep component and third-party notices with
the source or assets they cover.

| Component | Notices |
|---|---|
| Editor | [MIT](../../gui/LICENSE-MIT), [Apache-2.0](../../gui/LICENSE-APACHE) |
| Documentation site | [MIT](../../website/LICENSE-MIT), [Apache-2.0](../../website/LICENSE-APACHE) |
| Robot examples and test robots | Each project's license; `tests/robot/java_sim` also carries [AdvantageKit](../../tests/robot/java_sim/AdvantageKit-License.md) and [WPILib](../../tests/robot/java_sim/WPILib-License.md) notices |
| Editor field images (`gui/web/public/fields/field-{2024,2025,2026}.png`) | [PathPlanner MIT license](../../gui/web/public/fields/LICENSE-PathPlanner.txt). Unmodified `images/field{24,25,26}.png` from mjansen4857/pathplanner at `e02bbf31`, plus a copy of each turned 180 degrees (`field-<year>-center.png`); the notice ships in the web bundle and desktop installers under `LICENSES/` |
| Inter fonts | [Shared font license](../../assets/fonts/inter/OFL.txt) |
| Core math (`rust/core/src/portable_math/`) | [CORE-MATH](../../rust/core/LICENSES/core-math.txt) |
| Offline vendordep bundles | Third-party Java libraries, unmodified from Maven Central: JNA (Apache-2.0 or LGPL-2.1-or-later) in every bundle; gson and error_prone_annotations (Apache-2.0) in the alpha-6 bundle. `maven/com/tempo/THIRD-PARTY-NOTICES.txt` in the zip names each with its license |

The Rust core compiles the CORE-MATH port into every native and wasm build it
ships, so the notice travels with each artifact. The Java jar holds it under
`META-INF/`, and each C++ and core archive at its root beside Tempo's licenses.
`verifyNativePackaging` and `verifyCppPackaging` fail when a packaged jar or
archive, including one dropped into `cpp/dist-inbox/`, lacks any of the three
license files. The Python package carries `tempo/LICENSES/core-math.txt` and
declares its license in the package metadata, and the wasm-pack package carries
`LICENSE-CORE-MATH`, which wasm-pack copies from `rust/wasm/`. The editor web
bundle holds Tempo's licenses and the notice under `LICENSES/`, and the desktop
installers (AppImage, deb, exe) install the same three files as Tauri resources
through `bundle.resources` in `gui/desktop/tauri.conf.json`.
`python/tests/test_license_files.py` compares each copy with its source.

An offline bundle carries the libraries the `tempo-java` POM names that the WPILib install
does not hold.
`stageOfflineThirdParty` in `java/build.gradle` reads each one's license from its POM or a
parent POM, refuses a library that declares none, and writes the notices file with the
Apache License 2.0 text, because the gson and error_prone_annotations jars hold no copy of
it. JNA's jar holds both of its license texts. `offlineBundle` fails on a zip that carries a
third-party library and no notices file. Adding a dependency to `tempo-java` means reading
its license before it ships in a bundle.

Source headers can carry additional attribution, including the upstream notice
in the Java example's `RobotBumpSim.java`. Generated-source manifests and
license hashes are build inputs, and removing them breaks provenance
verification.

The editor's npm manifest, its Tauri manifest and its component license files
all declare MIT or Apache-2.0. License metadata changes require a review of the
component and third-party notices.
