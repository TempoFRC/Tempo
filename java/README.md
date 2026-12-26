# Tempo Java bindings

## Use in a robot project

1. Check the GradleRIO version in `build.gradle`.
2. In WPILib VS Code, run **WPILib: Manage Vendor Libraries** and choose
   **Install new libraries (online)**.
3. Paste the vendor URL for that version.
   [Installation](https://docs.tempofrc.com/getting-started/installation/)
   lists each URL and the offline bundles.

For WPILib 2026 the URL is `https://maven.tempofrc.com/Tempo.json`.
Each supported 2027 release has its own URL. For beta 1, use
`https://maven.tempofrc.com/Tempo-wpilib2027-beta1.json`.

Next, [configure the robot](https://docs.tempofrc.com/getting-started/robot-setup/)
or open a [Java example](../examples/README.md).

## Build and test

The `com.tempo` library calls the Rust core through JNA. The JAR includes
the native library for the robot and desktop simulation.

Use JDK 17 for WPILib 2026 or JDK 25 for 2027. The build also needs Rust
(`cargo` on the `PATH`), Python 3, CMake and a C++ compiler. From `java/`:

```sh
sh gradlew build
```

Gradle selects 2027 on JDK 25 or newer and 2026 on older JDKs.
Override the selection with `-PwpilibYear=2026` or `-PwpilibYear=2027`.
A 2027 build still requires JDK 25 or newer.

The build runs the Java tests and compiles the C++ headers and WPILib
adapter. To run one test class:

```sh
sh gradlew test --tests com.tempo.ComposerTest
```

### WPILib 2027

Each 2027 build appends `-wpilib2027-<bundle>` to the artifact version.
The `wpilib2027Bundles` table in `build.gradle` lists `alpha6`, `alpha7`,
`alpha8` and `beta1` (default). To build for alpha-7:

```sh
sh gradlew build -PwpilibYear=2027 -Pwpilib2027Bundle=alpha7
```

The code is written once, with the 2026 WPILib names, in `src/main/java` and
`src/test/java`. A 2027 build translates that tree through
`wpilib2027Imports.tsv` into a generated source set. Files the table can't
translate have 2027 versions in `src/{main,test}/java-wpilib2027/` (and
`java-wpilib2027-<bundle>/` for one release), which replace the translated ones.
The build fails if any `edu.wpi.first` name is left after translation.
[WPILib years](../docs/contributing/wpilib-years.md) has the details.

### Test in a robot project

Publish the Java artifact to the stage repository in `build/vendordep-stage/maven/`:

```sh
sh gradlew publishMavenPublicationToTempoVendordepRepository -PwpilibYear=2026
```

The robot project adds that folder as a Maven repository, the way
`tests/robot/java_sim/build.gradle` does. Don't use `publishToMavenLocal`,
because every checkout and robot project on the computer shares `~/.m2`.

Publishing checks the JAR for the robot's native library. Use
the roboRIO GCC for 2026 or the SystemCore GCC for 2027. The build finds them
in the WPILib install, and `FRC_GCC_PATH` or `SYSTEMCORE_GCC_PATH` override that.

## Build the vendordep

```sh
sh gradlew vendordep
```

One run builds one WPILib line. 2026 goes to `dist/vendordep/` with
`Tempo.json`, and a 2027 bundle goes to `dist/vendordep-wpilib2027-<bundle>/`
with `Tempo-wpilib2027-<bundle>.json`. Each folder has the descriptor and a
Maven repository with `tempo-java`, `tempo-cpp` and `tempo-core`.

The task refuses to build without the full native matrix, which includes the
Windows and macOS C++ archives in `cpp/dist-inbox/`.
[Building and testing](../docs/contributing/testing.md#building-the-vendordep-and-robot-natives)
covers the toolchains and the `-PallowMissing...` flags for a desktop build.
