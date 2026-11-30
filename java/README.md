# Tempo Java bindings

The `com.tempo` library for WPILib Java robot projects. It calls the Rust
core's C ABI through JNA, and the JAR carries the core's native library for
the robot and for desktop simulation.

## Use in a robot project

Teams install Tempo as a vendordep. In WPILib VS Code, run **WPILib: Manage
Vendor Libraries**, choose **Install new libraries (online)** and paste the
vendor URL. For WPILib 2026 it's `https://maven.tempofrc.com/Tempo.json`, and
each 2027 alpha has its own, such as
`https://maven.tempofrc.com/Tempo-wpilib2027-alpha8.json`. The
[installation page](https://docs.tempofrc.com/getting-started/installation/)
lists every vendor URL and the offline bundle.

## Build and test

The build needs Rust (`cargo` on the `PATH`), a JDK, Python 3, CMake and a C++
compiler. From `java/`:

```sh
sh gradlew build
```

The JDK picks the WPILib year. JDK 25 or newer builds 2027, and anything older
builds 2026. Pass `-PwpilibYear=2026` or `-PwpilibYear=2027` to set it,
but a 2027 build still needs JDK 25. `build` runs the Java tests and
the C++ header and WPILib adapter compile checks. To run one test class:

```sh
sh gradlew test --tests com.tempo.ComposerTest
```

### WPILib 2027

Each 2027 alpha is its own build with its own artifact version, ending in
`-wpilib2027-<bundle>`. Pick one with `-Pwpilib2027Bundle=alpha6`, `alpha7` or
`alpha8`. The default is `alpha8`, and the bundles are the rows of
`wpilib2027Bundles` in `build.gradle`.

```sh
sh gradlew build -PwpilibYear=2027 -Pwpilib2027Bundle=alpha7
```

The code is written once, with the 2026 WPILib names, in `src/main/java` and
`src/test/java`. A 2027 build translates that tree through
`wpilib2027Imports.tsv` into a generated source set. Files the table can't
translate have 2027 versions in `src/{main,test}/java-wpilib2027/` (and
`java-wpilib2027-<bundle>/` for one alpha), which replace the translated ones.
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

The publish checks that the JAR has the robot's native library, so it needs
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
