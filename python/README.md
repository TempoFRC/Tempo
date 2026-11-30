# Tempo for Python

The `robotpy-tempo` package for RobotPy robot projects. The `tempo` module
calls the Rust core through ctypes.

- `tempo/` is the package, with the WPILib command adapter in `tempo/wpi/`.
- `tests/` is the unit suite.
- `robot_sim/` runs whole robot programs under RobotPy's HAL simulation,
  and the Python code blocks from the docs site.

## Use in a robot project

Add `robotpy-tempo==<version>` to `requires` in the project's
`pyproject.toml`, then run `robotpy sync` and `robotpy deploy`. The same
release works with RobotPy 2026 and 2027, because `tempo` reads the year from
the installed RobotPy. The [installation
page](https://docs.tempofrc.com/getting-started/installation/) has the steps.

## Build and test

In a checkout, `tempo/_native.py` loads the core from `rust/target/release`,
so build it first. From the repository root:

```sh
cargo build --manifest-path rust/Cargo.toml --release -p tempo-core
python -m pip install -e "./python[test]"
cd python
sh run-suites.sh
```

The `test` extra installs pytest and `robotpy-commands-v2`.

`run-suites.sh` is the only Python gate. A bare `python -m pytest` isn't
enough, because the `tempo/wpi` tests skip themselves when `commands2` is
missing and the run still reports green. The script runs pytest on the default
interpreter, then on one with RobotPy, then runs `robot_sim/` on the RobotPy
one. It takes the RobotPy interpreter from `TEMPO_WPI_PYTHON`, else
`.venv-wpi/bin/python`, else the default interpreter if it has `commands2`, and
fails when there is none. Arguments pass through to pytest, and a run given a
test path leaves `robot_sim/` out.

To test RobotPy 2027, point `TEMPO_WPI_PYTHON` at an interpreter with a RobotPy
2027 pre-release and run the script again.
[Building and testing](../docs/contributing/testing.md) has the details.

## Build the wheels

```sh
sh python/build-wheels.sh <version>
```

This builds the core for each target and four wheels into
`python/dist-wheels/`, one set for RobotPy 2026 and 2027:

| Wheel tag | Library | Installed on |
|---|---|---|
| `manylinux_2_<N>_x86_64` | Linux x86-64 | Linux desktops |
| `win_amd64` | Windows x86-64 | Windows desktops |
| `manylinux_2_<N>_aarch64` | SystemCore | SystemCore, ARM64 Linux |
| `any` | roboRIO, in `tempo/native/roborio/` | the roboRIO |

PyPI doesn't take `linux_roborio` or `linux_systemcore` wheels. The SystemCore
installer also downloads manylinux AArch64 wheels, and the roboRIO installer
falls back to a `py3-none-any` wheel. pip prefers a platform wheel, so only the
roboRIO and computers with no wheel of their own get the `any` wheel, and
`tempo/_native.py` loads its library on a roboRIO only. `<N>` is the newest
glibc symbol version the library imports. macOS wheels need a macOS host and
aren't built here.

`<version>` has to match the version in `pyproject.toml`. RobotPy projects pin
one `robotpy-tempo` version, so every drop needs a new version, and the script
refuses the version it built last. It needs the roboRIO and SystemCore GCCs,
MinGW-w64 (or `TEMPO_SKIP_WINDOWS=1`), `readelf`, uv or the `build` package,
and CPython 3.14 and 3.15 for the robot wheels' bytecode. The comment at the
top of the script lists the variables that override each toolchain.

`hatch_build.py` reads these variables for each wheel:

- `TEMPO_NATIVE_LIB`: a prebuilt core to ship in the wheel. Without it the
  wheel is pure Python.
- `TEMPO_WHEEL_PLATFORM`: the platform tag, by default the building
  interpreter's, or `roborio` for the `any` wheel with the roboRIO library. The
  `roborio` and `manylinux_*_aarch64` wheels' libraries are checked against
  the robot's architecture.
- `TEMPO_WHEEL_VERSION`: the wheel version, checked against `pyproject.toml`.
- `TEMPO_ROBOT_PYTHON_314` and `TEMPO_ROBOT_PYTHON_315`: the interpreters that
  compile a robot wheel's `-O` bytecode, by default `python3.14` and
  `python3.15` on the `PATH`.

## License

`robotpy-tempo` is under [MIT](LICENSE-MIT) or [Apache 2.0](LICENSE-APACHE).
The wheel also carries the CORE-MATH notice in `tempo/LICENSES/core-math.txt`.
