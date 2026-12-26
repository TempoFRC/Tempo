# Tempo for Python

## Use in a robot project

The same `robotpy-tempo` package supports RobotPy 2026 and 2027.
Desktop wheels target Windows and Linux. There is no macOS wheel.

In `pyproject.toml`, add `robotpy-tempo==<version>` to `requires` under
`[tool.robotpy]`. Use the version on the
[installation page](https://docs.tempofrc.com/getting-started/installation/).
For command-based projects, include `commands2` in `components`.

Run `robotpy sync` to install the package, then `robotpy deploy` when the
robot code is ready. The [Python examples](../examples/README.md) include
complete projects.

## Build and test

The `tempo` package calls the Rust core through ctypes. Build the core first.
From the repository root in a Python virtual environment:

```sh
cargo build --manifest-path rust/Cargo.toml --release -p tempo-core
python -m pip install -e "./python[test]"
cd python
sh run-suites.sh
```

The `test` extra installs pytest and `robotpy-commands-v2`. Use
`run-suites.sh` for the full suite. Running pytest alone can skip the
`tempo/wpi/` tests when `commands2` is missing.

The script runs `tests/` on the default interpreter, repeats it if RobotPy
uses a different environment, then runs `robot_sim/` under RobotPy. The last
suite runs robot programs and Python examples from the docs in HAL simulation.

The script checks `TEMPO_WPI_PYTHON`, `.venv-wpi/bin/python` and the default
interpreter in that order. It fails if the selected interpreter can't import
`commands2`. For RobotPy 2027, set `TEMPO_WPI_PYTHON` to a Python with the
2027 pre-release installed.

Arguments pass through to pytest. A bare argument, including a test path or
the value in `-k pattern`, skips `robot_sim/`.
See [Building and testing](../docs/contributing/testing.md).

## Build the wheels

From the repository root:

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
glibc symbol version the library imports. A macOS build needs a macOS host.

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
