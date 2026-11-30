# Contributing to Tempo

This book is for work on Tempo itself: the Rust core, the language bindings,
the editor, the docs site and releases. The guides for robot teams are on the
[docs site](../../website/src/content/docs/index.mdx). Paths in these guides are
relative to the repository root unless a guide says otherwise.

## What Tempo is made of

One Rust crate plans and drives every route. The bindings reach it through a C
ABI and the editor reaches it through WebAssembly.

```text
                         rust/core (crate tempo-core)
        planning, trajectories, following, replanning, leg sequencing
                                     |
            +------------------------+------------------------+
            |                                                 |
   C ABI: rust/core/src/ffi.rs                       rust/wasm (wasm-bindgen)
            |                                                 |
   +--------+---------+----------------+                    gui
   |                  |                |            (browser and Tauri desktop)
 java/            python/            cpp/
 (vendordep)      (wheels)           (vendordep)
   |                  |                |
   +--------- WPILib robot programs ---+
             2026 (roboRIO) and 2027 (SystemCore)
```

The core does the path search, the velocity profile, the follower output each
robot loop, the replan decision and the path of a Setlist's connecting drive.
The bindings convert WPILib types and commands to and from the C ABI and
compile a Setlist's steps into a command tree. They also decide whether a
connecting drive is needed between two routes, using the shared rule in
`tests/fixtures/sequencing/routeJoins.json`, and they plan nothing themselves.
One source tree builds artifacts for WPILib 2026 and 2027.

| Path | Contains |
| --- | --- |
| `rust/core` | Field geometry, planning, trajectories, following, sequencing, the C ABI |
| `rust/wasm` | WebAssembly bindings over the same core |
| `java`, `python`, `cpp` | Robot-facing APIs, native loading, packaging, binding tests |
| `gui` | Browser editor, Tauri desktop shell, editor tests |
| `assets` | Bundled game packs, brand source, fonts |
| `tests/fixtures` | Cross-language expected results, frozen traces, ABI and API snapshots |
| `examples` | Public robot templates with Tempo added ([examples/](../../examples/README.md)) |
| `tests/robot` | The C++ docs-snippet robot and the Java simulation gate |
| `website` | The docs site, and the landing page in `website/landing` |
| `docs/contributing` | This book |

## Chapters

| Chapter | Pages |
| --- | --- |
| 1. Start here | [Working on Tempo](workingOnTempo.md), [Repository layout](repositoryLayout.md), [How a route runs](data-flow.md) |
| 2. Rust core | [Core modules](architecture.md), [Path planning](architecture-planning.md), [Trajectory and heading](architecture-motion.md), [Following, limits and calibration](architecture-following.md), [Replanner and auto runtime](architecture-runtime.md), [Replanning and rejoin](replanning.md), [Setlists and route joins](sequencing.md), [Game packs](game-packs.md), [Angular constraints](angularConstraints.md) |
| 3. FFI and bindings | [FFI contract](ffi-contract.md), [Wrapper policy](wrappers.md), [Two WPILib seasons](wpilib-years.md), [Fixtures and embeds](fixtures.md), [Pins and surfaces](pins-and-surfaces.md) |
| 4. Build and test | [Building and testing](testing.md), [Simulation validation](simValidation.md), [Testing on Windows](windows.md) |
| 5. Editor | [Web and desktop builds](editor-app.md), [GUI design guide](gui-app.md), [Editor design system](editor-design-system.md), [GUI authoring coverage](gui-parity.md), [Ending early and robot actions](auto-behavior.md) |
| 5. Guided course | [Guided editor course](tutorial.md), [Course curriculum](tutorial-curriculum.md) |
| 6. Docs and websites | [Docs site](docs-site.md), [Docs style guide](docs-style.md), [Docs example canon](docs-canon.md) |
| 7. Versions and licenses | [Stability and versioning](stability.md), [Licenses and notices](licensing.md) |

## Where to start for a task

| Task | Start with |
| --- | --- |
| First week on the code | [Working on Tempo](workingOnTempo.md), then [How a route runs](data-flow.md) |
| Change planning or path shape | [Core modules](architecture.md), then [Path planning](architecture-planning.md) |
| Change what happens when the robot drifts | [Replanning and rejoin](replanning.md) |
| Change how a Setlist runs routes or hooks | [Setlists and route joins](sequencing.md) |
| Add an FFI function or a Composer option | [FFI contract](ffi-contract.md#adding-a-new-ffi-function), then [Wrapper policy](wrappers.md#the-porting-checklist) |
| Something differs between 2026 and 2027 | [Two WPILib seasons](wpilib-years.md) |
| A fixture, pin or trace check fails | [Fixtures and embeds](fixtures.md), then [Pins and surfaces](pins-and-surfaces.md) |
| Add or change a game pack | [Game packs](game-packs.md) |
| A build or test fails | [Building and testing](testing.md) |
| A robot loop runs slow | [Wrapper policy](wrappers.md#the-loop-budget), then [Replanner and auto runtime](architecture-runtime.md) |
| Change the editor | [Web and desktop builds](editor-app.md), then the [GUI design guide](gui-app.md) |
| Change the docs site | [Docs site](docs-site.md) and the [Docs style guide](docs-style.md) |

Work goes on a dedicated branch and reaches `master` through a reviewed pull
request ([Working on Tempo](workingOnTempo.md#branches-and-pull-requests)).
