# Contributing to Tempo

Start with [Working on Tempo](workingOnTempo.md). Each change goes on a
[separate branch](workingOnTempo.md#branches-and-pull-requests) and reaches
`master` through a reviewed pull request. Paths in these guides are relative
to the repository root unless noted.

For robot code, see the [team guides](../../website/src/content/docs/index.mdx)
and the projects in [`examples/`](../../examples/README.md).

## Where to start for a task

| Task | Guide |
| --- | --- |
| Build a component or debug a failed test | [Building and testing](testing.md) |
| Trace a route from robot code to the core | [How a route runs](data-flow.md) |
| Change the shape of a path | [Path planning](architecture-planning.md) |
| Change how the robot gets back on its path | [Replanning and rejoin](replanning.md) |
| Change how a Setlist runs routes or hooks | [Setlists and route joins](sequencing.md) |
| Add an FFI function or a Composer option | [Adding a new FFI function](ffi-contract.md#adding-a-new-ffi-function) and [the porting checklist](wrappers.md#the-porting-checklist) |
| Check a difference between 2026 and 2027 | [Two WPILib seasons](wpilib-years.md) |
| Fix a fixture, pin or trace check | [Fixtures and embeds](fixtures.md) and [pins and surfaces](pins-and-surfaces.md) |
| Add or change a game pack | [Game packs](game-packs.md) |
| Investigate a slow robot loop | [The loop budget](wrappers.md#the-loop-budget) and [replanner and auto runtime](architecture-runtime.md) |
| Run the editor locally | [Web and desktop builds](editor-app.md) |
| Edit a docs page | [Docs site](docs-site.md) and [docs style guide](docs-style.md) |

## What Tempo is made of

The Rust core plans the route. On each robot loop, the follower computes
the drive speeds. Java, Python and C++ call the core through its C ABI.
The browser and desktop editors use the same core through WebAssembly.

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

The bindings turn a Setlist into WPILib commands. Between routes, they check
whether the robot needs to drive to the next start pose. The core plans that
drive. All three bindings test the same cases in
`tests/fixtures/sequencing/routeJoins.json`.

## Chapters

| Area | Guides |
| --- | --- |
| Start here | [Working on Tempo](workingOnTempo.md), [Repository layout](repositoryLayout.md), [How a route runs](data-flow.md) |
| Rust core | [Core modules](architecture.md), [Path planning](architecture-planning.md), [Trajectory and heading](architecture-motion.md), [Following, limits and calibration](architecture-following.md), [Replanner and auto runtime](architecture-runtime.md), [Replanning and rejoin](replanning.md), [Setlists and route joins](sequencing.md), [Game packs](game-packs.md), [Angular constraints](angularConstraints.md) |
| FFI and bindings | [FFI contract](ffi-contract.md), [Wrapper policy](wrappers.md), [Two WPILib seasons](wpilib-years.md), [Fixtures and embeds](fixtures.md), [Pins and surfaces](pins-and-surfaces.md) |
| Build and test | [Building and testing](testing.md), [Simulation validation](simValidation.md), [Testing on Windows](windows.md) |
| Editor | [Web and desktop builds](editor-app.md), [GUI design guide](gui-app.md), [Editor design system](editor-design-system.md), [GUI authoring coverage](gui-parity.md), [Ending early and robot actions](auto-behavior.md), [Guided editor course](tutorial.md), [Course curriculum](tutorial-curriculum.md) |
| Docs and websites | [Docs site](docs-site.md), [Docs style guide](docs-style.md), [Docs example canon](docs-canon.md) |
| Versions and licenses | [Stability and versioning](stability.md), [Licenses and notices](licensing.md) |
