# Tempo's GUI

Open the [browser editor](https://gui.tempofrc.com) or download the desktop
app from [GitHub releases](https://github.com/TempoFRC/Tempo/releases).
Both use [Tempo](../README.md) to plan paths and autos. Only the desktop app
can write to a robot project.

## Sync robot code

In the browser, open **Code** and click **Copy** for each block. In the
desktop app, open **Code** and click **Setup guide** to choose the robot
project and the files for the config, autos and waypoints.
[Export robot code](https://docs.tempofrc.com/gui/export/) shows where to
paste the drivetrain call.

The desktop app reads edits to the config and autos back into the workspace.
If **Read edits back** is off for a file, the next write replaces those edits.
Before replacing an existing file, the app saves a backup under
`code-sync/backups/` in its data directory. It keeps the last three per file.
See [Files for generated code](../docs/contributing/gui-app.md#files-for-generated-code).

## Robot constants

In the desktop app, connect a robot project on **Code** first.

1. On **Robot**, under **Robot constants**, click **Choose files...** and
   select the project's constants files. Click **Change files...** to edit
   an existing selection.
2. Click **Add binding**. Pick a **Robot property** and a **Source constant**.
3. Choose the **Source unit** if prompted, check the **Resolved value** and
   click **Use constant**.

The property follows the constant's value. Editing the property by hand
removes the binding.

For new bindings, Java uses the constant's name. Python and C++ use its
value. The editor built from this checkout also keeps constant names it
recognizes in an existing Python or C++ config.

## Requirements

To build the editor from source:

- Node 24 (`.node-version` in the repository root)
- Python 3, because Vite runs `tools/packs/sync-bundled-pack.py` every time it starts
- Rust 1.97.1 with the `wasm32-unknown-unknown` target
- `wasm-pack` 0.15.0
- For the desktop app, the [Tauri system packages](https://v2.tauri.app/start/prerequisites/)
  for the platform

## Run it

Build the planner from the repository root, then install and start the dev
server:

```sh
wasm-pack build rust/wasm --target web \
  --out-dir "$PWD/gui/wasm/web" --release -- --locked
cd gui
npm ci
npm ci --prefix web
npm run dev
```

The editor is at http://localhost:1420. It can't plan without `wasm/web/`, so
rebuild it after any change under `rust/core` or `rust/wasm`.

To open a desktop window, run this from `gui/` after the same setup:

```sh
npm run desktop -- dev
```

## Build

From `gui`, this builds the web bundle into `dist/` and serves it on
port 8080 (set `PORT` to change it):

```sh
npm run build
npm run serve
```

The static site needs no COOP/COEP headers. Browser workspaces are local to
each site. Export a workspace backup before changing hosts.

To build the desktop bundle for the current platform:

```sh
npm run desktop -- build
```

Without `TAURI_SIGNING_PRIVATE_KEY`, the build omits updater signatures.

## Test

From `gui`:

```sh
npm run check
npm test
```

`check` runs the TypeScript compiler and `test` runs Vitest. The unit tests
plan with the real `wasm/web/` package, so build it first. The desktop
shell's Rust tests run from the repository root:

```sh
cargo test --manifest-path gui/desktop/Cargo.toml
```

The browser scripts in `web/tests/` drive Chromium against a running editor.
With the dev server up:

```sh
TEMPO_EDITOR_URL=http://localhost:1420 npm run test:ui --prefix web
```

`TEMPO_EDITOR_CHROMIUM_PATH` picks a Chromium executable and
`TEMPO_EDITOR_SCREENSHOTS` saves screenshots to a folder. The other scripts
are listed under [Browser tests](../docs/contributing/editor-app.md#browser-tests),
and CI's editor gates are under
[Frontend checks](../docs/contributing/testing.md#frontend-checks).

## Source layout

The browser and Tauri app run the same React editor and WebAssembly planner.

| Path | Contains |
| --- | --- |
| `web/` | The React app, its tests and the Vite config |
| `desktop/` | The Tauri shell, a separate Cargo package with its own `Cargo.lock` |
| `scripts/` | The bundle build, the static server, the Tauri launcher and the icon generator |
| `wasm/web/` | The generated planner package (not in git) |
| `dist/` | The assembled bundle both targets serve (not in git) |

The folders under `web/src/` are described in
[the editor chapter](../docs/contributing/editor-app.md#source-layout).
`npm run icons` regenerates `desktop/icons/` from
[the Tempo icon](../assets/brand/tempoIcon.svg).

## License

The editor is available under [MIT](LICENSE-MIT) or [Apache 2.0](LICENSE-APACHE).
The bundled field images are PathPlanner's, under the MIT license in
`web/public/fields/LICENSE-PathPlanner.txt`, and the Inter font is under the
[SIL Open Font License](../assets/fonts/inter/OFL.txt).
