# Tempo's GUI

The path, auto and game-pack editor for [Tempo](../README.md). One React
app in `web/` runs in the browser and inside the Tauri desktop app in
`desktop/`. Both plan with the Rust core compiled to WebAssembly, and only the
desktop app writes into a robot project.

Teams can use the web version at https://gui.tempofrc.com or install the
desktop app from the [GitHub releases](https://github.com/TempoFRC/Tempo/releases).
How to use it is in the [GUI docs](https://docs.tempofrc.com/gui/export/).

## Requirements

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

For the desktop window, run this from `gui` after the same setup:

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

The web build is static and needs no COOP/COEP headers. The browser keeps the
workspace per site, so export a workspace backup before moving to another
host.

This builds the desktop bundle for the current platform:

```sh
npm run desktop -- build
```

Without `TAURI_SIGNING_PRIVATE_KEY` set it still builds the app but leaves out
the updater signatures.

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

## Sync robot code

The desktop app writes the robot config, the autos and the waypoints into
files in the robot project. It reads edits made in those files back before
each write. [Export robot code](https://docs.tempofrc.com/gui/export/) shows
how teams use it, and
[Files for generated code](../docs/contributing/gui-app.md#files-for-generated-code)
has the rules for what it writes where.

Before each write the app backs the file up under `code-sync/backups/` in its
data directory and keeps the last three backups of each file.

## Robot constants

In the desktop app, **Choose files...** under Robot constants on the Robot
screen connects the robot project's constants files, like `Constants.java`,
`TunerConstants.java`, `constants.py` or `Constants.h`. **Add binding** then
ties a robot property to one of their constants, and the property follows the
file's value. Generated Java refers to the constant, and Python and C++ write
its value. A plain number needs a source unit. Editing a bound property by
hand removes its binding.

## Source layout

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
