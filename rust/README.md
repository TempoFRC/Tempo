# Tempo Rust crates

| Directory | Package | What it is |
| --- | --- | --- |
| `core` | `tempo-core` | The planner, follower and auto runtime, plus the C ABI that the Java, Python and C++ bindings load |
| `wasm` | `wasm` | WebAssembly bindings over `tempo-core` for Tempo's GUI |

Run the commands below from the repository root. CI uses Rust 1.97.1.
The `rust/Cargo.toml` workspace includes only `core`. The `wasm` workspace
has its own `Cargo.lock` and depends on `core` by path.

## tempo-core

```sh
cargo test --manifest-path rust/Cargo.toml -p tempo-core
cargo fmt --manifest-path rust/Cargo.toml --all --check
cargo clippy --manifest-path rust/Cargo.toml --all-targets -- -D warnings
```

Run the release tests with
`cargo test --manifest-path rust/Cargo.toml --release -p tempo-core`.
Calls to debug-only test hooks need the same `#[cfg(debug_assertions)]`
guard as the hooks.

To build the desktop library for C++ tests and local Java and Python runs:

```sh
cargo build --manifest-path rust/Cargo.toml --release -p tempo-core
```

It writes `rust/target/release/libtempo_core.so` (`libtempo_core.dylib` on
macOS, `tempo_core.dll` on Windows).

In `java/`, Gradle finds the FRC cross compilers for `buildRustRoboRio` and
`buildRustSystemcore`. To run Cargo directly for `arm-unknown-linux-gnueabi`
on Linux or macOS, set `CARGO_TARGET_ARM_UNKNOWN_LINUX_GNUEABI_LINKER` to
the roboRIO GCC.

## wasm

Native tests, including the `conformance` feature:

```sh
cargo test --manifest-path rust/wasm/Cargo.toml
cargo test --manifest-path rust/wasm/Cargo.toml --features conformance
```

Build the [editor](../gui/README.md) package with `wasm-pack` and the
`wasm32-unknown-unknown` target:

```sh
wasm-pack build rust/wasm --target web \
  --out-dir "$PWD/gui/wasm/web" --release -- --locked
```

It writes `wasm.js` and `wasm_bg.wasm`. Native tests don't run the wasm32
exports, so changes to the preview or the wasm boundary also need the Node
contract tests in
[Building and testing](../docs/contributing/testing.md#per-language-suites).

[Building and testing](../docs/contributing/testing.md) has the full gate list,
and [repository layout](../docs/contributing/repositoryLayout.md) covers the rest
of the tree.
