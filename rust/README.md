# Tempo Rust crates

| Directory | Package | What it is |
| --- | --- | --- |
| `core` | `tempo-core` | The planner, follower and auto runtime, plus the C ABI that the Java, Python and C++ bindings load |
| `wasm` | `wasm` | WebAssembly bindings over `tempo-core` for Tempo's GUI |

`rust/Cargo.toml` is the workspace for `core`. `wasm` is a separate workspace
with its own `Cargo.lock`, and it depends on `core` by path. CI uses Rust
1.97.1.

## tempo-core

From the repository root:

```sh
cargo test --manifest-path rust/Cargo.toml -p tempo-core
cargo fmt --manifest-path rust/Cargo.toml --all --check
cargo clippy --manifest-path rust/Cargo.toml --all-targets -- -D warnings
```

The release build of the tests has to compile too:
`cargo test --manifest-path rust/Cargo.toml --release -p tempo-core`. Debug-only
test hooks are behind `#[cfg(debug_assertions)]`, and every call site needs the
same guard.

The desktop library for the C++ tests and source-checkout Java and Python runs
is a release build:

```sh
cargo build --manifest-path rust/Cargo.toml --release -p tempo-core
```

It writes `rust/target/release/libtempo_core.so` (`libtempo_core.dylib` on
macOS, `tempo_core.dll` on Windows). Gradle builds the roboRIO and SystemCore
libraries with `buildRustRoboRio` and `buildRustSystemcore` in `java/`, and it
finds the FRC cross compilers itself. Running cargo
directly for `arm-unknown-linux-gnueabi` on Linux or macOS needs
`CARGO_TARGET_ARM_UNKNOWN_LINUX_GNUEABI_LINKER` set to the roboRIO gcc.

## wasm

Native tests, including the `conformance` feature:

```sh
cargo test --manifest-path rust/wasm/Cargo.toml
cargo test --manifest-path rust/wasm/Cargo.toml --features conformance
```

The package Tempo's GUI loads needs the `wasm32-unknown-unknown` target and
`wasm-pack`:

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
