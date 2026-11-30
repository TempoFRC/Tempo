# Field packs for tests

Copies of the REBUILT 2026 field that tests load by path. They don't change
when the [bundled pack](../../../../assets/fields/rebuilt-2026.toml) does.

| File | Geometry | Used by |
| --- | --- | --- |
| `rebuilt2026Legacy.toml` | Both alliances authored, with explicit alliance naming | The frozen sequencing traces and route tests in every language |
| `rebuilt2026Derived.toml` | Blue half authored, red half derived from the declared symmetry | Rust, Java and Python tests, including the terrain crossing tests |
| `rebuilt2026Field.toml` | The FE-2026 Rev B field drawings | Core tests and the Java simulation test robot in `tests/robot/java_sim` |
| `rebuilt2026Sim.toml` | maple-sim 0.4.0-beta colliders, including their asymmetric obstacles | Core pack tests and the wasm preview tests |
| `rebuilt2026FieldCenter.toml` | `rebuilt2026Field.toml` with `origin = "fieldCenter"` and the axes turned 180 degrees | `rust/core/tests/field_center_frame.rs`, which checks it against `rebuilt2026Field.toml` |

Leave the bytes of these files alone, header comments included. The headers
still name the packs by their original file names, like
`rebuilt-2026-sim.toml`. The sequencing traces load `rebuilt2026Legacy.toml`,
so it is frozen along with them.
