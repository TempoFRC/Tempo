# Stability and versioning

Tempo follows [semantic versioning](https://semver.org/) for APIs and
file formats starting with 1.0.0.

## Beta status

The beta starts at 0.9.0. Feature releases bump MINOR (0.9.0 -> 0.10.0)
and fixes alone bump PATCH (0.10.0 -> 0.10.1). The 2027 artifacts append
`-wpilib2027-<bundle>` to the `MAJOR.MINOR.PATCH` version.

Before 1.0, a minor release can break compatibility. Commit API changes
and their `tests/fixtures/api/` snapshots together.

## What is tracked

- Wrapper APIs: every public symbol in Java's `com.tempo.**`, Python's `tempo`
  (plus `tempo.wpi` and `tempo.sim`), and the C++ headers under `tempo/`. All three share
  authoring semantics and file formats. Units, ownership, overloads, drivetrain
  wiring, and scheduler integration differ by language (see [wrappers.md](wrappers.md)).
- File formats: `.tempo-auto` and the
  [game-pack TOML vocabulary](../../website/src/content/docs/reference/formats/game-pack-toml.mdx).

Compare the committed snapshots with the public declarations during
review. The binding suites test the wrappers but don't diff the snapshots.
See [API surface tracking](pins-and-surfaces.md#api-surface-tracking).

## What is not tracked

Anything internal: `com.tempo.internal`, underscore-prefixed Python members,
`tempo::detail` in C++, the Rust core crate, the FFI ABI, and the web tools' internals.
External code must not depend on them. Parts of the FFI surface are held stable in-repo by sha-pinned
fixtures and additive boundaries (see [pins-and-surfaces.md](pins-and-surfaces.md)).
That discipline guards Tempo's own bindings and validated evidence. It is not a
compatibility promise to external callers.

## Version meaning

| Bump | Meaning after 1.0 | Consumer code |
|------|-------|-----------|
| MAJOR | A breaking API or format change | May need edits; the old spelling is removed in the same release |
| MINOR | New API or pack vocabulary was added | Keeps working unchanged |
| PATCH | Fixes, performance, docs | Keeps working unchanged |

## Deprecation policy

Tempo keeps no deprecated aliases and no compatibility shims. When an API changes,
the old spelling is removed in the same change, and every caller is updated with it:
the docs, the examples and the code Tempo's GUI generates.

## Pre-release builds

The vendordep build accepts hosting URLs as properties. It doesn't publish
a site or turn a beta build into a public release.
