# Stability and versioning

Tempo's API and file-format compatibility contract starts at 1.0.0. Tempo follows
[semantic versioning](https://semver.org/) from 1.0.

## Beta status

The beta starts at 0.9.0 and uses plain `MAJOR.MINOR.PATCH` versions. A release
with features bumps MINOR (0.9.0 -> 0.10.0), a fix-only release bumps PATCH
(0.10.0 -> 0.10.1), and 1.0.0 is the full release. The 2027 artifacts append
`-wpilib2027-<bundle>`.

Before 1.0, API changes update the snapshots under `tests/fixtures/api/` in
the same commit. The compatibility promises below start at 1.0.0.

## What is tracked

- Wrapper APIs: every public symbol in Java's `com.tempo.**`, Python's `tempo`
  (plus `tempo.wpi` and `tempo.sim`), and the C++ headers under `tempo/`. All three share
  authoring semantics and file formats. Units, ownership, overloads, drivetrain
  wiring, and scheduler integration differ by language (see [wrappers.md](wrappers.md)).
- File formats: `.tempo-auto` and the game-pack TOML vocabulary, documented on the
  docs site under
  [reference/formats](../../website/src/content/docs/reference/formats/).

Maintainer review compares the committed snapshots with the wrappers' public
declarations. The test suites compile and test the wrappers but do not diff
the snapshots. A change ships with its snapshot update in the same commit. The
details are in [pins-and-surfaces.md](pins-and-surfaces.md#api-surface-tracking).

## What is not tracked

Anything internal: `com.tempo.internal`, underscore-prefixed Python members,
`tempo::detail` in C++, the Rust core crate, the FFI ABI, and the web tools' internals.
External code must not depend on them. Parts of the FFI surface are held stable in-repo by sha-pinned
fixtures and additive boundaries (see [pins-and-surfaces.md](pins-and-surfaces.md)).
That discipline guards Tempo's own bindings and validated evidence. It is not a
compatibility promise to external callers.

## Version meaning

| Bump | Means | Consumer code |
|------|-------|-----------|
| MAJOR | A breaking API or format change (post-1.0) | May need edits; the old spelling is removed in the same release |
| MINOR | New API or pack vocabulary was added | Keeps working unchanged |
| PATCH | Fixes, performance, docs | Keeps working unchanged |

## Deprecation policy

Tempo keeps no deprecated aliases and no compatibility shims. When an API changes,
the old spelling is removed in the same change, and every caller is updated with it:
the docs, the examples and the code Tempo's GUI generates.

## Pre-release builds

The vendordep build accepts hosting URLs as properties, but it does not publish
a site or make a beta build a public release. Version 1.0 starts the stability
contract above.
