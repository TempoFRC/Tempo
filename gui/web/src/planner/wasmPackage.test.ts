// the production planner package is built without the `conformance` feature,
// which alone adds the source-fingerprint export.
import { describe, expect, it } from "vitest";
import * as wasm from "@pkg/wasm.js";

describe("the production planner package", () => {
  it("does not export the conformance source fingerprint", () => {
    expect(Object.keys(wasm)).not.toContain("conformance_source_fingerprint");
    expect(Object.keys(wasm)).toContain("PackHandle");
  });
});
