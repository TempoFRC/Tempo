// screen stylesheets outrank the shared base and primitives whatever order the
// bundle puts them in (scripts/check-css-layers.mjs runs the same check on the
// production bundle after every build).
import { readFileSync } from "node:fs";
import { resolve } from "node:path";
import { describe, expect, it } from "vitest";
// @ts-expect-error: a plain Node script without type declarations.
import { layerProblems } from "../../scripts/check-css-layers.mjs";

const read = (path: string) => readFileSync(resolve(__dirname, path), "utf8");
const shared = read("./tokens.css") + read("./primitives.css");

describe("cascade layers", () => {
  it("keeps every shared primitive in its layer, after the declared order", () => {
    expect(layerProblems(shared)).toEqual([]);
  });

  it("holds with a screen stylesheet bundled before the primitives", () => {
    expect(layerProblems(read("../features/settings/settingsModal.css") + shared)).toEqual([]);
  });

  it("reports a primitive written outside its layer", () => {
    expect(layerProblems(`${shared}\n.tempo-setting { display: block; }`)).toEqual(["primitive rule outside tempo-primitives: .tempo-setting"]);
  });

  it("reports a missing layer order", () => {
    expect(layerProblems(read("./primitives.css").replace(/@layer tempo-base, tempo-primitives;/g, ""))).toContain("the layer order @layer tempo-base, tempo-primitives is not declared");
  });
});
