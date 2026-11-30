import { describe, it, expect } from "vitest";
import { segmentExtensions } from "./extensionPreview";
import { buildEffectMap } from "../../features/bindings/extensionResolve";
import type { Waypoint } from "../../features/paths/pathEditorStore";

describe("segmentExtensions (effect-aware)", () => {
  it("without an effect map, a custom extension carries forward over auto legs", () => {
    const wps = [
      { x: 0, y: 0, heading: "any" },
      { x: 1, y: 0, heading: "any", extensionMode: "custom", extension: { frontM: 0.2, backM: 0, leftM: 0, rightM: 0 } },
      { x: 2, y: 0, heading: "any", extensionMode: "auto" },
    ] as Waypoint[];
    const out = segmentExtensions(wps);
    expect(out[2]).toEqual({ frontM: 0.2, backM: 0, leftM: 0, rightM: 0 });
  });
  it("with a map, a during-set command drives the footprint", () => {
    const map = buildEffectMap(
      [{ id: "1", name: "deploy", effect: { kind: "set", target: { inline: { frontM: 0.2, backM: 0, leftM: 0, rightM: 0 } } } }],
      [],
    );
    const wps = [
      { x: 0, y: 0, heading: "any" },
      { x: 1, y: 0, heading: "any", events: [{ id: "e", name: "deploy", phase: "during" }] },
    ] as Waypoint[];
    expect(segmentExtensions(wps, map)[1]).toEqual({ frontM: 0.2, backM: 0, leftM: 0, rightM: 0 });
  });
});
