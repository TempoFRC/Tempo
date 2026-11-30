import { describe, expect, it } from "vitest";
import { emitDocumentCode, parsePathCode } from "./index";
import type { PathProject } from "../workspace/projectStore";

describe.each(["java", "python", "cpp"] as const)("%s angle source", (lang) => {
  it.each(["rad", "deg"] as const)("round-trips %s across signed and wrapped headings", (angleUnit) => {
    for (let index = -32; index <= 32; index++) {
      const radians = Math.round(index * Math.PI / 16 * 10000) / 10000;
      const path: PathProject = { id: "angle", name: "Angle", createdAt: 0, updatedAt: 0,
        fieldLen: 16.54, fieldWid: 8.07, maxV: 3, maxA: 3, maxC: 8,
        waypoints: [{ x: 1, y: 2, heading: { fixedRad: radians } },
          { x: 3, y: 4, heading: { fixedRad: -radians }, tolerance: { transM: 0.1, rotRad: 0.2 },
            crossings: [{ terrainId: "ramp", allowanceM: 0, target: { xM: 3, yM: 4, headingRad: radians } }] }],
        rotTargets: [{ id: "turn", segment: 1, at: 0.5, kind: "angle", rad: radians }],
      };
      const emitted = emitDocumentCode("path", path, lang, { angleUnit });
      expect(emitted.ok).toBe(true);
      if (!emitted.ok) continue;
      const parsed = parsePathCode(emitted.full, lang, { current: path, effects: new Map() });
      expect(parsed.ok, emitted.full + "\n" + JSON.stringify(parsed)).toBe(true);
      if (!parsed.ok) continue;
      const again = emitDocumentCode("path", parsed.doc, lang, { angleUnit });
      expect(again).toEqual(emitted);
    }
  });
});
