import { describe, expect, it } from "vitest";
import { emitDocumentCode, parsePathCode } from "./index";
import type { PathProject } from "../workspace/projectStore";
import { degreesNumber } from "./sourceFormat";
import { quantizeDocument } from "../units/documentPrecision";
import { quantize } from "../units/precision";

describe("an angle written in degrees", () => {
  it("takes the fewest places that give back the stored radians", () => {
    // typed in degrees, stored to 1e-4 rad: 10 deg is stored as 0.1745 rad, which is 9.998 deg.
    for (const [typed, written] of [[10, "10"], [5, "5"], [20, "20"], [100, "100"], [-45, "-45"], [12.5, "12.5"], [0.25, "0.25"]] as const) {
      expect(degreesNumber(quantize(typed * Math.PI / 180, 4))).toBe(written);
    }
    expect(degreesNumber(1)).toBe("57.296");
    for (let tenth = -3600; tenth <= 3600; tenth += 7) {
      const stored = quantize(tenth / 10 * Math.PI / 180, 4);
      expect(quantize(Number(degreesNumber(stored)) * Math.PI / 180, 4)).toBe(stored);
    }
  });

  it.each(["java", "python", "cpp"] as const)("spells a typed round %s angle round in every place a path writes one", (lang) => {
    const ten = quantize(10 * Math.PI / 180, 4);
    const path: PathProject = quantizeDocument({ id: "angle", name: "Angle", createdAt: 0, updatedAt: 0,
      fieldLen: 16.54, fieldWid: 8.07, maxV: 3, maxA: 3, maxC: 8,
      waypoints: [{ x: 1, y: 2, heading: { fixedRad: ten } },
        { x: 3, y: 4, heading: { fixedRad: ten }, tolerance: { transM: 0.1, rotRad: ten }, bias: { dirRad: ten, reachM: 0.5 } }],
      rotTargets: [{ id: "turn", segment: 1, at: 0.5, kind: "angle", rad: ten, turnRateRadPerSec: ten }],
    });
    const emitted = emitDocumentCode("path", path, lang, { angleUnit: "deg" });
    if (!emitted.ok) throw new Error(JSON.stringify(emitted.issues));
    expect(emitted.full).not.toMatch(/9\.998|10\.00/);
    expect(emitted.full.match(/(?<![\d.])10(?![\d.])/g)?.length).toBeGreaterThanOrEqual(6);
  });
});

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
