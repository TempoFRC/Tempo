import { describe, it, expect } from "vitest";
import { chordFractions, headingKeyframes, interpHeading } from "./heading";
import type { Waypoint } from "./pathEditorStore";

const wp = (x: number, y: number, heading: Waypoint["heading"]): Waypoint => ({ x, y, heading });

describe("rotation model", () => {
  it("chordFractions are cumulative normalized chord length", () => {
    const f = chordFractions([wp(0, 0, { fixedRad: 0 }), wp(1, 0, "any"), wp(3, 0, "any")]);
    expect(f).toEqual([0, 1 / 3, 1]);
  });

  it("interpolates smoothly between waypoint rotations (no snap)", () => {
    const wps = [wp(0, 0, { fixedRad: 0 }), wp(10, 0, { fixedRad: Math.PI / 2 })];
    const kf = headingKeyframes(wps, []);
    expect(interpHeading(kf, 0)).toBeCloseTo(0, 6);
    expect(interpHeading(kf, 1)).toBeCloseTo(Math.PI / 2, 6);
    expect(interpHeading(kf, 0.5)).toBeCloseTo(Math.PI / 4, 6); // halfway = 45 deg, not a snap
  });

  it("a rotation target becomes a keyframe the robot rotates through", () => {
    const wps = [wp(0, 0, { fixedRad: 0 }), wp(10, 0, "any")];
    const kf = headingKeyframes(wps, [{ id: "r", kind: "angle", segment: 1, at: 0.5, rad: 90 * (Math.PI / 180) }]);
    expect(interpHeading(kf, 0.5)).toBeCloseTo(Math.PI / 2, 6);
    expect(interpHeading(kf, 0.25)).toBeCloseTo(Math.PI / 4, 6); // gradual, not instant
  });

  it("takes the short way around (does not spin the long way)", () => {
    const wps = [wp(0, 0, { fixedRad: -Math.PI + 0.1 }), wp(10, 0, { fixedRad: Math.PI - 0.1 })];
    const kf = headingKeyframes(wps, []);
    // -179.x deg to +179.x deg should cross +/-180, a ~0.2 rad move, not ~6.0 rad.
    const mid = interpHeading(kf, 0.5);
    expect(Math.abs(mid)).toBeGreaterThan(Math.PI - 0.2); // near +/-180, not near 0
  });

  it("a facing target resolves to a bearing via the supplied resolver", () => {
    const wps = [wp(0, 0, { fixedRad: 0 }), wp(10, 0, "any")];
    // aim straight up (+y) from the origin -> 90 deg
    const kf = headingKeyframes(wps, [{ id: "r", segment: 1, at: 0.5, kind: "aim", until: 1, aimX: 0, aimY: 5 }],
      (_t, ax, ay) => Math.atan2(ay - 0, ax - 0));
    expect(interpHeading(kf, 0.5)).toBeCloseTo(Math.PI / 2, 6);
  });
});
