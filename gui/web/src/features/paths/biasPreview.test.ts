// the Bezier legs the core authors beside a biased waypoint, against its
// construction (rust/core/src/spline.rs).
import { describe, expect, it } from "vitest";
import { handleVector, legPoint, previewLeg, previewLegs } from "./biasPreview";
import type { Waypoint } from "./pathEditorStore";

const wp = (x: number, y: number, extra: Partial<Waypoint> = {}): Waypoint => ({ x, y, heading: "any", ...extra });
const close = (a: readonly number[], b: readonly number[]) => a.forEach((value, i) => expect(value).toBeCloseTo(b[i], 12));

describe("bias preview legs", () => {
  it("a biased waypoint's handle vector is its handle tip, an unbiased one a third of the automatic tangent", () => {
    const waypoints = [wp(0, 0), wp(4, 0, { bias: { dirRad: Math.PI / 2, reachM: 1 } }), wp(8, 2)];
    close(handleVector(waypoints, 1), [0, 1]);
    // start: the chord to the next waypoint; end: the chord from the one before
    close(handleVector(waypoints, 0), [4 / 3, 0]);
    close(handleVector(waypoints, 2), [4 / 3, 2 / 3]);
    // interior with no bias: half the chord through the neighbors, cut to the shorter chord
    close(handleVector([wp(0, 0), wp(4, 0), wp(8, 0)], 1), [4 / 3, 0]);
    // (4, 1) is longer than the 4 m chord before, so it is cut to 4 m
    const cut = 4 / Math.hypot(4, 1);
    close(handleVector([wp(0, 0), wp(4, 0), wp(8, 2)], 1), [4 * cut / 3, cut / 3]);
  });

  it("a leg's control points sit one handle out from each end", () => {
    const waypoints = [wp(0, 0, { bias: { dirRad: 0, reachM: 0.5 } }), wp(4, 0, { bias: { dirRad: Math.PI / 2, reachM: 1 } }), wp(8, 0)];
    expect(previewLeg(waypoints, 1)).toEqual({ from: 0, p0x: 0, p0y: 0, c1x: 0.5, c1y: 0, c2x: expect.closeTo(4, 12), c2y: -1, p3x: 4, p3y: 0, straight: false });
    const after = previewLeg(waypoints, 2)!;
    close([after.c1x, after.c1y, after.c2x, after.c2y], [4, 1, 8 - 4 / 3, 0]);
    expect(previewLeg(waypoints, 0)).toBeNull();
    expect(previewLeg(waypoints, 3)).toBeNull();
  });

  it("previews the leg arriving at the waypoint and the one leaving, where each exists", () => {
    const waypoints = [wp(0, 0), wp(4, 0), wp(8, 0)];
    expect(previewLegs(waypoints, 1).map((leg) => [leg.p0x, leg.p3x])).toEqual([[0, 4], [4, 8]]);
    expect(previewLegs(waypoints, 0).map((leg) => [leg.p0x, leg.p3x])).toEqual([[0, 4]]);
    expect(previewLegs(waypoints, 2).map((leg) => [leg.p0x, leg.p3x])).toEqual([[4, 8]]);
  });

  it("a handle dragged one reach off a straight path moves the curve's peak 4/9 of it", () => {
    for (const reachM of [0.5, 1, 2]) {
      const legs = previewLegs([wp(0, 0), wp(4, 0, { bias: { dirRad: Math.PI / 2, reachM } }), wp(8, 0)], 1);
      let peak = 0;
      for (const leg of legs) for (let i = 0; i <= 600; i++) peak = Math.max(peak, Math.abs(legPoint(leg, i / 600).y));
      expect(peak).toBeCloseTo(4 / 9 * reachM, 4);
    }
  });

  it("passes through its ends and leaves along the handle", () => {
    const leg = previewLeg([wp(1, 1, { bias: { dirRad: Math.PI / 2, reachM: 1 } }), wp(5, 1)], 1)!;
    expect(legPoint(leg, 0)).toEqual({ x: 1, y: 1 });
    expect(legPoint(leg, 1)).toEqual({ x: 5, y: 1 });
    const early = legPoint(leg, 1e-4);
    expect(Math.atan2(early.y - 1, early.x - 1)).toBeCloseTo(Math.PI / 2, 3);
  });



});
