import { describe, expect, it } from "vitest";
import { withJunctionHolds } from "./junctionHolds";
import type { PlanResult } from "./types";
import type { Waypoint } from "../features/paths/pathEditorStore";
import { rotationMarkersForPlan } from "../canvas/path/rotationMarkers";
import { waypointDeparturesFor, waypointTimesFor } from "./waypointTiming";

/** A 3-point straight plan along x, 1 m/s, 11 samples over 2 s. */
function plan(): PlanResult {
  const n = 11, samples = new Float64Array(n * 5);
  for (let i = 0; i < n; i++) { const t = (i / (n - 1)) * 2; samples.set([t, t, 0, 0, 1], i * 5); }
  return { samples, stride: 5, count: n, duration: 2 };
}
const wp = (x: number, junction?: Waypoint["junction"]): Waypoint => ({ x, y: 0, heading: "any", junction });

describe("junction holds", () => {
  it("uses the exact incoming heading across a discontinuity, including a sample on the junction", () => {
    for (const onBoundary of [false, true]) {
      const samples = new Float64Array([0, 0, 0, 1.5, 0,
        ...(onBoundary ? [1, 1, 0, -1.5, 0] : []), 2, 2, 0, -1.5, 0]);
      const source: PlanResult = { samples, stride: 5, count: samples.length / 5, duration: 2,
        waypointTimes: new Float64Array([0, 1, 2]), waypointHeadings: new Float64Array([1.5, Math.PI / 2, -1.5]) };
      const result = withJunctionHolds(source, [wp(0), wp(1, { type: "wait", seconds: 2 }), wp(2)]);
      for (let i = 0; i < result.count; i++) {
        const row = result.samples.subarray(i * 5, i * 5 + 5);
        if (row[0] >= 1 && row[0] <= 3) expect(row[3]).toBe(Math.PI / 2);
      }
    }
  });
  it("leaves a plan alone when no interior waypoint waits", () => {
    const p = plan();
    expect(withJunctionHolds(p, [wp(0), wp(1, { type: "stop" }), wp(2)])).toBe(p);
  });
  it("holds the robot still at the waiting waypoint and shifts everything after", () => {
    const out = withJunctionHolds(plan(), [wp(0), wp(1, { type: "wait", seconds: 1 }), wp(2)]);
    expect(out.duration).toBeCloseTo(3);
    const rows = Array.from({ length: out.count }, (_, i) => Array.from(out.samples.subarray(i * 5, i * 5 + 5)));
    const held = rows.filter((r) => r[4] === 0);
    expect(held.length).toBeGreaterThanOrEqual(5);
    for (const r of held) { expect(r[1]).toBeCloseTo(1); expect(r[2]).toBeCloseTo(0); }
    // time keeps increasing, and the tail arrives one second later than before
    for (let i = 1; i < rows.length; i++) expect(rows[i][0]).toBeGreaterThan(rows[i - 1][0]);
    expect(rows[rows.length - 1][0]).toBeCloseTo(3);
  });
  it("ignores a wait on the last waypoint", () => {
    const p = plan();
    expect(withJunctionHolds(p, [wp(0), wp(1), wp(2, { type: "wait", seconds: 5 })])).toBe(p);
  });

  it("inserts a wait at the later authored visit to the same position", () => {
    const waypoints = [wp(0), wp(2), wp(0, { type: "wait", seconds: 1 }), wp(4)];
    const repeated: PlanResult = {
      samples: new Float64Array([
        0, 0, 0, 0, 1,
        1, 2, 0, 0, 1,
        2, 0, 0, 0, 1,
        3, 4, 0, 0, 1,
      ]),
      stride: 5, count: 4, duration: 3,
    };
    const out = withJunctionHolds(repeated, waypoints);
    expect(Array.from(out.samples)).toEqual([
      0, 0, 0, 0, 1,
      1, 2, 0, 0, 1,
      2, 0, 0, 0, 1,
      3, 0, 0, 0, 0,
      4, 4, 0, 0, 1,
    ]);
    expect(out.duration).toBe(4);
    expect(repeated.samples[5]).toBe(1);
  });

  it("inserts a boundary between sparse samples at its exact authored time", () => {
    const sparse: PlanResult = {
      samples: new Float64Array([0, 0, 0, 0, 0, 2, 2, 0, 0, 0]),
      stride: 5, count: 2, duration: 2,
      waypointTimes: new Float64Array([0, 1, 2]),
    };
    const out = withJunctionHolds(sparse, [wp(0), wp(1, { type: "wait", seconds: 1 }), wp(2)]);
    expect(Array.from(out.samples)).toEqual([
      0, 0, 0, 0, 0,
      1, 1, 0, 0, 0,
      2, 1, 0, 0, 0,
      3, 2, 0, 0, 0,
    ]);
    expect(out.waypointTimes).toEqual(new Float64Array([0, 1, 3]));
    expect(out.waypointDepartures).toEqual(new Float64Array([0, 2, 3]));
    expect(sparse.waypointTimes).toEqual(new Float64Array([0, 1, 2]));
    expect(sparse.samples).toHaveLength(10);
  });

  it("shifts later arrivals and departures once for each repeated-visit wait", () => {
    const waypoints = [wp(0), wp(2, { type: "wait", seconds: 2 }), wp(0), wp(2, { type: "wait", seconds: 3 }), wp(4)];
    const source: PlanResult = {
      samples: new Float64Array(waypoints.flatMap(({ x, y }, i) => [i, x, y, 0, 1])),
      stride: 5, count: 5, duration: 4,
      waypointTimes: new Float64Array([0, 1, 2, 3, 4]),
    };
    const out = withJunctionHolds(source, waypoints);
    expect(out.waypointTimes).toEqual(new Float64Array([0, 1, 4, 5, 9]));
    expect(out.waypointDepartures).toEqual(new Float64Array([0, 3, 4, 8, 9]));
    expect(out.duration).toBe(9);
    for (let i = 1; i < out.count; i++) expect(out.samples[i * 5]).toBeGreaterThan(out.samples[(i - 1) * 5]);
    expect(source.waypointTimes).toEqual(new Float64Array([0, 1, 2, 3, 4]));
  });

  it("shares the boundary of consecutive coincident waits between sparse samples", () => {
    const sparse: PlanResult = {
      samples: new Float64Array([0, 0, 0, 0, 0, 2, 2, 0, 0, 0]),
      stride: 5, count: 2, duration: 2,
      waypointTimes: new Float64Array([0, 1, 1, 2]),
    };
    const wait = { type: "wait" as const, seconds: 1 };
    const out = withJunctionHolds(sparse, [wp(0), wp(1, wait), wp(1, wait), wp(2)]);
    expect(Array.from({ length: out.count }, (_, i) => out.samples[i * 5])).toEqual([0, 1, 2, 3, 4]);
    expect(out.waypointTimes).toEqual(new Float64Array([0, 1, 2, 4]));
    expect(out.waypointDepartures).toEqual(new Float64Array([0, 2, 3, 4]));
  });

  it("caps the hold samples for a long wait and lands the last one on the departure time", () => {
    const out = withJunctionHolds(plan(), [wp(0), wp(1, { type: "wait", seconds: 1000 }), wp(2)]);
    const rows = Array.from({ length: out.count }, (_, i) => Array.from(out.samples.subarray(i * 5, i * 5 + 5)));
    const held = rows.filter((r) => r[4] === 0 && r[1] === 1);
    expect(held.length).toBeLessThanOrEqual(401);
    expect(held.length).toBeGreaterThan(300);
    expect(held[held.length - 1][0]).toBe(1 + 1000);
    expect(out.duration).toBe(1002);
    expect(out.waypointTimes).toEqual(new Float64Array([0, 1, 1002]));
    expect(out.waypointDepartures).toEqual(new Float64Array([0, 1001, 1002]));
    for (let i = 1; i < rows.length; i++) expect(rows[i][0]).toBeGreaterThan(rows[i - 1][0]);
  });

  it("keeps movement-only marker timing after multiple decimal waits", () => {
    const source = { ...plan(), waypointTimes: new Float64Array([0, 0.5, 1, 2]) };
    const waypoints = [wp(0), wp(0.5, { type: "wait", seconds: 0.1 }), wp(1, { type: "wait", seconds: 0.2 }), wp(2)];
    const out = withJunctionHolds(source, waypoints);
    const arrivals = waypointTimesFor(out, waypoints);
    expect(waypointDeparturesFor(out, arrivals)[2]).toBeCloseTo(1.3, 12);
    const [marker] = rotationMarkersForPlan(out, waypoints, [{ id: "after-waits", kind: "angle", segment: 3, at: 0.5, rad: 0 }]);
    expect(marker.x).toBeCloseTo(1.5, 12);
    expect(out.waypointTimes!.at(-1)).toBe(out.duration);
    expect(out.waypointDepartures!.at(-1)).toBe(out.duration);
  });
});
