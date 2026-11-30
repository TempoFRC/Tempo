// tests/fixtures/api/fractionBasis.json: a rotation marker and a command marker
// at a fraction of a leg sit where the robot has covered that fraction of the
// leg's path distance, the point the core and the Java, Python and C++
// bindings place it at. Each polyline is driven slowly and then fast, so a
// fraction of its duration would land far from the same fraction of its length.
import { readFileSync } from "node:fs";
import { resolve } from "node:path";
import { describe, expect, it } from "vitest";
import { repoRoot } from "../test/paths";
import { progressAt, progressTime } from "./commandTiming";
import type { PlanResult } from "./types";
import { interpAtTime, fractionalIndexAtTime } from "../canvas/path/trajectory";
import { rotationMarkersForPlan, rotationTargetAtPoint } from "../canvas/path/rotationMarkers";
import { routePoint } from "../canvas/path/routeEvents";
import type { Waypoint } from "../features/paths/pathEditorStore";

interface Fixture {
  toleranceM: number;
  polylines: { name: string; samples: [number, number, number][]; cases: { fraction: number; point: [number, number] }[] }[];
}

const fixture = JSON.parse(readFileSync(resolve(repoRoot, "tests/fixtures/api/fractionBasis.json"), "utf8")) as Fixture;

function planOf(samples: [number, number, number][]): PlanResult {
  const duration = samples[samples.length - 1][0];
  return {
    samples: new Float64Array(samples.flatMap(([t, x, y]) => [t, x, y, 0, 0])),
    stride: 5,
    count: samples.length,
    duration,
    waypointTimes: new Float64Array([0, duration]),
  };
}

describe("fractions of a leg's path distance", () => {
  for (const polyline of fixture.polylines) {
    const plan = planOf(polyline.samples);
    const first = polyline.samples[0], last = polyline.samples[polyline.samples.length - 1];
    const waypoints: Waypoint[] = [
      { x: first[1], y: first[2], heading: { fixedRad: 0 } },
      { x: last[1], y: last[2], heading: "any" },
    ];
    for (const { fraction, point } of polyline.cases) {
      const near = (p: { x: number; y: number }) =>
        expect(Math.hypot(p.x - point[0], p.y - point[1])).toBeLessThanOrEqual(fixture.toleranceM);

      it(`${polyline.name}: a command marker at ${fraction} sits on the shared point`, () => {
        near(routePoint(plan, fractionalIndexAtTime(plan, progressTime(plan, 0, plan.duration, fraction))));
      });

      it(`${polyline.name}: a rotation marker at ${fraction} sits on the shared point`, () => {
        const [marker] = rotationMarkersForPlan(plan, waypoints, [{ id: "r", kind: "angle", segment: 1, at: fraction, rad: 0 }]);
        near(marker);
      });

      it(`${polyline.name}: dragging a rotation marker to the point reads ${fraction} back`, () => {
        expect(rotationTargetAtPoint(plan, waypoints, 1, point[0], point[1])).toBeCloseTo(fraction, 6);
        const time = progressTime(plan, 0, plan.duration, fraction);
        near(interpAtTime(plan, time));
        expect(progressAt(plan, 0, plan.duration, time)).toBeCloseTo(fraction, 9);
      });
    }
  }
});
