import { expect, it } from "vitest";
import { waypointHeading } from "./waypointHeading";
import type { Waypoint } from "../../features/paths/pathEditorStore";

const waypoints: Waypoint[] = [
  { x: 2, y: 4, heading: { fixedRad: 0.4 } },
  { x: 4, y: 4, heading: "any" },
  { x: 8, y: 4, heading: { facePoint: { x: 8, y: 7 } } },
  { x: 10, y: 4, heading: "any" },
];

it("resolves inherited and face-point headings without a plan", () => {
  expect(waypointHeading({ waypoints, plan: null }, 1)).toBe(0.4);
  expect(waypointHeading({ waypoints, plan: null }, 2)).toBe(Math.PI / 2);
  expect(waypointHeading({ waypoints, plan: null }, 3)).toBe(Math.PI / 2);
  expect(waypointHeading({ waypoints: [], plan: null }, 0)).toBe(0);
});

it("uses the core's planned heading when a plan exists", () => {
  const plan = { stride: 5, count: 2, duration: 1, samples: new Float64Array([0, 2, 4, 0.6, 0, 1, 4, 4, 1.5, 0]) };
  expect(waypointHeading({ waypoints: waypoints.slice(0, 2), plan }, 0)).toBe(0.6);
  expect(waypointHeading({ waypoints: waypoints.slice(0, 2), plan }, 1)).toBe(1.5);
});
