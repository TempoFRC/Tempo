import { useSettingsStore } from "../features/settings/settingsStore";
import { readFileSync } from "node:fs";
import { resolve } from "node:path";
import { beforeAll, beforeEach, expect, it } from "vitest";
import * as wasm from "@pkg/wasm.js";
import { wasmPackageDir } from "../test/paths";
import { buildRoutedPlanRequest } from "../planner/buildRoutedPlanRequest";
import { withJunctionHolds } from "../planner/junctionHolds";
import { toPlanResult } from "../planner/types";
import { planningFootprint } from "../features/robot/planningFootprint";
import { DEFAULT_ROBOT } from "../features/robot/robotStore";
import type { PathProject } from "../workspace/projectStore";
import { DESTINATION, LESSONS, seedPath, type Check } from "./lessons";
import { playbackTarget } from "./goals";
import { buildPathTimeline } from "../features/autos/playbackTimeline";
import { checkIssue } from "./checks";
import { sampleAt, interpAtTime } from "../canvas/path/trajectory";
import pack from "@assets/fields/rebuilt-2026.toml?raw";

beforeEach(() => useSettingsStore.setState({ units: "m", angularUnit: "deg", speedUnit: undefined, accelerationUnit: undefined }));

beforeAll(() => wasm.initSync({ module: readFileSync(resolve(wasmPackageDir, "wasm_bg.wasm")) }));

function plan(path: PathProject) {
  const body = planningFootprint(DEFAULT_ROBOT)!;
  const handle = new wasm.PackHandle(pack, body.radiusM);
  try {
    const request = buildRoutedPlanRequest({ ...path, footprint: {
      vertices: body.vertices.map(({ x_m, y_m }) => [x_m, y_m]),
      extension: { frontM: 0, backM: 0, leftM: 0, rightM: 0 }, legExtensions: path.waypoints.slice(1).map(() => null),
    } });
    const result = wasm.plan_preview_routed_with_waypoints(handle, JSON.stringify(request));
    try { return withJunctionHolds(toPlanResult(result.take_samples(), 5, result.take_waypoint_times(), result.take_waypoint_headings()), path.waypoints); }
    finally { result.free(); }
  } finally { handle.free(); }
}

function solution(id: string, check: Check) {
  const path = seedPath(id), middle = path.waypoints[1];
  if (id === "draw-route") path.waypoints.push({ x: 9.5, y: 6, heading: "any" });
  if (check === "heading" || check === "heading-played") middle.heading = { fixedRad: Math.PI / 2 };
  if (check === "aim-played") middle.heading = { facePoint: { x: 8, y: 7 } };
  if (check === "bias" || check === "bias-played") middle.bias = { dirRad: Math.PI / 3, reachM: 1 };
  if (id === "speed-and-scope") { middle.maxVel = 3; path.waypoints[2].inheritLimits = true; }
  if (check === "through-slow-played") middle.junction = { type: "smooth", fraction: 0.5 };
  if (check === "stop-played") middle.junction = { type: "stop" };
  if (check === "wait-played") middle.junction = { type: "wait", seconds: 1 };
  if (id === "events-and-hooks") middle.events![0].fraction = 0.5;
  if (check === "after-played") middle.events!.push({ id: "stow", name: "Stow", phase: "after" });
  return path;
}

it.each(LESSONS.slice(0, 7).flatMap((lesson) => lesson.steps.filter((step) => !["action", "pause", "play-start"].includes(step.check)).map((step) => ({ id: lesson.id, check: step.check }))))(
  "$id / $check is reachable through the shipped pack and production WASM planner", ({ id, check }) => {
    const path = solution(id, check), result = plan(path);
    expect(result.count).toBeGreaterThanOrEqual(240);
    expect(result.duration).toBeGreaterThan(0);
    expect(checkIssue(path, check, result)).toBeNull();
  },
);

it("makes the two-point opening a curved, full-field crossing", () => {
  const result = plan(seedPath());
  expect(result.duration).toBeGreaterThan(3);
  expect(result.duration).toBeLessThan(7);
  const speeds = Array.from({ length: result.count }, (_, i) => sampleAt(result, i).speed);
  expect(Math.max(...speeds)).toBeGreaterThan(4);
  const y = Array.from({ length: result.count }, (_, i) => result.samples[i * 5 + 2]);
  expect(Math.min(...y)).toBeLessThan(1);
  expect(Math.max(...y) - Math.min(...y)).toBeGreaterThan(4);
});

it("previews the Face point lesson turning onto its landmark, then tracking it at every sample", () => {
  const aimed = plan(solution("heading-and-aim", "aim-played"));
  const bearingError = (sample: ReturnType<typeof sampleAt>) => {
    const bearing = Math.atan2(7 - sample.y, 8 - sample.x);
    return Math.abs(Math.atan2(Math.sin(sample.heading - bearing), Math.cos(sample.heading - bearing)));
  };
  // the aim slews in from the planned heading at the robot's turn limit, then holds its bearing.
  const errors = Array.from({ length: aimed.count }, (_, i) => bearingError(sampleAt(aimed, i)));
  const locked = errors.findIndex((error) => error < 1e-9);
  expect(locked).toBeGreaterThanOrEqual(0);
  expect(locked).toBeLessThan(aimed.count / 2);
  for (let i = 1; i <= locked; i++) expect(errors[i]).toBeLessThanOrEqual(errors[i - 1] + 1e-9);
  for (const error of errors.slice(locked)) expect(error).toBeLessThan(1e-9);
  const step = LESSONS.find((lesson) => lesson.id === "heading-and-aim")!.steps.find((step) => step.id === "face-point")!;
  expect(step.why).toMatch(/keeps facing this field point while it drives/);
});

it.each([
  [DESTINATION.minX, DESTINATION.minY], [DESTINATION.minX, DESTINATION.maxY],
  [DESTINATION.maxX, DESTINATION.minY], [DESTINATION.maxX, DESTINATION.maxY],
])("plans the accepted numeric target corner (%s, %s)", (x, y) => {
  const path = solution("draw-route", "destination-played");
  Object.assign(path.waypoints[2], { x, y });
  expect(checkIssue(path, "destination-played", plan(path))).toBeNull();
});

it.each([
  ["heading-and-aim", "heading-played"], ["heading-and-aim", "aim-played"],
  ["speed-and-scope", "speed-played"], ["speed-and-scope", "inherit"],
  ["arrivals", "stop-played"], ["arrivals", "wait-played"],
  ["events-and-hooks", "event-played"], ["events-and-hooks", "after-played"],
] as const)("rejects the unedited %s seed for %s even with a solved plan", (id, check) => {
  expect(checkIssue(seedPath(id), check, plan(solution(id, check)))).not.toBeNull();
});

it("sets ending early on the practice auto's first drive, one control per step, before the path's finish", () => {
  const steps = LESSONS.find((lesson) => lesson.id === "robot-actions")!.steps;
  const ids = steps.map((step) => step.id);
  const ending = ["end-when-menu", "end-when", "timeout", "failure-menu", "failure"].map((id) => steps.find((step) => step.id === id)!);
  expect(ending.map((step) => [step.target, step.check])).toEqual([
    ['[data-row="end-until"] [role="combobox"]', "action"], ['[role="option"][data-value="sensor:practice-piece"]', "drive-until"],
    ['[data-row="end-limit"] input', "drive-limit"],
    ['[data-row="end-fallback"] [role="combobox"]', "action"], ['[role="option"][data-value="practice-stow"]', "failure-policy"],
  ]);
  for (const step of ending) expect([step.screen, step.node]).toEqual(["auto", "practice-drive"]);
  expect(ids.indexOf("failure")).toBeLessThan(ids.indexOf("finish"));
});


it("shows a measurable passing-speed change on a short segment and advances at the waypoint", () => {
  const lesson = LESSONS.find((lesson) => lesson.id === "arrivals")!;
  const speeds: number[] = [];
  for (const [check, fraction] of [["through-slow-played", 0.5], ["through-fast-played", 1]] as const) {
    const path = seedPath("arrivals");
    path.waypoints[1].junction = { type: "smooth", fraction };
    const result = plan(path), step = lesson.steps.find((step) => step.check === check)!;
    const target = playbackTarget(step, result)!;
    const samples = Array.from({ length: result.count }, (_, i) => sampleAt(result, i));
    const closest = samples.reduce((a, b) => Math.abs(a.t - target) < Math.abs(b.t - target) ? a : b);
    speeds.push(closest.speed);
    expect(target).toBe(result.waypointTimes![1]);
    expect(target).toBeLessThan(result.duration);
    expect(result.duration).toBeLessThan(3);
  }
  expect(speeds[0]).toBeLessThanOrEqual(2.3);
  expect(speeds[1]).toBeGreaterThan(speeds[0] + 0.5);
});

it("advances at the rotation target while the route still has motion remaining", () => {
  const path = seedPath("code-round-trip");
  path.waypoints[1].x = 9.5;
  path.rotTargets = [{ id: "turn", kind: "angle", segment: 1, at: 0.5, rad: 45 * (Math.PI / 180) }];
  const result = plan(path);
  const step = LESSONS.find((lesson) => lesson.id === "code-round-trip")!.steps.find((step) => step.id === "replay-code")!;
  const target = playbackTarget(step, result)!;
  expect(target).toBeLessThan(result.duration);
  expect(interpAtTime(result, target).heading).toBeCloseTo(Math.PI / 4, 2);
});

it.each(["event-played", "after-played"] as const)("%s advances when the command flash starts", (check) => {
  const path = solution("events-and-hooks", check), result = plan(path);
  const step = LESSONS.find((lesson) => lesson.id === "events-and-hooks")!.steps.find((step) => step.check === check)!;
  const name = check === "event-played" ? "Collect" : "Stow";
  const start = buildPathTimeline(result, path.waypoints).commands.find((entry) => "name" in entry.command && entry.command.name === name)!.startS;
  expect(playbackTarget(step, result, path.waypoints)).toBe(start);
  expect(start).toBeGreaterThan(0);
  if (check === "event-played") expect(start).toBeLessThan(result.duration);
});
