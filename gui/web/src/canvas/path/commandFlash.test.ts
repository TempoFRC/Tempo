import { expect, test } from "vitest";
import { DEFAULT_THEME } from "../../features/colors/theme";
import { commandColor } from "../../features/bindings/commandColor";
import { stepStyles } from "../../features/autos/stepStyle";
import { buildPathTimeline, buildTimeline } from "../../features/autos/playbackTimeline";
import { connectionFinder, connectorKey } from "../../features/autos/connectors";
import { withJunctionHolds } from "../../planner/junctionHolds";
import type { PathProject } from "../../workspace/projectStore";
import type { PlanResult } from "../../planner/types";
import type { Waypoint } from "../../features/paths/pathEditorStore";
import { toLegacyAutoNode, type RunCommand, type SetlistNode } from "../../features/autos/tree";
import { commandFlashes, createCommandFlashPlayer, sampleCommandFlash } from "./commandFlash";

const palette = DEFAULT_THEME;
const plan = { samples: new Float64Array([0, 0, 0, 0, 1, 1, 1, 0, 0, 1, 4, 3, 0, 0, 0]), count: 3, stride: 5, duration: 4 };
const waypoints = [{ id: "a", x: 0, y: 0, heading: "any" as const }, { id: "b", x: 3, y: 0, heading: "any" as const }];
const command = { id: "intake", label: "Intake", name: "take", effect: { kind: "none" as const }, driveOwnership: "none" as const,
  codeRefs: { java: "intake", python: "intake", cpp: "intake" } };
const commandNode = (id: string, duration = 1): SetlistNode => ({ kind: "command", id, commandId: "intake", estDurationS: duration });
const group = (type: "sequence" | "parallel" | "race" | "deadline", children: SetlistNode[]): SetlistNode => ({ kind: "group", type, id: "root", children });
const wait = (seconds: number): SetlistNode => ({ kind: "wait", id: "wait", seconds });

function flashes(root: SetlistNode, autoRoot = (_id: string): SetlistNode | undefined => undefined) {
  const timeline = buildTimeline(toLegacyAutoNode(root), { plan: () => plan, autoRoot: (id) => {
    const nested = autoRoot(id); return nested ? toLegacyAutoNode(nested) : undefined;
  } });
  return commandFlashes(timeline, [command], palette);
}

function pathFlashes(route: PlanResult, points: Waypoint[], runs: RunCommand[] = [], offset = 0, cap = offset + route.duration) {
  const root = group("race", [wait(cap), group("sequence", [wait(offset),
    { kind: "composer", id: "drive", composerId: "route", commands: runs }])]);
  return commandFlashes(buildTimeline(toLegacyAutoNode(root), {
    plan: () => route, path: () => ({ waypoints: points }), autoRoot: () => undefined,
  }), [command], palette);
}

test("whole-run commands cover the connector and use the auto clock", () => {
  const path: PathProject = { id: "route", name: "Route", createdAt: 0, updatedAt: 0, fieldLen: 16, fieldWid: 8,
    maxV: 4, maxA: 3, maxC: 8, waypoints };
  const root = group("sequence", [wait(3), { kind: "composer", id: "drive", composerId: path.id, commands: [
    { id: "before", phase: "before", commandId: "intake" },
    { id: "during", phase: "during", commandId: "intake" },
    { id: "clock", phase: "at", commandId: "intake", at: { kind: "matchTime", seconds: 4 } },
  ] }]);
  const connection = { nodeId: "drive", routeNodeId: "drive", composerId: path.id, toName: "Route",
    to: { xM: 0, yM: 0, headingRad: 0 }, from: { xM: -2, yM: 0, headingRad: 0 }, fromName: "Previous", distanceM: 2, headingRad: 0 };
  const connector = { ...plan, duration: 2 };
  const timeline = buildTimeline(toLegacyAutoNode(root), { plan: (id) => id === connectorKey("drive") ? connector : plan,
    autoRoot: () => undefined, path: () => path, connection: connectionFinder([connection]) });
  const result = commandFlashes(timeline, [command], palette);
  expect(result.map(({ startS, endS }) => [startS, endS])).toEqual([[3, 3], [3, 9], [4, 4]]);
});

test("next-leg commands start after the preceding junction pause", () => {
  const points = [waypoints[0], { ...waypoints[1], id: "b", x: 1, junction: { type: "wait" as const, seconds: 3 } },
    { ...waypoints[1], id: "c", events: [{ id: "before", name: "take", phase: "before" as const },
      { id: "during", name: "take", phase: "during" as const }] }];
  const paused = withJunctionHolds({ ...plan, waypointTimes: new Float64Array([0, 1, 4]) }, points);
  const result = pathFlashes(paused, points);
  expect(result.map(({ startS, endS }) => [startS, endS])).toEqual([[4, 4], [4, 7]]);
});

test("fuzzed routes use the playback command schedule through connectors, pauses, and interruption", () => {
  let seed = 0x16829;
  const random = () => ((seed = (Math.imul(seed, 1664525) + 1013904223) >>> 0) / 4294967296);
  for (let trial = 0; trial < 256; trial++) {
    const delay = random() * 4, connecting = 0.2 + random() * 3;
    const legs = 2 + Math.floor(random() * 5);
    const moving = Array.from({ length: legs }, () => 0.25 + random() * 2);
    const pauses = Array.from({ length: legs }, (_, i) => i < legs - 1 ? 0.1 + random() * 4 : 0);
    const routeStart = delay + connecting;
    const routeEnd = routeStart + moving.reduce((sum, duration) => sum + duration, 0) + pauses.reduce((sum, duration) => sum + duration, 0);
    const cap = [Infinity, delay + connecting / 2, routeStart + moving[0] + pauses[0] / 2, routeEnd - 0.1][trial % 4];
    const runs: RunCommand[] = [];
    const expected: { id: string; startS: number; endS: number }[] = [];
    const expectInterval = (id: string, startS: number, endS = startS) => {
      if (startS <= cap && startS <= routeEnd + 1e-9) expected.push({ id, startS, endS: Math.min(endS, cap) });
    };
    const phases = (scope: string, start: number, end: number, leg?: string) => {
      for (const phase of ["before", "during", "after"] as const) {
        const id = `${scope}-${phase}`;
        runs.push({ id, phase, commandId: "intake", leg });
        expectInterval(id, phase === "after" ? end : start, phase === "before" ? start : end);
      }
    };
    phases("whole", delay, routeEnd);
    const points: Waypoint[] = [{ id: "start", x: 0, y: 0, heading: "any" }];
    const samples = [0, 0, 0, 0, 0], times = [0];
    let clock = routeStart, routeTime = 0;
    for (let leg = 0; leg < legs; leg++) {
      const previous = points[leg], x = previous.x + 1 + random(), y = random() * 3;
      const id = `leg-${leg}`, arrival = clock + moving[leg];
      phases(id, clock, arrival, id);
      const events = (["before", "during", "after"] as const).map((phase) => {
        const eventId = `hook-${leg}-${phase}`;
        expectInterval(eventId, phase === "after" ? arrival : clock, phase === "before" ? clock : arrival);
        return { id: eventId, phase, name: "take" };
      });
      points.push({ id, x, y, heading: "any", events, junction: { type: "wait", seconds: pauses[leg] } });
      samples.push(routeTime + moving[leg] * 0.6, previous.x + (x - previous.x) * 0.25, previous.y + (y - previous.y) * 0.25, 0, 1,
        routeTime + moving[leg], x, y, 0, 0);
      routeTime += moving[leg];
      times.push(routeTime);
      clock = arrival + pauses[leg];
    }
    const thresholds = [0, delay + connecting / 2, routeStart + moving[0] + pauses[0] / 2, routeEnd - 0.05, routeEnd + 1];
    for (const leg of [undefined, points[1].id, points[legs].id]) for (const [index, seconds] of thresholds.entries()) {
      const id = `clock-${leg ?? "whole"}-${index}`;
      runs.push({ id, phase: "at", commandId: "intake", leg, at: { kind: "matchTime", seconds } });
      expectInterval(id, Math.max(leg == null ? delay : routeStart, seconds));
    }
    const route = withJunctionHolds({ samples: new Float64Array(samples), stride: 5, count: samples.length / 5,
      duration: routeTime, waypointTimes: new Float64Array(times) }, points);
    const connection = { nodeId: "drive", routeNodeId: "drive", composerId: "route", toName: "Route",
      to: { xM: 0, yM: 0, headingRad: 0 }, from: { xM: -2, yM: 0, headingRad: 0 }, fromName: "Previous", distanceM: 2, headingRad: 0 };
    const connector = { samples: new Float64Array([0, -2, 0, 0, 0, connecting, 0, 0, 0, 0]), count: 2, stride: 5, duration: connecting };
    const sequence = group("sequence", [wait(delay), { kind: "composer", id: "drive", composerId: "route", commands: runs }]);
    const timeline = buildTimeline(toLegacyAutoNode(trial % 4 === 0 ? sequence : group("race", [wait(cap), sequence])), {
      plan: (id) => id === connectorKey("drive") ? connector : route,
      path: () => ({ waypoints: points }), autoRoot: () => undefined, connection: connectionFinder([connection]),
    });
    const actual = [...timeline.commands].sort((a, b) => a.id.localeCompare(b.id));
    expected.sort((a, b) => a.id.localeCompare(b.id));
    expect(actual.map((interval) => interval.id), `trial ${trial}`).toEqual(expected.map((interval) => interval.id));
    actual.forEach((interval, index) => {
      expect(interval.startS, `trial ${trial}: ${interval.id} start`).toBeCloseTo(expected[index].startS, 10);
      expect(interval.endS, `trial ${trial}: ${interval.id} end`).toBeCloseTo(expected[index].endS, 10);
    });
    const intervals = (items: readonly { startS: number; endS: number }[]) => items.map(({ startS, endS }) => [startS, endS]);
    expect(intervals(commandFlashes(timeline, [command], palette))).toEqual(intervals(timeline.commands));
    const pathTimeline = buildPathTimeline(route, points, runs);
    expect(intervals(commandFlashes(pathTimeline, [command], palette))).toEqual(intervals(pathTimeline.commands));
    expect(timeline.connectors[0].startS).toBe(delay);
    expect(timeline.connectors[0].endS).toBeCloseTo(Math.min(routeStart, cap), 10);
    if (cap < routeStart) expect(timeline.drives).toHaveLength(0);
    else expect(timeline.drives[0]).toMatchObject({ startS: routeStart });
  }
});

test("all path phases share command identity with auto chips", () => {
  for (const phase of ["before", "during", "after", "at"] as const) {
    const result = pathFlashes(plan, [waypoints[0], { ...waypoints[1], events: [{ id: "event", name: "take", phase, fraction: 0.5 }] }]);
    const starts = { before: 0, during: 0, after: 4, at: 1.75 };
    expect(result).toEqual([{ startS: starts[phase], endS: phase === "during" ? 4 : starts[phase], color: commandColor("intake", palette) }]);
    expect(result[0].color).toBe(stepStyles(group("sequence", [commandNode("one")])).byId.get("one")!.color);
  }
});

test("progress triggers interpolate distance through nonuniform sample times", () => {
  let seed = 1729;
  for (let i = 0; i < 256; i++) {
    seed = (Math.imul(seed, 1664525) + 1013904223) >>> 0;
    const fraction = seed / 4294967296;
    const distance = fraction * 3;
    const expected = distance <= 1 ? distance : 1 + (distance - 1) * 1.5;
    const [cue] = pathFlashes(plan, waypoints,
      [{ id: "event", phase: "at", commandId: "intake", leg: "b", at: { kind: "progress", fraction } }], 7);
    expect(cue.startS).toBeCloseTo(7 + expected, 12);
    expect(cue.endS).toBe(cue.startS);
  }
});

test("progress triggers follow the path's distance through a detour", () => {
  const detour = { samples: new Float64Array([0, 0, 0, 0, 1, 1, 0, 2, 0, 1, 4, 3, 0, 0, 0]), stride: 5, count: 3, duration: 4 };
  const schedule = buildPathTimeline(detour, waypoints, [
    { id: "progress", phase: "at", commandId: "intake", leg: "b", at: { kind: "progress", fraction: 0.5 } },
  ]);
  // half of the 2 m up and sqrt(13) m back is reached on the way back.
  const half = (2 + Math.sqrt(13)) / 2, at = 1 + 3 * (half - 2) / Math.sqrt(13);
  expect(schedule.commands[0].startS).toBeCloseTo(at, 12);
  expect(schedule.commands[0].endS).toBe(schedule.commands[0].startS);
  const [flash] = commandFlashes(schedule, [command], palette);
  expect(flash.startS).toBeCloseTo(at, 12);
});

test("run scopes, match time, and truncation constrain cues to reachable commands", () => {
  const result = pathFlashes(plan, waypoints, [
    { id: "before", phase: "before", commandId: "intake" },
    { id: "during", phase: "during", commandId: "intake", leg: "b" },
    { id: "after", phase: "after", commandId: "intake" },
    { id: "clock", phase: "at", commandId: "intake", at: { kind: "matchTime", seconds: 8 } },
    { id: "late", phase: "at", commandId: "intake", at: { kind: "matchTime", seconds: 20 } },
    { id: "missing", phase: "before", commandId: "intake", leg: "gone" },
    { id: "sensor", phase: "at", commandId: "intake", at: { kind: "sensor", sensorId: "beam" } },
    { id: "failure", phase: "onFailure", commandId: "intake" },
  ], 7, 9);
  expect(result.map(({ startS, endS }) => [startS, endS])).toEqual([[7, 7], [7, 9], [8, 8]]);
});

test("every concurrent group clips a nested sequence at its stopping time", () => {
  for (const type of ["parallel", "race", "deadline"] as const) for (const cap of [0, 0.5, 1, 2]) for (const delay of [0, 0.5, 1, 2]) {
    const root = group(type, [wait(cap), group("sequence", [wait(delay), commandNode("one", 1)])]);
    const result = flashes(root);
    const executes = type === "parallel" || delay < cap;
    expect(result.length, `${type}, stop=${cap}, delay=${delay}`).toBe(executes ? 1 : 0);
    if (executes) expect(result[0]).toMatchObject({ startS: delay, endS: type === "parallel" ? delay + 1 : Math.min(delay + 1, cap) });
  }
});

test("nested repetitions and Yes branches retain command colors and absolute times", () => {
  const nested = group("sequence", [commandNode("inner", 1), wait(1)]);
  const result = flashes(group("sequence", [
    { kind: "setlist", id: "first", setlistId: "nested" },
    { kind: "setlist", id: "second", setlistId: "nested" },
    { kind: "check", id: "check", condition: { kind: "sensor", sensorId: "beam" }, yes: commandNode("yes") as never, no: commandNode("no", 9) as never },
  ]), () => nested);
  expect(result.map((cue) => [cue.startS, cue.endS])).toEqual([[0, 1], [2, 3], [4, 5]]);
  expect(new Set(result.map((cue) => cue.color))).toEqual(new Set([commandColor("intake", palette)]));
});

test("flash, hold and fade reuse one output through forward and backward sampling", () => {
  const schedule = [{ startS: 1, endS: 2, color: "purple" }, { startS: 1.5, endS: 1.5, color: "green" }];
  const output = { color: "", alpha: 0 };
  expect(sampleCommandFlash(schedule, 1, false, output).alpha).toBe(0.7);
  expect(sampleCommandFlash(schedule, 1.3, false, output).alpha).toBe(0.2);
  expect(sampleCommandFlash(schedule, 1.5, false, output).color).toBe("green");
  expect(sampleCommandFlash(schedule, 2.1, false, output).alpha).toBeGreaterThan(0);
  expect(sampleCommandFlash(schedule, 2.4, false, output).alpha).toBe(0);
  for (let i = 1000; i >= 0; i--) {
    expect(sampleCommandFlash(schedule, i / 300, false, output)).toBe(output);
    expect(output.alpha).toBeGreaterThanOrEqual(0);
    expect(output.alpha).toBeLessThanOrEqual(0.7);
  }
  expect(sampleCommandFlash(schedule, 0, false, output)).toEqual({ color: "", alpha: 0 });
});

test("reduced motion keeps a constant subtle cue without a start pulse or fade", () => {
  const schedule = [{ startS: 1, endS: 2, color: "purple" }], out = { color: "", alpha: 0 };
  for (const time of [1, 1.05, 1.1, 1.5, 1.99, 2.1]) expect(sampleCommandFlash(schedule, time, true, out).alpha).toBe(0.2);
  expect(sampleCommandFlash(schedule, 2.4, true, out).alpha).toBe(0);
});

test("pause holds the cue, end fades on display time, and stop clears it", () => {
  const player = createCommandFlashPlayer(), schedule = [{ startS: 0, endS: 1, color: "purple" }];
  expect(player.sample(schedule, 0, false, 1, 0, false).alpha).toBe(0);
  expect(player.sample(schedule, 0, true, 1, 0, false).alpha).toBe(0.7);
  expect(player.sample(schedule, 0.5, false, 1, 200, false).alpha).toBe(0.2);
  expect(player.sample(schedule, 0.5, false, 1, 900, false).alpha).toBe(0.2);
  expect(player.sample(schedule, 1, false, 1, 1000, false).alpha).toBe(0.2);
  expect(player.sample(schedule, 1, false, 1, 1400, false).alpha).toBe(0);
  expect(player.sample(schedule, 0, false, 1, 1500, false)).toBe(player.state);
  expect(player.state.alpha).toBe(0);
});
