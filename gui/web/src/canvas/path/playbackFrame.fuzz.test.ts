import { expect, test, vi } from "vitest";
import { buildPathTimeline, buildTimeline } from "../../features/autos/playbackTimeline";
import { connectorKey } from "../../features/autos/connectors";
import type { AutoNode, RunCommand } from "../../features/autos/tree";
import type { Waypoint } from "../../features/paths/pathEditorStore";
import type { PlanResult } from "../../planner/types";
import { createPlaybackClock, createPlaybackFramePlayer } from "./playback";
import { pathRouteEvents, routePoint, runRouteEvents } from "./routeEvents";

type Row = [number, number, number, number, number];
const planOf = (rows: Row[], arrivals?: number[], departures?: number[]): PlanResult => ({
  samples: new Float64Array(rows.flat()), stride: 5, count: rows.length, duration: rows.at(-1)![0],
  waypointTimes: arrivals && new Float64Array(arrivals), waypointDepartures: departures && new Float64Array(departures),
});
const wait = (seconds: number): AutoNode => ({ kind: "wait", id: "wait", seconds });
const sequence = (...children: AutoNode[]): AutoNode => ({ kind: "group", id: "sequence", type: "sequential", children });

function position(rows: Row[], time: number) {
  const next = rows.findIndex(row => row[0] >= time);
  if (next <= 0) { const row = next === 0 ? rows[0] : rows.at(-1)!; return { x: row[1], y: row[2] }; }
  const a = rows[next - 1], b = rows[next], u = (time - a[0]) / (b[0] - a[0]);
  return { x: a[1] * (1 - u) + b[1] * u, y: a[2] * (1 - u) + b[2] * u };
}

test("fuzzed path and auto frames reach spatial triggers, phase boundaries and command starts before lighting", () => {
  let seed = 0x1692026;
  const random = () => (seed = (Math.imul(seed, 1664525) + 1013904223) >>> 0) / 2 ** 32;
  for (let trial = 0; trial < 160; trial++) {
    const first = 0.2 + random(), hold = 0.1 + random(), turn = 0.2 + random(), last = 0.2 + random();
    const departure = first + hold, duration = departure + turn + last;
    const x = 0.5 + random() * 5, y = 0.5 + random() * 4, dx = 1 + random() * 5;
    const detour = y * (0.3 + random() * 2);
    const rows: Row[] = [[0, 0, 0, 0, 0], [first, x, 0, 0, 0], [departure, x, 0, 0, 0],
      [departure + turn, x, detour, 0, 1], [duration, x + dx, y, 0, 0]];
    const fraction = trial % 8 === 0 ? 0 : trial % 8 === 1 ? 1 : 0.05 + random() * 0.9;
    // A distance threshold is the fraction multiplied by the leg's path length:
    // up the detour, then across to the target.
    const across = Math.hypot(dx, y - detour);
    const distance = fraction * (detour + across);
    const covered = (time: number) => time <= departure ? 0
      : time <= departure + turn ? detour * (time - departure) / turn
      : detour + across * Math.min(1, (time - departure - turn) / last);
    const spatialTime = fraction === 0 ? departure
      : distance <= detour ? departure + turn * distance / detour
      : departure + turn + last * (distance - detour) / across;
    const phase = (["before", "during", "at", "after"] as const)[Math.floor(trial / 4) % 4];
    const localTime = phase === "at" ? spatialTime : phase === "after" ? duration : departure;
    const points: Waypoint[] = [{ id: "a", x: 0, y: 0, heading: "any" },
      { id: "b", x, y: 0, heading: "any", junction: { type: "wait", seconds: hold } },
      { id: "c", x: x + dx, y, heading: "any", events: [{ id: "hook", name: "Collect", phase, fraction }] }];
    const plan = planOf(rows, [0, first, duration], [0, departure, duration]);
    const run: RunCommand = { id: "run", commandId: "collect", leg: "c", phase: "at", at: { kind: "progress", fraction } };
    const names = { command: () => "Collect", terrainCenters: () => [] };
    for (const [mark, time] of [
      [pathRouteEvents(points, plan, [0, 1, 4], [], [0, 0.5, 1], names, "", () => "c")[1], localTime],
      [runRouteEvents([run], plan, [0, 1, 4], () => 2, names, "", "drive")[0], spatialTime],
    ] as const) {
      const at = routePoint(plan, mark.from), expected = position(rows, time);
      expect(at.x, `seed ${trial}: marker x`).toBeCloseTo(expected.x, 10);
      expect(at.y, `seed ${trial}: marker y`).toBeCloseTo(expected.y, 10);
    }
    const delay = 0.1 + random(), connecting = 0.1 + random(), gap = 0.1 + random();
    const connectorRows: Row[] = [[0, x + dx, y, 0, 0], [connecting, 0, 0, 0, 0]];
    const connector = planOf(connectorRows);
    const secondStart = duration + gap + delay + connecting;
    const kind = (["sequential", "parallel", "race", "deadline"] as const)[trial % 4];
    const cap = secondStart + duration * (0.2 + random() * 1.1);
    const nested = sequence(wait(delay), { kind: "path", id: "second", pathId: "route", commands: [run] },
      { kind: "command", id: "own", name: "collect", estDurationS: 0.2 });
    const routes = sequence({ kind: "path", id: "first", pathId: "route" }, wait(gap), { kind: "auto", id: "nested", autoId: "inner" });
    const root: AutoNode = kind === "sequential" ? routes : { kind: "group", type: kind, id: "group", children: [wait(cap), routes] };
    const auto = buildTimeline(root, {
      // a run's own plan, and a drive's plan for another place, are none
      plan: id => id === connectorKey("join") ? connector : id.startsWith("run:") || id.startsWith("connect:") ? undefined : plan,
      path: () => ({ waypoints: points }), autoRoot: () => nested,
      connection: id => id === "second" ? { nodeId: "join", routeNodeId: "second", composerId: "route", toName: "Route",
        to: { xM: 0, yM: 0, headingRad: 0 }, from: { xM: x + dx, yM: y, headingRad: 0 },
        fromName: "Route", distanceM: Math.hypot(x + dx, y), headingRad: 0 } : undefined,
    });
    const stopped = kind === "race" || kind === "deadline";
    const expectedAuto = [{ id: "hook", node: "first", time: localTime, offset: 0 },
      { id: "hook", node: "second", time: secondStart + localTime, offset: secondStart },
      { id: "run", node: "second", time: secondStart + spatialTime, offset: secondStart },
      { id: "own", node: "own", time: secondStart + duration, offset: secondStart }]
      .filter(cue => !stopped || cue.time < cap);
    expect(auto.commands.map(cue => `${cue.nodeId}/${cue.id}`).sort()).toEqual(expectedAuto.map(cue => `${cue.node}/${cue.id}`).sort());
    const path = buildPathTimeline(plan, points, [run]);
    for (const [timeline, expected] of [[path, [{ id: "hook", node: "path", time: localTime, offset: 0 },
      { id: "run", node: "path", time: spatialTime, offset: 0 }]], [auto, expectedAuto]] as const) {
      for (const cue of expected) {
        const interval = timeline.commands.find(item => item.id === cue.id && item.nodeId === cue.node)!;
        expect(interval.startS).toBeCloseTo(cue.time, 10);
        for (const speed of [0.25, 0.5, 1, 2, 4]) {
          const player = createPlaybackFramePlayer();
          const flashes = [{ ...interval, color: "green" }];
          const step = speed / (30 + Math.floor(random() * 115));
          let time = Math.max(0, cue.time - step * 2.4), firstLit = -1, firstReached = -1, elapsedFrom: number | undefined;
          const displayOffset = random() * 100000;
          for (let frame = 0; frame < 7; frame++) {
            const sample = player.sample(timeline, flashes, time, true, displayOffset + frame * 1000 / 60, false, elapsedFrom);
            if (time >= cue.time - 1e-12 && firstReached < 0) firstReached = frame;
            if (sample.flash.alpha > 0 && firstLit < 0) firstLit = frame;
            if (time >= cue.offset && time <= cue.offset + duration && cue.node !== "own") {
              const expectedPose = position(rows, time - cue.offset);
              expect(sample.pose!.x).toBeCloseTo(expectedPose.x, 10);
              expect(sample.pose!.y).toBeCloseTo(expectedPose.y, 10);
              if (sample.flash.alpha > 0 && (cue.id === "run" || phase === "at")) {
                expect(covered(time - cue.offset) + 1e-10).toBeGreaterThanOrEqual(distance);
              }
            }
            elapsedFrom = time;
            time = Math.min(timeline.totalS, time + step);
          }
          expect(firstLit, `trial ${trial}, ${kind}, ${cue.node}/${cue.id}, ${speed}x`).toBe(firstReached);
          const held = player.sample(timeline, flashes, cue.time + 0.05, false, displayOffset, false);
          const heldPose = { ...held.pose }, heldAlpha = held.flash.alpha;
          const paused = player.sample(timeline, flashes, cue.time + 0.05, false, displayOffset + 500, false);
          if (cue.time + 0.05 < timeline.totalS) {
            expect(paused.pose).toEqual(heldPose); expect(paused.flash.alpha).toBe(heldAlpha);
          }
          const seek = player.sample(timeline, flashes, Math.max(0, cue.time - 0.001), false, displayOffset + 600, false);
          expect(seek.flash.alpha).toBe(0);
          const restart = player.sample(timeline, flashes, 0, true, displayOffset + 700, false);
          expect(restart.flash.alpha > 0).toBe(cue.time === 0);
          if (cue.time > 0) {
            const before = player.sample(timeline, flashes, Math.max(0, cue.time - step), true, displayOffset + 800, false);
            expect(before.flash.alpha).toBe(0);
            const reached = player.sample(timeline, flashes, cue.time + step, true, displayOffset + 900, false, Math.max(0, cue.time - step));
            expect(reached.flash.alpha).toBeGreaterThan(0);
          }
        }
      }
    }
    let cursor = duration - 0.001;
    const clock = createPlaybackClock(), player = createPlaybackFramePlayer(), flashes = [{ startS: duration, endS: duration, color: "green" }];
    for (let loop = 0; loop < 3; loop++) {
      const step = clock.advance(cursor, duration - cursor + 0.001, duration);
      cursor = step.time;
      expect(cursor).toBeCloseTo(0.001, 9);
      expect(step.elapsedFrom).toBeUndefined();
      expect(player.sample(path, flashes, cursor, true, loop * 1000, false, step.elapsedFrom).flash.alpha).toBe(0);
      cursor = clock.advance(cursor, 0.01, duration).time;
      expect(cursor).toBeCloseTo(0.011, 9);
    }
  }
});

test.each([false, true])("a final display frame that crosses an entire command still lights with reduced motion=%s", (reduced) => {
  const rows: Row[] = [[0, 0, 0, 0, 1], [2, 2, 0, 0, 0]];
  const timeline = buildPathTimeline(planOf(rows), []);
  const player = createPlaybackFramePlayer();
  const flashes = [{ startS: 0.5, endS: 0.5, color: "green" }];
  const before = player.sample(timeline, flashes, 0.4, true, 1000, reduced);
  expect(before.flash.alpha).toBe(0);
  const finished = player.sample(timeline, flashes, 2, false, 2600, reduced, 0.4);
  expect(finished.pose).toMatchObject({ x: 2, y: 0 });
  expect(finished.flash.alpha).toBeGreaterThan(0);
});


test.each(["path", "auto", "stationary"])("%s retains frame and pose identities and stops sampling unchanged pauses", (view) => {
  const plan = planOf([[0, 0, 0, 0, 1], [2, 2, 4, 0.4, 0]]);
  const timeline = view === "path" ? buildPathTimeline(plan, []) : buildTimeline(
    view === "stationary" ? wait(4) : sequence(wait(1), { kind: "path", id: "drive", pathId: "path" }, wait(1)),
    { plan: () => plan, autoRoot: () => undefined, initialPose: { x: 3, y: 2, headingRad: 0.5 } },
  );
  const poses = vi.spyOn(timeline, "poseAt"), player = createPlaybackFramePlayer();
  const frames = new Set(), drawnPoses = new Set(), targets = new Set();
  const flashes = [{ startS: 0.1, endS: 1.5, color: "green" }];
  for (let i = 0; i < 1000; i++) {
    const sample = player.sample(timeline, flashes, timeline.totalS * i / 1000, true, i * 16, false);
    frames.add(sample); drawnPoses.add(sample.pose);
    if (view === "path") expect(sample.pose!.x).toBeCloseTo(sample.time, 10);
  }
  for (const call of poses.mock.calls) targets.add(call[1]);
  expect(frames.size).toBe(1);
  expect(drawnPoses.size).toBe(1);
  expect(targets.size).toBe(1);
  expect(targets.has(undefined)).toBe(false);
  player.sample(timeline, flashes, 0.5, false, 16000, false);
  const count = poses.mock.calls.length, held = { ...player.frame.pose }, alpha = player.frame.flash.alpha;
  for (let i = 0; i < 1000; i++) {
    expect(player.needsSample(timeline, flashes, 0.5, false, false)).toBe(false);
    expect(player.sample(timeline, flashes, 0.5, false, 17000 + i * 16, false)).toBe(player.frame);
  }
  expect(poses).toHaveBeenCalledTimes(count);
  expect(player.frame.pose).toEqual(held);
  expect(player.frame.flash.alpha).toBe(alpha);
  expect(player.needsSample(timeline, flashes, 0.75, false, false)).toBe(true);
  player.sample(timeline, flashes, 0.75, false, 34000, false);
  expect(poses).toHaveBeenCalledTimes(count + 1);
  expect(drawnPoses.has(player.frame.pose)).toBe(true);
  player.reset();
  expect(player.needsSample(timeline, flashes, 0.75, false, false)).toBe(true);
});

test("a completed cue fades without resampling its pose and stops when dark", () => {
  const timeline = buildPathTimeline(planOf([[0, 0, 0, 0, 1], [2, 2, 0, 0, 0]]), []);
  const poses = vi.spyOn(timeline, "poseAt"), player = createPlaybackFramePlayer();
  const flashes = [{ startS: 2, endS: 2, color: "green" }];
  player.sample(timeline, flashes, 1.9, true, 0, false);
  player.sample(timeline, flashes, 2, false, 100, false, 1.9);
  expect(player.frame.flash.alpha).toBeGreaterThan(0);
  expect(player.needsSample(timeline, flashes, 2, false, false)).toBe(true);
  const calls = poses.mock.calls.length;
  player.sample(timeline, flashes, 2, false, 700, false);
  expect(player.frame.flash.alpha).toBe(0);
  expect(poses).toHaveBeenCalledTimes(calls);
  expect(player.needsSample(timeline, flashes, 2, false, false)).toBe(false);
});
