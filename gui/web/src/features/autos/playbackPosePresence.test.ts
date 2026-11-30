import { expect, test } from "vitest";
import { buildPathTimeline, buildTimeline, type PlaybackPose, type TimelineLookups } from "./playbackTimeline";
import { connectorKey } from "./connectors";
import { runPlanKey, type AutoNode, type GroupType } from "./tree";
import { createPlaybackFramePlayer } from "../../canvas/path/playback";
import type { PlanResult } from "../../planner/types";

const origin = { x: 0, y: 0, headingRad: 0 };
const samplePose = { x: 4, y: 2, headingRad: 0.5, speed: 0 };
const plans: (PlanResult | undefined)[] = [
  undefined,
  { samples: new Float64Array(), count: 0, stride: 5, duration: 0 },
  { samples: new Float64Array([0, 4, 2, 0.5, 0]), count: 1, stride: 5, duration: 0 },
  { samples: new Float64Array([0, 4, 2, 0.5, 0, 2, 4, 2, 0.5, 0]), count: 2, stride: 5, duration: 2 },
];
const drive: AutoNode = { kind: "path", id: "drive", pathId: "path" };

test("pose presence follows sampled plans or a saved start across every plan source and group mode", () => {
  const modes: GroupType[] = ["sequential", "parallel", "race", "deadline"];
  for (const type of modes) for (const path of plans) for (const run of plans) for (const connector of plans) {
    for (const initialPose of [undefined, origin, { x: 7, y: 3, headingRad: 1 }]) {
      const look: TimelineLookups = {
        initialPose,
        plan: (id) => id === "path" ? path : id === runPlanKey("drive") ? run : id === connectorKey("drive") ? connector : undefined,
        autoRoot: () => drive,
        connection: () => ({ nodeId: "drive", routeNodeId: "drive", composerId: "path", toName: "Path",
          from: null, fromName: null, to: { xM: 4, yM: 2, headingRad: 0.5 }, distanceM: null, headingRad: null }),
      };
      const expected = (run ?? path)?.count || connector?.count ? samplePose : initialPose ? { ...initialPose, speed: 0 } : null;
      for (const leaf of [drive, { kind: "auto", id: "nested", autoId: "auto" } as const,
        { kind: "check", id: "check", condition: { kind: "sensor", name: "ready" }, yes: drive, no: null } as const]) {
        const timeline = buildTimeline({ kind: "group", id: "group", type, children: [leaf, { kind: "wait", id: "wait", seconds: 1 }] }, look);
        const label = JSON.stringify({ type, leaf: leaf.kind, path: path?.count, run: run?.count, connector: connector?.count, initialPose });
        const out: PlaybackPose = { x: 99, y: 98, headingRad: 97, speed: 96 };
        const player = createPlaybackFramePlayer();
        for (const time of [-1, 0, 0.5, 2, 10]) {
          expect(timeline.poseAt(time), label).toEqual(expected);
          expect(timeline.poseAt(time, out), label).toEqual(expected);
          expect(player.sample(timeline, [], time, false, 0, false).pose, label).toEqual(expected);
        }
        if (expected === null) expect(out).toEqual({ x: 99, y: 98, headingRad: 97, speed: 96 });
        expect(timeline.drives.every((interval) => interval.plan.count > 0), label).toBe(true);
        expect(timeline.connectors.every((interval) => interval.plan === null || interval.plan.count > 0), label).toBe(true);
      }
    }
  }
});

test("a sample at the field origin is a real pose", () => {
  const timeline = buildPathTimeline({ samples: new Float64Array([0, 0, 0, 0, 0]), count: 1, stride: 5, duration: 0 }, []);
  expect(timeline.poseAt(0)).toEqual({ ...origin, speed: 0 });
});

test("an empty plan cannot reuse samples from its backing buffer", () => {
  const timeline = buildPathTimeline({ ...plans[3]!, count: 0 }, []);
  expect(timeline.drives).toEqual([]);
  expect(timeline.poseAt(0)).toBeNull();
});

test("changing from a real timeline to an empty one clears the retained playback pose at the same time", () => {
  const player = createPlaybackFramePlayer();
  const real = buildPathTimeline(plans[3]!, []), empty = buildPathTimeline(plans[1]!, []);
  for (const time of [0, 0.5, 2]) {
    expect(player.sample(real, [], time, false, 0, false).pose).toEqual(samplePose);
    expect(player.sample(empty, [], time, false, 0, false).pose).toBeNull();
    expect(player.sample(null, [], time, false, 0, false).pose).toBeNull();
  }
});
