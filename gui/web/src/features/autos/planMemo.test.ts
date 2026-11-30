import { describe, expect, it } from "vitest";
import { createPlanMemo, planInputsKey } from "./planMemo";

describe("the auto preview's plan memo", () => {
  it("reuses an outcome for the same inputs while its result is shown", () => {
    const memo = createPlanMemo();
    let shown = true;
    memo.share(["planner", 1]);
    memo.remember("path", '{"x":1}', { unrouted: { reason: "Path: no pack" } }, () => shown);
    expect(memo.reuse("path", '{"x":1}')).toEqual({ unrouted: { reason: "Path: no pack" } });
    expect(memo.reuse("path", '{"x":2}')).toBeUndefined();
    expect(memo.reuse("other", '{"x":1}')).toBeUndefined();
    shown = false;
    expect(memo.reuse("path", '{"x":1}')).toBeUndefined();
  });

  it("forgets every drive when a shared input changes, and keeps them while none does", () => {
    const memo = createPlanMemo();
    const robot = { mass: 60 };
    memo.share(["planner", robot]);
    memo.remember("path", "a", {}, () => true);
    memo.share(["planner", robot]);
    expect(memo.reuse("path", "a")).toEqual({});
    memo.share(["planner", { mass: 60 }]);
    expect(memo.reuse("path", "a")).toBeUndefined();
  });

  it("keeps only the drives a pass planned, and clears on request", () => {
    const memo = createPlanMemo();
    memo.share([]);
    memo.remember("a", "1", {}, () => true);
    memo.remember("b", "1", { blocked: "B: no route" }, () => true);
    memo.keep(new Set(["b"]));
    expect(memo.reuse("a", "1")).toBeUndefined();
    expect(memo.reuse("b", "1")).toEqual({ blocked: "B: no route" });
    memo.clear();
    expect(memo.reuse("b", "1")).toBeUndefined();
  });

  it("keys a path's inputs alike with an empty list or an end speed of 0 as without them", () => {
    const saved = { waypoints: [{ x: 1, y: 2 }], maxV: 4 };
    const open = { ...saved, rotTargets: [], constraintZones: [], avoidZones: [], disableZones: [], enableZones: [], endVel: 0 };
    expect(planInputsKey(open)).toBe(planInputsKey(saved));
    expect(planInputsKey({ ...saved, endVel: 1 })).not.toBe(planInputsKey(saved));
    expect(planInputsKey({ ...saved, rotTargets: [{ seg: 0, t: 0.5, rad: 30 * (Math.PI / 180) }] })).not.toBe(planInputsKey(saved));
    // only the inputs themselves: a list inside a waypoint keys as it is.
    expect(planInputsKey({ waypoints: [{ x: 1, y: 2, avoidZones: [] }] })).not.toBe(planInputsKey({ waypoints: [{ x: 1, y: 2 }] }));
  });
});
