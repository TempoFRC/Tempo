import { afterEach, describe, expect, it } from "vitest";
import { readFileSync } from "node:fs";
import { resolve } from "node:path";
import { LOCK_WARNINGS, LOCKS_IGNORED_ISSUE, headingTargets, heldSpans, legLockMarkers, lockedBefore, lockWarningLeg, nextMarkerKind, rotTargetsAfterDelete } from "./rotationLocks";
import { useRobotStore } from "../robot/robotStore";
import { exitHeading } from "../autos/pathRoute";
import { headingKeyframes } from "./heading";
import { generatePathCode } from "../../code/codegen";
import { parsePathCode } from "../../code/lowerComposer";
import { pathIssues } from "./pathIssues";
import type { PathProject } from "../../workspace/projectStore";
import { useEditorStore, type RotTarget, type Waypoint } from "./pathEditorStore";
import { buildRoutedPlanRequest } from "../../planner/buildRoutedPlanRequest";
import { lockMarkerAtPoint, rotationMarkersForPlan } from "../../canvas/path/rotationMarkers";
import { planStampOf } from "../../planner/planStamp";
import type { PlanResult } from "../../planner/types";

const marker = (id: string, segment: number, at: number, kind: "lock" | "key"): RotTarget => ({ id, segment, at, kind });
const wp = (x: number, y: number, extra: Partial<Waypoint> = {}): Waypoint => ({ x, y, heading: "any", ...extra });

describe("Rotation Lock markers", () => {
  const list: RotTarget[] = [
    marker("k", 2, 0.3, "key"),
    { id: "t", kind: "angle", segment: 1, at: 0.5, rad: 1 },
    marker("l", 1, 0.6, "lock"),
    marker("l2", 2, 0.3, "lock"),
  ];

  it("orders a leg's markers by position, a Lock before a Key at one position", () => {
    expect(legLockMarkers(list, 2).map((m) => m.id)).toEqual(["l2", "k"]);
    expect(headingTargets(list).map((r) => r.id)).toEqual(["t"]);
  });

  it("resolves the locked state across waypoints, so a new marker alternates", () => {
    expect(lockedBefore(list, 1, 0.5)).toBe(false);
    expect(lockedBefore(list, 1, 0.7)).toBe(true);
    expect(lockedBefore(list, 2, 0.1)).toBe(true);
    // the Key and the Lock at 0.3 tie, and the Key wins
    expect(lockedBefore(list, 2, 0.31)).toBe(false);
    expect(nextMarkerKind(list, 1, 0.2)).toBe("lock");
    expect(nextMarkerKind(list, 2, 0.1)).toBe("key");
  });

  it("matches the core's warning texts and finds the leg each names", () => {
    const fixture = JSON.parse(readFileSync(resolve(__dirname, "../../../../../tests/fixtures/api/rotationLocks.json"), "utf8"));
    expect(LOCK_WARNINGS).toEqual(fixture.warnings);
    expect(lockWarningLeg(LOCK_WARNINGS.headingInLock.replace("{leg}", "3"))).toBe(3);
    expect(lockWarningLeg(LOCK_WARNINGS.lockSlowed.replace("{leg}", "4"))).toBe(4);
    expect(lockWarningLeg("Leg 2: turning in a narrow spot was needed to reach the required heading; the swept footprint is clear.")).toBeNull();
  });
});

describe("the routed preview request", () => {
  const input = { waypoints: [wp(1, 1), wp(4, 1), wp(7, 1, { heading: { fixedRad: 1 } })], maxV: 3, maxA: 2, maxC: 2,
    rotTargets: [marker("k", 2, 0.4, "key"), marker("l", 1, 0.5, "lock"), marker("l0", 2, 0.4, "lock"), { id: "t", kind: "angle" as const, segment: 1, at: 0.2, rad: 0.5 }] };

  it("sends each leg's markers in position order and keeps them out of the keyframes", () => {
    const request = buildRoutedPlanRequest(input);
    expect(request.targets[0].rotation_locks).toEqual([{ at: 0.5, kind: "lock" }]);
    expect(request.targets[1].rotation_locks).toEqual([{ at: 0.4, kind: "lock" }, { at: 0.4, kind: "key" }]);
    expect(request.keyframes).toEqual([{ seg: 1, at: 0.2, angle: 0.5 }, { seg: 2, at: 1, angle: 1 }]);
  });

  it("sends no markers for a differential drive", () => {
    const request = buildRoutedPlanRequest({ ...input, drivetrain: 1, trackM: 0.6 });
    expect(request.targets.every((target) => target.rotation_locks === undefined)).toBe(true);
  });

  it("moves the plan stamp when a marker moves", () => {
    const base = { waypoints: input.waypoints, rotTargets: input.rotTargets, constraintZones: [], maxV: 3, maxA: 2, maxC: 2, endVel: 0,
      packStamp: "pack", footprintStamp: "body", drivetrain: "swerve:0.6" };
    const moved = { ...base, rotTargets: base.rotTargets.map((r) => r.id === "l" ? { ...r, at: 0.6 } : r) };
    const kind = { ...base, rotTargets: base.rotTargets.map((r) => r.id === "l" ? { ...r, kind: "key" as const } : r) };
    const stamp = (inputs: typeof base) => planStampOf(inputs as unknown as Parameters<typeof planStampOf>[0]);
    expect(stamp(moved)).not.toBe(stamp(base));
    expect(stamp(kind)).not.toBe(stamp(base));
  });
});

describe("dragging a marker along the path", () => {
  // three legs along y = 0: 0 -> 4 -> 8 -> 12, one sample a meter
  const plan: PlanResult = { stride: 5, count: 13, duration: 12,
    samples: new Float64Array(Array.from({ length: 13 }, (_, i) => [i, i, 0, 0, 1]).flat()),
    waypointTimes: new Float64Array([0, 4, 8, 12]) };
  const points = [wp(0, 0), wp(4, 0), wp(8, 0), wp(12, 0)];

  it("stays on its leg inside it and moves onto the next or previous leg past a waypoint", () => {
    expect(lockMarkerAtPoint(plan, points, 2, 6, 0.5)).toEqual({ segment: 2, at: 0.5 });
    const forward = lockMarkerAtPoint(plan, points, 2, 9, 0.5)!;
    expect(forward.segment).toBe(3);
    expect(forward.at).toBeCloseTo(0.25);
    const back = lockMarkerAtPoint(plan, points, 2, 3, 0.5)!;
    expect(back.segment).toBe(1);
    expect(back.at).toBeCloseTo(0.75);
    // the ends of the path clamp to 0 and 1
    expect(lockMarkerAtPoint(plan, points, 3, 20, 0)).toEqual({ segment: 3, at: 1 });
    expect(lockMarkerAtPoint(plan, points, 1, -5, 0)).toEqual({ segment: 1, at: 0 });
  });

  it("places markers by distance and draws them without a heading", () => {
    expect(rotationMarkersForPlan(plan, points, [marker("l", 2, 0.25, "lock")])).toEqual([{ id: "l", kind: "lock", x: 5, y: 0, headingRad: 0 }]);
  });
});

describe("the editor store", () => {
  afterEach(() => useEditorStore.setState({ rotTargets: [], selectedRot: null }));

  it("adds a selected marker and keeps it on its leg when a waypoint is inserted before it", () => {
    useEditorStore.setState({ waypoints: [wp(0, 0), wp(4, 0), wp(8, 0)], rotTargets: [] });
    useEditorStore.getState().addLockMarker(2, 1.4, "lock");
    const [added] = useEditorStore.getState().rotTargets;
    expect(added).toMatchObject({ segment: 2, at: 1, kind: "lock" });
    expect(useEditorStore.getState().selectedRot).toBe(added.id);
    useEditorStore.getState().insertWaypoint(0, 2, 0);
    expect(useEditorStore.getState().rotTargets[0].segment).toBe(3);
  });
});

const fixture = JSON.parse(readFileSync(resolve(__dirname, "../../../../../tests/fixtures/api/rotationLocks.json"), "utf8"));

describe("ties between a Lock and a Key", () => {
  it.each(fixture.ties as { enteredLocked: boolean; markers: ["lock" | "key", number][]; lockedAtEnd: boolean }[])(
    "resolves %j as the core does", ({ enteredLocked, markers, lockedAtEnd }) => {
      const list: RotTarget[] = markers.map(([kind, at], i) => marker(`m${i}`, 2, at, kind));
      if (enteredLocked) list.unshift(marker("before", 1, 0.5, "lock"));
      expect(lockedBefore(list, 3, 0)).toBe(lockedAtEnd);
      const spans = heldSpans(list, 3);
      expect(spans[3].length > 0).toBe(lockedAtEnd);
    });
});

describe("exit headings shared with the bindings", () => {
  type Leg = { to: [number, number]; heading?: number; targets?: [number, number][];
    aim?: { from: number; at: [number, number] }; markers?: ["lock" | "key", number][] };
  it.each(fixture.exitHeadings as { name: string; legs: Leg[]; exit: number | null }[])("$name", ({ legs, exit }) => {
    const rotTargets: RotTarget[] = [];
    legs.forEach((leg, i) => {
      const segment = i + 1;
      (leg.targets ?? []).forEach(([at, rad], j) => rotTargets.push({ id: `t${segment}${j}`, kind: "angle", segment, at, rad }));
      if (leg.aim) rotTargets.push({ id: `a${segment}`, kind: "aim", segment, at: leg.aim.from, until: 1, aimX: leg.aim.at[0], aimY: leg.aim.at[1] });
      (leg.markers ?? []).forEach(([kind, at], j) => rotTargets.push(marker(`m${segment}${j}`, segment, at, kind)));
    });
    const waypoints = [{ x: 2, y: 4, heading: { fixedRad: 0 } },
      ...legs.map((leg) => ({ x: leg.to[0], y: leg.to[1], heading: leg.heading != null ? { fixedRad: leg.heading } : "any" }))];
    const result = exitHeading({ waypoints, rotTargets } as unknown as PathProject);
    if (exit == null) expect(result).toBeNull();
    else expect(result).toBeCloseTo(exit, 12);
  });
});

describe("the exit heading with Rotation Locks", () => {
  const path = (rotTargets: RotTarget[]) => ({
    waypoints: [{ x: 0, y: 0, heading: { fixedRad: 1.5 } }, { x: 3, y: 0, heading: "any" }, { x: 6, y: 0, heading: { fixedRad: 0.4 } }],
    rotTargets,
  }) as unknown as PathProject;

  it("reads no Lock or Key as a heading", () => {
    expect(exitHeading(path([marker("k", 1, 0.5, "key")]))).toBe(0.4);
    const holding = { ...path([marker("k", 1, 0.5, "key")]), waypoints: path([]).waypoints.slice(0, 2) } as PathProject;
    expect(exitHeading(holding)).toBe(1.5);
  });

  it("ends on the held heading when an unreleased Lock covers the last waypoint heading", () => {
    expect(exitHeading(path([marker("l", 1, 0.5, "lock")]))).toBe(1.5);
    expect(exitHeading(path([{ id: "t", kind: "angle", segment: 1, at: 0.2, rad: 0.9 }, marker("l", 2, 0.5, "lock")]))).toBe(0.9);
    // a Key before the end releases it, and the waypoint heading stands
    expect(exitHeading(path([marker("l", 1, 0.5, "lock"), marker("k", 2, 0.5, "key")]))).toBe(0.4);
    // a target at the Lock itself is reached before the hold
    expect(exitHeading(path([{ id: "t", kind: "angle", segment: 2, at: 0.5, rad: 0.7 }, marker("l", 2, 0.5, "lock")]))).toBe(0.7);
  });

  it("leaves held headings out of the editor's heading keyframes", () => {
    const p = path([marker("l", 1, 0.5, "lock")]);
    expect(headingKeyframes(p.waypoints, p.rotTargets ?? []).map((k) => k.rad)).toEqual([1.5]);
  });
});

describe("deleting a waypoint", () => {
  afterEach(() => useEditorStore.setState({ rotTargets: [], selected: null, multi: [] }));

  const points = [wp(0, 0), wp(4, 0), wp(10, 0), wp(14, 0)];

  it("merges the two legs at an interior waypoint and keeps each marker's place", () => {
    const after = rotTargetsAfterDelete([marker("l", 2, 0.5, "lock"), marker("k", 3, 0.5, "key"), { id: "t", kind: "angle", segment: 2, at: 0.5, rad: 1 }], points, 2);
    expect(after.map((r) => [r.id, r.segment, Number(r.at.toFixed(6))])).toEqual([["l", 2, 0.3], ["k", 2, 0.8]]);
  });

  it("moves a marker on a vanished end leg to the end that remains", () => {
    expect(rotTargetsAfterDelete([marker("l", 3, 0.5, "lock")], points, 3)).toEqual([marker("l", 2, 1, "lock")]);
    expect(rotTargetsAfterDelete([marker("l", 1, 0.5, "lock"), marker("k", 2, 0.5, "key")], points, 0))
      .toEqual([marker("l", 1, 0, "lock"), marker("k", 1, 0.5, "key")]);
  });

  it("keeps the markers through the store's delete", () => {
    useEditorStore.setState({ waypoints: points, rotTargets: [marker("l", 2, 0.5, "lock")], selected: 2, multi: [] });
    useEditorStore.getState().deleteSelection();
    expect(useEditorStore.getState().rotTargets).toEqual([{ ...marker("l", 2, 0.3, "lock"), at: expect.closeTo(0.3, 9) }]);
  });
});

describe("a drag on a path that passes the same place twice", () => {
  // out along y = 0 to (4, 0), back along a line rising to (0, 0.3)
  const samples = [
    ...Array.from({ length: 5 }, (_, i) => [i, i, 0, 0, 1]),
    ...Array.from({ length: 4 }, (_, k) => [5 + k, 3 - k, 0.3 * (k + 1) / 4, 0, 1]),
  ];
  const plan: PlanResult = { stride: 5, count: 9, duration: 8, samples: new Float64Array(samples.flat()), waypointTimes: new Float64Array([0, 4, 8]) };
  const points = [wp(0, 0), wp(4, 0), wp(0, 0.3)];

  it("keeps the marker on the pass it was dragged along", () => {
    const landed = lockMarkerAtPoint(plan, points, 1, 2, 0.2, 0.5)!;
    expect(landed.segment).toBe(1);
    expect(landed.at).toBeCloseTo(0.5);
  });
});

const NO_EFFECTS = new Map();

describe("a differential drive", () => {
  afterEach(() => useRobotStore.setState((s) => ({ config: { ...s.config, drivetrainType: "swerve" } })));

  const p = {
    id: "p", name: "Locked", createdAt: 0, updatedAt: 0,
    waypoints: [{ id: "a", x: 1, y: 1, heading: { fixedRad: 0 } }, { id: "b", x: 4, y: 1, heading: "any" }],
    rotTargets: [marker("l", 1, 0.5, "lock")], constraintZones: [], maxV: 3, maxA: 2, maxC: 2,
  } as unknown as PathProject;

  it("writes no Lock or Key and lists the markers as an issue", () => {
    expect(generatePathCode(p, "java")).toContain(".rotationLock(0.5)");
    expect(pathIssues(p, NO_EFFECTS).some((issue) => issue.id === "locks-ignored")).toBe(false);
    useRobotStore.setState((s) => ({ config: { ...s.config, drivetrainType: "differential" } }));
    for (const lang of ["java", "python", "cpp"] as const) expect(generatePathCode(p, lang)).not.toMatch(/rotation_?[Ll]ock/);
    expect(pathIssues(p, NO_EFFECTS)).toContainEqual({ id: "locks-ignored", message: LOCKS_IGNORED_ISSUE, waypoint: 1, soft: true });
  });

  it.each(["java", "python", "cpp"] as const)("keeps saved Locks and Keys through an unchanged code round trip in %s", (lang) => {
    const both = { ...p, rotTargets: [marker("l", 1, 0.3, "lock"), marker("k", 1, 0.7, "key")] } as PathProject;
    useRobotStore.setState((s) => ({ config: { ...s.config, drivetrainType: "differential" } }));
    const parsed = parsePathCode(generatePathCode(both, lang), lang, { current: both, effects: NO_EFFECTS });
    expect(parsed.ok, JSON.stringify(parsed)).toBe(true);
    if (!parsed.ok) return;
    expect(parsed.doc.rotTargets).toEqual(both.rotTargets);
    useRobotStore.setState((s) => ({ config: { ...s.config, drivetrainType: "swerve" } }));
    const swerve = generatePathCode({ ...both, rotTargets: parsed.doc.rotTargets } as PathProject, lang);
    expect(swerve).toContain(lang === "java" ? ".rotationLock(0.3)" : ".rotation_lock(0.3)");
    expect(swerve).toContain(lang === "java" ? ".rotationKey(0.7)" : ".rotation_key(0.7)");
  });
});

describe("reading code back", () => {
  it.each(["java", "python", "cpp"] as const)("returns each Lock and Key to its saved place in %s", (lang) => {
    const unknown = { id: "u", kind: "spin", segment: 1, at: 0.6, turns: 2 } as unknown as RotTarget;
    const saved = {
      id: "p", name: "Ordered", createdAt: 0, updatedAt: 0,
      waypoints: [{ id: "a", x: 1, y: 1, heading: { fixedRad: 0 } }, { id: "b", x: 4, y: 1, heading: "any" }],
      rotTargets: [marker("k", 1, 0.8, "key"), unknown, marker("l", 1, 0.3, "lock")],
      constraintZones: [], maxV: 3, maxA: 2, maxC: 2,
    } as unknown as PathProject;
    const parsed = parsePathCode(generatePathCode(saved, lang), lang, { current: saved, effects: NO_EFFECTS });
    expect(parsed.ok, JSON.stringify(parsed)).toBe(true);
    if (parsed.ok) expect(parsed.doc.rotTargets).toEqual(saved.rotTargets);
  });
});
