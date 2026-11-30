import { readFileSync } from "node:fs";
import { resolve } from "node:path";
import { describe, expect, it } from "vitest";
import { repoRoot } from "../../test/paths";
import type { PathProject } from "../../workspace/projectStore";
import { pathInAlliance, pointInAlliance } from "../../planner/allianceFrame";
import { buildRoutedPlanRequest } from "../../planner/buildRoutedPlanRequest";
import { planStampOf } from "../../planner/planStamp";
import { migratePath } from "../../workspace/projectStore";
import { planFlip } from "../autos/flip";
import { automaticTangent, BIAS_ERRORS, BIAS_WARNING, BIAS_WARNING_SHORTENED, BIAS_WARNING_STOP, biasAlongHeading, biasFromHandle, biasHandleEnds, biasHandles, biasTangent, biasVector,
  biasWarningFor, biasWarningWaypoint, BIAS_WARNING_START_LABEL, biasSideUse, biasUse, biasUseText, isBiasShortenedWarning, isBiasWarning, defaultBias, handleBias, MIN_BIAS_REACH_M, MIN_GHOST_REACH_M, planDirectionAt, START_BIAS_DIFFERENTIAL_ISSUE, START_BIAS_HEADING_TOLERANCE, startBiasIssue, validBias,
  waypointBias } from "./bias";
import { toPlanResult } from "../../planner/types";
import { buildPlanRequest } from "../../planner/buildPlanRequest";
import { mirrorPath, mirrorWaypoints } from "./mirrorPath";
import type { Bias, Waypoint } from "./pathEditorStore";

interface BiasFixture {
  warning: string;
  warningStop: string;
  warningShortened: string;
  startLabel: string;
  startHeadingTolerance: number;
  errors: Record<"reach" | "direction", string>;
  cases: { name: string; directionRad: number; reachM: number; bias: [number, number] }[];
  invalid: { directionRad: number | string; reachM: number | string }[];
  route: { startAt: [number, number, number]; legs: { target: [number, number]; headingRad?: number; bias?: { directionRad: number; reachM: number } }[];
    expectedBias: ([number, number] | null)[] };
}
const fixture = JSON.parse(readFileSync(resolve(repoRoot, "tests/fixtures/api/bias.json"), "utf8")) as BiasFixture;
const fixtureNumber = (value: number | string) => typeof value === "number" ? value : Number(value);

const wp = (x: number, y: number, extra: Partial<Waypoint> = {}): Waypoint => ({ x, y, heading: "any", ...extra });
const path = (waypoints: Waypoint[], extra: Partial<PathProject> = {}): PathProject => ({
  id: "p", name: "P", createdAt: 0, updatedAt: 0, fieldLen: 16, fieldWid: 8, maxV: 4, maxA: 3, maxC: 8, waypoints, ...extra,
});
/** the direction a transform of field points gives a bias: map the waypoint and the waypoint plus the vector, then subtract. */
const mappedDirection = (w: { x: number; y: number }, bias: Bias, map: (p: { x: number; y: number }) => { x: number; y: number }) => {
  const [dx, dy] = biasVector(bias);
  const a = map(w), b = map({ x: w.x + dx, y: w.y + dy });
  return Math.atan2(b.y - a.y, b.x - a.x);
};
const sameDirection = (a: number, b: number) => expect(Math.abs(Math.atan2(Math.sin(a - b), Math.cos(a - b)))).toBeLessThan(1e-12);

describe("tests/fixtures/api/bias.json", () => {
  it.each(fixture.cases)("$name serializes as the unit direction times the reach", ({ directionRad, reachM, bias }) => {
    const [dx, dy] = biasVector({ dirRad: directionRad, reachM });
    expect(Math.abs(dx - bias[0])).toBeLessThanOrEqual(1e-12);
    expect(Math.abs(dy - bias[1])).toBeLessThanOrEqual(1e-12);
  });

  it("refuses every invalid bias the core refuses", () => {
    for (const entry of fixture.invalid) {
      expect(validBias({ dirRad: fixtureNumber(entry.directionRad), reachM: fixtureNumber(entry.reachM) })).toBeNull();
    }
  });

  it("refuses with the core's words", () => {
    expect(BIAS_ERRORS).toEqual(fixture.errors);
  });

  it("knows the core's collision warning by its leg number", () => {
    expect(BIAS_WARNING).toBe(fixture.warning);
    expect(BIAS_WARNING_STOP).toBe(fixture.warningStop);
    expect(biasWarningWaypoint(fixture.warningStop.replace("{leg}", "2"))).toBe(2);
    expect(biasWarningWaypoint(fixture.warning.replace("{leg}", "3"))).toBe(3);
    expect(biasWarningWaypoint("Leg 3: narrow span held.")).toBeNull();
  });

  it("tells the shortened-bias warning apart, alone or behind a drive's label", () => {
    const shortened = fixture.warningShortened.replace("{leg}", "3");
    expect(isBiasShortenedWarning(shortened)).toBe(true);
    expect(isBiasShortenedWarning(`Drive 2: ${shortened}`)).toBe(true);
    expect(isBiasShortenedWarning(fixture.warning.replace("{leg}", "3"))).toBe(false);
    expect(isBiasShortenedWarning(`${shortened} More.`)).toBe(false);
  });

  it("tells every bias warning apart from other plan warnings, alone or behind a label", () => {
    for (const warning of [fixture.warning, fixture.warningStop, fixture.warningShortened].map((text) => text.replace("{leg}", "2"))) {
      expect(isBiasWarning(warning)).toBe(true);
      expect(isBiasWarning(`Drive 1: ${warning}`)).toBe(true);
    }
    expect(isBiasWarning("Leg 2: turning in a narrow spot was needed to reach the required heading; the swept footprint is clear.")).toBe(false);
  });

  it("reads how much of a bias the plan used, and why, only where it used less than the stored reach", () => {
    const plan = { ...toPlanResult(new Float64Array(10), 5), biasReaches: [NaN, 0.4, 1, 0], biasReasons: ["", "would hit the hub", "", "would loop back"] };
    expect(biasUse(plan, 1, 1)).toEqual({ usedM: 0.4, reason: "would hit the hub" });
    expect(biasUse(plan, 2, 1)).toBeNull();
    expect(biasUse(plan, 3, 1)).toEqual({ usedM: 0, reason: "would loop back" });
    expect(biasUse(plan, 0, 1)).toBeNull();
    expect(biasUse({ ...plan, biasReasons: undefined }, 1, 1)).toEqual({ usedM: 0.4, reason: "" });
    expect(biasUse(toPlanResult(new Float64Array(10), 5), 1, 1)).toBeNull();
    expect(biasUse(null, 1, 1)).toBeNull();
    expect(biasUseText({ usedM: 0.4, reason: "would hit the hub" })).toBe("Shortened: would hit the hub");
    expect(biasUseText({ usedM: 0, reason: "would hit the bump right" })).toBe("Not used: would hit the bump right");
    expect(biasUseText({ usedM: 0.4, reason: "" })).toBe("Shortened");
  });

  it("reads each side of a bias from the leg on that side", () => {
    const base = toPlanResult(new Float64Array(10), 5);
    const plan = { ...base, biasReaches: [NaN, 0.5, NaN], biasReasons: ["", "would hit the trench right", ""],
      biasSideReaches: [NaN, NaN, 0.5, 2, NaN, NaN], biasSideReasons: ["", "", "would hit the trench right", "", "", ""] };
    // the arriving leg used half a meter; the leaving one all two
    expect(biasSideUse(plan, 1, 2)).toEqual({ behind: { usedM: 0.5, reason: "would hit the trench right" }, ahead: null });
    // a plan with one reach a waypoint marks both ends with it
    expect(biasSideUse({ ...base, biasReaches: [NaN, 0.5, NaN], biasReasons: ["", "x", ""] }, 1, 2))
      .toEqual({ ahead: { usedM: 0.5, reason: "x" }, behind: { usedM: 0.5, reason: "x" } });
    // read for a handle held past the plan: a side kept whole stays whole, a shortened one no longer than the handle
    expect(biasSideUse(plan, 1, 3, true)).toEqual({ behind: { usedM: 0.5, reason: "would hit the trench right" }, ahead: null });
    expect(biasSideUse(plan, 1, 0.3, true)).toEqual({ behind: { usedM: 0.3, reason: "would hit the trench right" }, ahead: null });
    expect(biasSideUse({ ...base, biasReaches: [NaN, 0.5, NaN] }, 1, 2, true)).toEqual({ ahead: null, behind: null });
    expect(biasSideUse(null, 1, 2)).toEqual({ ahead: null, behind: null });
  });

  it("knows the core's shortened-bias warning, and tells a biased start's warning from waypoint 1's", () => {
    expect(BIAS_WARNING_SHORTENED).toBe(fixture.warningShortened);
    expect(BIAS_WARNING_START_LABEL).toBe(fixture.startLabel);
    const leg1 = fixture.warningShortened.replace("{leg}", "1");
    expect(biasWarningWaypoint(leg1)).toBe(1);
    expect([0, 1, 2].map((index) => biasWarningFor(leg1, index))).toEqual([false, true, false]);
    for (const text of [fixture.warning, fixture.warningShortened]) {
      const start = text.replace("Leg {leg}", fixture.startLabel);
      expect([0, 1, 2].map((index) => biasWarningFor(start, index))).toEqual([true, false, false]);
      expect(isBiasWarning(`Drive 1: ${start}`)).toBe(true);
    }
    expect(isBiasShortenedWarning(fixture.warningShortened.replace("Leg {leg}", fixture.startLabel))).toBe(true);
    const leg2 = fixture.warning.replace("{leg}", "2");
    expect([0, 1, 2].map((index) => biasWarningFor(leg2, index))).toEqual([false, false, true]);
  });

  it("sends the route's biases on the targets that carry them", () => {
    const [x, y, heading] = fixture.route.startAt;
    const waypoints = [wp(x, y, { heading: { fixedRad: heading } }), ...fixture.route.legs.map((leg) => wp(leg.target[0], leg.target[1], {
      ...(leg.headingRad === undefined ? {} : { heading: { fixedRad: leg.headingRad } }),
      ...(leg.bias ? { bias: { dirRad: leg.bias.directionRad, reachM: leg.bias.reachM } } : {}),
    }))];
    const request = buildRoutedPlanRequest({ waypoints, maxV: 4, maxA: 3, maxC: 8, drivetrain: 0, angularLimits: { maxAngularVelocityRadS: 0, maxAngularAccelerationRadS2: 0 } });
    request.targets.forEach((target, index) => {
      const expected = fixture.route.expectedBias[index];
      if (expected == null) { expect(target).not.toHaveProperty("bias"); return; }
      expect(Math.abs(target.bias![0] - expected[0])).toBeLessThanOrEqual(1e-12);
      expect(Math.abs(target.bias![1] - expected[1])).toBeLessThanOrEqual(1e-12);
    });
  });
});

describe("bias helpers", () => {
  it("a differential drive sends its bias as a swerve drive does", () => {
    const waypoints = [wp(0, 0, { heading: { fixedRad: 0 } }), wp(3, 1, { bias: { dirRad: 0.5, reachM: 1 } }), wp(6, 0)];
    const request = (drivetrain: number) => buildRoutedPlanRequest({ waypoints, maxV: 4, maxA: 3, maxC: 8, drivetrain, trackM: 0.6,
      angularLimits: { maxAngularVelocityRadS: 0, maxAngularAccelerationRadS2: 0 } });
    expect(request(1).targets.map((target) => target.bias)).toEqual(request(0).targets.map((target) => target.bias));
    expect(request(1).targets[0].bias).toEqual(biasVector({ dirRad: 0.5, reachM: 1 }));
  });


  it("reads a bias on the start waypoint, the direction the first leg leaves it", () => {
    const waypoints = [wp(0, 0, { bias: { dirRad: 1, reachM: 1 } }), wp(3, 0, { bias: { dirRad: 1, reachM: 1 } })];
    expect(waypointBias(waypoints, 0)).toEqual({ dirRad: 1, reachM: 1 });
    expect(waypointBias(waypoints, 1)).toEqual({ dirRad: 1, reachM: 1 });
    expect(waypointBias(waypoints, 2)).toBeNull();
  });

  it("sends the start bias on the routed start and three reaches as the plain preview's start tangent", () => {
    const waypoints = [wp(0, 0, { heading: { fixedRad: 0 }, bias: { dirRad: Math.PI / 2, reachM: 0.5 } }), wp(3, 0), wp(6, 0, { bias: { dirRad: 0, reachM: 1 } })];
    const routed = buildRoutedPlanRequest({ waypoints, maxV: 4, maxA: 3, maxC: 8, angularLimits: { maxAngularVelocityRadS: 0, maxAngularAccelerationRadS2: 0 } });
    expect(routed.start.bias![0]).toBeCloseTo(0, 12);
    expect(routed.start.bias![1]).toBe(0.5);
    expect(routed.targets.map((target) => target.bias)).toEqual([undefined, [1, 0]]);
    const plain = buildPlanRequest({ waypoints, maxV: 4, maxA: 3, maxC: 8, angularLimits: { maxAngularVelocityRadS: 0, maxAngularAccelerationRadS2: 0 } });
    expect(plain.tx[0]).toBeCloseTo(0, 12);
    expect(plain.ty[0]).toBeCloseTo(1.5, 12);
    expect(plain.tx[1]).toBeNaN();
    expect([plain.tx[2], plain.ty[2]]).toEqual([3, 0]);
    expect(biasTangent({ dirRad: 0, reachM: 0.4 })).toEqual([3 * 0.4, 0]);
    const plainStart = buildRoutedPlanRequest({ waypoints: [wp(0, 0), wp(3, 0)], maxV: 4, maxA: 3, maxC: 8,
      angularLimits: { maxAngularVelocityRadS: 0, maxAngularAccelerationRadS2: 0 } });
    expect(plainStart.start).not.toHaveProperty("bias");
  });

  it("shows the start only its leaving handle and the last waypoint only its arriving one", () => {
    expect([0, 1, 2].map((index) => biasHandleEnds(3, index))).toEqual(["ahead", "both", "behind"]);
    expect([0, 1].map((index) => biasHandleEnds(2, index))).toEqual(["ahead", "behind"]);
    expect(biasHandleEnds(1, 0)).toBeNull();
    expect(biasHandleEnds(3, 3)).toBeNull();
  });

  it("a differential drive's start bias lies along its start heading or straight back from it", () => {
    const along = (dirRad: number) => [wp(0, 0, { heading: { fixedRad: 0.5 }, bias: { dirRad, reachM: 1 } }), wp(3, 0)];
    expect(startBiasIssue(along(0.5), true)).toBeNull();
    expect(startBiasIssue(along(0.5 - Math.PI), true)).toBeNull();
    expect(startBiasIssue(along(1), true)).toBe(START_BIAS_DIFFERENTIAL_ISSUE);
    expect(startBiasIssue(along(1), false)).toBeNull();
    // the core's tolerance, so a reverse stored to four decimals freezes
    expect(START_BIAS_HEADING_TOLERANCE).toBe(fixture.startHeadingTolerance);
    expect(startBiasIssue(along(Math.round((0.5 + Math.PI) * 1e4) / 1e4), true)).toBeNull();
    // a drag keeps the heading's own number and the reach along it
    expect(biasAlongHeading({ dirRad: 1, reachM: 2 }, 0.5)).toEqual({ dirRad: 0.5, reachM: 2 * Math.cos(0.5) });
    expect(biasAlongHeading({ dirRad: 3, reachM: 2 }, 0.5)).toEqual({ dirRad: 0.5, reachM: MIN_BIAS_REACH_M });
  });

  it("places the handles one reach either side of the waypoint", () => {
    const { ahead, behind } = biasHandles({ x: 2, y: 3 }, { dirRad: Math.PI / 2, reachM: 0.5 });
    expect(ahead.x).toBeCloseTo(2, 12); expect(ahead.y).toBeCloseTo(3.5, 12);
    expect(behind.x).toBeCloseTo(2, 12); expect(behind.y).toBeCloseTo(2.5, 12);
  });

  it("reads either handle's pointer as one linked direction and reach", () => {
    const w = { x: 2, y: 3 };
    expect(biasFromHandle(w, "ahead", 3, 4)).toEqual({ dirRad: Math.PI / 4, reachM: Math.SQRT2 });
    // the behind handle points against the direction.
    const behind = biasFromHandle(w, "behind", 1, 2);
    expect(behind.dirRad).toBeCloseTo(Math.PI / 4, 12);
    expect(behind.reachM).toBeCloseTo(Math.SQRT2, 12);
    expect(biasFromHandle(w, "ahead", 2, 3)).toEqual({ dirRad: 0, reachM: MIN_BIAS_REACH_M });
  });

  it("with no plan, sits at the core's automatic tangent: a third of it out along it", () => {
    const points = [{ x: 0, y: 0 }, { x: 2, y: 1 }, { x: 4, y: 0 }];
    // interior: half the chord through the neighbors, (2, 0), a reach of 2/3
    expect(automaticTangent(points, 1)).toEqual([2, 0]);
    const bias = defaultBias(points, 1);
    expect(bias.dirRad).toBeCloseTo(0, 12);
    expect(bias.reachM).toBe(0.67);
    // start: the chord to the next waypoint; end: the chord from the one before
    expect(defaultBias(points, 0)).toEqual({ dirRad: Math.atan2(1, 2), reachM: 0.75 });
    expect(defaultBias(points, 2)).toEqual({ dirRad: Math.atan2(-1, 2), reachM: 0.75 });
    // a tangent longer than the shorter neighboring chord is cut to it
    expect(automaticTangent([{ x: 0, y: 0 }, { x: 1, y: 0 }, { x: 9, y: 0 }], 1)).toEqual([1, 0]);
    expect(defaultBias([{ x: 0, y: 0 }, { x: 0.1, y: 0 }], 1).reachM).toBe(MIN_GHOST_REACH_M);
  });

  it("with a plan made from the current inputs, points where that plan travels at the waypoint", () => {
    // a plan that leaves (0, 0) and passes (2, 1) heading straight up, at a time stamped for each waypoint
    const flat: number[] = [];
    for (let i = 0; i <= 20; i++) flat.push(i * 0.1, 2, 1 + 0.05 * (i - 10), 0, 1);
    flat[1] = 0; flat[2] = 0;
    const plan = toPlanResult(new Float64Array(flat), 5, new Float64Array([0, 1, 2]));
    const points = [{ x: 0, y: 0 }, { x: 2, y: 1 }, { x: 2, y: 1.5 }];
    expect(planDirectionAt(plan, points, 1)).toBeCloseTo(Math.PI / 2, 12);
    const bias = defaultBias(points, 1, plan);
    expect(bias.dirRad).toBeCloseTo(Math.PI / 2, 12);
    expect(bias.reachM).toBe(defaultBias(points, 1).reachM);
    // a plan that never moves names no direction, and the automatic one stands
    const still = toPlanResult(new Float64Array([0, 2, 1, 0, 0, 1, 2, 1, 0, 0]), 5);
    expect(defaultBias(points, 1, still)).toEqual(defaultBias(points, 1));
  });

  it("replans when the bias changes", () => {
    const stamp = (waypoints: Waypoint[]) => planStampOf({ waypoints, rotTargets: [], maxV: 4, maxA: 3, maxC: 8, packStamp: "none", footprintStamp: "f", drivetrain: "swerve" });
    const plain = stamp([wp(0, 0), wp(3, 0)]);
    const biased = stamp([wp(0, 0), wp(3, 0, { bias: { dirRad: 0.5, reachM: 1 } })]);
    expect(biased).not.toBe(plain);
    expect(stamp([wp(0, 0), wp(3, 0, { bias: { dirRad: 0.5, reachM: 1.5 } })])).not.toBe(biased);
  });

  it("keeps a start bias and drops one the core rejects when a path loads", () => {
    const loaded = migratePath(path([wp(0, 0, { bias: { dirRad: 1, reachM: 1 } }), wp(3, 0, { bias: { dirRad: 1, reachM: 0.0001 } }),
      wp(6, 0, { bias: { dirRad: 1, reachM: 2 } })]));
    expect(loaded.waypoints.map((w) => w.bias)).toEqual([{ dirRad: 1, reachM: 1 }, undefined, { dirRad: 1, reachM: 2 }]);
    expect(migratePath(loaded)).toBe(loaded);
  });
});

describe("mirror, flip and alliance frame", () => {
  const bias: Bias = { dirRad: 0.5235987755982988, reachM: 0.8 };
  const route = path([wp(1, 1, { heading: { fixedRad: 0 }, bias: { dirRad: 0.25, reachM: 0.7 } }), wp(5, 3, { bias }), wp(8, 6, { bias: { dirRad: 2.5, reachM: 0.5 } })]);

  it("mirroring a path reflects its bias directions and keeps their reach", () => {
    const mirrored = mirrorPath(route);
    route.waypoints.forEach((w, index) => {
      const next = mirrored.waypoints[index];
      if (!w.bias) { expect(next.bias).toBeUndefined(); return; }
      sameDirection(next.bias!.dirRad, mappedDirection(w, w.bias, (p) => ({ x: p.x, y: 8 - p.y })));
      expect(next.bias!.reachM).toBe(w.bias.reachM);
      expect([next.x, next.y]).toEqual([w.x, 8 - w.y]);
    });
    expect(mirrorWaypoints(route, [1]).waypoints[1].bias).toEqual({ dirRad: -bias.dirRad, reachM: 0.8 });
  });

  it("a flipped drive step's copy carries the reflected bias", () => {
    let n = 0;
    const result = planFlip({ root: { kind: "group", id: "root", type: "sequence", children: [{ kind: "composer", id: "s1", composerId: "p" }] },
      paths: { p: route }, pack: null, now: 1, newId: () => `copy-${++n}` }, null);
    expect(result.created[0].waypoints[1].bias).toEqual({ dirRad: -bias.dirRad, reachM: 0.8 });
  });

  it.each(["rotational", "mirror"] as const)("the other alliance's %s frame turns a bias as a vector", (symmetry) => {
    const geometry = { fieldLen: 16, fieldWid: 8, symmetry };
    const red = pathInAlliance({ ...route, origin: "blue" }, "red", geometry);
    route.waypoints.forEach((w, index) => {
      if (!w.bias) return;
      const moved = red.waypoints[index].bias!;
      sameDirection(moved.dirRad, mappedDirection(w, w.bias, (p) => pointInAlliance(p, "blue", "red", geometry)));
      expect(moved.reachM).toBe(w.bias.reachM);
    });
    // the routed request carries the bias in the frame of the target's own x and y.
    const request = buildRoutedPlanRequest({ ...red, waypoints: red.waypoints, maxV: 4, maxA: 3, maxC: 8,
      angularLimits: { maxAngularVelocityRadS: 0, maxAngularAccelerationRadS2: 0 } });
    const [dx, dy] = biasVector(bias);
    const a = pointInAlliance({ x: 5, y: 3 }, "blue", "red", geometry), b = pointInAlliance({ x: 5 + dx, y: 3 + dy }, "blue", "red", geometry);
    expect(request.targets[0].x).toBeCloseTo(a.x, 12);
    expect(request.targets[0].bias![0]).toBeCloseTo(b.x - a.x, 12);
    expect(request.targets[0].bias![1]).toBeCloseTo(b.y - a.y, 12);
  });
});

describe("handleBias", () => {
  const waypoints: Waypoint[] = [
    { x: 0, y: 0, heading: { fixedRad: 0 } },
    { x: 2, y: 0, heading: "any" },
    { x: 4, y: 0, heading: "any", bias: { dirRad: 1, reachM: 0.3 } },
  ];
  it("shows a waypoint's own bias, or its default marked ghost, the start's too", () => {
    expect(handleBias(waypoints, 0)).toEqual({ bias: defaultBias(waypoints, 0), ghost: true });
    expect(handleBias([{ ...waypoints[0], bias: { dirRad: 0.2, reachM: 0.4 } }, ...waypoints.slice(1)], 0)).toEqual({ bias: { dirRad: 0.2, reachM: 0.4 }, ghost: false });
    expect(handleBias(waypoints, 1)).toEqual({ bias: defaultBias(waypoints, 1), ghost: true });
    expect(handleBias(waypoints, 2)).toEqual({ bias: { dirRad: 1, reachM: 0.3 }, ghost: false });
    expect(handleBias(waypoints, 3)).toBeNull();
    expect(waypoints[1]).not.toHaveProperty("bias");
    expect(handleBias(waypoints.slice(0, 1), 0)).toBeNull();
  });

  it("a differential drive's start ghost lies along its start heading", () => {
    const tank: Waypoint[] = [{ x: 0, y: 0, heading: { fixedRad: 0.3 } }, { x: 2, y: 2, heading: "any" }];
    expect(handleBias(tank, 0, { differential: true })!.bias.dirRad).toBeCloseTo(0.3, 12);
    expect(handleBias(tank, 0)!.bias.dirRad).toBeCloseTo(Math.PI / 4, 12);
  });
});
