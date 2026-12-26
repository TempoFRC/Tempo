import { formatQuantityText, SI_UNITS } from "../../units/measurements";
import { readFileSync } from "node:fs";
import { resolve } from "node:path";
import { beforeAll, describe, it, expect } from "vitest";
import { differentialDepartureIssues, pathIssues, START_HEADING_ISSUE, isFixedHeading } from "./pathIssues";
import { wasmPackageDir } from "../../test/paths";
import { buildRoutedPlanRequest } from "../../planner/buildRoutedPlanRequest";
import { takePreview } from "../../planner/plannerWorker";
import { toPlanResult, type PlanResult } from "../../planner/types";
import { withJunctionHolds } from "../../planner/junctionHolds";
import type { PathProject } from "../../workspace/projectStore";
import type { Waypoint } from "./pathEditorStore";
import { buildSensorLookup } from "../bindings/sensorLookup";
import { buildCommandCallMap } from "../bindings/extensionResolve";

const NO_EFFECTS = new Map();
const path = (waypoints: Waypoint[]): PathProject => ({
  id: "p", name: "Depot Run", createdAt: 0, updatedAt: 0,
  waypoints, fieldLen: 16.541, fieldWid: 8.069, maxV: 4.5, maxA: 3, maxC: 8.1,
});

describe("pathIssues", () => {
  it("advises when a leg aims over the whole leg twice, which writes two aimTarget(point) calls", () => {
    const aim = (id: string, at: number) => ({ id, kind: "aim" as const, segment: 1, at, until: 1, aimX: 4, aimY: 4 });
    const doc = (heading: Waypoint["heading"], rotTargets: PathProject["rotTargets"]): PathProject =>
      ({ ...path([{ x: 1, y: 1, heading: { fixedRad: 0 } }, { x: 3, y: 1, heading }]), rotTargets });
    const issue = (p: PathProject) => pathIssues(p, NO_EFFECTS).filter((i) => i.id.startsWith("whole-leg-aim"));
    expect(issue(doc({ facePoint: { x: 6, y: 6 } }, [aim("a", 0)]))).toEqual([{ id: "whole-leg-aim:1", waypoint: 1, soft: true,
      message: expect.stringMatching(/^The way to Waypoint 1 aims at a point the whole way 2 times, its Aim target heading included\. Each replaces the one before it/) }]);
    expect(issue(doc("any", [aim("a", 0), aim("b", 0)]))).toHaveLength(1);
    // one whole-leg aim, an aim that starts later, or `(0, point)` beside a fixed heading replace nothing.
    expect(issue(doc({ facePoint: { x: 6, y: 6 } }, [aim("a", 0.2)]))).toEqual([]);
    expect(issue(doc({ fixedRad: 1 }, [aim("a", 0), aim("b", 0)]))).toEqual([]);
    expect(issue(doc("any", [aim("a", 0)]))).toEqual([]);
  });


  it("names each leg whose rotation markers a differential drivetrain cannot follow", () => {
    const doc: PathProject = { ...path([{ x: 1, y: 1, heading: { fixedRad: 0 } }, { x: 3, y: 1, heading: "any" },
      { x: 5, y: 1, heading: { facePoint: { x: 6, y: 6 } } }, { x: 7, y: 1, heading: "any" }]),
    rotTargets: [
      { id: "r", kind: "angle", segment: 1, at: 0.5, rad: 1 },
      { id: "a", kind: "aim", segment: 1, at: 0.2, until: 0.6, aimX: 4, aimY: 4 },
      { id: "b", kind: "aim", segment: 3, at: 0, until: 1, aimX: 4, aimY: 4 },
    ] };
    expect(pathIssues(doc, NO_EFFECTS).filter((issue) => issue.id.startsWith("differential"))).toEqual([]);
    const issues = pathIssues(doc, NO_EFFECTS, undefined, undefined, undefined, "differential").filter((issue) => issue.id.startsWith("differential"));
    expect(issues).toEqual([
      { id: "differential-rotation:1", waypoint: 1, message: expect.stringMatching(/^The way to Waypoint 1 has 1 rotation target and 1 aim, which a differential drivetrain cannot follow/) },
      { id: "differential-rotation:3", waypoint: 3, message: expect.stringMatching(/^The way to Waypoint 3 has 1 aim, .*Remove it in Code/) },
      { id: "differential-heading:2", waypoint: 2, soft: true, message: expect.stringMatching(/^Waypoint 2 faces a point, .*leaves the heading out/) },
    ]);
    expect(issues.filter((issue) => issue.id.startsWith("differential-rotation")).every((issue) => !issue.soft)).toBe(true);
  });


  it("is quiet for a plain path with a fixed start heading", () => {
    expect(pathIssues(path([{ x: 1, y: 1, heading: { fixedRad: 0 } }, { x: 2, y: 2, heading: "any" }]), NO_EFFECTS)).toEqual([]);
  });

  it("is quiet for an empty path", () => {
    expect(pathIssues(path([]), NO_EFFECTS)).toEqual([]);
  });

  it("advises a fixed start heading, softly, on the start waypoint", () => {
    const issues = pathIssues(path([{ x: 1, y: 1, heading: "any" }, { x: 2, y: 2, heading: "any" }]), NO_EFFECTS);
    expect(issues).toEqual([{ id: "start-heading", message: START_HEADING_ISSUE, waypoint: 0, soft: true }]);
    expect(isFixedHeading("any")).toBe(false);
    expect(isFixedHeading({ fixedRad: 1 })).toBe(true);
  });

  it("reports an option the emitter refuses, once, on the leg that carries it", () => {
    const issues = pathIssues(path([
      { x: 1, y: 1, heading: { fixedRad: 0 } },
      { x: 2, y: 2, heading: "any" },
      { x: 3, y: 3, heading: "any", keepIn: { kind: "near", id: "wing", distM: 1 } },
    ]), NO_EFFECTS);
    expect(issues).toHaveLength(1);
    expect(issues[0].soft).toBeUndefined();
    expect(issues[0].waypoint).toBe(2);
    expect(issues[0].message).toMatch(/zone or a region/);
  });

  it("reads the waypoint number out of the emitter's own message", () => {
    const issues = pathIssues(path([
      { x: 1, y: 1, heading: { fixedRad: 0 } },
      { x: 2, y: 2, heading: "any", crossings: [{ terrainId: "bump", allowanceM: -1 }] },
    ]), NO_EFFECTS);
    expect(issues).toHaveLength(1);
    expect(issues[0].message).toMatch(/^Waypoint 1 crossing 1/);
    expect(issues[0].waypoint).toBe(1);
  });

  it("points an unsafe end condition at the leg that carries it", () => {
    const issues = pathIssues(path([
      { x: 1, y: 1, heading: { fixedRad: 0 } },
      { x: 2, y: 2, heading: "any" },
      { x: 3, y: 3, heading: "any", until: "has piece" },
    ]), NO_EFFECTS);
    expect(issues).toHaveLength(1);
    expect(issues[0].message).toMatch(/identifier 'has piece'/);
    expect(issues[0].waypoint).toBe(2);
  });

  it("points an unsafe failure command at the leg that carries it", () => {
    const issues = pathIssues(path([
      { x: 1, y: 1, heading: { fixedRad: 0 } },
      { x: 2, y: 2, heading: "any", failCase: { timeoutSec: 2, command: "back-up" } },
    ]), NO_EFFECTS);
    expect(issues).toHaveLength(1);
    expect(issues[0].message).toMatch(/identifier 'back-up'/);
    expect(issues[0].waypoint).toBe(1);
  });

  it("leaves a path-wide refusal without a waypoint", () => {
    const issues = pathIssues({ ...path([{ x: 1, y: 1, heading: { fixedRad: 0 } }, { x: 2, y: 2, heading: "any" }]),
      origin: "purple" as unknown as PathProject["origin"] }, NO_EFFECTS);
    expect(issues).toHaveLength(1);
    expect(issues[0].message).toMatch(/origin/);
    expect(issues[0].waypoint).toBeUndefined();
    expect(issues[0].soft).toBeUndefined();
  });

  it("points a leg whose sensor is not in Sensors at that leg, once", () => {
    const issues = pathIssues(path([
      { x: 1, y: 1, heading: { fixedRad: 0 } },
      { x: 2, y: 2, heading: "any", untilSensor: "gone" },
    ]), NO_EFFECTS, buildSensorLookup([]), "java");
    expect(issues).toHaveLength(1);
    expect(issues[0].message).toMatch(/^Waypoint 1 ends early on a sensor that is not in Sensors/);
    expect(issues[0].waypoint).toBe(1);
  });

  it("checks a sensor's code name in the export language only", () => {
    const sensors = buildSensorLookup([{ id: "full", label: "Hopper full", codeRefs: { java: "hopperFull", python: "", cpp: "hopper.full" } }]);
    const legs = path([{ x: 1, y: 1, heading: { fixedRad: 0 } }, { x: 2, y: 2, heading: "any", untilSensor: "full" }]);
    expect(pathIssues(legs, NO_EFFECTS, sensors, "java")).toEqual([]);
    const python = pathIssues(legs, NO_EFFECTS, sensors, "python");
    expect(python).toHaveLength(1);
    expect(python[0].message).toBe("Waypoint 1: The sensor Hopper full has no Python code name. Set it in Sensors to export Python code.");
    expect(python[0].waypoint).toBe(1);
    expect(pathIssues(legs, NO_EFFECTS, sensors, "cpp")[0].message).toMatch(/Hopper full has a C\+\+ code name that isn't usable/);
  });

  it("lists a name one language reserves for the export language only, once, on its leg", () => {
    const legs = path([{ x: 1, y: 1, heading: { fixedRad: 0 } }, { x: 2, y: 2, heading: "any", until: "def" }]);
    expect(pathIssues(legs, NO_EFFECTS, undefined, "java")).toEqual([]);
    expect(pathIssues(legs, NO_EFFECTS, undefined, "python")).toEqual([{
      id: "check:p:unsafe-name:waypoints.1.until:python", waypoint: 1, path: "waypoints.1.until",
      message: "Waypoint 1: Unsafe end-when predicate identifier 'def' for Python code generation. It is a reserved word in Python.",
    }]);
  });

  it("names the field a check's problem is in: a waypoint's position", () => {
    const issues = pathIssues(path([
      { x: 1, y: 1, heading: { fixedRad: 0 } },
      { x: 30, y: 2, heading: { fixedRad: 0 } },
    ]), NO_EFFECTS);
    expect(issues.map(({ path: place, waypoint, message }) => [place, waypoint, formatQuantityText(message, SI_UNITS).split(" is off")[0]])).toEqual([
      ["waypoints.1", 1, "Waypoint 1"],
    ]);
  });

  it("reads a command's method call as its code, the way the Code view writes it", () => {
    const legs = path([{ x: 1, y: 1, heading: { fixedRad: 0 } },
      { x: 2, y: 2, heading: "any", events: [{ id: "e", name: "score high", phase: "after" }] }]);
    const calls = buildCommandCallMap([{ id: "score", label: "score high", codeRefs: { java: "score()", python: "", cpp: "" } }]);
    expect(pathIssues(legs, NO_EFFECTS, undefined, "java", calls)).toEqual([]);
    expect(pathIssues(legs, NO_EFFECTS, undefined, "python", calls)).toHaveLength(1);
    expect(pathIssues(legs, NO_EFFECTS, undefined, "cpp", calls)).toEqual([]);
  });

  it("points an unsafe command name at the leg that uses it", () => {
    const issues = pathIssues(path([
      { x: 1, y: 1, heading: { fixedRad: 0 } },
      { x: 2, y: 2, heading: "any", events: [{ id: "e", name: "score high", phase: "after" }] },
    ]), NO_EFFECTS);
    expect(issues).toHaveLength(1);
    expect(issues[0].waypoint).toBe(1);
  });
});

describe("differentialDepartureIssues", () => {
  let wasm: typeof import("@pkg/wasm.js");
  const OPEN_FIELD = '[meta]\nname = "Open"\nyear = 2026\nversion = 1\n[field]\nlengthM = 16\nwidthM = 8\norigin = "alwaysBlue"\nsymmetry = "none"\n';
  const DEG = Math.PI / 180;
  const DEGREES = { units: "m", angularUnit: "deg" } as const;

  beforeAll(async () => {
    wasm = await import("@pkg/wasm.js");
    wasm.initSync({ module: readFileSync(resolve(wasmPackageDir, "wasm_bg.wasm")) });
  });

  /** the routed preview the Paths screen draws, planned by the real core. */
  function plan(waypoints: Waypoint[], drivetrain: 0 | 1 = 1): PlanResult {
    const handle = new wasm.PackHandle(OPEN_FIELD, 0.3);
    try {
      const request = buildRoutedPlanRequest({ waypoints, maxV: 3, maxA: 3, maxC: 5, drivetrain, trackM: 0.6, obstacleMarginM: 0.1 });
      const result = takePreview(wasm.plan_preview_routed_with_waypoints(handle, JSON.stringify(request)));
      return withJunctionHolds(toPlanResult(result.samples, undefined, result.waypointTimes, result.waypointHeadings), waypoints);
    } finally {
      handle.free();
    }
  }
  const issues = (waypoints: Waypoint[], drivetrain: 0 | 1 = 1) => differentialDepartureIssues(waypoints, plan(waypoints, drivetrain));
  const start = (heading = 0, more: Partial<Waypoint> = {}): Waypoint => ({ x: 2, y: 1.5, heading: { fixedRad: heading }, ...more });
  const corner = (junction: Waypoint["junction"], more: Partial<Waypoint> = {}): Waypoint[] =>
    [start(), { x: 4, y: 1.5, heading: "any", junction, ...more }, { x: 4, y: 3.5, heading: "any" }];

  it("names the heading to start at when the path leaves the start off the robot's heading", () => {
    const waypoints: Waypoint[] = [start(), { x: 3, y: 2.5, heading: "any" }, { x: 5, y: 2.5, heading: "any" }];
    const found = issues(waypoints);
    expect(found).toEqual([{ id: "differential-departure:0", waypoint: 0, soft: true, message: expect.anything() }]);
    expect(formatQuantityText(found[0].message, DEGREES)).toBe("The robot starts 45° off its path. A differential drivetrain does not turn in place, "
      + "so it swings off the line as it starts. Set the start heading to 45°.");
    expect(formatQuantityText(found[0].message, SI_UNITS)).toMatch(/starts 0\.785 rad off .*start heading to 0\.785 rad\.$/);
    // the heading it names starts the robot along its path.
    expect(issues([start(45 * DEG), ...waypoints.slice(1)])).toEqual([]);
  });

  it("is quiet within 5 degrees, and for a leg the robot backs along its heading", () => {
    expect(issues([start(), { x: 4, y: 1.5 + 2 * Math.tan(3 * DEG), heading: "any" }])).toEqual([]);
    expect(issues([start(), { x: 4, y: 1.5 + 2 * Math.tan(8 * DEG), heading: "any" }])).toHaveLength(1);
    expect(issues([start(), { x: 0.5, y: 1.5, heading: "any" }])).toEqual([]);
    // backing out 30 degrees off the heading's reverse names the heading that backs straight out.
    const backing = issues([start(), { x: 2 - 2 * Math.cos(30 * DEG), y: 1.5 - 2 * Math.sin(30 * DEG), heading: "any" }]);
    expect(backing.map((issue) => formatQuantityText(issue.message, DEGREES))).toEqual([expect.stringMatching(/starts 30° off .*start heading to 30°\.$/)]);
  });

  it("is quiet where a start bias along the heading sets the way the path leaves", () => {
    expect(issues([start(0, { bias: { dirRad: 0, reachM: 0.8 } }), { x: 3.5, y: 3, heading: "any" }])).toEqual([]);
  });

  it.each([
    ["stops", { type: "stop" }],
    ["waits", { type: "wait", seconds: 0.5 }],
  ] as const)("names a waypoint the robot %s at facing off the path it leaves on", (_kind, junction) => {
    const found = issues(corner(junction));
    expect(found).toEqual([{ id: "differential-departure:1", waypoint: 1, soft: true, message: expect.anything() }]);
    expect(formatQuantityText(found[0].message, DEGREES)).toBe("The robot stops at Waypoint 1 facing 90° off the path it leaves on. "
      + "A differential drivetrain does not turn in place, so it swings off the line as it leaves. Add a Bias at Waypoint 1 so the path leaves the way it arrives.");
  });

  it("is quiet at a stop the path leaves the way it arrives, or straight back, and where the robot drives through", () => {
    expect(issues(corner({ type: "stop" }, { bias: { dirRad: 0, reachM: 0.5 } }))).toEqual([]);
    expect(issues([start(), { x: 4, y: 1.5, heading: "any", junction: { type: "stop" } }, { x: 2.5, y: 1.5, heading: "any" }])).toEqual([]);
    expect(issues(corner(null))).toEqual([]);
  });

  it("is quiet for a swerve plan, and without a plan for these waypoints", () => {
    const waypoints: Waypoint[] = [start(), { x: 3, y: 2.5, heading: "any", junction: { type: "stop" } }, { x: 5, y: 2.5, heading: "any" }];
    expect(issues(waypoints)).toHaveLength(2);
    expect(issues(waypoints, 0)).toEqual([]);
    expect(differentialDepartureIssues(waypoints, null)).toEqual([]);
    expect(differentialDepartureIssues([...waypoints, { x: 6, y: 3.5, heading: "any" }], plan(waypoints))).toEqual([]);
  });
});
