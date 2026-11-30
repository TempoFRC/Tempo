import { formatQuantityText, SI_UNITS } from "../../units/measurements";
import { useSettingsStore } from "../settings/settingsStore";
// every coordinate a route is authored with stays on the field, as each
// binding checks it (Composer.requireOnField): the pack's length and width
// from its origin, with the circumradius of the robot's outline as slack.
import { readFileSync } from "node:fs";
import { resolve } from "node:path";
import { afterEach, describe, expect, it } from "vitest";
import { repoRoot } from "../../test/paths";
import type { PathProject } from "../../workspace/projectStore";
import { DEFAULT_ROBOT, useRobotStore, type RobotConfig } from "../robot/robotStore";
import { robotOutline } from "../robot/robotOutline";
import { offFieldAxis, routeFieldBounds } from "./fieldBounds";
import { pathChecks } from "./pathChecks";
import { NO_SENSORS } from "../bindings/sensorLookup";
import { NO_COMMAND_CALLS } from "../bindings/extensionResolve";
import { generatePathCode } from "../../code/codegen";
import { packDocFromGamePack, usePackStore } from "../packs/packStore";
import { CENTER_LEN, CENTER_WID, centerPack } from "../packs/centerPackFixture";

const previousRobot = useRobotStore.getState().config;
afterEach(() => {
  useRobotStore.setState({ config: previousRobot });
  usePackStore.setState(usePackStore.getInitialState(), true);
});

const radius = () => robotOutline(useRobotStore.getState().config)!.circumradiusM;
const path = (waypoints: PathProject["waypoints"]): PathProject => ({
  id: "p", name: "Field Run", createdAt: 0, updatedAt: 0, fieldLen: 16, fieldWid: 8, maxV: 3, maxA: 3, maxC: 3, waypoints,
});
const checks = (p: PathProject) => pathChecks(p, "java", NO_SENSORS, NO_COMMAND_CALLS).filter((check) => check.code === "off-field");

describe("the field a route stays on", () => {
  it("is the field's length and width from its origin, with one robot radius of slack", () => {
    useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT) });
    const bounds = routeFieldBounds({ fieldLen: 16, fieldWid: 8 });
    expect(bounds).toEqual({ lengthM: 16, widthM: 8, slackM: radius(), origin: "alwaysBlue" });
    expect(offFieldAxis(-radius() + 1e-9, 8 + radius() - 1e-9, bounds)).toBeNull();
    expect(offFieldAxis(16 + radius() + 0.01, 4, bounds)).toEqual({ axis: "x", value: 16 + radius() + 0.01 });
    expect(offFieldAxis(4, -radius() - 0.01, bounds)).toEqual({ axis: "y", value: -radius() - 0.01 });
    expect(offFieldAxis(Number.NaN, 4, bounds)).toEqual({ axis: "x", value: Number.NaN });
  });

  it("takes no slack while the robot's dimensions cannot be read", () => {
    useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT), drivetrain: { ...DEFAULT_ROBOT.drivetrain, length: "0 m" } } });
    expect(routeFieldBounds({ fieldLen: 16, fieldWid: 8 }).slackM).toBe(0);
  });
});

describe("a path off the field", () => {
  it("names the waypoint, the axis and the field, and stops export", () => {
    const off = path([{ x: 1, y: 1, heading: { fixedRad: 0 } }, { x: 20, y: 4, heading: "any" }]);
    const [check] = checks(off);
    expect(check).toMatchObject({ path: "waypoints.1", waypoint: 1 });
    expect(formatQuantityText(check.message, SI_UNITS)).toMatch(/^Waypoint 1 is off the field \(x = 20 m\)\. The field is 16 m x 8 m, and the robot refuses a point more than [\d.]+ m, one robot radius, past its edge\.$/);
    expect(() => generatePathCode(off, "java")).toThrow("off the field");
  });

  it("names the start pose", () => {
    const off = path([{ x: -3, y: 1, heading: { fixedRad: 0 } }, { x: 4, y: 4, heading: { fixedRad: 0 } }]);
    expect(checks(off).map(({ path: place, waypoint, message }) => [place, waypoint, formatQuantityText(message, SI_UNITS).split(" is off")[0]])).toEqual([
      ["waypoints.0", 0, "The start pose"],
    ]);
  });

  it("leaves a route on the field alone", () => {
    expect(checks(path([{ x: 0, y: 0, heading: { fixedRad: 0 } }, { x: 16, y: 8, heading: "any" }]))).toEqual([]);
  });
});

describe("the field a route stays on, on a center-origin pack", () => {
  const useCenterPack = () => {
    useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT) });
    const pack = centerPack();
    usePackStore.setState({ packs: { [pack.id]: packDocFromGamePack(pack) }, activePackId: pack.id });
  };
  const halfL = CENTER_LEN / 2, halfW = CENTER_WID / 2;

  it("runs from -L/2 to +L/2 and -W/2 to +W/2, with the same slack", () => {
    useCenterPack();
    const bounds = routeFieldBounds();
    expect(bounds).toEqual({ lengthM: CENTER_LEN, widthM: CENTER_WID, slackM: radius(), origin: "fieldCenter" });
    expect(offFieldAxis(5, -1, bounds)).toBeNull();
    expect(offFieldAxis(-halfL - radius() + 0.05, -halfW - radius() + 0.05, bounds)).toBeNull();
    expect(offFieldAxis(halfL + radius() - 0.05, halfW + radius() - 0.05, bounds)).toBeNull();
    expect(offFieldAxis(-halfL - radius() - 0.05, 0, bounds)).toEqual({ axis: "x", value: -halfL - radius() - 0.05 });
    expect(offFieldAxis(halfL + radius() + 0.05, 0, bounds)).toEqual({ axis: "x", value: halfL + radius() + 0.05 });
    expect(offFieldAxis(0, -halfW - radius() - 0.05, bounds)).toEqual({ axis: "y", value: -halfW - radius() - 0.05 });
    // the far corner of a corner-origin field is off a center-origin one.
    expect(offFieldAxis(CENTER_LEN - 0.5, 1, bounds)).toEqual({ axis: "x", value: CENTER_LEN - 0.5 });
  });

  it("keeps a path through negative coordinates and refuses one past the field's low edge", () => {
    useCenterPack();
    const on = path([{ x: 6, y: 1, heading: { fixedRad: Math.PI } }, { x: 5, y: -1, heading: "any" }, { x: -7, y: -3.5, heading: "any" }]);
    expect(checks(on)).toEqual([]);
    expect(() => generatePathCode(on, "java")).not.toThrow();
    const [check] = checks(path([{ x: 6, y: 1, heading: { fixedRad: 0 } }, { x: -halfL - radius() - 0.05, y: 0, heading: "any" }]));
    expect(check).toMatchObject({ path: "waypoints.1", waypoint: 1 });
    expect(formatQuantityText(check.message, SI_UNITS)).toMatch(/The field is 16\.541 m x 8\.069 m, centered on \(0, 0\), and the robot refuses/);
  });
});

describe("the slack with chamfered or rounded corners", () => {
  // The 0.66 m frame and 0.083 m bumpers place square corners at (+/-0.413, +/-0.413).
  const cases: [string, Partial<RobotConfig["bumper"]>, number][] = [
    ["4 in chamfers", { style: "chamfer", chamfer: "4 in" }, Math.hypot(0.413, 0.311)],
    ["1 in chamfers", { style: "chamfer", chamfer: "1 in" }, Math.hypot(0.413, 0.388)],
    ["1 in rounded corners", { style: "round", radius: "1 in" }, Math.SQRT2 * 0.388 + 0.025],
    ["4 in rounded corners", { style: "round", radius: "4 in" }, Math.SQRT2 * 0.311 + 0.102],
  ];
  const EPS = 1e-6;

  describe.each(cases)("with %s", (_name, bumper, slack) => {
    const use = () => useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT), bumper: { ...DEFAULT_ROBOT.bumper, ...bumper } } });

    it("takes the robot's corner-cut circumradius, as the bindings do", () => {
      use();
      expect(routeFieldBounds({ fieldLen: 16, fieldWid: 8 }).slackM).toBeCloseTo(slack, 12);
    });

    it("keeps a waypoint just inside it and refuses one just past it", () => {
      use();
      const at = (x: number) => path([{ x: 1, y: 1, heading: { fixedRad: 0 } }, { x, y: 4, heading: "any" }]);
      expect(checks(at(-slack + EPS))).toEqual([]);
      expect(checks(at(-slack - EPS)).map((check) => check.path)).toEqual(["waypoints.1"]);
      expect(checks(at(16 + slack - EPS))).toEqual([]);
      expect(checks(at(16 + slack + EPS)).map((check) => check.path)).toEqual(["waypoints.1"]);
    });
  });

  it("refuses a waypoint the square-cornered footprint would have kept", () => {
    useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT), bumper: { ...DEFAULT_ROBOT.bumper, style: "chamfer", chamfer: "4 in" } } });
    const [check] = checks(path([{ x: 1, y: 1, heading: { fixedRad: 0 } }, { x: -0.55, y: 4, heading: "any" }]));
    expect(formatQuantityText(check.message, SI_UNITS)).toContain("more than 0.517 m, one robot radius, past its edge");
  });
});

beforeEach(() => useSettingsStore.setState({ units: "m", angularUnit: "deg", massUnit: "kg" }));

// the route bounds every binding decides from tests/fixtures/api/routeBounds.json.
describe("the shared route bounds cases", () => {
  const table = JSON.parse(readFileSync(resolve(repoRoot, "tests/fixtures/api/routeBounds.json"), "utf8"));
  const size = (pack: string, key: string) => Number((table.packs[pack] as string[]).find((line) => line.startsWith(`${key} =`))!.split("=")[1]);
  for (const row of table.cases) {
    it(row.name, () => {
      const bounds = { lengthM: size(row.pack, "lengthM"), widthM: size(row.pack, "widthM"), slackM: table.robotRadiusM, origin: row.pack };
      const points: [string, [number, number]][] = [["start pose", row.start]];
      if (row.target) points.push(["target", row.target]);
      let refused: string | null = null;
      for (const [what, [x, y]] of points) {
        const off = offFieldAxis(x, y, bounds);
        if (off) { refused = `${what} ${off.axis}`; break; }
      }
      expect(refused).toBe(row.refused);
    });
  }
});
