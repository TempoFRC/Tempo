import { describe, expect, it } from "vitest";
import { generatePathCode } from "../../code/codegen";
import { parsePathCode } from "../../code/lowerComposer";
import { pathIssues } from "./pathIssues";
import { legEndsAtRest, tankDropsHeading } from "./tankHeadings";
import { exitHeading } from "../autos/pathRoute";
import type { PathProject } from "../../workspace/projectStore";

const LANGS = ["java", "python", "cpp"] as const;

/** a heading on every waypoint: rolling through 1, stopping at 2, a Face point at 3, the last at 4. */
const TANK: PathProject = { id: "tank", name: "Tank", createdAt: 0, updatedAt: 0, fieldLen: 16, fieldWid: 8, maxV: 3, maxA: 3, maxC: 3,
  waypoints: [
    { id: "w0", x: 1, y: 1, heading: { fixedRad: 0.5 } },
    { id: "w1", x: 3, y: 1, heading: { fixedRad: 0.25 } },
    { id: "w2", x: 5, y: 2, heading: { fixedRad: 1 }, junction: { type: "stop" } },
    { id: "w3", x: 7, y: 2, heading: { facePoint: { x: 9, y: 6 } } },
    { id: "w4", x: 9, y: 3, heading: { fixedRad: -1 } },
  ] };

describe("a differential drivetrain's waypoint headings", () => {
  it("rest only at the last waypoint, a stop, a wait, or a pass at 0% speed", () => {
    const at = (junction: PathProject["waypoints"][number]["junction"]) =>
      legEndsAtRest([TANK.waypoints[0], { ...TANK.waypoints[1], junction }, TANK.waypoints[4]], 1);
    expect(at(undefined)).toBe(false);
    expect(at({ type: "smooth", fraction: 0.5 })).toBe(false);
    expect(at({ type: "smooth", fraction: 0 })).toBe(true);
    expect(at({ type: "stop" })).toBe(true);
    expect(at({ type: "wait", seconds: 1 })).toBe(true);
    expect(TANK.waypoints.map((_, i) => tankDropsHeading(TANK.waypoints, i))).toEqual([false, true, false, true, false]);
  });

  it.each(LANGS)("are kept where a command drives the arrival, since the next leg starts from a stop, in %s", (lang) => {
    const handed: PathProject = { ...TANK, waypoints: TANK.waypoints.map((w, i) => i === 1 ? { ...w, arriveWith: { command: "align" } } : w) };
    expect(legEndsAtRest(handed.waypoints, 1)).toBe(true);
    const code = generatePathCode(handed, lang, undefined, undefined, undefined, { drivetrain: "differential" });
    expect(code).toMatch(/\.to\(3, 1, [^)]*0\.25\)?\)/);
    expect(pathIssues(handed, new Map(), undefined, undefined, undefined, "differential").map((issue) => issue.id)).not.toContain("differential-heading:1");
  });

  it("read a 0% pass-through in code as the stop Tempo makes of it", () => {
    const parsed = parsePathCode("Composer tank = Composer.startAt(new Pose2d(1, 1, 0))\n    .to(3, 1, new Rotation2d(0.25))\n        .arrival(Arrival.through(0))\n    .to(5, 2);",
      "java", { current: { ...TANK, waypoints: [] }, effects: new Map(), drivetrain: "differential" });
    expect(parsed.ok, JSON.stringify(parsed)).toBe(true);
    if (parsed.ok) expect(parsed.doc.waypoints[1]).toMatchObject({ heading: { fixedRad: 0.25 }, junction: { type: "stop" } });
  });

  it("set no exit heading the code leaves out", () => {
    const rolling: PathProject = { ...TANK, waypoints: [TANK.waypoints[0], TANK.waypoints[1], { id: "end", x: 6, y: 1, heading: "any" }] };
    // a swerve ends on waypoint 1's heading; a tank's code never sets it, so the start heading carries through.
    expect(exitHeading(rolling)).toBe(0.25);
    expect(exitHeading(rolling, true)).toBe(0.5);
    // a Face point a tank drops leaves no aim behind it either.
    const facing: PathProject = { ...rolling, waypoints: [rolling.waypoints[0], TANK.waypoints[3], rolling.waypoints[2]] };
    expect(exitHeading(facing)).toBeNull();
    expect(exitHeading(facing, true)).toBe(0.5);
  });

  it.each(LANGS)("are written only where the robot stops in %s", (lang) => {
    const tank = generatePathCode(TANK, lang, undefined, undefined, undefined, { drivetrain: "differential" });
    expect(tank).toContain(".to(3, 1)\n");
    expect(tank).toMatch(/\.to\(5, 2, [^)]*1\)?\)/);
    expect(tank).toMatch(/\.to\(9, 3, [^)]*-1\)?\)/);
    expect(tank).not.toMatch(/aim_?[tT]arget/);
    const swerve = generatePathCode(TANK, lang, undefined, undefined, undefined, { drivetrain: "swerve" });
    expect(swerve).toMatch(/\.to\(3, 1, [^)]*0\.25\)?\)/);
    expect(swerve).toMatch(/aim_?[tT]arget/);
  });

  it.each(LANGS)("keep the headings the code leaves out when that code is read back in %s", (lang) => {
    const code = generatePathCode(TANK, lang, undefined, undefined, undefined, { drivetrain: "differential" });
    const parsed = parsePathCode(code, lang, { current: TANK, effects: new Map(), drivetrain: "differential" });
    expect(parsed.ok, JSON.stringify(parsed)).toBe(true);
    if (parsed.ok) expect(parsed.doc.waypoints.map((w) => w.heading)).toEqual(TANK.waypoints.map((w) => w.heading));
    // read as swerve code, a `.to` with no heading holds.
    const swerve = parsePathCode(code, lang, { current: TANK, effects: new Map(), drivetrain: "swerve" });
    if (swerve.ok) expect(swerve.doc.waypoints[1].heading).toBe("any");
  });

  it("raise an issue for each heading the code leaves out, and none for a swerve", () => {
    const issues = pathIssues(TANK, new Map(), undefined, undefined, undefined, "differential").filter((issue) => issue.id.startsWith("differential-heading"));
    expect(issues).toEqual([
      { id: "differential-heading:1", waypoint: 1, soft: true, message: expect.stringMatching(/accepts a waypoint heading only where the robot stops, since it faces along its path while it moves/) },
      { id: "differential-heading:3", waypoint: 3, soft: true, message: expect.stringMatching(/faces a point/) },
    ]);
    expect(pathIssues(TANK, new Map(), undefined, undefined, undefined, "swerve").filter((issue) => issue.id.startsWith("differential"))).toEqual([]);
  });
});
