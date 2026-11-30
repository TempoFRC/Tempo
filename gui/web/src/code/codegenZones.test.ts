import { describe, it, expect } from "vitest";
import { generatePathCode } from "./codegen";
import type { PathProject } from "../workspace/projectStore";

/** A 3-waypoint path so chord fractions split into two segments (0->0.5, 0.5->1). */
const basePath = (): PathProject => ({
  id: "p", name: "P", createdAt: 0, updatedAt: 0,
  waypoints: [
    { x: 0, y: 0, heading: { fixedRad: 0 } },
    { x: 4, y: 0, heading: "any" },
    { x: 8, y: 0, heading: "any" },
  ],
  fieldLen: 16.541, fieldWid: 8.069, maxV: 4.5, maxA: 3, maxC: 8,
});

describe("constraint zones lower to per-segment limits", () => {
  it("a zone over the first half caps that segment's max velocity", () => {
    const p = basePath();
    p.constraintZones = [{ id: "z", name: "Slow", startT: 0, endT: 0.5, maxVel: 1.5, maxAccel: null, maxAngVel: null }];
    const code = generatePathCode(p, "java");
    // the capped segment emits .limits(...) with maxVel 1.5.
    expect(code).toContain(".limits(1.5, 3, 8)");
    expect(code).not.toMatch(/constraintZone/i);
  });

  it("emits global segment limits when there are no zones and endVel is 0", () => {
    const code = generatePathCode(basePath(), "java");
    expect(code).toContain(".limits(4.5, 3, 8)");
  });
});

describe("goal end velocity lands in the final segment", () => {
  it("emits endVel as the final TrajectoryConstraints' 5th arg", () => {
    const p = basePath();
    p.endVel = 2;
    const code = generatePathCode(p, "java");
    expect(code).toMatch(/\.limits\(new TrajectoryConstraints\(4\.5, 3, 8, 0, 2\)\)/);
  });

  it("python and cpp forms also carry the end velocity", () => {
    const p = basePath(); p.endVel = 2;
    expect(generatePathCode(p, "python")).toMatch(/TrajectoryConstraints\(4\.5, 3, 8, 0, 2\)/);
    expect(generatePathCode(p, "cpp")).toMatch(/tempo::TrajectoryConstraints\{4\.5, 3, 8, 0, 2\}/);
  });
});
