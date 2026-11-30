// the outline robot code builds from the exported frame and bumpers. The
// expected circumradii are the Python binding's, for the same configs written
// as the robot setup exports them; Java and C++ build the outline the same way.
import { describe, expect, it } from "vitest";
import { DEFAULT_ROBOT, type RobotConfig } from "./robotStore";
import { robotOutline } from "./robotOutline";
import { planningFootprint } from "./planningFootprint";
import { footprintConfigCode } from "./code/robotCodegen";

const robot = (bumper: Partial<RobotConfig["bumper"]>, drivetrain: Partial<RobotConfig["drivetrain"]> = {}): RobotConfig => ({
  ...structuredClone(DEFAULT_ROBOT),
  drivetrain: { ...DEFAULT_ROBOT.drivetrain, ...drivetrain },
  bumper: { ...DEFAULT_ROBOT.bumper, ...bumper },
});
const radius = (config: RobotConfig) => robotOutline(config)!.circumradiusM;

describe("the outline robot code builds", () => {
  it("has the binding's circumradius for square, chamfered and rounded corners", () => {
    expect(radius(robot({}))).toBeCloseTo(Math.hypot(0.413, 0.413), 12);
    expect(radius(robot({ style: "chamfer", chamfer: "4 in" }))).toBeCloseTo(Math.hypot(0.413, 0.311), 12);
    expect(radius(robot({ style: "chamfer", chamfer: "1 in" }))).toBeCloseTo(Math.hypot(0.413, 0.388), 12);
    expect(radius(robot({ style: "round", radius: "1 in" }))).toBeCloseTo(Math.SQRT2 * 0.388 + 0.025, 12);
    expect(radius(robot({ style: "round", radius: "4 in" }))).toBeCloseTo(Math.SQRT2 * 0.311 + 0.102, 12);
  });

  it("follows each side's bumper and each corner's own style", () => {
    const mixed = robot({ back: "2 in", right: "4 in", chamfer: "3 in", radius: "2 in", perCorner: true,
      corners: { fl: "chamfer", fr: "round", bl: "square", br: "chamfer" } }, { length: "28 in" });
    expect(radius(mixed)).toBeCloseTo(Math.hypot(0.3875 + 0.051 / Math.SQRT2, 0.381 + 0.051 / Math.SQRT2), 12);
    // the config these values come from, as the robot setup writes it for Python.
    expect(footprintConfigCode(mixed, "python").replace(/\s+/g, "")).toContain([
      ".with_frame(0.66,0.711)", ".with_bumpers(BumperConfigs()", ".thickness(0.083)", ".back_thickness(0.051)", ".right_thickness(0.102)",
      ".chamfer_corner(Corner.FRONT_LEFT,0.076)", ".round_corner(Corner.FRONT_RIGHT,0.051)",
      ".chamfer_corner(Corner.BACK_RIGHT,0.076)",
    ].join(""));
  });

  it("is inside the planner preview's square-cornered footprint", () => {
    for (const style of ["chamfer", "round"] as const) {
      expect(radius(robot({ style }))).toBeLessThan(planningFootprint(robot({ style }))!.radiusM);
    }
    expect(radius(robot({}))).toBeCloseTo(planningFootprint(robot({}))!.radiusM, 12);
  });

  it("is none where the exported config would not build", () => {
    expect(robotOutline(robot({}, { width: "0 in" }))).toBeNull();
    expect(robotOutline(robot({ left: "-1 in" }))).toBeNull();
    expect(robotOutline(robot({ style: "chamfer", chamfer: "0 in" }))).toBeNull();
    expect(robotOutline(robot({ style: "round", radius: "x" }))).toBeNull();
    // an unused corner size is never written, so it does not matter.
    expect(robotOutline(robot({ chamfer: "0 in", radius: "x" }))).not.toBeNull();
  });
});
