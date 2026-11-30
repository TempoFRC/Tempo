import { beforeEach, describe, expect, it } from "vitest";
import { bindRobotConstant, clearRobotConstant, isRobotConstantExpression,
  normalizeRobotConstantBindings, ROBOT_CONSTANT_FIELDS, robotConstantExpression } from "./constantBindings";
import { DEFAULT_ROBOT, migrateRobot, useRobotStore } from "./robotStore";

describe("robot constant references", () => {
  beforeEach(() => {
    localStorage.clear();
    useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT), hydrated: false });
  });

  it.each([
    "frc.robot.DriveConstants.robotMassKg",
    "(frc.robot.DriveConstants.massPounds * 0.45359237)",
    "-frc.robot.DriveConstants.trackWidth / 2.0",
    "frc.robot.DriveConstants.mass.in(edu.wpi.first.units.Units.Kilograms)",
    "frc.robot.DriveConstants.speed.in(org.wpilib.units.Units.MetersPerSecond)",
    "(frc.robot.DriveConstants.length - frc.robot.DriveConstants.frame) / 2",
  ])("accepts safe numeric source expression %s", (expression) => {
    expect(isRobotConstantExpression(expression)).toBe(true);
  });

  it.each([
    "54", "", "DriveConstants.getMass()", "frc.robot.C.mass; System.exit(0)",
    "frc.robot.C.mass++", "frc.robot.C.mass++ + 1", "--frc.robot.C.mass", "frc.robot.C.mass = 54",
    "frc.robot.C.mass/*comment*/", "frc.robot.C.mass // comment", "new frc.robot.C()",
    "frc.robot.C.mass.in(frc.robot.CustomUnits.Kilograms)", "frc.robot.C.mass.in(edu.wpi.first.units.Units.Pounds)",
    "frc.robot.C.mass +", "frc.robot.C.mass)",
    "frc.robot.C.mass + 1e999", "frc.robot.C.\\u0061", "frc.robot.C.mass\n.other()",
  ])("rejects executable or malformed text %s", (expression) => {
    expect(isRobotConstantExpression(expression)).toBe(false);
  });

  it("binds SI mass without mutating the source and clears only its reference", () => {
    const original = structuredClone(DEFAULT_ROBOT);
    const reference = { expression: "(frc.robot.C.massLb * 0.45359237)", value: 56.69904625 };
    const bound = bindRobotConstant(original, "mass", reference);
    expect(original.mass).toBe("54 kg");
    expect(bound.mass).toBe("56.699 kg");
    expect(robotConstantExpression(bound, "mass", "java", "56.699")).toContain("Math.abs((double) ((frc.robot.C.massLb * (45359237d / 100000000d)))) * 1000");
    expect(robotConstantExpression(bound, "mass", "cpp", "56.699")).toBe("56.699");
    expect(clearRobotConstant(bound, "mass")).toMatchObject({ mass: bound.mass, constantBindings: undefined });
  });

  it("applies shared gearing and wheel bindings to every module and detaches any mismatch", () => {
    let config = bindRobotConstant(DEFAULT_ROBOT, "gearing", { expression: "frc.robot.C.ratio", value: 6.75 });
    config = bindRobotConstant(config, "wheelRadius", { expression: "frc.robot.C.radius", value: 0.05715 });
    expect(config.modules.map((module) => [module.gearing, module.wheel])).toEqual(Array(4).fill(["6.75", "0.0572 m"]));
    useRobotStore.getState().setRobot(config);
    useRobotStore.getState().setRobot({ modules: config.modules.map((module, index) => index === 3 ? { ...module, gearing: "7" } : module) });
    expect(useRobotStore.getState().config.constantBindings?.gearing).toBeUndefined();
    expect(useRobotStore.getState().config.constantBindings?.wheelRadius).toBeDefined();
  });

  it("retains equivalent units but drops references when manual values change", () => {
    useRobotStore.getState().setRobot(bindRobotConstant(DEFAULT_ROBOT, "mass", { expression: "frc.robot.C.mass", value: 54 }));
    useRobotStore.getState().setRobot({ mass: "54000 g" });
    expect(useRobotStore.getState().config.constantBindings?.mass).toBeDefined();
    useRobotStore.getState().setRobot({ mass: "60 kg" });
    expect(useRobotStore.getState().config.constantBindings).toBeUndefined();
  });

  it("selects custom angular and grip sources for explicitly bound constants", () => {
    const config = bindRobotConstant(bindRobotConstant(DEFAULT_ROBOT, "cof", { expression: "frc.robot.C.cof", value: 2 }),
      "maxAngularVelocityRadS", { expression: "frc.robot.C.omega", value: 0 });
    expect(config.autoCof).toBe(false);
    expect(config.autoAngularLimits?.velocity).toBe(false);
    expect(config.autoAngularLimits?.acceleration).toBe(true);
    expect(robotConstantExpression(config, "maxAngularVelocityRadS", "java", "0")).toBe("frc.robot.C.omega");
  });

  it("hydrates only matching finite fields with safe expressions", () => {
    const config = { ...DEFAULT_ROBOT, constantBindings: {
      mass: { expression: "frc.robot.C.mass", value: 54 },
      cof: { expression: "frc.robot.C.cof", value: 9 },
      slip: { expression: "System.exit(0)", value: 80 },
      frameLength: { expression: "frc.robot.C.length", value: Infinity },
      unrelated: { expression: "frc.robot.C.other", value: 1 },
    } };
    const migrated = migrateRobot(config);
    expect(migrated.constantBindings).toEqual({ mass: config.constantBindings.mass });
    expect(normalizeRobotConstantBindings([], config)).toBeUndefined();
    expect(() => bindRobotConstant(config, "mass", { expression: "frc.robot.C.mass", value: -1 })).toThrow();
  });

  it("rounds sub-millimeter signed positions to zero and retains their bindings", () => {
    const config = bindRobotConstant(DEFAULT_ROBOT, "module.FL.y", { expression: "frc.robot.C.y", value: -1e-7 });
    expect(config.modules[0].y).toBe("0 m");
    expect(config.constantBindings?.["module.FL.y"]).toBeDefined();
    expect(ROBOT_CONSTANT_FIELDS.find((field) => field.key === "momentOfInertiaKgM2")?.hint).toContain("no direct MOI");
  });
});
