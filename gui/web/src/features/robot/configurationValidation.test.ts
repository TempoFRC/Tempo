import { quantizeDocument } from "../../units/documentPrecision";
import { describe, expect, it } from "vitest";
import { configurationIssue } from "./configurationValidation";
import { DEFAULT_ROBOT, type RobotConfig } from "./robotStore";
import { deriveConstraints, modulesHaveDifferentHardware } from "./deriveConstraints";
import { robotConfigCode } from "./code/robotCodegen";

const robot = (): RobotConfig => structuredClone(DEFAULT_ROBOT);

describe("robot configuration validation", () => {
  it.each([-1, NaN, Infinity, null, "6"])("rejects invalid inertia %s", (momentOfInertiaKgM2) => {
    const cfg = { ...robot(), momentOfInertiaKgM2 } as RobotConfig;
    expect(configurationIssue(cfg)?.section).toBe("drivetrain");
    expect(configurationIssue({ ...cfg, drivetrainType: "differential" })).toBeNull();
  });

  it("rejects degenerate module positions without a yaw lever arm", () => {
    const cfg = robot();
    cfg.modules = cfg.modules.map((module) => ({ ...module, x: "0", y: "0" }));
    expect(configurationIssue(cfg)?.section).toBe("modules");
  });

  it.each([undefined, 0, 1.25, 1e-12])("accepts optional finite nonnegative angular limits %s", (value) => {
    expect(configurationIssue({ ...robot(), maxAngularVelocityRadS: value, maxAngularAccelerationRadS2: value })).toBeNull();
  });

  it.each(["maxAngularVelocityRadS", "maxAngularAccelerationRadS2"] as const)("rejects malformed swerve %s without generating runnable code", (field) => {
    for (const value of [-1, NaN, Infinity, -Infinity, "2", null]) {
      const cfg = { ...robot(), [field]: value } as RobotConfig;
      const before = structuredClone(cfg);
      expect(configurationIssue(cfg)?.section).toBe("limits");
      for (const lang of ["java", "python", "cpp"] as const) {
        const code = robotConfigCode(cfg, lang);
        expect(code).toContain("Configuration unavailable");
        expect(code).not.toContain("configure(");
      }
      expect(cfg).toEqual(before);
    }
  });

  it("ignores stored swerve angular limits on a differential robot", () => {
    const cfg = { ...robot(), drivetrainType: "differential", maxAngularVelocityRadS: -1,
      maxAngularAccelerationRadS2: NaN } as RobotConfig;
    expect(configurationIssue(cfg)).toBeNull();
    expect(cfg.maxAngularVelocityRadS).toBe(-1);
    expect(cfg.maxAngularAccelerationRadS2).toBeNaN();
  });

  it("accepts configured hardware and ignores inactive fields", () => {
    const cfg = robot();
    cfg.bumper.radius = "unused";
    cfg.bumper.chamfer = "unused";
    cfg.trackWidth = "unused";
    cfg.differential.left.gearing = "unused";
    expect(configurationIssue(cfg)).toBeNull();
  });

  it.each([
    ["drivetrain", (c: RobotConfig) => { c.drivetrain.length = "0"; }],
    ["drivetrain", (c: RobotConfig) => { c.drivetrain.width = "26 in garbage"; }],
    ["drivetrain", (c: RobotConfig) => { c.mass = "NaN kg"; }],
    ["wheels", (c: RobotConfig) => { c.cof = "1.2oops"; }],
    ["wheels", (c: RobotConfig) => { c.slip = "-80"; }],
    ["wheels", (c: RobotConfig) => { c.driveSpeedAt12V = "0.1"; }],
    ["modules", (c: RobotConfig) => { c.modules[0].motor = "unknown"; }],
    ["modules", (c: RobotConfig) => { c.modules[0].gearing = "6.12 garbage"; }],
    ["modules", (c: RobotConfig) => { c.modules[0].wheel = "-2 in"; }],
    ["modules", (c: RobotConfig) => { c.modules[0].x = "NaN"; }],
    ["modules", (c: RobotConfig) => { c.modules.pop(); }],
    ["modules", (c: RobotConfig) => { c.modules[1].motor = "NEO"; }],
    ["bumpers", (c: RobotConfig) => { c.bumper.front = "-1 in"; }],
    ["bumpers", (c: RobotConfig) => { c.bumper.style = "round"; c.bumper.radius = "0"; }],
    ["bumpers", (c: RobotConfig) => { c.bumper.perCorner = true; c.bumper.corners.fr = "chamfer"; c.bumper.chamfer = "invalid"; }],
  ] as const)("routes invalid configuration to %s", (section, edit) => {
    const cfg = robot(); edit(cfg);
    const before = structuredClone(cfg);
    expect(configurationIssue(cfg)?.section).toBe(section);
    for (const lang of ["java", "python", "cpp"] as const) {
      const code = robotConfigCode(cfg, lang);
      expect(code).toContain("Configuration unavailable");
      expect(code).not.toContain("configure(");
    }
    expect(cfg).toEqual(before);
  });

  it.each(["", "0", "Infinity m/s", "5 m/s junk"])("ignores the obsolete velocity cap %s", (maxV) => {
    const cfg = { ...robot(), maxV };
    expect(configurationIssue(cfg)).toBeNull();
    expect(deriveConstraints(cfg)).toEqual(deriveConstraints(robot()));
  });

  it("accepts signed positions, zero bumpers and all supported length spellings consistently", () => {
    const cfg = robot();
    cfg.drivetrain.length = '26"';
    cfg.drivetrain.width = "26 IN";
    cfg.bumper.front = "0";
    cfg.modules.forEach(m => { m.wheel = '2"'; });
    const equivalent = robot();
    equivalent.bumper.front = "0 m";
    expect(configurationIssue(cfg)).toBeNull();
    expect(deriveConstraints(quantizeDocument(cfg))).toEqual(deriveConstraints(quantizeDocument(equivalent)));
    for (const lang of ["java", "python", "cpp"] as const) expect(robotConfigCode(cfg, lang)).toBe(robotConfigCode(equivalent, lang));
  });

  it("validates only the active differential hardware", () => {
    const cfg = robot(); cfg.drivetrainType = "differential"; cfg.modules = [];
    expect(configurationIssue(cfg)).toBeNull();
    cfg.differential.left.count = 1.5;
    expect(configurationIssue(cfg)?.section).toBe("modules");
    cfg.differential.left.count = 2;
    cfg.trackWidth = "0";
    expect(configurationIssue(cfg)?.section).toBe("modules");
  });

  it("recognizes physically identical units without hiding shared invalid drafts", () => {
    const cfg = robot();
    cfg.modules.forEach(module => { module.wheel = "3 in"; });
    cfg.modules[1].wheel = "0.0762 m";
    expect(configurationIssue(cfg)).toBeNull();
    expect(modulesHaveDifferentHardware(cfg)).toBe(false);
    cfg.modules[1].wheel = "0.07620001 m";
    expect(modulesHaveDifferentHardware(cfg)).toBe(true);
    for (const field of ["gearing", "wheel"] as const) {
      const draft = robot();
      draft.modules.forEach(module => { module[field] = ""; });
      expect(modulesHaveDifferentHardware(draft)).toBe(false);
      expect(configurationIssue(draft)?.section).toBe("modules");
      draft.modules[1][field] = "invalid";
      expect(modulesHaveDifferentHardware(draft)).toBe(true);
    }
  });

  it.each(["0x10", "0b10", "6.12 extra", "Infinity"])("rejects nondecimal hardware number %s", (value) => {
    for (const field of ["gearing", "cof", "slip"] as const) {
      const cfg = robot();
      if (field === "gearing") cfg.modules.forEach(module => { module.gearing = value; });
      else cfg[field] = value;
      expect(configurationIssue(cfg)?.section).toBe(field === "gearing" ? "modules" : "wheels");
    }
  });

  it.each(["010", "+10", "1e1"])("exports decimal gearing %s canonically in every language", (gearing) => {
    const cfg = robot();
    cfg.modules.forEach(module => { module.gearing = gearing; });
    expect(configurationIssue(cfg)).toBeNull();
    for (const lang of ["java", "python", "cpp"] as const) {
      expect(robotConfigCode(cfg, lang)).toContain(".ratio(10)");
      expect(robotConfigCode({ ...cfg, swervePreset: null }, lang)).toContain(".ratio(10)");
    }
  });
});

describe("mecanum validation", () => {
  const mecanum = (patch: Partial<RobotConfig>): RobotConfig => ({ ...structuredClone(DEFAULT_ROBOT), drivetrainType: "mecanum", ...patch });

  it.each(["0", "-0.5", "1.01", "fast", "NaN"])("rejects strafe efficiency %s in the Wheels section", (strafeEfficiency) => {
    expect(configurationIssue(mecanum({ strafeEfficiency }))).toEqual({ section: "wheels", message: "Strafe efficiency must be greater than 0 and at most 1." });
  });

  it("accepts the default and full efficiency and ignores track width", () => {
    for (const strafeEfficiency of ["0.8", "1", undefined]) expect(configurationIssue(mecanum({ strafeEfficiency, trackWidth: "" }))).toBeNull();
  });

  it("names wheels in mecanum hardware issues", () => {
    expect(configurationIssue(mecanum({ modules: DEFAULT_ROBOT.modules.slice(0, 3) }))?.message).toBe("Mecanum configuration needs four wheel positions.");
    expect(configurationIssue(mecanum({ modules: DEFAULT_ROBOT.modules.map((wheel, index) => index ? wheel : { ...wheel, gearing: "8" }) }))?.message)
      .toBe("Wheel hardware differs. Choose one motor, gearing and wheel radius for all wheels.");
  });

  it("ignores strafe efficiency for swerve", () => {
    expect(configurationIssue({ ...structuredClone(DEFAULT_ROBOT), strafeEfficiency: "7" })).toBeNull();
  });
});
