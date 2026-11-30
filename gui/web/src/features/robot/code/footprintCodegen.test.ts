import { describe, expect, it } from "vitest";
import { DEFAULT_ROBOT } from "../robotStore";
import { robotSetupCode } from "./robotSetupCode";

describe.each(["java", "python", "cpp"] as const)("one fluent %s footprint config", (lang) => {
  it("exports millimeter geometry and positive millimeter corners", () => {
    const cfg = structuredClone(DEFAULT_ROBOT);
    cfg.bumper.style = "round";
    cfg.bumper.radius = "0.001 m";
    const { config: setup } = robotSetupCode(cfg, lang, "2026");
    expect(setup).toContain(lang === "java" ? ".withFrame(0.66, 0.66)" : ".with_frame(0.66, 0.66)");
    expect(setup).toContain(".thickness(0.083)");
    expect(setup).toContain(lang === "java" ? ".roundCorners(0.001)" : ".round_corners(0.001)");
    expect(setup).toContain("0.279");
  });
  const name = (java: string, native: string) => lang === "java" ? java : native;
  const config = () => ({ ...structuredClone(DEFAULT_ROBOT),
    drivetrain: { width: "0.6 m", length: "0.7 m" },
    bumper: { ...structuredClone(DEFAULT_ROBOT.bumper), front: "0.075 m", back: "0.075 m",
      left: "0.075 m", right: "0.075 m", style: "square" as const, perCorner: false },
  });

  it.each(["swerve", "differential"] as const)("assembles %s with one footprint and no separate frame or bumper values", (drivetrainType) => {
    const { config: setup, imports } = robotSetupCode({ ...config(), drivetrainType }, lang, "2026");
    expect(setup).toContain(".thickness(0.075)");
    expect(setup).toContain(`.${name("withFrame", "with_frame")}(0.6, 0.7)`);
    expect(setup.match(/\.with_?[fF]rame\(/g)).toHaveLength(1);
    expect(setup.match(/\.with_?[bB]umpers\(/g)).toHaveLength(1);
    expect(setup).not.toMatch(/\b(?:frame|bumpers|bumper_?config|footprint)\s*=|TempoBumperConfig|TempoFootprintConfig|\b(?:Bumpers|Frame)[.:]|\.build\(\)/i);
    expect(imports).not.toContain("TempoBumperConfig");
    expect(imports).not.toContain("TempoFootprintConfig");
    const drive = drivetrainType === "swerve" ? name("withModule", "with_module") : name("withTank", "with_tank");
    expect(setup.indexOf(`.${drive}(`)).toBeGreaterThan(0);
    expect(setup.indexOf(`.${drive}(`)).toBeLessThan(setup.indexOf(`.${name("withFrame", "with_frame")}(`));
  });

  it("emits only sides that differ from the common thickness", () => {
    const cfg = config();
    cfg.bumper.front = "0.09 m";
    const { config: setup } = robotSetupCode(cfg, lang, "2026");
    expect(setup).toContain(".thickness(0.075)");
    expect(setup).toContain(`.${name("frontThickness", "front_thickness")}(0.09)`);
    for (const side of ["backThickness", "leftThickness", "rightThickness", "back_thickness", "left_thickness", "right_thickness"]) {
      expect(setup).not.toContain(`.${side}(`);
    }
  });

  it("preserves every thickness when all four sides differ", () => {
    const cfg = config();
    cfg.bumper = { ...cfg.bumper, front: "0.09 m", back: "0.08 m", left: "0.07 m", right: "0.06 m" };
    const { config: setup } = robotSetupCode(cfg, lang, "2026");
    expect(setup).toContain(".thickness(0.09)");
    expect(setup).toContain(`.${name("backThickness", "back_thickness")}(0.08)`);
    expect(setup).toContain(`.${name("leftThickness", "left_thickness")}(0.07)`);
    expect(setup).toContain(`.${name("rightThickness", "right_thickness")}(0.06)`);
  });

  it("sets uniform rounded corners with one call", () => {
    const cfg = config();
    const { config: setup } = robotSetupCode({ ...cfg, bumper: { ...cfg.bumper, style: "round", radius: "0.05 m" } }, lang, "2026");
    expect(setup.split(`.${name("roundCorners", "round_corners")}(0.05)`)).toHaveLength(2);
    expect(setup).not.toContain(`.${name("roundCorner", "round_corner")}(`);
  });

  it("preserves mixed corner styles and leaves square defaults implicit", () => {
    const cfg = config();
    const { config: setup } = robotSetupCode({ ...cfg, bumper: { ...cfg.bumper, perCorner: true, radius: "0.05 m", chamfer: "0.08 m",
      corners: { fl: "round", fr: "square", bl: "chamfer", br: "square" } } }, lang, "2026");
    const corner = (java: string, cpp: string) => lang === "cpp" ? `tempo::Corner::${cpp}` : `Corner.${java}`;
    expect(setup).toContain(`.${name("roundCorner", "round_corner")}(${corner("FRONT_LEFT", "FrontLeft")}, 0.05)`);
    expect(setup).toContain(`.${name("chamferCorner", "chamfer_corner")}(${corner("BACK_LEFT", "BackLeft")}, 0.08)`);
    expect(setup).not.toMatch(/square_?[cC]orner|round_?[cC]orners\(|chamfer_?[cC]orners\(/);
    expect(setup).not.toMatch(/Corner(?:\.|::)(?:FRONT_RIGHT|BACK_RIGHT|FrontRight|BackRight)/);
  });

  it("collapses matching per-corner settings without losing the chosen style", () => {
    const cfg = config();
    const { config: setup } = robotSetupCode({ ...cfg, bumper: { ...cfg.bumper, perCorner: true, chamfer: "0.08 m",
      corners: { fl: "chamfer", fr: "chamfer", bl: "chamfer", br: "chamfer" } } }, lang, "2026");
    expect(setup.split(`.${name("chamferCorners", "chamfer_corners")}(0.08)`)).toHaveLength(2);
    expect(setup).not.toContain(`.${name("chamferCorner", "chamfer_corner")}(`);
  });
});
