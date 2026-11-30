import { describe, it, expect } from "vitest";
import { DEFAULT_ROBOT, migrateRobot } from "./robotStore";
import { SWERVE_PRESETS, normalizeSwervePreset, presetPatch } from "./swervePresets";

describe("swervePresets", () => {
  it("has the MK5, Thrifty, WCP, and REV families", () => {
    const labels = SWERVE_PRESETS.map((p) => p.label);
    expect(labels).toEqual(expect.arrayContaining([
      "SDS MK4i", "SDS MK4n", "SDS MK5n", "SDS MK5i", "WCP Swerve X", "Thrifty Swerve", "REV MAXSwerve",
    ]));
  });

  it("presetPatch sets gearing to the reduction and wheel to the radius (diameter / 2)", () => {
    const mk4i = SWERVE_PRESETS.find((p) => p.label === "SDS MK4i")!;
    const l2 = mk4i.ratios.find((r) => r.name === "L2")!;
    expect(presetPatch(mk4i, l2)).toEqual({ gearing: "6.75", wheel: "2 in" }); // 4" dia -> 2" radius
  });

  it("3\" wheel modules apply a 1.5 in radius", () => {
    const rev = SWERVE_PRESETS.find((p) => p.label === "REV MAXSwerve")!;
    expect(presetPatch(rev, rev.ratios[0]).wheel).toBe("1.5 in");
  });

  it("every reduction ratio is greater than 2 and less than 10", () => {
    for (const p of SWERVE_PRESETS)
      for (const r of p.ratios) expect(r.reduction).toBeGreaterThan(2), expect(r.reduction).toBeLessThan(10);
  });

  it("keeps a stored selection the list still has", () => {
    expect(normalizeSwervePreset({ label: "SDS MK4i", ratio: "L2+" })).toEqual({ label: "SDS MK4i", ratio: "L2+" });
    expect(normalizeSwervePreset({ label: "REV MAXSwerve", ratio: null })).toEqual({ label: "REV MAXSwerve", ratio: null });
    expect(normalizeSwervePreset(null)).toBeNull();
  });

  it("clears a module that is no longer listed and the gear of one that lost it", () => {
    expect(normalizeSwervePreset({ label: "WCP Swerve X (belt/flipped)", ratio: "X1 (10t)" })).toBeNull();
    expect(normalizeSwervePreset({ label: "SDS MK4i", ratio: "L4" })).toEqual({ label: "SDS MK4i", ratio: null });
  });

  it("loads a stored robot with a removed module as Custom and keeps its gearing and wheel", () => {
    const stored = { ...structuredClone(DEFAULT_ROBOT), swervePreset: { label: "WCP Swerve X (belt/flipped)", ratio: "X1 (11t)" } };
    stored.modules = stored.modules.map((module) => ({ ...module, gearing: "7.36", wheel: "2 in" }));
    const loaded = migrateRobot(stored as unknown as Record<string, unknown>);
    expect(loaded.swervePreset).toBeNull();
    expect(loaded.modules.map((module) => [module.gearing, module.wheel])).toEqual(Array(4).fill(["7.36", "2 in"]));
    const lostGear = migrateRobot({ ...structuredClone(DEFAULT_ROBOT), swervePreset: { label: "SDS MK4i", ratio: "L4" } } as unknown as Record<string, unknown>);
    expect(lostGear.swervePreset).toEqual({ label: "SDS MK4i", ratio: null });
  });
});
