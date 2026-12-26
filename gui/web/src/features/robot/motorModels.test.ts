import { readFileSync } from "node:fs";
import { resolve } from "node:path";
import { afterEach, describe, expect, it } from "vitest";
import { repoRoot } from "../../test/paths";
import { hasAlpha8Motors, MOTORS, projectDriveMotor, setProjectWpilib, statedFreeSpeedRadPerSec } from "./deriveConstraints";

// tests/fixtures/api/motorPresets.json holds WPILib's DCMotor constants per release:
// [nominal voltage V, stall torque N m, stall current A, free current A, free speed rad/s].
// Java, Python and C++ check their motors against it, so the editor's table is tied to the
// models a stated 12 V speed is compared with.
const fixture = JSON.parse(readFileSync(resolve(repoRoot, "tests/fixtures/api/motorPresets.json"), "utf8")) as {
  lines: Record<string, Record<string, [number, number, number, number, number]>>;
};

const PRESET_MOTOR: Record<string, string> = {
  kraken_x60: "Kraken X60",
  kraken_x60_foc: "Kraken X60 (FOC)",
  falcon500: "Falcon 500",
  falcon500_foc: "Falcon 500 (FOC)",
  neo: "NEO",
  neo_vortex: "NEO Vortex",
  cim: "CIM",
  mini_cim: "MiniCIM",
};

// the GradleRIO and RobotPy versions a connected project of each fixture line pins.
const LINE_RELEASES: Record<string, (string | null)[]> = {
  "2026": [null, "2026.2.1", "2026.2.2"],
  "2027.0.0-alpha-6": ["2027.0.0-alpha-6", "2027.0.0a6.post1"],
  "2027.0.0-alpha-7": ["2027.0.0-alpha-7", "2027.0.0a7"],
  "2027.0.0-alpha-8": ["2027.0.0-alpha-8", "2027.0.0a8"],
  "2027.1-1.0-beta": ["2027.1-1.0-beta", "2027.1.0b1"],
};

afterEach(() => setProjectWpilib(null));

describe("the editor's motor table against tests/fixtures/api/motorPresets.json", () => {
  it("names every preset of every recorded release", () => {
    expect(Object.keys(fixture.lines).sort()).toEqual(Object.keys(LINE_RELEASES).sort());
    for (const line of Object.values(fixture.lines)) expect(Object.keys(line).sort()).toEqual(Object.keys(PRESET_MOTOR).sort());
    expect(Object.values(PRESET_MOTOR).sort()).toEqual(Object.keys(MOTORS).sort());
  });

  for (const [line, releases] of Object.entries(LINE_RELEASES)) for (const release of releases) {
    it.each(Object.entries(PRESET_MOTOR))(`has WPILib's %s for a project on ${release ?? "no project"}`, (preset, name) => {
      const [, stallTorque, stallCurrent, freeCurrent, freeSpeed] = fixture.lines[line][preset];
      const motor = projectDriveMotor(name, release);
      expect(motor.name).toBe(name);
      expect(motor.stallTorqueNm).toBeCloseTo(stallTorque, 9);
      expect(motor.stallCurrentA).toBeCloseTo(stallCurrent, 9);
      expect(motor.freeCurrentA).toBeCloseTo(freeCurrent, 9);
      expect(motor.freeSpeedRadPerSec).toBeCloseTo(freeSpeed, 9);
    });
  }

  it("reads the connected project's release when none is passed", () => {
    setProjectWpilib("2027.0.0-alpha-8");
    expect(projectDriveMotor("Kraken X60 (FOC)").freeSpeedRadPerSec).toBeCloseTo(5785 * Math.PI / 30, 9);
    setProjectWpilib("2027.0.0-alpha-7");
    expect(projectDriveMotor("Kraken X60 (FOC)")).toBe(MOTORS["Kraken X60 (FOC)"]);
    setProjectWpilib(null);
    expect(projectDriveMotor("KrakenX60")).toBe(MOTORS["Kraken X60"]);
  });

  it("states a 12 V speed from the slowest model of the supported releases when no project is connected", () => {
    // with no project the release is unknown, and a speed above the robot's own model's free speed makes the library warn
    expect(statedFreeSpeedRadPerSec("Kraken X60 (FOC)")).toBeCloseTo(5785 * Math.PI / 30, 9);
    expect(statedFreeSpeedRadPerSec("Kraken X60")).toBeCloseTo(6000 * Math.PI / 30, 9);
    expect(statedFreeSpeedRadPerSec("NEO")).toBe(MOTORS.NEO.freeSpeedRadPerSec);
    for (const [line, releases] of Object.entries(LINE_RELEASES)) for (const preset of Object.keys(PRESET_MOTOR)) {
      expect(statedFreeSpeedRadPerSec(PRESET_MOTOR[preset]), `${preset} on ${line}`).toBeLessThanOrEqual(fixture.lines[line][preset][4] * (1 + 1e-12));
      for (const release of releases) {
        if (release !== null) expect(statedFreeSpeedRadPerSec(PRESET_MOTOR[preset], release)).toBe(projectDriveMotor(PRESET_MOTOR[preset], release).freeSpeedRadPerSec);
      }
    }
    setProjectWpilib("2026.2.1");
    expect(statedFreeSpeedRadPerSec("Kraken X60 (FOC)")).toBe(MOTORS["Kraken X60 (FOC)"].freeSpeedRadPerSec);
  });

  it("takes the alpha-8 models for alpha 8 and for a later 2027 release", () => {
    for (const release of ["2027.0.0-alpha-8", "2027.0.0a8", "2027.0.0a8.post1", "2027.0.0-alpha-10", "2027.0.0a10", "2027.1-1.0-beta", "2027.1.0b1", "2027.1.1"]) {
      expect(hasAlpha8Motors(release), release).toBe(true);
    }
    for (const release of [null, "", "2026.2.1", "2026.2.2", "2027.0.0-alpha-6", "2027.0.0-alpha-7", "2027.0.0a6.post1", "2027.0.0a7", "2027.0.0a1"]) {
      expect(hasAlpha8Motors(release), String(release)).toBe(false);
    }
  });
});
