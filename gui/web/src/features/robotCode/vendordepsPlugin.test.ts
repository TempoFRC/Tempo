import { afterEach, expect, it } from "vitest";
import { mkdirSync, mkdtempSync, readFileSync, rmSync, writeFileSync } from "node:fs";
import { tmpdir } from "node:os";
import { join, resolve } from "node:path";
import { pythonRelease, readVendordeps, wheelVersion } from "../../../vendordepsPlugin";

const gradle = readFileSync(resolve(__dirname, "../../../../../java/build.gradle"), "utf8");
const pyproject = readFileSync(resolve(__dirname, "../../../../../python/pyproject.toml"), "utf8");
const folders: string[] = [];
afterEach(() => { for (const folder of folders.splice(0)) rmSync(folder, { recursive: true, force: true }); });

function dist(files: Record<string, object | string>): string {
  const folder = mkdtempSync(join(tmpdir(), "tempo-vendordep-dist-"));
  folders.push(folder);
  for (const [path, contents] of Object.entries(files)) {
    mkdirSync(join(folder, path, ".."), { recursive: true });
    writeFileSync(join(folder, path), typeof contents === "string" ? contents : JSON.stringify(contents));
  }
  return folder;
}

it("reads the vendordep lines java/build.gradle defines", () => {
  const lines = readVendordeps(gradle, "/nonexistent");
  expect(lines.version).toMatch(/^\d+\.\d+\.\d+/);
  expect(lines.bundles.map((bundle) => bundle.id)).toEqual(expect.arrayContaining(["alpha6", "alpha7", "alpha8", "beta1"]));
  expect(lines.bundles.find((bundle) => bundle.id === "alpha7")).toEqual({ id: "alpha7", wpilibVersion: "2027.0.0-alpha-7", fileName: "Tempo-wpilib2027-alpha7.json" });
  expect(lines.bundles.find((bundle) => bundle.id === "alpha8")).toEqual({ id: "alpha8", wpilibVersion: "2027.0.0-alpha-8", fileName: "Tempo-wpilib2027-alpha8.json" });
  expect(lines.bundles.find((bundle) => bundle.id === "beta1")).toEqual({ id: "beta1", wpilibVersion: "2027.1-1.0-beta", fileName: "Tempo-wpilib2027-beta1.json" });
  expect(lines.wpilib2026Version).toMatch(/^2026\.\d+\.\d+$/);
  expect(lines.defaultBundle).toBe("beta1");
  expect(lines.bundles.map((bundle) => bundle.id)).toContain(lines.defaultBundle);
  expect(lines.descriptors).toEqual({});
});

it("carries each descriptor the vendordep output holds for build.gradle's version and uuid, and leaves out the rest", () => {
  const { version } = readVendordeps(gradle, "/nonexistent");
  const folder = dist({
    "vendordep/Tempo.json": { fileName: "Tempo.json", version, uuid: "4f4207fb-0f71-4b90-a5e6-03e0fe2782f3" },
    "vendordep-wpilib2027-alpha7/Tempo-wpilib2027-alpha7.json": { fileName: "Tempo-wpilib2027-alpha7.json", version: "0.0.1-wpilib2027-alpha7",
      uuid: "8884b82a-83cb-48bf-af4f-aeb1e1c26884" },
    "vendordep-wpilib2027-alpha6/Tempo-wpilib2027-alpha6.json": "not json",
    "vendordep-wpilib2027-alpha1/Tempo-wpilib2027-alpha1.json": {},
  });
  const lines = readVendordeps(gradle, folder);
  expect(Object.keys(lines.descriptors)).toEqual(["Tempo.json"]);
  expect(JSON.parse(lines.descriptors["Tempo.json"]).version).toBe(version);
  expect(lines.skipped).toEqual(expect.arrayContaining([
    expect.stringMatching(/^Tempo-wpilib2027-alpha7\.json: names 0\.0\.1/), "Tempo-wpilib2027-alpha6.json: not JSON",
    "vendordep-wpilib2027-alpha1: not a line in build.gradle"]));
});

it("reads the release python/pyproject.toml gives the wheel build", () => {
  expect(pythonRelease(pyproject)).toMatch(/^\d+\.\d+\.\d+((a|b|rc)\d+)?$/);
  expect(pythonRelease('[project]\nversion = "9"\n[tool.hatch.metadata.hooks.custom]\npath = "h.py"\n# a note\nversion = "2.0.0b3"\n[tool.other]\nversion = "1"\n'))
    .toBe("2.0.0b3");
  expect(() => pythonRelease('[project]\nversion = "9"\n')).toThrow(/hooks\.custom/);
});

it("pins the robotpy-tempo version a wheel built from this checkout carries", () => {
  expect(wheelVersion("1.0.0rc1", undefined, null)).toBe("1.0.0rc1");
  expect(wheelVersion("1.0.0rc1", "1.0.0rc1.post15", "1.0.0rc1.post14\n")).toBe("1.0.0rc1.post15");
  expect(wheelVersion("1.0.0rc1", undefined, "1.0.0rc1.post14\n")).toBe("1.0.0rc1.post14");
  // TEMPO_WHEEL_VERSION is refused as python/hatch_build.py refuses it.
  expect(() => wheelVersion("1.0.0rc1", "1.0.0rc2", null)).toThrow("TEMPO_WHEEL_VERSION=1.0.0rc2 does not match release 1.0.0rc1");
  expect(() => wheelVersion("1.0.0rc1", "1.0.0rc10", null)).toThrow();
  const skipped: string[] = [];
  expect(wheelVersion("1.0.0rc2", undefined, "1.0.0rc1.post14", skipped)).toBe("1.0.0rc2");
  expect(skipped).toEqual(["python/dist-wheels/VERSION: 1.0.0rc1.post14 does not match release 1.0.0rc2"]);
});


it("plain semver wheel versions match the release exactly", () => {
  expect(wheelVersion("0.9.0", undefined, null)).toBe("0.9.0");
  expect(wheelVersion("0.9.0", "0.9.0", null)).toBe("0.9.0");
  expect(wheelVersion("0.9.0", undefined, "0.9.0\n")).toBe("0.9.0");
  for (const version of ["0.9.1", "0.9.0.post1", "1.0.0rc1.post45"]) {
    expect(() => wheelVersion("0.9.0", version, null)).toThrow("does not match release 0.9.0");
    const skipped: string[] = [];
    expect(wheelVersion("0.9.0", undefined, version, skipped)).toBe("0.9.0");
    expect(skipped).toHaveLength(1);
  }
});
