import { describe, expect, it } from "vitest";
import { convertRotTarget, isCurrentRotTarget, migrateRotTarget, patchRotTarget, type RotTarget, type Waypoint } from "./pathEditorStore";
import { migratePath, type PathProject } from "../../workspace/projectStore";
import { quantizeDocument } from "../../units/documentPrecision";
import { generatePathCode } from "../../code/codegen";
import { parsePathCode } from "../../code/lowerComposer";
import { differentialRotationIssues } from "./pathIssues";
import { buildRoutedPlanRequest } from "../../planner/buildRoutedPlanRequest";

const waypoints: Waypoint[] = [{ x: 0, y: 0, heading: { fixedRad: 0 } }, { x: 4, y: 0, heading: "any" }, { x: 8, y: 0, heading: "any" }];

describe("migrateRotTarget", () => {
  it("reads a marker with no kind as a rotation target", () => {
    expect(migrateRotTarget({ id: "r", segment: 1, at: 0.4, rad: 1, turnRateRadPerSec: 2 }, waypoints))
      .toEqual({ id: "r", kind: "angle", segment: 1, at: 0.4, rad: 1, turnRateRadPerSec: 2 });
  });

  it("reads a facing marker as an aim from its fraction to the leg's end", () => {
    expect(migrateRotTarget({ id: "f", kind: "facing", segment: 2, at: 0.3, rad: 0, aimX: 5, aimY: 6, turnRateRadPerSec: null }, waypoints))
      .toEqual({ id: "f", kind: "aim", segment: 2, at: 0.3, until: 1, aimX: 5, aimY: 6, turnRateRadPerSec: null });
    // a facing marker saved with no point aimed at the field's origin.
    expect(migrateRotTarget({ id: "f", kind: "facing", segment: 1, at: 0.3, rad: 0 }, waypoints))
      .toMatchObject({ kind: "aim", aimX: 0, aimY: 0 });
  });

  it("moves a legacy global fraction onto its leg and degrees into radians", () => {
    expect(migrateRotTarget({ id: "t", t: 0.75, deg: 90, turnRateDegPerSec: 180 }, waypoints))
      .toEqual({ id: "t", kind: "angle", segment: 2, at: 0.5, rad: Math.PI / 2, turnRateRadPerSec: Math.PI });
  });

  it("keeps an aim's window and saved point, and never stores a closed window", () => {
    const aim = { id: "a", kind: "aim", segment: 1, at: 0.2, until: 0.6, aimX: 1, aimY: 2, poseId: "speaker" };
    expect(migrateRotTarget(aim, waypoints)).toEqual(aim);
    expect(migrateRotTarget({ ...aim, until: 0.1 }, waypoints)).toMatchObject({ at: 0.2, until: expect.closeTo(0.21) });
    expect(migrateRotTarget({ ...aim, at: 1, until: 1 }, waypoints)).toMatchObject({ at: 1, until: 1 });
  });

  it("is idempotent, and a migrated path loads unchanged", () => {
    const stored = [
      { id: "r", segment: 1, at: 0.4, rad: 1 },
      { id: "f", kind: "facing", segment: 2, at: 0.3, rad: 0.5, aimX: 5, aimY: 6 },
      { id: "t", t: 0.25, deg: 45 },
    ];
    const once = stored.map((target) => migrateRotTarget(target, waypoints));
    expect(once.map((target) => migrateRotTarget(target as unknown as Record<string, unknown>, waypoints))).toEqual(once);
    expect(once.every(isCurrentRotTarget)).toBe(true);
    expect(stored.some(isCurrentRotTarget)).toBe(false);
    const path: PathProject = { id: "p", name: "P", createdAt: 0, updatedAt: 0, waypoints, fieldLen: 16, fieldWid: 8, maxV: 3, maxA: 3, maxC: 3,
      rotTargets: stored as unknown as RotTarget[] };
    const loaded = migratePath(path);
    expect(loaded.rotTargets).toEqual(quantizeDocument(once));
    expect(migratePath(loaded)).toBe(loaded);
  });
});

describe("marker edits", () => {
  const aim: RotTarget = { id: "a", kind: "aim", segment: 1, at: 0.2, until: 0.6, aimX: 1, aimY: 2 };

  it("patches only the marker's own kind of field", () => {
    expect(patchRotTarget({ id: "r", kind: "angle", segment: 1, at: 0.5, rad: 1 }, { aimX: 3, until: 0.4, rad: 2 }))
      .toEqual({ id: "r", kind: "angle", segment: 1, at: 0.5, rad: 2 });
    expect(patchRotTarget(aim, { rad: 3, aimX: 4, poseId: null }))
      .toEqual({ ...aim, aimX: 4, poseId: null });
  });

  it("keeps an aim's window open when its start passes its end", () => {
    expect(patchRotTarget(aim, { at: 0.9 })).toMatchObject({ at: 0.9, until: expect.closeTo(0.91) });
    expect(patchRotTarget(aim, { until: 0.1 })).toMatchObject({ at: 0.2, until: expect.closeTo(0.21) });
  });

  it("converts between kinds at the same place, keeping the turn-rate cap", () => {
    const turned = convertRotTarget({ id: "r", kind: "angle", segment: 1, at: 0.5, rad: Math.PI / 2, turnRateRadPerSec: 1 }, "aim", { x: 4, y: 0 });
    expect(turned).toMatchObject({ kind: "aim", at: 0.5, until: 1, aimX: expect.closeTo(4), aimY: expect.closeTo(2), turnRateRadPerSec: 1 });
    expect(convertRotTarget(turned, "angle", { x: 4, y: 0 })).toMatchObject({ kind: "angle", rad: expect.closeTo(Math.PI / 2) });
  });
});

describe("Locks, Keys and markers of other kinds", () => {
  const lock: RotTarget = { id: "l", kind: "lock", segment: 1, at: 0.3 };
  const future = { id: "u", kind: "spin", segment: 2, at: 0.6, turns: 2 } as unknown as RotTarget;
  const path: PathProject = { id: "p", name: "P", createdAt: 0, updatedAt: 0, waypoints, fieldLen: 16, fieldWid: 8, maxV: 3, maxA: 3, maxC: 3,
    rotTargets: [lock, { id: "r", kind: "angle", segment: 1, at: 0.5, rad: 1 }, future] };

  it("pass through migration, loading and patching, a Lock keeping only its place", () => {
    for (const marker of [lock, future]) {
      expect(migrateRotTarget(marker as unknown as Record<string, unknown>, waypoints)).toEqual(marker);
      expect(isCurrentRotTarget(marker)).toBe(true);
      expect(patchRotTarget(marker, { at: 0.4 })).toEqual({ ...marker, at: 0.4 });
      expect(convertRotTarget(marker, "aim", { x: 0, y: 0 })).toBe(marker);
    }
    // a Lock saved with a heading beside it loads without one.
    const saved = { ...lock, rad: 0 };
    expect(isCurrentRotTarget(saved)).toBe(false);
    expect(migrateRotTarget(saved, waypoints)).toEqual(lock);
    expect(patchRotTarget(lock, { kind: "key", rad: 2 })).toEqual({ ...lock, kind: "key" });
    expect(migratePath(path)).toBe(path);
  });

  it.each(["java", "python", "cpp"] as const)("write their own code and survive reading it back in %s", (lang) => {
    const code = generatePathCode(path, lang);
    expect(code).toContain(lang === "java" ? ".rotationTarget(0.5, 1)" : ".rotation_target(0.5, 1)");
    expect(code).toContain(lang === "java" ? ".rotationLock(0.3)" : ".rotation_lock(0.3)");
    expect(code).not.toMatch(/spin|aim_?[tT]arget/);
    const parsed = parsePathCode(code, lang, { current: path, effects: new Map() });
    expect(parsed.ok, JSON.stringify(parsed)).toBe(true);
    if (parsed.ok) expect(parsed.doc.rotTargets).toEqual(path.rotTargets);
  });

  it("are not counted by the differential drivetrain check, and draw and preview nothing", () => {
    expect(differentialRotationIssues(path)).toEqual([
      { id: "differential-rotation:1", waypoint: 1, message: expect.stringMatching(/^The way to Waypoint 1 has 1 rotation target,/) },
    ]);
    expect(buildRoutedPlanRequest({ waypoints, maxV: 3, maxA: 3, maxC: 3, rotTargets: path.rotTargets }).keyframes)
      .toEqual([{ seg: 1, at: 0.5, angle: 1 }]);
  });
});
