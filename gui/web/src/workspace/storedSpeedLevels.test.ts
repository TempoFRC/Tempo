// leg speeds saved under the Speed enum's earlier names load as their
// replacements on every path load, so codegen and planning see a current level.
import { beforeEach, describe, expect, it } from "vitest";
import { migratePath, useProjectStore, type PathProject } from "./projectStore";
import { generatePathCode } from "../code/codegen";
import { buildRoutedPlanRequest } from "../planner/buildRoutedPlanRequest";

const saved = (preset: string): PathProject => ({
  id: "p1", name: "Depot Run", createdAt: 0, updatedAt: 0, fieldLen: 16.541, fieldWid: 8.069, maxV: 4.5, maxA: 3, maxC: 8.1,
  waypoints: [
    { id: "a", x: 1, y: 1, heading: { fixedRad: 0 } },
    { id: "b", x: 4, y: 2, heading: "any", preset } as unknown as PathProject["waypoints"][number],
  ],
});

const RENAMED = [["FAST", "FULL"], ["SMOOTH", "CAREFUL"], ["PRECISE", "HALF"], ["GENTLE", "CRAWL"]] as const;

beforeEach(() => {
  localStorage.clear();
  useProjectStore.setState(useProjectStore.getInitialState(), true);
});

describe("a leg speed saved under an earlier Speed name", () => {
  it.each(RENAMED)("migrates %s to %s once", (stored, current) => {
    const migrated = migratePath(saved(stored));
    expect(migrated.waypoints[1].preset).toBe(current);
    expect(migratePath(migrated)).toBe(migrated);
  });

  it("leaves current levels alone", () => {
    const path = saved("HALF");
    expect(migratePath(path)).toBe(path);
  });

  it("loads from saved paths into code and planning", async () => {
    localStorage.setItem("tempo.paths.v2", JSON.stringify({ p1: saved("PRECISE") }));
    await useProjectStore.getState().hydrate();
    const path = useProjectStore.getState().paths.p1;
    expect(path.waypoints[1].preset).toBe("HALF");
    for (const lang of ["java", "python", "cpp"] as const) expect(() => generatePathCode(path, lang)).not.toThrow();
    expect(buildRoutedPlanRequest(path).targets[0].constraints?.max_velocity_mps).toBeGreaterThan(0);
    expect(JSON.parse(localStorage.getItem("tempo.paths.v2")!).p1.waypoints[1].preset).toBe("HALF");
  });
});
