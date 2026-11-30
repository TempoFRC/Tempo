// a fail case saved with no command runs nothing; its deadline is the leg's
// time limit. Both ways a path loads move the deadline there and drop the fail
// case, so the inspector's None and the generated code agree.
import { beforeEach, describe, expect, it } from "vitest";
import { migratePath, useProjectStore, type PathProject } from "./projectStore";
import { buildWorkspace, parseWorkspace } from "./workspace";
import { generatePathCode } from "../code/codegen";

const saved = (failCase: unknown, timeout?: number | null): PathProject => ({
  id: "p1", name: "Depot Run", createdAt: 0, updatedAt: 0, fieldLen: 16.541, fieldWid: 8.069, maxV: 4.5, maxA: 3, maxC: 8.1,
  waypoints: [
    { id: "a", x: 1, y: 1, heading: { fixedRad: 0 } },
    { id: "b", x: 4, y: 2, heading: "any", failCase, ...(timeout === undefined ? {} : { timeout }) } as PathProject["waypoints"][number],
  ],
});

beforeEach(() => {
  localStorage.clear();
  useProjectStore.setState(useProjectStore.getInitialState(), true);
});

describe("a fallback saved with no command", () => {
  it("loads as a time limit with no fail case, once", () => {
    const migrated = migratePath(saved({ command: "", timeoutSec: 2 }));
    expect(migrated.waypoints[1]).toMatchObject({ failCase: null, timeout: 2 });
    expect(migratePath(migrated)).toEqual(migrated);
    const code = generatePathCode(migrated, "java");
    expect(code).toContain(".giveUpAfter(Seconds.of(2))");
    expect(code).not.toContain(".runOnFailure(");
  });

  it("keeps a leg timeout that was already set and drops a blank command with no deadline", () => {
    expect(migratePath(saved({ command: " ", timeoutSec: 2 }, 5)).waypoints[1]).toMatchObject({ failCase: null, timeout: 5 });
    expect(migratePath(saved({ command: "", timeoutSec: null })).waypoints[1]).toMatchObject({ failCase: null, timeout: null });
  });

  it("leaves a fallback with a command alone", () => {
    const path = saved({ command: "backUp", timeoutSec: 2 });
    expect(migratePath(path)).toBe(path);
  });

  it("is normalized when saved paths hydrate", async () => {
    localStorage.setItem("tempo.paths.v2", JSON.stringify({ p1: saved({ command: "", timeoutSec: 2 }) }));
    await useProjectStore.getState().hydrate();
    expect(useProjectStore.getState().paths.p1.waypoints[1]).toMatchObject({ failCase: null, timeout: 2 });
  });

  it("is normalized when a workspace file is imported", () => {
    const parsed = parseWorkspace(JSON.stringify({ ...buildWorkspace(0), paths: { p1: saved({ command: "", timeoutSec: 2 }) } }));
    expect(parsed.ok).toBe(true);
    if (!parsed.ok) return;
    expect(parsed.bundle.paths.p1.waypoints[1]).toMatchObject({ failCase: null, timeout: 2 });
  });
});
