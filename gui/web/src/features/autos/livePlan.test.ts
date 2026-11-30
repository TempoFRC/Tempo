import { beforeEach, describe, expect, it } from "vitest";
import { pushLivePlan } from "./livePlan";
import { useAutoEditorStore } from "./autoEditorStore";
import { useProjectStore, type PathProject } from "../../workspace/projectStore";
import { packDocFromGamePack, usePackStore } from "../packs/packStore";
import { PRESETS } from "../packs/presets";
import type { PlanResult } from "../../planner/types";

const path = (id: string, origin: "blue" | "red", points: [number, number][]): PathProject => ({
  id, name: id, origin, createdAt: 0, updatedAt: 0, fieldLen: 16, fieldWid: 8, maxV: 4, maxA: 3, maxC: 8,
  waypoints: points.map(([x, y]) => ({ x, y, heading: { fixedRad: 0 } })),
});
const plan = (points: [number, number, number][]): PlanResult => ({
  samples: new Float64Array(points.flatMap(([x, y, heading], i) => [i, x, y, heading, 1])), stride: 5, count: points.length, duration: points.length - 1,
});

describe("a live plan pushed from the path editor", () => {
  beforeEach(() => {
    const pack = { ...structuredClone(PRESETS[0]), fieldLen: 16, fieldWid: 8, fieldCenter: [8, 4] as [number, number], symmetry: "rotational" as const, shapes: [] };
    usePackStore.setState({ packs: { [pack.id]: packDocFromGamePack(pack) }, activePackId: pack.id });
    useProjectStore.setState({ paths: {
      blue: path("blue", "blue", [[1, 2], [3, 2]]), red: path("red", "red", [[13, 6], [12, 6]]),
    }, autos: {} });
    const auto = useProjectStore.getState().newAuto("Mixed");
    useProjectStore.getState().updateAuto(auto.id, { root: { kind: "group", id: "root", type: "sequence", children: [
      { kind: "composer", id: "s1", composerId: "blue" }, { kind: "composer", id: "s2", composerId: "red" },
    ] } });
    useAutoEditorStore.setState(useAutoEditorStore.getInitialState(), true);
    useAutoEditorStore.getState().loadAuto(auto.id);
  });

  it("moves into the auto's alliance frame, and null shows the planned plan again", () => {
    const planned = plan([[3, 2, 0], [4, 2, 0]]);
    useAutoEditorStore.getState().setPlan("red", planned);
    // drawn for red, run for the auto's blue: turned about the field center.
    const live = plan([[13, 6, Math.PI], [11, 5, Math.PI / 2]]);
    pushLivePlan("red", live);
    const shown = useAutoEditorStore.getState().plans.get("red")!;
    expect(Array.from(shown.samples.subarray(1, 3))).toEqual([3, 2]);
    expect(Array.from(shown.samples.subarray(6, 8))).toEqual([5, 3]);
    expect(shown.samples[3]).toBeCloseTo(0);
    expect(shown.samples[8]).toBeCloseTo(-Math.PI / 2);
    expect(useAutoEditorStore.getState().timeline.drives.find((d) => d.pathId === "red")?.plan).toBe(shown);
    // a path in the auto's own frame goes in as it is.
    const blue = plan([[1, 2, 0], [3, 3, 0]]);
    pushLivePlan("blue", blue);
    expect(useAutoEditorStore.getState().plans.get("blue")).toBe(blue);
    pushLivePlan("red", null);
    expect(useAutoEditorStore.getState().plans.get("red")).toBe(planned);
  });
});
