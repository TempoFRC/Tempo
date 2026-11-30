// what the Steps section costs the rest of the page: opening, walking and
// closing its add menu draws the field no more, and an unrelated robot change
// builds no command lookup again.
import { describe, expect, it, vi } from "vitest";
import { act, fireEvent, render, screen } from "@testing-library/react";
import { AutoBuilder } from "./AutoBuilder";
import { AutoPage } from "../../test/autoPage";
import { useAutoEditorStore } from "./autoEditorStore";
import { useProjectStore, type PathProject } from "../../workspace/projectStore";
import { useRobotStore, DEFAULT_ROBOT } from "../robot/robotStore";
import { useBindingsStore } from "../bindings/bindingsStore";
import { useEditorStore } from "../paths/pathEditorStore";
import { usePackStore } from "../packs/packStore";
import { PlannerContext } from "../../planner/plannerContext";
import type { PlannerService } from "../../planner/types";

// the field's renders, counted where AutoBuilder draws it.
const field = vi.hoisted(() => ({ renders: 0 }));
vi.mock("../../canvas/AutoCanvas", async (importOriginal) => ({
  ...await importOriginal<typeof import("../../canvas/AutoCanvas")>(),
  AutoCanvas: () => { field.renders += 1; return null; },
}));

const path = (id: string): PathProject => ({
  id, name: id, createdAt: 0, updatedAt: 0, fieldLen: 16.541, fieldWid: 8.069, maxV: 4, maxA: 3, maxC: 8,
  waypoints: [{ id: `${id}-0`, x: 1, y: 1, heading: { fixedRad: 0 } }, { id: `${id}-1`, x: 3, y: 1, heading: { fixedRad: 0 } }],
});

function seed() {
  localStorage.clear();
  useProjectStore.setState({ paths: { a: path("a") }, autos: {}, hydrated: true });
  useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT), hydrated: true });
  useBindingsStore.setState({ bindings: { version: 1, commands: [{ id: "intake", label: "Intake", name: "Intake", effect: { kind: "none" },
    driveOwnership: "none", codeRefs: { java: "intake", python: "intake", cpp: "intake" } }], sensors: [] }, hydrated: true });
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  usePackStore.setState(usePackStore.getInitialState(), true);
  useAutoEditorStore.setState(useAutoEditorStore.getInitialState(), true);
  const auto = useProjectStore.getState().newAuto("Cost");
  useProjectStore.getState().updateAuto(auto.id, { root: { kind: "group", id: "root", type: "sequence", children: [
    { kind: "composer", id: "d", composerId: "a" }, { kind: "command", id: "c", commandId: "intake" }] } });
  useAutoEditorStore.getState().loadAuto(auto.id);
  return auto;
}

const planner: PlannerService = {
  init: async () => {},
  planPreview: async () => ({ samples: new Float64Array(), stride: 5, count: 0, duration: 0 }),
  parsePack: async () => ({ length: 16, width: 8, shapes: [] }),
  loadPack: async () => ({ length: 16.541, width: 8.0693, fieldCenter: [8.2705, 4.03465], symmetry: 0, shapes: [] }),
  planRouted: async () => ({ samples: new Float64Array(), stride: 5, count: 0, duration: 0 }),
};

describe("the Steps section's cost to the page", () => {
  it("draws the field no more while the add menu opens, walks and closes", async () => {
    const auto = seed();
    act(() => useEditorStore.getState().setScreen({ view: "auto", id: auto.id }));
    render(<PlannerContext.Provider value={planner}><AutoBuilder /></PlannerContext.Provider>);
    await act(async () => { await new Promise((resolve) => setTimeout(resolve, 50)); });
    const settled = field.renders;
    expect(settled).toBeGreaterThan(0);
    fireEvent.click(screen.getByRole("button", { name: "Add step" }));
    fireEvent.keyDown(screen.getByRole("menu", { name: "Add a step" }), { key: "ArrowDown" });
    fireEvent.keyDown(window, { key: "Escape" });
    fireEvent.mouseEnter(screen.getByRole("button", { name: "Add step" }));
    expect(field.renders).toBe(settled);
  });

  it("keeps the command lookup while an unrelated robot field changes", async () => {
    seed();
    const lookup = await import("../bindings/commandLookup");
    render(<AutoPage />);
    const build = vi.spyOn(lookup, "buildNamedCommandLookup");
    act(() => { useRobotStore.getState().setRobot({ mass: "61 kg" }); });
    expect(build).not.toHaveBeenCalled();
    build.mockRestore();
  });
});
