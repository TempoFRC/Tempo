import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { act, cleanup, fireEvent, render, screen, within } from "@testing-library/react";
import { PathScreen } from "../../features/paths/PathScreen";
import { AutoBuilder } from "../../features/autos/AutoBuilder";
import { PlannerContext } from "../../planner/plannerContext";
import type { PlannerService } from "../../planner/types";
import { useEditorStore } from "../../features/paths/pathEditorStore";
import { useAutoEditorStore } from "../../features/autos/autoEditorStore";
import { useProjectStore, type PathProject } from "../../workspace/projectStore";
import { DEFAULT_ROBOT, useRobotStore } from "../../features/robot/robotStore";
import { useBindingsStore } from "../../features/bindings/bindingsStore";
import { usePackStore } from "../../features/packs/packStore";
import { useSettingsStore } from "../../features/settings/settingsStore";

const planner: PlannerService = {
  init: async () => {},
  planPreview: async () => ({ samples: new Float64Array(), stride: 5, count: 0, duration: 0 }),
  parsePack: async () => ({ length: 16, width: 8, shapes: [] }),
  loadPack: async () => ({ length: 16.541, width: 8.0693, fieldCenter: [8.2705, 4.03465], symmetry: 0, shapes: [] }),
  planRouted: async () => ({ samples: new Float64Array(), stride: 5, count: 0, duration: 0 }),
};
const route: PathProject = {
  id: "route", name: "Route", createdAt: 0, updatedAt: 0, fieldLen: 16.541, fieldWid: 8.069, maxV: 4, maxA: 3, maxC: 8,
  waypoints: [{ id: "a", x: 1, y: 4, heading: { fixedRad: 0 } }, { id: "b", x: 5, y: 4, heading: "any" }],
};
const escape = (target: EventTarget) => act(() => { target.dispatchEvent(new KeyboardEvent("keydown", { key: "Escape", bubbles: true, cancelable: true })); });
const panButton = () => within(screen.getByRole("toolbar", { name: "View controls" })).getByRole("button", { name: "Pan" });
const panning = () => panButton().getAttribute("aria-pressed") === "true";
const pressPan = () => {
  act(() => panButton().focus());
  fireEvent.click(panButton());
  return panButton();
};

beforeEach(() => {
  localStorage.clear();
  vi.stubGlobal("requestAnimationFrame", () => 0);
  vi.stubGlobal("cancelAnimationFrame", () => {});
  useProjectStore.setState({ paths: { route: structuredClone(route) }, autos: {}, hydrated: true });
  useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT), hydrated: true });
  useBindingsStore.setState({ bindings: { version: 1, commands: [], sensors: [] }, hydrated: true });
  useAutoEditorStore.setState(useAutoEditorStore.getInitialState(), true);
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  usePackStore.setState(usePackStore.getInitialState(), true);
  useSettingsStore.setState({ defaultLang: "java" });
});
afterEach(() => { cleanup(); vi.unstubAllGlobals(); });

describe("Escape in pan mode leaves pan mode and nothing else", () => {
  it("on the Paths page, keeping the selected waypoint", () => {
    useEditorStore.getState().setScreen({ view: "path", id: "route" });
    render(<PlannerContext.Provider value={planner}><PathScreen /></PlannerContext.Provider>);
    act(() => useEditorStore.getState().select(1));
    const pan = pressPan();
    expect(pan).toHaveFocus();
    expect(panning()).toBe(true);
    escape(pan);
    expect(panning()).toBe(false);
    expect(useEditorStore.getState().selected).toBe(1);
    // with pan mode off, Escape deselects as before.
    escape(pan);
    expect(useEditorStore.getState().selected).toBeNull();
  });

  it("on the Autos page, keeping the step and its open drive command", () => {
    const auto = useProjectStore.getState().newAuto("Pan");
    useProjectStore.getState().updateAuto(auto.id, { root: { kind: "group", id: "root", type: "sequence", children: [
      { kind: "composer", id: "d1", composerId: "route", commands: [{ id: "c1", phase: "during", commandId: "" }] },
    ] } });
    useEditorStore.getState().setScreen({ view: "auto", id: auto.id });
    render(<PlannerContext.Provider value={planner}><AutoBuilder /></PlannerContext.Provider>);
    act(() => useAutoEditorStore.getState().selectRunCommand("c1"));
    const pan = pressPan();
    expect(panning()).toBe(true);
    escape(pan);
    expect(panning()).toBe(false);
    expect(useAutoEditorStore.getState()).toMatchObject({ selectedNodeId: "d1", selectedRunCommandId: "c1" });
  });

  it("on a path field that mounts after the Autos page, keeping the drive step it edits", () => {
    const auto = useProjectStore.getState().newAuto("Late field");
    useProjectStore.getState().updateAuto(auto.id, { root: { kind: "group", id: "root", type: "sequence", children: [
      { kind: "composer", id: "d1", composerId: "route" },
    ] } });
    useEditorStore.getState().setScreen({ view: "auto", id: auto.id });
    render(<PlannerContext.Provider value={planner}><AutoBuilder /></PlannerContext.Provider>);
    // the path's field mounts only now, after the page registered its documents.
    act(() => useAutoEditorStore.getState().startPathEditing("d1"));
    expect(screen.getByTestId("auto-path-field")).toBeInTheDocument();
    const pan = pressPan();
    expect(pan).toHaveFocus();
    expect(panning()).toBe(true);
    escape(pan);
    expect(panning()).toBe(false);
    expect(useAutoEditorStore.getState().selectedNodeId).toBe("d1");
  });

  it("during a middle-button pan drag with focus off the field", () => {
    useEditorStore.getState().setScreen({ view: "path", id: "route" });
    render(<PlannerContext.Provider value={planner}><PathScreen /></PlannerContext.Provider>);
    act(() => useEditorStore.getState().select(1));
    const field = screen.getByTestId("field-canvas");
    fireEvent(field, new MouseEvent("pointerdown", { bubbles: true, cancelable: true, button: 1, clientX: 100, clientY: 100 }));
    expect(field.style.cursor).toBe("grabbing");
    act(() => field.blur());
    escape(document.body);
    expect(field.style.cursor).not.toBe("grabbing");
    expect(useEditorStore.getState().selected).toBe(1);
  });
});
