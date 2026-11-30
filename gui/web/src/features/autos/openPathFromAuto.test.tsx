import { beforeEach, describe, expect, it, vi } from "vitest";
import { act, fireEvent, render, screen, within } from "@testing-library/react";
import App from "../../app/App";
import { PlannerContext } from "../../planner/plannerContext";
import type { PlannerService } from "../../planner/types";
import { useEditorStore } from "../paths/pathEditorStore";
import { useAutoEditorStore } from "./autoEditorStore";
import { useProjectStore, type PathProject } from "../../workspace/projectStore";
import { DEFAULT_ROBOT, useRobotStore } from "../robot/robotStore";
import { useBindingsStore } from "../bindings/bindingsStore";
import { usePackStore } from "../packs/packStore";
import { useSettingsStore } from "../settings/settingsStore";

vi.mock("../home/HomeScreen", () => ({ HomeScreen: () => <p>Home</p> }));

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
const panel = () => within(screen.getByTestId("editor-panel"));
const openPath = () => fireEvent.click(panel().getByRole("button", { name: "Open path" }));
const autosTab = () => fireEvent.click(screen.getByRole("link", { name: "Autos" }));

describe("a path opened from an auto", () => {
  let autoId: string;
  beforeEach(() => {
    localStorage.clear();
    useProjectStore.setState({ paths: { route: structuredClone(route) }, autos: {}, hydrated: true });
    useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT), hydrated: true });
    useBindingsStore.setState({ ...useBindingsStore.getInitialState(), bindings: { version: 1, commands: [], sensors: [] }, hydrated: true });
    useAutoEditorStore.setState(useAutoEditorStore.getInitialState(), true);
    useEditorStore.setState(useEditorStore.getInitialState(), true);
    usePackStore.setState(usePackStore.getInitialState(), true);
    useSettingsStore.setState({ defaultLang: "java", units: "m" });
    autoId = useProjectStore.getState().newAuto("Keys").id;
    useProjectStore.getState().updateAuto(autoId, { root: { kind: "group", id: "root", type: "sequence", children: [
      { kind: "composer", id: "d1", composerId: "route" }, { kind: "wait", id: "w1", seconds: 1 },
    ] } });
    useEditorStore.getState().setScreen({ view: "auto", id: autoId });
    render(<PlannerContext.Provider value={planner}><App /></PlannerContext.Provider>);
  });

  it("comes back through the Autos tab with its selection and undo history", () => {
    act(() => useAutoEditorStore.getState().setAutoField({ name: "Renamed" }));
    act(() => useAutoEditorStore.getState().selectNode("d1"));
    openPath();
    expect(useEditorStore.getState().screen).toEqual({ view: "path", id: "route" });
    expect(screen.getByTestId("path-canvas")).toBeInTheDocument();
    // the auto was saved on the way out, and the path has no way back of its own.
    expect(useProjectStore.getState().autos[autoId].name).toBe("Renamed");
    expect(within(screen.getByTestId("editor-header")).queryByRole("button", { name: "Done" })).toBeNull();
    autosTab();
    expect(screen.getByTestId("auto-builder")).toBeInTheDocument();
    expect(useEditorStore.getState().screen).toEqual({ view: "auto", id: autoId, resume: true });
    expect(useAutoEditorStore.getState().selectedNodeId).toBe("d1");
    expect(screen.getByTestId("step-d1")).toHaveAttribute("aria-pressed", "true");
    fireEvent.click(within(screen.getByRole("toolbar", { name: "Auto tools" })).getByRole("button", { name: "undo" }));
    expect(useAutoEditorStore.getState().auto!.name).toBe("Keys");
  });

  it("keeps the panel on the drive when the first Escape back on the auto closes its open drive command", () => {
    useProjectStore.getState().updateAuto(autoId, { root: { kind: "group", id: "root", type: "sequence", children: [
      { kind: "composer", id: "d1", composerId: "route", commands: [{ id: "c1", phase: "during", commandId: "" }] },
    ] } });
    act(() => useAutoEditorStore.getState().loadAuto(autoId));
    act(() => useAutoEditorStore.getState().selectRunCommand("c1"));
    openPath();
    autosTab();
    // back on the auto, the selection it kept shows in the panel.
    const kind = () => screen.getByTestId("auto-panel-kind");
    expect(kind()).toHaveTextContent(/^Drive/);
    expect(useAutoEditorStore.getState().selectedRunCommandId).toBe("c1");
    act(() => { window.dispatchEvent(new KeyboardEvent("keydown", { key: "Escape", cancelable: true })); });
    expect(useAutoEditorStore.getState()).toMatchObject({ selectedRunCommandId: null, selectedNodeId: "d1" });
    expect(kind()).toHaveTextContent(/^Drive/);
  });

  it("saves the path's edits on the way back", () => {
    act(() => useAutoEditorStore.getState().selectNode("d1"));
    openPath();
    act(() => useEditorStore.getState().moveWaypoint(1, 6, 4));
    autosTab();
    expect(useProjectStore.getState().paths.route.waypoints[1].x).toBe(6);
    expect(useEditorStore.getState().screen).toEqual({ view: "auto", id: autoId, resume: true });
  });

  it("comes back with a focused edit saved and the same step selected, ready to play", () => {
    act(() => useAutoEditorStore.getState().selectNode("d1"));
    openPath();
    act(() => useEditorStore.getState().select(1));
    const input = screen.getByLabelText("waypoint x");
    act(() => input.focus());
    fireEvent.change(input, { target: { value: "7.25" } });
    autosTab();
    expect(useProjectStore.getState().paths.route.waypoints[1].x).toBe(7.25);
    expect(useEditorStore.getState().screen).toEqual({ view: "auto", id: autoId, resume: true });
    expect(useAutoEditorStore.getState()).toMatchObject({ selectedNodeId: "d1", editingStepId: null });
    expect(screen.getByTestId("auto-canvas")).toBeVisible();
    expect(screen.queryByTestId("auto-path-field")).toBeNull();
    expect(document.activeElement).toHaveAttribute("data-step-id", "d1");
    fireEvent.click(screen.getByRole("button", { name: "Play auto" }));
    expect(useAutoEditorStore.getState().playing).toBe(true);
    expect(useEditorStore.getState().playing).toBe(false);
  });

  it("opens the auto afresh once it changed, and the Home tab leaves the path", () => {
    act(() => useAutoEditorStore.getState().selectNode("d1"));
    openPath();
    act(() => useProjectStore.getState().updateAuto(autoId, { name: "Changed" }));
    autosTab();
    expect(useAutoEditorStore.getState().selectedNodeId).toBeNull();
    fireEvent.click(screen.getByRole("link", { name: "Home" }));
    expect(screen.getByText("Home", { selector: "p" })).toBeInTheDocument();
    expect(useEditorStore.getState().screen).toEqual({ view: "home" });
  });
});
