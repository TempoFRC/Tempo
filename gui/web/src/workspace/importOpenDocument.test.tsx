import { quantizeDocument } from "../units/documentPrecision";
import { beforeEach, describe, expect, it, vi } from "vitest";
import { act, render, screen } from "@testing-library/react";
import App from "../app/App";
import { PlannerContext } from "../planner/plannerContext";
import type { PlannerService } from "../planner/types";
import { useEditorStore } from "../features/paths/pathEditorStore";
import { useAutoEditorStore } from "../features/autos/autoEditorStore";
import { useProjectStore, type AutoProject, type PathProject } from "./projectStore";
import { DEFAULT_ROBOT, useRobotStore } from "../features/robot/robotStore";
import { useBindingsStore } from "../features/bindings/bindingsStore";
import { usePackStore } from "../features/packs/packStore";
import { useSettingsStore } from "../features/settings/settingsStore";
import { applyWorkspace, buildWorkspace } from "./workspace";
import { fireEvent, waitFor } from "@testing-library/react";
import { usePackEditorStore } from "../features/packs/packEditorStore";
import { usePoseEditorStore } from "../features/poses/poseEditorStore";
import { usePoseStore, type NamedPose } from "../features/poses/poseStore";
import { AUTOSAVE_MS } from "../features/paths/usePathEditing";

vi.mock("../features/home/HomeScreen", () => ({ HomeScreen: () => <p>Home</p> }));

const planner: PlannerService = {
  init: async () => {},
  planPreview: async () => ({ samples: new Float64Array(), stride: 5, count: 0, duration: 0 }),
  parsePack: async () => ({ length: 16, width: 8, fieldCenter: [8, 4], symmetry: 0, shapes: [] }),
  loadPack: async () => ({ length: 16.541, width: 8.0693, fieldCenter: [8.2705, 4.03465], symmetry: 0, shapes: [] }),
  planRouted: async () => ({ samples: new Float64Array(), stride: 5, count: 0, duration: 0 }),
};
const route = (x: number): PathProject => ({
  id: "route", name: "Route", createdAt: 0, updatedAt: 0, fieldLen: 16.541, fieldWid: 8.069, maxV: 4, maxA: 3, maxC: 8,
  waypoints: [{ id: "a", x: 1, y: 4, heading: { fixedRad: 0 } }, { id: "b", x, y: 4, heading: "any" }],
});
const auto = (steps: number[]): AutoProject => ({
  id: "auto", name: "Auto", createdAt: 0, updatedAt: 0,
  root: { kind: "group", id: "root", type: "sequence", children: steps.map((seconds, i) => ({ kind: "wait" as const, id: `w${i}`, seconds })) },
});
const FIELD = `[meta]\nname = "Test Field"\nyear = 2026\nversion = 1\n\n[field]\nlengthM = 16.0\nwidthM = 8.0\norigin = "alwaysBlue"\nsymmetry = "rotational"\n`;
const pose = (x: number, name = "Shot"): NamedPose => ({ id: "shot", name, kind: "waypoint", x, y: 4, headingRad: 0, createdAt: 0, updatedAt: 0 });
/** the workspace as it is, with the path, the auto, the pack's text and the pose replaced by `changes`, or left out where null. */
const imported = (changes: { path?: PathProject | null; auto?: AutoProject | null; packToml?: string | null; pose?: NamedPose;
  frameLength?: string }) => {
  const bundle = buildWorkspace(0);
  const paths = { ...bundle.paths }, autos = { ...bundle.autos }, packs = { ...bundle.packs };
  if (changes.path === null) delete paths.route; else if (changes.path) paths.route = changes.path;
  if (changes.auto === null) delete autos.auto; else if (changes.auto) autos.auto = changes.auto;
  if (changes.packToml === null) delete packs.p1; else if (changes.packToml) packs.p1 = { ...packs.p1, toml: changes.packToml };
  return { ...bundle, paths, autos, packs,
    ...(changes.pose ? { poses: { shot: changes.pose } } : {}),
    ...(changes.frameLength ? { robot: { ...bundle.robot, drivetrain: { ...bundle.robot.drivetrain, length: changes.frameLength } } } : {}) };
};
const waits = (a: AutoProject | null | undefined) => a?.root.children.map((c) => c.kind === "wait" ? c.seconds : null);
const settle = () => act(async () => { await vi.advanceTimersByTimeAsync(AUTOSAVE_MS * 2); });

describe("a workspace import while a document is open", () => {
  beforeEach(() => {
    vi.useFakeTimers({ shouldAdvanceTime: true });
    localStorage.clear();
    useProjectStore.setState({ paths: { route: route(5) }, autos: { auto: auto([1]) }, hydrated: true });
    useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT), hydrated: true });
    useBindingsStore.setState({ ...useBindingsStore.getInitialState(), bindings: { version: 1, commands: [], sensors: [] }, hydrated: true });
    useAutoEditorStore.setState(useAutoEditorStore.getInitialState(), true);
    useEditorStore.setState(useEditorStore.getInitialState(), true);
    usePackStore.setState({ ...usePackStore.getInitialState(), hydrated: true,
      packs: { p1: { id: "p1", toml: FIELD, fieldImage: null, createdAt: 1, updatedAt: 1 } }, activePackId: null });
    usePackEditorStore.setState(usePackEditorStore.getInitialState(), true);
    usePoseStore.setState({ poses: { shot: pose(2) } });
    usePoseEditorStore.setState({ selectedId: null, hoverId: null });
    useSettingsStore.setState({ defaultLang: "java" });
    // the Poses field draws its labels with roundRect, which the shared canvas stub leaves out.
    const context = document.createElement("canvas").getContext("2d")!;
    vi.spyOn(HTMLCanvasElement.prototype, "getContext").mockReturnValue({ ...context, roundRect: () => {} } as unknown as CanvasRenderingContext2D);
    return () => { vi.useRealTimers(); vi.restoreAllMocks(); };
  useSettingsStore.setState({ units: "m", angularUnit: "deg", massUnit: "kg" });
  });

  const mount = () => render(<PlannerContext.Provider value={planner}><App /></PlannerContext.Provider>);

  it("reopens the auto from the imported workspace, and the next edit keeps the imported steps", async () => {
    useEditorStore.getState().setScreen({ view: "auto", id: "auto" });
    mount();
    expect(waits(useAutoEditorStore.getState().auto)).toEqual([1]);
    await act(async () => { await applyWorkspace(imported({ auto: auto([2, 3]) })); });
    expect(screen.getByTestId("auto-builder")).toBeInTheDocument();
    expect(waits(useAutoEditorStore.getState().auto)).toEqual([2, 3]);
    act(() => { useAutoEditorStore.getState().addWait("root", 4); });
    await settle();
    expect(waits(useProjectStore.getState().autos.auto)).toEqual([2, 3, 4]);
  });

  it("reloads a mounted auto on a new workspace generation without writing the old copy's pending edit over it", async () => {
    useEditorStore.getState().setScreen({ view: "auto", id: "auto" });
    mount();
    act(() => { useAutoEditorStore.getState().addWait("root", 9); });
    expect(useAutoEditorStore.getState().dirty).toBe(true);
    act(() => useProjectStore.setState((s) => ({ autos: { auto: auto([2, 3]) }, generation: s.generation + 1 })));
    expect(screen.getByTestId("auto-builder")).toBeInTheDocument();
    expect(useAutoEditorStore.getState()).toMatchObject({ dirty: false, past: [] });
    expect(waits(useAutoEditorStore.getState().auto)).toEqual([2, 3]);
    expect(waits(useProjectStore.getState().autos.auto)).toEqual([2, 3]);
    await settle();
    expect(waits(useProjectStore.getState().autos.auto)).toEqual([2, 3]);
  });

  it("closes the auto when the imported workspace does not have it", async () => {
    useEditorStore.getState().setScreen({ view: "auto", id: "auto" });
    mount();
    await act(async () => { await applyWorkspace(imported({ auto: null })); });
    expect(screen.getByText("Home", { selector: "p" })).toBeInTheDocument();
    expect(useProjectStore.getState().autos.auto).toBeUndefined();
  });

  it("reopens the path from the imported workspace, and the next edit keeps the imported waypoints", async () => {
    useEditorStore.getState().setScreen({ view: "path", id: "route" });
    mount();
    expect(useEditorStore.getState().waypoints[1].x).toBe(5);
    await act(async () => { await applyWorkspace(imported({ path: route(9) })); });
    expect(screen.getByTestId("path-canvas")).toBeInTheDocument();
    expect(useEditorStore.getState().waypoints[1].x).toBe(9);
    act(() => { useEditorStore.getState().moveWaypoint(0, 2, 4); });
    await settle();
    expect(useProjectStore.getState().paths.route.waypoints.map((w) => w.x)).toEqual([2, 9]);
  });

  it("closes the path when the imported workspace does not have it", async () => {
    useEditorStore.getState().setScreen({ view: "path", id: "route" });
    mount();
    await act(async () => { await applyWorkspace(imported({ path: null })); });
    expect(screen.getByText("Home", { selector: "p" })).toBeInTheDocument();
    expect(useEditorStore.getState().openPathId).toBeNull();
    expect(useProjectStore.getState().paths.route).toBeUndefined();
  });

  it("reopens the game pack from the imported workspace, and the next edit keeps the imported text", async () => {
    useEditorStore.getState().setScreen({ view: "packs", id: "p1" });
    mount();
    expect(usePackEditorStore.getState().toml).toBe(FIELD);
    const importedToml = FIELD.replace('name = "Test Field"', 'name = "Imported Field"');
    await act(async () => { await applyWorkspace(imported({ packToml: importedToml })); });
    expect(usePackEditorStore.getState().toml).toBe(importedToml);
    act(() => usePackEditorStore.getState().setToml(`${usePackEditorStore.getState().toml}# edited\n`));
    await settle();
    expect(usePackStore.getState().packs.p1.toml).toBe(`${importedToml}# edited\n`);
  });

  it("autosaves the first edit after an import that leaves the open game pack as it was", async () => {
    useEditorStore.getState().setScreen({ view: "packs", id: "p1" });
    mount();
    await act(async () => { await applyWorkspace(imported({})); });
    expect(usePackEditorStore.getState().toml).toBe(FIELD);
    act(() => usePackEditorStore.getState().setToml(`${FIELD}# edited\n`));
    // the pack editor's autosave settles 600 ms after the last edit.
    await act(async () => { await vi.advanceTimersByTimeAsync(600); });
    expect(usePackStore.getState().packs.p1.toml).toBe(`${FIELD}# edited\n`);
  });

  it("autosaves a game pack edited back to what it was loaded with, once the edit was saved", async () => {
    useEditorStore.getState().setScreen({ view: "packs", id: "p1" });
    mount();
    act(() => usePackEditorStore.getState().setToml(`${FIELD}# edited\n`));
    await act(async () => { await vi.advanceTimersByTimeAsync(600); });
    expect(usePackStore.getState().packs.p1.toml).toBe(`${FIELD}# edited\n`);
    act(() => usePackEditorStore.getState().undo());
    expect(usePackEditorStore.getState().toml).toBe(FIELD);
    await act(async () => { await vi.advanceTimersByTimeAsync(600); });
    expect(usePackStore.getState().packs.p1.toml).toBe(FIELD);
  });

  it("closes the game pack when the imported workspace does not have it", async () => {
    useEditorStore.getState().setScreen({ view: "packs", id: "p1" });
    mount();
    await act(async () => { await applyWorkspace(imported({ packToml: null })); });
    expect(useEditorStore.getState().screen).toEqual({ view: "packs" });
    expect(usePackStore.getState().packs.p1).toBeUndefined();
  });

  it("keeps the Poses page on the imported poses, which it edits in place rather than as a copy", async () => {
    useEditorStore.getState().setScreen({ view: "poses" });
    mount();
    act(() => usePoseEditorStore.getState().select("shot"));
    await act(async () => { await applyWorkspace(imported({ pose: pose(7, "Imported shot") })); });
    // The imported workspace uses meters, with a 0.05 m fine nudge.
    act(() => { document.body.dispatchEvent(new KeyboardEvent("keydown", { key: "ArrowRight", bubbles: true, cancelable: true })); });
    await settle();
    expect(usePoseStore.getState().poses.shot).toMatchObject({ name: "Imported shot", x: 7.05, y: 4 });
  });

  it("keeps Robot Configuration on the imported robot, which it edits in place rather than as a copy", async () => {
    useEditorStore.getState().setScreen({ view: "robot" });
    mount();
    await act(async () => { await applyWorkspace(imported({ frameLength: "30 in" })); });
    await waitFor(() => expect(screen.getByLabelText("Length")).toHaveValue("0.762"));
    const mass = screen.getByLabelText("Mass");
    fireEvent.change(mass, { target: { value: "140 lbs" } });
    fireEvent.blur(mass);
    await settle();
    expect(useRobotStore.getState().config).toMatchObject(quantizeDocument({ mass: "63.50293 kg", drivetrain: { length: "30 in" } }));
  });
});
