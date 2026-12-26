import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { act, cleanup, fireEvent, render, screen, within } from "@testing-library/react";
import { AutoBuilder } from "./AutoBuilder";
import { PlannerContext } from "../../planner/plannerContext";
import type { PlannerService, RoutedPlanRequest } from "../../planner/types";
import { useEditorStore } from "../paths/pathEditorStore";
import { useAutoEditorStore } from "./autoEditorStore";
import { useProjectStore, type PathProject } from "../../workspace/projectStore";
import { DEFAULT_ROBOT, useRobotStore } from "../robot/robotStore";
import { useBindingsStore } from "../bindings/bindingsStore";
import { packDocFromGamePack, usePackStore } from "../packs/packStore";
import { PRESETS } from "../packs/presets";
import { connectorKey } from "./connectors";
import { AUTOSAVE_MS } from "../paths/usePathEditing";
import { useSettingsStore } from "../settings/settingsStore";
import { findNode, runPlanKey, type RunCommand, type SetlistNode } from "./tree";
import { legNumber } from "./runCommands";
import { openSelect } from "../../test/select";
import { makeTransform } from "../../canvas/view/transform";
import { pathTransform } from "../../canvas/view/allianceView";
import { changeCode, codeValue } from "../../test/codeView";
import { commandFlashes } from "../../canvas/path/commandFlash";
import { DEFAULT_THEME } from "../colors/theme";
import { UNIT_CHOICES } from "../../test/quantityDrafts";
import { expectRowRemoveButton } from "../../test/rowRemoveButton";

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
const press = (target: EventTarget, key: string, times = 1) => act(() => {
  for (let i = 0; i < times; i++) target.dispatchEvent(new KeyboardEvent("keydown", { key, bubbles: true, cancelable: true }));
});
/** the panel's Properties: the selected step, or the path edited in place. */
const panel = () => within(screen.getByTestId("editor-panel"));
/** the auto's tool bar on the field: Undo, Redo and Mirror auto. */
const tools = () => within(screen.getByRole("toolbar", { name: "Auto tools" }));

const intake = { id: "intake", label: "Intake", effect: { kind: "none" as const }, driveOwnership: "none" as const,
  codeRefs: { java: "intakeCommand", python: "intake_command", cpp: "makeIntake" } };

/** the auto page on an auto whose steps are `children`, with `path` saved as "route". */
function mount(path: PathProject, children: SetlistNode[], service: PlannerService = planner) {
  localStorage.clear();
  vi.stubGlobal("requestAnimationFrame", () => 0);
  vi.stubGlobal("cancelAnimationFrame", () => {});
  useProjectStore.setState({ paths: { route: structuredClone(path) }, autos: {}, hydrated: true });
  useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT), hydrated: true });
  useBindingsStore.setState({ bindings: { version: 1, commands: [intake], sensors: [] }, hydrated: true });
  useAutoEditorStore.setState(useAutoEditorStore.getInitialState(), true);
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  usePackStore.setState(usePackStore.getInitialState(), true);
  useSettingsStore.setState({ defaultLang: "java", units: "m" });
  const auto = useProjectStore.getState().newAuto("Edit in place");
  useProjectStore.getState().updateAuto(auto.id, { root: { kind: "group", id: "root", type: "sequence", children } });
  useEditorStore.getState().setScreen({ view: "auto", id: auto.id });
  render(<PlannerContext.Provider value={service}><AutoBuilder /></PlannerContext.Provider>);
}

describe("a drive step's path, edited on the auto page", () => {
  beforeEach(() => mount(route, [{ kind: "composer", id: "d1", composerId: "route" }, { kind: "wait", id: "w1", seconds: 1 }]));
  afterEach(() => { cleanup(); vi.unstubAllGlobals(); });

  it("removes a waypoint with the X in the embedded path list and saves the path", () => {
    act(() => useAutoEditorStore.getState().startPathEditing("d1"));
    const remove = within(screen.getByTestId("waypoint-list")).getByRole("button", { name: "Remove Waypoint 1" });
    expectRowRemoveButton(remove);
    fireEvent.click(remove);
    expect(useEditorStore.getState().waypoints.map((waypoint) => waypoint.id)).toEqual(["a"]);
    fireEvent.click(screen.getByRole("button", { name: "Done" }));
    expect(useProjectStore.getState().paths.route.waypoints.map((waypoint) => waypoint.id)).toEqual(["a"]);
    expect(useAutoEditorStore.getState().auto!.root.children.map((node) => node.id)).toEqual(["d1", "w1"]);
  });

  it.each(["none", "step", "waypoint", "wait"])("plays the complete auto with %s selected and retains the editing selection on pause", async (selection) => {
    await act(async () => {});
    const frames = new Map<number, FrameRequestCallback>();
    let id = 0;
    vi.stubGlobal("requestAnimationFrame", (callback: FrameRequestCallback) => { frames.set(++id, callback); return id; });
    vi.stubGlobal("cancelAnimationFrame", (key: number) => frames.delete(key));
    const frame = (time: number) => act(() => {
      const callbacks = [...frames.values()]; frames.clear(); callbacks.forEach((callback) => callback(time));
    });
    act(() => {
      if (selection === "none" || selection === "wait") useAutoEditorStore.getState().selectNode(selection === "none" ? null : "w1");
      else useAutoEditorStore.getState().startPathEditing("d1");
    });
    if (selection === "waypoint") act(() => useEditorStore.getState().select(1));
    const selected = useAutoEditorStore.getState().selectedNodeId;
    fireEvent.click(screen.getByRole("button", { name: "Play auto" }));
    frame(100); frame(350);
    expect(useAutoEditorStore.getState().cursorS).toBeCloseTo(0.25);
    expect(useAutoEditorStore.getState().selectedNodeId).toBe(selected);
    expect(screen.getByTestId("auto-canvas")).toBeVisible();
    fireEvent.click(screen.getByRole("button", { name: "Pause auto" }));
    frame(600);
    expect(useAutoEditorStore.getState().cursorS).toBeCloseTo(0.25);
    expect(screen.getByTestId("auto-canvas")).toBeVisible();
    if (selection === "waypoint") expect(useEditorStore.getState().selected).toBe(1);
    act(() => useAutoEditorStore.getState().setCursorS(0));
    if (selection === "step" || selection === "waypoint") expect(screen.getByTestId("auto-path-field")).toBeVisible();
  });

  it.each(["ctrlKey", "metaKey"])("starts and pauses with %s+Enter while a waypoint input owns focus", (modifier) => {
    act(() => useAutoEditorStore.getState().startPathEditing("d1"));
    act(() => useEditorStore.getState().select(1));
    const input = panel().getByLabelText("waypoint x");
    act(() => input.focus());
    fireEvent.change(input, { target: { value: "6.5" } });
    expect(input).toHaveFocus();
    const press = (repeat = false) => fireEvent.keyDown(input, { key: "Enter", code: "Enter", [modifier]: true, repeat });
    press();
    expect(useAutoEditorStore.getState().playing).toBe(true);
    expect(useEditorStore.getState().waypoints[1].x).toBe(6.5);
    press(true);
    expect(useAutoEditorStore.getState().playing).toBe(true);
    press();
    expect(useAutoEditorStore.getState().playing).toBe(false);
    expect(input).toHaveFocus();
    expect(useEditorStore.getState().selected).toBe(1);
  });

  it.each(["button", "shortcut"])("settles a pending valid code edit before playing through the %s", (control) => {
    fireEvent.click(within(screen.getByRole("tablist", { name: "Panel" })).getByRole("tab", { name: /^Code/ }));
    const code = screen.getByRole("textbox", { name: "Edit in place code, editable" });
    changeCode(code, codeValue(code).replace(".wait(Seconds.of(1))", ".wait(Seconds.of(2))"));
    expect(useAutoEditorStore.getState().codeBlocked).toBe(true);
    if (control === "button") fireEvent.click(screen.getByRole("button", { name: "Play auto" }));
    else fireEvent.keyDown(code, { key: "Enter", ctrlKey: true });
    expect(useAutoEditorStore.getState().codeBlocked).toBe(false);
    expect(useAutoEditorStore.getState().playing).toBe(true);
    expect(useAutoEditorStore.getState().auto!.root.children.at(-1)).toMatchObject({ kind: "wait", seconds: 2 });
  });

  it.each(UNIT_CHOICES.flatMap((preferences) => ["Done", "Escape"].map((exit) => ({ ...preferences, exit }))))(
    "commits a focused input on $exit in $units/$angularUnit/$massUnit and supports edit/play round trips", ({ exit, ...preferences }) => {
      act(() => useSettingsStore.setState(preferences));
      act(() => useAutoEditorStore.getState().startPathEditing("d1"));
      act(() => useEditorStore.getState().select(1));
      const input = panel().getByLabelText("waypoint x");
      act(() => input.focus());
      fireEvent.change(input, { target: { value: preferences.units === "in" ? "250." : "6.5" } });
      if (exit === "Done") fireEvent.click(screen.getByRole("button", { name: "Done" }));
      else fireEvent.keyDown(input, { key: "Escape" });
      const canonical = preferences.units === "in" ? 250 * 0.0254 : 6.5;
      expect(useProjectStore.getState().paths.route.waypoints[1].x).toBe(canonical);
      expect(useAutoEditorStore.getState()).toMatchObject({ selectedNodeId: "d1", editingStepId: null });
      expect(useEditorStore.getState()).toMatchObject({ selected: null, selectedRot: null, selectedZone: null, selectedHook: null, multi: [] });
      expect(document.activeElement).toHaveAttribute("data-step-id", "d1");
      expect(screen.queryByTestId("auto-path-field")).toBeNull();
      fireEvent.click(screen.getByRole("button", { name: "Play auto" }));
      expect(screen.getByTestId("auto-canvas")).toBeVisible();
      expect(useEditorStore.getState().playing).toBe(false);
      fireEvent.click(screen.getByRole("button", { name: "Pause auto" }));
      fireEvent.click(screen.getByRole("button", { name: "Edit path here" }));
      expect(useEditorStore.getState().waypoints[1].x).toBe(canonical);
      expect(useEditorStore.getState().selected).toBeNull();
      expect(screen.getByTestId("auto-path-field")).toBeVisible();
    },
  );

  it("retains an invalid draft when Play settles a pending parse", () => {
    fireEvent.click(within(screen.getByRole("tablist", { name: "Panel" })).getByRole("tab", { name: /^Code/ }));
    const code = screen.getByRole("textbox", { name: "Edit in place code, editable" });
    const invalid = `${codeValue(code)}\n.invalidCall(`;
    changeCode(code, invalid);
    fireEvent.click(screen.getByRole("button", { name: "Play auto" }));
    expect(useAutoEditorStore.getState().playing).toBe(false);
    expect(useAutoEditorStore.getState().codeInvalid).toBe(true);
    expect(codeValue(code)).toBe(invalid);
  });

  it("saves edits and clears waypoint selection between steps that use the same path", () => {
    const auto = useAutoEditorStore.getState().auto!;
    act(() => useAutoEditorStore.getState().replaceAuto({ ...auto, root: { ...auto.root, children: [
      { kind: "composer", id: "d1", composerId: "route" }, { kind: "composer", id: "d2", composerId: "route" },
    ] } }));
    for (const [from, to, x] of [["d1", "d2", 6], ["d2", "d1", 7]] as const) {
      act(() => useAutoEditorStore.getState().startPathEditing(from));
      act(() => { useEditorStore.getState().select(1); useEditorStore.getState().moveWaypoint(1, x, 4); });
      act(() => useAutoEditorStore.getState().startPathEditing(to));
      expect(useAutoEditorStore.getState()).toMatchObject({ selectedNodeId: to, editingStepId: to });
      expect(useEditorStore.getState()).toMatchObject({ selected: null, multi: [] });
      expect(useEditorStore.getState().waypoints[1].x).toBe(x);
      expect(useProjectStore.getState().paths.route.waypoints[1].x).toBe(x);
    }
  });

  it("opens the path from Edit path here: its field, its waypoints in the panel and a waypoint's settings under them", () => {
    act(() => useAutoEditorStore.getState().selectNode("d1"));
    // selecting the drive edits no path.
    expect(screen.queryByTestId("auto-path-field")).toBeNull();
    fireEvent.click(panel().getByRole("button", { name: "Edit path here" }));
    expect(screen.getByTestId("auto-path-field")).toBeInTheDocument();
    expect(useEditorStore.getState().pathId).toBe("route");
    expect(panel().getByTestId("auto-panel-kind")).toHaveTextContent("Editing path · in this auto");
    expect(panel().getByRole("heading", { level: 2 })).toHaveTextContent("Route");
    const rows = within(panel().getByTestId("context-waypoints"));
    fireEvent.click(rows.getByRole("option", { name: "Waypoint 1" }));
    expect(useEditorStore.getState().selected).toBe(1);
    expect(panel().getByTestId("editing-path")).toHaveTextContent("Waypoint 1");
    expect(panel().getByLabelText("waypoint x")).toBeInTheDocument();
    // with no waypoint selected the panel lists the waypoints again.
    act(() => useEditorStore.getState().select(null));
    expect(panel().getByTestId("context-waypoints")).toBeInTheDocument();
    expect(panel().getByRole("heading", { level: 2 })).toHaveTextContent("Route");
    // a wait edits no path, and the auto's own field comes back.
    act(() => useAutoEditorStore.getState().selectNode("w1"));
    expect(screen.queryByTestId("auto-path-field")).toBeNull();
  });

  it("exits path editing with Escape and returns focus to the same step", () => {
    act(() => useAutoEditorStore.getState().startPathEditing("d1"));
    const row = within(panel().getByTestId("context-waypoints")).getByRole("option", { name: "Waypoint 1" });
    fireEvent.pointerDown(row);
    fireEvent.pointerUp(row);
    fireEvent.click(row);
    // the list gives way to the waypoint's settings; Escape from the waypoint's first field leaves editing.
    const field = panel().getByLabelText("waypoint x");
    act(() => field.focus());
    escape(field);
    expect(useEditorStore.getState().selected).toBeNull();
    expect(useAutoEditorStore.getState().selectedNodeId).toBe("d1");
    expect(screen.queryByTestId("auto-path-field")).toBeNull();
    expect(screen.getByTestId("auto-canvas")).toBeVisible();
    expect(document.activeElement).toHaveAttribute("data-step-id", "d1");
  });

  it("closes the field key before Escape leaves path editing", () => {
    act(() => useAutoEditorStore.getState().startPathEditing("d1"));
    const key = screen.getByRole("button", { name: "Field key" });
    fireEvent.click(key);
    act(() => key.focus());
    fireEvent.keyDown(key, { key: "Escape" });
    expect(screen.queryByRole("dialog", { name: "Field key" })).toBeNull();
    expect(screen.getByTestId("auto-path-field")).toBeVisible();
    fireEvent.keyDown(key, { key: "Escape" });
    expect(screen.queryByTestId("auto-path-field")).toBeNull();
  });

  it("undoes the path from the field's tool bar while the path is active, and saves its edits when the step is left", () => {
    act(() => useAutoEditorStore.getState().startPathEditing("d1"));
    const row = within(panel().getByTestId("context-waypoints")).getByRole("option", { name: "Waypoint 1" });
    fireEvent.pointerDown(row);
    fireEvent.pointerUp(row);
    fireEvent.click(row);
    act(() => useEditorStore.getState().moveWaypoint(1, 6, 3));
    expect(useEditorStore.getState().waypoints[1]).toMatchObject({ x: 6, y: 3 });
    fireEvent.click(tools().getByRole("button", { name: "undo" }));
    expect(useEditorStore.getState().waypoints[1]).toMatchObject({ x: 5, y: 4 });
    expect(useAutoEditorStore.getState().auto!.root.children).toHaveLength(2);
    act(() => useEditorStore.getState().moveWaypoint(1, 6, 3));
    act(() => useAutoEditorStore.getState().selectNode(null));
    expect(useProjectStore.getState().paths.route.waypoints[1]).toMatchObject({ x: 6, y: 3 });
  });

  it("keeps a flip's mirrored copy, with edits still waiting to save, when the flip is undone", () => {
    act(() => useAutoEditorStore.getState().startPathEditing("d1"));
    act(() => { useAutoEditorStore.getState().flip("d1"); });
    const copyId = (findNode(useAutoEditorStore.getState().auto!.root as SetlistNode, "d1") as Extract<SetlistNode, { kind: "composer" }>).composerId;
    expect(useEditorStore.getState().pathId).toBe(copyId);
    act(() => useEditorStore.getState().moveWaypoint(1, 6, 3));
    act(() => useAutoEditorStore.getState().undo());
    expect(findNode(useAutoEditorStore.getState().auto!.root as SetlistNode, "d1")).toMatchObject({ composerId: "route" });
    expect(useProjectStore.getState().paths[copyId]?.waypoints[1]).toMatchObject({ x: 6, y: 3 });
  });

  it("asks before a mirror back leaves edits made to the mirrored copy, and keeps the copy either way", () => {
    const mirrorStep = () => panel().getByRole("button", { name: "Mirror step left/right" });
    const drivenPath = () => (findNode(useAutoEditorStore.getState().auto!.root as SetlistNode, "d1") as Extract<SetlistNode, { kind: "composer" }>).composerId;
    act(() => useAutoEditorStore.getState().selectNode("d1"));
    fireEvent.click(mirrorStep());
    const copyId = drivenPath();
    expect(useProjectStore.getState().paths[copyId]).toMatchObject({ name: "Route (mirrored)", mirrorOf: "route" });
    // an edit made in place to the copy, saved when its editing ends.
    act(() => useAutoEditorStore.getState().startPathEditing("d1"));
    act(() => useEditorStore.getState().moveWaypoint(1, 6, 3));
    fireEvent.click(screen.getByRole("button", { name: "Done" }));
    fireEvent.click(mirrorStep());
    const dialog = screen.getByRole("dialog", { name: "Mirror back to the original path?" });
    expect(dialog).toHaveTextContent('"Route (mirrored)" no longer mirrors "Route". Mirroring back drives "Route" in its place and leaves "Route (mirrored)" in Paths as it is.');
    expect(drivenPath()).toBe(copyId);
    fireEvent.click(within(dialog).getByRole("button", { name: "Cancel" }));
    expect(screen.queryByRole("dialog")).toBeNull();
    expect(drivenPath()).toBe(copyId);
    fireEvent.click(mirrorStep());
    fireEvent.click(within(screen.getByRole("dialog")).getByRole("button", { name: "Mirror back" }));
    expect(screen.queryByRole("dialog")).toBeNull();
    expect(drivenPath()).toBe("route");
    expect(useProjectStore.getState().paths[copyId].waypoints[1]).toMatchObject({ x: 6, y: 3 });
  });

  it("keeps a workspace import's copy of the path over edits still waiting to save, and closes a path the import removed", () => {
    act(() => useAutoEditorStore.getState().startPathEditing("d1"));
    act(() => useEditorStore.getState().moveWaypoint(1, 6, 3));
    const imported = { ...structuredClone(route), waypoints: [route.waypoints[0], { ...route.waypoints[1], x: 9 }] };
    act(() => useProjectStore.setState((s) => ({ paths: { route: imported }, generation: s.generation + 1 })));
    expect(useProjectStore.getState().paths.route.waypoints[1]).toMatchObject({ x: 9, y: 4 });
    // the step opens the imported path.
    act(() => useAutoEditorStore.getState().startPathEditing("d1"));
    expect(useEditorStore.getState().waypoints[1]).toMatchObject({ x: 9, y: 4 });
    expect(screen.getByTestId("auto-path-field")).toBeInTheDocument();
    act(() => useProjectStore.setState((s) => ({ paths: {}, generation: s.generation + 1 })));
    act(() => useAutoEditorStore.getState().startPathEditing("d1"));
    expect(screen.queryByTestId("auto-path-field")).toBeNull();
    expect(useProjectStore.getState().paths).toEqual({});
  });

  it("moves a selected waypoint the way an arrow points on screen, for a path of the other alliance too", () => {
    // the auto runs for its first path's alliance, blue; the second path is authored for red.
    const red: PathProject = { ...structuredClone(route), id: "red", name: "Red", origin: "red",
      waypoints: [{ id: "r0", x: 13, y: 2, heading: { fixedRad: Math.PI } }, { id: "r1", x: 11, y: 2, heading: "any" }] };
    const autoId = useAutoEditorStore.getState().auto!.id;
    act(() => {
      useProjectStore.setState((s) => ({ paths: { ...s.paths, red } }));
      useProjectStore.getState().updateAuto(autoId, { root: { kind: "group", id: "root", type: "sequence", children: [
        { kind: "composer", id: "d1", composerId: "route" }, { kind: "composer", id: "d2", composerId: "red" },
      ] } });
      useAutoEditorStore.getState().loadAuto(autoId);
    });
    // the path drawn for its own alliance: right is +x and up is +y, as on the Paths page.
    act(() => useAutoEditorStore.getState().startPathEditing("d1"));
    act(() => useEditorStore.getState().select(1));
    press(screen.getByTestId("auto-path-field"), "ArrowRight", 10);
    press(screen.getByTestId("auto-path-field"), "ArrowUp", 4);
    expect(useEditorStore.getState().waypoints[1].x).toBeCloseTo(5.5);
    expect(useEditorStore.getState().waypoints[1].y).toBeCloseTo(4.2);
    // the red path drawn where blue runs it: the waypoint moves right and up on screen.
    act(() => useAutoEditorStore.getState().startPathEditing("d2"));
    expect(useEditorStore.getState().pathId).toBe("red");
    act(() => useEditorStore.getState().select(1));
    const shown = pathTransform(makeTransform(800, 600, route.fieldLen, route.fieldWid, 0),
      { origin: "red", view: "blue", geometry: { fieldLen: route.fieldLen, fieldWid: route.fieldWid } });
    const onScreen = () => shown.fieldToPx(useEditorStore.getState().waypoints[1].x, useEditorStore.getState().waypoints[1].y);
    const [x0, y0] = onScreen();
    press(screen.getByTestId("auto-path-field"), "ArrowRight", 10);
    const [x1, y1] = onScreen();
    expect(x1 - x0).toBeCloseTo(0.5 * shown.scale);
    expect(y1).toBeCloseTo(y0);
    press(screen.getByTestId("auto-path-field"), "ArrowUp", 4);
    const [x2, y2] = onScreen();
    expect(x2).toBeCloseTo(x1);
    expect(y1 - y2).toBeCloseTo(0.2 * shown.scale);
    // stored in the path's own frame, turned a half turn from the view.
    expect(useEditorStore.getState().waypoints[1].x).toBeCloseTo(10.5);
    expect(useEditorStore.getState().waypoints[1].y).toBeCloseTo(1.8);
  });
});

describe("command edits with a cached embedded path plan", () => {
  const cached = { samples: new Float64Array([0, 1, 4, 0, 1, 4, 5, 4, 0, 0]), stride: 5, count: 2, duration: 4 };
  const advance = async (ms: number) => {
    for (let elapsed = 0; elapsed < ms; elapsed += 10) await act(async () => { await vi.advanceTimersByTimeAsync(10); });
  };
  beforeEach(async () => {
    vi.useFakeTimers();
    mount({ ...route, waypoints: [route.waypoints[0], { ...route.waypoints[1],
      events: [{ id: "hook", name: "intakeCommand", phase: "during" }] }] }, [
      { kind: "composer", id: "drive", composerId: "route" },
    ], { ...planner, planRouted: async () => cached, planPreview: async () => cached });
    await advance(100);
    act(() => useAutoEditorStore.getState().startPathEditing("drive"));
    await advance(100);
    expect(screen.getByTestId("auto-path-field")).toBeVisible();
    expect(useEditorStore.getState().plan).toBe(cached);
  });
  afterEach(() => { cleanup(); vi.useRealTimers(); vi.unstubAllGlobals(); });

  it.each([100, AUTOSAVE_MS + 100])("plays saved hooks and commands after edits settle for %i ms without moving the path", async (settleMs) => {
    let added = "";
    const hookEdits = [
      () => useEditorStore.getState().deleteEvent(1, "hook"),
      () => {
        const editor = useEditorStore.getState();
        editor.addEvent(1);
        added = useEditorStore.getState().waypoints[1].events!.at(-1)!.id;
        editor.updateEvent(1, added, { name: "intakeCommand", phase: "during" });
      },
      ...(["before", "during", "after"] as const).map((phase) => () => useEditorStore.getState().updateEvent(1, added, { phase })),
      ...[0.2, 0.75].map((fraction) => () => useEditorStore.getState().updateEvent(1, added, { phase: "at", fraction })),
      () => useEditorStore.getState().deleteEvent(1, added),
    ];
    const command: RunCommand = { id: "command", commandId: "intake", phase: "during" };
    const commandEdits = [
      () => useAutoEditorStore.getState().addRunCommand("drive", command),
      ...(["before", "during", "after"] as const).map((phase) => () => useAutoEditorStore.getState().putRunCommand("drive", { ...command, phase })),
      ...[0.5, 2].map((seconds) => () => useAutoEditorStore.getState().putRunCommand("drive", { ...command, phase: "at", at: { kind: "matchTime", seconds } })),
      () => useAutoEditorStore.getState().removeRunCommand(command.id),
    ];
    for (const edit of [...hookEdits, ...commandEdits]) {
      act(() => { edit(); });
      await advance(settleMs);
      const events = useEditorStore.getState().waypoints[1].events ?? [];
      if (settleMs > AUTOSAVE_MS) expect(useProjectStore.getState().paths.route.waypoints[1].events ?? []).toEqual(events);
      fireEvent.click(screen.getByRole("button", { name: "Play auto" }));
      expect(useAutoEditorStore.getState().playing).toBe(true);
      expect(screen.getByTestId("auto-canvas")).toBeVisible();
      const saved = useProjectStore.getState().paths.route;
      expect(saved.waypoints[1].events ?? []).toEqual(events);
      expect(saved.waypoints.map(({ x, y }) => [x, y])).toEqual([[1, 4], [5, 4]]);
      expect(useEditorStore.getState().plan).toBe(cached);
      expect(useAutoEditorStore.getState().plans.get("route")).toBe(cached);
      const auto = useProjectStore.getState().autos[useAutoEditorStore.getState().auto!.id];
      const step = findNode(auto.root as SetlistNode, "drive")!;
      const runs = step.kind === "composer" ? step.commands ?? [] : [];
      const interval = (id: string, phase: string, at = 0) => {
        const startS = phase === "after" ? 4 : phase === "at" ? at : 0;
        return { id, startS, endS: phase === "during" ? 4 : startS };
      };
      const expected = [
        ...(saved.waypoints[1].events ?? []).map((event) => interval(event.id, event.phase, (event.fraction ?? 0.5) * 4)),
        ...runs.map((run) => interval(run.id, run.phase, run.at?.kind === "matchTime" ? run.at.seconds : 0)),
      ].sort((a, b) => a.startS - b.startS);
      const timeline = useAutoEditorStore.getState().timeline;
      expect(timeline.commands.map(({ id, startS, endS }) => ({ id, startS, endS }))).toEqual(expected);
      expect(commandFlashes(timeline, [intake], DEFAULT_THEME).map(({ startS, endS }) => [startS, endS]))
        .toEqual(expected.map(({ startS, endS }) => [startS, endS]));
      expect(useAutoEditorStore.getState().livePaths.get("route")?.waypoints[1].events ?? []).toEqual(events);
      fireEvent.click(screen.getByRole("button", { name: "Pause auto" }));
      expect(screen.getByTestId("auto-path-field")).toBeVisible();
    }
  });
});

describe("the drives beside a path edited on the auto page", () => {
  /** a straight drive at 1 m/s from the request's start to its last target. */
  const planRouted = vi.fn(async (request: RoutedPlanRequest) => {
    const end = request.targets.at(-1)!;
    return { samples: new Float64Array([0, request.start.x, request.start.y, 0, 0, 1, end.x, end.y, 0, 0]), stride: 5, count: 2,
      duration: Math.hypot(end.x - request.start.x, end.y - request.start.y) };
  });
  const straight = (id: string, [x0, y0]: [number, number], [x1, y1]: [number, number]): PathProject => ({
    id, name: id, createdAt: 0, updatedAt: 0, fieldLen: 16, fieldWid: 8, maxV: 4, maxA: 3, maxC: 8,
    waypoints: [{ id: `${id}-0`, x: x0, y: y0, heading: { fixedRad: 0 } }, { id: `${id}-1`, x: x1, y: y1, heading: { fixedRad: 0 } }],
  });
  /** `ms` of fake time, 10 ms per act, so React runs the effects of each store change as the page would. */
  const advance = async (ms: number) => {
    for (let t = 0; t < ms; t += 10) await act(async () => { await vi.advanceTimersByTimeAsync(10); });
  };

  beforeEach(() => {
    localStorage.clear();
    vi.useFakeTimers();
    vi.stubGlobal("requestAnimationFrame", (callback: FrameRequestCallback) => setTimeout(() => callback(performance.now()), 16));
    vi.stubGlobal("cancelAnimationFrame", (handle: number) => clearTimeout(handle));
    planRouted.mockClear();
    const pack = { ...structuredClone(PRESETS[0]), fieldLen: 16, fieldWid: 8, fieldCenter: [8, 4] as [number, number], shapes: [] };
    usePackStore.setState({ ...usePackStore.getInitialState(), packs: { [pack.id]: packDocFromGamePack(pack) }, activePackId: pack.id }, true);
    useProjectStore.setState({ paths: { first: straight("first", [1, 2], [3, 2]), second: straight("second", [6, 2], [8, 2]) }, autos: {}, hydrated: true });
    const robot = structuredClone(DEFAULT_ROBOT);
    robot.extensions = [{ id: "out", name: "Intake out", extension: { frontM: 0.3, backM: 0, leftM: 0, rightM: 0 } }];
    useRobotStore.setState({ config: robot, hydrated: true });
    useBindingsStore.setState({ bindings: { version: 1, sensors: [], commands: [{ id: "deploy", label: "Deploy", effect: { kind: "set", target: { ref: "out" } },
      driveOwnership: "none", codeRefs: { java: "deploy", python: "deploy", cpp: "deploy" } }] } as never, hydrated: true });
    useAutoEditorStore.setState(useAutoEditorStore.getInitialState(), true);
    useEditorStore.setState(useEditorStore.getInitialState(), true);
    useSettingsStore.setState({ defaultLang: "java", units: "m" });
    const auto = useProjectStore.getState().newAuto("Beside");
    // the second drive deploys an intake for its whole run, which widens its footprint.
    useProjectStore.getState().updateAuto(auto.id, { root: { kind: "group", id: "root", type: "sequence", children: [
      { kind: "composer", id: "s1", composerId: "first" },
      { kind: "composer", id: "s2", composerId: "second", commands: [{ id: "c1", phase: "during", commandId: "deploy" }] },
    ] } });
    useEditorStore.getState().setScreen({ view: "auto", id: auto.id });
    render(<PlannerContext.Provider value={{ ...planner, planRouted }}><AutoBuilder /></PlannerContext.Provider>);
  });
  afterEach(() => { cleanup(); vi.useRealTimers(); vi.unstubAllGlobals(); });

  it("follow the path of a drive step with a footprint command as it is edited in place, before the edit saves", async () => {
    await advance(300);
    const timeline = () => useAutoEditorStore.getState().timeline;
    // 2 m, the 3 m drive to the second path's start, then 2 m.
    expect(timeline().totalS).toBeCloseTo(7);
    act(() => useAutoEditorStore.getState().startPathEditing("s2"));
    await advance(100);
    act(() => useEditorStore.getState().moveWaypoint(0, 6, 5));
    await advance(300);
    // the edit is not saved yet.
    expect(useProjectStore.getState().paths.second.waypoints[0]).toMatchObject({ x: 6, y: 2 });
    const [connector] = timeline().connectors;
    expect(connector.plan).toBe(useAutoEditorStore.getState().plans.get(connectorKey(connector.connection.nodeId)));
    expect(Array.from(connector.plan!.samples.subarray(6, 8))).toEqual([6, 5]);
    const step = timeline().drives.find((drive) => drive.nodeId === "s2")!;
    expect(Array.from(step.plan.samples.subarray(1, 3))).toEqual([6, 5]);
    expect(step.endS - step.startS).toBeCloseTo(Math.hypot(2, 3));
    expect(timeline().totalS).toBeCloseTo(2 + Math.hypot(3, 3) + Math.hypot(2, 3));
    // the autosave then writes the same path, and nothing plans again.
    planRouted.mockClear();
    await advance(AUTOSAVE_MS);
    expect(useProjectStore.getState().paths.second.waypoints[0]).toMatchObject({ x: 6, y: 5 });
    await advance(300);
    expect(planRouted).not.toHaveBeenCalled();
    expect(timeline().totalS).toBeCloseTo(2 + Math.hypot(3, 3) + Math.hypot(2, 3));
  });

  /** the plans the auto shows, by key, and its timeline's bars. */
  const shown = () => {
    const { plans, timeline } = useAutoEditorStore.getState();
    return {
      plans: Object.fromEntries([...plans].map(([key, plan]) => [key, Array.from(plan.samples)])),
      drives: timeline.drives.map((drive) => [drive.nodeId, drive.startS, drive.endS]),
      connectors: timeline.connectors.map((connector) => [connector.stepId, connector.startS, connector.endS]),
      totalS: timeline.totalS,
    };
  };
  /** the second path driven twice: once deploying the intake, once as it is. */
  const driveSecondTwice = () => {
    const autoId = useAutoEditorStore.getState().auto!.id;
    act(() => {
      useProjectStore.getState().updateAuto(autoId, { root: { kind: "group", id: "root", type: "sequence", children: [
        { kind: "composer", id: "s1", composerId: "first" },
        { kind: "composer", id: "s2", composerId: "second", commands: [{ id: "c1", phase: "during", commandId: "deploy" }] },
        { kind: "composer", id: "s3", composerId: "second" },
      ] } });
      useAutoEditorStore.getState().loadAuto(autoId);
    });
    return autoId;
  };
  const timeline = () => useAutoEditorStore.getState().timeline;
  /** the drive from the second path's end back to its start, before the step that drives it again. */
  const back = () => timeline().connectors.find((c) => c.stepId === "s3")!;

  it("move every drive that depends on a path dragged in place before the drag ends: the steps that drive it and the drives to and from it", async () => {
    driveSecondTwice();
    await advance(300);
    const end = (nodeId: string) => {
      const drive = timeline().drives.find((d) => d.nodeId === nodeId)!;
      return Array.from(drive.plan.samples.subarray((drive.plan.count - 1) * drive.plan.stride + 1, (drive.plan.count - 1) * drive.plan.stride + 3));
    };
    expect(timeline().drives.find((d) => d.nodeId === "s2")!.plan).toBe(useAutoEditorStore.getState().plans.get(runPlanKey("s2")));
    act(() => useAutoEditorStore.getState().startPathEditing("s2"));
    await advance(100);
    // the step bar gives the step after it the time of its drive, the drive to its start included.
    const bar = () => screen.getByTestId("bar-s3").parentElement!.style.flex;
    const barBefore = bar();
    expect(back().endS - back().startS).toBeCloseTo(2);
    act(() => useEditorStore.getState().beginGesture());
    act(() => useEditorStore.getState().moveWaypoint(1, 8, 5));
    await advance(300);
    expect(useEditorStore.getState()._gesture).toBe(true);
    // both drives of the path end where the drag holds it.
    expect(end("s2")).toEqual([8, 5]);
    expect(end("s3")).toEqual([8, 5]);
    expect(timeline().drives.find((d) => d.nodeId === "s2")!.endS - timeline().drives.find((d) => d.nodeId === "s2")!.startS).toBeCloseTo(Math.hypot(2, 3));
    // the drive from its end to its start again starts there too, and its timeline bar has its new length.
    expect(back().plan).toBe(useAutoEditorStore.getState().plans.get(connectorKey(back().connection.nodeId)));
    expect(Array.from(back().plan!.samples.subarray(1, 3))).toEqual([8, 5]);
    expect(back().endS - back().startS).toBeCloseTo(Math.hypot(2, 3));
    expect(bar()).not.toBe(barBefore);
    act(() => useEditorStore.getState().endGesture());
  });

  it("settles a released drag in place to what a fresh load of the saved auto shows", async () => {
    const autoId = driveSecondTwice();
    await advance(300);
    act(() => useAutoEditorStore.getState().startPathEditing("s2"));
    await advance(100);
    act(() => useEditorStore.getState().beginGesture());
    for (const y of [3, 4, 5]) {
      act(() => useEditorStore.getState().moveWaypoint(1, 8, y));
      await advance(10);
    }
    act(() => useEditorStore.getState().endGesture());
    await advance(300);
    const released = shown();
    expect(Array.from(back().plan!.samples.subarray(1, 3))).toEqual([8, 5]);
    // the autosave writes the path as released, and the auto shows the same.
    await advance(AUTOSAVE_MS);
    expect(useProjectStore.getState().paths.second.waypoints[1]).toMatchObject({ x: 8, y: 5 });
    await advance(300);
    expect(shown()).toEqual(released);
    cleanup();
    useAutoEditorStore.setState(useAutoEditorStore.getInitialState(), true);
    useEditorStore.setState(useEditorStore.getInitialState(), true);
    useEditorStore.getState().setScreen({ view: "auto", id: autoId });
    render(<PlannerContext.Provider value={{ ...planner, planRouted }}><AutoBuilder /></PlannerContext.Provider>);
    await advance(300);
    expect(shown()).toEqual(released);
  });

  it.each([
    ["Escape", { key: "Escape" }],
    ["Undo's shortcut", { key: "z", ctrlKey: true }],
  ])("puts every drive back when %s cancels a drag in place", async (_name, keys) => {
    vi.spyOn(HTMLCanvasElement.prototype, "getBoundingClientRect").mockReturnValue(new DOMRect(0, 0, 800, 600));
    vi.spyOn(window, "devicePixelRatio", "get").mockReturnValue(1);
    driveSecondTwice();
    await advance(300);
    act(() => useAutoEditorStore.getState().startPathEditing("s2"));
    await advance(100);
    const original = shown();
    const canvas = within(screen.getByTestId("auto-path-field")).getByTestId("field-canvas");
    const field = makeTransform(800, 600, 16, 8, 0);
    const at = (type: string, x: number, y: number) => {
      const [px, py] = field.fieldToPx(x, y);
      fireEvent(canvas, new MouseEvent(type, { bubbles: true, clientX: px, clientY: py }));
    };
    at("pointermove", 8, 2);
    at("pointerdown", 8, 2);
    at("pointermove", 8, 5);
    await advance(300);
    expect(useEditorStore.getState()._gesture).toBe(true);
    // the drive back to the path's start follows the drag before the key.
    const dragged = useEditorStore.getState().waypoints[1];
    expect(dragged.y).toBeCloseTo(5, 1);
    const [x, y] = back().plan!.samples.subarray(1, 3);
    expect(x).toBeCloseTo(dragged.x, 3);
    expect(y).toBeCloseTo(dragged.y, 3);
    const key = new KeyboardEvent("keydown", { ...keys, bubbles: true, cancelable: true });
    act(() => { window.dispatchEvent(key); });
    expect(key.defaultPrevented).toBe(true);
    at("pointerup", 8, 5);
    await advance(300);
    expect(useEditorStore.getState().waypoints[1]).toMatchObject({ x: 8, y: 2 });
    expect(useEditorStore.getState().past).toHaveLength(0);
    expect(shown()).toEqual(original);
  });
});

describe("the auto preview's passes", () => {
  /** a straight drive at 1 m/s from the request's start to its last target, answered when `answer` says. */
  let answer: (() => Promise<void>) | null = null;
  const planRouted = vi.fn(async (request: RoutedPlanRequest) => {
    if (answer) await answer();
    const end = request.targets.at(-1)!;
    return { samples: new Float64Array([0, request.start.x, request.start.y, 0, 0, 1, end.x, end.y, 0, 0]), stride: 5, count: 2,
      duration: Math.hypot(end.x - request.start.x, end.y - request.start.y) };
  });
  // each path stops at its end, so no route flows into the drive after it
  // and every drive keeps its own plan
  const straight = (id: string, [x0, y0]: [number, number], [x1, y1]: [number, number]): PathProject => ({
    id, name: id, createdAt: 0, updatedAt: 0, fieldLen: 16, fieldWid: 8, maxV: 4, maxA: 3, maxC: 8,
    waypoints: [{ id: `${id}-0`, x: x0, y: y0, heading: { fixedRad: 0 } },
      { id: `${id}-1`, x: x1, y: y1, heading: { fixedRad: 0 }, junction: { type: "stop" } }],
  });
  /** a task of the page's own, which runs after the tasks queued before it; no timer moves. */
  const task = () => act(async () => { await new Promise<void>((resolve) => { const channel = new MessageChannel(); channel.port1.onmessage = () => { channel.port1.close(); resolve(); }; channel.port2.postMessage(null); }); });
  const settle = async () => { for (let i = 0; i < 20; i++) await task(); };
  /** where each request started, as "x,y". */
  const starts = () => planRouted.mock.calls.map(([request]) => `${request.start.x},${request.start.y}`);

  beforeEach(() => {
    localStorage.clear();
    // every timer stays still: what plans does so on tasks of its own.
    vi.useFakeTimers({ toFake: ["setTimeout", "clearTimeout", "setInterval", "clearInterval"] });
    vi.stubGlobal("requestAnimationFrame", () => 0);
    vi.stubGlobal("cancelAnimationFrame", () => {});
    planRouted.mockClear();
    answer = null;
    const pack = { ...structuredClone(PRESETS[0]), fieldLen: 16, fieldWid: 8, fieldCenter: [8, 4] as [number, number], shapes: [] };
    usePackStore.setState({ ...usePackStore.getInitialState(), packs: { [pack.id]: packDocFromGamePack(pack) }, activePackId: pack.id }, true);
    useProjectStore.setState({ paths: { first: straight("first", [1, 2], [3, 2]), second: straight("second", [6, 2], [8, 2]) }, autos: {}, hydrated: true });
    useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT), hydrated: true });
    useBindingsStore.setState({ bindings: { version: 1, commands: [], sensors: [] }, hydrated: true });
    useAutoEditorStore.setState(useAutoEditorStore.getInitialState(), true);
    useEditorStore.setState(useEditorStore.getInitialState(), true);
    useSettingsStore.setState({ defaultLang: "java", units: "m" });
    const auto = useProjectStore.getState().newAuto("Passes");
    useProjectStore.getState().updateAuto(auto.id, { root: { kind: "group", id: "root", type: "sequence", children: [
      { kind: "composer", id: "s1", composerId: "first" }, { kind: "composer", id: "s2", composerId: "second" },
    ] } });
    useEditorStore.getState().setScreen({ view: "auto", id: auto.id });
  });
  afterEach(() => { cleanup(); vi.useRealTimers(); vi.unstubAllGlobals(); });

  const mountPage = () => render(<PlannerContext.Provider value={{ ...planner, planRouted }}><AutoBuilder /></PlannerContext.Provider>);

  it("plans again a route that flows into the next one when the next one changes, on the next task", async () => {
    // the first path ends on the second's start and flows into it
    const flowing = (id: string, [x0, y0]: [number, number], [x1, y1]: [number, number]): PathProject => ({
      ...straight(id, [x0, y0], [x1, y1]),
      waypoints: straight(id, [x0, y0], [x1, y1]).waypoints.map((w) => ({ ...w, junction: undefined })),
    });
    useProjectStore.setState({ paths: { first: flowing("first", [1, 2], [3, 2]), second: flowing("second", [3, 2], [8, 2]) } });
    mountPage();
    await settle();
    expect(planRouted.mock.calls.some(([request]) => request.flow_out)).toBe(true);
    planRouted.mockClear();
    act(() => useProjectStore.getState().updatePath("second", { waypoints: useProjectStore.getState().paths.second.waypoints
      .map((w, i) => i === 1 ? { ...w, x: 9 } : w) }));
    await settle();
    // the second path, and the first, whose exit is negotiated against it
    const asked = planRouted.mock.calls.map(([request]) => request);
    expect(asked.find((request) => request.flow_out)).toMatchObject({ start: { x: 1, y: 2 },
      flow_out: { next: { targets: [{ x: 9, y: 2 }] } } });
    expect(asked.some((request) => request.start.x === 3 && !request.flow_out)).toBe(true);
  });

  it("plans a saved path on the robot's defaults at the defaults it has now, and its own limits within them", async () => {
    // the first path keeps the numbers the defaults had when it was saved; the second has its own
    useProjectStore.setState({ paths: { first: { ...straight("first", [1, 2], [3, 2]), robotLimits: true }, second: straight("second", [6, 2], [8, 2]) } });
    const defaults = { maxV: useSettingsStore.getState().maxV, autoPathLimits: useSettingsStore.getState().autoPathLimits };
    useSettingsStore.setState({ maxV: 1, autoPathLimits: { maxV: false, maxA: true, maxC: true } });
    try {
      mountPage();
      await settle();
      const velocity = (x: number) => planRouted.mock.calls.map(([request]) => request).find((request) => request.start.x === x)!.constraints.max_velocity_mps;
      expect(velocity(1)).toBe(1);
      expect(velocity(6)).toBe(1);
      planRouted.mockClear();
      act(() => useSettingsStore.setState({ maxV: 2 }));
      await settle();
      expect(velocity(1)).toBe(2);
      expect(velocity(6)).toBe(2);
    } finally {
      useSettingsStore.setState(defaults);
    }
  });

  it("plans on the next task after a change, with no timer to wait for", async () => {
    mountPage();
    expect(planRouted).not.toHaveBeenCalled();
    await settle();
    // both paths and the drive from the first's end to the second's start.
    expect(starts()).toEqual(["1,2", "6,2", "3,2"]);
    planRouted.mockClear();
    act(() => useProjectStore.getState().updatePath("second", { waypoints: useProjectStore.getState().paths.second.waypoints
      .map((w, i) => i === 1 ? { ...w, x: 9 } : w) }));
    await settle();
    // the drive to the second's start ends moving into it, so it plans again with it.
    expect(starts()).toEqual(["6,2", "3,2"]);
  });

  it("sends every drive's request at once and commits what they return in one store change", async () => {
    let release!: () => void;
    const held = new Promise<void>((resolve) => { release = resolve; });
    answer = () => held;
    mountPage();
    await settle();
    // all three requests are out before any comes back.
    expect(planRouted).toHaveBeenCalledTimes(3);
    let changes = 0;
    const stop = useAutoEditorStore.subscribe((state, before) => { if (state.plans !== before.plans) changes++; });
    await act(async () => { release(); });
    await settle();
    stop();
    expect(changes).toBe(1);
    expect(useAutoEditorStore.getState().timeline.drives).toHaveLength(2);
    expect(useAutoEditorStore.getState().timeline.connectors[0].plan).toBeDefined();
  });

  it("plans a drive's path once when the drive is selected to edit in place", async () => {
    mountPage();
    await settle();
    planRouted.mockClear();
    act(() => useAutoEditorStore.getState().startPathEditing("s2"));
    await settle();
    // the path's own editor plans it; the auto keeps the plan it made from the same inputs.
    expect(starts()).toEqual(["6,2"]);
    expect(useAutoEditorStore.getState().livePlanned.has("second")).toBe(true);
  });

  it("plans the drive to a path dragged in place on each move, and nothing more once the drag ends", async () => {
    mountPage();
    await settle();
    act(() => useAutoEditorStore.getState().startPathEditing("s2"));
    await settle();
    planRouted.mockClear();
    act(() => useEditorStore.getState().beginGesture());
    const connector = () => useAutoEditorStore.getState().timeline.connectors[0].plan!;
    for (const y of [3, 4, 5]) {
      act(() => useEditorStore.getState().moveWaypoint(0, 6, y));
      await settle();
      // the drive from the first path's end reaches the path where the move left it, while the drag holds.
      expect(Array.from(connector().samples.subarray(6, 8))).toEqual([6, y]);
    }
    // each move plans the path and the drive to its start; the auto's request for the path is the editor's own, which the worker answers from its cache.
    expect(starts().filter((start) => start === "3,2")).toHaveLength(3);
    expect(new Set(starts().filter((start) => start !== "3,2"))).toEqual(new Set(["6,3", "6,4", "6,5"]));
    // the toolbar shows no update for a pass made during the drag.
    expect(screen.queryByTestId("plan-status")).toBeNull();
    const during = planRouted.mock.calls.length;
    const shownAtRelease = connector();
    act(() => useEditorStore.getState().endGesture());
    await settle();
    expect(planRouted).toHaveBeenCalledTimes(during);
    expect(connector()).toBe(shownAtRelease);
  });

  it("lands a pass slower than the limit when no change waits, and stops sharing its requests", async () => {
    // every answer takes 5.5 s, past the 5 s a pass holds its slot.
    answer = () => new Promise<void>((resolve) => { setTimeout(resolve, 5500); });
    const forgetInFlight = vi.fn();
    render(<PlannerContext.Provider value={{ ...planner, planRouted, forgetInFlight }}><AutoBuilder /></PlannerContext.Provider>);
    await settle();
    expect(planRouted).toHaveBeenCalledTimes(3);
    // the toolbar's plan status, which shows nothing once every drive is planned.
    const status = () => screen.queryByTestId("plan-status")?.getAttribute("data-state") ?? "idle";
    expect(status()).toBe("planning");
    await act(async () => { vi.advanceTimersByTime(5000); });
    await settle();
    // abandoned: the backend asks again for what is still in flight, and the answers still count.
    expect(forgetInFlight).toHaveBeenCalledOnce();
    expect(useAutoEditorStore.getState().plans.size).toBe(0);
    await act(async () => { vi.advanceTimersByTime(500); });
    await settle();
    expect(planRouted).toHaveBeenCalledTimes(3);
    expect(useAutoEditorStore.getState().timeline.drives).toHaveLength(2);
    expect(useAutoEditorStore.getState().timeline.connectors[0].plan).toBeDefined();
    expect(status()).toBe("idle");
  });

  it("lets the change that waited behind a slow pass win over the slow pass's late answers", async () => {
    answer = () => new Promise<void>((resolve) => { setTimeout(resolve, 5500); });
    mountPage();
    await settle();
    expect(planRouted).toHaveBeenCalledTimes(3);
    act(() => useProjectStore.getState().updatePath("second", { waypoints: useProjectStore.getState().paths.second.waypoints
      .map((w, i) => i === 1 ? { ...w, x: 9 } : w) }));
    await settle();
    // the edit's pass waits for the slot until the slow one is abandoned.
    expect(planRouted).toHaveBeenCalledTimes(3);
    await act(async () => { vi.advanceTimersByTime(5000); });
    await settle();
    expect(planRouted).toHaveBeenCalledTimes(6);
    // the slow pass's answers come first and are dropped: the edit's pass supersedes it.
    await act(async () => { vi.advanceTimersByTime(500); });
    await settle();
    expect(useAutoEditorStore.getState().plans.size).toBe(0);
    await act(async () => { vi.advanceTimersByTime(5000); });
    await settle();
    expect(Array.from(useAutoEditorStore.getState().plans.get("second")!.samples.subarray(6, 8))).toEqual([9, 2]);
    expect(useAutoEditorStore.getState().timeline.drives).toHaveLength(2);
  });
});

describe("a waypoint of a drive edited in place", () => {
  beforeEach(() => mount(route, [{ kind: "composer", id: "d1", composerId: "route", commands: [
    { id: "c1", phase: "during", commandId: "intake" },
    { id: "c2", leg: "b", phase: "after", commandId: "intake" },
  ] }]));
  afterEach(() => { cleanup(); vi.unstubAllGlobals(); });

  it("lists the drive's waypoints in the auto's words, each with the count of this auto's commands there", () => {
    act(() => useAutoEditorStore.getState().startPathEditing("d1"));
    const list = within(panel().getByTestId("context-waypoints"));
    expect(list.getAllByRole("option").map((row) => row.getAttribute("aria-label"))).toEqual(["Start", "Waypoint 1"]);
    expect(list.getByRole("button", { name: "Add waypoint" })).toBeInTheDocument();
    expect(panel().getByTestId("context-waypoints")).not.toHaveTextContent(/\bleg\b/i);
    // the whole drive's command is no waypoint's; the one after arriving is waypoint 1's.
    expect(list.getAllByRole("img", { name: /in this auto$/ }).map((badge) => badge.getAttribute("aria-label"))).toEqual(["1 command in this auto"]);
    expect(within(list.getByRole("option", { name: "Waypoint 1" })).getByRole("img", { name: "1 command in this auto" })).toBeInTheDocument();
  });

  it("keeps a way back to the step over the waypoint's settings, then this auto's commands at the waypoint", () => {
    act(() => useAutoEditorStore.getState().startPathEditing("d1"));
    act(() => useEditorStore.getState().select(1));
    expect(panel().getByTestId("waypoint-crumb")).toHaveTextContent("Back to the Route step");
    // the waypoint's settings read as the drive from the waypoint before.
    expect(within(screen.getByTestId("wp-getting-here")).getByRole("button", { name: /^From Start/ })).toBeInTheDocument();
    expect(screen.getByTestId("auto-waypoint-inspector")).not.toHaveTextContent(/\bLeg\b/);
    // this auto's commands at the waypoint come last, under their own heading.
    const section = within(screen.getByTestId("auto-waypoint-inspector")).getByTestId("waypoint-step-commands");
    expect(within(section).getAllByRole("button")[0]).toHaveTextContent("Commands in this auto");
    const commands = within(within(section).getByTestId("step-run-commands"));
    expect(commands.getAllByRole("button", { name: /^Edit/ }).map((button) => button.getAttribute("aria-label"))).toEqual(["Edit Intake"]);
    expect(commands.getByRole("button", { name: "Edit Intake" })).toHaveAccessibleDescription("After arriving");
    fireEvent.click(commands.getByRole("button", { name: "add command at this waypoint" }));
    const added = useAutoEditorStore.getState().selectedRunCommandId;
    const step = findNode(useAutoEditorStore.getState().auto!.root as SetlistNode, "d1") as Extract<SetlistNode, { kind: "composer" }>;
    expect(step.commands!.find((entry) => entry.id === added)).toMatchObject({ leg: "b", phase: "after" });
    // the way back ends the editing, back to the step's own settings.
    act(() => useEditorStore.getState().select(1));
    fireEvent.click(panel().getByRole("button", { name: "Back to the Route step" }));
    expect(useEditorStore.getState().selected).toBeNull();
    expect(useAutoEditorStore.getState()).toMatchObject({ selectedNodeId: "d1", editingStepId: null });
    expect(panel().getByRole("heading", { level: 2 })).toHaveTextContent("Route");
    expect(panel().getByTestId("auto-panel-kind")).toHaveTextContent(/^Drive · step 1/);
    expect(panel().getByTestId("step-commands-section")).toHaveTextContent("Waypoint commands");
  });
});

describe("a waypoint command on a path edited in place", () => {
  // a path from code can have no waypoint ids; a leg is stored by the id of the waypoint that ends it.
  const bare: PathProject = { ...route, waypoints: route.waypoints.map(({ id: _id, ...waypoint }) => waypoint) };
  beforeEach(() => mount(bare, [{ kind: "composer", id: "d1", composerId: "route", commands: [{ id: "c1", phase: "during", commandId: "intake" }] }]));
  afterEach(() => { cleanup(); vi.useRealTimers(); vi.unstubAllGlobals(); });

  const commandLeg = () => (findNode(useAutoEditorStore.getState().auto!.root as SetlistNode, "d1") as Extract<SetlistNode, { kind: "composer" }>).commands![0].leg;
  const commands = () => within(screen.getByTestId("step-run-commands"));

  it("stays at the waypoint picked, through an edit of the path in place, its autosave and leaving the step", () => {
    vi.useFakeTimers({ toFake: ["setTimeout", "clearTimeout"] });
    act(() => useAutoEditorStore.getState().selectNode("d1"));
    const head = screen.getByTestId("step-commands-section").querySelector<HTMLElement>(":scope > button")!;
    if (head.getAttribute("aria-expanded") !== "true") fireEvent.click(head);
    fireEvent.click(commands().getByRole("button", { name: "Edit Intake" }));
    fireEvent.click(within(openSelect(screen.getByRole("combobox", { name: "waypoint" }))).getByRole("option", { name: /^Waypoint 1/ }));
    expect(legNumber(useProjectStore.getState().paths.route, commandLeg())).toBe(1);
    act(() => useAutoEditorStore.getState().startPathEditing("d1"));
    expect(useEditorStore.getState().pathId).toBe("route");
    act(() => useEditorStore.getState().moveWaypoint(0, 2, 3));
    act(() => { vi.advanceTimersByTime(AUTOSAVE_MS); });
    expect(useEditorStore.getState().dirty).toBe(false);
    expect(useProjectStore.getState().paths.route.waypoints[0]).toMatchObject({ x: 2, y: 3 });
    act(() => useAutoEditorStore.getState().selectNode(null));
    expect(legNumber(useProjectStore.getState().paths.route, commandLeg())).toBe(1);
    // the step shows the command on leg 1, with no issue.
    act(() => useAutoEditorStore.getState().selectNode("d1"));
    const again = screen.getByTestId("step-commands-section").querySelector<HTMLElement>(":scope > button")!;
    if (again.getAttribute("aria-expanded") !== "true") fireEvent.click(again);
    fireEvent.click(commands().getByRole("button", { name: "Edit Intake" }));
    expect(screen.getByRole("combobox", { name: "waypoint" })).toHaveTextContent(/^Waypoint 1/);
    expect(commands().queryByRole("alert")).toBeNull();
  });

  it("opens a flip's mirrored copy with the ids it was made with, so undoing the flip still removes it", () => {
    act(() => { useAutoEditorStore.getState().flip(null); });
    const copyId = (findNode(useAutoEditorStore.getState().auto!.root as SetlistNode, "d1") as Extract<SetlistNode, { kind: "composer" }>).composerId;
    expect(useProjectStore.getState().paths[copyId]).toMatchObject({ mirrorOf: "route" });
    act(() => useAutoEditorStore.getState().startPathEditing("d1"));
    expect(useEditorStore.getState().pathId).toBe(copyId);
    act(() => useAutoEditorStore.getState().selectNode(null));
    act(() => useAutoEditorStore.getState().undo());
    expect(useProjectStore.getState().paths[copyId]).toBeUndefined();
  });
});
