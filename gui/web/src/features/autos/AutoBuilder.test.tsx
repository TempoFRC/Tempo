import { quantizeDocument } from "../../units/documentPrecision";
import { codeValue, changeCode } from "../../test/codeView";
import { describe, it, expect, beforeEach, vi } from "vitest";
import { render, screen, act, fireEvent, waitFor, within } from "@testing-library/react";
import { AutoBuilder } from "./AutoBuilder";
import { useEditorStore } from "../paths/pathEditorStore";
import { useProjectStore } from "../../workspace/projectStore";
import { useAutoEditorStore } from "./autoEditorStore";
import { useRobotStore, DEFAULT_ROBOT } from "../robot/robotStore";
import { useBindingsStore } from "../bindings/bindingsStore";
import { usePackStore, packDocFromGamePack } from "../packs/packStore";
import { PRESETS } from "../packs/presets";
import { PlannerContext } from "../../planner/plannerContext";
import type { PlanRequest, PlannerService, RoutedPlanRequest } from "../../planner/types";
import type { PathProject } from "../../workspace/projectStore";
import { connectorKey } from "./connectors";
import { placedRunKey, runPlanKey } from "./tree";
import { useSettingsStore } from "../settings/settingsStore";

const mockPlanner: PlannerService = {
  init: async () => {},
  planPreview: async () => ({ samples: new Float64Array(), stride: 5, count: 0, duration: 0 }),
  parsePack: async () => ({ length: 16, width: 8, shapes: [] }),
  loadPack: async () => ({ length: 16.541, width: 8.0693, fieldCenter: [8.2705, 4.03465], symmetry: 0, shapes: [] }),
  planRouted: async () => ({ samples: new Float64Array(), stride: 5, count: 0, duration: 0 }),
};

const renderBuilder = (planner: PlannerService = mockPlanner) =>
  render(<PlannerContext.Provider value={planner}><AutoBuilder /></PlannerContext.Provider>);
/** a tab of the panel: Properties or Code. */
const panelTab = (name: string) => within(screen.getByRole("tablist", { name: "Panel" })).getByRole("tab", { name: new RegExp(`^${name}`) });
/** switches the panel to its Code tab. */
const openCode = () => fireEvent.click(panelTab("Code"));
/** the tool bar floating on the field: Undo, Redo and Mirror auto. */
const autoTools = () => within(screen.getByRole("toolbar", { name: "Auto tools" }));
/** the head of the panel's Properties tab. */
const head = () => screen.getByTestId("auto-panel-head");
/** the count of what stops the code, on the Code tab, or null with none. */
const codeBadge = () => panelTab("Code").querySelector(".right-panel__badge")?.textContent ?? null;
/** a section of the panel, opened when it is closed. */
const section = (testid: string) => {
  const element = screen.getByTestId(testid);
  const toggle = element.querySelector<HTMLElement>(":scope > button[aria-expanded]");
  if (toggle?.getAttribute("aria-expanded") === "false") fireEvent.click(toggle);
  return screen.getByTestId(testid);
};
/** a drive step's Details section, opened. */
const details = () => section("step-details");
/** step `id`'s Needs attention section, with the step selected. */
const stepIssues = (id: string) => {
  fireEvent.click(screen.getByTestId(`step-${id}`));
  return screen.getByTestId("step-issues");
};

describe("AutoBuilder", () => {
  beforeEach(() => {
    vi.useRealTimers();
    localStorage.clear();
    useProjectStore.setState({ paths: {}, autos: {}, hydrated: true });
    useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT), hydrated: true });
    useBindingsStore.setState({ bindings: { version: 1, commands: [], sensors: [] }, hydrated: true });
    useAutoEditorStore.setState(useAutoEditorStore.getInitialState(), true);
    useEditorStore.setState(useEditorStore.getInitialState(), true);
    usePackStore.setState(usePackStore.getInitialState(), true);
    useSettingsStore.setState({ defaultLang: "java" });
  useSettingsStore.setState({ units: "m", angularUnit: "deg", massUnit: "kg" });
  });

  it("loads the routed auto and shows its name", () => {
    const a = useProjectStore.getState().newAuto("Scoring Auto");
    act(() => useEditorStore.getState().setScreen({ view: "auto", id: a.id }));
    renderBuilder();
    expect(within(screen.getByTestId("editor-header")).getByText("Scoring Auto")).toBeTruthy();
    expect(screen.getByTestId("auto-builder")).toBeTruthy();
    // the whole-auto mirror floats on the field with Undo and Redo.
    expect(autoTools().getByRole("button", { name: "Mirror auto" })).toBeDisabled();
  });

  it("writes an edit made inside the autosave delay when the page closes", () => {
    const auto = useProjectStore.getState().newAuto("Close test");
    act(() => useEditorStore.getState().setScreen({ view: "auto", id: auto.id }));
    renderBuilder();
    vi.useFakeTimers();
    act(() => { useAutoEditorStore.getState().addWait(useAutoEditorStore.getState().auto!.root.id, 2); });
    act(() => { vi.advanceTimersByTime(300); });
    act(() => { window.dispatchEvent(new Event("pagehide")); });
    vi.useRealTimers();
    expect(JSON.parse(localStorage.getItem("tempo.autos.v2")!)[auto.id].root.children).toHaveLength(1);
    expect(useAutoEditorStore.getState().dirty).toBe(false);
  });

  it("floats Undo, Redo and Mirror auto on the field, and counts what stops the code on the Code tab", () => {
    const a = useProjectStore.getState().newAuto("Header");
    act(() => useEditorStore.getState().setScreen({ view: "auto", id: a.id }));
    renderBuilder();
    expect(autoTools().getAllByRole("button").map((button) => button.getAttribute("aria-label"))).toEqual(["undo", "redo", "Mirror auto"]);
    expect(autoTools().getByRole("button", { name: "Mirror auto" })).toHaveAttribute("title", "Mirror auto");
    expect(within(screen.getByTestId("editor-canvas")).getByRole("toolbar", { name: "View controls" })).toBeInTheDocument();
    // the header holds the name and the save state alone.
    const header = within(screen.getByTestId("editor-header"));
    expect(header.queryByRole("button", { name: "export" })).toBeNull();
    expect(header.getByText("All changes saved")).toBeInTheDocument();
    expect(within(panelTab("Code")).getByLabelText("1 to fix")).toBeInTheDocument();
    openCode();
    expect(screen.getByTestId("auto-builder").closest(".editor")).toHaveAttribute("data-mode", "code");
  });

  it("names an auto with no steps on its Code tab, with what to add", () => {
    const auto = useProjectStore.getState().newAuto("Empty");
    act(() => useEditorStore.getState().setScreen({ view: "auto", id: auto.id }));
    renderBuilder();
    expect(within(panelTab("Code")).getByLabelText("1 to fix")).toBeInTheDocument();
    openCode();
    expect(screen.getByTestId("auto-problems")).toHaveTextContent("This auto has no steps");
    expect(screen.getByTestId("code-view")).toHaveTextContent("Add a step in Steps");
  });

  it("names each step's own issues in its Needs attention section", () => {
    const auto = useProjectStore.getState().newAuto("Issues");
    useProjectStore.getState().updateAuto(auto.id, { root: { kind: "group", id: "root", type: "sequence", children: [
      { kind: "wait", id: "w1", seconds: 1 }, { kind: "composer", id: "d1", composerId: "" },
      { kind: "wait", id: "w2", seconds: 1 }, { kind: "command", id: "c1", commandId: "" },
    ] } });
    act(() => useEditorStore.getState().setScreen({ view: "auto", id: auto.id }));
    renderBuilder();
    expect(within(panelTab("Code")).getByLabelText("2 to fix")).toBeInTheDocument();
    fireEvent.click(screen.getByTestId("step-w1"));
    expect(screen.queryByTestId("step-issues")).toBeNull();
    fireEvent.click(screen.getByTestId("step-d1"));
    expect(screen.getByTestId("step-issues")).toHaveTextContent(/path/i);
    fireEvent.click(screen.getByTestId("step-c1"));
    expect(screen.getByTestId("step-issues")).toHaveTextContent(/command/i);
  });

  it("gives the auto's length in the playback row, and follows a step's change", () => {
    const auto = useProjectStore.getState().newAuto("Length");
    useProjectStore.getState().updateAuto(auto.id, { root: { kind: "group", id: "root", type: "sequence", children: [
      { kind: "wait", id: "w1", seconds: 3 }, { kind: "wait", id: "w2", seconds: 15.1 },
    ] } });
    act(() => useEditorStore.getState().setScreen({ view: "auto", id: auto.id }));
    renderBuilder();
    const total = screen.getByTestId("playback-total");
    expect(total).toHaveTextContent("18.100 s");
    act(() => useAutoEditorStore.getState().updateTyped("w2", { kind: "wait", seconds: 17.5 }));
    expect(total).toHaveTextContent("20.500 s");
    expect(screen.getByTestId("playback-left")).toHaveTextContent("20.500 s left");
  });

  it("keeps the panel's width for its Code tab, which takes the place of the step's settings", () => {
    const auto = useProjectStore.getState().newAuto("Code width");
    act(() => useEditorStore.getState().setScreen({ view: "auto", id: auto.id }));
    renderBuilder();
    const panel = screen.getByRole("complementary", { name: "Selection" });
    expect(panel).not.toHaveAttribute("data-wide");
    openCode();
    expect(panel).not.toHaveAttribute("data-wide");
    expect(head().closest('[role="tabpanel"]')).toHaveAttribute("hidden");
  });

  it("shows the step graph for an empty auto beside the selected step's settings, and again after the final step is removed", () => {
    const auto = useProjectStore.getState().newAuto("Empty auto");
    useEditorStore.getState().setScreen({ view: "auto", id: auto.id });
    renderBuilder();
    const graph = within(screen.getByTestId("step-graph"));
    expect(graph.getByRole("button", { name: "Add a step" })).toBeEnabled();
    let stepId = "";
    act(() => {
      stepId = useAutoEditorStore.getState().addWait(auto.root.id, 1)!;
      useAutoEditorStore.getState().selectNode(stepId);
    });
    // the selected step is edited in the panel, with the graph still under the field.
    expect(within(screen.getByTestId("editor-panel")).getByLabelText("wait seconds")).toBeInTheDocument();
    expect(graph.getByRole("button", { name: /^Add step after Wait/ })).toBeEnabled();
    act(() => useAutoEditorStore.getState().removeNodeAt(stepId));
    expect(graph.getByRole("button", { name: "Add a step" })).toBeEnabled();
    expect(screen.getByRole("button", { name: "Add step" })).toBeEnabled();
  });

  it("shows the settings of a step selected from the field, and keeps the panel hidden once its key hid it", () => {
    const auto = useProjectStore.getState().newAuto("Field select");
    useProjectStore.getState().updateAuto(auto.id, { root: { kind: "group", id: "root", type: "sequence", children: [
      { kind: "wait", id: "w1", seconds: 1 },
    ] } });
    useEditorStore.getState().setScreen({ view: "auto", id: auto.id });
    renderBuilder();
    const shell = screen.getByTestId("auto-builder").closest(".editor")!;
    expect(screen.queryByLabelText("wait seconds")).toBeNull();
    act(() => useAutoEditorStore.getState().selectNode("w1"));
    expect(within(screen.getByTestId("editor-panel")).getByLabelText("wait seconds")).toBeInTheDocument();
    expect(screen.getByTestId("step-w1")).toHaveAttribute("aria-pressed", "true");
    fireEvent.keyDown(window, { key: "b", code: "KeyB", ctrlKey: true, altKey: true });
    act(() => useAutoEditorStore.getState().selectNode(null));
    act(() => useAutoEditorStore.getState().selectNode("w1"));
    expect(shell).toHaveAttribute("data-panel-hidden", "true");
    expect(useAutoEditorStore.getState().selectedNodeId).toBe("w1");
    fireEvent.keyDown(window, { key: "b", code: "KeyB", ctrlKey: true, altKey: true });
    expect(shell).not.toHaveAttribute("data-panel-hidden");
    expect(within(screen.getByTestId("editor-panel")).getByLabelText("wait seconds")).toBeInTheDocument();
  });

  it("shows the selected step in the panel, and the auto's settings with none", () => {
    const auto = useProjectStore.getState().newAuto("Settings panel");
    useProjectStore.getState().updateAuto(auto.id, { root: { kind: "group", id: "root", type: "sequence", children: [
      { kind: "wait", id: "w1", seconds: 1 },
    ] } });
    useEditorStore.getState().setScreen({ view: "auto", id: auto.id });
    renderBuilder();
    expect(screen.getByTestId("auto-panel-kind")).toHaveTextContent(/^Auto$/);
    expect(within(head()).getByRole("heading", { level: 2 })).toHaveTextContent("Settings panel");
    fireEvent.click(screen.getByTestId("step-w1"));
    expect(screen.getByTestId("auto-panel-kind")).toHaveTextContent(/^Wait · step 1 · /);
    expect(within(head()).getByRole("heading", { level: 2 })).toHaveTextContent("Wait 1 s");
    expect(within(screen.getByTestId("editor-panel")).getByLabelText("wait seconds")).toBeInTheDocument();
    // Start, and empty graph space, select the auto again.
    fireEvent.click(within(screen.getByTestId("step-graph")).getByRole("button", { name: /^Start/ }));
    expect(useAutoEditorStore.getState().selectedNodeId).toBeNull();
    expect(screen.getByTestId("auto-panel-kind")).toHaveTextContent(/^Auto$/);
  });

  it("keeps the selected step's settings under Properties while Code is open, with its actions in the head", () => {
    const auto = useProjectStore.getState().newAuto("Code side");
    useProjectStore.getState().updateAuto(auto.id, { root: { kind: "group", id: "root", type: "sequence", children: [
      { kind: "wait", id: "w1", seconds: 1 },
    ] } });
    useEditorStore.getState().setScreen({ view: "auto", id: auto.id });
    renderBuilder();
    openCode();
    expect(head().closest('[role="tabpanel"]')).toHaveAttribute("hidden");
    act(() => useAutoEditorStore.getState().selectNode("w1"));
    fireEvent.click(panelTab("Properties"));
    // the head names the step's kind, number and time over its name, then acts on it.
    expect(screen.getByTestId("auto-panel-kind")).toHaveTextContent(/^Wait · step 1 · /);
    expect(within(screen.getByTestId("editor-panel")).getByLabelText(/seconds/i)).toBeInTheDocument();
    expect(within(head()).getAllByRole("button").map((button) => button.getAttribute("aria-label")))
      .toEqual(["Duplicate step", "Remove step"]);
    act(() => useAutoEditorStore.getState().selectNode(null));
    expect(screen.getByTestId("auto-panel-kind")).toHaveTextContent(/^Auto$/);
  });

  it("names a group once in its head, chosen while Code is open", () => {
    const drive = path("depot-run", "Depot Run", [1, 4, 0], [5, 4, 0]);
    useProjectStore.setState({ paths: { [drive.id]: drive }, autos: {}, hydrated: true });
    const auto = useProjectStore.getState().newAuto("Group side");
    useProjectStore.getState().updateAuto(auto.id, { root: { kind: "group", id: "root", type: "sequence", children: [
      { kind: "group", id: "g1", type: "deadline", children: [
        { kind: "composer", id: "d1", composerId: drive.id }, { kind: "wait", id: "w1", seconds: 1 },
      ] },
    ] } });
    useEditorStore.getState().setScreen({ view: "auto", id: auto.id });
    renderBuilder();
    openCode();
    act(() => useAutoEditorStore.getState().selectNode("g1"));
    fireEvent.click(panelTab("Properties"));
    const panel = within(screen.getByTestId("editor-panel"));
    expect(panel.getAllByRole("heading", { level: 2 })).toEqual([panel.getByRole("heading", { name: "Deadline" })]);
    // a group is named by its first step's number.
    expect(screen.getByTestId("auto-panel-kind")).toHaveTextContent(/^Group · step 1/);
    expect(within(panel.getByRole("radiogroup", { name: "Type" })).getByRole("radio", { name: "Deadline" })).toHaveAttribute("aria-checked", "true");
    fireEvent.click(within(screen.getByTestId("step-graph")).getByRole("button", { name: /^Start/ }));
    expect(screen.getByTestId("auto-panel-kind")).toHaveTextContent(/^Auto$/);
  });

  it("keeps the selected step when Delete is pressed on a settings control", () => {
    const auto = useProjectStore.getState().newAuto("Settings focus");
    useProjectStore.getState().updateAuto(auto.id, { root: { kind: "group", id: "root", type: "sequence", children: [
      { kind: "command", id: "c1", commandId: "" },
    ] } });
    useEditorStore.getState().setScreen({ view: "auto", id: auto.id });
    renderBuilder();
    act(() => useAutoEditorStore.getState().selectNode("c1"));
    const press = (element: HTMLElement) => act(() => {
      element.focus();
      element.dispatchEvent(new KeyboardEvent("keydown", { key: "Delete", bubbles: true }));
    });
    press(within(head()).getByRole("button", { name: "Duplicate step" }));
    expect(useAutoEditorStore.getState().auto!.root.children).toHaveLength(1);
    // so do Add step, the graph's add button and the step's settings.
    press(screen.getByRole("button", { name: "Add step" }));
    expect(useAutoEditorStore.getState().auto!.root.children).toHaveLength(1);
    press(within(screen.getByTestId("step-graph")).getByRole("button", { name: /^Add step after/ }));
    expect(useAutoEditorStore.getState().auto!.root.children).toHaveLength(1);
    press(within(screen.getByTestId("editor-panel")).getByLabelText("estimated duration"));
    expect(useAutoEditorStore.getState().auto!.root.children).toHaveLength(1);
    press(screen.getByTestId("step-c1"));
    expect(useAutoEditorStore.getState().auto!.root.children).toHaveLength(0);
  });

  it("keeps every step when Delete is pressed on a graph node other than the selected one", () => {
    const auto = useProjectStore.getState().newAuto("Other row");
    useProjectStore.getState().updateAuto(auto.id, { root: { kind: "group", id: "root", type: "sequence", children: [
      { kind: "wait", id: "w1", seconds: 1 }, { kind: "wait", id: "w2", seconds: 2 },
    ] } });
    useEditorStore.getState().setScreen({ view: "auto", id: auto.id });
    renderBuilder();
    act(() => useAutoEditorStore.getState().selectNode("w1"));
    const other = screen.getByTestId("step-w2");
    act(() => { other.focus(); other.dispatchEvent(new KeyboardEvent("keydown", { key: "Delete", bubbles: true })); });
    expect(useAutoEditorStore.getState().auto!.root.children.map((c) => c.id)).toEqual(["w1", "w2"]);
    const own = screen.getByTestId("step-w1");
    act(() => { own.focus(); own.dispatchEvent(new KeyboardEvent("keydown", { key: "Delete", bubbles: true })); });
    expect(useAutoEditorStore.getState().auto!.root.children.map((c) => c.id)).toEqual(["w2"]);
  });

  it("removes the selected step with Delete on the field, and keeps it on the field's view controls", () => {
    const auto = useProjectStore.getState().newAuto("Field keys");
    useProjectStore.getState().updateAuto(auto.id, { root: { kind: "group", id: "root", type: "sequence", children: [
      { kind: "wait", id: "w1", seconds: 1 }, { kind: "wait", id: "w2", seconds: 2 },
    ] } });
    useEditorStore.getState().setScreen({ view: "auto", id: auto.id });
    renderBuilder();
    act(() => useAutoEditorStore.getState().selectNode("w1"));
    const press = (element: HTMLElement) => act(() => {
      element.focus();
      element.dispatchEvent(new KeyboardEvent("keydown", { key: "Delete", bubbles: true }));
    });
    const controls = within(screen.getByRole("toolbar", { name: "View controls" }));
    press(controls.getByRole("button", { name: "Full field" }));
    press(controls.getByRole("button", { name: "Zoom in" }));
    press(controls.getByRole("button", { name: "Fit auto" }));
    press(screen.getByRole("button", { name: "Game pack overlays" }));
    press(screen.getByRole("button", { name: "Field key" }));
    expect(useAutoEditorStore.getState().auto!.root.children.map((c) => c.id)).toEqual(["w1", "w2"]);
    press(screen.getByTestId("auto-canvas"));
    expect(useAutoEditorStore.getState().auto!.root.children.map((c) => c.id)).toEqual(["w2"]);
  });

  it("keeps the selected step when Delete is pressed while the code is blocked", () => {
    const auto = useProjectStore.getState().newAuto("Blocked auto");
    useProjectStore.getState().updateAuto(auto.id, { root: { kind: "group", id: "root", type: "sequence", children: [
      { kind: "wait", id: "w1", seconds: 1 },
    ] } });
    useEditorStore.getState().setScreen({ view: "auto", id: auto.id });
    renderBuilder();
    act(() => {
      useAutoEditorStore.getState().selectNode("w1");
      useAutoEditorStore.getState().setCodeBlocked(true);
    });
    act(() => { window.dispatchEvent(new KeyboardEvent("keydown", { key: "Delete" })); });
    expect(useAutoEditorStore.getState().auto!.root.children.map((c) => c.id)).toEqual(["w1"]);
    act(() => useAutoEditorStore.getState().setCodeBlocked(false));
    act(() => { window.dispatchEvent(new KeyboardEvent("keydown", { key: "Delete" })); });
    expect(useAutoEditorStore.getState().auto!.root.children).toEqual([]);
  });

  it("refreshes command intervals when path hooks change without a new drive plan", async () => {
    const drive = path("route", "Route", [1, 2, 0], [3, 2, 0]);
    drive.waypoints[1].events = [{ id: "hook", name: "intake", phase: "during" }];
    useProjectStore.setState({ paths: { [drive.id]: drive } });
    const auto = useProjectStore.getState().newAuto("Hooks");
    useProjectStore.getState().updateAuto(auto.id, { root: { kind: "group", id: "root", type: "sequence", children: [
      { kind: "composer", id: "run", composerId: drive.id },
    ] } });
    useEditorStore.getState().setScreen({ view: "auto", id: auto.id });
    const plan = { samples: new Float64Array([0, 1, 2, 0, 0, 2, 3, 2, 0, 0]), stride: 5, count: 2, duration: 2 };
    const planRouted = vi.fn(async () => plan);
    renderBuilder({ ...mockPlanner, planRouted });
    await waitFor(() => expect(useAutoEditorStore.getState().timeline.drives).toHaveLength(1));
    const planned = useAutoEditorStore.getState().timeline.drives[0].plan;
    for (const name of ["shoot", "aim", "intake"]) {
      act(() => useProjectStore.getState().updatePath(drive.id, { waypoints: [drive.waypoints[0], {
        ...drive.waypoints[1], events: [{ id: "hook", name, phase: "during" }],
      }] }));
      await waitFor(() => expect(useAutoEditorStore.getState().timeline.commands).toEqual([
        expect.objectContaining({ id: "hook", command: { name }, startS: 0, endS: 2 }),
      ]));
      expect(useAutoEditorStore.getState().timeline.drives[0].plan).toBe(planned);
    }
  });

  it("re-plans only the paths that changed, and the connecting drives that start or end on them", async () => {
    const pack = { ...structuredClone(PRESETS[0]), fieldLen: 16, fieldWid: 8, fieldCenter: [8, 4] as [number, number], shapes: [] };
    usePackStore.setState({ packs: { [pack.id]: packDocFromGamePack(pack) }, activePackId: pack.id });
    const first = { ...stopping(path("first", "First", [1, 2, 0], [3, 2, 0])), fieldLen: 16, fieldWid: 8 };
    const second = { ...path("second", "Second", [6, 2, 0], [8, 2, 0]), fieldLen: 16, fieldWid: 8 };
    useProjectStore.setState({ paths: { first, second } });
    const auto = useProjectStore.getState().newAuto("Two drives");
    useProjectStore.getState().updateAuto(auto.id, { root: { kind: "group", id: "root", type: "sequence", children: [
      { kind: "composer", id: "s1", composerId: "first" }, { kind: "composer", id: "s2", composerId: "second" },
    ] } });
    useEditorStore.getState().setScreen({ view: "auto", id: auto.id });
    let fail: string | null = null;
    const planRouted = vi.fn(async (request: RoutedPlanRequest) => {
      if (fail && request.start.x === 6) throw new Error(fail);
      const end = request.targets.at(-1)!;
      return { samples: new Float64Array([0, request.start.x, request.start.y, 0, 0, 1, end.x, end.y, 0, 0]), stride: 5, count: 2, duration: 1 };
    });
    /** where each request started, in the order the pass made them. */
    const starts = () => planRouted.mock.calls.map(([request]) => `${request.start.x},${request.start.y}`);
    const pass = async (edit: () => void, calls: number) => {
      planRouted.mockClear();
      act(edit);
      await waitFor(() => expect(planRouted).toHaveBeenCalledTimes(calls));
      // the pass is over once the toolbar stops planning, and nothing else is asked.
      await waitFor(() => expect(screen.queryByTestId("plan-status")?.getAttribute("data-state") ?? "idle").not.toBe("planning"));
      expect(planRouted).toHaveBeenCalledTimes(calls);
    };
    const move = (id: string, index: number, x: number, y: number) => {
      const saved = useProjectStore.getState().paths[id];
      useProjectStore.getState().updatePath(id, { waypoints: saved.waypoints.map((w, i) => i === index ? { ...w, x, y } : w) });
    };
    renderBuilder({ ...mockPlanner, planRouted });
    await waitFor(() => expect(planRouted).toHaveBeenCalledTimes(3));
    expect(starts()).toEqual(["1,2", "6,2", "3,2"]);
    // the second path's end: that path, and the drive that ends moving into it.
    await pass(() => move("second", 1, 9, 2), 2);
    expect(starts()).toEqual(["6,2", "3,2"]);
    // its start: the path and the drive to it.
    await pass(() => move("second", 0, 6, 3), 2);
    expect(starts()).toEqual(["6,3", "3,2"]);
    expect(planRouted.mock.calls[1][0].targets.at(-1)).toMatchObject({ x: 6, y: 3 });
    // the first path's end: the path and the drive from it.
    await pass(() => move("first", 1, 3, 1), 2);
    expect(starts()).toEqual(["1,2", "3,1"]);
    expect(useAutoEditorStore.getState().timeline.drives.map((d) => d.plan.samples[6])).toEqual([3, 9]);
    // a drive the planner threw on is tried again by the next pass, whatever changed.
    fail = "no route";
    await pass(() => move("second", 0, 6, 2), 2);
    expect(screen.getByTestId("plan-status")).toHaveAttribute("data-state", "blocked");
    await pass(() => move("first", 0, 1, 3), 2);
    expect(starts()).toEqual(["1,3", "6,2"]);
    expect(screen.getByTestId("plan-status")).toHaveAttribute("data-state", "blocked");
    // Try again plans every drive.
    fail = null;
    await pass(() => fireEvent.click(within(screen.getByTestId("plan-status")).getByRole("button", { name: "Try again" })), 3);
    expect(screen.queryByTestId("plan-status")).toBeNull();
  });

  it("shows a live plan for a path in place of its planned one without planning it again", async () => {
    const pack = { ...structuredClone(PRESETS[0]), fieldLen: 16, fieldWid: 8, fieldCenter: [8, 4] as [number, number], shapes: [] };
    usePackStore.setState({ packs: { [pack.id]: packDocFromGamePack(pack) }, activePackId: pack.id });
    const first = { ...stopping(path("first", "First", [1, 2, 0], [3, 2, 0])), fieldLen: 16, fieldWid: 8 };
    const second = { ...path("second", "Second", [3, 2, 0], [8, 2, 0]), fieldLen: 16, fieldWid: 8 };
    useProjectStore.setState({ paths: { first, second } });
    const auto = useProjectStore.getState().newAuto("Live");
    useProjectStore.getState().updateAuto(auto.id, { root: { kind: "group", id: "root", type: "sequence", children: [
      { kind: "composer", id: "s1", composerId: "first" }, { kind: "composer", id: "s2", composerId: "second" },
    ] } });
    useEditorStore.getState().setScreen({ view: "auto", id: auto.id });
    const planRouted = vi.fn(async (request: RoutedPlanRequest) => {
      const end = request.targets.at(-1)!;
      return { samples: new Float64Array([0, request.start.x, request.start.y, 0, 0, 1, end.x, end.y, 0, 0]), stride: 5, count: 2, duration: 1 };
    });
    renderBuilder({ ...mockPlanner, planRouted });
    await waitFor(() => expect(useAutoEditorStore.getState().timeline.drives).toHaveLength(2));
    const live = { samples: new Float64Array([0, 1, 2, 0, 0, 2.5, 4, 5, 0, 0]), stride: 5, count: 2, duration: 2.5 };
    act(() => useAutoEditorStore.getState().setLivePlan("first", live));
    expect(useAutoEditorStore.getState().timeline.drives[0].plan).toBe(live);
    expect(useAutoEditorStore.getState().timeline.totalS).toBe(3.5);
    // a pass for another path leaves the first path's planned plan alone.
    planRouted.mockClear();
    act(() => useProjectStore.getState().updatePath("second", { waypoints: [second.waypoints[0], { ...second.waypoints[1], x: 9 }] }));
    await waitFor(() => expect(planRouted).toHaveBeenCalledOnce());
    expect(planRouted.mock.calls[0][0].start).toMatchObject({ x: 3, y: 2 });
    expect(useAutoEditorStore.getState().timeline.drives[0].plan).toBe(live);
    act(() => useAutoEditorStore.getState().setLivePlan("first", null));
    expect(useAutoEditorStore.getState().timeline.drives[0].plan.samples[6]).toBe(3);
    expect(useAutoEditorStore.getState().timeline.totalS).toBe(2);
  });

  it("aligns red-authored paths to the first blue path for planning and validates their joined boundary", async () => {
    const pack = { ...structuredClone(PRESETS[0]), fieldLen: 16, fieldWid: 8, fieldCenter: [8, 4] as [number, number], shapes: [] };
    usePackStore.setState({ packs: { [pack.id]: packDocFromGamePack(pack) }, activePackId: pack.id });
    const blue = { ...stopping(path("blue", "Blue", [1, 2, 0], [3, 2, 0])), fieldLen: 16, fieldWid: 8, origin: "blue" as const };
    const red = { ...path("red", "Red", [13, 6, Math.PI], [12, 6, Math.PI]), fieldLen: 16, fieldWid: 8, origin: "red" as const };
    useProjectStore.setState({ paths: { blue, red } });
    const auto = useProjectStore.getState().newAuto("Mixed auto");
    useProjectStore.getState().updateAuto(auto.id, { root: { kind: "group", id: "root", type: "sequence", children: [
      { kind: "composer", id: "blue-step", composerId: "blue" }, { kind: "composer", id: "red-step", composerId: "red" },
    ] } });
    useEditorStore.getState().setScreen({ view: "auto", id: auto.id });
    const planRouted = vi.fn(async (request: RoutedPlanRequest) => ({
      samples: new Float64Array([0, request.start.x, request.start.y, request.start.heading, 0,
        1, request.targets[0].x, request.targets[0].y, request.start.heading, 0]),
      stride: 5, count: 2, duration: 1,
    }));
    renderBuilder({ ...mockPlanner, planRouted });
    await waitFor(() => expect(planRouted).toHaveBeenCalledTimes(2));
    expect(planRouted.mock.calls.map(([request]) => request.alliance)).toEqual([0, 0]);
    expect(planRouted.mock.calls[1][0]).toMatchObject({ start: { x: 3, y: 2 }, targets: [{ x: 4, y: 2 }] });
    expect(planRouted.mock.calls[1][0].start.heading).toBeCloseTo(0);
    expect(codeBadge()).toBeNull();
    expect(useProjectStore.getState().paths.red).toEqual(quantizeDocument(red));
    expect(useAutoEditorStore.getState().timeline.drives[1].plan.samples.slice(1, 3)).toEqual(new Float64Array([3, 2]));
    // the red step's settings say it runs flipped; the blue step's say nothing.
    act(() => useAutoEditorStore.getState().selectNode("red-step"));
    expect(within(details()).getByTestId("step-alliance-note")).toHaveTextContent("Red, flipped for Blue");
    act(() => useAutoEditorStore.getState().selectNode("blue-step"));
    expect(within(details()).queryByTestId("step-alliance-note")).toBeNull();
  });

  it("clears old-frame plans and stops playback as soon as the first path changes alliance", async () => {
    const drive = path("route", "Route", [1, 2, 0], [3, 2, 0]);
    useProjectStore.setState({ paths: { route: drive } });
    const auto = useProjectStore.getState().newAuto("Auto");
    useProjectStore.getState().updateAuto(auto.id, { root: { kind: "group", id: "root", type: "sequence", children: [
      { kind: "composer", id: "drive", composerId: "route" },
    ] } });
    useEditorStore.getState().setScreen({ view: "auto", id: auto.id });
    const plan = { samples: new Float64Array([0, 1, 2, 0, 0, 1, 3, 2, 0, 0]), stride: 5, count: 2, duration: 1 };
    renderBuilder({ ...mockPlanner, planRouted: async () => plan });
    await waitFor(() => expect(useAutoEditorStore.getState().plans.has("route")).toBe(true));
    act(() => useAutoEditorStore.getState().setPlaying(true));
    act(() => useProjectStore.getState().updatePath("route", { origin: "red" }));
    expect(useAutoEditorStore.getState().plans.size).toBe(0);
    expect(useAutoEditorStore.getState().playing).toBe(false);
    expect(useAutoEditorStore.getState().timeline.drives).toEqual([]);
  });

  it("renames from a double click on the title, preserves unsaved steps, and undoes the name separately", () => {
    const auto = useProjectStore.getState().newAuto("Scoring Auto");
    useEditorStore.getState().setScreen({ view: "auto", id: auto.id });
    renderBuilder();
    act(() => useAutoEditorStore.getState().addWait(auto.root.id, 1));
    fireEvent.doubleClick(screen.getByRole("button", { name: "Scoring Auto" }));
    const input = screen.getByRole("textbox", { name: "Auto name" });
    fireEvent.change(input, { target: { value: "Pickup Auto" } });
    fireEvent.keyDown(input, { key: "Enter" });
    expect(within(screen.getByTestId("editor-header")).getByRole("heading", { name: "Pickup Auto" })).toBeVisible();
    expect(useAutoEditorStore.getState().auto!.root.children).toHaveLength(1);
    fireEvent.click(autoTools().getByRole("button", { name: "undo" }));
    expect(within(screen.getByTestId("editor-header")).getByRole("heading", { name: "Scoring Auto" })).toBeVisible();
    expect(useAutoEditorStore.getState().auto!.root.children).toHaveLength(1);
    fireEvent.click(autoTools().getByRole("button", { name: "redo" }));
    act(() => useAutoEditorStore.getState().save());
    expect(useProjectStore.getState().autos[auto.id].name).toBe("Pickup Auto");
    expect(useEditorStore.getState().screen).toEqual({ view: "auto", id: auto.id });
  });

  it("identifies the path whose routed preview failed and clears the notice after retry", async () => {
    const pk = structuredClone(PRESETS[0]);
    usePackStore.setState({ packs: { [pk.id]: packDocFromGamePack(pk) }, activePackId: pk.id });
    const drive = path("route", "Depot Run", [1, 4, 0], [5, 4, 0]);
    useProjectStore.setState({ paths: { route: drive } });
    const auto = useProjectStore.getState().newAuto("Auto");
    useProjectStore.getState().updateAuto(auto.id, { root: { kind: "group", id: "root", type: "sequence", children: [
      { kind: "composer", id: "drive", composerId: "route" },
    ] } });
    useEditorStore.getState().setScreen({ view: "auto", id: auto.id });
    const preview = { samples: new Float64Array([0,1,4,0,0, 2,5,4,0,0]), stride: 5, count: 2, duration: 2 };
    const planRouted = vi.fn(async () => preview).mockRejectedValueOnce(new Error("Waypoint is inside the hub"));
    const planPreview = vi.fn(async () => preview);
    renderBuilder({ ...mockPlanner, planRouted, planPreview });
    await screen.findByText("Unable to plan route");
    expect(planPreview).not.toHaveBeenCalled();
    expect(useAutoEditorStore.getState().plans.has("route")).toBe(false);
    expect(screen.getByTestId("plan-status")).toHaveTextContent("Depot Run: Waypoint is inside the hub");
    fireEvent.click(screen.getByRole("button", { name: "Try again" }));
    await waitFor(() => expect(planRouted).toHaveBeenCalledTimes(2));
    await waitFor(() => expect(screen.queryByTestId("plan-status")).toBeNull());
  });

  // Without a pack a swerve drive plans on an empty field with the routed planner, since it
  // always turns under limits, and a tank plans the plain geometry preview.
  it.each([
    ["swerve", "planRouted"],
    ["differential", "planPreview"],
  ] as const)("clears a failed packless %s preview instead of keeping a previous auto route", async (drivetrainType, failing) => {
    useRobotStore.getState().setRobot({ drivetrainType });
    const drive = path("route", "Depot Run", [1, 4, 0], [5, 4, 0]);
    useProjectStore.setState({ paths: { route: drive } });
    const auto = useProjectStore.getState().newAuto("Auto");
    useProjectStore.getState().updateAuto(auto.id, { root: { kind: "group", id: "root", type: "sequence", children: [
      { kind: "composer", id: "drive", composerId: "route" },
    ] } });
    useEditorStore.getState().setScreen({ view: "auto", id: auto.id });
    const other = failing === "planRouted" ? "planPreview" : "planRouted";
    const answered = vi.fn(async () => ({ samples: new Float64Array([0,1,4,0,0, 2,5,4,0,0]), stride: 5, count: 2, duration: 2 }));
    renderBuilder({ ...mockPlanner, [failing]: async () => { throw new Error("preview worker disconnected"); }, [other]: answered });
    act(() => {
      useAutoEditorStore.getState().setPlan("route", { samples: new Float64Array([0,1,4,0,0, 2,5,4,0,0]), stride: 5, count: 2, duration: 2 });
      useAutoEditorStore.getState().setPlaying(true);
    });
    await screen.findByText("Unable to plan route");
    expect(screen.getByTestId("plan-status")).toHaveTextContent("Unable to plan routeDepot Run: preview worker disconnectedChoose game pack");
    expect(useAutoEditorStore.getState().plans.has("route")).toBe(false);
    expect(screen.getByRole("button", { name: "Play auto" })).toBeDisabled();
    // the failure is shown, not papered over with the other planner's plan
    expect(answered).not.toHaveBeenCalled();
  });

  it.each(["empty", "removed"])("clears the auto preview when a referenced path is %s", async (change) => {
    const drive = path("route", "Depot Run", [1, 4, 0], [5, 4, 0]);
    useProjectStore.setState({ paths: { route: drive } });
    const auto = useProjectStore.getState().newAuto("Auto");
    useProjectStore.getState().updateAuto(auto.id, { root: { kind: "group", id: "root", type: "sequence", children: [
      { kind: "composer", id: "drive", composerId: "route" },
    ] } });
    useEditorStore.getState().setScreen({ view: "auto", id: auto.id });
    renderBuilder({ ...mockPlanner, planRouted: async () => ({ samples: new Float64Array([0,1,4,0,0, 2,5,4,0,0]), stride: 5, count: 2, duration: 2 }) });
    await waitFor(() => expect(useAutoEditorStore.getState().plans.has("route")).toBe(true));
    act(() => {
      useAutoEditorStore.getState().setPlaying(true);
      if (change === "empty") useProjectStore.getState().updatePath("route", { waypoints: [] });
      else useProjectStore.setState({ paths: {} });
    });
    await waitFor(() => expect(useAutoEditorStore.getState().plans.has("route")).toBe(false));
    expect(useAutoEditorStore.getState().playing).toBe(false);
    expect(useAutoEditorStore.getState().timeline.drives).toEqual([]);
  });

  it("removes a failed targeted path from preview and disables partial-auto playback", async () => {
    const pk = structuredClone(PRESETS[0]);
    usePackStore.setState({ packs: { [pk.id]: packDocFromGamePack(pk) }, activePackId: pk.id });
    const path = (id: string): PathProject => ({ id, name: id, createdAt: 0, updatedAt: 0,
      waypoints: [{ x: 2, y: 2, heading: { fixedRad: 0 } }, { x: 8, y: 6, heading: "any" }],
      fieldLen: 16.541, fieldWid: 8.069, maxV: 3, maxA: 2, maxC: 2,
    });
    const required = path("required");
    required.waypoints[1].crossings = [{ terrainId: "bumpLeft", allowanceM: 0, target: { xM: 4.5, yM: 5.5 } }];
    useProjectStore.setState({ paths: { required, after: path("after") } });
    const auto = useProjectStore.getState().newAuto("Crossing auto");
    useProjectStore.getState().updateAuto(auto.id, { root: { kind: "group", id: "g", type: "sequence", children: [
      { kind: "composer", id: "first", composerId: "required" }, { kind: "composer", id: "second", composerId: "after" },
    ] } });
    useEditorStore.getState().setScreen({ view: "auto", id: auto.id });
    const preview = { samples: new Float64Array([0, 2, 2, 0, 0, 2, 8, 6, 0, 0]), stride: 5, count: 2, duration: 2 };
    const planPreview = vi.fn(async () => preview);
    const planner: PlannerService = { ...mockPlanner, planPreview, planRouted: async (request) => {
      if (request.targets.some((target) => target.cross?.length)) throw new Error("target blocked");
      return preview;
    } };
    renderBuilder(planner);
    act(() => { useAutoEditorStore.getState().setPlan("required", preview); useAutoEditorStore.getState().setPlaying(true); });
    await waitFor(() => expect(screen.getByTestId("plan-status")).toHaveAttribute("data-state", "blocked"));
    expect(useAutoEditorStore.getState().plans.has("required")).toBe(false);
    expect(useAutoEditorStore.getState().plans.has("after")).toBe(true);
    expect(useAutoEditorStore.getState().playing).toBe(false);
    expect(screen.getByRole("button", { name: "Play auto" })).toBeDisabled();
    expect(planPreview).not.toHaveBeenCalled();
  });

  // Without a pack a swerve preview plans on an empty field, under the robot's angular limits.
  it("passes referenced path rotation targets into preview planning without a pack", async () => {
    vi.useFakeTimers();
    const planPreview = vi.fn(async (_req: PlanRequest) => ({ samples: new Float64Array(), stride: 5, count: 0, duration: 0 }));
    const planRouted = vi.fn(async (_req: RoutedPlanRequest) => ({ samples: new Float64Array(), stride: 5, count: 0, duration: 0 }));
    const loadPack = vi.fn(mockPlanner.loadPack);
    const planner: PlannerService = { ...mockPlanner, planPreview, planRouted, loadPack };
    useProjectStore.setState({
      paths: {
        p1: {
          id: "p1",
          name: "Rotate",
          createdAt: 0,
          updatedAt: 0,
          waypoints: [{ x: 0, y: 0, heading: { fixedRad: 0 } }, { x: 2, y: 0, heading: "any" }],
          rotTargets: [{ id: "rt", kind: "angle", segment: 1, at: 0.4, rad: 90 * (Math.PI / 180) }],
          fieldLen: 16.541,
          fieldWid: 8.069,
          maxV: 4,
          maxA: 3,
          maxC: 8,
        } as any,
      },
      autos: {},
      hydrated: true,
    });
    const a = useProjectStore.getState().newAuto("Uses Rotation");
    useProjectStore.getState().updateAuto(a.id, {
      root: { kind: "group", id: "g", type: "sequence", children: [{ kind: "composer", id: "n1", composerId: "p1" }] },
    });
    act(() => useEditorStore.getState().setScreen({ view: "auto", id: a.id }));
    renderBuilder(planner);
    await act(async () => {
      vi.advanceTimersByTime(200);
      // flush the empty-field load + planRouted microtask chain.
      for (let i = 0; i < 8; i++) await Promise.resolve();
    });
    expect(planRouted).toHaveBeenCalled();
    expect(planPreview).not.toHaveBeenCalled();
    // the field it plans on is the empty one, not a game pack
    expect(loadPack.mock.calls[0][0]).toContain('name = "Preview"');
    const req = planRouted.mock.calls[0][0];
    expect(req.keyframes).toHaveLength(1);
    expect(req.keyframes![0]).toMatchObject({ seg: 1, at: 0.4 });
    expect((req.keyframes![0] as { angle: number }).angle).toBeCloseTo(Math.PI / 2);
    expect(req).toMatchObject({ max_angular_velocity_rad_s: 12.7776, max_angular_acceleration_rad_s2: 30.6012 });
    // the status pill says no field was routed against, as the path editor's does.
    expect(screen.getByTestId("plan-status")).toHaveAttribute("data-state", "unrouted");
  });

  it("previews through the routed pipeline against the active pack, keyframes intact", async () => {
    const pk = structuredClone(PRESETS[0]);
    usePackStore.setState({ packs: { [pk.id]: packDocFromGamePack(pk) }, activePackId: pk.id });
    const loadPack = vi.fn(async () => ({ length: 16.541, width: 8.0693, fieldCenter: [8.2705, 4.03465] as [number, number], symmetry: 0, shapes: [] }));
    const planRouted = vi.fn(async (_req: RoutedPlanRequest) => ({ samples: new Float64Array([0, 0, 0, 0, 0]), stride: 5, count: 1, duration: 3 }));
    const planPreview = vi.fn(async (_req: PlanRequest) => ({ samples: new Float64Array(), stride: 5, count: 0, duration: 0 }));
    const planner: PlannerService = { ...mockPlanner, loadPack, planRouted, planPreview };
    useProjectStore.setState({
      paths: {
        p1: {
          id: "p1", name: "Rotate", createdAt: 0, updatedAt: 0,
          waypoints: [{ x: 0, y: 0, heading: { fixedRad: 0 } }, { x: 2, y: 0, heading: "any" }],
          rotTargets: [{ id: "rt", kind: "angle", segment: 1, at: 0.4, rad: 90 * (Math.PI / 180) }],
          fieldLen: 16.541, fieldWid: 8.069, maxV: 4, maxA: 3, maxC: 8,
        } as any,
      },
      autos: {}, hydrated: true,
    });
    const a = useProjectStore.getState().newAuto("Uses Rotation");
    useProjectStore.getState().updateAuto(a.id, {
      root: { kind: "group", id: "g", type: "sequence", children: [{ kind: "composer", id: "n1", composerId: "p1" }] },
    });
    act(() => useEditorStore.getState().setScreen({ view: "auto", id: a.id }));
    renderBuilder(planner);
    await waitFor(() => expect(planRouted).toHaveBeenCalled());
    expect(loadPack).toHaveBeenCalledTimes(1);
    expect(planPreview).not.toHaveBeenCalled();
    const req = planRouted.mock.calls[0][0];
    expect(req.targets).toEqual([{ x: 2, y: 0, free_heading: true }]);
    expect(req.keyframes).toHaveLength(1);
    expect(req.keyframes![0].seg).toBe(1);
    expect(req.keyframes![0].at).toBe(0.4);
    expect(req.keyframes![0].angle).toBeCloseTo(Math.PI / 2);
    // routed plan landed in the auto editor's plan slot; no fallback notice.
    await waitFor(() => expect(useAutoEditorStore.getState().plans.get("p1")?.duration).toBe(3));
    expect(screen.queryByText(/not obstacle-aware/i)).toBeNull();
  });

  it("saves and reloads named Composer, command, and nested Setlist references by stable ID", () => {
    const nested = useProjectStore.getState().newAuto("Collect Pieces");
    const host = useProjectStore.getState().newAuto("Match Plan");
    const root = {
      kind: "group" as const,
      id: "root-stable",
      type: "sequence" as const,
      children: [
        { kind: "composer" as const, id: "step-composer", composerId: "escape-trench" },
        { kind: "command" as const, id: "step-command", commandId: "orient-teleop" },
        { kind: "setlist" as const, id: "step-setlist", setlistId: nested.id },
      ],
    };
    useProjectStore.getState().updateAuto(host.id, { root });
    act(() => useEditorStore.getState().setScreen({ view: "auto", id: host.id }));
    renderBuilder();

    act(() => useAutoEditorStore.getState().setAutoField({ name: "Match Plan" }));
    act(() => useAutoEditorStore.getState().save());
    act(() => useAutoEditorStore.getState().loadAuto(host.id));

    expect(useAutoEditorStore.getState().auto?.root).toEqual(root);
    expect(useProjectStore.getState().autos[host.id].root).toEqual(root);
  });

  it("exports an auto whose next path starts away from the previous path's end, and notes the drive there", () => {
    const first = path("escape-trench", "Escape Trench", [0, 0, 0], [1, 0, 0]);
    const second = path("collect-pieces", "Collect Pieces", [1.25, 0, Math.PI / 2], [2, 0, 0]);
    useProjectStore.setState({ paths: { [first.id]: first, [second.id]: second }, autos: {}, hydrated: true });
    const host = useProjectStore.getState().newAuto("Two Part Auto");
    useProjectStore.getState().updateAuto(host.id, {
      root: {
        kind: "group", id: "root", type: "sequence", children: [
          { kind: "composer", id: "first", composerId: first.id },
          { kind: "composer", id: "second", composerId: second.id },
        ],
      },
    });
    act(() => useEditorStore.getState().setScreen({ view: "auto", id: host.id }));
    renderBuilder();

    expect(codeBadge()).toBeNull();
    expect(useAutoEditorStore.getState().connections).toEqual([
      expect.objectContaining({ nodeId: "second", routeNodeId: "second", composerId: second.id, fromName: "Escape Trench" }),
    ]);
    const note = "Drives 0.25 m from Escape Trench's end to this path's start first.";
    // the drive there is noted in the step's Details; the first step has none.
    act(() => useAutoEditorStore.getState().selectNode("second"));
    expect(details()).toHaveTextContent(note);
    act(() => useAutoEditorStore.getState().selectNode("first"));
    expect(details()).not.toHaveTextContent(/Drives|Turns/);
  });

  it("plans each connecting drive under its own step, from wherever the step before it ends", async () => {
    const a = stopping(path("a", "A", [0, 0, 0], [1, 0, 0]));
    const b = stopping(path("b", "B", [3, 0, 0], [4, 0, 0]));
    const c = stopping(path("c", "C", [4, 0, 0], [7, 0, 0]));
    useProjectStore.setState({ paths: { a, b, c }, autos: {}, hydrated: true });
    const host = useProjectStore.getState().newAuto("Twice");
    useProjectStore.getState().updateAuto(host.id, { root: { kind: "group", id: "root", type: "sequence", children: [
      { kind: "composer", id: "s1", composerId: "a" }, { kind: "composer", id: "s2", composerId: "b" },
      { kind: "composer", id: "s3", composerId: "c" }, { kind: "composer", id: "s4", composerId: "b" },
    ] } });
    useEditorStore.getState().setScreen({ view: "auto", id: host.id });
    const planRouted = vi.fn(async (request: RoutedPlanRequest) => ({
      samples: new Float64Array([0, request.start.x, request.start.y, request.start.heading, 0,
        1, request.targets[0].x, request.targets[0].y, request.start.heading, 0]),
      stride: 5, count: 2, duration: 1,
    }));
    renderBuilder({ ...mockPlanner, planRouted });
    // three paths, then a drive into B after A and another after C.
    await waitFor(() => expect(planRouted).toHaveBeenCalledTimes(5));
    const legs = planRouted.mock.calls.map(([request]) => [request.start.x, request.targets[0].x]);
    expect(legs.slice(3)).toEqual([[1, 3], [7, 3]]);
    const { plans, timeline } = useAutoEditorStore.getState();
    expect(plans.get(connectorKey("s2"))!.samples[1]).toBe(1);
    expect(plans.get(connectorKey("s4"))!.samples[1]).toBe(7);
    expect(timeline.totalS).toBe(6);
    expect(timeline.connectors.map((connector) => [connector.stepId, connector.startS, connector.endS])).toEqual([["s2", 1, 2], ["s4", 4, 5]]);
    expect(timeline.drives.map((drive) => [drive.stepId, drive.startS])).toEqual([["s1", 0], ["s2", 2], ["s3", 3], ["s4", 5]]);

    // once B starts where A ends, its first drive goes and its plan is dropped.
    act(() => useProjectStore.getState().updatePath("b", { waypoints: path("b", "B", [1, 0, 0], [4, 0, 0]).waypoints }));
    await waitFor(() => expect(useAutoEditorStore.getState().plans.has(connectorKey("s2"))).toBe(false));
    expect(useAutoEditorStore.getState().plans.has(connectorKey("s4"))).toBe(true);
  });

  describe("routes that flow through their joins", () => {
    /** a straight plan to the request's last target that ends at 1.5 m/s along +x where the route flows out. */
    const flowingPlanner = () => vi.fn(async (request: RoutedPlanRequest) => {
      const end = request.targets.at(-1)!;
      const moving = request.flow_out ? 1.5 : 0;
      return {
        samples: new Float64Array([0, request.start.x, request.start.y, 0, request.entry ? 2 : 0, 1, end.x, end.y, 0, moving]),
        stride: 5, count: 2, duration: 1,
        ...(request.flow_out ? { exit: { xM: end.x, yM: end.y, headingRad: 0, vxMps: moving, vyMps: 0, omegaRadS: 0 } } : {}),
      };
    });
    const twoDrives = (a: PathProject, b: PathProject) => {
      useProjectStore.setState({ paths: { a, b }, autos: {}, hydrated: true });
      const host = useProjectStore.getState().newAuto("Flow");
      useProjectStore.getState().updateAuto(host.id, { root: { kind: "group", id: "root", type: "sequence", children: [
        { kind: "composer", id: "s1", composerId: "a" }, { kind: "composer", id: "s2", composerId: "b" },
      ] } });
      useEditorStore.getState().setScreen({ view: "auto", id: host.id });
    };

    it("ends a route moving into the next one, which starts from where the first hands it over", async () => {
      twoDrives(path("a", "A", [0, 0, 0], [2, 0, 0]), path("b", "B", [2, 0, 0], [4, 0, 0]));
      const planRouted = flowingPlanner();
      renderBuilder({ ...mockPlanner, planRouted });
      await waitFor(() => expect(useAutoEditorStore.getState().plans.has(runPlanKey("s2"))).toBe(true));
      const requests = planRouted.mock.calls.map(([request]) => request);
      const out = requests.find((request) => request.flow_out)!;
      // straight on at the lower of the two legs' top speeds, into B as B plans
      expect(out).toMatchObject({ start: { x: 0, y: 0 }, flow_out: { cap_mps: 4, next: { start: { x: 2, y: 0 }, targets: [{ x: 4, y: 0 }] } } });
      expect(out.flow_out!.next.entry).toBeUndefined();
      expect(requests.find((request) => request.entry)).toMatchObject({ start: { x: 2, y: 0, heading: 0 },
        entry: { velocity: [1.5, 0], omega: 0, heading: 0 }, targets: [{ x: 4, y: 0 }] });
      const { plans, timeline, connections } = useAutoEditorStore.getState();
      expect(connections).toEqual([]);
      expect(timeline.drives.map((drive) => drive.plan)).toEqual([plans.get(runPlanKey("s1")), plans.get(runPlanKey("s2"))]);
      expect(timeline.drives[1].plan.samples[4]).toBe(2);
    });

    it("ends a route moving into the drive to the next route's start, which ends moving into that route", async () => {
      twoDrives(path("a", "A", [0, 0, 0], [1, 0, 0]), path("b", "B", [3, 0, 0], [4, 0, 0]));
      const planRouted = flowingPlanner();
      renderBuilder({ ...mockPlanner, planRouted });
      await waitFor(() => expect(useAutoEditorStore.getState().plans.has(runPlanKey("s2"))).toBe(true));
      const requests = planRouted.mock.calls.map(([request]) => request);
      // A flows into the drive to B's start, and that drive into B
      expect(requests.find((request) => request.start.x === 0 && request.flow_out)).toMatchObject({
        flow_out: { next: { start: { x: 1, y: 0 }, targets: [{ x: 3, y: 0 }] } } });
      expect(requests.find((request) => request.start.x === 1 && request.entry)).toMatchObject({
        entry: { velocity: [1.5, 0] }, flow_out: { cap_mps: 4, next: { start: { x: 3, y: 0 }, targets: [{ x: 4, y: 0 }] } } });
      expect(requests.find((request) => request.start.x === 3 && request.entry)).toMatchObject({ entry: { velocity: [1.5, 0] } });
      const { plans, timeline, connections } = useAutoEditorStore.getState();
      expect(connections).toEqual([expect.objectContaining({ nodeId: "s2", flowsIn: true })]);
      expect(timeline.connectors.map((connector) => connector.plan)).toEqual([plans.get(connectorKey("s2"))]);
      expect(plans.get(connectorKey("s2"))!.exit).toMatchObject({ vxMps: 1.5 });
    });

    it("drives to the next start from rest where a join the route was to flow through falls to rest", async () => {
      // B starts 15 cm past A's end: a route that ends moving passes through
      // it, one at rest is outside the 5 cm arrival tolerance
      twoDrives(path("a", "A", [0, 0, 0], [2, 0, 0]), path("b", "B", [2.15, 0, 0], [4, 0, 0]));
      const resting = vi.fn(async (request: RoutedPlanRequest) => {
        const end = request.targets.at(-1)!;
        return { samples: new Float64Array([0, request.start.x, request.start.y, 0, 0, 1, end.x, end.y, 0, 0]),
          stride: 5, count: 2, duration: 1 };
      });
      renderBuilder({ ...mockPlanner, planRouted: resting });
      await waitFor(() => expect(useAutoEditorStore.getState().connections).toEqual([
        expect.objectContaining({ nodeId: "s2", from: { xM: 2, yM: 0, headingRad: 0 } })]));
      await waitFor(() => expect(useAutoEditorStore.getState().plans.has(connectorKey("s2"))).toBe(true));
      const connector = resting.mock.calls.map(([request]) => request).find((request) => request.start.x === 2 && request.targets[0].x === 2.15);
      expect(connector).toBeDefined();
      expect(useAutoEditorStore.getState().timeline.connectors).toHaveLength(1);
    });

    it("passes a start inside the moving handover distance where the join flows", async () => {
      twoDrives(path("a", "A", [0, 0, 0], [2, 0, 0]), path("b", "B", [2.15, 0, 0], [4, 0, 0]));
      const planRouted = flowingPlanner();
      renderBuilder({ ...mockPlanner, planRouted });
      await waitFor(() => expect(useAutoEditorStore.getState().plans.has(runPlanKey("s2"))).toBe(true));
      expect(useAutoEditorStore.getState().connections).toEqual([]);
      // B plans from where A hands the robot over; its start stays authored
      expect(planRouted.mock.calls.map(([request]) => request).find((request) => request.entry))
        .toMatchObject({ start: { x: 2.15, y: 0 }, entry: { at: [2, 0] } });
    });

    it("flows through joins with no game pack, as the robot does whatever pack it loads", async () => {
      useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT), autoAngularLimits: { velocity: false, acceleration: false },
        maxAngularVelocityRadS: 0, maxAngularAccelerationRadS2: 0 }, hydrated: true });
      twoDrives(path("a", "A", [0, 0, 0], [2, 0, 0]), path("b", "B", [2, 0, 0], [4, 0, 0]));
      const planRouted = flowingPlanner();
      const planPreview = vi.fn(mockPlanner.planPreview);
      renderBuilder({ ...mockPlanner, planRouted, planPreview });
      await waitFor(() => expect(useAutoEditorStore.getState().plans.has(runPlanKey("s2"))).toBe(true));
      const requests = planRouted.mock.calls.map(([request]) => request);
      expect(requests.find((request) => request.flow_out)).toMatchObject({ start: { x: 0, y: 0 } });
      expect(requests.find((request) => request.entry)).toMatchObject({ entry: { at: [2, 0] } });
    });

    it("keeps the plan of a nested auto's first route for each place the auto runs", async () => {
      const inner = path("p", "P", [5, 0, 0], [6, 0, 0]);
      useProjectStore.setState({ paths: { a: path("a", "A", [0, 0, 0], [1, 0, 0]), c: path("c", "C", [7, 0, Math.PI], [4, 0, 0]), p: inner },
        autos: {}, hydrated: true });
      const nested = useProjectStore.getState().newAuto("Inner");
      useProjectStore.getState().updateAuto(nested.id, { root: { kind: "group", id: "inner-root", type: "sequence", children: [
        { kind: "composer", id: "p1", composerId: "p" }] } });
      const host = useProjectStore.getState().newAuto("Twice");
      useProjectStore.getState().updateAuto(host.id, { root: { kind: "group", id: "root", type: "sequence", children: [
        { kind: "composer", id: "s1", composerId: "a" }, { kind: "setlist", id: "n1", setlistId: nested.id },
        { kind: "composer", id: "s3", composerId: "c" }, { kind: "setlist", id: "n4", setlistId: nested.id },
      ] } });
      useEditorStore.getState().setScreen({ view: "auto", id: host.id });
      // each drive into P hands the robot over at a speed of its own
      const planRouted = vi.fn(async (request: RoutedPlanRequest) => {
        const end = request.targets.at(-1)!;
        const moving = request.flow_out ? (request.start.x === 1 ? 1 : 2) : 0;
        return {
          samples: new Float64Array([0, request.start.x, request.start.y, 0, request.entry?.velocity[0] ?? 0, 1, end.x, end.y, 0, moving]),
          stride: 5, count: 2, duration: 1,
          ...(request.flow_out ? { exit: { xM: end.x, yM: end.y, headingRad: 0, vxMps: moving, vyMps: 0, omegaRadS: 0 } } : {}),
        };
      });
      renderBuilder({ ...mockPlanner, planRouted });
      await waitFor(() => expect(useAutoEditorStore.getState().plans.has(placedRunKey("n4", "p1"))).toBe(true));
      const { plans, timeline } = useAutoEditorStore.getState();
      expect(plans.get(placedRunKey("n1", "p1"))!.samples[4]).toBe(1);
      expect(plans.get(placedRunKey("n4", "p1"))!.samples[4]).toBe(2);
      expect(timeline.drives.filter((drive) => drive.nodeId === "p1").map((drive) => drive.plan.samples[4])).toEqual([1, 2]);
    });

    it("flows from a blue path into a red-authored one in the first path's frame", async () => {
      const pack = { ...structuredClone(PRESETS[0]), fieldLen: 16, fieldWid: 8, fieldCenter: [8, 4] as [number, number], shapes: [] };
      usePackStore.setState({ packs: { [pack.id]: packDocFromGamePack(pack) }, activePackId: pack.id });
      twoDrives({ ...path("a", "Blue", [1, 2, 0], [3, 2, 0]), fieldLen: 16, fieldWid: 8, origin: "blue" },
        { ...path("b", "Red", [13, 6, Math.PI], [12, 6, Math.PI]), fieldLen: 16, fieldWid: 8, origin: "red" });
      const planRouted = flowingPlanner();
      renderBuilder({ ...mockPlanner, planRouted });
      await waitFor(() => expect(useAutoEditorStore.getState().plans.has(runPlanKey("s2"))).toBe(true));
      const requests = planRouted.mock.calls.map(([request]) => request);
      const out = requests.find((request) => request.flow_out)!;
      expect(out.flow_out!.next).toMatchObject({ alliance: 0, start: { x: 3, y: 2 }, targets: [{ x: 4, y: 2 }] });
      expect(requests.find((request) => request.entry)).toMatchObject({ alliance: 0, start: { x: 3, y: 2 }, targets: [{ x: 4, y: 2 }] });
      expect(useAutoEditorStore.getState().connections).toEqual([]);
    });

    it("carries a run's own footprint into the drives it flows through", async () => {
      const OUT = { frontM: 0.3, backM: 0, leftM: 0, rightM: 0 };
      useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT), extensions: [{ id: "out", name: "Intake out", extension: OUT }] }, hydrated: true });
      useBindingsStore.setState({ bindings: { version: 1, sensors: [], commands: [
        { id: "deploy", label: "Deploy", effect: { kind: "set", target: { ref: "out" } }, driveOwnership: "none",
          codeRefs: { java: "deployCommand", python: "deploy_command", cpp: "makeDeploy" } },
      ] }, hydrated: true });
      useProjectStore.setState({ paths: { a: path("a", "A", [0, 0, 0], [1, 0, 0]), b: path("b", "B", [3, 0, 0], [4, 0, 0]) }, autos: {}, hydrated: true });
      const host = useProjectStore.getState().newAuto("Deploy");
      useProjectStore.getState().updateAuto(host.id, { root: { kind: "group", id: "root", type: "sequence", children: [
        { kind: "composer", id: "s1", composerId: "a" },
        { kind: "composer", id: "s2", composerId: "b", commands: [{ id: "r", phase: "during", commandId: "deploy" }] },
      ] } });
      useEditorStore.getState().setScreen({ view: "auto", id: host.id });
      const planRouted = flowingPlanner();
      renderBuilder({ ...mockPlanner, planRouted });
      await waitFor(() => expect(useAutoEditorStore.getState().plans.has(runPlanKey("s2"))).toBe(true));
      const out = { front_m: 0.3, back_m: 0, left_m: 0, right_m: 0 };
      const requests = planRouted.mock.calls.map(([request]) => request);
      // A flows into the drive to B's start, which B's run drives with the intake out, and into B
      expect(requests.find((request) => request.start.x === 0 && request.flow_out)!.flow_out!.next.footprint?.extension).toEqual(out);
      expect(requests.find((request) => request.start.x === 1 && request.entry)!.flow_out!.next.footprint?.extension).toEqual(out);
      expect(requests.find((request) => request.start.x === 3 && request.entry)!.footprint?.extension).toEqual(out);
    });

    it("starts a flowing drive to the next start facing that start when the route before ends on a point aim", async () => {
      const a = path("a", "A", [0, 0, 0], [1, 0, 0]);
      a.waypoints[1] = { x: 1, y: 0, heading: { facePoint: { x: 4, y: 4 } } };
      twoDrives(a, path("b", "B", [3, 0, 0.5], [4, 0, 0.5]));
      const planRouted = flowingPlanner();
      renderBuilder({ ...mockPlanner, planRouted });
      await waitFor(() => expect(useAutoEditorStore.getState().plans.has(connectorKey("s2"))).toBe(true));
      const connector = planRouted.mock.calls.map(([request]) => request).find((request) => request.start.x === 1 && request.entry);
      expect(connector).toMatchObject({ start: { x: 1, y: 0, heading: 0.5 }, targets: [{ x: 3, y: 0 }], entry: { velocity: [1.5, 0] } });
    });

    /** a plan that ends moving at the speed it entered at plus `gain`, where the route flows out. */
    const chainPlanner = (gain: (request: RoutedPlanRequest) => number) => vi.fn(async (request: RoutedPlanRequest) => {
      const end = request.targets.at(-1)!;
      const entered = request.entry?.velocity[0] ?? 0;
      const moving = request.flow_out ? entered + gain(request) : 0;
      return {
        samples: new Float64Array([0, request.start.x, request.start.y, 0, entered, 1, end.x, end.y, 0, moving]),
        stride: 5, count: 2, duration: 1,
        ...(request.flow_out && moving > 0 ? { exit: { xM: end.x, yM: end.y, headingRad: 0, vxMps: moving, vyMps: 0, omegaRadS: 0 } } : {}),
      };
    });

    it("carries each place's motion down a nested auto's chain", async () => {
      useProjectStore.setState({ paths: { a: path("a", "A", [0, 0, 0], [1, 0, 0]), c: path("c", "C", [7, 0, Math.PI], [4, 0, 0]),
        p: path("p", "P", [5, 0, 0], [6, 0, 0]), q: path("q", "Q", [6, 0, 0], [8, 0, 0]) }, autos: {}, hydrated: true });
      const nested = useProjectStore.getState().newAuto("Inner");
      useProjectStore.getState().updateAuto(nested.id, { root: { kind: "group", id: "inner-root", type: "sequence", children: [
        { kind: "composer", id: "p1", composerId: "p" }, { kind: "composer", id: "q1", composerId: "q" }] } });
      const host = useProjectStore.getState().newAuto("Twice");
      useProjectStore.getState().updateAuto(host.id, { root: { kind: "group", id: "root", type: "sequence", children: [
        { kind: "composer", id: "s1", composerId: "a" }, { kind: "setlist", id: "n1", setlistId: nested.id },
        { kind: "composer", id: "s3", composerId: "c" }, { kind: "setlist", id: "n4", setlistId: nested.id },
      ] } });
      useEditorStore.getState().setScreen({ view: "auto", id: host.id });
      // A and C link into the nested auto's first route (it starts on P). A
      // flows into the drive to P's start at 1 m/s; C arrives facing away
      // from it and ends at rest, so that drive starts from rest and leaves at
      // 2. Every drive entered moving adds 10
      const planRouted = chainPlanner((request) => request.entry ? 10 : request.start.x === 0 ? 1 : 2);
      renderBuilder({ ...mockPlanner, planRouted });
      await waitFor(() => expect(useAutoEditorStore.getState().plans.has(placedRunKey("n4", "q1"))).toBe(true));
      const { plans, timeline } = useAutoEditorStore.getState();
      expect(plans.get(placedRunKey("n1", "q1"))!.samples[4]).toBe(21);
      expect(plans.get(placedRunKey("n4", "q1"))!.samples[4]).toBe(12);
      expect(timeline.drives.filter((drive) => drive.nodeId === "q1").map((drive) => drive.plan.samples[4])).toEqual([21, 12]);
    });

    it("plans the routes after a join that falls to rest from the drive the binding inserts", async () => {
      useProjectStore.setState({ paths: { a: path("a", "A", [0, 0, 0], [2, 0, 0]), b: path("b", "B", [2.15, 0, 0], [4, 0, 0]),
        c: path("c", "C", [4, 0, 0], [6, 0, 0]) }, autos: {}, hydrated: true });
      const host = useProjectStore.getState().newAuto("Chain");
      useProjectStore.getState().updateAuto(host.id, { root: { kind: "group", id: "root", type: "sequence", children: [
        { kind: "composer", id: "s1", composerId: "a" }, { kind: "composer", id: "s2", composerId: "b" },
        { kind: "composer", id: "s3", composerId: "c" },
      ] } });
      useEditorStore.getState().setScreen({ view: "auto", id: host.id });
      // A's exit negotiates to rest; every other drive that flows out adds 1 m/s
      const planRouted = chainPlanner((request) => request.start.x === 0 ? 0 : 1);
      renderBuilder({ ...mockPlanner, planRouted });
      await waitFor(() => expect(useAutoEditorStore.getState().plans.has(runPlanKey("s3"))).toBe(true));
      const requests = planRouted.mock.calls.map(([request]) => request);
      const into = requests.find((request) => request.start.x === 2 && request.targets[0].x === 2.15)!;
      expect(into.flow_out).toBeDefined();
      const b = requests.find((request) => request.start.x === 2.15 && request.entry)!;
      expect(b.entry!.velocity[0]).toBe(1);
      expect(b.flow_out).toBeDefined();
      // C starts from B as B was planned from the drive into it
      expect(requests.find((request) => request.start.x === 4 && request.entry)!.entry!.velocity[0]).toBe(2);
      expect(useAutoEditorStore.getState().connections).toEqual([expect.objectContaining({ nodeId: "s2" })]);
      // once B starts where A ends, the drive goes
      act(() => useProjectStore.getState().updatePath("b", { waypoints: path("b", "B", [2, 0, 0], [4, 0, 0]).waypoints }));
      await waitFor(() => expect(useAutoEditorStore.getState().connections).toEqual([]));
    });

    it("flows a drive to the next start into a route whose whole run starts with a command", async () => {
      useBindingsStore.setState({ bindings: { version: 1, sensors: [], commands: [
        { id: "arm", label: "Arm", effect: { kind: "none" }, driveOwnership: "none",
          codeRefs: { java: "armCommand", python: "arm_command", cpp: "makeArm" } },
      ] }, hydrated: true });
      useProjectStore.setState({ paths: { a: stopping(path("a", "A", [0, 0, 0], [1, 0, 0])), b: path("b", "B", [3, 0, 0], [4, 0, 0]) },
        autos: {}, hydrated: true });
      const host = useProjectStore.getState().newAuto("Armed");
      useProjectStore.getState().updateAuto(host.id, { root: { kind: "group", id: "root", type: "sequence", children: [
        { kind: "composer", id: "s1", composerId: "a" },
        { kind: "composer", id: "s2", composerId: "b", commands: [{ id: "r", phase: "before", commandId: "arm" }] },
      ] } });
      useEditorStore.getState().setScreen({ view: "auto", id: host.id });
      const planRouted = flowingPlanner();
      renderBuilder({ ...mockPlanner, planRouted });
      await waitFor(() => expect(useAutoEditorStore.getState().plans.has(connectorKey("s2"))).toBe(true));
      expect(planRouted.mock.calls.map(([request]) => request).find((request) => request.start.x === 1)!.flow_out).toBeDefined();
    });

    it("ends a route at rest before one whose first leg holds a crossing heading", async () => {
      const b = path("b", "B", [2, 0, 0], [4, 0, 0]);
      b.waypoints[1] = { ...b.waypoints[1], crossings: [{ terrainId: "bump", allowanceM: 0, target: { xM: 3, yM: 0, headingRad: 0 } }] };
      const pack = { ...structuredClone(PRESETS[0]), fieldLen: 16, fieldWid: 8, fieldCenter: [8, 4] as [number, number], shapes: [] };
      usePackStore.setState({ packs: { [pack.id]: packDocFromGamePack(pack) }, activePackId: pack.id });
      twoDrives(path("a", "A", [0, 0, 0], [2, 0, 0]), b);
      const planRouted = flowingPlanner();
      renderBuilder({ ...mockPlanner, planRouted });
      await waitFor(() => expect(planRouted).toHaveBeenCalledTimes(2));
      expect(planRouted.mock.calls.some(([request]) => request.flow_out || request.entry)).toBe(false);
    });

    it("prices a drive into its route at the default limits the settings hold now", async () => {
      useSettingsStore.setState({ autoPathLimits: false, maxV: 2, maxA: 3, maxC: 8 });
      twoDrives(stopping(path("a", "A", [0, 0, 0], [1, 0, 0])), path("b", "B", [3, 0, 0], [4, 0, 0]));
      const planRouted = flowingPlanner();
      renderBuilder({ ...mockPlanner, planRouted });
      const cap = () => planRouted.mock.calls.map(([request]) => request).filter((request) => request.start.x === 1).at(-1)?.flow_out?.cap_mps;
      await waitFor(() => expect(cap()).toBe(2));
      act(() => useSettingsStore.setState({ maxV: 1 }));
      await waitFor(() => expect(cap()).toBe(1));
    });

    it("re-plans a flowing route's neighbours through what they read of it", async () => {
      twoDrives(path("a", "A", [0, 0, 0], [2, 0, 0]), path("b", "B", [2, 0, 0], [4, 0, 0]));
      // the exit follows where A starts, so editing A moves B's entry
      const planRouted = chainPlanner((request) => 2 - request.start.y);
      renderBuilder({ ...mockPlanner, planRouted });
      await waitFor(() => expect(useAutoEditorStore.getState().plans.has(runPlanKey("s2"))).toBe(true));
      const asked = async (edit: () => void) => {
        planRouted.mockClear();
        act(edit);
        await waitFor(() => expect(planRouted.mock.calls.length).toBeGreaterThan(0));
        await waitFor(() => expect(screen.queryByTestId("plan-status")?.getAttribute("data-state") ?? "idle").not.toBe("planning"));
        return planRouted.mock.calls.map(([request]) => request);
      };
      // A's start: A's plans, and B through its entry
      const afterA = await asked(() => useProjectStore.getState().updatePath("a", { waypoints: path("a", "A", [0, 0.5, 0], [2, 0, 0]).waypoints }));
      expect(afterA.find((request) => request.entry)).toMatchObject({ entry: { velocity: [1.5, 0] } });
      // B's end: B's plans, and A through the request it ends moving into
      const afterB = await asked(() => useProjectStore.getState().updatePath("b", { waypoints: path("b", "B", [2, 0, 0], [5, 0, 0]).waypoints }));
      expect(afterB.find((request) => request.flow_out)).toMatchObject({ flow_out: { next: { targets: [{ x: 5, y: 0 }] } } });
    });

    it("plans each drive from rest where the route stops at its end", async () => {
      twoDrives(stopping(path("a", "A", [0, 0, 0], [2, 0, 0])), path("b", "B", [2, 0, 0], [4, 0, 0]));
      const planRouted = flowingPlanner();
      renderBuilder({ ...mockPlanner, planRouted });
      await waitFor(() => expect(planRouted).toHaveBeenCalledTimes(2));
      expect(planRouted.mock.calls.some(([request]) => request.flow_out || request.entry)).toBe(false);
      const { plans } = useAutoEditorStore.getState();
      expect(plans.has(runPlanKey("s1")) || plans.has(runPlanKey("s2"))).toBe(false);
    });
  });

  it("plans a run with the footprint its own commands give it, as the libraries plan it", async () => {
    const OUT = { frontM: 0.3, backM: 0, leftM: 0, rightM: 0 };
    useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT), extensions: [{ id: "out", name: "Intake out", extension: OUT }] }, hydrated: true });
    useBindingsStore.setState({ bindings: { version: 1, sensors: [], commands: [
      { id: "deploy", label: "Deploy", effect: { kind: "set", target: { ref: "out" } }, driveOwnership: "none",
        codeRefs: { java: "deployCommand", python: "deploy_command", cpp: "makeDeploy" } },
    ] }, hydrated: true });
    const a = stopping(path("a", "A", [0, 0, 0], [1, 0, 0]));
    const b = path("b", "B", [3, 0, 0], [4, 0, 0]);
    useProjectStore.setState({ paths: { a, b }, autos: {}, hydrated: true });
    const host = useProjectStore.getState().newAuto("Deploy");
    useProjectStore.getState().updateAuto(host.id, { root: { kind: "group", id: "root", type: "sequence", children: [
      { kind: "composer", id: "s1", composerId: "a" },
      { kind: "composer", id: "s2", composerId: "b", commands: [{ id: "r", phase: "during", commandId: "deploy" }] },
    ] } });
    useEditorStore.getState().setScreen({ view: "auto", id: host.id });
    const planRouted = vi.fn(async (request: RoutedPlanRequest) => ({
      samples: new Float64Array([0, request.start.x, request.start.y, request.start.heading, 0,
        1, request.targets[0].x, request.targets[0].y, request.start.heading, 0]),
      stride: 5, count: 2, duration: 1,
    }));
    renderBuilder({ ...mockPlanner, planRouted });
    // two paths as they are, B again as its run drives it, and the drive into B.
    await waitFor(() => expect(planRouted).toHaveBeenCalledTimes(4));
    const extensions = (from: number, to: number) => planRouted.mock.calls.map(([request]) => request)
      .filter((request) => request.start.x === from && request.targets[0].x === to).map((request) => request.footprint?.extension ?? null);
    const out = { front_m: 0.3, back_m: 0, left_m: 0, right_m: 0 };
    expect(extensions(0, 1)).toEqual([null]);
    // B's run deploys the intake for the whole run, its drive to B's start included; B's own plan stays as it is.
    expect(extensions(3, 4)).toEqual([null, out]);
    expect(extensions(1, 3)).toEqual([out]);
    // the step drives its run's plan, stored apart from the path's.
    await waitFor(() => expect(useAutoEditorStore.getState().plans.has(runPlanKey("s2"))).toBe(true));
    const { plans, timeline } = useAutoEditorStore.getState();
    expect(timeline.drives.find((drive) => drive.nodeId === "s2")!.plan).toBe(plans.get(runPlanKey("s2")));
    expect(plans.has(runPlanKey("s1"))).toBe(false);
  });

  it("plans a connecting drive in the next path's alliance and around what it avoids", async () => {
    const pack = { ...structuredClone(PRESETS[0]), fieldLen: 16, fieldWid: 8, fieldCenter: [8, 4] as [number, number], shapes: [] };
    usePackStore.setState({ packs: { [pack.id]: packDocFromGamePack(pack) }, activePackId: pack.id });
    const blue = { ...stopping(path("blue", "Blue", [1, 2, 0], [3, 2, 0])), fieldLen: 16, fieldWid: 8, origin: "blue" as const };
    const red = { ...path("red", "Red", [11, 6, Math.PI], [10, 6, Math.PI]), fieldLen: 16, fieldWid: 8, origin: "red" as const,
      disableZones: ["reef"], avoidZones: [{ kind: "circle" as const, cx: 12, cy: 5, r: 0.5 }] };
    useProjectStore.setState({ paths: { blue, red }, autos: {}, hydrated: true });
    const host = useProjectStore.getState().newAuto("Mixed gap");
    useProjectStore.getState().updateAuto(host.id, { root: { kind: "group", id: "root", type: "sequence", children: [
      { kind: "composer", id: "s1", composerId: "blue" }, { kind: "composer", id: "s2", composerId: "red" },
    ] } });
    useEditorStore.getState().setScreen({ view: "auto", id: host.id });
    const planRouted = vi.fn(async (request: RoutedPlanRequest) => ({
      samples: new Float64Array([0, request.start.x, request.start.y, request.start.heading, 0,
        1, request.targets[0].x, request.targets[0].y, request.start.heading, 0]),
      stride: 5, count: 2, duration: 1,
    }));
    renderBuilder({ ...mockPlanner, planRouted });
    await waitFor(() => expect(planRouted).toHaveBeenCalledTimes(3));
    // the red start, mirrored into the blue frame: (16 - 11, 8 - 6).
    const connector = planRouted.mock.calls[2][0];
    expect(connector).toMatchObject({ alliance: 0, start: { x: 3, y: 2 }, targets: [{ x: 5, y: 2 }],
      disable_zones: ["reef"], avoid_regions: [{ kind: "circle", cx: 4, cy: 3, r: 0.5 }] });
    expect(useAutoEditorStore.getState().plans.has(connectorKey("s2"))).toBe(true);
  });

  it("starts a connecting drive facing the next path's start when the previous path ends on a point aim", async () => {
    const a = path("a", "A", [0, 0, 0], [1, 0, 0]);
    a.waypoints[1] = { x: 1, y: 0, heading: { facePoint: { x: 4, y: 4 } }, junction: { type: "stop" } };
    const b = path("b", "B", [3, 0, 0.5], [4, 0, 0.5]);
    useProjectStore.setState({ paths: { a, b }, autos: {}, hydrated: true });
    const host = useProjectStore.getState().newAuto("Aimed");
    useProjectStore.getState().updateAuto(host.id, { root: { kind: "group", id: "root", type: "sequence", children: [
      { kind: "composer", id: "s1", composerId: "a" }, { kind: "composer", id: "s2", composerId: "b" },
    ] } });
    useEditorStore.getState().setScreen({ view: "auto", id: host.id });
    const planRouted = vi.fn(async (request: RoutedPlanRequest) => ({
      samples: new Float64Array([0, request.start.x, request.start.y, 2, 0,
        1, request.targets[0].x, request.targets[0].y, 2, 0]),
      stride: 5, count: 2, duration: 1,
    }));
    renderBuilder({ ...mockPlanner, planRouted });
    await waitFor(() => expect(planRouted).toHaveBeenCalledTimes(3));
    expect(useAutoEditorStore.getState().connections).toEqual([expect.objectContaining({ nodeId: "s2", from: { xM: 1, yM: 0, headingRad: null } })]);
    // A's planned end heading (2) is not where the libraries start the drive.
    expect(planRouted.mock.calls[2][0]).toMatchObject({ start: { x: 1, y: 0, heading: 0.5 }, targets: [{ x: 3, y: 0 }] });
  });

  it("gives a differential robot no connecting drive for a gap in heading alone", async () => {
    useRobotStore.getState().setRobot({ drivetrainType: "differential" });
    const a = path("a", "A", [0, 0, 0], [1, 0, 0]);
    const b = path("b", "B", [1, 0, Math.PI / 2], [1, 2, Math.PI / 2]);
    const c = path("c", "C", [3, 2, 0], [4, 2, 0]);
    useProjectStore.setState({ paths: { a, b, c }, autos: {}, hydrated: true });
    const host = useProjectStore.getState().newAuto("Tank");
    useProjectStore.getState().updateAuto(host.id, { root: { kind: "group", id: "root", type: "sequence", children: [
      { kind: "composer", id: "s1", composerId: "a" }, { kind: "composer", id: "s2", composerId: "b" },
      { kind: "composer", id: "s3", composerId: "c" },
    ] } });
    useEditorStore.getState().setScreen({ view: "auto", id: host.id });
    const planRouted = vi.fn(async (request: RoutedPlanRequest) => ({
      samples: new Float64Array([0, request.start.x, request.start.y, 0, 0, 1, request.targets[0].x, request.targets[0].y, 0, 0]),
      stride: 5, count: 2, duration: 1,
    }));
    renderBuilder({ ...mockPlanner, planRouted });
    await waitFor(() => expect(useAutoEditorStore.getState().plans.has(connectorKey("s3"))).toBe(true));
    expect(useAutoEditorStore.getState().connections.map((connection) => connection.nodeId)).toEqual(["s3"]);
    expect(useAutoEditorStore.getState().plans.has(connectorKey("s2"))).toBe(false);
    act(() => useAutoEditorStore.getState().selectNode("s2"));
    expect(details()).not.toHaveTextContent(/Turns|Drives/);
    act(() => useAutoEditorStore.getState().selectNode("s3"));
    expect(details()).toHaveTextContent("Drives 2 m from B's end to this path's start first.");
  });

  it("previews a heading-only join as a turn in place without the planner", async () => {
    const a = path("a", "A", [0, 0, 0], [1, 0, 0]);
    const b = path("b", "B", [1, 0, Math.PI / 2], [1, 2, Math.PI / 2]);
    useProjectStore.setState({ paths: { a, b }, autos: {}, hydrated: true });
    useRobotStore.getState().setRobot({ autoAngularLimits: { velocity: false, acceleration: false },
      maxAngularVelocityRadS: 2, maxAngularAccelerationRadS2: 4 });
    const host = useProjectStore.getState().newAuto("Turn");
    useProjectStore.getState().updateAuto(host.id, { root: { kind: "group", id: "root", type: "sequence", children: [
      { kind: "composer", id: "s1", composerId: "a" }, { kind: "composer", id: "s2", composerId: "b" },
    ] } });
    useEditorStore.getState().setScreen({ view: "auto", id: host.id });
    const planRouted = vi.fn(async (request: RoutedPlanRequest) => ({
      samples: new Float64Array([0, request.start.x, request.start.y, request.start.heading, 0,
        1, request.targets[0].x, request.targets[0].y, request.start.heading, 0]),
      stride: 5, count: 2, duration: 1,
    }));
    renderBuilder({ ...mockPlanner, planRouted });
    await waitFor(() => expect(useAutoEditorStore.getState().plans.has(connectorKey("s2"))).toBe(true));
    expect(planRouted).toHaveBeenCalledTimes(2);
    expect(useAutoEditorStore.getState().plans.get(connectorKey("s2"))!.duration).toBeCloseTo(1.5708 / 2 + 0.5, 9);
    act(() => useAutoEditorStore.getState().selectNode("s2"));
    expect(details()).toHaveTextContent("Turns 90° to this path's start heading first.");
  });

  it("Escape clears the selection and Delete removes the selected step, never while typing", () => {
    const drive = path("depot-run", "Depot Run", [1, 4, 0], [5, 4, 0]);
    useProjectStore.setState({ paths: { [drive.id]: drive }, autos: {}, hydrated: true });
    const host = useProjectStore.getState().newAuto("Keys");
    useProjectStore.getState().updateAuto(host.id, {
      root: { kind: "group", id: "root", type: "sequence", children: [
        { kind: "composer", id: "d1", composerId: drive.id }, { kind: "wait", id: "w1", seconds: 1 },
      ] },
    });
    act(() => useEditorStore.getState().setScreen({ view: "auto", id: host.id }));
    renderBuilder();
    act(() => useAutoEditorStore.getState().selectNode("w1"));
    expect(within(screen.getByTestId("editor-panel")).getByLabelText("wait seconds")).toBeInTheDocument();
    // typing in the wait field: Delete must not remove the step.
    const input = screen.getByLabelText("wait seconds");
    act(() => { input.focus(); input.dispatchEvent(new KeyboardEvent("keydown", { key: "Delete", bubbles: true })); });
    expect(useAutoEditorStore.getState().auto!.root.children).toHaveLength(2);
    act(() => { input.blur(); (document.activeElement as HTMLElement | null)?.blur(); });
    act(() => { window.dispatchEvent(new KeyboardEvent("keydown", { key: "Escape" })); });
    expect(useAutoEditorStore.getState().selectedNodeId).toBeNull();
    expect(screen.queryByLabelText("wait seconds")).toBeNull();
    expect(screen.getByTestId("step-w1")).toHaveAttribute("aria-pressed", "false");
    expect(screen.getByTestId("auto-panel-kind")).toHaveTextContent(/^Auto$/);
    act(() => useAutoEditorStore.getState().selectNode("w1"));
    act(() => { window.dispatchEvent(new KeyboardEvent("keydown", { key: "Delete" })); });
    expect(useAutoEditorStore.getState().auto!.root.children.map((c) => c.id)).toEqual(["d1"]);
    // undo brings it back through the field's tool bar.
    act(() => autoTools().getByRole("button", { name: "undo" }).click());
    expect(useAutoEditorStore.getState().auto!.root.children.map((c) => c.id)).toEqual(["d1", "w1"]);
  });

  it("closes an open waypoint command on Escape, and undoes from a closed menu button but not an open one", () => {
    const drive = path("depot-run", "Depot Run", [1, 4, 0], [5, 4, 0]);
    useProjectStore.setState({ paths: { [drive.id]: drive }, autos: {}, hydrated: true });
    const host = useProjectStore.getState().newAuto("Keys");
    useProjectStore.getState().updateAuto(host.id, {
      root: { kind: "group", id: "root", type: "sequence", children: [
        { kind: "composer", id: "d1", composerId: drive.id, commands: [{ id: "c1", phase: "during", commandId: "" }] },
      ] },
    });
    act(() => useEditorStore.getState().setScreen({ view: "auto", id: host.id }));
    renderBuilder();
    act(() => useAutoEditorStore.getState().selectNode("d1"));
    section("step-commands-section");
    act(() => useAutoEditorStore.getState().selectRunCommand("c1", true));
    const step = screen.getByRole("combobox", { name: "waypoint" });
    expect(document.activeElement).toBe(step);
    act(() => { useAutoEditorStore.getState().setAutoField({ name: "Renamed" }); });
    act(() => { step.dispatchEvent(new KeyboardEvent("keydown", { key: "z", ctrlKey: true, bubbles: true })); });
    expect(useAutoEditorStore.getState().auto!.name).toBe("Keys");
    act(() => { useAutoEditorStore.getState().setAutoField({ name: "Renamed" }); });
    fireEvent.click(step);
    expect(step).toHaveAttribute("aria-expanded", "true");
    act(() => { step.dispatchEvent(new KeyboardEvent("keydown", { key: "z", ctrlKey: true, bubbles: true })); });
    expect(useAutoEditorStore.getState().auto!.name).toBe("Renamed");
    fireEvent.keyDown(step, { key: "Escape" });
    expect(useAutoEditorStore.getState().selectedRunCommandId).toBe("c1");
    act(() => { step.dispatchEvent(new KeyboardEvent("keydown", { key: "Escape", bubbles: true })); });
    expect(useAutoEditorStore.getState().selectedRunCommandId).toBeNull();
  });

  it("steps Escape back from a field to the step's graph node, and from the node out of the selection", () => {
    const drive = path("depot-run", "Depot Run", [1, 4, 0], [5, 4, 0]);
    drive.waypoints[1].id = "end";
    useProjectStore.setState({ paths: { [drive.id]: drive }, autos: {}, hydrated: true });
    const host = useProjectStore.getState().newAuto("Keys");
    // a leg's time limit is an entry in Drive commands; the whole run's is the step's Ending early.
    useProjectStore.getState().updateAuto(host.id, {
      root: { kind: "group", id: "root", type: "sequence", children: [
        { kind: "composer", id: "d1", composerId: drive.id, commands: [{ id: "c1", leg: "end", phase: "giveUpAfter", seconds: 2 }] },
        { kind: "wait", id: "w1", seconds: 1 },
      ] },
    });
    act(() => useEditorStore.getState().setScreen({ view: "auto", id: host.id }));
    renderBuilder();
    const row = (id: string) => screen.getByTestId(`step-${id}`);
    const escape = (element: Element) => act(() => { fireEvent.keyDown(element, { key: "Escape" }); });
    // Enter moves into the panel; Escape from its first control comes back to the node.
    act(() => row("w1").focus());
    act(() => { fireEvent.keyDown(row("w1"), { key: "Enter" }); });
    const seconds = within(screen.getByTestId("editor-panel")).getByLabelText("wait seconds");
    expect(document.activeElement).toBe(seconds);
    escape(seconds);
    expect(document.activeElement).toBe(row("w1"));
    expect(useAutoEditorStore.getState().selectedNodeId).toBe("w1");
    // the head's buttons hand focus back the same way.
    const duplicate = within(head()).getByRole("button", { name: "Duplicate step" });
    act(() => duplicate.focus());
    escape(duplicate);
    expect(document.activeElement).toBe(row("w1"));
    escape(row("w1"));
    expect(useAutoEditorStore.getState().selectedNodeId).toBeNull();
    // the node keeps focus, so the arrow keys still walk the steps.
    expect(document.activeElement).toBe(row("w1"));
    expect(screen.getByTestId("auto-panel-kind")).toHaveTextContent(/^Auto$/);
    // inside an open command's editor: first to its entry, then the command closes, then to the node.
    act(() => useAutoEditorStore.getState().selectNode("d1"));
    section("step-commands-section");
    act(() => useAutoEditorStore.getState().selectRunCommand("c1", true));
    expect(useAutoEditorStore.getState().selectedNodeId).toBe("d1");
    const limit = screen.getByLabelText("Give up after seconds");
    act(() => limit.focus());
    escape(limit);
    const entry = within(screen.getByTestId("step-run-commands")).getByRole("button", { name: "Edit Give up after" });
    expect(document.activeElement).toBe(entry);
    expect(useAutoEditorStore.getState().selectedRunCommandId).toBe("c1");
    escape(entry);
    expect(useAutoEditorStore.getState().selectedRunCommandId).toBeNull();
    escape(entry);
    expect(document.activeElement).toBe(row("d1"));
    expect(useAutoEditorStore.getState().selectedNodeId).toBe("d1");
  });

  it("shows a drive command opened from a step chosen while Code is open in the step's Waypoint commands", () => {
    const drive = path("depot-run", "Depot Run", [1, 4, 0], [5, 4, 0]);
    useProjectStore.setState({ paths: { [drive.id]: drive }, autos: {}, hydrated: true });
    const host = useProjectStore.getState().newAuto("Code panel");
    useProjectStore.getState().updateAuto(host.id, {
      root: { kind: "group", id: "root", type: "sequence", children: [
        { kind: "composer", id: "d1", composerId: drive.id, commands: [{ id: "c1", phase: "during", commandId: "" }] },
      ] },
    });
    act(() => useEditorStore.getState().setScreen({ view: "auto", id: host.id }));
    renderBuilder();
    fireEvent.click(panelTab("Code"));
    act(() => useAutoEditorStore.getState().selectNode("d1"));
    fireEvent.click(panelTab("Properties"));
    const inspector = () => within(screen.getByTestId("editor-panel"));
    section("step-commands-section");
    fireEvent.click(inspector().getByRole("button", { name: "Edit Unassigned command" }));
    expect(inspector().getByRole("button", { name: "Edit Unassigned command" })).toHaveAttribute("aria-expanded", "true");
    expect(screen.getByTestId("auto-panel-kind")).toHaveTextContent(/^Drive · step 1/);
    expect(inspector().getByRole("heading", { level: 2 })).toHaveTextContent("Depot Run");
    act(() => useAutoEditorStore.getState().selectRunCommand(null));
    expect(inspector().getByTestId("step-run-commands")).toBeInTheDocument();
    expect(inspector().getByRole("button", { name: "Edit Unassigned command" })).toHaveAttribute("aria-expanded", "false");
  });

  it("holds export for an auto with no steps in every language, and keeps its code editable", () => {
    const auto = useProjectStore.getState().newAuto("Empty auto");
    act(() => useEditorStore.getState().setScreen({ view: "auto", id: auto.id }));
    renderBuilder();
    expect(codeBadge()).toBe("1");
    openCode();
    for (const lang of ["java", "python", "cpp"]) {
      act(() => useSettingsStore.setState({ defaultLang: lang as "java" | "python" | "cpp" }));
      expect(screen.getByTestId("auto-problems")).toHaveTextContent("This auto has no steps. Add a step before exporting.");
      expect(within(screen.getByTestId("auto-problems")).queryByRole("button", { name: "Fix" })).toBeNull();
      expect(screen.getByRole("button", { name: "Copy" })).toBeDisabled();
      expect(screen.getByRole("textbox", { name: / code, editable$/ })).toBeInTheDocument();
    }
    act(() => { useAutoEditorStore.getState().addWait(auto.root.id, 1); });
    expect(codeBadge()).toBeNull();
    expect(screen.queryByTestId("auto-problems")).toBeNull();
    expect(screen.getByRole("button", { name: "Copy" })).toBeEnabled();
  });

  it("holds export for an auto that shares its name with another while autos go on the chooser, and keeps its code editable", () => {
    const auto = useProjectStore.getState().newAuto("Score");
    useProjectStore.getState().newAuto("Other");
    act(() => { useAutoEditorStore.getState().loadAuto(auto.id); useAutoEditorStore.getState().addWait(auto.root.id, 1); useAutoEditorStore.getState().save(); });
    const other = Object.values(useProjectStore.getState().autos).find((entry) => entry.name === "Other")!;
    act(() => useEditorStore.getState().setScreen({ view: "auto", id: auto.id }));
    renderBuilder();
    expect(codeBadge()).toBeNull();
    act(() => useProjectStore.getState().renameAuto(other.id, "Score"));
    expect(codeBadge()).toBe("1");
    openCode();
    expect(screen.getByTestId("auto-problems")).toHaveTextContent(
      'Two autos are named "Score", and the auto chooser on the robot takes one auto per name. Rename one of them.');
    expect(screen.getByRole("button", { name: "Copy" })).toBeDisabled();
    expect(screen.getByRole("textbox", { name: / code, editable$/ })).toBeInTheDocument();
    const registered = useSettingsStore.getState().robotCode;
    act(() => useSettingsStore.setState({ robotCode: { ...registered,
      java: { homes: { autos: { path: "frc/robot/TempoPaths.java", kind: "file" } }, chooser: false } } }));
    expect(codeBadge()).toBeNull();
    act(() => useSettingsStore.setState({ robotCode: registered }));
  });

  it("holds export for a drive of a path with only its start waypoint", () => {
    const lone: PathProject = { id: "lone", name: "Lone", createdAt: 0, updatedAt: 0, fieldLen: 16.541, fieldWid: 8.069,
      maxV: 3, maxA: 3, maxC: 3, waypoints: [{ x: 2, y: 2, heading: { fixedRad: 0 } }] };
    useProjectStore.setState({ paths: { lone } });
    const auto = useProjectStore.getState().newAuto("Drives lone");
    useProjectStore.getState().updateAuto(auto.id, { root: { kind: "group", id: auto.root.id, type: "sequence", children: [
      { kind: "composer", id: "drive", composerId: "lone" }] } });
    act(() => useEditorStore.getState().setScreen({ view: "auto", id: auto.id }));
    renderBuilder();
    expect(codeBadge()).toBe("1");
    openCode();
    expect(screen.getByTestId("auto-problems")).toHaveTextContent("Lone has only a start waypoint. Add a waypoint to drive to, or pick a different path.");
    expect(screen.getByRole("button", { name: "Copy" })).toBeDisabled();
  });

  it("marks the step that runs a nested auto when an issue sits inside that auto", () => {
    const inner = useProjectStore.getState().newAuto("Pickup");
    useProjectStore.getState().updateAuto(inner.id, { root: { kind: "group", id: "inner-root", type: "sequence", children: [
      { kind: "wait", id: "inner-wait", seconds: 1 }, { kind: "composer", id: "inner-drive", composerId: "" },
    ] } });
    const host = useProjectStore.getState().newAuto("Host");
    useProjectStore.getState().updateAuto(host.id, { root: { kind: "group", id: "root", type: "sequence", children: [
      { kind: "wait", id: "pause", seconds: 1 }, { kind: "setlist", id: "run-pickup", setlistId: inner.id },
    ] } });
    act(() => useEditorStore.getState().setScreen({ view: "auto", id: host.id }));
    renderBuilder();
    const message = "Pickup: Pick a path for this step.";
    expect(codeBadge()).toBe("1");
    expect(stepIssues("run-pickup")).toHaveTextContent(message);
    act(() => useAutoEditorStore.getState().selectNode("run-pickup"));
    expect(within(screen.getByTestId("editor-panel")).getByRole("alert")).toHaveTextContent(message);
    // the code's issue list names it once, and Fix opens the step that runs the auto.
    act(() => useAutoEditorStore.getState().selectNode(null));
    openCode();
    const warning = screen.getByTestId("auto-problems");
    expect(within(warning).getAllByText(/Pick a path/)).toHaveLength(1);
    fireEvent.click(within(warning).getByRole("button", { name: "Fix" }));
    expect(useAutoEditorStore.getState().selectedNodeId).toBe("run-pickup");
  });

  it("counts the End when sensors of the auto's paths in the header and holds export on them", () => {
    const run = path("intake-run", "Intake Run", [0, 0, 0], [1, 0, 0]);
    run.waypoints[1] = { ...run.waypoints[1], untilSensor: "full" };
    useProjectStore.setState({ paths: { [run.id]: run }, autos: {}, hydrated: true });
    useBindingsStore.setState({ bindings: { version: 1, commands: [],
      sensors: [{ id: "full", label: "Hopper full", codeRefs: { java: "", python: "hopper_full", cpp: "" } }] } });
    const host = useProjectStore.getState().newAuto("Sensing Auto");
    useProjectStore.getState().updateAuto(host.id, { root: { kind: "group", id: "root", type: "sequence", children: [
      { kind: "composer", id: "drive", composerId: run.id },
    ] } });
    act(() => useEditorStore.getState().setScreen({ view: "auto", id: host.id }));
    renderBuilder();
    const message = "Intake Run: Waypoint 1: The sensor Hopper full has no Java code name. Set it in Sensors to export Java code.";
    // a code name belongs to its language: counted in the header, not in every language's blockers.
    expect(codeBadge()).toBeNull();
    expect(stepIssues("drive")).toHaveTextContent(message);
    openCode();
    const warning = screen.getByTestId("auto-problems");
    expect(within(warning).getAllByText(message)).toHaveLength(1);
    const screens: unknown[] = [];
    const stop = useEditorStore.subscribe((state) => { screens.push(state.screen); });
    fireEvent.click(within(warning).getByRole("button", { name: "Open in Library" }));
    stop();
    expect(screens[0]).toEqual({ view: "sensors", id: "full" });
  });

  it("holds export in every language on a path whose sensor is not in Sensors", () => {
    const run = path("intake-run", "Intake Run", [0, 0, 0], [1, 0, 0]);
    run.waypoints[1] = { ...run.waypoints[1], untilSensor: "gone" };
    useProjectStore.setState({ paths: { [run.id]: run }, autos: {}, hydrated: true });
    const host = useProjectStore.getState().newAuto("Sensing Auto");
    useProjectStore.getState().updateAuto(host.id, { root: { kind: "group", id: "root", type: "sequence", children: [
      { kind: "composer", id: "drive", composerId: run.id },
    ] } });
    act(() => useEditorStore.getState().setScreen({ view: "auto", id: host.id }));
    renderBuilder();
    expect(codeBadge()).toBe("1");
    expect(stepIssues("drive")).toHaveTextContent("Intake Run: Waypoint 1 ends early on a sensor that is not in Sensors. Pick a sensor for End when, or remove the condition.");
  });

  it("lists a nested auto's path issue once in the code view, named by the auto that holds it", () => {
    const run = path("depot-run", "Depot Run", [0, 0, 0], [1, 0, 0]);
    run.waypoints[1] = { ...run.waypoints[1], untilSensor: "gone" };
    useProjectStore.setState({ paths: { [run.id]: run }, autos: {}, hydrated: true });
    const inner = useProjectStore.getState().newAuto("Pickup");
    useProjectStore.getState().updateAuto(inner.id, { root: { kind: "group", id: "inner-root", type: "sequence", children: [
      { kind: "composer", id: "inner-drive", composerId: run.id },
    ] } });
    const host = useProjectStore.getState().newAuto("Host");
    useProjectStore.getState().updateAuto(host.id, { root: { kind: "group", id: "root", type: "sequence", children: [
      { kind: "setlist", id: "run-pickup", setlistId: inner.id },
    ] } });
    act(() => useEditorStore.getState().setScreen({ view: "auto", id: host.id }));
    renderBuilder();
    const nestedMessage = "Pickup: Depot Run: Waypoint 1 ends early on a sensor that is not in Sensors. Pick a sensor for End when, or remove the condition.";
    expect(codeBadge()).toBe("1");
    expect(stepIssues("run-pickup")).toHaveTextContent(nestedMessage);
    openCode();
    for (const lang of ["java", "python", "cpp"]) {
      act(() => useSettingsStore.setState({ defaultLang: lang as "java" | "python" | "cpp" }));
      const warning = screen.getByTestId("auto-problems");
      expect(within(warning).getAllByText(/Waypoint 1 ends early on a sensor that is not in Sensors/)).toHaveLength(1);
      expect(within(warning).getByText(nestedMessage)).toBeInTheDocument();
    }
  });

  it("lists two same-named paths' issues as two rows, and drops one when it is fixed", () => {
    const first = path("run-a", "Run", [0, 0, 0], [1, 0, 0]);
    const second = path("run-b", "Run", [1, 0, 0], [2, 0, 0]);
    for (const run of [first, second]) run.waypoints[1] = { ...run.waypoints[1], untilSensor: "gone" };
    useProjectStore.setState({ paths: { [first.id]: first, [second.id]: second }, autos: {}, hydrated: true });
    const host = useProjectStore.getState().newAuto("Two Runs");
    useProjectStore.getState().updateAuto(host.id, { root: { kind: "group", id: "root", type: "sequence", children: [
      { kind: "composer", id: "drive-a", composerId: first.id }, { kind: "composer", id: "drive-b", composerId: second.id },
    ] } });
    act(() => useEditorStore.getState().setScreen({ view: "auto", id: host.id }));
    renderBuilder();
    const message = "Run: Waypoint 1 ends early on a sensor that is not in Sensors. Pick a sensor for End when, or remove the condition.";
    expect(codeBadge()).toBe("2");
    openCode();
    expect(within(screen.getByTestId("auto-problems")).getAllByText(message)).toHaveLength(2);
    act(() => useProjectStore.getState().updatePath(second.id, { waypoints: [second.waypoints[0], { ...second.waypoints[1], untilSensor: null }] }));
    expect(codeBadge()).toBe("1");
    expect(within(screen.getByTestId("auto-problems")).getAllByText(message)).toHaveLength(1);
  });

  it("shows an unsafe typed End when in a driven path as a refusal in the code view", () => {
    const run = path("unsafe-run", "Unsafe Run", [0, 0, 0], [1, 0, 0]);
    run.waypoints[1] = { ...run.waypoints[1], until: "a.b" };
    useProjectStore.setState({ paths: { [run.id]: run }, autos: {}, hydrated: true });
    const host = useProjectStore.getState().newAuto("Unsafe Auto");
    useProjectStore.getState().updateAuto(host.id, { root: { kind: "group", id: "root", type: "sequence", children: [
      { kind: "composer", id: "drive", composerId: run.id },
    ] } });
    act(() => useEditorStore.getState().setScreen({ view: "auto", id: host.id }));
    renderBuilder();
    const message = "Unsafe Run: Waypoint 1: Unsafe end-when predicate identifier 'a.b'. Use a plain name, or a Java method's name followed by ().";
    // no language can write it, so the header and the Export tooltip both count it.
    expect(codeBadge()).toBe("1");
    expect(stepIssues("drive")).toHaveTextContent(message);
    openCode();
    for (const lang of ["java", "python", "cpp"]) {
      act(() => useSettingsStore.setState({ defaultLang: lang as "java" | "python" | "cpp" }));
      expect(within(screen.getByTestId("auto-problems")).getAllByText(message)).toHaveLength(1);
      expect(screen.getByRole("button", { name: "Copy" })).toBeDisabled();
    }
  });

  it("counts a name only the team's language reserves, and its Fix opens the step", () => {
    useSettingsStore.setState({ defaultLang: "python" });
    const run = path("reserved-run", "Reserved Run", [0, 0, 0], [1, 0, 0]);
    run.waypoints[1] = { ...run.waypoints[1], until: "def" };
    useProjectStore.setState({ paths: { [run.id]: run }, autos: {}, hydrated: true });
    const host = useProjectStore.getState().newAuto("Reserved Auto");
    useProjectStore.getState().updateAuto(host.id, { root: { kind: "group", id: "root", type: "sequence", children: [
      { kind: "composer", id: "drive", composerId: run.id },
    ] } });
    act(() => useEditorStore.getState().setScreen({ view: "auto", id: host.id }));
    renderBuilder();
    const message = "Reserved Run: Waypoint 1: Unsafe end-when predicate identifier 'def' for Python code generation. It is a reserved word in Python.";
    expect(codeBadge()).toBeNull();
    openCode();
    const warning = screen.getByTestId("auto-problems");
    expect(within(warning).getAllByText(message)).toHaveLength(1);
    expect(within(warning).queryByRole("button", { name: "Open Robot Config" })).toBeNull();
    fireEvent.click(within(warning).getByRole("button", { name: "Fix" }));
    expect(useAutoEditorStore.getState().selectedNodeId).toBe("drive");
  });

  it("lists and counts each of a nested path's sensor problems, with the nested auto's name and a Fix", () => {
    const run = path("depot-run", "Depot Run", [0, 0, 0], [2, 0, 0]);
    run.waypoints = [run.waypoints[0], { ...run.waypoints[1], x: 1, untilSensor: "gone" }, { ...run.waypoints[1], untilSensor: "gone2" }];
    useProjectStore.setState({ paths: { [run.id]: run }, autos: {}, hydrated: true });
    const inner = useProjectStore.getState().newAuto("Pickup");
    useProjectStore.getState().updateAuto(inner.id, { root: { kind: "group", id: "inner-root", type: "sequence", children: [
      { kind: "composer", id: "inner-drive", composerId: run.id },
    ] } });
    const host = useProjectStore.getState().newAuto("Host");
    useProjectStore.getState().updateAuto(host.id, { root: { kind: "group", id: "root", type: "sequence", children: [
      { kind: "setlist", id: "run-pickup", setlistId: inner.id },
    ] } });
    act(() => useEditorStore.getState().setScreen({ view: "auto", id: host.id }));
    renderBuilder();
    expect(codeBadge()).toBe("2");
    openCode();
    const warning = screen.getByTestId("auto-problems");
    for (const leg of [1, 2]) {
      const message = `Pickup: Depot Run: Waypoint ${leg} ends early on a sensor that is not in Sensors. Pick a sensor for End when, or remove the condition.`;
      expect(within(warning).getAllByText(message)).toHaveLength(1);
      expect(within(warning).getAllByText(new RegExp(`Waypoint ${leg} ends early`))).toHaveLength(1);
    }
    expect(within(warning).getAllByRole("button", { name: "Fix" })).toHaveLength(2);
  });

  it("counts a nested issue once however many steps run its auto", () => {
    const inner = useProjectStore.getState().newAuto("Pickup");
    useProjectStore.getState().updateAuto(inner.id, { root: { kind: "group", id: "inner-root", type: "sequence", children: [
      { kind: "composer", id: "inner-drive", composerId: "" },
    ] } });
    const host = useProjectStore.getState().newAuto("Host");
    useProjectStore.getState().updateAuto(host.id, { root: { kind: "group", id: "root", type: "sequence", children: [
      { kind: "setlist", id: "first", setlistId: inner.id }, { kind: "setlist", id: "again", setlistId: inner.id },
    ] } });
    act(() => useEditorStore.getState().setScreen({ view: "auto", id: host.id }));
    renderBuilder();
    const message = "Pickup: Pick a path for this step.";
    for (const step of ["first", "again"]) {
      expect(stepIssues(step)).toHaveTextContent(message);
    }
    expect(codeBadge()).toBe("1");
    openCode();
    expect(within(screen.getByTestId("auto-problems")).getAllByText(message)).toHaveLength(1);
  });

  it("raises no issue for a mixed group that the Java output writes as a named intermediate", () => {
    const drive = path("depot-run", "Depot Run", [1, 4, 0], [5, 4, 0]);
    useProjectStore.setState({ paths: { [drive.id]: drive }, autos: {}, hydrated: true });
    const host = useProjectStore.getState().newAuto("Mixed group");
    useProjectStore.getState().updateAuto(host.id, { root: { kind: "group", id: "root", type: "sequence", children: [
      { kind: "group", id: "mixed", type: "deadline", children: [
        { kind: "composer", id: "leader", composerId: drive.id }, { kind: "wait", id: "pause", seconds: 1 },
      ] },
    ] } });
    act(() => useEditorStore.getState().setScreen({ view: "auto", id: host.id }));
    renderBuilder();
    expect(codeBadge()).toBeNull();
    expect(screen.queryByRole("img", { name: /Java export/ })).toBeNull();
    openCode();
    expect(screen.queryByTestId("auto-problems")).toBeNull();
    expect(screen.getByRole("button", { name: "Copy" })).toBeEnabled();
    // a concurrent group with one step still has no output in any language.
    act(() => useAutoEditorStore.getState().setGroupType("mixed", "parallel"));
    act(() => useAutoEditorStore.getState().removeNodeAt("pause"));
    expect(codeBadge()).toBe("1");
    expect(screen.getByTestId("auto-problems")).toHaveTextContent("'Parallel' needs at least two steps.");
    expect(screen.getByRole("button", { name: "Copy" })).toBeDisabled();
    // the message names the group in the form Simple names picks, and follows a change.
    act(() => useSettingsStore.getState().update({ simpleNames: true }));
    expect(screen.getByTestId("auto-problems")).toHaveTextContent("'At the same time' needs at least two steps.");
    act(() => useSettingsStore.getState().update({ simpleNames: false }));
    expect(screen.getByTestId("auto-problems")).toHaveTextContent("'Parallel' needs at least two steps.");
  });

  it("checks command code names in the team's language, as Code mode does for the language it shows", () => {
    // commands found in a Python robot project carry only a Python name.
    useBindingsStore.setState({ bindings: { version: 1, sensors: [], commands: [{
      id: "shoot", label: "Shoot", effect: { kind: "none" }, driveOwnership: "none",
      codeRefs: { java: "", python: "shoot", cpp: "" },
    }] }, hydrated: true });
    useSettingsStore.setState({ defaultLang: "python" });
    const host = useProjectStore.getState().newAuto("Python team");
    useProjectStore.getState().updateAuto(host.id, { root: { kind: "group", id: "root", type: "sequence", children: [
      { kind: "command", id: "shoot-step", commandId: "shoot" },
    ] } });
    act(() => useEditorStore.getState().setScreen({ view: "auto", id: host.id }));
    renderBuilder();
    expect(codeBadge()).toBeNull();
    openCode();
    expect(screen.queryByTestId("auto-problems")).toBeNull();
    expect(screen.getByRole("button", { name: "Copy" })).toBeEnabled();
    // Code mode still refuses the Java file, which has no name to call.
    act(() => useSettingsStore.setState({ defaultLang: "java" }));
    expect(screen.getByTestId("auto-problems")).toBeInTheDocument();
    expect(screen.getByRole("button", { name: "Copy" })).toBeDisabled();
    // a Java team sees the missing name on the step; it stops only the Java file.
    act(() => useSettingsStore.setState({ defaultLang: "java" }));
    expect(codeBadge()).toBeNull();
    fireEvent.click(panelTab("Properties"));
    expect(stepIssues("shoot-step")).toHaveTextContent(/missing its Java code name/);
  });

  it("opens export for a command with a name but no codeRefs, and warns on the language missing one", () => {
    useBindingsStore.setState({ bindings: { version: 1, sensors: [], commands: [{
      id: "shoot", label: "Shoot", effect: { kind: "none" }, driveOwnership: "none",
      codeRefs: { java: "", python: "", cpp: "" },
    }] }, hydrated: true });
    const drive = path("depot-run", "Depot Run", [1, 4, 0], [5, 4, 0]);
    useProjectStore.setState({ paths: { [drive.id]: drive }, autos: {}, hydrated: true });
    const host = useProjectStore.getState().newAuto("No Code Auto");
    useProjectStore.getState().updateAuto(host.id, {
      root: {
        kind: "group", id: "root", type: "sequence", children: [
          { kind: "composer", id: "drive-step", composerId: drive.id },
          { kind: "command", id: "shoot-step", commandId: "shoot" },
        ],
      },
    });
    act(() => useEditorStore.getState().setScreen({ view: "auto", id: host.id }));
    renderBuilder();

    // missing per-language codeRefs must not gate opening the code.
    const code = panelTab("Code");
    expect(code).not.toBeDisabled();
    openCode();

    // export offers generated code only: there is no .tempo-auto tab.
    expect(screen.queryByRole("tab", { name: "Robot file (.tempo-auto)" })).toBeNull();
    expect(screen.queryByTestId("auto-export-robot")).toBeNull();

    // the missing java binding surfaces as this language's warning.
    const missing = "This command is missing its Java code name, or the name has characters that aren't allowed. Set it in Commands.";
    expect(screen.getByText(missing)).toBeInTheDocument();
    expect(screen.getByRole("button", { name: "Copy" })).toBeDisabled();
  });

  describe("undo and redo while the code does not parse", () => {
    const AIM = { id: "aim", label: "Aim", effect: { kind: "none" as const }, driveOwnership: "none" as const,
      codeRefs: { java: "aimCommand", python: "aim_command", cpp: "makeAimCommand" } };
    const history = () => {
      const { past, future } = useAutoEditorStore.getState();
      return { past: past.length, future: future.length };
    };
    const press = (target: Element, init: KeyboardEventInit) => {
      const event = new KeyboardEvent("keydown", { bubbles: true, cancelable: true, ...init });
      act(() => { target.dispatchEvent(event); });
      return event;
    };
    const SHORTCUTS: KeyboardEventInit[] = [
      { key: "z", ctrlKey: true }, { key: "Z", ctrlKey: true, shiftKey: true }, { key: "y", ctrlKey: true },
      { key: "z", metaKey: true }, { key: "Z", metaKey: true, shiftKey: true },
    ];
    // an auto renamed twice with one rename undone, so both Undo and Redo
    // have a step, then a Code view draft that names a path that is not there.
    const openBrokenDraft = async () => {
      useBindingsStore.setState({ bindings: { version: 1, sensors: [], commands: [AIM] }, hydrated: true });
      const drive = path("depot-run", "Depot Run", [1, 4, 0], [5, 4, 0]);
      useProjectStore.setState({ paths: { [drive.id]: drive }, autos: {}, hydrated: true });
      const host = useProjectStore.getState().newAuto("Held");
      useProjectStore.getState().updateAuto(host.id, { root: { kind: "group", id: "root", type: "sequence", children: [
        { kind: "composer", id: "d1", composerId: drive.id, commands: [{ id: "c1", phase: "during", commandId: "aim" }] },
      ] } });
      act(() => useEditorStore.getState().setScreen({ view: "auto", id: host.id }));
      renderBuilder();
      act(() => {
        const store = useAutoEditorStore.getState();
        store.setAutoField({ name: "Held once" });
        store.setAutoField({ name: "Held twice" });
        store.undo();
      });
      const undo = autoTools().getByRole("button", { name: "undo" }), redo = autoTools().getByRole("button", { name: "redo" });
      // the drive's Waypoint commands, open before the code breaks.
      act(() => useAutoEditorStore.getState().selectNode("d1"));
      section("step-commands-section");
      expect(undo).toBeEnabled();
      expect(redo).toBeEnabled();
      openCode();
      const code = screen.getByLabelText(/ code, editable$/) as HTMLElement;
      const valid = codeValue(code);
      expect(valid).toContain('Setlist.named("Held once")');
      const broken = valid.replace(".drive(depotRun)", ".drive(missingPath)");
      changeCode(code, broken);
      await waitFor(() => expect(within(screen.getByTestId("code-view")).getByRole("alert")).toHaveTextContent("missingPath"));
      act(() => useAutoEditorStore.getState().selectNode("d1"));
      return { code, valid, broken, undo, redo, auto: useAutoEditorStore.getState().auto, history: history() };
    };

    it("disables Undo and Redo, and gives the reason as their title and description", async () => {
      const { undo, redo } = await openBrokenDraft();
      expect(undo).toBeDisabled();
      expect(undo).toHaveAttribute("title", "Fix the code before undoing");
      expect(undo).toHaveAccessibleDescription("Fix the code before undoing");
      expect(redo).toBeDisabled();
      expect(redo).toHaveAttribute("title", "Fix the code before redoing");
      expect(redo).toHaveAccessibleDescription("Fix the code before redoing");
    });

    it("leaves the draft and the auto alone on the undo and redo keys outside the code", async () => {
      const { code, broken, auto, history: before } = await openBrokenDraft();
      const inspector = within(screen.getByTestId("editor-panel"));
      const targets = [
        inspector.getByRole("button", { name: "Edit Aim", hidden: true }),
        panelTab("Properties"),
        screen.getByTestId("editor-canvas"),
        document.body,
      ];
      for (const target of targets) {
        for (const shortcut of SHORTCUTS) {
          expect(press(target, shortcut).defaultPrevented).toBe(true);
          expect(codeValue(code)).toBe(broken);
          expect(useAutoEditorStore.getState().auto).toBe(auto);
          expect(history()).toEqual(before);
        }
      }
      expect(within(screen.getByTestId("code-view")).getByRole("alert")).toHaveTextContent("missingPath");
    });

    it("holds the step's settings and its drive command with the reason, and leaves the field to select and view", async () => {
      const { code, valid } = await openBrokenDraft();
      const HOLD = "Fix the code before editing";
      const inspector = screen.getByTestId("editor-panel");
      const settings = inspector.querySelector<HTMLFieldSetElement>(".auto-panel__settings")!;
      expect(settings).toBeDisabled();
      expect(settings).toHaveAttribute("title", HOLD);
      expect(settings).toHaveAccessibleDescription(HOLD);
      fireEvent.click(within(inspector).getByRole("button", { name: "Edit Aim", hidden: true }));
      const editor = inspector.querySelector<HTMLFieldSetElement>("[data-run-editor]")!;
      expect(editor).toBeDisabled();
      expect(editor).toHaveAttribute("title", HOLD);
      expect(editor).toHaveAccessibleDescription(HOLD);
      const note = screen.getByTestId("code-blocked");
      expect(note).toHaveTextContent("Fix the code before editing on the field");
      // the field under the note still takes the pointer, to select, pan and zoom.
      expect(note).toHaveStyle({ pointerEvents: "none" });
      changeCode(code, valid);
      await waitFor(() => expect(settings).toBeEnabled());
      expect(settings).not.toHaveAttribute("title");
      expect(editor).not.toHaveAttribute("title");
      expect(screen.queryByTestId("code-blocked")).toBeNull();
    });

    it("Steps visibly retains an invalid draft and holds list edits until it is repaired", async () => {
      const { code, valid, broken } = await openBrokenDraft();
      const before = useAutoEditorStore.getState().auto;
      fireEvent.click(panelTab("Properties"));
      expect(useAutoEditorStore.getState().codeBlocked).toBe(true);
      expect(screen.getByTestId("code-draft-hold")).toBeVisible();
      // the Steps section's Add step holds, as does each step's settings fieldset.
      const add = screen.getByRole("button", { name: "Add step" });
      expect(add).toBeDisabled();
      press(document.body, { key: "Delete" });
      act(() => useAutoEditorStore.getState().setAutoField({ name: "Changed from list" }));
      expect(useAutoEditorStore.getState().auto).toBe(before);
      expect(codeValue(code)).toBe(broken);
      fireEvent.click(screen.getByRole("button", { name: "Edit code" }));
      expect(code).toBeVisible();
      changeCode(code, valid);
      await waitFor(() => expect(useAutoEditorStore.getState().codeBlocked).toBe(false));
      fireEvent.click(panelTab("Properties"));
      expect(screen.queryByTestId("code-draft-hold")).toBeNull();
      expect(screen.getByRole("button", { name: "Add step" })).toBeEnabled();
    });

    it("refuses edits through the debounce before a parse, and nothing changes look", async () => {
      const { code, valid } = await openBrokenDraft();
      changeCode(code, valid);
      await waitFor(() => expect(useAutoEditorStore.getState().codeBlocked).toBe(false));
      const before = useAutoEditorStore.getState().auto;
      // typed, not yet parsed.
      const typed = `${valid}\n`;
      changeCode(code, typed);
      expect(useAutoEditorStore.getState().codeBlocked).toBe(true);
      const inspector = screen.getByTestId("editor-panel");
      const flip = autoTools().getByRole("button", { name: "Mirror auto" });
      expect(flip).toBeEnabled();
      press(document.body, { key: "Delete" });
      fireEvent.click(flip);
      act(() => { useAutoEditorStore.getState().setAutoField({ name: "Renamed" }); });
      expect(useAutoEditorStore.getState().auto).toBe(before);
      expect(codeValue(code)).toBe(typed);
      const settings = inspector.querySelector<HTMLFieldSetElement>(".auto-panel__settings")!;
      expect(settings).toBeEnabled();
      expect(settings).not.toHaveAttribute("title");
      expect(screen.queryByTestId("code-blocked")).toBeNull();
      expect(autoTools().getByRole("button", { name: "undo" })).not.toHaveAttribute("aria-describedby");
      await waitFor(() => expect(useAutoEditorStore.getState().codeBlocked).toBe(false));
      expect(useAutoEditorStore.getState().auto!.root.children.map((c) => c.id)).toEqual(["d1"]);
    });

    it("leaves Ctrl+Z in the code to the text editor, and gives undo back once the draft parses", async () => {
      const { code, valid, undo, redo, auto, history: before } = await openBrokenDraft();
      // Text undo restores the source before the document parser runs.
      expect(press(code, { key: "z", ctrlKey: true }).defaultPrevented).toBe(true);
      expect(codeValue(code)).toBe(valid);
      expect(useAutoEditorStore.getState().auto).toBe(auto);
      expect(history()).toEqual(before);
      expect(undo).toBeDisabled();
      await waitFor(() => expect(undo).toBeEnabled());
      expect(undo).toHaveAttribute("title", "Undo (Ctrl+Z)");
      expect(undo).toHaveAccessibleDescription("Undo (Ctrl+Z)");
      expect(redo).toHaveAttribute("title", "Redo (Ctrl+Y)");
      expect(redo).toHaveAccessibleDescription("Redo (Ctrl+Y)");
      // the parse is one undo step; the next undoes the rename, and the code follows.
      const entry = within(screen.getByTestId("editor-panel")).getByRole("button", { name: "Edit Aim", hidden: true });
      press(entry, { key: "z", ctrlKey: true });
      press(entry, { key: "z", ctrlKey: true });
      expect(useAutoEditorStore.getState().auto!.name).toBe("Held");
      expect(codeValue(code)).toContain('Setlist.named("Held")');
    });
  });
});

function path(
  id: string,
  name: string,
  start: [number, number, number],
  end: [number, number, number],
): PathProject {
  return {
    id, name, createdAt: 0, updatedAt: 0,
    waypoints: [
      { x: start[0], y: start[1], heading: { fixedRad: start[2] } },
      { x: end[0], y: end[1], heading: { fixedRad: end[2] } },
    ],
    fieldLen: 16.541, fieldWid: 8.069, maxV: 4, maxA: 3, maxC: 8,
  };
}

/** `p` stopping at its end: no route flows from it into the drive after it. */
function stopping(p: PathProject): PathProject {
  return { ...p, waypoints: p.waypoints.map((w, i) => i === p.waypoints.length - 1 ? { ...w, junction: { type: "stop" as const } } : w) };
}
