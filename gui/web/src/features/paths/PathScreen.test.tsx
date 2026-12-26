import { quantizeDocument } from "../../units/documentPrecision";
import { codeValue, changeCode } from "../../test/codeView";
import { beforeEach, vi } from "vitest";
import { render, screen, fireEvent, act, waitFor, within } from "@testing-library/react";
import { PathScreen } from "./PathScreen";
import { placeItemAt } from "./pathItems";
import { navigate } from "../../app/router";
import { PlannerContext } from "../../planner/plannerContext";
import { useEditorStore } from "./pathEditorStore";
import { followOtherTabs, useProjectStore, type PathProject } from "../../workspace/projectStore";
import { usePackStore, packDocFromGamePack } from "../packs/packStore";
import { useSettingsStore } from "../settings/settingsStore";
import { useRobotStore } from "../robot/robotStore";
import { useBindingsStore } from "../bindings/bindingsStore";
import { PRESETS } from "../packs/presets";
import type { PlannerService } from "../../planner/types";

const project: PathProject = {
  id: "p1", name: "Depot Run", createdAt: 0, updatedAt: 0,
  waypoints: [{ x: 2, y: 2, heading: "any" }, { x: 8, y: 6, heading: "any" }],
  fieldLen: 16.541, fieldWid: 8.069, maxV: 4.5, maxA: 3, maxC: 8.1, thumb: null,
};
const makePlanner = (): PlannerService & { loadPack: ReturnType<typeof vi.fn>; planRouted: ReturnType<typeof vi.fn>; planPreview: ReturnType<typeof vi.fn> } => ({
  init: async () => {},
  planPreview: vi.fn(async () => ({ samples: new Float64Array([0,2,2,0,0, 1,8,6,0,3]), stride: 5, count: 2, duration: 1 })),
  parsePack: async () => ({ length: 16, width: 8, shapes: [] }),
  loadPack: vi.fn(async () => ({ length: 16.541, width: 8.0693, fieldCenter: [8.2705, 4.03465] as [number, number], symmetry: 0, shapes: [] })),
  planRouted: vi.fn(async () => ({ samples: new Float64Array([0,2,2,0,0, 2,8,6,0,3]), stride: 5, count: 2, duration: 2 })),
} as any);
const planner = makePlanner();
const renderScreen = (p: PlannerService = planner) => render(<PlannerContext.Provider value={p}><PathScreen /></PlannerContext.Provider>);

const activatePack = () => {
  const pk = structuredClone(PRESETS[0]);
  usePackStore.setState({ packs: { [pk.id]: packDocFromGamePack(pk) }, activePackId: pk.id });
};
/** the panel's Code tab, which shows the path's code. */
const codeTab = () => screen.getByRole("tab", { name: /^Code/ });
const propertiesTab = () => screen.getByRole("tab", { name: "Properties" });
/** the tool bar over the field, which holds Undo and Redo. */
const tools = () => within(screen.getByRole("toolbar", { name: "Path tools" }));
const panel = () => within(screen.getByRole("complementary", { name: "Selection" }));
/** saves now, as the autosave would, and the header says so. */
const save = () => {
  act(() => useEditorStore.getState().saveProject());
  expect(within(screen.getByTestId("editor-header")).getByText("All changes saved")).toBeInTheDocument();
};
const key = (k: string, init: KeyboardEventInit = {}) => act(() => { window.dispatchEvent(new KeyboardEvent("keydown", { key: k, bubbles: true, ...init })); });

beforeEach(() => {
  vi.useRealTimers();
  localStorage.clear();
  useProjectStore.setState({ paths: { p1: project }, autos: {}, hydrated: true, saving: {}, externalPathVersions: {} });
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  usePackStore.setState(usePackStore.getInitialState(), true);
  useRobotStore.setState(useRobotStore.getInitialState(), true);
  useRobotStore.getState().setRobot({ autoAngularLimits: { velocity: false, acceleration: false } });
  useBindingsStore.setState(useBindingsStore.getInitialState(), true);
  useSettingsStore.setState({ units: "m", angularUnit: "deg" });
  useEditorStore.getState().setScreen({ view: "path", id: "p1" });
});

test("loads the project named in the route and renders its name + waypoints", () => {
  renderScreen();
  expect(within(screen.getByTestId("editor-header")).getByText("Depot Run")).toBeInTheDocument();
  expect(panel().getByRole("heading", { name: "Depot Run" })).toBeInTheDocument();
  expect(useEditorStore.getState().pathId).toBe("p1");
  expect(useEditorStore.getState().waypoints).toHaveLength(2);
});

test.each(["Field key", "Game pack overlays"])("%s keeps document shortcuts local and leaves native keys available", (name) => {
  renderScreen();
  act(() => {
    const store = useEditorStore.getState();
    store.select(0);
    store.copySelection();
    store.setPathName("First rename");
    store.setPathName("Second rename");
    store.undo();
    store.select(1);
  });
  const snapshot = () => {
    const { waypoints, pathName, past, future, clipboard, selected } = useEditorStore.getState();
    return { waypoints, pathName, past, future, clipboard, selected };
  };
  const before = snapshot();
  const button = screen.getByRole("button", { name });
  fireEvent.click(button);
  const targets = name === "Field key" ? [button, screen.getByRole("dialog", { name: "Field key" })] : [button];
  for (const target of targets) {
    target.focus();
    for (const key of ["ArrowDown", "ArrowUp", "ArrowLeft", "ArrowRight", "PageDown", "PageUp", "Home", "End", " ", "Tab", "Delete", "Backspace"]) {
      expect(fireEvent.keyDown(target, { key }), key).toBe(true);
      expect(snapshot(), key).toEqual(before);
    }
    for (const modifier of [{ ctrlKey: true }, { metaKey: true }]) {
      for (const shortcut of [{ key: "z" }, { key: "Z", shiftKey: true }, { key: "y" }, { key: "c" }, { key: "v" }]) {
        fireEvent.keyDown(target, { ...modifier, ...shortcut });
        expect(snapshot(), shortcut.key).toEqual(before);
      }
    }
  }
  if (name === "Key") {
    expect(fireEvent.keyDown(targets[1], { key: "Escape" })).toBe(false);
    expect(screen.queryByRole("dialog", { name: "Field key" })).toBeNull();
    expect(button).toHaveFocus();
    expect(snapshot()).toEqual(before);
  }
  const canvas = screen.getByTestId("field-canvas");
  canvas.focus();
  fireEvent.keyDown(canvas, { key: "ArrowDown" });
  expect(useEditorStore.getState().waypoints[1].y).toBeCloseTo(before.waypoints[1].y - 0.05);
});

test("Mirror left/right replans, updates editable code, and supports undo and saving", async () => {
  useSettingsStore.setState({ defaultLang: "java" });
  const p = makePlanner();
  renderScreen(p);
  await waitFor(() => expect(p.planRouted).toHaveBeenCalled());
  const before = useEditorStore.getState().waypoints;
  const calls = p.planRouted.mock.calls.length;
  expect(screen.getByRole("button", { name: "Mirror left/right" })).toHaveTextContent(/^Mirror$/);
  expect(screen.getByRole("button", { name: "Mirror left/right" })).toHaveAttribute("title", expect.stringContaining("Mirror the path"));
  // the mirror sits at the header's right.
  expect(within(screen.getByTestId("editor-header")).getByRole("button", { name: "Mirror left/right" })).toBeInTheDocument();
  fireEvent.click(screen.getByRole("button", { name: "Mirror left/right" }));
  expect(useEditorStore.getState().waypoints[0].y).toBeCloseTo(project.fieldWid - 2);
  expect(useEditorStore.getState().waypoints[1].y).toBeCloseTo(project.fieldWid - 6);
  await waitFor(() => expect(p.planRouted.mock.calls.length).toBeGreaterThan(calls));
  fireEvent.click(codeTab());
  await waitFor(() => expect(codeValue((screen.getByLabelText("path code") as HTMLElement))).toContain(`.to(8, ${2.069})`));
  fireEvent.click(tools().getByRole("button", { name: "undo" }));
  expect(useEditorStore.getState().waypoints).toEqual(before);
  fireEvent.click(tools().getByRole("button", { name: "redo" }));
  save();
  expect(useProjectStore.getState().paths.p1.waypoints[1].y).toBeCloseTo(2.069);
});

test("the Position mirror icon changes only the selected waypoint and supports undo", async () => {
  const p = makePlanner();
  renderScreen(p);
  await waitFor(() => expect(p.planRouted).toHaveBeenCalled());
  fireEvent.click(screen.getByTestId("wp-row-1"));
  const original = useEditorStore.getState().waypoints;
  const calls = p.planRouted.mock.calls.length;
  const button = within(screen.getByTestId("editor-panel").querySelector<HTMLElement>("[data-waypoint-head]")!).getByRole("button", { name: "Mirror waypoint left/right" });
  expect(button.querySelector("svg")).not.toBeNull();
  fireEvent.click(button);
  expect(useEditorStore.getState().waypoints[0]).toEqual(original[0]);
  expect(useEditorStore.getState().waypoints[1].y).toBeCloseTo(project.fieldWid - original[1].y);
  expect(Number((screen.getByLabelText("waypoint y") as HTMLInputElement).value)).toBeCloseTo(2.069, 12);
  await waitFor(() => expect(p.planRouted.mock.calls.length).toBeGreaterThan(calls));
  fireEvent.click(tools().getByRole("button", { name: "undo" }));
  expect(useEditorStore.getState().waypoints).toEqual(original);
  fireEvent.click(tools().getByRole("button", { name: "redo" }));
  save();
  expect(useProjectStore.getState().paths.p1.waypoints[0]).toEqual(original[0]);
  expect(useProjectStore.getState().paths.p1.waypoints[1].y).toBeCloseTo(2.069);
});

test("the Position mirror icon supports multiple selected waypoints and blocks unfinished code edits", () => {
  renderScreen();
  fireEvent.click(screen.getByTestId("wp-row-0"));
  act(() => useEditorStore.getState().toggleMulti(1));
  const button = screen.getByRole("button", { name: "Mirror selected waypoints left/right" });
  act(() => useEditorStore.getState().setCodeBlocked(true));
  expect(button).toBeDisabled();
  act(() => useEditorStore.getState().setCodeBlocked(false));
  fireEvent.click(button);
  expect(useEditorStore.getState().waypoints.map((point) => point.y)).toEqual(quantizeDocument([project.fieldWid - 2, project.fieldWid - 6]));
  expect(useEditorStore.getState().past).toHaveLength(1);
  expect(useEditorStore.getState().selected).toBe(0);
  expect(useEditorStore.getState().multi).toEqual([1]);
});

test("Mirror left/right is disabled for an empty path or an unfinished code edit", () => {
  renderScreen();
  act(() => useEditorStore.getState().setCodeBlocked(true));
  expect(screen.getByRole("button", { name: "Mirror left/right" })).toBeDisabled();
  act(() => {
    useEditorStore.getState().setCodeBlocked(false);
    useEditorStore.getState().clearWaypoints();
  });
  expect(screen.getByRole("button", { name: "Mirror left/right" })).toBeDisabled();
});

test("a crossing without mirrored terrain shows a dismissible error and leaves the path unchanged", () => {
  renderScreen();
  act(() => useEditorStore.getState().updateWaypoint(1, { crossings: [{ terrainId: "Missing", allowanceM: 0.5 }] }));
  const before = useEditorStore.getState().waypoints;
  fireEvent.click(screen.getByRole("button", { name: "Mirror left/right" }));
  expect(screen.getByRole("dialog", { name: "Cannot mirror path" })).toBeVisible();
  expect(useEditorStore.getState().waypoints).toBe(before);
  fireEvent.click(screen.getAllByRole("button", { name: "Close" })[0]);
  expect(screen.queryByRole("dialog")).toBeNull();
});

test("editing and undoing a speed zone replans with its velocity and acceleration caps", async () => {
  activatePack();
  const planner = makePlanner();
  renderScreen(planner);
  await waitFor(() => expect(planner.planRouted).toHaveBeenCalled());
  act(() => {
    const store = useEditorStore.getState();
    store.beginGesture();
    store.addZone();
    store.updateZone(useEditorStore.getState().constraintZones[0].id, { maxVel: 1, maxAccel: 0.5 });
    store.endGesture();
  });
  await waitFor(() => expect(planner.planRouted.mock.lastCall?.[0].targets[0].constraints).toEqual({
    max_velocity_mps: 1, max_acceleration_mps2: 0.5, max_centripetal_mps2: 8.1,
  }));
  act(() => useEditorStore.getState().undo());
  await waitFor(() => expect(planner.planRouted.mock.lastCall?.[0].targets[0].constraints).toBeUndefined());
});

test("clearing a path's own time limit updates the preview and code, supports undo, and stays removed after saving", async () => {
  useProjectStore.setState({ paths: { p1: { ...project, waypoints: [
    project.waypoints[0], { ...project.waypoints[1], timeout: 0.01 },
    { x: 10, y: 6, heading: "any" },
  ] } } });
  useSettingsStore.setState({ defaultLang: "java" });
  activatePack();
  const planner = makePlanner();
  const view = renderScreen(planner);
  await waitFor(() => expect(planner.planRouted.mock.lastCall?.[0].targets[1].break_before).toBe(true));
  fireEvent.click(screen.getByTestId("wp-row-1"));
  // the ending shows in More, whose title says the drive ends early, with Clear ending.
  const more = () => screen.getByTestId("wp-more");
  const head = () => more().querySelector<HTMLButtonElement>(":scope > button")!;
  if (head().getAttribute("aria-expanded") === "false") fireEvent.click(head());
  expect(head()).toHaveTextContent("Conditions · ends early");
  fireEvent.click(within(more()).getByRole("button", { name: "Clear ending" }));
  expect(useEditorStore.getState().waypoints[1].timeout).toBeNull();
  expect(head()).toHaveTextContent(/^Conditions$/);
  await waitFor(() => expect(planner.planRouted.mock.lastCall?.[0].targets[1].break_before).toBeUndefined());

  fireEvent.click(tools().getByRole("button", { name: "undo" }));
  expect(head()).toHaveTextContent("Conditions · ends early");
  fireEvent.click(tools().getByRole("button", { name: "redo" }));
  expect(head()).toHaveTextContent(/^Conditions$/);
  save();
  expect(useProjectStore.getState().paths.p1.waypoints[1].timeout).toBeNull();
  fireEvent.click(codeTab());
  const code = screen.getByLabelText("path code") as HTMLElement;
  expect(codeValue(code)).toContain("Composer");
  expect(codeValue(code)).not.toContain(".giveUpAfter(");

  view.unmount();
  act(() => {
    useEditorStore.setState(useEditorStore.getInitialState(), true);
    useEditorStore.getState().setScreen({ view: "path", id: "p1" });
  });
  renderScreen(planner);
  fireEvent.click(propertiesTab());
  fireEvent.click(screen.getByTestId("wp-row-1"));
  expect(useEditorStore.getState().waypoints[1].timeout).toBeNull();
  expect(screen.getByTestId("wp-more").querySelector(":scope > button")).toHaveTextContent(/^Conditions$/);
});

test("the title renames the open path without losing unsaved waypoints and supports undo", () => {
  renderScreen();
  act(() => useEditorStore.getState().moveWaypoint(1, 7, 5));
  fireEvent.doubleClick(screen.getByRole("button", { name: "Depot Run" }));
  const input = screen.getByRole("textbox", { name: "Path name" });
  fireEvent.change(input, { target: { value: "Bump Route" } });
  fireEvent.keyDown(input, { key: "Enter" });
  expect(within(screen.getByTestId("editor-header")).getByRole("heading", { name: "Bump Route" })).toBeVisible();
  expect(useEditorStore.getState().waypoints[1]).toMatchObject({ x: 7, y: 5 });
  fireEvent.click(tools().getByRole("button", { name: "undo" }));
  expect(within(screen.getByTestId("editor-header")).getByRole("heading", { name: "Depot Run" })).toBeVisible();
  expect(useEditorStore.getState().waypoints[1]).toMatchObject({ x: 7, y: 5 });
  fireEvent.click(tools().getByRole("button", { name: "redo" }));
  act(() => useEditorStore.getState().saveProject());
  expect(useProjectStore.getState().paths.p1.name).toBe("Bump Route");
  expect(useEditorStore.getState().screen).toEqual({ view: "path", id: "p1" });
});

test("the path panel renames the path from its name, as the title does, and Escape keeps the old name", () => {
  renderScreen();
  fireEvent.click(propertiesTab());
  const panel = within(screen.getByTestId("editor-panel"));
  fireEvent.click(panel.getByRole("button", { name: "Path name: Depot Run. Rename" }));
  let input = panel.getByRole("textbox", { name: "Path name" });
  fireEvent.change(input, { target: { value: "Ignored" } });
  fireEvent.keyDown(input, { key: "Escape" });
  expect(useEditorStore.getState().pathName).toBe("Depot Run");
  fireEvent.click(panel.getByRole("button", { name: "Path name: Depot Run. Rename" }));
  input = panel.getByRole("textbox", { name: "Path name" });
  fireEvent.change(input, { target: { value: "Bump Route" } });
  fireEvent.keyDown(input, { key: "Enter" });
  expect(useEditorStore.getState().pathName).toBe("Bump Route");
  expect(within(screen.getByTestId("editor-header")).getByRole("heading", { name: "Bump Route" })).toBeVisible();
  act(() => useEditorStore.getState().saveProject());
  expect(useProjectStore.getState().paths.p1.name).toBe("Bump Route");
});

test("arrow keys on the panel tabs preserve the selected waypoint and history", () => {
  renderScreen();
  fireEvent.click(screen.getByTestId("wp-row-1"));
  const before = useEditorStore.getState().waypoints;
  const past = useEditorStore.getState().past, future = useEditorStore.getState().future;
  const tab = propertiesTab();
  tab.focus();
  for (const key of ["ArrowUp", "ArrowDown"]) {
    fireEvent.keyDown(tab, { key });
    expect(useEditorStore.getState().waypoints).toBe(before);
    expect(useEditorStore.getState().past).toBe(past);
    expect(useEditorStore.getState().future).toBe(future);
    expect(useEditorStore.getState().selected).toBe(1);
  }
});

test("typing a title keeps native text undo separate from path history", () => {
  renderScreen();
  act(() => useEditorStore.getState().moveWaypoint(1, 7, 5));
  const past = useEditorStore.getState().past;
  fireEvent.doubleClick(screen.getByRole("button", { name: "Depot Run" }));
  const input = screen.getByRole("textbox", { name: "Path name" });
  fireEvent.change(input, { target: { value: "Bump Route" } });
  for (const key of ["z", "y"]) {
    const event = new KeyboardEvent("keydown", { key, ctrlKey: true, bubbles: true, cancelable: true });
    fireEvent(input, event);
    expect(event.defaultPrevented).toBe(false);
    expect(useEditorStore.getState().past).toBe(past);
    expect(useEditorStore.getState().waypoints[1]).toMatchObject({ x: 7, y: 5 });
  }
  fireEvent.keyDown(input, { key: "Escape" });
  expect(within(screen.getByTestId("editor-header")).getByRole("heading", { name: "Depot Run" })).toBeVisible();
  expect(useEditorStore.getState().past).toBe(past);
});

test("invalid path code disables title renaming without discarding the draft", async () => {
  renderScreen();
  fireEvent.click(codeTab());
  const code = screen.getByLabelText("path code");
  const invalid = codeValue((code as HTMLElement)) + "\n.invalidCall(";
  changeCode(code, invalid);
  await waitFor(() => expect(useEditorStore.getState().codeInvalid).toBe(true));
  fireEvent.doubleClick(screen.getByRole("button", { name: "Depot Run" }));
  expect(screen.queryByRole("textbox", { name: "Path name" })).toBeNull();
  act(() => useEditorStore.getState().setPathName("Discarded name"));
  expect(useEditorStore.getState().pathName).toBe("Depot Run");
  expect(codeValue(code)).toBe(invalid);
});

test("an unreachable crossing target clears the previous preview and stops playback", async () => {
  activatePack();
  const targetPlanner = makePlanner();
  renderScreen(targetPlanner);
  await waitFor(() => expect(useEditorStore.getState().plan?.duration).toBe(2));
  targetPlanner.planRouted.mockRejectedValue(new Error("required point is blocked"));
  act(() => {
    useEditorStore.getState().setPlaying(true);
    useEditorStore.getState().updateWaypoint(1, { crossings: [{ terrainId: "bumpLeft", allowanceM: 0, target: { xM: 4.5, yM: 5.5 } }] });
  });
  await waitFor(() => expect(screen.getByTestId("plan-status")).toHaveAttribute("data-state", "blocked"));
  expect(screen.getByTestId("plan-status")).toHaveTextContent("required point is blocked");
  expect(useEditorStore.getState().plan).toBeNull();
  expect(useEditorStore.getState().planStamp).toBeNull();
  expect(useEditorStore.getState().playing).toBe(false);
  expect(targetPlanner.planPreview).not.toHaveBeenCalled();
});

test("sits on the shared layout: the field with its tools and timeline, and the panel with the waypoints", () => {
  renderScreen();
  expect(screen.getByTestId("editor-header")).toBeInTheDocument();
  const waypoints = screen.getByTestId("path-waypoints");
  expect(within(waypoints).getByRole("listbox", { name: "Waypoints" })).toBeInTheDocument();
  expect(within(waypoints).getByTestId("wp-row-0")).toHaveTextContent("Start");
  expect(within(waypoints).getByTestId("wp-row-1")).toHaveTextContent("Waypoint 1");
  expect(within(screen.getByTestId("editor-canvas")).getByTestId("field-canvas")).toBeInTheDocument();
  expect(within(screen.getByTestId("editor-canvas")).getByRole("toolbar", { name: "Path tools" })).toBeInTheDocument();
  // the accent fill follows data-tool, which the active tool carries.
  expect(tools().getByRole("button", { pressed: true })).toHaveAttribute("data-tool", "select");
  expect(screen.getByTestId("editor-footer")).toBeInTheDocument();
  expect(within(screen.getByRole("tablist", { name: "Panel" })).getAllByRole("tab").map((tab) => tab.textContent)).toEqual(["Properties", "Code"]);
  expect(screen.queryByText("Edit layout")).toBeNull();
  expect(screen.queryByRole("tab", { name: /build|behavior|export/i })).toBeNull();
  expect(screen.queryByText(/^Steps/)).toBeNull();
  // A leg carries no source readout and no typed-call input.
  expect(screen.queryByTestId("leg-code")).toBeNull();
  expect(screen.queryByLabelText("add a call to this leg")).toBeNull();
});

test("the path's settings show with nothing selected, and the panel follows waypoint selection", () => {
  renderScreen();
  expect(screen.getByTestId("path-settings")).toBeVisible();
  expect(screen.getByTestId("planner-limits")).toBeInTheDocument();
  expect(panel().getByText("Path", { selector: ".path-panel__kind" })).toBeInTheDocument();
  fireEvent.click(screen.getByTestId("wp-row-1"));
  expect(useEditorStore.getState().selected).toBe(1);
  expect(panel().getByRole("heading", { name: "Waypoint 1" })).toBeInTheDocument();
  expect(screen.getByTestId("wp-position")).toBeInTheDocument();
  expect(screen.getByTestId("wp-getting-here")).toBeInTheDocument();
  expect(screen.queryByTestId("planner-limits")).toBeNull();
  expect(screen.queryByTestId("path-settings")).toBeNull();
  fireEvent.click(panel().getByRole("button", { name: "Deselect" }));
  expect(useEditorStore.getState().selected).toBeNull();
  expect(screen.getByTestId("path-settings")).toBeVisible();
  expect(screen.getByTestId("planner-limits")).toBeInTheDocument();
});

test("an extension placed with its tool opens in the panel, edits with undo, and goes back to its waypoint", () => {
  renderScreen();
  act(() => useEditorStore.getState().selectItem({ kind: "extension", waypointId: useEditorStore.getState().waypoints[1].id! }));
  act(() => useEditorStore.getState().updateWaypoint(1, { extensionMode: "custom", extension: { frontM: 0, backM: 0, leftM: 0, rightM: 0 } }));
  const editor = screen.getByTestId("item-extension");
  expect(panel().getByText("Extension", { selector: ".path-panel__kind" })).toBeInTheDocument();
  const front = within(editor).getByLabelText("Front extension");
  fireEvent.change(front, { target: { value: "0.1" } });
  fireEvent.blur(front);
  expect(useEditorStore.getState().waypoints[1].extension?.frontM).toBe(0.1);
  fireEvent.keyDown(front, { key: "z", ctrlKey: true });
  key("z", { ctrlKey: true });
  expect(useEditorStore.getState().waypoints[1].extension?.frontM).toBe(0);
  key("Escape");
  expect(screen.queryByTestId("item-extension")).toBeNull();
  fireEvent.click(screen.getByTestId("wp-row-1"));
  expect(screen.getByTestId("wp-getting-here")).toBeVisible();
});

test("the Avoid tool places a zone at a click and opens its editor", () => {
  renderScreen();
  fireEvent.click(tools().getByRole("button", { name: "Avoid zone" }));
  expect(useEditorStore.getState().tool).toBe("avoid");
  act(() => { useEditorStore.getState().setTool("select"); });
  act(() => { placeItemAt("avoid", 5, 4, null); });
  expect(useEditorStore.getState().avoidZones).toEqual([{ kind: "rect", minX: 4, minY: 3, maxX: 6, maxY: 5 }]);
  expect(within(screen.getByTestId("item-avoid")).getByLabelText("avoid 0 minX")).toBeVisible();
});

test("Enter on the focused field places the Avoid tool's zone at the middle of the view", () => {
  renderScreen();
  fireEvent.click(tools().getByRole("button", { name: "Avoid zone" }));
  const canvas = screen.getByTestId("field-canvas");
  canvas.focus();
  fireEvent.keyDown(canvas, { key: "Enter" });
  expect(useEditorStore.getState().avoidZones).toHaveLength(1);
  expect(useEditorStore.getState().tool).toBe("select");
  expect(within(screen.getByTestId("item-avoid")).getByLabelText("avoid 0 minX")).toBeVisible();
});

test("changing the open path clears the previous path's selected item", () => {
  renderScreen();
  act(() => useEditorStore.getState().addZone());
  expect(screen.getByTestId("item-zone")).toBeVisible();
  act(() => {
    useProjectStore.setState({ paths: { p1: project, p2: { ...project, id: "p2", name: "Another path" } } });
    useEditorStore.getState().setScreen({ view: "path", id: "p2" });
  });
  expect(useEditorStore.getState().pathId).toBe("p2");
  expect(screen.queryByTestId("item-zone")).toBeNull();
  expect(screen.getByTestId("path-settings")).toBeVisible();
});

test("path limits and reset odometry edit with nothing selected and retain undo", () => {
  renderScreen();
  const limits = screen.getByTestId("planner-limits");
  const head = limits.querySelector<HTMLButtonElement>(":scope > button")!;
  if (head.getAttribute("aria-expanded") === "false") fireEvent.click(head);
  const input = within(limits).getByLabelText("max velocity");
  fireEvent.change(input, { target: { value: "2.5" } });
  fireEvent.blur(input);
  expect(useEditorStore.getState().maxV).toBe(2.5);
  fireEvent.click(screen.getByLabelText("path reset odometry"));
  expect(useEditorStore.getState().resetOdometry).toBe(false);
  key("z", { ctrlKey: true });
  expect(screen.getByLabelText("path reset odometry")).toBeChecked();
  expect(useEditorStore.getState().maxV).toBe(2.5);
  key("z", { ctrlKey: true });
  expect(input).toHaveValue("4.5");
  // a waypoint's panel holds none of the path's settings.
  fireEvent.click(screen.getByTestId("wp-row-0"));
  expect(screen.queryByLabelText("path reset odometry")).toBeNull();
  expect(screen.queryByLabelText("max velocity")).toBeNull();
});

test("the Path section holds Alliance, Reset odometry, Speed and Curve, and Default limits sits under it", () => {
  renderScreen();
  const settings = within(screen.getByTestId("path-settings"));
  expect(settings.getByText("Alliance")).toBeVisible();
  const group = settings.getByRole("radiogroup", { name: "Alliance" });
  expect(within(group).getAllByRole("radio").map((radio) => radio.textContent)).toEqual(["Blue", "Red", "Neutral"]);
  const reset = settings.getByLabelText("path reset odometry");
  expect(settings.getByRole("combobox", { name: "path speed" })).toBeInTheDocument();
  expect(settings.getByRole("radiogroup", { name: "path curve" })).toBeInTheDocument();
  const limits = screen.getByTestId("planner-limits");
  expect(screen.getByTestId("path-settings").nextElementSibling).toBe(limits);
  const head = limits.querySelector<HTMLButtonElement>(":scope > button")!;
  expect(head).toHaveTextContent("Default limits");
  if (head.getAttribute("aria-expanded") === "false") fireEvent.click(head);
  // each label is spelled out, and the unit shows once, after the box.
  for (const [aria, label, unit] of [["max velocity", "Velocity", "m/s"], ["max acceleration", "Acceleration", "m/s²"], ["max centripetal", "Centripetal", "m/s²"]]) {
    const row = within(limits).getByLabelText(aria).closest(".right-panel__row")!;
    expect(row.textContent).toBe(`${label}${unit}`);
    expect(row.closest(".limit-rows")).not.toBeNull();
  }
  for (const [label, origin] of [["Red", "red"], ["Neutral", "neutral"], ["Blue", "blue"]]) {
    fireEvent.click(within(group).getByRole("radio", { name: label }));
    expect(useProjectStore.getState().paths.p1.origin).toBe(origin);
    expect(reset).toBeChecked();
  }
  fireEvent.click(reset);
  expect(useProjectStore.getState().paths.p1.origin).toBe("blue");
  expect(reset).not.toBeChecked();
});

test("selecting a speed zone from the field shows its editor on Properties, even from the Code tab", () => {
  renderScreen();
  act(() => useEditorStore.getState().addZone());
  const zone = useEditorStore.getState().constraintZones[0];
  act(() => useEditorStore.getState().selectZone(null));
  fireEvent.click(codeTab());
  expect(screen.getByLabelText("path code")).toBeVisible();
  act(() => useEditorStore.getState().selectZone(zone.id));
  expect(propertiesTab()).toHaveAttribute("aria-selected", "true");
  expect(within(screen.getByTestId("item-zone")).getByLabelText("zone name")).toBeVisible();
  // a waypoint's selection replaces it.
  fireEvent.click(screen.getByTestId("leg-bar-1"));
  expect(screen.queryByTestId("item-zone")).toBeNull();
  expect(screen.getByTestId("wp-getting-here")).toBeVisible();
});

test("selecting a speed zone preserves a pending or invalid code draft", async () => {
  renderScreen();
  act(() => useEditorStore.getState().addZone());
  const zone = useEditorStore.getState().constraintZones[0];
  act(() => useEditorStore.getState().selectZone(null));
  fireEvent.click(codeTab());
  const code = screen.getByLabelText("path code") as HTMLElement;
  const draft = codeValue(code) + "\n.invalidCall(";
  changeCode(code, draft);
  expect(useEditorStore.getState().codeBlocked).toBe(true);
  act(() => useEditorStore.getState().selectZone(zone.id));
  expect(code).toBeVisible();
  expect(codeValue(code)).toBe(draft);
  await waitFor(() => expect(within(screen.getByTestId("code-view")).getByRole("alert")).toHaveTextContent("Unexpected `.` here."));
  act(() => useEditorStore.getState().selectZone(null));
  act(() => useEditorStore.getState().selectZone(zone.id));
  expect(code).toBeVisible();
  expect(codeValue(code)).toBe(draft);
});

test("selecting a command marker opens its editor in the panel, and its leg can be changed", () => {
  renderScreen();
  act(() => useEditorStore.getState().addEvent(1));
  const marker = useEditorStore.getState().waypoints[1].events![0];
  act(() => useEditorStore.getState().selectHook({ index: 1, eventId: marker.id }));
  const editor = screen.getByTestId("item-command");
  expect(within(editor).getByLabelText("command name")).toBeVisible();
  expect(within(editor).getByRole("combobox", { name: "command waypoint" })).toBeInTheDocument();
  fireEvent.click(panel().getByRole("button", { name: "Deselect" }));
  expect(screen.queryByTestId("item-command")).toBeNull();
  fireEvent.click(screen.getByTestId("wp-row-1"));
  expect(screen.getByTestId("wp-getting-here")).toBeVisible();
});

test("document settings edit the planner limits and refuse a limit no plan can be made from", () => {
  renderScreen();
  const head = screen.getByTestId("planner-limits").querySelector<HTMLButtonElement>(":scope > button")!;
  if (head.getAttribute("aria-expanded") === "false") fireEvent.click(head);
  const input = screen.getByLabelText("max velocity") as HTMLInputElement;
  fireEvent.change(input, { target: { value: "0" } });
  fireEvent.blur(input);
  expect(useEditorStore.getState().maxV).toBe(4.5);
  expect(input.value).toBe("4.5");
  fireEvent.change(input, { target: { value: "2" } });
  fireEvent.blur(input);
  expect(useEditorStore.getState().maxV).toBe(2);
  const reset = screen.getByRole("button", { name: "Use robot defaults" });
  expect(reset).toBeEnabled();
  fireEvent.click(reset);
  expect(useEditorStore.getState().robotLimits).toBe(true);
  expect(reset).toBeDisabled();
  key("z", { ctrlKey: true });
  expect(useEditorStore.getState().robotLimits).toBe(false);
  expect(input).toHaveValue("2");
  expect(reset).toBeEnabled();
});

test("Alliance writes the path's origin on the project", () => {
  renderScreen();
  fireEvent.click(within(screen.getByRole("radiogroup", { name: "Alliance" })).getByRole("radio", { name: "Red" }));
  expect(useProjectStore.getState().paths.p1.origin).toBe("red");
});

test("position rotation edits the leg's fixed heading", () => {
  renderScreen();
  fireEvent.click(screen.getByTestId("wp-row-1"));
  fireEvent.click(within(screen.getByRole("radiogroup", { name: "heading mode" })).getByRole("radio", { name: "Angle" }));
  fireEvent.change(screen.getByLabelText("heading angle"), { target: { value: "90" } });
  fireEvent.blur(screen.getByLabelText("heading angle"));
  expect((useEditorStore.getState().waypoints[1].heading as { fixedRad: number }).fixedRad).toBeCloseTo(Math.PI / 2, 3);
});

test("a start point without a fixed heading raises the soft issue; fixing it clears the Code tab's count", () => {
  renderScreen();
  // loadProject fixes the start heading; a reorder or deletion can leave a Hold at index 0.
  expect(codeTab()).toHaveAccessibleName("Code");
  act(() => { useEditorStore.setState({ waypoints: [{ id: "a", x: 2, y: 2, heading: "any" }, { id: "b", x: 8, y: 6, heading: "any" }] }); });
  expect(codeTab()).toHaveAccessibleName("Code 1 to fix");
  fireEvent.click(screen.getByTestId("wp-row-0"));
  expect(screen.getByText("Set a fixed start heading so autos can use this path.")).toBeInTheDocument();
  fireEvent.click(screen.getByRole("button", { name: "Use zero rotation" }));
  expect(useEditorStore.getState().waypoints[0].heading).toEqual({ fixedRad: 0 });
  expect(codeTab()).toHaveAccessibleName("Code");
});

test("the Code tab lists the path's problems and renders the generated code; Properties comes back", () => {
  renderScreen();
  act(() => { useEditorStore.setState({ waypoints: [{ id: "a", x: 2, y: 2, heading: "any" }, { id: "b", x: 8, y: 6, heading: "any" }] }); });
  expect(screen.queryByTestId("code-view")).toBeNull();
  fireEvent.click(codeTab());
  expect(screen.getByTestId("code-view")).toBeInTheDocument();
  expect(within(screen.getByTestId("path-problems")).getByText("Set a fixed start heading so autos can use this path.")).toBeInTheDocument();
  expect(screen.queryByTestId("wp-row-0")).not.toBeVisible();
  fireEvent.click(propertiesTab());
  expect(screen.getByTestId("wp-row-0")).toBeVisible();
  fireEvent.click(codeTab());
  expect(screen.getByTestId("code-view")).toBeVisible();
});

test("a leg bar in the footer selects its leg", () => {
  renderScreen();
  const bar = screen.getByTestId("leg-bar-1");
  expect(bar).toHaveAttribute("aria-selected", "false");
  fireEvent.click(bar);
  expect(useEditorStore.getState().selected).toBe(1);
  expect(screen.getByTestId("leg-bar-1")).toHaveAttribute("aria-selected", "true");
});

test("the plan status lives over the field", async () => {
  const p = makePlanner();
  renderScreen(p);
  await waitFor(() => expect(p.planRouted).toHaveBeenCalled());
  const status = await screen.findByTestId("plan-status");
  expect(screen.getByTestId("editor-canvas")).toContainElement(status);
});

test("Save flushes waypoints to the project store", () => {
  renderScreen();
  act(() => { useEditorStore.getState().moveWaypoint(0, 3, 3); });
  save();
  expect(useProjectStore.getState().paths.p1.waypoints[0]).toMatchObject({ x: 3, y: 3 });
  expect(useEditorStore.getState().dirty).toBe(false);
});

test("autosave flushes after the debounce", async () => {
  vi.useFakeTimers();
  renderScreen();
  act(() => { useEditorStore.getState().moveWaypoint(1, 9, 9); });
  await act(async () => { vi.advanceTimersByTime(700); });
  expect(useProjectStore.getState().paths.p1.waypoints[1]).toMatchObject({ x: 9, y: 9 });
});

test("leaving for another screen flushes the path first, with no Back button", () => {
  renderScreen();
  expect(screen.queryByLabelText("back")).toBeNull();
  act(() => { useEditorStore.getState().moveWaypoint(0, 4, 4); });
  act(() => { navigate({ view: "home" }); });
  expect(useProjectStore.getState().paths.p1.waypoints[0]).toMatchObject({ x: 4, y: 4 });
  expect(useEditorStore.getState().screen).toEqual({ view: "home" });
});

test("a dirty draft does not overwrite a path changed by another tab", () => {
  renderScreen();
  const stop = followOtherTabs();
  try {
    act(() => useEditorStore.getState().moveWaypoint(0, 4, 4));
    const remote = { ...useProjectStore.getState().paths.p1, name: "Saved in second tab" };
    const key = "tempo.paths.v2", newValue = JSON.stringify({ p1: remote });
    act(() => {
      localStorage.setItem(key, newValue);
      window.dispatchEvent(new StorageEvent("storage", { storageArea: localStorage, key, newValue }));
    });
    expect(useEditorStore.getState().waypoints[0]).toMatchObject({ x: 4, y: 4 });
    act(() => { expect(navigate({ view: "home" })).toBe(false); });
    expect(localStorage.getItem(key)).toBe(newValue);
    fireEvent.click(screen.getByRole("button", { name: "Path changed in another tab" }));
    fireEvent.click(screen.getByRole("button", { name: "Load saved path" }));
    expect(useEditorStore.getState().dirty).toBe(false);
    expect(useEditorStore.getState().waypoints[0]).toMatchObject({ x: 2, y: 2 });
    expect(useEditorStore.getState().pathName).toBe(remote.name);
  } finally { stop(); }
});

test("Delete removes the selected waypoint; with nothing selected it does nothing", () => {
  renderScreen();
  key("Delete");
  expect(useEditorStore.getState().waypoints).toHaveLength(2);
  act(() => { useEditorStore.getState().select(1); });
  key("Delete");
  expect(useEditorStore.getState().waypoints).toHaveLength(1);
});

test("dropdown keys do not edit, delete, or deselect a waypoint", () => {
  renderScreen();
  act(() => { useEditorStore.getState().select(1); });
  const trigger = screen.getByRole("combobox", { name: "waypoint limits source" });
  const before = structuredClone(useEditorStore.getState().waypoints);
  fireEvent.click(trigger);
  fireEvent.keyDown(trigger, { key: "ArrowDown" });
  fireEvent.keyDown(trigger, { key: "Escape" });
  for (const key of ["Delete", "Backspace", "Escape"]) fireEvent.keyDown(trigger, { key });
  for (const key of ["z", "y", "c", "v"]) fireEvent.keyDown(trigger, { key, ctrlKey: true });
  expect(useEditorStore.getState().waypoints).toEqual(before);
  expect(useEditorStore.getState().selected).toBe(1);
  expect(screen.queryByRole("listbox", { name: "waypoint limits source" })).toBeNull();
});

test("undo and redo work from a closed dropdown, but not from an open one or while typing", () => {
  renderScreen();
  act(() => { useEditorStore.getState().select(1); });
  act(() => useEditorStore.getState().moveWaypoint(1, 7, 5));
  const press = (target: Element, key: string, init: KeyboardEventInit = {}) => {
    const event = new KeyboardEvent("keydown", { key, bubbles: true, cancelable: true, ...init });
    fireEvent(target, event);
    return event;
  };
  const at = () => useEditorStore.getState().waypoints[1];
  const trigger = screen.getByRole("combobox", { name: "waypoint limits source" });
  expect(press(trigger, "z", { ctrlKey: true }).defaultPrevented).toBe(true);
  expect(at()).toMatchObject({ x: 8, y: 6 });
  expect(press(trigger, "y", { ctrlKey: true }).defaultPrevented).toBe(true);
  expect(at()).toMatchObject({ x: 7, y: 5 });
  expect(press(trigger, "z", { metaKey: true }).defaultPrevented).toBe(true);
  expect(press(trigger, "z", { metaKey: true, shiftKey: true }).defaultPrevented).toBe(true);
  expect(at()).toMatchObject({ x: 7, y: 5 });

  fireEvent.click(trigger);
  expect(trigger).toHaveAttribute("aria-expanded", "true");
  expect(press(trigger, "z", { ctrlKey: true }).defaultPrevented).toBe(false);
  expect(at()).toMatchObject({ x: 7, y: 5 });
  fireEvent.keyDown(trigger, { key: "Escape" });

  const x = screen.getByLabelText("waypoint x");
  for (const key of ["z", "y"]) expect(press(x, key, { ctrlKey: true }).defaultPrevented).toBe(false);
  for (const key of ["ArrowLeft", "ArrowUp"]) expect(press(x, key).defaultPrevented).toBe(false);
  expect(at()).toMatchObject({ x: 7, y: 5 });
  expect(useEditorStore.getState().selected).toBe(1);
});

test("Delete removes a selected speed zone; Escape clears every selection", () => {
  renderScreen();
  act(() => { useEditorStore.getState().addZone(); });
  const zoneId = useEditorStore.getState().constraintZones[0].id;
  expect(useEditorStore.getState().selectedZone).toBe(zoneId);
  key("Escape");
  expect(useEditorStore.getState().selectedZone).toBeNull();
  act(() => { useEditorStore.getState().selectZone(zoneId); });
  key("Delete");
  expect(useEditorStore.getState().constraintZones).toHaveLength(0);
});

test("preview is the routed plan against the active pack, with no fallback notice", async () => {
  activatePack();
  const p = makePlanner();
  renderScreen(p);
  await waitFor(() => expect(p.planRouted).toHaveBeenCalled());
  await waitFor(() => expect(useEditorStore.getState().plan?.duration).toBe(2));
  expect(p.loadPack).toHaveBeenCalledTimes(1);
  // the routed request carries the editor's intent: start pose + ordered targets.
  const req = p.planRouted.mock.calls[0][0];
  expect(req.start).toMatchObject({ x: 2, y: 2 });
  expect(req.targets).toEqual([{ x: 8, y: 6, free_heading: true }]);
  expect(screen.queryByTestId("plan-status")).toBeNull();
});

test("a pack load failure blocks the preview without drawing unchecked geometry", async () => {
  activatePack();
  const p = makePlanner();
  p.loadPack.mockRejectedValue(new Error("bad pack"));
  renderScreen(p);
  await screen.findByText("Unable to plan route");
  expect(screen.getByTestId("plan-status")).toHaveTextContent("bad pack");
  expect(p.planRouted).not.toHaveBeenCalled();
  expect(p.planPreview).not.toHaveBeenCalled();
  expect(useEditorStore.getState().plan).toBeNull();
});

test("with no active pack the preview still renders, on an empty field, with the notice", async () => {
  const p = makePlanner();
  renderScreen(p);
  // a swerve robot always turns under limits, which only the routed planner plans
  await waitFor(() => expect(p.planRouted).toHaveBeenCalled());
  await screen.findByText("No game pack selected");
  expect(p.loadPack).toHaveBeenCalledTimes(1);
  expect(p.loadPack.mock.calls[0][0]).toContain('name = "Preview"');
  expect(p.planPreview).not.toHaveBeenCalled();
});

test("changing the alliance replans, because the router sees a different field", async () => {
  const p = makePlanner();
  renderScreen(p);
  await waitFor(() => expect(p.planRouted).toHaveBeenCalled());
  const before = p.planRouted.mock.calls.length;
  fireEvent.click(within(screen.getByRole("radiogroup", { name: "Alliance" })).getByRole("radio", { name: "Red" }));
  await waitFor(() => expect(p.planRouted.mock.calls.length).toBeGreaterThan(before));
});

test("editing named extensions or command effects replans with the new footprint", async () => {
  activatePack();
  const extension = { frontM: 0.2, backM: 0, leftM: 0, rightM: 0 };
  useRobotStore.setState((state) => ({ config: { ...state.config,
    extensions: [{ id: "intake", name: "Intake", extension }],
  } }));
  useBindingsStore.setState({ bindings: { version: 1, sensors: [], commands: [{
    id: "deploy", label: "Deploy", driveOwnership: "none", codeRefs: { java: "deploy", python: "deploy", cpp: "deploy" },
    effect: { kind: "set", target: { ref: "intake" } },
  }] } });
  useProjectStore.getState().updatePath(project.id, { waypoints: [
    project.waypoints[0], { ...project.waypoints[1], events: [{ id: "deploy-event", name: "Deploy", phase: "before" }] },
  ] });
  const p = makePlanner();
  renderScreen(p);
  await waitFor(() => expect(p.planRouted.mock.lastCall?.[0].footprint?.extension?.front_m).toBe(0.2));
  act(() => useRobotStore.setState((state) => ({ config: { ...state.config,
    extensions: [{ id: "intake", name: "Intake", extension: { ...extension, frontM: 0.8 } }],
  } })));
  await waitFor(() => expect(p.planRouted.mock.lastCall?.[0].footprint?.extension?.front_m).toBe(0.8));
  act(() => useBindingsStore.setState((state) => ({ bindings: { ...state.bindings, commands: state.bindings.commands.map((command) => ({
    ...command, effect: { kind: "set", target: { inline: { ...extension, frontM: 1.1 } } },
  })) } })));
  await waitFor(() => expect(p.planRouted.mock.lastCall?.[0].footprint?.extension?.front_m).toBe(1.1));
  await waitFor(() => expect(screen.queryByTestId("plan-status")).toBeNull());
  expect(p.loadPack).toHaveBeenCalledTimes(1);
});

test("a pending plan is an update, not an out-of-date error", async () => {
  activatePack();
  const p = makePlanner();
  p.planRouted.mockReturnValue(new Promise(() => {}));
  renderScreen(p);
  await waitFor(() => expect(p.planRouted).toHaveBeenCalled());
  expect(screen.getByTestId("plan-status")).toHaveTextContent("Updating preview");
  expect(within(screen.getByTestId("plan-status")).queryByRole("button")).toBeNull();
});

test("Try again reloads a failed pack and clears the blocking error after success", async () => {
  activatePack();
  const p = makePlanner();
  p.loadPack.mockRejectedValueOnce(new Error("temporary pack failure"));
  renderScreen(p);
  await screen.findByText("Unable to plan route");
  fireEvent.click(screen.getByRole("button", { name: "Try again" }));
  await waitFor(() => expect(useEditorStore.getState().plan?.duration).toBe(2));
  await waitFor(() => expect(screen.queryByTestId("plan-status")).toBeNull());
  expect(p.loadPack).toHaveBeenCalledTimes(2);
});

test("a routing failure clears the old route and stops playback without a fallback", async () => {
  activatePack();
  const p = makePlanner();
  renderScreen(p);
  await waitFor(() => expect(useEditorStore.getState().plan?.duration).toBe(2));
  p.planRouted.mockRejectedValue(new Error("routing unavailable"));
  act(() => { useEditorStore.getState().moveWaypoint(1, 9, 6); useEditorStore.getState().setPlaying(true); });
  await screen.findByText("Unable to plan route");
  expect(screen.getByTestId("plan-status")).toHaveTextContent("Unable to plan routerouting unavailableTry again");
  expect(p.planPreview).not.toHaveBeenCalled();
  expect(useEditorStore.getState().plan).toBeNull();
  expect(useEditorStore.getState().playing).toBe(false);
});

test("choosing a game pack saves the current path before leaving", async () => {
  renderScreen(makePlanner());
  await screen.findByText("No game pack selected");
  act(() => useEditorStore.getState().moveWaypoint(1, 9, 6));
  await screen.findByText("No game pack selected");
  fireEvent.click(screen.getByRole("button", { name: "Choose game pack" }));
  expect(useProjectStore.getState().paths.p1.waypoints[1].x).toBe(9);
  expect(useEditorStore.getState().screen).toEqual({ view: "packs" });
});

test("removing the last leg clears notices for a preview that no longer exists", async () => {
  renderScreen(makePlanner());
  await screen.findByText("No game pack selected");
  act(() => useEditorStore.getState().deleteWaypoint(1));
  await waitFor(() => expect(screen.queryByTestId("plan-status")).toBeNull());
  expect(useEditorStore.getState().plan).toBeNull();
});

describe("undo and redo while the code does not parse", () => {
  const history = () => {
    const { past, future } = useEditorStore.getState();
    return { past: past.length, future: future.length };
  };
  const snapshot = () => {
    const { pathName, waypoints } = useEditorStore.getState();
    return { pathName, waypoints };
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
  // a path renamed twice with one rename undone, so both Undo and Redo have a
  // step, then a Code view draft that does not parse.
  const openBrokenDraft = async () => {
    useSettingsStore.setState({ defaultLang: "java" });
    renderScreen();
    act(() => {
      const store = useEditorStore.getState();
      store.setPathName("Held once");
      store.setPathName("Held twice");
      store.undo();
      store.select(1);
    });
    const undo = tools().getByRole("button", { name: "undo" }), redo = tools().getByRole("button", { name: "redo" });
    expect(undo).toBeEnabled();
    expect(redo).toBeEnabled();
    fireEvent.click(codeTab());
    const code = screen.getByLabelText("path code") as HTMLElement;
    const valid = codeValue(code);
    expect(valid).toContain("Composer heldOnce = Composer");
    const broken = `${valid}\n.invalidCall(`;
    changeCode(code, broken);
    await waitFor(() => expect(within(screen.getByTestId("code-view")).getByRole("alert")).toHaveTextContent("Unexpected `.` here."));
    return { code, valid, broken, undo, redo, before: snapshot(), recorded: history() };
  };

  test("Undo and Redo are disabled, with the reason as their title and description", async () => {
    const { undo, redo } = await openBrokenDraft();
    expect(undo).toBeDisabled();
    expect(undo).toHaveAttribute("title", "Fix the code before undoing");
    expect(undo).toHaveAccessibleDescription("Fix the code before undoing");
    expect(redo).toBeDisabled();
    expect(redo).toHaveAttribute("title", "Fix the code before redoing");
    expect(redo).toHaveAccessibleDescription("Fix the code before redoing");
  });

  test("the undo and redo keys outside the code leave the draft and the path alone", async () => {
    const { code, broken, before, recorded } = await openBrokenDraft();
    const targets = [
      panel().getByRole("button", { name: "Deselect", hidden: true }),
      propertiesTab(),
      codeTab(),
      screen.getByTestId("editor-canvas"),
      document.body,
    ];
    for (const target of targets) {
      for (const shortcut of SHORTCUTS) {
        expect(press(target, shortcut).defaultPrevented).toBe(true);
        expect(codeValue(code)).toBe(broken);
        expect(snapshot()).toEqual(before);
        expect(history()).toEqual(recorded);
      }
    }
    expect(within(screen.getByTestId("code-view")).getByRole("alert")).toHaveTextContent("Unexpected `.` here.");
  });

  test("Ctrl+Z in the code is left to the text editor, and undo comes back once the draft parses", async () => {
    const { code, valid, undo, redo, before, recorded } = await openBrokenDraft();
    // Text undo restores the source before the document parser runs.
    expect(press(code, { key: "z", ctrlKey: true }).defaultPrevented).toBe(true);
    expect(codeValue(code)).toBe(valid);
    expect(snapshot()).toEqual(before);
    expect(history()).toEqual(recorded);
    expect(undo).toBeDisabled();
    await waitFor(() => expect(undo).toBeEnabled());
    expect(undo).toHaveAttribute("title", "Undo (Ctrl+Z)");
    expect(undo).toHaveAccessibleDescription("Undo (Ctrl+Z)");
    expect(redo).toHaveAttribute("title", "Redo (Ctrl+Y)");
    expect(redo).toHaveAccessibleDescription("Redo (Ctrl+Y)");
    // the parse is one undo step; the next undoes the rename, and the code follows.
    const radio = propertiesTab();
    press(radio, { key: "z", ctrlKey: true });
    press(radio, { key: "z", ctrlKey: true });
    expect(useEditorStore.getState().pathName).toBe("Depot Run");
    expect(codeValue(code)).toContain("Composer depotRun = Composer");
  });
});

describe("edits while the code does not parse", () => {
  const HOLD = "Fix the code before editing";
  const path = () => {
    const { waypoints, pathName, rotTargets, constraintZones } = useEditorStore.getState();
    return { waypoints, pathName, rotTargets, constraintZones };
  };
  const pressOn = (target: Element, init: KeyboardEventInit) =>
    act(() => { target.dispatchEvent(new KeyboardEvent("keydown", { bubbles: true, cancelable: true, ...init })); });
  // waypoint 1 selected after `setup`, then a Code view draft that does not parse.
  const openBrokenDraft = async (setup = () => {}) => {
    useSettingsStore.setState({ defaultLang: "java" });
    renderScreen();
    act(() => { setup(); useEditorStore.getState().select(1); });
    fireEvent.click(codeTab());
    const code = screen.getByLabelText("path code") as HTMLElement;
    const valid = codeValue(code);
    const broken = `${valid}\n.invalidCall(`;
    changeCode(code, broken);
    await waitFor(() => expect(within(screen.getByTestId("code-view")).getByRole("alert")).toHaveTextContent("Unexpected `.` here."));
    return { code, valid, broken, before: path() };
  };
  const fix = async (code: HTMLElement, valid: string) => {
    changeCode(code, valid);
    await waitFor(() => expect(useEditorStore.getState().codeBlocked).toBe(false));
  };

  test("the waypoint inspector is disabled with the reason, and its fields change nothing", async () => {
    const { code, valid, broken, before } = await openBrokenDraft();
    fireEvent.click(propertiesTab());
    const settings = panel().getByRole("group", { name: "Waypoint 1" });
    expect(settings).toBeDisabled();
    expect(settings).toHaveAttribute("title", HOLD);
    expect(settings).toHaveAccessibleDescription(HOLD);
    const x = within(settings).getByLabelText("waypoint x");
    expect(x).toBeDisabled();
    fireEvent.change(x, { target: { value: "3" } });
    fireEvent.blur(x);
    fireEvent.click(panel().getByRole("button", { name: "Mirror waypoint left/right" }));
    expect(path()).toEqual(before);
    expect(codeValue(code)).toBe(broken);
    await fix(code, valid);
    expect(settings).toBeEnabled();
    expect(settings).not.toHaveAttribute("title");
    expect(settings).not.toHaveAttribute("aria-describedby");
    fireEvent.change(x, { target: { value: "3" } });
    fireEvent.blur(x);
    expect(useEditorStore.getState().waypoints[1].x).toBeCloseTo(3);
  });

  test("the field shows why it takes no edits, and drops the note once the code parses", async () => {
    const { code, valid } = await openBrokenDraft();
    const note = within(screen.getByTestId("path-canvas")).getByTestId("code-blocked");
    expect(note).toHaveAttribute("role", "status");
    expect(note).toHaveTextContent("Fix the code before editing on the field");
    // the field under the note still takes the pointer, to select, pan and zoom.
    expect(note).toHaveStyle({ pointerEvents: "none" });
    await fix(code, valid);
    expect(within(screen.getByTestId("path-canvas")).queryByTestId("code-blocked")).toBeNull();
  });

  test("arrow keys, Delete and paste change nothing; copy and Escape still act", async () => {
    const { code, valid, broken, before } = await openBrokenDraft();
    const canvas = screen.getByTestId("field-canvas");
    pressOn(canvas, { key: "c", ctrlKey: true });
    expect(useEditorStore.getState().clipboard).toHaveLength(1);
    for (const init of [{ key: "ArrowRight" }, { key: "ArrowUp", shiftKey: true }, { key: "Delete" }, { key: "Backspace" }, { key: "v", ctrlKey: true }]) {
      pressOn(canvas, init);
      expect(path()).toEqual(before);
      expect(useEditorStore.getState().selected).toBe(1);
      expect(codeValue(code)).toBe(broken);
    }
    pressOn(canvas, { key: "Escape" });
    expect(useEditorStore.getState().selected).toBeNull();
    await fix(code, valid);
    act(() => useEditorStore.getState().select(1));
    pressOn(canvas, { key: "ArrowRight" });
    expect(useEditorStore.getState().waypoints[1].x).toBeCloseTo(before.waypoints[1].x + 0.05);
  });

  test("Properties visibly retains an invalid draft and holds the path's edits until it is repaired", async () => {
    const { code, valid, broken } = await openBrokenDraft();
    act(() => useEditorStore.getState().select(null));
    const before = { ...path(), resetOdometry: useEditorStore.getState().resetOdometry };
    fireEvent.click(propertiesTab());
    expect(useEditorStore.getState().codeBlocked).toBe(true);
    expect(screen.getByTestId("code-draft-hold")).toBeVisible();
    expect(screen.getByTestId("code-draft-hold")).toHaveTextContent("Invalid code draft retained");
    expect(screen.getByTestId("code-draft-hold")).toHaveTextContent("before changing the path.");
    const list = screen.getByRole("group", { name: "The path editing" });
    expect(list).toBeDisabled();
    fireEvent.click(within(list).getByLabelText("path reset odometry"));
    expect({ ...path(), resetOdometry: useEditorStore.getState().resetOdometry }).toEqual(before);
    expect(codeValue(code)).toBe(broken);
    fireEvent.click(screen.getByRole("button", { name: "Edit code" }));
    expect(code).toBeVisible();
    await fix(code, valid);
    fireEvent.click(propertiesTab());
    expect(screen.queryByTestId("code-draft-hold")).toBeNull();
    expect(screen.getByRole("group", { name: "The path editing" })).toBeEnabled();
  });

  test("Undo, Redo, Mirror and rename change nothing", async () => {
    // one rename to undo and one to redo.
    const { code, broken } = await openBrokenDraft(() => {
      const store = useEditorStore.getState();
      store.setPathName("Held once");
      store.setPathName("Held twice");
      store.undo();
    });
    const before = path();
    const header = within(screen.getByTestId("editor-header"));
    fireEvent.doubleClick(header.getByRole("button", { name: "Held once" }));
    for (const button of [tools().getByRole("button", { name: "undo" }), tools().getByRole("button", { name: "redo" }),
      header.getByRole("button", { name: "Mirror left/right" })]) {
      expect(button).toBeDisabled();
      fireEvent.click(button);
      expect(path()).toEqual(before);
      expect(codeValue(code)).toBe(broken);
    }
    expect(header.queryByRole("textbox", { name: "Path name" })).toBeNull();
  });

  test("through the debounce before a parse, edits wait and nothing changes look", async () => {
    const { code, valid } = await openBrokenDraft();
    await fix(code, valid);
    const before = path();
    // typed, not yet parsed.
    changeCode(code, `${valid}\n`);
    expect(useEditorStore.getState().codeBlocked).toBe(true);
    pressOn(screen.getByTestId("field-canvas"), { key: "ArrowRight" });
    // the Code tab stays open, so the Properties fields are reached hidden.
    const settings = panel().getByRole("group", { name: "Waypoint 1", hidden: true });
    const x = within(settings).getByLabelText("waypoint x");
    fireEvent.change(x, { target: { value: "3" } });
    fireEvent.blur(x);
    expect(path()).toEqual(before);
    expect(settings).toBeEnabled();
    expect(settings).not.toHaveAttribute("title");
    expect(within(screen.getByTestId("path-canvas")).queryByTestId("code-blocked")).toBeNull();
    expect(tools().getByRole("button", { name: "undo" })).not.toHaveAttribute("aria-describedby");
    await waitFor(() => expect(useEditorStore.getState().codeBlocked).toBe(false));
  });
});

test("a newer edit aborts the preview still planning, which shows no error, and the newer plan is drawn", async () => {
  activatePack();
  const p = makePlanner();
  renderScreen(p);
  await waitFor(() => expect(useEditorStore.getState().plan?.duration).toBe(2));
  const signals: AbortSignal[] = [];
  p.planRouted.mockImplementation((_request: unknown, options?: { signal?: AbortSignal }) => {
    const signal = options?.signal;
    if (signal) signals.push(signal);
    if (signals.length > 1) return Promise.resolve({ samples: new Float64Array([0,2,2,0,0, 3,8,7,0,3]), stride: 5, count: 2, duration: 3 });
    return new Promise((_, reject) => signal?.addEventListener("abort", () => {
      const error = new Error("routed plan aborted");
      error.name = "AbortError";
      reject(error);
    }));
  });
  act(() => useEditorStore.getState().updateWaypoint(1, { x: 8, y: 6.5 }));
  await waitFor(() => expect(signals).toHaveLength(1));
  act(() => useEditorStore.getState().updateWaypoint(1, { x: 8, y: 7 }));
  await waitFor(() => expect(useEditorStore.getState().plan?.duration).toBe(3));
  expect(signals[0].aborted).toBe(true);
  expect(signals).toHaveLength(2);
  expect(screen.queryByTestId("plan-status")).toBeNull();
});

test("a waypoint's bias reaches the routed preview, and its collision warning shows for that waypoint alone", async () => {
  activatePack();
  const p = makePlanner();
  const warning = "Leg 1: the bias at this waypoint would collide, so the path routes around it without the bias.";
  p.planRouted.mockResolvedValue({ samples: new Float64Array([0, 2, 2, 0, 0, 2, 8, 6, 1, 0]),
    stride: 5, count: 2, duration: 2, warnings: [warning] });
  useProjectStore.setState({ paths: { p1: { ...project, waypoints: [project.waypoints[0],
    { ...project.waypoints[1], bias: { dirRad: Math.PI / 2, reachM: 0.5 } }, { x: 9, y: 5, heading: "any" }] } } });
  renderScreen(p);
  await waitFor(() => expect(useEditorStore.getState().plan?.warnings).toEqual([warning]));
  const targets = p.planRouted.mock.lastCall?.[0].targets as { bias?: [number, number] }[];
  // the stored direction keeps four places.
  expect(targets[0].bias![0]).toBeCloseTo(0, 5);
  expect(targets[0].bias![1]).toBeCloseTo(0.5, 10);
  expect(targets[1]).not.toHaveProperty("bias");
  fireEvent.click(screen.getByTestId("wp-row-1"));
  expect(screen.getByTestId("bias-warning")).toHaveTextContent("Waypoint 1: the bias at this waypoint would collide, so the path routes around it without the bias.");
  fireEvent.click(screen.getByTestId("leg-bar-2"));
  expect(screen.queryByTestId("bias-warning")).toBeNull();
});

test("the faint bias handles of a selected waypoint never reach the plan", async () => {
  activatePack();
  const p = makePlanner();
  p.planRouted.mockResolvedValue({ samples: new Float64Array([0, 2, 2, 0, 0, 2, 9, 5, 1, 0]), stride: 5, count: 2, duration: 2 });
  useProjectStore.setState({ paths: { p1: { ...project, waypoints: [...project.waypoints, { x: 9, y: 5, heading: "any" }] } } });
  renderScreen(p);
  await waitFor(() => expect(p.planRouted).toHaveBeenCalled());
  fireEvent.click(screen.getByTestId("wp-row-1"));
  const calls = p.planRouted.mock.calls.length;
  act(() => useEditorStore.getState().updateWaypoint(2, { x: 10 }));
  await waitFor(() => expect(p.planRouted.mock.calls.length).toBeGreaterThan(calls));
  expect(useEditorStore.getState().selected).toBe(1);
  const targets = p.planRouted.mock.lastCall?.[0].targets as { bias?: [number, number] }[];
  for (const target of targets) expect(target).not.toHaveProperty("bias");
});

