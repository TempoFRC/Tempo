// a changed chord reaches each screen that handles its command, and the old
// chord stops acting there.
import { useRef, useState } from "react";
import { beforeEach, describe, expect, it, vi } from "vitest";
import { act, fireEvent, render, screen, within } from "@testing-library/react";
import { parseChord } from "./chord";
import { useKeybindStore } from "./keybindStore";
import { PathScreen } from "../paths/PathScreen";
import { useEditorStore } from "../paths/pathEditorStore";
import { AutoBuilder } from "../autos/AutoBuilder";
import { useAutoEditorStore } from "../autos/autoEditorStore";
import { PosesScreen } from "../poses/PosesScreen";
import { usePoseStore } from "../poses/poseStore";
import { usePoseEditorStore } from "../poses/poseEditorStore";
import { useProjectStore, type PathProject } from "../../workspace/projectStore";
import { useSettingsStore } from "../settings/settingsStore";
import { useRobotStore, DEFAULT_ROBOT } from "../robot/robotStore";
import { useBindingsStore } from "../bindings/bindingsStore";
import { usePackStore } from "../packs/packStore";
import { PlannerContext } from "../../planner/plannerContext";
import type { PlannerService } from "../../planner/types";
import { CodeEditor } from "../../components/code/CodeEditor";
import { useFieldView, type FieldView } from "../../canvas/view/useFieldView";

const planner = {
  init: async () => {},
  planPreview: vi.fn(async () => ({ samples: new Float64Array(), stride: 5, count: 0, duration: 0 })),
  parsePack: async () => ({ length: 16, width: 8, shapes: [] }),
  loadPack: async () => ({ length: 16.541, width: 8.0693, fieldCenter: [8.2705, 4.03465] as [number, number], symmetry: 0, shapes: [] }),
  planRouted: vi.fn(async () => ({ samples: new Float64Array(), stride: 5, count: 0, duration: 0 })),
} as unknown as PlannerService;

const bind = (id: string, slot: 0 | 1, text: string | null) =>
  act(() => useKeybindStore.getState().setChord(id, slot, text === null ? null : parseChord(text)));
const key = (k: string, init: KeyboardEventInit = {}, target: EventTarget = window) =>
  act(() => { target.dispatchEvent(new KeyboardEvent("keydown", { key: k, bubbles: true, cancelable: true, ...init })); });

const path: PathProject = {
  id: "p1", name: "Depot Run", createdAt: 0, updatedAt: 0,
  waypoints: [{ x: 2, y: 2, heading: "any" }, { x: 8, y: 6, heading: "any" }, { x: 10, y: 6, heading: "any" }],
  fieldLen: 16.541, fieldWid: 8.069, maxV: 4.5, maxA: 3, maxC: 8.1, thumb: null,
};

beforeEach(() => {
  vi.useRealTimers();
  localStorage.clear();
  useKeybindStore.setState(useKeybindStore.getInitialState(), true);
  useProjectStore.setState({ paths: { p1: structuredClone(path) }, autos: {}, hydrated: true });
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  useAutoEditorStore.setState(useAutoEditorStore.getInitialState(), true);
  usePackStore.setState(usePackStore.getInitialState(), true);
  useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT), hydrated: true });
  useBindingsStore.setState({ bindings: { version: 1, commands: [], sensors: [] }, hydrated: true });
  useSettingsStore.setState({ units: "m", defaultLang: "java" });
});

describe("the Paths page", () => {
  const renderPath = () => {
    useEditorStore.getState().setScreen({ view: "path", id: "p1" });
    return render(<PlannerContext.Provider value={planner}><PathScreen /></PlannerContext.Provider>);
  };

  it("arrow keys and Delete on an inspector choice change the choice and leave the waypoint", () => {
    renderPath();
    act(() => useEditorStore.getState().select(1));
    const before = structuredClone(useEditorStore.getState().waypoints);
    const tolerance = screen.getByRole("radiogroup", { name: "Arrive within" });
    const defaultChoice = within(tolerance).getByRole("radio", { name: "Default" });
    defaultChoice.focus();
    key("ArrowRight", {}, defaultChoice);
    expect(useEditorStore.getState().waypoints[1]).toMatchObject({ x: before[1].x, y: before[1].y, tolerance: { transM: 0.05, rotRad: 0.0349 } });
    const custom = within(tolerance).getByRole("radio", { name: "Custom" });
    expect(custom).toHaveFocus();
    key("Delete", {}, custom);
    key("Backspace", {}, custom);
    expect(useEditorStore.getState().waypoints).toHaveLength(3);
    const smooth = within(screen.getByRole("radiogroup", { name: "curve" })).getByRole("radio", { name: "Smooth" });
    smooth.focus();
    key("Delete", {}, smooth);
    key("ArrowUp", { shiftKey: true }, smooth);
    expect(useEditorStore.getState().waypoints).toHaveLength(3);
    expect(useEditorStore.getState().waypoints[1]).toMatchObject({ x: before[1].x, y: before[1].y });
  });

  it("deletes, nudges and undoes with the chords the user chose", () => {
    renderPath();
    bind("paths.delete", 0, "x");
    bind("paths.delete", 1, null);
    bind("paths.nudgeRight", 0, "l");
    bind("undo", 0, "Ctrl+u");
    act(() => useEditorStore.getState().select(1));
    key("Delete"); key("Backspace");
    expect(useEditorStore.getState().waypoints).toHaveLength(3);
    key("l");
    expect(useEditorStore.getState().waypoints[1].x).toBeCloseTo(8.05);
    key("ArrowRight");
    expect(useEditorStore.getState().waypoints[1].x).toBeCloseTo(8.05);
    key("x");
    expect(useEditorStore.getState().waypoints).toHaveLength(2);
    key("z", { ctrlKey: true });
    expect(useEditorStore.getState().waypoints).toHaveLength(2);
    key("u", { ctrlKey: true });
    expect(useEditorStore.getState().waypoints).toHaveLength(3);
  });

  it("a second chord for Deselect works beside Escape", () => {
    renderPath();
    bind("paths.deselect", 1, "q");
    act(() => useEditorStore.getState().select(1));
    key("q");
    expect(useEditorStore.getState().selected).toBeNull();
    act(() => useEditorStore.getState().select(1));
    key("Escape");
    expect(useEditorStore.getState().selected).toBeNull();
  });

  it("an arrow that walks the waypoint list does not also nudge the waypoint it lands on", () => {
    renderPath();
    // the list shows while nothing is selected; the arrow on a focused row selects the next one.
    const row = screen.getByTestId("wp-row-0");
    row.focus();
    fireEvent.keyDown(row, { key: "ArrowDown" });
    expect(useEditorStore.getState().selected).toBe(1);
    expect(useEditorStore.getState().waypoints[1]).toMatchObject({ x: 8, y: 6 });
    // with focus on the page, the arrow still nudges.
    (document.activeElement as HTMLElement).blur();
    key("ArrowDown");
    expect(useEditorStore.getState().waypoints[1].y).toBeCloseTo(5.95);
  });
});

describe("the Autos page", () => {
  it("deletes the selected step with the user's chord only", () => {
    const auto = useProjectStore.getState().newAuto("Rebound");
    useProjectStore.getState().updateAuto(auto.id, { root: { kind: "group", id: "root", type: "sequence", children: [
      { kind: "wait", id: "w1", seconds: 1 }, { kind: "wait", id: "w2", seconds: 2 },
    ] } });
    useEditorStore.getState().setScreen({ view: "auto", id: auto.id });
    render(<PlannerContext.Provider value={planner}><AutoBuilder /></PlannerContext.Provider>);
    bind("autos.delete", 0, "Shift+d");
    act(() => useAutoEditorStore.getState().selectNode("w1"));
    key("Delete");
    expect(useAutoEditorStore.getState().auto!.root.children).toHaveLength(2);
    key("D", { shiftKey: true });
    expect(useAutoEditorStore.getState().auto!.root.children.map((node) => node.id)).toEqual(["w2"]);
    bind("redo", 0, "Ctrl+Shift+r");
    bind("undo", 0, "Alt+Meta+z");
    key("z", { code: "KeyZ", altKey: true, metaKey: true });
    expect(useAutoEditorStore.getState().auto!.root.children).toHaveLength(2);
    key("R", { ctrlKey: true, shiftKey: true });
    expect(useAutoEditorStore.getState().auto!.root.children).toHaveLength(1);
  });
});

describe("the Waypoints page", () => {
  it("nudges and deletes the selected waypoint with the user's chords", () => {
    const pose = usePoseStore.getState().newPose("Depot", { x: 1, y: 1 });
    usePoseEditorStore.setState({ selectedId: pose.id, hoverId: null });
    render(<PosesScreen />);
    bind("waypoints.nudgeUpFar", 0, "Ctrl+ArrowUp");
    bind("waypoints.delete", 0, "Ctrl+d");
    key("ArrowUp", { ctrlKey: true });
    expect(usePoseStore.getState().poses[pose.id].y).toBeCloseTo(1.25);
    key("ArrowUp", { shiftKey: true });
    expect(usePoseStore.getState().poses[pose.id].y).toBeCloseTo(1.3);
    key("d", { ctrlKey: true });
    expect(usePoseStore.getState().poses[pose.id]).toBeUndefined();
  });
});

describe("the field", () => {
  let view: FieldView;
  function Harness() {
    const ref = useRef<HTMLCanvasElement>(null);
    view = useFieldView(ref, { documentKey: "p", fieldLen: 16, fieldWid: 8, alliance: "blue", points: [] });
    return <canvas ref={ref} width={800} height={800} tabIndex={0} data-testid="canvas" />;
  }

  it("zooms, fits and pans with the user's chords, and leaves browser zoom alone", () => {
    render(<Harness />);
    const canvas = screen.getByTestId("canvas");
    bind("field.zoomIn", 0, "Ctrl+ArrowUp");
    bind("field.zoomIn", 1, null);
    bind("field.pan", 0, "p");
    key("+", {}, canvas);
    expect(view.zoom).toBe(1);
    key("ArrowUp", { ctrlKey: true }, canvas);
    expect(view.zoom).toBe(1.25);
    key("p", {}, canvas);
    expect(view.pan).toBe(true);
    key("Escape", {}, canvas);
    expect(view.pan).toBe(false);
    bind("field.leavePan", 1, "Shift+p");
    key("p", {}, canvas);
    key("P", { shiftKey: true });
    expect(view.pan).toBe(false);
    // a Ctrl press of a default zoom chord is the browser's.
    const browserZoom = new KeyboardEvent("keydown", { key: "-", ctrlKey: true, bubbles: true, cancelable: true });
    act(() => { canvas.dispatchEvent(browserZoom); });
    expect(browserZoom.defaultPrevented).toBe(false);
  });
});

describe("the code editor", () => {
  function Harness() {
    const [value, setValue] = useState("a\nb\n");
    return <CodeEditor ariaLabel="code" value={value} onChange={setValue} language="python" />;
  }

  it("comments lines with the user's chord and names it for assistive technology", () => {
    render(<Harness />);
    const area = screen.getByLabelText("code") as HTMLTextAreaElement;
    expect(area).toHaveAttribute("aria-keyshortcuts", "Control+/ Meta+/");
    bind("code.comment", 0, "Ctrl+Shift+k");
    expect(area).toHaveAttribute("aria-keyshortcuts", "Control+Shift+K");
    area.setSelectionRange(0, 3);
    fireEvent.keyDown(area, { key: "/", code: "Slash", ctrlKey: true });
    expect(area.value).toBe("a\nb\n");
    fireEvent.keyDown(area, { key: "K", code: "KeyK", ctrlKey: true, shiftKey: true });
    expect(area.value).toBe("# a\n# b\n");
  });
});

describe("chords a default only tolerates", () => {
  it("Paste waypoints on Ctrl+Alt+Z pastes on the Paths page, and Ctrl+Z still undoes", () => {
    useEditorStore.getState().setScreen({ view: "path", id: "p1" });
    render(<PlannerContext.Provider value={planner}><PathScreen /></PlannerContext.Provider>);
    bind("paths.paste", 0, "Ctrl+Alt+z");
    act(() => { useEditorStore.getState().select(1); useEditorStore.getState().copySelection(); });
    key("z", { code: "KeyZ", ctrlKey: true, altKey: true });
    expect(useEditorStore.getState().waypoints).toHaveLength(4);
    key("z", { code: "KeyZ", ctrlKey: true });
    expect(useEditorStore.getState().waypoints).toHaveLength(3);
  });

  it("Delete step on Ctrl+Shift+Y deletes on the Autos page instead of redoing", () => {
    const auto = useProjectStore.getState().newAuto("Tolerated");
    useProjectStore.getState().updateAuto(auto.id, { root: { kind: "group", id: "root", type: "sequence", children: [
      { kind: "wait", id: "w1", seconds: 1 }, { kind: "wait", id: "w2", seconds: 2 },
    ] } });
    useEditorStore.getState().setScreen({ view: "auto", id: auto.id });
    render(<PlannerContext.Provider value={planner}><AutoBuilder /></PlannerContext.Provider>);
    bind("autos.delete", 1, "Ctrl+Shift+y");
    act(() => useAutoEditorStore.getState().selectNode("w1"));
    key("Y", { code: "KeyY", ctrlKey: true, shiftKey: true });
    expect(useAutoEditorStore.getState().auto!.root.children.map((node) => node.id)).toEqual(["w2"]);
  });
});

beforeEach(() => useSettingsStore.setState({ units: "m" }));


it.each(["m", "in"] as const)("uses round %s nudges on both editors and updates after a unit switch", (units) => {
  useSettingsStore.setState({ units });
  useEditorStore.getState().setScreen({ view: "path", id: "p1" });
  const view = render(<PlannerContext.Provider value={planner}><PathScreen /></PlannerContext.Provider>);
  act(() => useEditorStore.getState().select(1));
  for (const selected of [units, units === "m" ? "in" : "m"] as const) {
    act(() => useSettingsStore.setState({ units: selected }));
    const x = useEditorStore.getState().waypoints[1].x;
    key("ArrowRight"); key("ArrowRight", { shiftKey: true });
    // 0.25 in and 1 in make 31.75 mm, stored to the millimetre.
    expect(useEditorStore.getState().waypoints[1].x - x).toBeCloseTo(selected === "in" ? 0.032 : 0.3, 13);
  }
  view.unmount();
  const pose = usePoseStore.getState().newPose("Nudge", { x: 1, y: 1 });
  usePoseEditorStore.setState({ selectedId: pose.id, hoverId: null });
  render(<PosesScreen />);
  for (const selected of [units, units === "m" ? "in" : "m"] as const) {
    act(() => useSettingsStore.setState({ units: selected }));
    const y = usePoseStore.getState().poses[pose.id].y;
    key("ArrowUp"); key("ArrowUp", { shiftKey: true });
    expect(usePoseStore.getState().poses[pose.id].y - y).toBeCloseTo(selected === "in" ? 0.032 : 0.3, 13);
  }
});
