// the step graph, list, sidebar and tooltip shortcuts follow the user's chords on the real screens.
import { beforeEach, describe, expect, it, vi } from "vitest";
import { act, fireEvent, render, screen, within } from "@testing-library/react";
import { parseChord } from "./chord";
import { useKeybindStore } from "./keybindStore";
import { AutoPage } from "../../test/autoPage";
import { useAutoEditorStore } from "../autos/autoEditorStore";
import { WaypointList } from "../paths/WaypointList";
import { useEditorStore } from "../paths/pathEditorStore";
import { useProjectStore, type PathProject } from "../../workspace/projectStore";
import { useRobotStore, DEFAULT_ROBOT } from "../robot/robotStore";
import { useBindingsStore } from "../bindings/bindingsStore";
import { usePackStore } from "../packs/packStore";
import { EditorShell, type EditorShellProps } from "../../app/EditorShell";
import { EditorToolbar } from "../../components/layout/EditorToolbar";
import { EditorHeader } from "../../components/layout/EditorHeader";
import type { SetlistNode } from "../autos/tree";

const bind = (id: string, slot: 0 | 1, text: string | null) =>
  act(() => useKeybindStore.getState().setChord(id, slot, text === null ? null : parseChord(text)));

const path = (id: string, name: string): PathProject => ({
  id, name, createdAt: 0, updatedAt: 0,
  waypoints: [{ x: 1, y: 1, heading: { fixedRad: 0 } }, { x: 3, y: 1, heading: { fixedRad: 0 } }],
  fieldLen: 16.541, fieldWid: 8.069, maxV: 4, maxA: 3, maxC: 8,
});

beforeEach(() => {
  localStorage.clear();
  useKeybindStore.setState(useKeybindStore.getInitialState(), true);
  useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT), hydrated: true });
  useBindingsStore.setState({ bindings: { version: 1, commands: [], sensors: [] }, hydrated: true });
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  usePackStore.setState(usePackStore.getInitialState(), true);
  useAutoEditorStore.setState(useAutoEditorStore.getInitialState(), true);
});

describe("the step graph", () => {
  const seed = (children: SetlistNode[]) => {
    const p = path("depot-run", "Depot Run");
    useProjectStore.setState({ paths: { [p.id]: p }, autos: {}, hydrated: true });
    const a = useProjectStore.getState().newAuto("Sweep");
    useProjectStore.getState().updateAuto(a.id, { root: { kind: "group", id: "root", type: "sequence", children } });
    useAutoEditorStore.getState().loadAuto(a.id);
  };
  const step = (id: string) => screen.getByTestId(`step-${id}`);
  const ids = () => useAutoEditorStore.getState().auto!.root.children.map((node) => node.id);

  it("walks, moves and duplicates with the user's chords, and names them", () => {
    seed([{ kind: "wait", id: "w1", seconds: 1 }, { kind: "wait", id: "w2", seconds: 2 }, { kind: "wait", id: "w3", seconds: 3 }]);
    render(<AutoPage />);
    bind("stepList.next", 0, "j");
    bind("stepList.moveDown", 0, "Ctrl+ArrowDown");
    bind("stepList.duplicate", 0, "Ctrl+Shift+k");
    act(() => step("w1").focus());
    fireEvent.keyDown(step("w1"), { key: "ArrowDown" });
    expect(useAutoEditorStore.getState().selectedNodeId).toBeNull();
    fireEvent.keyDown(step("w1"), { key: "j" });
    expect(useAutoEditorStore.getState().selectedNodeId).toBe("w2");
    fireEvent.keyDown(step("w2"), { key: "ArrowDown", altKey: true });
    expect(ids()).toEqual(["w1", "w2", "w3"]);
    fireEvent.keyDown(step("w2"), { key: "ArrowDown", ctrlKey: true });
    expect(ids()).toEqual(["w1", "w3", "w2"]);
    fireEvent.keyDown(step("w2"), { key: "d", ctrlKey: true });
    expect(ids()).toHaveLength(3);
    fireEvent.keyDown(step("w2"), { key: "K", code: "KeyK", ctrlKey: true, shiftKey: true });
    expect(ids()).toHaveLength(4);
    expect(within(screen.getByTestId("editor-panel")).getByRole("button", { name: "Duplicate step" })).toHaveAttribute("title", "Duplicate (Ctrl+Shift+K)");
  });

  it("a key the graph takes does not also reach the page", () => {
    seed([{ kind: "wait", id: "w1", seconds: 1 }, { kind: "wait", id: "w2", seconds: 2 }]);
    const page = vi.fn();
    window.addEventListener("keydown", page);
    try {
      render(<AutoPage />);
      bind("stepList.duplicate", 0, "Delete");
      act(() => useAutoEditorStore.getState().selectNode("w1"));
      act(() => step("w1").focus());
      fireEvent.keyDown(step("w1"), { key: "Delete" });
      expect(ids()).toHaveLength(3);
      expect(page).not.toHaveBeenCalled();
      // a key the graph does not take goes on to the page.
      fireEvent.keyDown(step("w1"), { key: "Escape" });
      expect(page).toHaveBeenCalledOnce();
    } finally { window.removeEventListener("keydown", page); }
  });
});

describe("the waypoint list", () => {
  const seedPath = () => useEditorStore.setState({
    waypoints: [{ x: 1, y: 1, heading: "any" }, { x: 3, y: 1, heading: "any" }, { x: 5, y: 1, heading: "any" }],
    selected: 0, fieldLen: 16.541, fieldWid: 8.069,
  });

  it("walks, extends and reorders with the user's chords", () => {
    seedPath();
    render(<WaypointList />);
    bind("pathList.next", 0, "j");
    bind("pathList.extendNext", 0, "Shift+j");
    bind("pathList.moveDown", 0, "Alt+j");
    const row = (i: number) => screen.getByTestId(`wp-row-${i}`);
    act(() => row(0).focus());
    fireEvent.keyDown(row(0), { key: "ArrowDown" });
    expect(useEditorStore.getState().selected).toBe(0);
    fireEvent.keyDown(row(0), { key: "j" });
    expect(useEditorStore.getState().selected).toBe(1);
    fireEvent.keyDown(row(1), { key: "J", shiftKey: true });
    expect(useEditorStore.getState().multi).toContain(2);
    expect(within(row(0)).getByRole("button", { name: /^Reorder/ }))
      .toHaveAttribute("title", "Drag to reorder. With this grip focused, Up moves it up and Alt+J moves it down. Escape cancels a drag.");
    const before = useEditorStore.getState().waypoints.map((w) => w.x);
    fireEvent.keyDown(within(row(0)).getByRole("button", { name: /^Reorder/ }), { key: "ArrowDown" });
    expect(useEditorStore.getState().waypoints.map((w) => w.x)).toEqual(before);
    fireEvent.keyDown(within(row(0)).getByRole("button", { name: /^Reorder/ }), { key: "∆", code: "KeyJ", altKey: true });
    expect(useEditorStore.getState().waypoints.map((w) => w.x)).toEqual([3, 1, 5]);
  });

  it("keeps its own tooltips while the keys are the defaults", () => {
    seedPath();
    render(<WaypointList />);
    const row = screen.getByTestId("wp-row-0");
    expect(within(row).getByRole("button", { name: /^Reorder/ })).toHaveAttribute("title", "Drag to reorder. Up and down arrow keys move this row. Escape cancels a drag.");
    expect(within(row).getByRole("button", { name: /^Remove/ })).toHaveAttribute("title", "Remove (⌫)");
    bind("paths.delete", 0, "x");
    expect(within(row).getByRole("button", { name: /^Remove/ })).toHaveAttribute("title", "Remove (X)");
  });
});

describe("the sidebars and the header", () => {
  const props = (): EditorShellProps => ({
    header: <><span>Path editor</span><EditorToolbar /></>, mode: "list", onModeChange: vi.fn(), listLabel: "Waypoints",
    outline: <button>Start point</button>, code: <textarea aria-label="Path code" />,
    canvas: <div>Field</div>, inspectorTitle: "Path settings", inspector: <input aria-label="Maximum speed" />,
  });
  const layout = () => screen.getByTestId("editor-header").parentElement!;

  it("the panel key follows the user's chord", () => {
    render(<EditorShell {...props()} />);
    bind("global.toggleProperties", 0, "Ctrl+Alt+p");
    fireEvent.keyDown(window, { key: "b", code: "KeyB", ctrlKey: true, altKey: true });
    expect(layout()).not.toHaveAttribute("data-panel-hidden");
    fireEvent.keyDown(window, { key: "p", code: "KeyP", ctrlKey: true, altKey: true });
    expect(layout()).toHaveAttribute("data-panel-hidden", "true");
  });

  it("a shortcut pressed on a panel tab reaches the page and runs", () => {
    const onModeChange = vi.fn();
    render(<EditorShell {...props()} onModeChange={onModeChange} />);
    bind("global.toggleProperties", 0, "Ctrl+ArrowRight");
    const reached: boolean[] = [];
    const listen = (event: KeyboardEvent) => reached.push(event.defaultPrevented);
    const properties = within(screen.getByRole("tablist", { name: "Panel" })).getByRole("tab", { name: "Properties" });
    properties.focus();
    window.addEventListener("keydown", listen);
    try {
      fireEvent.keyDown(properties, { key: "ArrowRight", code: "ArrowRight", ctrlKey: true });
      // the press reached the page and its panel key ran.
      expect(reached).toEqual([true]);
      expect(layout()).toHaveAttribute("data-panel-hidden", "true");
      fireEvent.keyDown(window, { key: "ArrowRight", code: "ArrowRight", ctrlKey: true });
      expect(layout()).not.toHaveAttribute("data-panel-hidden");
      properties.focus();
      fireEvent.keyDown(properties, { key: "ArrowRight", code: "ArrowRight" });
      expect(onModeChange).toHaveBeenCalledWith("code");
    } finally {
      window.removeEventListener("keydown", listen);
    }
  });

  it("the header's Undo and Redo name their chords", () => {
    render(<EditorHeader title="Depot Run" onUndo={vi.fn()} onRedo={vi.fn()} canUndo canRedo />);
    expect(screen.getByRole("button", { name: "undo" })).toHaveAttribute("title", "Undo (Ctrl+Z)");
    expect(screen.getByRole("button", { name: "redo" })).toHaveAttribute("title", "Redo (Ctrl+Y)");
    bind("undo", 0, "Ctrl+u");
    bind("redo", 0, null);
    expect(screen.getByRole("button", { name: "undo" })).toHaveAttribute("title", "Undo (Ctrl+U)");
    expect(screen.getByRole("button", { name: "redo" })).toHaveAttribute("title", "Redo (Ctrl+Shift+Z)");
  });
});

describe("tooltips that name one key each", () => {
  it("the step's Remove follows Delete step", () => {
    const p = path("depot-run", "Depot Run");
    useProjectStore.setState({ paths: { [p.id]: p }, autos: {}, hydrated: true });
    const a = useProjectStore.getState().newAuto("Sweep");
    useProjectStore.getState().updateAuto(a.id, { root: { kind: "group", id: "root", type: "sequence", children: [{ kind: "wait", id: "w1", seconds: 1 }] } });
    useAutoEditorStore.getState().loadAuto(a.id);
    useAutoEditorStore.getState().selectNode("w1");
    render(<AutoPage />);
    const removeButton = () => within(screen.getByTestId("editor-panel")).getByRole("button", { name: "Remove step" });
    expect(removeButton()).toHaveAttribute("title", "Remove (⌫)");
    bind("autos.delete", 0, "x");
    expect(removeButton()).toHaveAttribute("title", "Remove (X)");
  });
});
