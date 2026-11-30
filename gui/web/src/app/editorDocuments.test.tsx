import { useEffect } from "react";
import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { act, cleanup, fireEvent, render, screen, within } from "@testing-library/react";
import { activateDocument, activeDocument, documentFor, useEditorDocument, useHeaderHistory, type EditorDocument } from "./editorDocuments";
import { AutoBuilder } from "../features/autos/AutoBuilder";
import { PATH_DOCUMENT } from "../features/paths/pathDocument";
import { usePathEditing } from "../features/paths/usePathEditing";
import { useEditorStore } from "../features/paths/pathEditorStore";
import { useAutoEditorStore } from "../features/autos/autoEditorStore";
import { useProjectStore, type PathProject } from "../workspace/projectStore";
import { DEFAULT_ROBOT, useRobotStore } from "../features/robot/robotStore";
import { useBindingsStore } from "../features/bindings/bindingsStore";
import { usePackStore } from "../features/packs/packStore";
import { useSettingsStore } from "../features/settings/settingsStore";
import { PlannerContext } from "../planner/plannerContext";
import type { PlannerService } from "../planner/types";

afterEach(() => { cleanup(); vi.restoreAllMocks(); });

const press = (target: EventTarget, init: KeyboardEventInit) => {
  const event = new KeyboardEvent("keydown", { bubbles: true, cancelable: true, ...init });
  act(() => { target.dispatchEvent(event); });
  return event;
};

describe("the document a key reaches", () => {
  function fake(): EditorDocument & { keys: string[] } {
    const keys: string[] = [];
    return { keys, undo: vi.fn(), redo: vi.fn(), history: () => ({ canUndo: true, canRedo: false }),
      subscribe: () => () => {}, onKey: (event) => { keys.push(event.key); } };
  }
  /** the auto's region, then the path's: siblings put the path on screen last. */
  function Page({ auto, path, withPath = true }: { auto: EditorDocument; path: EditorDocument; withPath?: boolean }) {
    return <>
      <AutoRegion doc={auto} />
      <div>No region</div>
      {withPath && <PathRegion doc={path} />}
    </>;
  }
  function AutoRegion({ doc }: { doc: EditorDocument }) {
    useEditorDocument("auto", doc);
    return <div data-editor-document="auto"><button>Auto control</button><input aria-label="Auto name" /></div>;
  }
  function PathRegion({ doc }: { doc: EditorDocument }) {
    useEditorDocument("path", doc);
    return <div data-editor-document="path"><button>Path control</button></div>;
  }

  it("is the one whose region holds the target, and the other stays untouched", () => {
    const auto = fake(), path = fake();
    render(<Page auto={auto} path={path} />);
    press(screen.getByText("Path control"), { key: "z", ctrlKey: true });
    expect(path.undo).toHaveBeenCalledOnce();
    expect(auto.undo).not.toHaveBeenCalled();
    press(screen.getByText("Auto control"), { key: "Z", ctrlKey: true, shiftKey: true });
    expect(auto.redo).toHaveBeenCalledOnce();
    expect(path.redo).not.toHaveBeenCalled();
    press(screen.getByText("Auto control"), { key: "y", metaKey: true });
    expect(auto.redo).toHaveBeenCalledTimes(2);
    press(screen.getByText("Path control"), { key: "Delete" });
    expect(path.keys).toEqual(["Delete"]);
    expect(auto.keys).toEqual([]);
  });

  it("from outside every region, is the one last pressed or focused in, else the one mounted last", () => {
    const auto = fake(), path = fake();
    render(<Page auto={auto} path={path} />);
    const outside = screen.getByText("No region");
    expect(documentFor(outside)).toBe("path");
    fireEvent.pointerDown(screen.getByText("Auto control"));
    expect(activeDocument()).toBe("auto");
    press(document.body, { key: "z", ctrlKey: true });
    press(window, { key: "Delete" });
    expect(auto.undo).toHaveBeenCalledOnce();
    expect(auto.keys).toEqual(["Delete"]);
    expect(path.undo).not.toHaveBeenCalled();
    act(() => screen.getByText("Path control").focus());
    expect(activeDocument()).toBe("path");
    press(outside, { key: "z", ctrlKey: true });
    expect(path.undo).toHaveBeenCalledOnce();
    act(() => activateDocument("auto"));
    expect(documentFor(outside)).toBe("auto");
  });

  it("leaves undo in a text field to the field, and cancels the ones it takes", () => {
    const auto = fake(), path = fake();
    render(<Page auto={auto} path={path} />);
    const typed = press(screen.getByLabelText("Auto name"), { key: "z", ctrlKey: true });
    expect(typed.defaultPrevented).toBe(false);
    expect(auto.undo).not.toHaveBeenCalled();
    expect(auto.keys).toEqual([]);
    const taken = press(screen.getByText("Auto control"), { key: "z", ctrlKey: true });
    expect(taken.defaultPrevented).toBe(true);
  });

  it("gives the header its own page's history from the first frame, before a document is on screen", () => {
    const own = { ...fake(), history: () => ({ canUndo: true, canRedo: true }) };
    const seen: boolean[] = [];
    function Header() { seen.push(useHeaderHistory(own).canUndo); return null; }
    render(<Header />);
    expect(seen[0]).toBe(true);
  });

  it("hears a key before a window listener its page adds in an effect, so what it cancels stays cancelled", () => {
    const seen: boolean[] = [];
    const doc = { ...fake(), onKey: (event: KeyboardEvent) => { if (event.key === "Escape") event.preventDefault(); } };
    function Drawer() {
      useEffect(() => {
        const onKey = (event: KeyboardEvent) => { seen.push(event.defaultPrevented); };
        window.addEventListener("keydown", onKey);
        return () => window.removeEventListener("keydown", onKey);
      }, []);
      return null;
    }
    function Page() { useEditorDocument("auto", doc); return <div data-editor-document="auto"><Drawer /><button>Auto control</button></div>; }
    render(<Page />);
    press(screen.getByText("Auto control"), { key: "Escape" });
    expect(seen).toEqual([true]);
  });

  it("forgets a document that leaves the screen, and listens to nothing once none is on it", () => {
    const auto = fake(), path = fake();
    const view = render(<Page auto={auto} path={path} />);
    act(() => screen.getByText("Path control").focus());
    view.rerender(<Page auto={auto} path={path} withPath={false} />);
    expect(activeDocument()).toBe("auto");
    press(document.body, { key: "z", ctrlKey: true });
    expect(auto.undo).toHaveBeenCalledOnce();
    view.unmount();
    expect(activeDocument()).toBeNull();
    press(document.body, { key: "z", ctrlKey: true });
    expect(auto.undo).toHaveBeenCalledOnce();
  });

  it("gives the header the active document's history", () => {
    const auto = fake(), path = { ...fake(), history: () => ({ canUndo: false, canRedo: true }) };
    let header: ReturnType<typeof useHeaderHistory> | null = null;
    function Header() { header = useHeaderHistory(auto); return null; }
    render(<><Page auto={auto} path={path} /><Header /></>);
    expect(header).toMatchObject({ canUndo: false, canRedo: true });
    fireEvent.pointerDown(screen.getByText("Auto control"));
    expect(header).toMatchObject({ canUndo: true, canRedo: false });
    act(() => header!.onUndo());
    expect(auto.undo).toHaveBeenCalledOnce();
    expect(path.undo).not.toHaveBeenCalled();
  });
});

describe("a path edited beside its auto", () => {
  const route: PathProject = {
    id: "route", name: "Route", createdAt: 0, updatedAt: 0, fieldLen: 16.541, fieldWid: 8.069, maxV: 4, maxA: 3, maxC: 8,
    waypoints: [{ id: "a", x: 1, y: 4, heading: { fixedRad: 0 } }, { id: "b", x: 5, y: 4, heading: "any" }, { id: "c", x: 7, y: 2, heading: "any" }],
  };
  const planner: PlannerService = {
    init: async () => {},
    planPreview: async () => ({ samples: new Float64Array(), stride: 5, count: 0, duration: 0 }),
    parsePack: async () => ({ length: 16, width: 8, shapes: [] }),
    loadPack: async () => ({ length: 16.541, width: 8.0693, fieldCenter: [8.2705, 4.03465], symmetry: 0, shapes: [] }),
    planRouted: async () => ({ samples: new Float64Array(), stride: 5, count: 0, duration: 0 }),
  };
  /** a stand-in for the path's region on the auto page: its field, editing the path the auto drives. */
  function PathBeside() {
    usePathEditing("route");
    useEditorDocument("path", PATH_DOCUMENT);
    return <div data-editor-document="path"><canvas tabIndex={0} aria-label="Path field" /></div>;
  }
  const pathPast = () => useEditorStore.getState().past.length;

  beforeEach(() => {
    vi.useRealTimers();
    localStorage.clear();
    useProjectStore.setState({ paths: { route: structuredClone(route) }, autos: {}, hydrated: true });
    useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT), hydrated: true });
    useBindingsStore.setState({ bindings: { version: 1, commands: [], sensors: [] }, hydrated: true });
    useAutoEditorStore.setState(useAutoEditorStore.getInitialState(), true);
    useEditorStore.setState(useEditorStore.getInitialState(), true);
    usePackStore.setState(usePackStore.getInitialState(), true);
    useSettingsStore.setState({ defaultLang: "java" });
    const auto = useProjectStore.getState().newAuto("Keys");
    useProjectStore.getState().updateAuto(auto.id, { root: { kind: "group", id: "root", type: "sequence", children: [
      { kind: "composer", id: "d1", composerId: "route" }, { kind: "wait", id: "w1", seconds: 1 },
    ] } });
    useEditorStore.getState().setScreen({ view: "auto", id: auto.id });
    render(<PlannerContext.Provider value={planner}><AutoBuilder /><PathBeside /></PlannerContext.Provider>);
    // one edit in each document.
    act(() => {
      useEditorStore.getState().moveWaypoint(1, 6, 4);
      useAutoEditorStore.getState().setAutoField({ name: "Renamed" });
    });
  });

  it("undoes one Ctrl+Z in exactly one store", () => {
    expect(pathPast()).toBe(1);
    const pathField = screen.getByLabelText("Path field");
    act(() => pathField.focus());
    press(pathField, { key: "z", ctrlKey: true });
    expect(useEditorStore.getState().waypoints[1].x).toBe(5);
    expect(pathPast()).toBe(0);
    expect(useAutoEditorStore.getState().auto!.name).toBe("Renamed");
    const autoField = screen.getByTestId("auto-canvas");
    act(() => autoField.focus());
    press(autoField, { key: "z", ctrlKey: true });
    expect(useAutoEditorStore.getState().auto!.name).toBe("Keys");
    expect(useEditorStore.getState().future).toHaveLength(1);
    expect(useEditorStore.getState().waypoints[1].x).toBe(5);
  });

  it("deletes the selected waypoint from the path's field, and the selected step only from the auto's", () => {
    act(() => {
      useEditorStore.getState().select(2);
      useAutoEditorStore.getState().selectNode("w1");
    });
    const pathField = screen.getByLabelText("Path field");
    act(() => pathField.focus());
    press(pathField, { key: "Delete" });
    expect(useEditorStore.getState().waypoints.map((w) => w.id)).toEqual(["a", "b"]);
    expect(useAutoEditorStore.getState().auto!.root.children.map((c) => c.id)).toEqual(["d1", "w1"]);
    // the page itself goes to the path, the document last focused in.
    press(document.body, { key: "Delete" });
    expect(useAutoEditorStore.getState().auto!.root.children.map((c) => c.id)).toEqual(["d1", "w1"]);
    const autoField = screen.getByTestId("auto-canvas");
    act(() => autoField.focus());
    press(autoField, { key: "Delete" });
    expect(useAutoEditorStore.getState().auto!.root.children.map((c) => c.id)).toEqual(["d1"]);
    expect(useEditorStore.getState().waypoints.map((w) => w.id)).toEqual(["a", "b"]);
  });

  it("points the field tool bar's Undo at the document last pressed in", () => {
    const header = within(screen.getByRole("toolbar", { name: "Auto tools" }));
    fireEvent.pointerDown(screen.getByLabelText("Path field"));
    act(() => header.getByRole("button", { name: "undo" }).click());
    expect(useEditorStore.getState().waypoints[1].x).toBe(5);
    expect(useAutoEditorStore.getState().auto!.name).toBe("Renamed");
    // the path has nothing left to undo, and a press on the tool bar does not change the document.
    fireEvent.pointerDown(header.getByRole("button", { name: "undo" }));
    expect(header.getByRole("button", { name: "undo" })).toBeDisabled();
    fireEvent.pointerDown(screen.getByTestId("auto-canvas"));
    expect(header.getByRole("button", { name: "undo" })).toBeEnabled();
    act(() => header.getByRole("button", { name: "undo" }).click());
    expect(useAutoEditorStore.getState().auto!.name).toBe("Keys");
    expect(useEditorStore.getState().future).toHaveLength(1);
  });
});
