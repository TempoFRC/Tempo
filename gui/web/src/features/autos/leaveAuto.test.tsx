import { changeCode, codeValue } from "../../test/codeView";
import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { act, cleanup, render, screen } from "@testing-library/react";
import App from "../../app/App";
import { navigate } from "../../app/router";
import { PlannerContext } from "../../planner/plannerContext";
import type { PlannerService } from "../../planner/types";
import { useEditorStore } from "../paths/pathEditorStore";
import { useAutoEditorStore } from "./autoEditorStore";
import { useProjectStore } from "../../workspace/projectStore";
import { DEFAULT_ROBOT, useRobotStore } from "../robot/robotStore";
import { useBindingsStore } from "../bindings/bindingsStore";
import { usePackStore } from "../packs/packStore";
import { useSettingsStore } from "../settings/settingsStore";
import { writePreference } from "../../workspace/preferences";

vi.mock("../home/HomeScreen", () => ({ HomeScreen: () => <p>Home</p> }));

const planner: PlannerService = {
  init: async () => {},
  planPreview: async () => ({ samples: new Float64Array(), stride: 5, count: 0, duration: 0 }),
  parsePack: async () => ({ length: 16, width: 8, shapes: [] }),
  loadPack: async () => ({ length: 16.541, width: 8.0693, fieldCenter: [8.2705, 4.03465], symmetry: 0, shapes: [] }),
  planRouted: async () => ({ samples: new Float64Array(), stride: 5, count: 0, duration: 0 }),
};
const saved = (id: string) => useProjectStore.getState().autos[id].root.children.map((c) => c.id);

describe.each(["list", "code"])("leaving an auto before its autosave in %s mode", (mode) => {
  let first: string, second: string;
  beforeEach(() => {
    vi.useFakeTimers();
    localStorage.clear();
    writePreference("tempo-editor-mode:auto", mode);
    useProjectStore.setState({ paths: {}, autos: {}, hydrated: true });
    useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT), hydrated: true });
    useBindingsStore.setState({ ...useBindingsStore.getInitialState(), bindings: { version: 1, commands: [], sensors: [] }, hydrated: true });
    useAutoEditorStore.setState(useAutoEditorStore.getInitialState(), true);
    useEditorStore.setState(useEditorStore.getInitialState(), true);
    usePackStore.setState(usePackStore.getInitialState(), true);
    useSettingsStore.setState({ defaultLang: "java" });
    first = useProjectStore.getState().newAuto("First").id;
    second = useProjectStore.getState().newAuto("Second").id;
    useProjectStore.getState().updateAuto(first, { root: { kind: "group", id: "root", type: "sequence", children: [
      { kind: "wait", id: "w1", seconds: 1 },
    ] } });
    useEditorStore.getState().setScreen({ view: "auto", id: first });
    render(<PlannerContext.Provider value={planner}><App /></PlannerContext.Provider>);
    if (mode === "code") expect(screen.getByLabelText(/ code, editable$/)).toBeVisible();
    // an edit, undone and redone: the redo is the edit still waiting for the autosave.
    act(() => {
      const editor = useAutoEditorStore.getState();
      editor.addWait("root", 2);
      editor.undo();
      editor.redo();
    });
    expect(useAutoEditorStore.getState().dirty).toBe(true);
    expect(saved(first)).toEqual(["w1"]);
  });
  afterEach(() => { cleanup(); vi.useRealTimers(); });

  it("saves it when the page is left for another screen", () => {
    act(() => navigate({ view: "home" }));
    expect(screen.getByText("Home", { selector: "p" })).toBeInTheDocument();
    expect(saved(first)).toHaveLength(2);
    act(() => navigate({ view: "auto", id: first }));
    expect(useAutoEditorStore.getState().auto!.root.children).toHaveLength(2);
  });

  it("keeps a code edit still inside its parse debounce when another auto opens", () => {
    if (mode !== "code") return;
    const code = screen.getByLabelText(/ code, editable$/);
    const before = codeValue(code);
    expect(before).toMatch(/Seconds\.of\(1(\.0)?\)/);
    changeCode(code, before.replace(/Seconds\.of\(1(\.0)?\)/, "Seconds.of(3)"));
    act(() => navigate({ view: "auto", id: second }));
    const waits = useProjectStore.getState().autos[first].root.children.filter((child) => child.kind === "wait");
    expect(waits.map((wait) => wait.kind === "wait" && wait.seconds)).toContain(3);
  });

  it("stays open while its code draft does not parse", () => {
    if (mode !== "code") return;
    const code = screen.getByLabelText(/ code, editable$/);
    changeCode(code, `${codeValue(code)}\n.invalidCall(`);
    act(() => { vi.advanceTimersByTime(1000); });
    expect(useAutoEditorStore.getState().codeBlocked).toBe(true);
    let left = true;
    act(() => { left = navigate({ view: "auto", id: second }); });
    expect(left).toBe(false);
    expect(useEditorStore.getState().screen).toEqual({ view: "auto", id: first });
  });

  it("saves it when another auto opens in its place", () => {
    act(() => navigate({ view: "auto", id: second }));
    expect(saved(first)).toHaveLength(2);
    expect(useAutoEditorStore.getState()).toMatchObject({ auto: { id: second }, dirty: false });
    expect(saved(second)).toEqual([]);
  });

  it.each(["replacementPending", "recoveryRequired"] as const)("leaves the saved auto alone when %s takes the page down", (flag) => {
    const stored = localStorage.getItem("tempo.autos.v2");
    act(() => useBindingsStore.setState({ [flag]: true }));
    expect(screen.getByRole(flag === "replacementPending" ? "status" : "alert")).toHaveTextContent(
      flag === "replacementPending" ? "Loading workspace" : "Workspace recovery required");
    act(() => { window.dispatchEvent(new Event("pagehide")); vi.advanceTimersByTime(1000); });
    expect(saved(first)).toEqual(["w1"]);
    expect(localStorage.getItem("tempo.autos.v2")).toBe(stored);
  });

  if (mode === "code") it.each(["replacementPending", "recoveryRequired"] as const)(
    "discards a pending code edit when %s closes the auto", (flag) => {
      const stored = localStorage.getItem("tempo.autos.v2");
      const editor = screen.getByLabelText(/ code, editable$/) as HTMLElement;
      changeCode(editor, codeValue(editor).replace(".wait(Seconds.of(2))", ".wait(Seconds.of(3))"));
      expect(useAutoEditorStore.getState().auto!.root.children[1]).toMatchObject({ seconds: 2 });
      act(() => useBindingsStore.setState({ [flag]: true }));
      act(() => { window.dispatchEvent(new Event("pagehide")); vi.advanceTimersByTime(1000); });
      expect(useAutoEditorStore.getState().auto!.root.children[1]).toMatchObject({ seconds: 2 });
      expect(saved(first)).toEqual(["w1"]);
      expect(localStorage.getItem("tempo.autos.v2")).toBe(stored);
    });
});
