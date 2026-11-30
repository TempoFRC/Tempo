import { describe, it, expect, beforeEach, afterEach, vi } from "vitest";
import { render, screen, fireEvent, act, cleanup, within } from "@testing-library/react";
import { PathCodeMode } from "./PathCodeMode";
import { useProjectStore, type PathProject } from "../../workspace/projectStore";
import { useEditorStore } from "./pathEditorStore";
import { useRobotStore, DEFAULT_ROBOT } from "../robot/robotStore";
import { useSettingsStore } from "../settings/settingsStore";
import { useBindingsStore } from "../bindings/bindingsStore";
import { useCodeSyncStore } from "../sync/syncStore";
import { useReadBackStore } from "../robotCode/readBack";
import { generatePathSource } from "../../code/codegen";
import { definitionSources } from "../../code";
import { codeValue } from "../../test/codeView";
import * as router from "../../app/router";

const existing = vi.hoisted(() => ({ value: null as null | { fileName: string; source: string } }));
vi.mock("../../code/useExistingDefinitions", () => ({
  useExistingDefinitions: () => ({
    defined: { composers: new Set() }, statements: new Map(), spot: "constructor", refresh: () => {},
    fileName: existing.value?.fileName ?? null, readable: existing.value != null,
    sources: existing.value ? definitionSources(existing.value.source, "java") : new Map(),
  }),
}));

const path: PathProject = {
  id: "depot-run", name: "Depot Run", createdAt: 0, updatedAt: 0,
  waypoints: [{ x: 1.55, y: 6.7, heading: { fixedRad: 0 } }, { x: 3.45, y: 6.65, heading: { fixedRad: 0 } }, { x: 4.7, y: 5.05, heading: { fixedRad: -0.7 } }],
  fieldLen: 16.541, fieldWid: 8.069, maxV: 4.5, maxA: 3, maxC: 8.1,
};

describe("the path's Code tab", () => {
  const savedSettings = useSettingsStore.getState();
  beforeEach(() => {
    existing.value = null;
    localStorage.clear();
    useSettingsStore.setState({ units: "m", angularUnit: "rad", defaultLang: "java" });
    useProjectStore.setState({ paths: { [path.id]: path }, autos: {}, hydrated: true });
    useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT), hydrated: true });
    useBindingsStore.setState(useBindingsStore.getInitialState(), true);
    useCodeSyncStore.setState({ live: {}, status: {} });
    useReadBackStore.setState({ status: {} });
    useEditorStore.setState(useEditorStore.getInitialState(), true);
    useEditorStore.getState().loadProject(path);
  });
  afterEach(() => { cleanup(); vi.restoreAllMocks(); vi.unstubAllGlobals(); act(() => useSettingsStore.setState(savedSettings)); });

  it("names the language alone in the browser build, with no file name, link or counts", () => {
    render(<PathCodeMode issues={[]} active />);
    const bar = screen.getByTestId("code-file");
    expect(bar).toHaveTextContent("Java");
    expect(bar).not.toHaveTextContent(/·|\.java|TempoPaths|Give paths a file/);
    expect(bar.querySelector(".path-code__file-name")).toBeNull();
    expect(within(bar).queryByRole("button", { name: "Give paths a file" })).toBeNull();
    expect(within(bar).queryByLabelText(/added/)).toBeNull();
    expect(screen.queryByTestId("diff-removed")).toBeNull();
    expect(screen.queryByText(/Green lines are what Tempo will add to the file/)).toBeNull();
  });

  it("links to the Code screen while the paths have no file in the desktop app", () => {
    vi.stubGlobal("__TAURI__", { core: { invoke: vi.fn().mockResolvedValue(undefined) } });
    const go = vi.spyOn(router, "navigate").mockImplementation(() => true);
    render(<PathCodeMode issues={[]} active />);
    const bar = screen.getByTestId("code-file");
    expect(bar).toHaveTextContent("· Java");
    fireEvent.click(within(bar).getByRole("button", { name: "Give paths a file" }));
    expect(go).toHaveBeenCalledWith({ view: "code", id: "autos" });
  });

  it("marks the lines writing would add and draws the file's lines it would remove, read-only", () => {
    const source = generatePathSource(path, "java").source.replace(".to(3.45, 6.65", ".to(3.9, 6.65");
    existing.value = { fileName: "src/main/java/frc/robot/autos/TempoPaths.java", source };
    render(<PathCodeMode issues={[]} active />);
    const bar = screen.getByTestId("code-file");
    expect(bar).toHaveTextContent("TempoPaths.java");
    expect(within(bar).getByLabelText("1 added")).toHaveTextContent("+1");
    expect(screen.getByText(/Green lines are what Tempo will add to the file/)).toBeInTheDocument();
    expect(within(bar).getByLabelText("1 removed")).toHaveTextContent("−1");
    const removed = screen.getByTestId("diff-removed");
    expect(removed).toHaveTextContent(".to(3.9, 6.65");
    const editor = screen.getByRole("textbox", { name: "path code" });
    // the removed line is drawn beside the code and is not part of its text.
    expect(codeValue(editor)).not.toContain(".to(3.9,");
    expect(document.querySelectorAll(".source-editor__added-line")).toHaveLength(1);
    expect(document.querySelector(".source-editor__added-line")).toHaveTextContent(".to(3.45, 6.65");
  });

  it("reads a definition the file lacks as all added lines", () => {
    existing.value = { fileName: "TempoPaths.java", source: "public class TempoPaths {}" };
    render(<PathCodeMode issues={[]} active />);
    const lines = codeValue(screen.getByRole("textbox", { name: "path code" })).split("\n").filter((line) => line.trim()).length;
    expect(screen.getByLabelText(`${lines} added`)).toBeInTheDocument();
    expect(screen.getByLabelText("0 removed")).toBeInTheDocument();
  });

  it("lists errors with Fix and waypoint problems with Show, and holds Copy while there is an error", () => {
    const show = vi.fn();
    useEditorStore.getState().updateWaypoint(1, { x: 25.4 });
    render(<PathCodeMode active onShowProperties={show}
      issues={[{ id: "start", message: "Set a fixed start heading so autos can use this path.", waypoint: 0, soft: true }]} />);
    const problems = screen.getByTestId("path-problems");
    const rows = within(problems).getAllByRole("listitem");
    expect(within(rows[0]).getByRole("img", { name: "Error" })).toBeInTheDocument();
    expect(rows[0]).toHaveTextContent("off the field");
    expect(within(rows.at(-1)!).getByRole("img", { name: "Warning" })).toBeInTheDocument();
    expect(screen.getByRole("button", { name: "Copy" })).toBeDisabled();
    fireEvent.click(within(rows.at(-1)!).getByRole("button", { name: "Show" }));
    expect(useEditorStore.getState().selected).toBe(0);
    expect(show).toHaveBeenCalledOnce();
  });

  it("opens the command whose code name is missing from Fix", () => {
    const open = vi.spyOn(router, "openCommands").mockImplementation(() => {});
    render(<PathCodeMode active issues={[{ id: "cmd", message: "Intake has no C++ code name", waypoint: 1, path: "waypoints.1.events.0.name" }]} />);
    fireEvent.click(within(screen.getByTestId("path-problems")).getByRole("button", { name: "Fix" }));
    expect(open).toHaveBeenCalled();
  });

  it("shows the conflict banner only while Live update skips the file, and says it is waiting", () => {
    existing.value = { fileName: "TempoPaths.java", source: "" };
    const go = vi.spyOn(router, "navigate").mockImplementation(() => true);
    const view = render(<PathCodeMode issues={[]} active />);
    expect(screen.queryByTestId("sync-banner")).toBeNull();
    expect(screen.getByTestId("code-file")).not.toHaveTextContent("not written yet");
    act(() => {
      useCodeSyncStore.setState({ live: { autos: { enabled: true, scope: "" } }, status: { autos: { state: "blocked", message: "Conflict." } } });
      useReadBackStore.setState({ status: { autos: { state: "conflict", message: "Conflict.", file: "TempoPaths.java" } } });
    });
    view.rerender(<PathCodeMode issues={[]} active />);
    expect(screen.getByTestId("sync-banner")).toHaveTextContent("TempoPaths.java has a conflict, so Live update is skipping it.");
    expect(screen.getByTestId("code-file")).toHaveTextContent("not written yet");
    fireEvent.click(screen.getByRole("button", { name: "Resolve" }));
    expect(go).toHaveBeenCalledWith({ view: "code", id: "autos" });
  });

  it("marks the selected waypoint's lines with the accent bar", () => {
    render(<PathCodeMode issues={[]} active />);
    act(() => useEditorStore.getState().select(2));
    const marked = document.querySelectorAll(".source-editor__marked-line");
    expect(marked.length).toBeGreaterThan(0);
    expect([...marked].some((line) => line.textContent?.includes(".to(4.7, 5.05"))).toBe(true);
    expect(document.querySelector(".source-editor__active-line")).toBeNull();
  });
});
