import { codeValue, changeCode } from "../../test/codeView";
import { act, cleanup, render, screen, waitFor } from "@testing-library/react";
import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { createCodeFile, readCodeFile, writeCodeFile } from "./sourceFiles";
import { DRAFT_SYNC_WAIT, setLiveUpdate, updateFile, useCodeSync } from "./liveUpdate";
import { useCodeSyncStore } from "./syncStore";
import { draftHeld, onDraftReleased } from "./draftHold";
import { useProjectStore, type PathProject } from "../../workspace/projectStore";
import { useSettingsStore } from "../settings/settingsStore";
import { DEFAULT_ROBOT, useRobotStore } from "../robot/robotStore";
import { bindRobotConstant } from "../robot/constantBindings";
import { connectRobotConstants, disconnectRobotConstants, refreshRobotConstants, useConstantStore } from "../robot/constantStore";

import { useBindingsStore } from "../bindings/bindingsStore";
import { EMPTY_WORKSPACE_BINDINGS } from "../bindings/bindingsModel";
import { useEditorStore } from "../paths/pathEditorStore";
import { useAutoEditorStore } from "../autos/autoEditorStore";
import { PathCodeMode } from "../paths/PathCodeMode";
import { AutoCodeMode } from "../autos/AutoCodeMode";
import { insertedDestinations } from "../../test/destinations";

vi.mock("./sourceFiles", () => ({ readCodeFile: vi.fn(), writeCodeFile: vi.fn(), createCodeFile: vi.fn() }));
vi.mock("../../platform/tauriBridge", () => ({ isTauri: () => true, writeFile: vi.fn(), readFile: vi.fn(),
  invoke: vi.fn(async (command: string) => command === "list_code_files" ? Object.keys(files) : undefined) }));

const ROOT = "/robot", CONFIG = "frc/robot/TempoSetup.java", CONSTANTS = "src/main/java/frc/robot/Constants.java";
const constantsSource = (mass: number) => `package frc.robot;\npublic class Constants {\n  public static final double mass = ${mass};\n}`;
const PATH: PathProject = {
  id: "depot-run", name: "Depot Run", createdAt: 0, updatedAt: 0,
  waypoints: [{ x: 1, y: 1, heading: { fixedRad: 0 } }, { x: 3, y: 1, heading: { fixedRad: 0 } }],
  fieldLen: 16.541, fieldWid: 8.069, maxV: 4, maxA: 3, maxC: 8,
};
let files: Record<string, string>;

function Service() { useCodeSync(); return null; }

/** the page `id` open on screen: a path held open by its editor, or the auto screen. */
function openPage(page: "path" | "auto", id: string) {
  useEditorStore.getState().setScreen({ view: page, id });
  if (page === "path") useEditorStore.setState({ pathId: id, openPathId: id });
}

const realSetInterval = globalThis.setInterval;
beforeEach(() => {
  vi.clearAllMocks(); localStorage.clear();
  // the one-second source polls stay off, so what applies a waiting update is the draft's release.
  vi.spyOn(globalThis, "setInterval").mockImplementation(((handler: TimerHandler, ms?: number, ...args: unknown[]) =>
    ms === 1000 ? 0 : realSetInterval(handler, ms, ...args)) as typeof setInterval);
  files = {};
  vi.mocked(readCodeFile).mockImplementation(async (_root, path) => {
    if (!(path in files)) throw new Error(`No file ${path}`);
    return files[path];
  });
  vi.mocked(writeCodeFile).mockImplementation(async (_root, path, expected, contents) => {
    if (files[path] !== expected) throw new Error("Source changed");
    const changed = files[path] !== contents;
    files[path] = contents;
    return { changed, backupPath: null };
  });
  vi.mocked(createCodeFile).mockImplementation(async (_root, path, contents) => {
    if (path in files) throw new Error("File exists");
    files[path] = contents;
    return { changed: true, backupPath: null };
  });
  useProjectStore.setState({ paths: { [PATH.id]: PATH }, autos: {}, hydrated: true });
  useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT), hydrated: true });
  useSettingsStore.setState({ ...useSettingsStore.getInitialState(), robotCode: insertedDestinations() }, true);
  useSettingsStore.setState({ defaultLang: "java", codebaseDir: ROOT, codebaseFile: "Autos.java", wpilibYear: "2026" });
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  useAutoEditorStore.setState(useAutoEditorStore.getInitialState(), true);
  useBindingsStore.setState({ bindings: structuredClone(EMPTY_WORKSPACE_BINDINGS), replacementPending: false, recoveryRequired: false, migrationError: null, hydrated: true });
  useCodeSyncStore.setState({ master: true, live: {}, status: {}, pending: {} });
  disconnectRobotConstants();
});
afterEach(() => { cleanup(); vi.restoreAllMocks(); });

// the path or the auto open in its Code view beside the background service,
// with a draft that does not parse.
async function openBrokenDraft(page: "path" | "auto") {
  render(<Service />);
  let view;
  if (page === "path") {
    act(() => {
      useEditorStore.getState().loadProject(PATH);
      useEditorStore.getState().setScreen({ view: "path", id: PATH.id });
      useEditorStore.getState().setOpenPath(PATH.id);
    });
    view = render(<PathCodeMode issues={[]} active />);
  } else {
    const auto = useProjectStore.getState().newAuto("Depot Sweep");
    useProjectStore.getState().updateAuto(auto.id, {
      root: { kind: "group", id: "root", type: "sequence", children: [{ kind: "composer", id: "s1", composerId: PATH.id }] },
    });
    act(() => {
      useAutoEditorStore.getState().loadAuto(auto.id);
      useEditorStore.getState().setScreen({ view: "auto", id: auto.id });
    });
    view = render(<AutoCodeMode issues={[]} active />);
  }
  const code = screen.getByLabelText(page === "path" ? "path code" : / code, editable$/) as HTMLElement;
  const valid = codeValue(code);
  const broken = page === "path" ? `${valid}\n.invalidCall(` : valid.replace(".drive(depotRun)", ".drive(missingPath)");
  changeCode(code, broken);
  await waitFor(() => expect(screen.getByRole("alert")).toBeInTheDocument());
  expect(draftHeld()).toBe(true);
  return { code, valid, broken, view };
}

describe("draftHeld", () => {
  it.each(["path", "auto"] as const)("follows the %s screen's Code view, and reports its release", (page) => {
    const released = vi.fn();
    const stop = onDraftReleased(released);
    const store = page === "path" ? useEditorStore.getState() : useAutoEditorStore.getState();
    act(() => useEditorStore.getState().setScreen({ view: page === "path" ? "auto" : "path", id: "other" }));
    act(() => store.setCodeBlocked(true));
    expect(draftHeld()).toBe(false);
    act(() => openPage(page, "open"));
    expect(draftHeld()).toBe(true);
    expect(released).not.toHaveBeenCalled();
    act(() => store.setCodeBlocked(false));
    expect(draftHeld()).toBe(false);
    expect(released).toHaveBeenCalledOnce();
    stop();
  });

  it("follows a path open outside the Paths page, beside the auto's draft", () => {
    const released = vi.fn();
    const stop = onDraftReleased(released);
    act(() => openPage("auto", "open"));
    act(() => useEditorStore.getState().setCodeBlocked(true));
    expect(draftHeld()).toBe(false);
    act(() => useEditorStore.setState({ pathId: "route", openPathId: "route" }));
    expect(draftHeld()).toBe(true);
    // the path closes while its draft still does not parse: nothing holds any more.
    act(() => useEditorStore.getState().setOpenPath(null));
    expect(draftHeld()).toBe(false);
    expect(released).toHaveBeenCalledOnce();
    stop();
  });
});

describe("robot configuration read-back while a draft does not parse", () => {
  // robot configuration written to the setup file, with Live update on.
  async function connectConfig() {
    useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT), mass: "62 kg" } });
    // the setup file in the robot's package: a Java setup file in no package is refused.
    useSettingsStore.getState().update({ robotCode: insertedDestinations() });
    await act(async () => { await setLiveUpdate("setup", true); });
    expect(files[CONFIG]).toContain(".withMass(62)");
    expect(useCodeSyncStore.getState().live.setup?.enabled).toBe(true);
  }

  it.each(["path", "auto"] as const)("waits for the %s draft to parse, then imports the source's change", async (page) => {
    await connectConfig();
    const { code, valid, broken } = await openBrokenDraft(page);
    const limits = () => { const { maxV, maxA, maxC } = useSettingsStore.getState(); return { maxV, maxA, maxC }; };
    const before = limits();
    // an IDE edit to the configuration, which the sync would import.
    files[CONFIG] = files[CONFIG].replace(".withMass(62)", ".withMass(68)");
    await act(async () => { await updateFile("setup"); });
    expect(useRobotStore.getState().config.mass).toBe("62 kg");
    expect(limits()).toEqual(before);
    // a wait, not a fault: the app's sync notice stays off.
    expect(useCodeSyncStore.getState().status.setup).toEqual({ state: "pending", message: DRAFT_SYNC_WAIT });
    expect(codeValue(code)).toBe(broken);
    expect(screen.getByRole("alert")).toBeInTheDocument();
    // the draft parses, and the background service applies the waiting change.
    changeCode(code, valid);
    await waitFor(() => expect(useRobotStore.getState().config.mass).toBe("68 kg"), { timeout: 4000 });
    expect(draftHeld()).toBe(false);
  });

  it.each(["path", "auto"] as const)("keeps sync blocked while the invalid %s draft is hidden and releases only after repair", async (page) => {
    await connectConfig();
    const { code, valid, broken, view } = await openBrokenDraft(page);
    const released = vi.fn();
    const stop = onDraftReleased(released);
    try {
      const mode = (active: boolean) => page === "path" ? <PathCodeMode issues={[]} active={active} /> : <AutoCodeMode issues={[]} active={active} />;
      view.rerender(mode(false));
      expect(draftHeld()).toBe(true);
      files[CONFIG] = files[CONFIG].replace(".withMass(62)", ".withMass(68)");
      await act(async () => { await updateFile("setup"); });
      expect(useRobotStore.getState().config.mass).toBe("62 kg");
      expect(useCodeSyncStore.getState().status.setup).toEqual({ state: "pending", message: DRAFT_SYNC_WAIT });
      expect(codeValue(code)).toBe(broken);
      view.rerender(mode(true));
      changeCode(code, broken + "more");
      await waitFor(() => expect((page === "path" ? useEditorStore : useAutoEditorStore).getState().codeInvalid).toBe(true));
      expect(released).not.toHaveBeenCalled();
      changeCode(code, valid);
      await waitFor(() => expect(useRobotStore.getState().config.mass).toBe("68 kg"), { timeout: 4000 });
      expect(released).toHaveBeenCalledOnce();
    } finally { stop(); }
  });

  it.each(["path", "auto"] as const)("waits when a %s draft starts between the second read and the import, then imports", async (page) => {
    await connectConfig();
    const store = page === "path" ? useEditorStore : useAutoEditorStore;
    act(() => openPage(page, "open"));
    render(<Service />);
    files[CONFIG] = files[CONFIG].replace(".withMass(62)", ".withMass(68)");
    // the import reads the file twice; a draft starts during the second read.
    const read = vi.mocked(readCodeFile).getMockImplementation()!;
    let reads = 0;
    vi.mocked(readCodeFile).mockImplementation(async (root, path) => {
      const text = await read(root, path);
      if (path === CONFIG && ++reads === 2) act(() => store.getState().setCodeBlocked(true));
      return text;
    });
    await act(async () => { await updateFile("setup"); });
    expect(reads).toBe(2);
    expect(useRobotStore.getState().config.mass).toBe("62 kg");
    // a wait, not a fault: the app's sync notice stays off.
    expect(useCodeSyncStore.getState().status.setup).toEqual({ state: "pending", message: DRAFT_SYNC_WAIT });
    // the release runs the import again.
    act(() => store.getState().setCodeBlocked(false));
    await waitFor(() => expect(useRobotStore.getState().config.mass).toBe("68 kg"), { timeout: 4000 });
    expect(useCodeSyncStore.getState().status.setup?.state).toBe("synced");
  });
});

describe("robot constants refresh while a draft does not parse", () => {
  async function bindMass() {
    files[CONSTANTS] = constantsSource(54);
    await act(async () => { await connectRobotConstants({ root: ROOT, path: CONSTANTS }); });
    act(() => useRobotStore.getState().setRobot((cfg) => bindRobotConstant(cfg, "mass", { expression: "frc.robot.Constants.mass", value: 54 })));
    await act(async () => { await refreshRobotConstants(); });
    expect(useRobotStore.getState().config.constantBindings?.mass?.value).toBe(54);
  }

  it.each(["path", "auto"] as const)("waits for the %s draft to parse, then applies the new value", async (page) => {
    await bindMass();
    const { code, valid, broken } = await openBrokenDraft(page);
    const config = useRobotStore.getState().config;
    // an IDE edit to the bound constant, which the refresh would apply.
    files[CONSTANTS] = constantsSource(60);
    await act(async () => { await refreshRobotConstants(); });
    expect(useRobotStore.getState().config).toBe(config);
    expect(useConstantStore.getState().error).toBeNull();
    expect(codeValue(code)).toBe(broken);
    expect(screen.getByRole("alert")).toBeInTheDocument();
    // the draft parses, and the refresh applies the waiting value.
    changeCode(code, valid);
    await waitFor(() => expect(useRobotStore.getState().config.mass).toBe("60 kg"), { timeout: 4000 });
  });

  it.each(["path", "auto"] as const)("applies the waiting value when the %s draft is dropped", async (page) => {
    await bindMass();
    const { view } = await openBrokenDraft(page);
    files[CONSTANTS] = constantsSource(60);
    await act(async () => { await refreshRobotConstants(); });
    expect(useRobotStore.getState().config.mass).not.toBe("60 kg");
    // leaving Code mode drops the draft; the service stays.
    view.unmount();
    expect(draftHeld()).toBe(false);
    await waitFor(() => expect(useRobotStore.getState().config.mass).toBe("60 kg"), { timeout: 4000 });
  });
});
