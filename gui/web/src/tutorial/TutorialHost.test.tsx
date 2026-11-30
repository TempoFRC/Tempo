import { act, cleanup, fireEvent, render, screen, waitFor } from "@testing-library/react";
import { afterEach, beforeEach, expect, it, vi } from "vitest";
import { TutorialHost } from "./TutorialHost";
import { withSourceLock } from "../features/sync/codeSync";
import { applyImportedConfig } from "../features/sync/configUpdates";
import { DEFAULT_ROBOT, useRobotStore } from "../features/robot/robotStore";
import { persistDisplayPreferences, useSettingsStore } from "../features/settings/settingsStore";
import { SCOPED_UNIT_CHOICES } from "../test/quantityDrafts";
import { setWorkspaceActivity, workspaceCurrent, workspaceGeneration, workspaceWritable } from "../workspace/activity";
import { enqueueBindingsPersistence } from "../features/bindings/bindingsStore";
import { save, settleWorkspaceWrites } from "../workspace/persist";
import { placement } from "../features/robotCode/where";

beforeEach(() => {
  setWorkspaceActivity("workspace");
  localStorage.clear();
  useSettingsStore.setState(useSettingsStore.getInitialState(), true);
  useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT) });
  // the settings store keeps the autos' file beside the homes; the test setup's homes come without it.
  const { defaultLang, robotCode } = useSettingsStore.getState();
  useSettingsStore.setState({ maxV: 1, maxA: 2, maxC: 3, codebaseFile: placement("autos", defaultLang, robotCode[defaultLang])?.path ?? "" });
});
afterEach(() => { cleanup(); vi.useRealTimers(); vi.unstubAllGlobals(); });

it.each([false, true])("persists every parent display choice during practice without saving suspended edits (desktop %s)", async (desktop) => {
  let saved = "";
  if (desktop) vi.stubGlobal("__TAURI__", { core: { invoke: vi.fn(async (command: string, args: { contents?: string }) => {
    if (command === "write_file") saved = args.contents!;
    if (command === "read_file") return saved;
  }) } });
  const view = render(<TutorialHost onClose={vi.fn()} />);
  await screen.findByTitle("Tempo practice lessons");
  act(() => useSettingsStore.getState().update({ maxV: 99 }));
  view.rerender(<TutorialHost onClose={vi.fn()} />);
  for (const preferences of SCOPED_UNIT_CHOICES) for (const simpleNames of [false, true]) {
    const chosen = { ...preferences, simpleNames };
    act(() => useSettingsStore.getState().update(chosen));
    await settleWorkspaceWrites();
    expect(JSON.parse(localStorage.getItem("tempo.settings.v2")!)).toMatchObject({ ...chosen, maxV: 1 });
    if (desktop) expect(JSON.parse(saved)).toMatchObject({ ...chosen, maxV: 1 });
  }
  const current = useSettingsStore.getState();
  view.unmount();
  useSettingsStore.setState(useSettingsStore.getInitialState(), true);
  await useSettingsStore.getState().hydrate();
  expect(useSettingsStore.getState()).toMatchObject({ units: current.units, robotUnits: current.robotUnits,
    simpleNames: current.simpleNames, maxV: 1 });
  const stored = localStorage.getItem("tempo.settings.v2");
  setWorkspaceActivity("practice");
  useSettingsStore.setState({ units: "m", simpleNames: false });
  persistDisplayPreferences(current);
  await settleWorkspaceWrites();
  expect(localStorage.getItem("tempo.settings.v2")).toBe(stored);
  if (desktop) expect(saved).toBe(stored);
  setWorkspaceActivity("workspace");
});

it("keeps settings from an import that finishes during lesson entry", async () => {
  let release!: () => void;
  const pending = new Promise<void>((resolve) => { release = resolve; });
  const importing = withSourceLock(async () => {
    await pending;
    useSettingsStore.getState().update({ maxV: 7 });
  });
  render(<TutorialHost onClose={vi.fn()} />);
  await act(async () => { release(); await importing; });
  await screen.findByTitle("Tempo practice lessons");
  act(() => useSettingsStore.getState().update({ units: "in" }));
  expect(JSON.parse(localStorage.getItem("tempo.settings.v2")!)).toMatchObject({ units: "in", maxV: 7 });
});

it.each(["loading", "failure"])("keeps the host Exit available during iframe %s and resumes the workspace", async (stage) => {
  const config = useRobotStore.getState().config;
  const view = render(<TutorialHost onClose={() => view.unmount()} />);
  const frame = await screen.findByTitle("Tempo practice lessons") as HTMLIFrameElement;
  expect(workspaceWritable()).toBe(false);
  if (stage === "failure") {
    fireEvent(window, new MessageEvent("message", { origin: location.origin, source: frame.contentWindow,
      data: { version: 1, type: "tempo-practice-failed" } }));
    expect(screen.getByRole("alert")).toHaveTextContent("practice editor could not load");
  } else expect(screen.getByRole("status")).toHaveTextContent("Loading the practice editor");
  fireEvent.click(screen.getByRole("button", { name: "Exit lesson" }));
  expect(workspaceWritable()).toBe(true);
  expect(useRobotStore.getState().config).toBe(config);
  expect(screen.queryByTitle("Tempo practice lessons")).toBeNull();
});

it("hands Exit to the mounted editor only after its authenticated ready message", async () => {
  render(<TutorialHost onClose={() => {}} />);
  const frame = await screen.findByTitle("Tempo practice lessons") as HTMLIFrameElement;
  const data = { version: 1, type: "tempo-practice-ready" };
  for (const message of [
    { source: window, origin: location.origin, data },
    { source: frame.contentWindow, origin: "https://other.example", data },
    { source: frame.contentWindow, origin: location.origin, data: { ...data, version: 2 } },
  ]) {
    fireEvent(window, new MessageEvent("message", message));
    expect(screen.getByRole("button", { name: "Exit lesson" })).toBeVisible();
  }
  fireEvent(window, new MessageEvent("message", { source: frame.contentWindow, origin: location.origin, data }));
  expect(screen.queryByRole("button", { name: "Exit lesson" })).toBeNull();
});

it.each([false, true])("waits for a configuration import and its recovery before suspending (save fails: %s)", async (fails) => {
  let release!: () => void;
  const gate = new Promise<void>((resolve) => { release = resolve; });
  const disk = new Map<string, string>();
  let first = true, failed = false;
  const invoke = vi.fn(async (_command: string, args: { path: string; contents: string }) => {
    if (first) { first = false; await gate; }
    if (fails && !failed && args.path === "tempo-settings-v2.json") {
      failed = true;
      throw new Error("Settings write failed");
    }
    disk.set(args.path, args.contents);
  });
  vi.stubGlobal("__TAURI__", { core: { invoke } });
  const generation = workspaceGeneration();
  const incoming = { config: { ...structuredClone(DEFAULT_ROBOT), mass: "60 kg" },
    defaults: { maxV: 2.5, maxA: 4.5, maxC: 7.5 }, range: { start: 0, end: 0 } };
  const importing = withSourceLock(() => applyImportedConfig(incoming, () => workspaceCurrent(generation)))
    .then(() => null, (error: Error) => error);
  await waitFor(() => expect(invoke).toHaveBeenCalledOnce());
  render(<TutorialHost onClose={() => {}} />);
  const writableWhileWaiting = workspaceWritable();
  expect(screen.queryByTitle("Tempo practice lessons")).toBeNull();
  let result: Error | null = null;
  await act(async () => { release(); result = await importing; });
  await screen.findByTitle("Tempo practice lessons");
  expect(writableWhileWaiting).toBe(true);
  if (fails) expect(result).toEqual(new Error("Settings write failed"));
  else expect(result).toBeNull();
  expect(workspaceWritable()).toBe(false);
  expect(JSON.parse(disk.get("tempo-robot-v3.json")!)).toEqual(useRobotStore.getState().config);
  expect(JSON.parse(disk.get("tempo-settings-v2.json")!)).toMatchObject({ maxV: useSettingsStore.getState().maxV });
  expect(localStorage.getItem("tempo.robot.v3")).toBe(disk.get("tempo-robot-v3.json"));
  expect(localStorage.getItem("tempo.settings.v2")).toBe(disk.get("tempo-settings-v2.json"));
});

it("cancels a pending lesson entry without changing the activity generation", async () => {
  let release!: () => void;
  const locked = withSourceLock(() => new Promise<void>((resolve) => { release = resolve; }));
  await waitFor(() => expect(release).toBeDefined());
  const generation = workspaceGeneration();
  const view = render(<TutorialHost onClose={() => {}} />);
  view.unmount();
  await act(async () => { release(); await locked; await withSourceLock(async () => {}); });
  expect(workspaceGeneration()).toBe(generation);
  expect(workspaceWritable()).toBe(true);
});

it.each(["exit", "timeout"])("releases both entry queues on %s while a native save remains unsettled", async (action) => {
  vi.useFakeTimers();
  let release!: () => void;
  // opening and closing the lesson answer at once; the workspace save stays pending.
  const invoke = vi.fn((command: string) => /practice/.test(command) ? Promise.resolve()
    : new Promise<void>((resolve) => { release = resolve; }));
  const saves = () => invoke.mock.calls.filter(([command]) => !/practice/.test(command));
  vi.stubGlobal("__TAURI__", { core: { invoke } });
  save("pending", "pending.json", { edit: 1 });
  await act(async () => {});
  const generation = workspaceGeneration();
  const view = render(<TutorialHost onClose={() => view.unmount()} />);
  await act(async () => {});
  const source = vi.fn(async () => {}), persistence = vi.fn(async () => {});
  const queuedSource = withSourceLock(source), queuedPersistence = enqueueBindingsPersistence(persistence);
  try {
    await act(async () => {});
    expect(saves()).toHaveLength(1);
    expect(source).not.toHaveBeenCalled();
    expect(persistence).not.toHaveBeenCalled();
    if (action === "exit") fireEvent.click(screen.getByRole("button", { name: "Exit lesson" }));
    else {
      await act(async () => { await vi.advanceTimersByTimeAsync(10_000); });
      expect(screen.getByRole("alert")).toHaveTextContent(/lesson cannot start until saving finishes/i);
    }
    await act(async () => {});
    expect(source).toHaveBeenCalledOnce();
    expect(persistence).toHaveBeenCalledOnce();
    expect(workspaceGeneration()).toBe(generation);
    expect(workspaceWritable()).toBe(true);
    expect(screen.queryByTitle("Tempo practice lessons")).toBeNull();
    await act(async () => { release(); await settleWorkspaceWrites(); });
    expect(screen.queryByTitle("Tempo practice lessons")).toBeNull();
  } finally {
    view.unmount();
    release();
    await Promise.all([queuedSource, queuedPersistence, settleWorkspaceWrites()]);
  }
});

it.each(["source", "persistence"])("times out while waiting for the %s queue without suspending later", async (queue) => {
  vi.useFakeTimers();
  let release!: () => void;
  const lock = queue === "source" ? withSourceLock : enqueueBindingsPersistence;
  const locked = lock(() => new Promise<void>((resolve) => { release = resolve; }));
  await act(async () => {});
  const generation = workspaceGeneration();
  const view = render(<TutorialHost onClose={() => view.unmount()} />);
  const source = vi.fn(async () => {});
  const queued = withSourceLock(source);
  try {
    await act(async () => { await vi.advanceTimersByTimeAsync(10_000); });
    expect(screen.getByRole("alert")).toHaveTextContent(/lesson cannot start until saving finishes/i);
    if (queue === "persistence") expect(source).toHaveBeenCalledOnce();
    await act(async () => { release(); await locked; await queued; await enqueueBindingsPersistence(async () => {}); });
    expect(workspaceGeneration()).toBe(generation);
    expect(screen.queryByTitle("Tempo practice lessons")).toBeNull();
  } finally {
    view.unmount();
    release();
    await locked;
    await queued;
  }
});

it.each([[true, "names=simple"], [false, "names=code"]] as const)("opens the practice frame in the workspace's names (Simple names %s)", async (simpleNames, query) => {
  useSettingsStore.setState({ simpleNames });
  const view = render(<TutorialHost onClose={() => view.unmount()} />);
  const frame = await screen.findByTitle("Tempo practice lessons") as HTMLIFrameElement;
  expect(new URL(frame.src).searchParams.get("names")).toBe(query.split("=")[1]);
  fireEvent.click(screen.getByRole("button", { name: "Exit lesson" }));
  useSettingsStore.setState({ simpleNames: false });
});

it("sends current preferences at startup and on every display change without reloading the frame", async () => {
  const view = render(<TutorialHost onClose={() => {}} />);
  const frame = await screen.findByTitle("Tempo practice lessons") as HTMLIFrameElement;
  const src = frame.src;
  const send = vi.spyOn(frame.contentWindow!, "postMessage");
  const request = () => fireEvent(window, new MessageEvent("message", { origin: location.origin, source: frame.contentWindow,
    data: { version: 1, type: "tempo-practice-preferences-request" } }));
  act(() => useSettingsStore.getState().update({ units: "in", simpleNames: true }));
  request();
  expect(send).toHaveBeenLastCalledWith({ type: "tempo-practice-preferences", version: 1,
    preferences: expect.stringContaining("lengthUnit=in") }, location.origin);
  for (const patch of [{ units: "m" }, { angularUnit: "deg" }, { massUnit: "lb" }, { speedUnit: "ft/s" },
    { accelerationUnit: "ft/s²" }, { robotUnits: { units: "in", angularUnit: "deg", massUnit: "kg", inertiaUnit: "lb·ft²" } },
    { robotUnits: "editor" }, { simpleNames: false }] as const) {
    send.mockClear();
    act(() => useSettingsStore.getState().update(patch));
    expect(send).toHaveBeenCalledOnce();
    expect(frame.src).toBe(src);
  }
  send.mockClear();
  act(() => useSettingsStore.getState().update({ team: "1234" }));
  expect(send).not.toHaveBeenCalled();
  view.unmount();
  act(() => useSettingsStore.getState().update({ units: "in" }));
  expect(send).not.toHaveBeenCalled();
});

it("opens the shell's lesson while mounted, then closes it and removes any practice project", async () => {
  const invoke = vi.fn(async () => {});
  vi.stubGlobal("__TAURI__", { core: { invoke } });
  const view = render(<TutorialHost onClose={() => {}} />);
  await waitFor(() => expect(invoke).toHaveBeenCalledWith("set_practice_lesson", { open: true }));
  expect(invoke).not.toHaveBeenCalledWith("remove_practice_project", undefined);
  view.unmount();
  expect(invoke).toHaveBeenCalledWith("set_practice_lesson", { open: false });
  expect(invoke).toHaveBeenCalledWith("remove_practice_project", undefined);
});
