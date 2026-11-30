import { act, cleanup, fireEvent, render, screen } from "@testing-library/react";
import { afterEach, beforeEach, expect, it, vi } from "vitest";
import { useSettingsStore } from "../features/settings/settingsStore";
import { UnitSettings } from "../features/settings/UnitSettings";
import { GeneralSettings } from "../features/settings/GeneralSettings";
import { useEditorStore } from "../features/paths/pathEditorStore";
import { SCOPED_UNIT_CHOICES } from "../test/quantityDrafts";
import { setWorkspaceActivity } from "../workspace/activity";
import { applyPracticePreferences, followPracticePreferences, practicePreferencesQuery } from "./practicePreferences";
import { capturePractice, decodePractice, restorePractice, seedPractice } from "./practiceWorkspace";
import { LESSONS, seedPath } from "./lessons";
import { decodeProgress, PROGRESS_KEY } from "./progress";
import { TutorialRuntime } from "./runtime";
import { Coach } from "./Coach";
import { typeQuantity } from "./stepModel";
import { NumberField } from "../components/form/NumberField";
import { LenField, MassField } from "../components/form/Controls";
import { MeasurementScope } from "../units/useMeasurements";

const displayKeys = ["units", "angularUnit", "massUnit", "speedUnit", "accelerationUnit", "robotUnits", "simpleNames", "packEditorUnit"];
const oldPreferences = { units: "in", angularUnit: "deg", massUnit: "lb", speedUnit: "ft/s", accelerationUnit: "ft/s²",
  robotUnits: "editor", simpleNames: false, packEditorUnit: "in" } as const;
const planner = { init: vi.fn(), parsePack: vi.fn(), loadPack: vi.fn(), planPreview: vi.fn(), planRouted: vi.fn() };
beforeEach(() => {
  localStorage.clear();
  setWorkspaceActivity("practice");
  useSettingsStore.setState(useSettingsStore.getInitialState(), true);
});
afterEach(() => { cleanup(); vi.restoreAllMocks(); vi.unstubAllGlobals(); setWorkspaceActivity("workspace"); });

it("accepts live preferences only from the same-origin parent and releases the listener", async () => {
  const parent = { postMessage: vi.fn() };
  vi.stubGlobal("parent", parent);
  const bridge = followPracticePreferences();
  const ready = vi.fn();
  void bridge.ready.then(ready);
  expect(parent.postMessage).toHaveBeenCalledWith({ type: "tempo-practice-preferences-request", version: 1 }, location.origin);
  const data = { type: "tempo-practice-preferences", version: 1, preferences: practicePreferencesQuery(oldPreferences) };
  for (const invalid of [
    { source: window, origin: location.origin, data },
    { source: parent, origin: "https://other.example", data },
    { source: parent, origin: location.origin, data: { ...data, version: 2 } },
    { source: parent, origin: location.origin, data: { ...data, preferences: {} } },
  ]) fireEvent(window, new MessageEvent("message", invalid as MessageEventInit));
  await Promise.resolve();
  expect(ready).not.toHaveBeenCalled();
  expect(useSettingsStore.getState().units).toBe("m");
  fireEvent(window, new MessageEvent("message", { source: parent as unknown as Window, origin: location.origin, data }));
  await bridge.ready;
  expect(useSettingsStore.getState()).toMatchObject(oldPreferences);
  const current = practicePreferencesQuery({ ...oldPreferences, units: "m", simpleNames: true });
  fireEvent(window, new MessageEvent("message", { source: parent as unknown as Window, origin: location.origin,
    data: { ...data, preferences: current } }));
  expect(useSettingsStore.getState()).toMatchObject({ units: "m", simpleNames: true });
  bridge.dispose();
  fireEvent(window, new MessageEvent("message", { source: parent as unknown as Window, origin: location.origin, data }));
  expect(useSettingsStore.getState()).toMatchObject({ units: "m", simpleNames: true });
});

it("keeps current preferences through every hydration, reset and legacy restore order", async () => {
  seedPractice(seedPath("draw-route"), "draw-route");
  const legacy = { ...capturePractice(), settings: { ...capturePractice().settings, ...oldPreferences } };
  const operations = {
    hydrate: () => useSettingsStore.getState().hydrate(),
    reset: () => seedPractice(seedPath("draw-route"), "draw-route"),
    restore: () => restorePractice(legacy),
  };
  const orders = [["hydrate", "reset", "restore"], ["hydrate", "restore", "reset"], ["reset", "hydrate", "restore"],
    ["reset", "restore", "hydrate"], ["restore", "hydrate", "reset"], ["restore", "reset", "hydrate"]] as const;
  localStorage.setItem("tempo.settings.v2", JSON.stringify(oldPreferences));
  for (const preferences of SCOPED_UNIT_CHOICES) for (const order of orders) for (const simpleNames of [false, true]) {
    const current = { ...preferences, simpleNames };
    applyPracticePreferences(practicePreferencesQuery(current));
    for (const operation of order) {
      await operations[operation]();
      expect(useSettingsStore.getState(), `${JSON.stringify(current)}: ${order.join(",")}/${operation}`).toMatchObject(current);
    }
    for (const key of displayKeys) {
      expect(capturePractice().settings).not.toHaveProperty(key);
      expect(decodePractice(legacy)!.settings).not.toHaveProperty(key);
    }
  }
});

it("discards a hydration read that finishes after the realm enters practice", async () => {
  setWorkspaceActivity("workspace");
  let finish!: (value: string) => void;
  vi.stubGlobal("__TAURI__", { core: { invoke: vi.fn(() => new Promise<string>((resolve) => { finish = resolve; })) } });
  const pending = useSettingsStore.getState().hydrate();
  setWorkspaceActivity("practice");
  const current = { ...oldPreferences, units: "m", angularUnit: "rad", simpleNames: true } as const;
  applyPracticePreferences(practicePreferencesQuery(current));
  finish(JSON.stringify(oldPreferences));
  await pending;
  expect(useSettingsStore.getState()).toMatchObject({ ...current, packEditorUnit: "m", hydrated: true });
});

it("migrates saved preferences out of resume and Back history without losing authored edits", () => {
  const runtime = new TutorialRuntime(planner);
  runtime.open("draw-route");
  useEditorStore.getState().moveWaypoint(1, 10, 6);
  runtime.dispose();
  const saved = JSON.parse(localStorage.getItem(PROGRESS_KEY)!);
  const record = saved.lessons["draw-route"];
  Object.assign(record.workspace.settings, oldPreferences);
  record.stepUndo = [{ id: LESSONS[1].steps[0].id, changes: [
    { path: ["workspace", "settings"], value: { ...record.workspace.settings, simpleNames: true } },
    { path: ["workspace", "bundle", "paths", "tutorial-route", "name"], value: "Earlier route" },
  ] }];
  const migrated = decodeProgress(JSON.stringify(saved));
  for (const key of displayKeys) expect(JSON.stringify(migrated)).not.toContain(`"${key}"`);
  localStorage.setItem(PROGRESS_KEY, JSON.stringify(saved));
  applyPracticePreferences(practicePreferencesQuery({ ...oldPreferences, units: "m", simpleNames: true }));
  const resumed = new TutorialRuntime(planner);
  try {
    resumed.open("draw-route");
    expect(useEditorStore.getState().waypoints[1].x).toBe(10);
    expect(useSettingsStore.getState()).toMatchObject({ units: "m", simpleNames: true });
    for (const key of displayKeys) expect(JSON.stringify(resumed.progress.value)).not.toContain(`"${key}"`);
    expect(migrated.lessons["draw-route"].stepUndo?.[0].changes).toEqual([
      { path: ["workspace", "bundle", "paths", "tutorial-route", "name"], value: "Earlier route" },
    ]);
  } finally { resumed.dispose(); }
});

it("disables practice unit and naming controls with directions to the main Settings", () => {
  render(<><GeneralSettings /><UnitSettings /></>);
  for (const group of screen.getAllByRole("radiogroup").filter((element) => element.getAttribute("aria-label")?.endsWith(" units")))
    for (const radio of group.querySelectorAll("button")) expect(radio).toBeDisabled();
  expect(screen.getByRole("switch", { name: "Same units as paths" })).toBeDisabled();
  expect(screen.getByRole("switch", { name: "Simple names" })).toBeDisabled();
  expect(screen.getByText(/Exit the lesson to change them in Settings/)).toBeVisible();
});

it("ignores local display changes while allowing lesson settings and dimension edits", () => {
  const current = practicePreferencesQuery(useSettingsStore.getState());
  useSettingsStore.getState().update({ ...oldPreferences, maxV: 2.5 });
  useSettingsStore.getState().updateUnits("robot", { units: "in" });
  useSettingsStore.getState().setRobotUnitsLinked(false);
  expect(practicePreferencesQuery(useSettingsStore.getState())).toBe(current);
  expect(useSettingsStore.getState().maxV).toBe(2.5);
  render(<><LenField ariaLabel="Length" value="0.7 m" defaultUnit="m" onChange={() => {}} />
    <MassField ariaLabel="Mass" value="55 kg" defaultUnit="kg" onChange={() => {}} /></>);
  fireEvent.click(screen.getByRole("combobox", { name: "Length unit" }));
  expect(screen.getByRole("option", { name: "in" })).toHaveAttribute("aria-disabled", "true");
  fireEvent.keyDown(screen.getByRole("combobox", { name: "Length unit" }), { key: "Escape" });
  fireEvent.click(screen.getByRole("combobox", { name: "Mass unit" }));
  expect(screen.getByRole("option", { name: "lb" })).toHaveAttribute("aria-disabled", "true");
});

it.each(["m", "deg", "kg", "m/s", "m/s²", "kg·m²"])("reformats the open coach, %s field and target quantity on parent updates", (unit) => {
  const runtime = new TutorialRuntime(planner);
  const parent = { postMessage: vi.fn() };
  vi.stubGlobal("parent", parent);
  const bridge = followPracticePreferences();
  runtime.open("draw-route");
  const authored = typeQuantity(unit, "live", "Enter {value} in {heading.facing}.", '[aria-label="Value"]', 9.5, { screen: "home", unitsScope: "robot" });
  runtime.state.setState((state) => ({ lesson: { ...LESSONS[1], steps: [authored] }, record: { ...state.record!, stepId: "live" } }));
  render(<><MeasurementScope value="robot"><NumberField ariaLabel="Value" value={1} si={unit} onChange={() => {}} /></MeasurementScope>
    <Coach runtime={runtime} /></>);
  const update = (preferences: Parameters<typeof practicePreferencesQuery>[0]) => act(() => {
    fireEvent(window, new MessageEvent("message", { source: parent as unknown as Window, origin: location.origin,
      data: { type: "tempo-practice-preferences", version: 1, preferences: practicePreferencesQuery(preferences) } }));
  });
  try {
    update({ ...oldPreferences, robotUnits: { ...oldPreferences, inertiaUnit: "lb·ft²" } });
    const heading = screen.getByRole("heading").textContent;
    const field = (screen.getByRole("textbox", { name: "Value" }) as HTMLInputElement).value;
    const target = document.querySelector(".tutorial-coach")!.getAttribute("data-action");
    expect(heading).toMatch(/Aim target/);
    update({ units: "m", angularUnit: "rad", massUnit: "kg", speedUnit: "m/s", accelerationUnit: "m/s²", robotUnits: "editor", simpleNames: true });
    expect(screen.getByRole("heading")).toHaveTextContent(/Facing/);
    expect(screen.getByRole("heading").textContent).not.toBe(heading);
    expect((screen.getByRole("textbox", { name: "Value" }) as HTMLInputElement).value).not.toBe(field);
    expect(document.querySelector(".tutorial-coach")!.getAttribute("data-action")).not.toBe(target);
    expect(runtime.state.getState().record!.stepId).toBe("live");
  } finally { cleanup(); bridge.dispose(); runtime.dispose(); }
});
