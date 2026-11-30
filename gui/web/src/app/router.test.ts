import { beforeEach } from "vitest";
import { loadScreen, persistScreen, navigate, openCommands, openExtensions, openSensors } from "./router";
import { useEditorStore } from "../features/paths/pathEditorStore";
import { useBindingEditorStore } from "../features/bindings/bindingEditorStore";
import { screenFromHash } from "./screenTabs";

beforeEach(() => { localStorage.clear(); sessionStorage.clear(); delete (window as any).__TAURI__; useEditorStore.setState(useEditorStore.getInitialState(), true); });

test("loadScreen defaults to home", () => {
  expect(loadScreen()).toEqual({ view: "home" });
});

test("persistScreen + loadScreen round-trips within the window's session", () => {
  persistScreen({ view: "path", id: "p1" });
  expect(loadScreen()).toEqual({ view: "path", id: "p1" });
});

test("a screen saved by an earlier launch is not restored", () => {
  localStorage.setItem("tempo-screen", JSON.stringify({ view: "robot" }));
  expect(loadScreen()).toEqual({ view: "home" });
  persistScreen({ view: "code" });
  expect(localStorage.getItem("tempo-screen")).toBe(JSON.stringify({ view: "robot" }));
  expect(loadScreen()).toEqual({ view: "code" });
});

test("navigate updates the store and persists", () => {
  navigate({ view: "robot" });
  expect(useEditorStore.getState().screen).toEqual({ view: "robot" });
  expect(loadScreen()).toEqual({ view: "robot" });
});

test("navigation discards an unsaved creation session without persisting a draft", () => {
  useBindingEditorStore.getState().start("command");
  navigate({ view: "extensions", id: "ready" });
  expect(useBindingEditorStore.getState().creating).toBeNull();
  expect(loadScreen()).toEqual({ view: "extensions", id: "ready" });
});

test("loadScreen tolerates corrupt storage", () => {
  sessionStorage.setItem("tempo-screen", "{not json");
  expect(loadScreen()).toEqual({ view: "home" });
});

test.each([{ view: "theme" }, { view: "retired" }, null, { view: "path" }, { view: "commands", id: 4 }])(
  "loadScreen falls back to home for unavailable or invalid routes: %j", (saved) => {
    sessionStorage.setItem("tempo-screen", JSON.stringify(saved));
    expect(loadScreen()).toEqual({ view: "home" });
  },
);

test("library routes preserve focused stable IDs", () => {
  openCommands("command-a");
  expect(loadScreen()).toEqual({ view: "commands", id: "command-a" });
  openCommands();
  expect(loadScreen()).toEqual({ view: "commands" });
  openExtensions("intake");
  expect(loadScreen()).toEqual({ view: "extensions", id: "intake" });
  openExtensions();
  expect(loadScreen()).toEqual({ view: "extensions" });
  openSensors("sensor-a");
  expect(loadScreen()).toEqual({ view: "sensors", id: "sensor-a" });
  openSensors();
  expect(loadScreen()).toEqual({ view: "sensors" });
});

test.each([{ view: "fsm", id: "fsm-1" }, { view: "sensors", id: 4 }])(
  "a stored route to a screen the editor does not have loads as home: %j", (saved) => {
    sessionStorage.setItem("tempo-screen", JSON.stringify(saved));
    expect(loadScreen()).toEqual({ view: "home" });
  },
);

test("a stored path opened from an auto loads as that path alone", () => {
  sessionStorage.setItem("tempo-screen", JSON.stringify({ view: "path", id: "p1", fromAuto: "a1" }));
  expect(loadScreen()).toEqual({ view: "path", id: "p1" });
});

test("a reload opens a resumed auto afresh", () => {
  navigate({ view: "auto", id: "a1", resume: true });
  expect(useEditorStore.getState().screen).toEqual({ view: "auto", id: "a1", resume: true });
  expect(loadScreen()).toEqual({ view: "auto", id: "a1" });
});

test("Robot Code reopens on the section it showed", () => {
  persistScreen({ view: "code", id: "autos" });
  expect(loadScreen()).toEqual({ view: "code", id: "autos" });
  persistScreen({ view: "code" });
  expect(loadScreen()).toEqual({ view: "code" });
});

test("a footer link's address names its screen, and no other address names one", () => {
  expect(screenFromHash("#robot")).toEqual({ view: "robot" });
  expect(screenFromHash("#home")).toEqual({ view: "home" });
  expect(screenFromHash("#nowhere")).toBeNull();
  expect(screenFromHash("")).toBeNull();
});
