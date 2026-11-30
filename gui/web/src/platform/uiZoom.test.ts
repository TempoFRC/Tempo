import { afterEach, beforeEach, vi } from "vitest";
import { MAX_ZOOM, MIN_ZOOM, installZoomControls, stepZoom, useUiZoomStore, wheelSteps, zoomPercent, zoomShortcut } from "./uiZoom";

const key = (init: Partial<KeyboardEvent>) => ({ key: "", code: "", ctrlKey: false, metaKey: false, altKey: false, ...init });

let invoke: ReturnType<typeof vi.fn>;
let teardown: () => void = () => {};

beforeEach(() => {
  useUiZoomStore.setState(useUiZoomStore.getInitialState(), true);
  invoke = vi.fn(async (cmd: string, args?: { level?: number }) => (cmd === "ui_zoom" ? 1.25 : args?.level));
});
afterEach(() => {
  teardown();
  teardown = () => {};
  vi.unstubAllGlobals();
});

const desktop = () => vi.stubGlobal("__TAURI__", { core: { invoke } });
const settle = () => new Promise((resolve) => setTimeout(resolve, 0));

test("levels step through the browser's list and stop at either end", () => {
  expect(stepZoom(1, 1)).toBe(1.1);
  expect(stepZoom(1, -1)).toBe(0.9);
  expect(stepZoom(1.2, 1)).toBe(1.25);
  expect(stepZoom(1.2, -1)).toBe(1.1);
  expect(stepZoom(MAX_ZOOM, 1)).toBe(MAX_ZOOM);
  expect(stepZoom(MIN_ZOOM, -1)).toBe(MIN_ZOOM);
  expect(zoomPercent(0.67)).toBe("67%");
});

test.each([
  [{ key: "=", ctrlKey: true }, "in"],
  [{ key: "+", ctrlKey: true }, "in"],
  [{ key: "+", code: "NumpadAdd", ctrlKey: true }, "in"],
  [{ key: "-", ctrlKey: true }, "out"],
  [{ key: "_", ctrlKey: true }, "out"],
  [{ key: "-", code: "NumpadSubtract", ctrlKey: true }, "out"],
  [{ key: "0", ctrlKey: true }, "reset"],
  [{ key: "Insert", code: "Numpad0", ctrlKey: true }, "reset"],
  [{ key: "=" }, null],
  [{ key: "=", ctrlKey: true, altKey: true }, null],
  [{ key: "=", metaKey: true }, null],
  [{ key: "z", ctrlKey: true }, null],
] as const)("%o on Linux and Windows zooms %s", (press, action) => {
  expect(zoomShortcut(key(press), false)).toBe(action);
});

test("macOS zooms with Cmd, not Ctrl", () => {
  expect(zoomShortcut(key({ key: "=", metaKey: true }), true)).toBe("in");
  expect(zoomShortcut(key({ key: "=", ctrlKey: true }), true)).toBeNull();
});

test("wheel travel completes a step per notch, wheel up zooming in", () => {
  expect(wheelSteps(-40)).toEqual({ steps: 1, rest: 0 });
  expect(wheelSteps(100)).toEqual({ steps: -2, rest: 20 });
  expect(wheelSteps(10)).toEqual({ steps: 0, rest: 10 });
});

test("the browser build installs nothing and leaves zoom keys to the browser", () => {
  teardown = installZoomControls(window, false);
  const event = new KeyboardEvent("keydown", { key: "=", ctrlKey: true, cancelable: true });
  window.dispatchEvent(event);
  expect(event.defaultPrevented).toBe(false);
  const wheel = new WheelEvent("wheel", { deltaY: -40, ctrlKey: true, cancelable: true });
  window.dispatchEvent(wheel);
  expect(wheel.defaultPrevented).toBe(false);
  expect(useUiZoomStore.getState().available).toBe(false);
});

test("the desktop app restores the stored level and stores each change", async () => {
  desktop();
  teardown = installZoomControls(window, false);
  await settle();
  expect(invoke).toHaveBeenCalledWith("ui_zoom");
  expect(useUiZoomStore.getState()).toMatchObject({ available: true, level: 1.25 });

  const event = new KeyboardEvent("keydown", { key: "=", ctrlKey: true, cancelable: true });
  window.dispatchEvent(event);
  await settle();
  expect(event.defaultPrevented).toBe(true);
  expect(invoke).toHaveBeenLastCalledWith("set_ui_zoom", { level: 1.5 });
  expect(useUiZoomStore.getState().level).toBe(1.5);

  window.dispatchEvent(new KeyboardEvent("keydown", { key: "0", ctrlKey: true, cancelable: true }));
  await settle();
  expect(invoke).toHaveBeenLastCalledWith("set_ui_zoom", { level: 1 });
});

test("a key a handler already consumed does not zoom", async () => {
  desktop();
  teardown = installZoomControls(window, false);
  await settle();
  invoke.mockClear();
  const input = document.createElement("input");
  document.body.appendChild(input);
  input.addEventListener("keydown", (e) => e.preventDefault());
  input.dispatchEvent(new KeyboardEvent("keydown", { key: "=", ctrlKey: true, cancelable: true, bubbles: true }));
  await settle();
  expect(invoke).not.toHaveBeenCalled();
  input.remove();
});

test("Ctrl+wheel zooms the page except where a handler zooms its own view", async () => {
  desktop();
  teardown = installZoomControls(window, false);
  await settle();
  const page = document.createElement("div");
  const field = document.createElement("canvas");
  field.addEventListener("wheel", (e) => e.preventDefault());
  document.body.append(page, field);

  const over = (el: Element, init: WheelEventInit) => {
    const e = new WheelEvent("wheel", { cancelable: true, bubbles: true, ctrlKey: true, ...init });
    el.dispatchEvent(e);
    return e;
  };

  invoke.mockClear();
  expect(over(field, { deltaY: -40 }).defaultPrevented).toBe(true);
  await settle();
  expect(invoke).not.toHaveBeenCalled();
  expect(useUiZoomStore.getState().level).toBe(1.25);

  over(page, { deltaY: -40 });
  await settle();
  expect(useUiZoomStore.getState().level).toBe(1.5);

  // a plain wheel scrolls.
  expect(over(page, { deltaY: -40, ctrlKey: false }).defaultPrevented).toBe(false);
  page.remove(); field.remove();
});

test("one gesture's travel steps once per notch after its first event", async () => {
  desktop();
  teardown = installZoomControls(window, false);
  await settle();
  useUiZoomStore.setState({ level: 1 });
  // jsdom stamps events with the time they are created, so one burst is one gesture.
  for (let i = 0; i < 5; i++) window.dispatchEvent(new WheelEvent("wheel", { deltaY: 8, ctrlKey: true, cancelable: true }));
  await settle();
  // first event: one step at once; the next 32 px do not complete another.
  expect(useUiZoomStore.getState().level).toBe(0.9);
  window.dispatchEvent(new WheelEvent("wheel", { deltaY: 8, ctrlKey: true, cancelable: true }));
  await settle();
  expect(useUiZoomStore.getState().level).toBe(0.8);
});

test("the store clamps and follows the level the shell applied", async () => {
  desktop();
  invoke.mockImplementation(async (cmd: string) => (cmd === "set_ui_zoom" ? 2 : 1));
  await useUiZoomStore.getState().hydrate();
  await useUiZoomStore.getState().setLevel(1.75);
  expect(useUiZoomStore.getState().level).toBe(2);
  await useUiZoomStore.getState().setLevel(99);
  expect(invoke).toHaveBeenLastCalledWith("set_ui_zoom", { level: MAX_ZOOM });
});

test("quick zooms end at the last level asked for, whenever the shell answers", async () => {
  desktop();
  await useUiZoomStore.getState().hydrate();
  useUiZoomStore.setState({ level: 1 });
  const answers: Array<() => void> = [];
  invoke.mockImplementation((cmd: string, args?: { level?: number }) =>
    cmd === "set_ui_zoom" ? new Promise((resolve) => answers.push(() => resolve(args?.level))) : Promise.resolve(1));

  void useUiZoomStore.getState().zoom("in");
  void useUiZoomStore.getState().zoom("in");
  answers.shift()!(); // the first answer (1.1) lands between the inputs.
  await settle();
  void useUiZoomStore.getState().zoom("in");
  expect(useUiZoomStore.getState().level).toBe(1.5);
  while (answers.length) { answers.shift()!(); await settle(); }
  expect(useUiZoomStore.getState().level).toBe(1.5);
  expect(invoke).toHaveBeenLastCalledWith("set_ui_zoom", { level: 1.5 });
  // one call at a time: 1.25 waited for the answer to 1.1, and 1.5 for 1.25.
  expect(invoke.mock.calls.filter(([cmd]) => cmd === "set_ui_zoom").map(([, a]) => a.level)).toEqual([1.1, 1.25, 1.5]);
});

test("only the newest waiting level is sent", async () => {
  desktop();
  await useUiZoomStore.getState().hydrate();
  useUiZoomStore.setState({ level: 1 });
  const answers: Array<() => void> = [];
  invoke.mockImplementation((cmd: string, args?: { level?: number }) =>
    cmd === "set_ui_zoom" ? new Promise((resolve) => answers.push(() => resolve(args?.level))) : Promise.resolve(1));
  for (let i = 0; i < 3; i++) void useUiZoomStore.getState().zoom("in");
  while (answers.length) { answers.shift()!(); await settle(); }
  expect(invoke.mock.calls.filter(([cmd]) => cmd === "set_ui_zoom").map(([, a]) => a.level)).toEqual([1.1, 1.5]);
  expect(useUiZoomStore.getState().level).toBe(1.5);
});

test("a zoom made while the stored level loads is not overwritten by it", async () => {
  desktop();
  let answer: (level: number) => void = () => {};
  invoke.mockImplementation((cmd: string, args?: { level?: number }) =>
    cmd === "ui_zoom" ? new Promise((resolve) => { answer = resolve; }) : Promise.resolve(args?.level));
  const hydrating = useUiZoomStore.getState().hydrate();
  await useUiZoomStore.getState().zoom("in");
  answer(2);
  await hydrating;
  expect(useUiZoomStore.getState().level).toBe(1.1);
});
