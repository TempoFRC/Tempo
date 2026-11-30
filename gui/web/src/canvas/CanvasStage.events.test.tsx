import { act, cleanup, fireEvent, render } from "@testing-library/react";
import { afterEach, beforeEach, expect, it, vi } from "vitest";
import { CanvasStage } from "./CanvasStage";
import { drawFieldBackdrop } from "./field/fieldRender";
import { drawEventMarks, fieldBoxPx } from "./path/routeEventArt";
import { drawStartFlag } from "./path/startFlag";
import { useEditorStore } from "../features/paths/pathEditorStore";
import { useProjectStore } from "../workspace/projectStore";
import { packDocFromGamePack, usePackStore } from "../features/packs/packStore";
import { centerPack } from "../features/packs/centerPackFixture";
import { useRobotStore } from "../features/robot/robotStore";
import { useSettingsStore } from "../features/settings/settingsStore";
import { useBindingsStore } from "../features/bindings/bindingsStore";

vi.mock("./field/fieldRender", () => ({ drawFieldBackdrop: vi.fn() }));
vi.mock("./path/routeEventArt", async (original) => {
  const actual = await original<typeof import("./path/routeEventArt")>();
  return { ...actual, drawEventMarks: vi.fn(actual.drawEventMarks) };
});
vi.mock("./path/startFlag", async (original) => {
  const actual = await original<typeof import("./path/startFlag")>();
  return { ...actual, drawStartFlag: vi.fn() };
});

const frames = new Map<number, FrameRequestCallback>();
let nextFrame = 0;
const frame = () => act(() => {
  const pending = [...frames.values()];
  frames.clear();
  pending.forEach((callback) => callback(16));
});
const marks = () => vi.mocked(drawEventMarks).mock.lastCall![1];
const transform = () => vi.mocked(drawFieldBackdrop).mock.lastCall![1];

beforeEach(() => {
  frames.clear(); nextFrame = 0;
  vi.stubGlobal("requestAnimationFrame", (callback: FrameRequestCallback) => { frames.set(++nextFrame, callback); return nextFrame; });
  vi.stubGlobal("cancelAnimationFrame", (id: number) => frames.delete(id));
  vi.spyOn(HTMLCanvasElement.prototype, "getBoundingClientRect").mockReturnValue(new DOMRect(0, 0, 800, 600));
  vi.spyOn(window, "devicePixelRatio", "get").mockReturnValue(1);
  for (const store of [useEditorStore, useProjectStore, usePackStore, useRobotStore, useSettingsStore, useBindingsStore]) {
    (store as unknown as { setState: (s: unknown, r: boolean) => void; getInitialState: () => unknown }).setState(
      (store as unknown as { getInitialState: () => unknown }).getInitialState(), true);
  }
  useEditorStore.setState({ fieldLen: 16, fieldWid: 8,
    waypoints: [{ id: "a", x: 2, y: 4, heading: { fixedRad: 0 } },
      { id: "b", x: 8, y: 4, heading: "any", events: [{ id: "e1", name: "Score", phase: "at", fraction: 0.5 }], timeout: 2 }],
    plan: { count: 3, stride: 5, duration: 2, samples: new Float64Array([0, 2, 4, 0, 0, 1, 5, 4, 0, 1, 2, 8, 4, 0, 0]) },
  });
  vi.mocked(drawEventMarks).mockClear(); vi.mocked(drawStartFlag).mockClear(); vi.mocked(drawFieldBackdrop).mockClear();
});

afterEach(() => { cleanup(); vi.restoreAllMocks(); vi.unstubAllGlobals(); });

it("marks a command on the route as a tick with its chip while its leg is selected, and what ends the leg early at its end with its icon alone", () => {
  render(<CanvasStage />); frame();
  // nothing selected: ticks alone.
  expect(marks().map((mark) => mark.chip)).toEqual([null, null]);
  act(() => useEditorStore.getState().select(1)); frame();
  const [score, timeout] = marks();
  expect(score).toMatchObject({ kind: "command", label: "Score", keys: ["event:e1"] });
  // halfway along the leg, on the route.
  const [x, y] = transform().fieldToPx(5, 4);
  expect(score.x).toBeCloseTo(x, 6);
  expect(score.y).toBeCloseTo(y, 6);
  expect(score.chip).not.toBeNull();
  // an end condition carries no words on the field, selected or not: its icon's plate stands for it.
  expect(timeout).toMatchObject({ kind: "end", chip: null });
  expect(timeout.label).toBeUndefined();
  expect(timeout.plate).not.toBeNull();
  const [ex] = transform().fieldToPx(8, 4);
  expect(timeout.x).toBeCloseTo(ex, 6);
});

it("selects the leg an end condition ends when the icon beside its tick is pressed", () => {
  const { getByTestId } = render(<CanvasStage />); frame();
  const timeout = marks()[1];
  // with no chip, the icon's plate past the tick's end takes the press.
  expect(timeout.chip).toBeNull();
  const plate = timeout.plate!;
  fireEvent(getByTestId("field-canvas"), new MouseEvent("pointerdown", { clientX: plate.x, clientY: plate.y, bubbles: true }));
  expect(useEditorStore.getState().selected).toBe(1);
});

it("draws a during command's band only while its leg is selected, as a tick at its start otherwise", () => {
  useEditorStore.setState((st) => ({ waypoints: st.waypoints.map((w, i) => i === 1 ? { ...w, events: [{ id: "e2", name: "Intake", phase: "during" as const }], timeout: null } : w) }));
  render(<CanvasStage />); frame();
  expect(marks()[0]).toMatchObject({ label: "Intake", band: null, chip: null });
  const [x] = transform().fieldToPx(2, 4);
  expect(marks()[0].x).toBeCloseTo(x, 6);
  act(() => useEditorStore.getState().select(1)); frame();
  expect(marks()[0].band).not.toBeNull();
  expect(marks()[0].chip).not.toBeNull();
});

it("flies no start flag on the Paths page, and flies it under a path an auto starts with when asked", () => {
  const view = render(<CanvasStage />); frame();
  act(() => useEditorStore.getState().select(1)); frame();
  expect(drawStartFlag).not.toHaveBeenCalled();
  view.unmount();
  const underlay = { draw: vi.fn() };
  const under = render(<CanvasStage underlay={underlay} />); frame();
  expect(drawStartFlag).not.toHaveBeenCalled();
  under.unmount();
  render(<CanvasStage underlay={underlay} startFlag />); frame();
  expect(drawStartFlag).toHaveBeenCalledTimes(1);
});

it("marks a drive step's own commands beside the path's, and opens one on a press", () => {
  useBindingsStore.setState({ bindings: { version: 1, sensors: [], commands: [
    { id: "aim", label: "Aim", effect: { kind: "none" }, driveOwnership: "none", codeRefs: { java: "aim", python: "aim", cpp: "aim" } },
  ] } });
  const onOpen = vi.fn();
  const { getByTestId } = render(<CanvasStage underlay={{ draw: vi.fn() }}
    runCommands={{ commands: [{ id: "r1", phase: "before", commandId: "aim", leg: "b" }], open: null, onOpen }} />);
  frame();
  const aim = marks().find((mark) => mark.keys[0] === "run:r1")!;
  expect(aim).toMatchObject({ kind: "command", label: "Aim" });
  // before leg 1, at its start.
  expect(aim.x).toBeCloseTo(transform().fieldToPx(2, 4)[0], 6);
  const chip = aim.chip!;
  fireEvent(getByTestId("field-canvas"), new MouseEvent("pointerdown", { clientX: (chip.x0 + chip.x1) / 2, clientY: (chip.y0 + chip.y1) / 2, bubbles: true }));
  expect(onOpen).toHaveBeenCalledWith("r1");
});

it("keeps a chip beside its tick near the low corner of a center-origin field", () => {
  const pack = { ...centerPack(), fieldLen: 16, fieldWid: 8, shapes: [] };
  usePackStore.setState({ packs: { [pack.id]: packDocFromGamePack(pack) }, activePackId: pack.id });
  useEditorStore.setState({
    waypoints: [{ id: "a", x: -7.5, y: -3.5, heading: { fixedRad: 0 } },
      { id: "b", x: -5.5, y: -3.5, heading: "any", events: [{ id: "e1", name: "Score", phase: "at", fraction: 0.5 }] }],
    plan: { count: 3, stride: 5, duration: 2, samples: new Float64Array([0, -7.5, -3.5, 0, 0, 1, -6.5, -3.5, 0, 1, 2, -5.5, -3.5, 0, 0]) },
  });
  render(<CanvasStage />); frame();
  act(() => useEditorStore.getState().select(1)); frame();
  const [score] = marks();
  const [x, y] = transform().fieldToPx(-6.5, -3.5);
  expect(score.x).toBeCloseTo(x, 6);
  expect(score.y).toBeCloseTo(y, 6);
  const chip = score.chip!;
  const field = fieldBoxPx(transform());
  expect(chip.x0).toBeGreaterThanOrEqual(field.x0);
  expect(chip.y1).toBeLessThanOrEqual(field.y1);
  // beside the tick, not pushed toward the corner frame's box at x >= 0.
  expect(Math.abs((chip.x0 + chip.x1) / 2 - x)).toBeLessThan(chip.x1 - chip.x0);
});
