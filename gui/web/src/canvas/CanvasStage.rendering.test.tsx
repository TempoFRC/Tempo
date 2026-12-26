import { act, cleanup, fireEvent, render, screen } from "@testing-library/react";
import { afterEach, beforeEach, expect, it, vi } from "vitest";
import { CanvasStage } from "./CanvasStage";
import { drawFieldBackdrop } from "./field/fieldRender";
import { draw as drawRobot } from "./robot/robotArt";
import { useEditorStore } from "../features/paths/pathEditorStore";
import { useProjectStore } from "../workspace/projectStore";
import { usePackStore } from "../features/packs/packStore";
import { PRESETS, PRESET_DOCS } from "../features/packs/presets";
import { useRobotStore } from "../features/robot/robotStore";
import { useSettingsStore } from "../features/settings/settingsStore";
import { useBindingsStore } from "../features/bindings/bindingsStore";
import { useColorStore } from "../features/colors/colorStore";
import { PRESET_BY_ID } from "../features/colors/palette";

vi.mock("./field/fieldRender", () => ({ drawFieldBackdrop: vi.fn() }));
vi.mock("./robot/robotArt", async (original) => ({ ...await original<typeof import("./robot/robotArt")>(), draw: vi.fn() }));

const frames = new Map<number, FrameRequestCallback>();
let nextFrame = 0;
let now = 0;
const frame = () => act(() => {
  const pending = [...frames.values()];
  frames.clear(); now += 16;
  pending.forEach(callback => callback(now));
});

beforeEach(() => {
  localStorage.clear(); frames.clear(); nextFrame = 0; now = 0;
  vi.stubGlobal("requestAnimationFrame", (callback: FrameRequestCallback) => { frames.set(++nextFrame, callback); return nextFrame; });
  vi.stubGlobal("cancelAnimationFrame", (id: number) => frames.delete(id));
  vi.spyOn(HTMLCanvasElement.prototype, "getBoundingClientRect").mockReturnValue(new DOMRect(0, 0, 800, 600));
  vi.spyOn(window, "devicePixelRatio", "get").mockReturnValue(1);
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  useProjectStore.setState(useProjectStore.getInitialState(), true);
  usePackStore.setState(usePackStore.getInitialState(), true);
  useRobotStore.setState(useRobotStore.getInitialState(), true);
  useSettingsStore.setState(useSettingsStore.getInitialState(), true);
  useBindingsStore.setState(useBindingsStore.getInitialState(), true);
  useEditorStore.setState({ fieldLen: 16, fieldWid: 8,
    waypoints: [{ x: 2, y: 4, heading: "any" }, { x: 8, y: 4, heading: "any" }],
    plan: { count: 3, stride: 5, duration: 2, samples: new Float64Array([0, 2, 4, 0, 0, 1, 5, 4, 0, 1, 2, 8, 4, 0, 0]) },
  });
  vi.mocked(drawFieldBackdrop).mockClear(); vi.mocked(drawRobot).mockClear();
});

afterEach(() => { cleanup(); vi.restoreAllMocks(); vi.unstubAllGlobals(); });

it("leaves the field and robot pixels untouched while idle", () => {
  render(<CanvasStage />); frame();
  expect(drawFieldBackdrop).toHaveBeenCalledOnce();
  const robots = vi.mocked(drawRobot).mock.calls.length;
  frame(); frame();
  expect(drawFieldBackdrop).toHaveBeenCalledOnce();
  expect(drawRobot).toHaveBeenCalledTimes(robots);
});

it("redraws moved waypoints without repainting the field", () => {
  render(<CanvasStage />); frame();
  vi.mocked(drawRobot).mockClear();
  act(() => useEditorStore.getState().moveWaypoint(1, 9, 4)); frame();
  expect(drawRobot).toHaveBeenCalled();
  expect(drawFieldBackdrop).toHaveBeenCalledOnce();
});

it("keeps field and foreground aligned through focus and zoom", () => {
  render(<CanvasStage />); frame();
  fireEvent.click(screen.getByRole("button", { name: "Blue side" })); frame();
  fireEvent.click(screen.getByRole("button", { name: "Zoom in" })); frame();
  expect(drawFieldBackdrop).toHaveBeenCalledTimes(3);
  const transform = vi.mocked(drawFieldBackdrop).mock.lastCall![1];
  const robot = vi.mocked(drawRobot).mock.calls.at(-2)!;
  expect(robot.slice(1, 3)).toEqual(transform.fieldToPx(8, 4));
  expect(robot[3]).toBe(transform.scale);
});

it("uses the active pack for the camera and backdrop, retaining the path size as a fallback", () => {
  const before = useEditorStore.getState();
  render(<CanvasStage />); frame();
  const packs = Object.fromEntries(PRESET_DOCS.map(doc => [doc.id, doc]));
  for (const { id, fieldLen, fieldWid, origin } of PRESETS) {
    // the pack's low corner: the origin itself, or half a field from it.
    const [x, y] = origin === "fieldCenter" ? [-fieldLen / 2, -fieldWid / 2] : [0, 0];
    act(() => usePackStore.setState({ packs, activePackId: id })); frame();
    const [, transform, backdrop] = vi.mocked(drawFieldBackdrop).mock.lastCall!;
    expect(transform).toMatchObject({ minX: x, minY: y, maxX: x + fieldLen, maxY: y + fieldWid });
    expect(backdrop).toMatchObject({ fieldLen, fieldWid, pack: { id } });
    expect(transform.pxToField(400, 300)[0]).toBeCloseTo(x + fieldLen / 2, 6);
    expect(transform.pxToField(400, 300)[1]).toBeCloseTo(y + fieldWid / 2, 6);
  }
  const broken = { ...PRESET_DOCS[0], toml: "[field" };
  for (const activePackId of [broken.id, null]) {
    act(() => usePackStore.setState({ packs: { [broken.id]: broken }, activePackId })); frame();
    const [, transform, backdrop] = vi.mocked(drawFieldBackdrop).mock.lastCall!;
    expect(transform).toMatchObject({ minX: 0, minY: 0, maxX: 16, maxY: 8 });
    expect(backdrop).toMatchObject({ fieldLen: 16, fieldWid: 8, pack: null });
  }
  expect(useEditorStore.getState()).toBe(before);
});

it("repaints after the field image decodes without another edit", () => {
  render(<CanvasStage />); frame();
  const ready = vi.mocked(drawFieldBackdrop).mock.lastCall![2]?.onImageReady;
  expect(ready).toBeTypeOf("function");
  act(() => ready!()); frame();
  expect(drawFieldBackdrop).toHaveBeenCalledTimes(2);
});

it("changes overlay visibility without changing the saved plan", () => {
  render(<CanvasStage />); frame();
  const plan = useEditorStore.getState().plan;
  act(() => useSettingsStore.setState({ showFieldOverlays: false })); frame();
  expect(drawFieldBackdrop).toHaveBeenCalledTimes(2);
  expect(vi.mocked(drawFieldBackdrop).mock.lastCall![2]?.showOverlays).toBe(false);
  expect(useEditorStore.getState().plan).toBe(plan);
});

it("advances playback without repainting the field or the waypoint robots", () => {
  render(<CanvasStage />); frame();
  expect(drawRobot).toHaveBeenCalledTimes(3);
  act(() => useEditorStore.setState({ playing: true }));
  frame(); frame(); frame();
  expect(useEditorStore.getState().cursorT).toBeGreaterThan(0);
  expect(drawFieldBackdrop).toHaveBeenCalledOnce();
  expect(drawRobot).toHaveBeenCalledTimes(6);
  expect(vi.mocked(drawRobot).mock.calls.slice(3).every((call) => call[6]?.chassisStroke === "#ffc544")).toBe(true);
});

it("holds wheel orientations at a stationary waypoint and while scrubbing across the stop", () => {
  useEditorStore.setState({
    waypoints: [{ x: 2, y: 2, heading: "any" }, { x: 2, y: 3, heading: "any" }, { x: 2, y: 4, heading: "any" }],
    plan: { count: 6, stride: 5, duration: 5, waypointTimes: new Float64Array([0, 2, 5]), samples: new Float64Array([
      0, 2, 2, 0, 1,
      1, 2, 3, 0, 0,
      2, 2, 3, 0, 0,
      3, 2, 3, 0, 0,
      4, 2, 3, 0, 0,
      5, 2, 4, 0, 1,
    ]) },
  });
  render(<CanvasStage />); frame();
  const stoppedWaypoint = vi.mocked(drawRobot).mock.calls[1];
  expect(Object.values(stoppedWaypoint[6]?.moduleAngles ?? {})).toEqual(Array(4).fill(Math.PI / 2));
  for (const cursorT of [0.5, 2, 3, 4.5, 2, 0.5]) {
    vi.mocked(drawRobot).mockClear();
    act(() => useEditorStore.setState({ cursorT })); frame();
    const cursor = vi.mocked(drawRobot).mock.lastCall!;
    expect(cursor[6]?.chassisStroke).toBe("#ffc544");
    expect(Object.values(cursor[6]?.moduleAngles ?? {})).toEqual(Array(4).fill(Math.PI / 2));
  }
});

it("playback and hover frames copy the route instead of stroking it again", () => {
  const stub = HTMLCanvasElement.prototype.getContext.call(document.createElement("canvas"), "2d")!;
  const context = { ...stub, lineTo: vi.fn(), drawImage: vi.fn() } as unknown as CanvasRenderingContext2D;
  vi.spyOn(HTMLCanvasElement.prototype, "getContext").mockReturnValue(context);
  const count = 50;
  const samples = new Float64Array(count * 5);
  for (let i = 0; i < count; i++) samples.set([i / (count - 1) * 2, 2 + i * 6 / (count - 1), 4, 0, 1], i * 5);
  useEditorStore.setState({ plan: { count, stride: 5, duration: 2, samples } });
  render(<CanvasStage />); frame();
  expect(vi.mocked(context.lineTo).mock.calls.length).toBeGreaterThanOrEqual(count - 1);
  vi.mocked(context.lineTo).mockClear(); vi.mocked(context.drawImage).mockClear();
  act(() => useEditorStore.setState({ playing: true }));
  frame(); frame(); frame();
  expect(context.drawImage).toHaveBeenCalledTimes(3);
  expect(context.lineTo).not.toHaveBeenCalled();
  act(() => useEditorStore.setState({ playing: false }));
  vi.mocked(context.lineTo).mockClear(); vi.mocked(context.drawImage).mockClear();
  act(() => useEditorStore.getState().setHover({ kind: "wp", index: 1 })); frame();
  expect(context.drawImage).toHaveBeenCalledTimes(1);
  expect(context.lineTo).not.toHaveBeenCalled();
  act(() => useEditorStore.getState().moveWaypoint(1, 9, 4)); frame();
  expect(vi.mocked(context.lineTo).mock.calls.length).toBeGreaterThanOrEqual(count - 1);
});

it("disposes pending frames and image callbacks when the canvas unmounts", () => {
  const view = render(<CanvasStage />); frame();
  const ready = vi.mocked(drawFieldBackdrop).mock.lastCall![2]?.onImageReady;
  view.unmount();
  ready?.(); frame();
  expect(frames.size).toBe(0);
  expect(drawFieldBackdrop).toHaveBeenCalledOnce();
});

it("repaints after its foreground context is restored", () => {
  render(<CanvasStage />); frame();
  vi.mocked(drawRobot).mockClear();
  fireEvent(screen.getByTestId("field-canvas"), new Event("contextrestored")); frame();
  expect(drawRobot).toHaveBeenCalled();
  expect(drawFieldBackdrop).toHaveBeenCalledTimes(2);
});

it("redraws the robot and the field in a new colour theme without a path edit", () => {
  try {
    render(<CanvasStage />); frame();
    expect(vi.mocked(drawRobot).mock.lastCall![6]?.accent).toBe("#ffc544");
    act(() => useColorStore.getState().choose("protanopia")); frame();
    expect(vi.mocked(drawRobot).mock.lastCall![6]?.accent).toBe(PRESET_BY_ID.get("protanopia")!.colors.selection);
    expect(drawFieldBackdrop).toHaveBeenCalledTimes(2);
  } finally {
    act(() => useColorStore.getState().choose("default"));
  }
});

it("paints its underlay again in a new colour theme, and not on a frame that changes nothing", () => {
  const underlay = { draw: vi.fn(), opacity: 0.4 };
  try {
    render(<CanvasStage underlay={underlay} />); frame();
    expect(underlay.draw).toHaveBeenCalledOnce();
    frame();
    expect(underlay.draw).toHaveBeenCalledOnce();
    act(() => useColorStore.getState().choose("tritanopia")); frame();
    expect(underlay.draw).toHaveBeenCalledTimes(2);
  } finally {
    act(() => useColorStore.getState().choose("default"));
  }
});

it("an Any waypoint's robot shows no front edge", () => {
  useEditorStore.setState({
    waypoints: [{ x: 2, y: 4, heading: { fixedRad: 0 } }, { x: 5, y: 4, heading: "any" }, { x: 8, y: 4, heading: { fixedRad: 1 } }],
    plan: { count: 3, stride: 5, duration: 2, samples: new Float64Array([0, 2, 4, 0, 0, 1, 5, 4, 0, 1, 2, 8, 4, 0, 0]) },
  });
  render(<CanvasStage />); frame();
  expect(vi.mocked(drawRobot).mock.calls.slice(0, 3).map((call) => call[6]?.front)).toEqual([true, false, true]);

  vi.mocked(drawRobot).mockClear();
  act(() => useEditorStore.getState().updateWaypoint(1, { heading: { fixedRad: 0.5 } })); frame();
  expect(vi.mocked(drawRobot).mock.calls.slice(0, 3).map((call) => call[6]?.front)).toEqual([true, true, true]);
});
