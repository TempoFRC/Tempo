import { quantizeDocument } from "../units/documentPrecision";
import { commandColor } from "../features/bindings/commandColor";
import { useAutoPlayback } from "../features/autos/useAutoPlayback";
import { act, cleanup, fireEvent, render, screen } from "@testing-library/react";
import { afterEach, beforeEach, expect, test, vi } from "vitest";
import { AutoCanvas, ROUTE_SHADE, ROUTE_SHADE_PX } from "./AutoCanvas";
import { drawFieldBackdrop } from "./field/fieldRender";
import { drawRotationMarkers } from "./path/rotationMarkers";
import { draw as drawRobot, modScreen, parse as parseRobot } from "./robot/robotArt";
import { drawRouteLine, drawWaypointDot, drawWaypointRobots, ROUTE_LINE_PX, WAYPOINT_ROBOT_ALPHA } from "./path/routeArt";
import { pointRadiusPx } from "./input/canvasMetrics";
import { cameraTransform, fitFieldCamera, zoomFieldCamera, type CameraFrame } from "./view/fieldCamera";
import { useAutoEditorStore } from "../features/autos/autoEditorStore";
import { useProjectStore, type PathProject } from "../workspace/projectStore";
import { useSettingsStore } from "../features/settings/settingsStore";
import { packDocFromGamePack, usePackStore } from "../features/packs/packStore";
import { centerPack } from "../features/packs/centerPackFixture";
import { useRobotStore } from "../features/robot/robotStore";
import { useBindingsStore } from "../features/bindings/bindingsStore";
import type { PlanResult } from "../planner/types";
import { STEP_NEUTRAL, STEP_PALETTE, hoverRingColor } from "../features/autos/stepStyle";
import { connectorKey } from "../features/autos/connectors";
import { drawMarkerPlate, drawNumberDot, drawStepIcon, inkOn, PLATE_FILL } from "./stepMarkerArt";

vi.mock("./field/fieldRender", () => ({ drawFieldBackdrop: vi.fn() }));
vi.mock("./path/rotationMarkers", async (importOriginal) => ({
  ...await importOriginal<typeof import("./path/rotationMarkers")>(), drawRotationMarkers: vi.fn(),
}));
vi.mock("./stepMarkerArt", async (importOriginal) => {
  const actual = await importOriginal<typeof import("./stepMarkerArt")>();
  return { ...actual, drawStepIcon: vi.fn(actual.drawStepIcon), drawNumberDot: vi.fn(actual.drawNumberDot), drawMarkerPlate: vi.fn(actual.drawMarkerPlate) };
});
vi.mock("./robot/robotArt", async (importOriginal) => ({
  ...await importOriginal<typeof import("./robot/robotArt")>(), draw: vi.fn(),
}));
vi.mock("./path/routeArt", async (importOriginal) => {
  const actual = await importOriginal<typeof import("./path/routeArt")>();
  return { ...actual, drawRouteLine: vi.fn(actual.drawRouteLine), drawWaypointDot: vi.fn(actual.drawWaypointDot),
    drawWaypointRobots: vi.fn(actual.drawWaypointRobots) };
});

const frame: CameraFrame = { width: 800, height: 600, fieldLen: 16, fieldWid: 8, margin: 16 };
const frames = new Map<number, FrameRequestCallback>();
let frameId = 0;
const path = (id: string, points: [number, number][]): PathProject => ({
  id, name: id, createdAt: 0, updatedAt: 0, fieldLen: 16, fieldWid: 8,
  maxV: 4, maxA: 3, maxC: 8, origin: "blue",
  waypoints: points.map(([x, y]) => ({ x, y, heading: "any" })),
});
const plan = (points: [number, number][]): PlanResult => ({
  samples: new Float64Array(points.flatMap(([x, y], index) => [index, x, y, 0, 1])),
  count: points.length, stride: 5, duration: points.length - 1,
});
/** what each stroke, fill and label painted with, read at the moment of the call. */
type Paint = { style: string; alpha: number; width: number; dash: number[] };
let strokes: Paint[] = [];
/** each fill's style and the points its path ran through since the last beginPath. */
let fills: { style: string; alpha: number; pts: [number, number][] }[] = [];
let texts: { text: string; x: number; y: number; style: string; alpha: number }[] = [];
const drawFrame = (timestamp = 16) => act(() => {
  const callbacks = [...frames.values()];
  frames.clear();
  callbacks.forEach((callback) => callback(timestamp));
});
function PlayingAutoCanvas() {
  useAutoPlayback(useAutoEditorStore((state) => state.timeline.totalS), false);
  return <AutoCanvas />;
}
const currentTransform = () => vi.mocked(drawFieldBackdrop).mock.calls.at(-1)![1];
const pointer = (canvas: HTMLElement, type: string, x: number, y: number, button: number, buttons: number) => {
  const event = new MouseEvent(type, { bubbles: true, cancelable: true, clientX: x, clientY: y, button, buttons });
  Object.defineProperties(event, { pointerId: { value: 1 }, pointerType: { value: "mouse" }, isPrimary: { value: true } });
  fireEvent(canvas, event);
};

beforeEach(() => {
  localStorage.clear();
  frames.clear(); frameId = 0;
  vi.stubGlobal("requestAnimationFrame", (callback: FrameRequestCallback) => { const id = ++frameId; frames.set(id, callback); return id; });
  vi.stubGlobal("cancelAnimationFrame", (id: number) => frames.delete(id));
  vi.spyOn(window, "devicePixelRatio", "get").mockReturnValue(1);
  vi.spyOn(HTMLCanvasElement.prototype, "getBoundingClientRect").mockReturnValue(new DOMRect(0, 0, 800, 600));
  const context = document.createElement("canvas").getContext("2d")!;
  strokes = []; fills = []; texts = [];
  // each canvas keeps what it was painted with since it was last cleared; the
  // field's own canvas reports what it shows, a layer copied onto it included.
  type Shown = { strokes: Paint[]; fills: typeof fills; texts: typeof texts };
  type Recording = CanvasRenderingContext2D & { dash?: number[]; pts?: [number, number][]; shown: Shown; visible: boolean };
  const report = (ctx: Recording, kind: keyof Shown, item: never) => {
    if (ctx.visible) (kind === "strokes" ? strokes : kind === "fills" ? fills : texts).push(item);
    else ctx.shown[kind].push(item);
  };
  const contexts = new WeakMap<HTMLCanvasElement, Recording>();
  // one spy for each call, whichever canvas makes it.
  const calls = {
    ...context, roundRect: vi.fn(),
    clearRect: vi.fn(function (this: Recording, x: number, y: number) { if (x === 0 && y === 0) this.shown = { strokes: [], fills: [], texts: [] }; }),
    drawImage: vi.fn(function (this: Recording, source: HTMLCanvasElement) {
      const layer = contexts.get(source);
      if (!layer || !this.visible) return;
      strokes.push(...layer.shown.strokes); fills.push(...layer.shown.fills); texts.push(...layer.shown.texts);
    }),
    beginPath: vi.fn(function (this: Recording) { this.pts = []; }),
    moveTo: vi.fn(function (this: Recording, x: number, y: number) { (this.pts ??= []).push([x, y]); }),
    lineTo: vi.fn(function (this: Recording, x: number, y: number) { (this.pts ??= []).push([x, y]); }),
    setLineDash: vi.fn(function (this: Recording, dash: number[]) { this.dash = [...dash]; }),
    stroke: vi.fn(function (this: Recording) {
      report(this, "strokes", { style: String(this.strokeStyle), alpha: this.globalAlpha, width: this.lineWidth, dash: this.dash ?? [] } as never);
    }),
    fill: vi.fn(function (this: Recording) {
      report(this, "fills", { style: String(this.fillStyle), alpha: this.globalAlpha, pts: [...(this.pts ?? [])] } as never);
    }),
    fillText: vi.fn(function (this: Recording, text: string, x: number, y: number) {
      report(this, "texts", { text, x, y, style: String(this.fillStyle), alpha: this.globalAlpha } as never);
    }),
  };
  vi.spyOn(HTMLCanvasElement.prototype, "getContext").mockImplementation(function (this: HTMLCanvasElement) {
    const known = contexts.get(this);
    if (known) return known;
    const canvas = this;
    const recording = { ...calls, shown: { strokes: [], fills: [], texts: [] },
      get visible() { return canvas.dataset.testid === "auto-canvas"; } } as unknown as Recording;
    contexts.set(this, recording);
    return recording;
  } as unknown as HTMLCanvasElement["getContext"]);
  vi.mocked(drawFieldBackdrop).mockClear();
  vi.mocked(drawRotationMarkers).mockClear();
  vi.mocked(drawRobot).mockClear();
  vi.mocked(drawRouteLine).mockClear(); vi.mocked(drawWaypointDot).mockClear(); vi.mocked(drawWaypointRobots).mockClear();
  vi.mocked(drawStepIcon).mockClear(); vi.mocked(drawNumberDot).mockClear(); vi.mocked(drawMarkerPlate).mockClear();
  useSettingsStore.setState(useSettingsStore.getInitialState(), true);
  useRobotStore.setState(useRobotStore.getInitialState(), true);
  useBindingsStore.setState(useBindingsStore.getInitialState(), true);
  useProjectStore.setState(useProjectStore.getInitialState(), true);
  useAutoEditorStore.setState(useAutoEditorStore.getInitialState(), true);
  useProjectStore.setState({ paths: {
    route: path("route", [[2, 2], [4, 2]]), unused: path("unused", [[12, 6], [14, 6]]),
  } });
  const auto = useProjectStore.getState().newAuto("Route auto");
  useProjectStore.getState().updateAuto(auto.id, {
    root: { id: "root", kind: "group", type: "sequence", children: [{ id: "drive", kind: "composer", composerId: "route" }] },
  });
  useAutoEditorStore.getState().loadAuto(auto.id);
  useAutoEditorStore.getState().setPlan("route", plan([[2, 2], [3, 2], [4, 2]]));
});

afterEach(() => {
  cleanup();
  vi.restoreAllMocks();
  vi.unstubAllGlobals();
});

test("an idle auto retains its field and robot pixels", () => {
  render(<AutoCanvas />); drawFrame();
  const robots = vi.mocked(drawRobot).mock.calls.length;
  drawFrame(); drawFrame();
  expect(drawFieldBackdrop).toHaveBeenCalledOnce();
  expect(drawRobot).toHaveBeenCalledTimes(robots);
});

test("cursor and selection changes redraw the auto without repainting its field", () => {
  render(<AutoCanvas />); drawFrame();
  vi.mocked(drawRobot).mockClear();
  act(() => useAutoEditorStore.getState().setCursorS(0.5)); drawFrame();
  expect(drawRobot).toHaveBeenCalled();
  vi.mocked(drawRobot).mockClear();
  act(() => useAutoEditorStore.getState().selectNode("drive")); drawFrame();
  expect(drawRobot).toHaveBeenCalled();
  expect(drawFieldBackdrop).toHaveBeenCalledOnce();
});

test("playback frames copy the drives layer and draw only the cursor robot", () => {
  render(<PlayingAutoCanvas />); drawFrame(16);
  const context = vi.mocked(drawFieldBackdrop).mock.calls.at(-1)![0];
  expect(vi.mocked(context.lineTo).mock.calls.length).toBeGreaterThan(0);
  vi.mocked(drawRobot).mockClear(); vi.mocked(context.lineTo).mockClear();
  act(() => useAutoEditorStore.getState().setPlaying(true));
  // the first frame lights the running drive; frames inside that drive only copy the layer.
  drawFrame(32); drawFrame(48);
  vi.mocked(context.lineTo).mockClear(); vi.mocked(drawRobot).mockClear();
  drawFrame(64); drawFrame(80);
  expect(useAutoEditorStore.getState().cursorS).toBeGreaterThan(0);
  expect(context.lineTo).not.toHaveBeenCalled();
  expect(drawRobot).toHaveBeenCalledTimes(2);
  expect(vi.mocked(drawRobot).mock.calls.every((call) => call[6]?.chassisStroke === "#ffc544")).toBe(true);
  expect(drawFieldBackdrop).toHaveBeenCalledOnce();
});

test("a hover that ends shows the picture from before it again without painting it", () => {
  setRoot([{ id: "drive", kind: "composer", composerId: "route" }, { id: "wait", kind: "wait", seconds: 1 }]);
  render(<AutoCanvas />); drawFrame();
  const before = [...strokes];
  act(() => useAutoEditorStore.getState().setHover("drive")); drawFrame();
  vi.mocked(drawRouteLine).mockClear();
  strokes = [];
  act(() => useAutoEditorStore.getState().setHover(null)); drawFrame();
  expect(drawRouteLine).not.toHaveBeenCalled();
  expect(strokes).toEqual(before);
});

test("playback stops at the end of the timeline", () => {
  const total = useAutoEditorStore.getState().timeline.totalS;
  useAutoEditorStore.getState().setCursorS(total - 0.001);
  useAutoEditorStore.getState().setPlaying(true);
  render(<PlayingAutoCanvas />); drawFrame(16); drawFrame(32);
  expect(useAutoEditorStore.getState().cursorS).toBe(total);
  expect(useAutoEditorStore.getState().playing).toBe(false);
  drawFrame(48);
  expect(useAutoEditorStore.getState().cursorS).toBe(total);
});

test("hovering a drive names it and leaving clears it", () => {
  render(<AutoCanvas />); drawFrame();
  const canvas = screen.getByTestId("auto-canvas");
  const [x, y] = currentTransform().fieldToPx(3, 2);
  pointer(canvas, "pointermove", x, y, 0, 0);
  expect(useAutoEditorStore.getState().hoverNodeId).toBe("drive");
  expect(canvas).toHaveStyle({ cursor: "pointer" });
  fireEvent.pointerLeave(canvas);
  expect(useAutoEditorStore.getState().hoverNodeId).toBeNull();
});

test("auto focus follows its first path's alliance without changing the stored path", () => {
  useSettingsStore.getState().update({ defaultFieldFocus: "alliance" });
  useProjectStore.getState().updatePath("route", { origin: "red" });
  render(<AutoCanvas />);
  drawFrame();
  expect(screen.getByRole("button", { name: "Red side" })).toHaveAttribute("aria-pressed", "true");
  expect(screen.getByLabelText("Auto field")).toHaveAttribute("tabindex", "0");
  expect(currentTransform().fieldToPx(12, 4)).toEqual([400, 300]);
  expect(currentTransform().fieldToPx(2, 2)[0]).toBeLessThan(0);
  expect(useProjectStore.getState().paths.route.waypoints[0]).toMatchObject({ x: 2, y: 2 });
});

test("an auto whose first path is neutral opens on the full field and still offers each side", () => {
  useSettingsStore.getState().update({ defaultFieldFocus: "alliance" });
  useProjectStore.getState().updatePath("route", { origin: "neutral" });
  render(<AutoCanvas />);
  drawFrame();
  expect(screen.getByRole("button", { name: "Full field" })).toHaveAttribute("aria-pressed", "true");
  expect(screen.getByRole("button", { name: "Blue side" })).toHaveAttribute("aria-pressed", "false");
  expect(screen.getByRole("button", { name: "Red side" })).toHaveAttribute("aria-pressed", "false");
  expect(currentTransform().fieldToPx(8, 4)).toEqual([400, 300]);
});

test("fit auto includes the planned route and excludes unused paths", () => {
  useAutoEditorStore.getState().setPlan("route", plan([[2, 2], [7, 5], [4, 2]]));
  render(<AutoCanvas />);
  fireEvent.click(screen.getByRole("button", { name: "Fit auto" }));
  drawFrame();
  expect(currentTransform().pxToField(400, 300)).toEqual([4.5, 3.5]);
});

test("fit auto uses referenced waypoints before preview plans are available", () => {
  useAutoEditorStore.setState({ timeline: useAutoEditorStore.getInitialState().timeline, plans: new Map() });
  render(<AutoCanvas />);
  fireEvent.click(screen.getByRole("button", { name: "Fit auto" }));
  drawFrame();
  expect(currentTransform().pxToField(400, 300)).toEqual([3, 2]);
});

test("hit testing uses the current camera before another frame draws", () => {
  render(<AutoCanvas />);
  drawFrame();
  const canvas = screen.getByTestId("auto-canvas");
  const old = cameraTransform(frame, fitFieldCamera(frame));
  const zoomed = cameraTransform(frame, zoomFieldCamera(frame, fitFieldCamera(frame), 1.25, [400, 300]));
  fireEvent.click(screen.getByRole("button", { name: "Zoom in" }));

  const [oldX, oldY] = old.fieldToPx(3, 2);
  fireEvent.click(canvas, { clientX: oldX, clientY: oldY });
  expect(useAutoEditorStore.getState().selectedNodeId).toBeNull();
  const [newX, newY] = zoomed.fieldToPx(3, 2);
  fireEvent.click(canvas, { clientX: newX, clientY: newY });
  expect(useAutoEditorStore.getState().selectedNodeId).toBe("drive");
});

test("unused project paths are not drawn or added from the field", () => {
  render(<AutoCanvas />);
  drawFrame();
  const canvas = screen.getByTestId("auto-canvas");
  const context = vi.mocked(drawFieldBackdrop).mock.calls.at(-1)![0];
  expect(context.moveTo).not.toHaveBeenCalledWith(...currentTransform().fieldToPx(12, 6));
  expect(context.lineTo).not.toHaveBeenCalledWith(...currentTransform().fieldToPx(14, 6));
  expect(context.fillText).not.toHaveBeenCalledWith("unused", expect.any(Number), expect.any(Number));

  const before = useAutoEditorStore.getState().auto;
  const [x, y] = currentTransform().fieldToPx(13, 6);
  pointer(canvas, "pointermove", x, y, 0, 0);
  expect(canvas).toHaveStyle({ cursor: "default" });
  expect(canvas).not.toHaveAttribute("title", expect.stringContaining("add"));
  fireEvent.click(canvas, { clientX: x, clientY: y });
  expect(useAutoEditorStore.getState().auto).toBe(before);
  expect(useAutoEditorStore.getState().selectedNodeId).toBeNull();
});

test("opposite-alliance path outlines sit on the normalized route during playback", () => {
  const red = { ...path("red", [[12, 6], [10, 6]]), origin: "red" as const };
  useProjectStore.setState((store) => ({ paths: { ...store.paths, red } }));
  const root = useAutoEditorStore.getState().auto!.root;
  useAutoEditorStore.getState().addComposer(root.id, "red");
  useAutoEditorStore.getState().setPlan("red", plan([[4, 2], [5, 2], [6, 2]]));
  render(<AutoCanvas />);
  drawFrame();
  // a robot outline at each of the drive's waypoints, on its normalized route.
  const calls = vi.mocked(drawRobot).mock.calls.filter((call) => call[6]?.chassisStroke === STEP_PALETTE[1]);
  expect(calls.map((call) => call.slice(1, 3))).toEqual([currentTransform().fieldToPx(4, 2), currentTransform().fieldToPx(6, 2)]);
  expect(useProjectStore.getState().paths.red).toBe(red);
});

test("auto paths draw authored waypoint outlines and the playback robot without sampled ghosts", () => {
  const firstExtension = { frontM: 0.2, backM: 0, leftM: 0, rightM: 0 };
  const lastExtension = { frontM: 0.6, backM: 0, leftM: 0, rightM: 0 };
  useProjectStore.getState().updatePath("route", {
    waypoints: [
      { x: 2, y: 2, heading: { fixedRad: Math.PI / 2 } },
      { x: 4, y: 2, heading: "any", extensionMode: "custom", extension: firstExtension },
      { x: 6, y: 2, heading: "any", extensionMode: "custom", extension: lastExtension },
    ],
  });
  const planned = plan([[2, 2], [3, 2], [4, 2], [5, 2], [6, 2]]);
  for (let index = 0; index < planned.count; index += 1) planned.samples[index * planned.stride + 3] = Math.PI / 2;
  useAutoEditorStore.getState().setPlan("route", { ...planned, waypointTimes: new Float64Array([0, 2, 4]) });
  useAutoEditorStore.getState().setCursorS(3);
  useAutoEditorStore.getState().setPlaying(true);
  render(<AutoCanvas />);
  drawFrame();

  // a robot outline at each waypoint after the first, the start robot where the auto starts, then the playback robot.
  const calls = vi.mocked(drawRobot).mock.calls;
  expect(calls).toHaveLength(4);
  expect(calls.map((call) => call.slice(1, 3))).toEqual([
    currentTransform().fieldToPx(4, 2),
    currentTransform().fieldToPx(6, 2),
    currentTransform().fieldToPx(2, 2),
    currentTransform().fieldToPx(5, 2),
  ]);
  expect(calls.map((call) => call[4])).toEqual([Math.PI / 2, Math.PI / 2, Math.PI / 2, Math.PI / 2]);
  expect(calls.map((call) => call[6]?.extension)).toEqual([firstExtension, lastExtension, firstExtension, lastExtension]);
  expect(calls.map((call) => call[6]?.chassisStroke)).toEqual([STEP_PALETTE[0], STEP_PALETTE[0], STEP_PALETTE[0], "#ffc544"]);
  for (const call of calls) {
    expect(call[6]?.view).toBe("footprint");
    const angles = Object.values(call[6]?.moduleAngles ?? {});
    expect(angles).toHaveLength(4);
    for (const angle of angles) expect(angle).toBeCloseTo(-Math.PI / 2);
  }
});

test("a drive's end outline stays at its authored position between preview samples", () => {
  useProjectStore.getState().updatePath("route", { waypoints: [
    { x: 2, y: 2, heading: "any" }, { x: 3.2, y: 2, heading: "any" }, { x: 3.8, y: 2, heading: "any" },
  ] });
  useAutoEditorStore.getState().setPlan("route", { ...plan([[2, 2], [3, 2], [3.5, 2], [4, 2]]), waypointTimes: new Float64Array([0, 1.4, 3]) });
  render(<AutoCanvas />);
  drawFrame();
  // the waypoint outlines and the start robot; the parked playback robot is hidden under the start robot.
  const calls = vi.mocked(drawRobot).mock.calls;
  expect(calls).toHaveLength(3);
  expect(calls[0].slice(1, 3)).toEqual(currentTransform().fieldToPx(3.2, 2));
  expect(calls[1].slice(1, 3)).toEqual(currentTransform().fieldToPx(3.8, 2));
});

test("every waypoint of every drive has a robot outline in its route's color, the auto's start the one with the flag", () => {
  useProjectStore.setState((store) => ({ paths: { ...store.paths,
    route: { ...path("route", []), waypoints: [
      { x: 2, y: 2, heading: { fixedRad: 0 } }, { x: 3, y: 3, heading: "any" }, { x: 4, y: 2, heading: { fixedRad: Math.PI / 2 } },
      { x: 5, y: 2, heading: "any" },
    ] },
    second: path("second", [[6, 4], [7, 5], [8, 4]]) } }));
  setRoot([
    { id: "drive", kind: "composer", composerId: "route" },
    { id: "d2", kind: "composer", composerId: "second" },
  ]);
  useAutoEditorStore.getState().setPlan("route", { ...plan([[2, 2], [3, 3], [4, 2], [5, 2]]), waypointTimes: new Float64Array([0, 1, 2, 3]) });
  useAutoEditorStore.getState().setPlan("second", { ...plan([[6, 4], [7, 5], [8, 4]]), waypointTimes: new Float64Array([0, 1, 2]) });
  render(<AutoCanvas />); drawFrame();
  // each drive's outlines take its route's color at the path editor's fill; the front edge is marked
  // except where the planner picks the heading, as the path editor marks it, and on the auto's last
  // outline, which marks the planned heading the auto ends with.
  const robots = vi.mocked(drawWaypointRobots).mock.calls.map((call) => call[2].map((w) => [w.x, w.y, w.stroke, w.fill, w.front]));
  const fill = (color: string) => `rgba(${parseInt(color.slice(1, 3), 16)},${parseInt(color.slice(3, 5), 16)},${parseInt(color.slice(5, 7), 16)},0.24)`;
  expect(robots).toEqual([
    [[3, 3, STEP_PALETTE[0], fill(STEP_PALETTE[0]), false], [4, 2, STEP_PALETTE[0], fill(STEP_PALETTE[0]), true],
      [5, 2, STEP_PALETTE[0], fill(STEP_PALETTE[0]), false]],
    [[6, 4, STEP_PALETTE[1], fill(STEP_PALETTE[1]), true], [7, 5, STEP_PALETTE[1], fill(STEP_PALETTE[1]), false],
      [8, 4, STEP_PALETTE[1], fill(STEP_PALETTE[1]), true]],
  ]);
  // the auto's start is its first route's first waypoint: one robot in that route's color, flying a flag in it.
  const start = vi.mocked(drawRobot).mock.calls.filter((call) => call[6]?.chassisFill?.endsWith(",0.16)"));
  expect(start.map((call) => [...call.slice(1, 3), call[6]?.chassisStroke, call[6]?.front]))
    .toEqual([[...currentTransform().fieldToPx(2, 2), STEP_PALETTE[0], true]]);
  expect(pennant(flagAt(2, 2, 0))).toMatchObject({ style: STEP_PALETTE[0] });
  // no robot in the selection gold while playback is stopped at the start.
  expect(vi.mocked(drawRobot).mock.calls.some((call) => call[6]?.chassisStroke === "#ffc544")).toBe(false);

  // selecting or hovering a drive rings its route and dots and leaves its outlines in its own color.
  vi.mocked(drawWaypointRobots).mockClear();
  act(() => { useAutoEditorStore.getState().selectNode("d2"); useAutoEditorStore.getState().setHover("drive"); });
  drawFrame();
  expect(vi.mocked(drawWaypointRobots).mock.calls.map((call) => [...new Set(call[2].map((w) => w.stroke))]))
    .toEqual([[STEP_PALETTE[0]], [STEP_PALETTE[1]]]);
});

test("the playback robot stopped at the auto's end leaves the end outline its route's color, and shows anywhere else", () => {
  render(<AutoCanvas />); drawFrame();
  const gold = () => vi.mocked(drawRobot).mock.calls.filter((call) => call[6]?.chassisStroke === "#ffc544");
  const total = useAutoEditorStore.getState().timeline.totalS;
  vi.mocked(drawRobot).mockClear();
  act(() => useAutoEditorStore.getState().setCursorS(total)); drawFrame();
  expect(gold()).toEqual([]);
  // the end outline still stands, in the route's color, its front marked though the planner picks its heading.
  expect(vi.mocked(drawWaypointRobots).mock.calls.at(-1)![2].map((w) => [w.x, w.y, w.stroke, w.front])).toEqual([[4, 2, STEP_PALETTE[0], true]]);

  // stopped partway, the playhead's robot shows.
  vi.mocked(drawRobot).mockClear();
  act(() => useAutoEditorStore.getState().setCursorS(total / 2)); drawFrame();
  expect(gold().map((call) => call.slice(1, 3))).toEqual([currentTransform().fieldToPx(3, 2)]);
});

test("the playback robot shows while playback runs, on an outline at the start or at a waypoint", () => {
  useProjectStore.getState().updatePath("route", { waypoints: path("route", [[2, 2], [3, 2], [4, 2]]).waypoints });
  useAutoEditorStore.getState().setPlan("route", { ...plan([[2, 2], [3, 2], [4, 2]]), waypointTimes: new Float64Array([0, 1, 2]) });
  const gold = () => vi.mocked(drawRobot).mock.calls.filter((call) => call[6]?.chassisStroke === "#ffc544").map((call) => call.slice(1, 3));
  render(<AutoCanvas />); drawFrame();
  expect(gold()).toEqual([]);
  vi.mocked(drawRobot).mockClear();
  act(() => useAutoEditorStore.getState().setPlaying(true)); drawFrame();
  expect(gold()).toEqual([currentTransform().fieldToPx(2, 2)]);
  vi.mocked(drawRobot).mockClear();
  act(() => useAutoEditorStore.getState().setCursorS(1)); drawFrame();
  expect(gold()).toEqual([currentTransform().fieldToPx(3, 2)]);
});

test("stopped at the auto's end in an outline's place but at another heading, the playback robot shows", () => {
  // two samples at the end time: the end outline takes the last's heading, the playhead stops on the first's.
  const samples = new Float64Array([0, 2, 2, 0, 1, 1, 3, 2, 0, 1, 2, 4, 2, 1, 1, 2, 4, 2, 0, 0]);
  useAutoEditorStore.getState().setPlan("route", { samples, count: 4, stride: 5, duration: 2, waypointTimes: new Float64Array([0, 2]) });
  render(<AutoCanvas />); drawFrame();
  const robots = vi.mocked(drawWaypointRobots).mock.calls.at(-1)![2];
  expect(robots.map((w) => [w.x, w.y, w.headingRad])).toEqual([[4, 2, 0]]);
  vi.mocked(drawRobot).mockClear();
  act(() => useAutoEditorStore.getState().setCursorS(2)); drawFrame();
  const gold = vi.mocked(drawRobot).mock.calls.filter((call) => call[6]?.chassisStroke === "#ffc544");
  expect(gold.map((call) => [...call.slice(1, 3), call[4]])).toEqual([[...currentTransform().fieldToPx(4, 2), 1]]);
});

test("a Setlist join draws one outline and one dot, the starting route's, and the pointer there finds that route", () => {
  useProjectStore.setState((store) => ({ paths: { ...store.paths, second: path("second", [[4, 2], [6, 3]]) } }));
  setRoot([
    { id: "drive", kind: "composer", composerId: "route" },
    { id: "d2", kind: "composer", composerId: "second" },
  ]);
  useAutoEditorStore.getState().setPlan("second", plan([[4, 2], [5, 2.5], [6, 3]]));
  render(<AutoCanvas />); drawFrame();
  const t = currentTransform();
  expect(vi.mocked(drawWaypointRobots).mock.calls.map((call) => call[2].map((w) => [w.x, w.y, w.stroke]))).toEqual([
    [],
    [[4, 2, STEP_PALETTE[1]], [6, 3, STEP_PALETTE[1]]],
  ]);
  const r = pointRadiusPx("waypoint", t, 1);
  expect(vi.mocked(drawWaypointDot).mock.calls.map((call) => call.slice(1))).toEqual([
    [...t.fieldToPx(2, 2), r, STEP_PALETTE[0]],
    [...t.fieldToPx(4, 2), r, STEP_PALETTE[1]], [...t.fieldToPx(6, 3), r, STEP_PALETTE[1]],
  ]);
  const canvas = screen.getByTestId("auto-canvas");
  pointer(canvas, "pointermove", ...t.fieldToPx(4, 2), 0, 0);
  expect(useAutoEditorStore.getState().hoverNodeId).toBe("d2");
  // hovering the route that ends there keeps the join the starting route's.
  vi.mocked(drawWaypointRobots).mockClear();
  act(() => useAutoEditorStore.getState().setHover("drive")); drawFrame();
  expect(vi.mocked(drawWaypointRobots).mock.calls.map((call) => call[2].map((w) => [w.x, w.y, w.stroke]))).toEqual([
    [[4, 2, STEP_PALETTE[1]], [6, 3, STEP_PALETTE[1]]],
    [],
  ]);
});

test("playback wheels hold their strafe angle through a stop when scrubbing either direction", () => {
  useProjectStore.getState().updatePath("route", { waypoints: path("route", [[2, 2], [2, 3], [2, 4]]).waypoints });
  const planned = plan([[2, 2], [2, 3], [2, 3], [2, 3], [2, 3], [2, 4]]);
  for (const index of [1, 2, 3, 4]) planned.samples[index * planned.stride + 4] = 0;
  useAutoEditorStore.getState().setPlan("route", { ...planned, waypointTimes: new Float64Array([0, 2, 5]) });
  render(<AutoCanvas />);
  drawFrame();

  for (const time of [0.5, 2, 3, 4.5, 2, 0.5]) {
    vi.mocked(drawRobot).mockClear();
    act(() => useAutoEditorStore.getState().setCursorS(time));
    drawFrame();
    const cursorRobot = vi.mocked(drawRobot).mock.calls.at(-1)!;
    expect(cursorRobot[6]?.chassisStroke).toBe("#ffc544");
    const angles = Object.values(cursorRobot[6]?.moduleAngles ?? {});
    expect(angles).toHaveLength(4);
    for (const angle of angles) expect(angle).toBeCloseTo(Math.PI / 2);
  }
});

test("camera controls and a pan ending over an unused path do not edit the auto", () => {
  render(<AutoCanvas />);
  drawFrame();
  const before = useAutoEditorStore.getState();
  const beforeProject = JSON.stringify(useProjectStore.getState().autos);
  const canvas = screen.getByTestId("auto-canvas");
  fireEvent.click(screen.getByRole("button", { name: "Blue side" }));
  fireEvent.click(screen.getByRole("button", { name: "Full field" }));
  fireEvent.click(screen.getByRole("button", { name: "Zoom in" }));
  fireEvent.click(screen.getByRole("button", { name: "Zoom out" }));
  const [x, y] = cameraTransform(frame, fitFieldCamera(frame)).fieldToPx(13, 6);
  pointer(canvas, "pointerdown", x, y, 1, 4);
  pointer(canvas, "pointermove", x + 40, y, 1, 4);
  pointer(canvas, "pointerup", x + 40, y, 1, 0);
  fireEvent.click(canvas, { clientX: x + 40, clientY: y });
  expect(useAutoEditorStore.getState()).toMatchObject({
    auto: before.auto, dirty: before.dirty, semanticRevision: before.semanticRevision,
    past: before.past, future: before.future, selectedNodeId: before.selectedNodeId,
  });
  expect(JSON.stringify(useProjectStore.getState().autos)).toBe(beforeProject);
  expect(useSettingsStore.getState().defaultFieldFocus).toBe("full");
});

test("opening another auto restores the default focus", () => {
  useSettingsStore.getState().update({ defaultFieldFocus: "alliance" });
  render(<AutoCanvas />);
  fireEvent.click(screen.getByRole("button", { name: "Full field" }));
  act(() => {
    const next = useProjectStore.getState().newAuto("Next auto");
    useAutoEditorStore.getState().loadAuto(next.id);
  });
  expect(screen.getByRole("button", { name: "Blue side" })).toHaveAttribute("aria-pressed", "true");
  expect(screen.getByRole("button", { name: "Fit auto" })).toBeDisabled();
});

test("opening another auto discards hit targets from the previous document", () => {
  render(<AutoCanvas />);
  drawFrame();
  act(() => {
    const next = useProjectStore.getState().newAuto("Next auto");
    useAutoEditorStore.getState().loadAuto(next.id);
  });
  const [x, y] = cameraTransform(frame, fitFieldCamera(frame)).fieldToPx(3, 2);
  fireEvent.click(screen.getByTestId("auto-canvas"), { clientX: x, clientY: y });
  expect(useAutoEditorStore.getState().selectedNodeId).toBeNull();
  expect(useAutoEditorStore.getState().auto!.root.children).toHaveLength(0);
});

test("auto rotation markers stay on the returning leg of a closed path", () => {
  useProjectStore.getState().updatePath("route", {
    waypoints: path("route", [[1, 4], [8, 4], [1, 4]]).waypoints,
    rotTargets: [{ id: "return", kind: "angle", segment: 2, at: 0.5, rad: 90 * (Math.PI / 180) }],
  });
  useAutoEditorStore.getState().setPlan("route", {
    // the return leg bends at (4.5, 2), halfway along its path.
    ...plan([[1, 4], [4, 6], [8, 4], [4.5, 2], [1, 4]]),
    waypointTimes: new Float64Array([0, 2, 4]),
  });
  render(<AutoCanvas />);
  drawFrame();
  expect(vi.mocked(drawRotationMarkers).mock.calls.at(-1)?.[1]).toEqual(quantizeDocument([
    { id: "return", kind: "angle", x: 4.5, y: 2, headingRad: Math.PI / 2 },
  ]));
});

const setRoot = (children: import("../features/autos/tree").SetlistNode[]) => {
  const id = useAutoEditorStore.getState().auto!.id;
  useProjectStore.getState().updateAuto(id, { root: { id: "root", kind: "group", type: "sequence", children } });
  useAutoEditorStore.getState().loadAuto(id);
};
const withSecondPath = () => {
  useProjectStore.setState((store) => ({ paths: { ...store.paths, second: path("second", [[6, 4], [8, 4]]) } }));
};
const textAt = (text: string) => texts.filter((t) => t.text === text).at(-1);
const expectAt = (text: string, x: number, y: number) => {
  const [px, py] = currentTransform().fieldToPx(x, y);
  const label = textAt(text);
  expect(label, text).toBeDefined();
  expect(label!.x).toBeCloseTo(px, 5);
  expect(Math.abs(label!.y - py)).toBeLessThanOrEqual(1);
};

/** each step icon the field drew, by kind, center and color, in drawing order. */
const icons = () => vi.mocked(drawStepIcon).mock.calls.map(([, kind, x, y, , color]) => ({ kind, x, y, color }));
const near = (x: number, y: number, fx: number, fy: number, px: number) => {
  const [tx, ty] = currentTransform().fieldToPx(fx, fy);
  return Math.hypot(x - tx, y - ty) <= px;
};

test("routes take their step's color, and every drive and command shows its step number, in a dot of its color", () => {
  withSecondPath();
  setRoot([
    { id: "drive", kind: "composer", composerId: "route" },
    { id: "c", kind: "command", commandId: "intake", estDurationS: 0.5 },
    { id: "d2", kind: "composer", composerId: "second" },
  ]);
  useAutoEditorStore.getState().setPlan("route", plan([[2, 2], [3, 2], [4, 2]]));
  useAutoEditorStore.getState().setPlan("second", plan([[6, 4], [7, 4], [8, 4]]));
  render(<AutoCanvas />); drawFrame();
  const routeColors = new Set(strokes.map((s) => s.style));
  expect(routeColors).toContain(STEP_PALETTE[0]);
  // the second drive takes the next color; the command between them, which does not drive, takes none of the palette.
  expect(routeColors).toContain(STEP_PALETTE[1]);
  expect(routeColors).not.toContain("#4a90d9");
  // at rest every drive's number is on its route and the command's on its marker, each in a dot of its color,
  // with an ink that reads on it.
  expect(vi.mocked(drawNumberDot).mock.calls.map((call) => [call[4], call[5]]))
    .toEqual([[1, STEP_PALETTE[0]], [3, STEP_PALETTE[1]], [2, commandColor("intake")]]);
  expectAt("1", 3, 2);
  expectAt("3", 7, 4);
  expect(textAt("3")!.style).toBe(inkOn(STEP_PALETTE[1]));
  // the command after the first drive is its kind's icon, in its command color, beside where that drive ends.
  expect(icons()).toEqual([expect.objectContaining({ kind: "command", color: commandColor("intake") })]);
  expect(near(icons()[0].x, icons()[0].y, 4, 2, 32)).toBe(true);

  // the pointer and the selection change none of them.
  act(() => useAutoEditorStore.getState().setHover("d2"));
  texts = []; vi.mocked(drawNumberDot).mockClear(); drawFrame();
  expect(vi.mocked(drawNumberDot)).toHaveBeenCalledTimes(3);
  act(() => { useAutoEditorStore.getState().setHover(null); useAutoEditorStore.getState().selectNode("drive"); });
  texts = []; drawFrame();
  expectAt("1", 3, 2);
  expectAt("3", 7, 4);
  // a number dot is a hit target for its step, as the route is.
  const one = textAt("1")!;
  fireEvent.click(screen.getByTestId("auto-canvas"), { clientX: one.x, clientY: one.y });
  expect(useAutoEditorStore.getState().selectedNodeId).toBe("drive");
});

test("a drive's number stays on its route while focus and the pointer come and go, and the markers hold still", () => {
  withSecondPath();
  setRoot([
    { id: "drive", kind: "composer", composerId: "route" },
    { id: "c", kind: "command", commandId: "intake", estDurationS: 0.5 },
    { id: "d2", kind: "composer", composerId: "second" },
  ]);
  useAutoEditorStore.getState().setPlan("route", plan([[2, 2], [3, 2], [4, 2]]));
  useAutoEditorStore.getState().setPlan("second", plan([[6, 4], [7, 4], [8, 4]]));
  render(<AutoCanvas />); drawFrame();
  const rest = icons();
  act(() => useAutoEditorStore.getState().setFocusedNode("d2"));
  texts = []; vi.mocked(drawStepIcon).mockClear(); drawFrame();
  expectAt("3", 7, 4);
  // every drive's number has its place, drawn or not, so the markers do not move when one shows.
  expect(icons()).toEqual(rest);
  const canvas = screen.getByTestId("auto-canvas");
  pointer(canvas, "pointermove", ...currentTransform().fieldToPx(3, 2), 0, 0);
  expect(useAutoEditorStore.getState().hoverNodeId).toBe("drive");
  texts = []; drawFrame();
  expectAt("1", 3, 2);
  expectAt("3", 7, 4);
  fireEvent.pointerLeave(canvas);
  texts = []; drawFrame();
  expect(useAutoEditorStore.getState().hoverNodeId).toBeNull();
  expectAt("3", 7, 4);
  expectAt("1", 3, 2);
});

test("a two-digit step number reads at 10 px or more", () => {
  const ctx = document.createElement("canvas").getContext("2d")!;
  drawNumberDot(ctx, 0, 0, 9, 12, "#e737d4", 1);
  expect(Number(/(\d+(?:\.\d+)?)px/.exec(String(ctx.font))![1])).toBeGreaterThanOrEqual(10);
});

test("a lit route's number moves along the route off a waypoint dot", () => {
  // a waypoint at the middle of the route: the number takes the next share of it that is clear.
  useProjectStore.getState().updatePath("route", { waypoints: path("route", [[2, 2], [4, 2], [6, 2]]).waypoints });
  useAutoEditorStore.getState().setPlan("route", plan([[2, 2], [2.5, 2], [3, 2], [3.5, 2], [4, 2], [4.5, 2], [5, 2], [5.5, 2], [6, 2]]));
  useAutoEditorStore.getState().selectNode("drive");
  render(<AutoCanvas />); drawFrame();
  // share 0.5 lands on the middle dot at (4, 2); 0.4 lands on (3.5, 2), clear of it.
  expectAt("1", 3.5, 2);
  expect(texts.filter((text) => text.text === "1")).toHaveLength(1);
});

test("each drive draws with the path editor's route helpers in its step's color", () => {
  withSecondPath();
  useProjectStore.getState().updatePath("route", { waypoints: path("route", [[2, 2], [3, 2.5], [4, 2]]).waypoints });
  setRoot([
    { id: "drive", kind: "composer", composerId: "route" },
    { id: "d2", kind: "composer", composerId: "second" },
  ]);
  useAutoEditorStore.getState().setPlan("route", { ...plan([[2, 2], [3, 2.5], [4, 2]]), waypointTimes: new Float64Array([0, 1, 2]) });
  useAutoEditorStore.getState().setPlan("second", plan([[6, 4], [7, 4], [8, 4]]));
  render(<AutoCanvas />); drawFrame();
  const t = currentTransform();
  const lines = vi.mocked(drawRouteLine).mock.calls;
  // both routes' dark shades first, so neither darkens the other, then each route in its step's color.
  expect(lines.map((call) => [call[3], call[4], call[5]])).toEqual([
    [1, ROUTE_SHADE, ROUTE_LINE_PX + 2 * ROUTE_SHADE_PX], [1, ROUTE_SHADE, ROUTE_LINE_PX + 2 * ROUTE_SHADE_PX],
    [1, STEP_PALETTE[0], ROUTE_LINE_PX], [1, STEP_PALETTE[1], ROUTE_LINE_PX],
  ]);
  // a dot on every authored waypoint, sized as the path editor's, in the step's color.
  const dots = vi.mocked(drawWaypointDot).mock.calls.map((call) => call.slice(1));
  const r = pointRadiusPx("waypoint", t, 1);
  expect(dots).toEqual([
    [...t.fieldToPx(2, 2), r, STEP_PALETTE[0]], [...t.fieldToPx(3, 2.5), r, STEP_PALETTE[0]], [...t.fieldToPx(4, 2), r, STEP_PALETTE[0]],
    [...t.fieldToPx(6, 4), r, STEP_PALETTE[1]], [...t.fieldToPx(8, 4), r, STEP_PALETTE[1]],
  ]);
  // a robot outline at the path editor's opacity on every waypoint; the start robot stands at the auto's start.
  const robots = vi.mocked(drawWaypointRobots).mock.calls;
  expect(robots.map((call) => [call[2].map((w) => [w.x, w.y, w.stroke]), call[6]])).toEqual([
    [[[3, 2.5, STEP_PALETTE[0]], [4, 2, STEP_PALETTE[0]]], WAYPOINT_ROBOT_ALPHA],
    [[[6, 4, STEP_PALETTE[1]], [8, 4, STEP_PALETTE[1]]], WAYPOINT_ROBOT_ALPHA],
  ]);
  // a waypoint dot selects its drive.
  const [x, y] = t.fieldToPx(3, 2.5);
  fireEvent.click(screen.getByTestId("auto-canvas"), { clientX: x + r - 1, clientY: y });
  expect(useAutoEditorStore.getState().selectedNodeId).toBe("drive");
});

test("a command in a group with a drive sits where that drive is when the command starts", () => {
  withSecondPath();
  setRoot([
    { id: "drive", kind: "composer", composerId: "route" },
    { id: "g", kind: "group", type: "parallel", children: [
      { id: "d2", kind: "composer", composerId: "second" },
      { id: "c", kind: "command", commandId: "intake", estDurationS: 0.5 },
    ] },
  ]);
  useAutoEditorStore.getState().setPlan("route", plan([[2, 2], [3, 2], [4, 2]]));
  useAutoEditorStore.getState().setPlan("second", plan([[6, 4], [7, 4], [8, 4]]));
  render(<AutoCanvas />); drawFrame();
  // the command's icon sits beside the second drive's start, off its waypoint dot.
  const [icon] = icons();
  expect(icon.kind).toBe("command");
  expect(near(icon.x, icon.y, 6, 4, 32)).toBe(true);
});

test("a command partway through a drive's group sits on the route at its start time", () => {
  setRoot([
    { id: "dl", kind: "group", type: "deadline", children: [
      { id: "drive", kind: "composer", composerId: "route" },
      { id: "q", kind: "group", type: "sequence", children: [
        { id: "w", kind: "wait", seconds: 1 },
        { id: "c", kind: "command", commandId: "intake" },
      ] },
    ] },
  ]);
  useAutoEditorStore.getState().setPlan("route", plan([[2, 2], [3, 2], [4, 2], [5, 2], [6, 2]]));
  render(<AutoCanvas />); drawFrame();
  // the wait sits where the drive starts, beside the start robot; the command a second in, on the route at (3, 2).
  const command = icons().find((icon) => icon.kind === "command")!;
  expect(near(command.x, command.y, 3, 2, 0.5)).toBe(true);
});

/** the start robot's draw call: its fill is its color at 0.16. */
const startRobot = () => vi.mocked(drawRobot).mock.calls.find((call) => call[6]?.chassisFill?.endsWith(",0.16)"))!;
/** the start flag's pole foot and top, px: on the start robot's footprint corner nearest the canvas's top right. */
const flagAt = (x: number, y: number, headingRad: number) => {
  const snap = parseRobot(useRobotStore.getState().config);
  const t = currentTransform();
  const [cx, cy] = t.fieldToPx(x, y);
  const front = snap.driveLenM / 2 + snap.bumper.front, back = snap.driveLenM / 2 + snap.bumper.back;
  const left = snap.driveWidM / 2 + snap.bumper.left, right = snap.driveWidM / 2 + snap.bumper.right;
  const [fx, fy] = [[front, left], [front, -right], [-back, -right], [-back, left]]
    .map(([lx, ly]) => modScreen(cx, cy, t.scale, headingRad, lx, ly))
    .reduce((best, c) => c[0] - c[1] > best[0] - best[1] ? c : best);
  return { x: fx, y: fy, top: fy - 16 };
};
/** the flag's pennant: the fill whose path runs through the pennant's far top corner, 11 px right of the pole's top. */
const pennant = (flag: ReturnType<typeof flagAt>) =>
  fills.find((f) => f.pts.some(([px, py]) => Math.abs(px - (flag.x + 11)) < 1e-6 && Math.abs(py - flag.top) < 1e-6));
/** the pixel boxes of the start robot and its flag, rebuilt from what the canvas drew. */
const startBoxes = () => {
  const snap = parseRobot(useRobotStore.getState().config);
  const reach = Math.hypot(snap.driveLenM + snap.bumper.front + snap.bumper.back,
    snap.driveWidM + snap.bumper.left + snap.bumper.right) / 2 * currentTransform().scale;
  const robot = startRobot();
  const flag = flagAt(...currentTransform().pxToField(robot[1], robot[2]), robot[4]);
  return [
    { x0: robot[1] - reach, y0: robot[2] - reach, x1: robot[1] + reach, y1: robot[2] + reach },
    { x0: flag.x - 2, y0: flag.top - 2, x1: flag.x + 13, y1: flag.y + 2 },
  ];
};
const iconBox = (icon: { x: number; y: number }) => ({ x0: icon.x - 10, y0: icon.y - 10, x1: icon.x + 10, y1: icon.y + 10 });
const overlaps = (a: { x0: number; y0: number; x1: number; y1: number }, b: typeof a) =>
  a.x0 < b.x1 && b.x0 < a.x1 && a.y0 < b.y1 && b.y0 < a.y1;

test("steps that start at the start spot share one plate clear of the start robot and its flag, their icons in step order", () => {
  setRoot([
    ...Array.from({ length: 8 }, (_, i) => ({ id: `c${i}`, kind: "command" as const, commandId: "intake" })),
    { id: "drive", kind: "composer", composerId: "route" },
  ]);
  render(<AutoCanvas />); drawFrame();
  const boxes = startBoxes();
  const drawn = icons();
  expect(drawn).toHaveLength(8);
  // one plate holds them, in rows of six read left to right, top to bottom.
  expect(vi.mocked(drawMarkerPlate)).toHaveBeenCalledTimes(1);
  expect(fills.filter((fill) => fill.style === PLATE_FILL)).toHaveLength(1);
  const order = drawn.map((icon, i) => ({ i, row: Math.round(icon.y), x: icon.x }))
    .sort((a, b) => a.row - b.row || a.x - b.x).map(({ i }) => i);
  expect(order).toEqual([0, 1, 2, 3, 4, 5, 6, 7]);
  for (const [n, icon] of drawn.entries()) {
    for (const box of boxes) expect(overlaps(iconBox(icon), box), `icon ${n + 1}`).toBe(false);
  }
  // each icon is its own step's target.
  const canvas = screen.getByTestId("auto-canvas");
  fireEvent.click(canvas, { clientX: drawn[3].x, clientY: drawn[3].y });
  expect(useAutoEditorStore.getState().selectedNodeId).toBe("c3");
  pointer(canvas, "pointermove", drawn[5].x, drawn[5].y, 0, 0);
  expect(useAutoEditorStore.getState().hoverNodeId).toBe("c5");
});

test("hovering the start robot or its flag names it Start", () => {
  render(<AutoCanvas />); drawFrame();
  const canvas = screen.getByTestId("auto-canvas");
  const robot = startRobot();
  pointer(canvas, "pointermove", robot[1] - 3, robot[2] - 3, 0, 0);
  expect(canvas).toHaveAttribute("title", "Start");
  const flag = flagAt(2, 2, 0);
  pointer(canvas, "pointermove", flag.x + 5, flag.top + 3, 0, 0);
  expect(canvas).toHaveAttribute("title", "Start");
  pointer(canvas, "pointermove", ...currentTransform().fieldToPx(8, 6), 0, 0);
  expect(canvas).toHaveAttribute("title", "");
  pointer(canvas, "pointermove", robot[1], robot[2], 0, 0);
  fireEvent.pointerLeave(canvas);
  expect(canvas).toHaveAttribute("title", "");
});

test("the start robot and its flag take the starting path's color, at the first path's start, whatever start pose the auto saved", () => {
  render(<AutoCanvas />); drawFrame();
  const fromPath = vi.mocked(drawRobot).mock.calls.filter((call) => call[6]?.chassisFill?.endsWith(",0.16)"));
  expect(fromPath.map((call) => [...call.slice(1, 3), call[6]?.chassisStroke]))
    .toEqual([[...currentTransform().fieldToPx(2, 2), STEP_PALETTE[0]]]);
  expect(textAt("Start")).toBeUndefined();
  expect(pennant(flagAt(2, 2, 0))).toMatchObject({ style: STEP_PALETTE[0], alpha: 1 });

  // a start pose saved on the auto leaves the start robot at the first path's start.
  vi.mocked(drawRobot).mockClear(); fills = [];
  act(() => useAutoEditorStore.getState().setAutoField({ startPose: { x: 8, y: 4, headingRad: 1 } }));
  drawFrame();
  const starts = vi.mocked(drawRobot).mock.calls.filter((call) => call[6]?.chassisFill?.endsWith(",0.16)"));
  expect(starts.map((call) => [...call.slice(1, 3), call[6]?.chassisStroke]))
    .toEqual([[...currentTransform().fieldToPx(2, 2), STEP_PALETTE[0]]]);
});

test("clicking a step marker selects that step and hovering it lights it", () => {
  setRoot([
    { id: "drive", kind: "composer", composerId: "route" },
    { id: "c", kind: "command", commandId: "intake", estDurationS: 0.5 },
  ]);
  useAutoEditorStore.getState().setPlan("route", plan([[2, 2], [3, 2], [4, 2]]));
  render(<AutoCanvas />); drawFrame();
  const canvas = screen.getByTestId("auto-canvas");
  const [{ x, y }] = icons();
  pointer(canvas, "pointermove", x + 4, y - 4, 0, 0);
  expect(useAutoEditorStore.getState().hoverNodeId).toBe("c");
  fireEvent.click(canvas, { clientX: x + 4, clientY: y - 4 });
  expect(useAutoEditorStore.getState().selectedNodeId).toBe("c");
});

const SELECTED_RING = "#efefef";
const solid = (color: string) => strokes.filter((s) => s.style === color && s.dash.length === 0);

test("with playback stopped every step is at full opacity, and the selected and hovered steps take a white ring and one in their own color", () => {
  withSecondPath();
  setRoot([
    { id: "drive", kind: "composer", composerId: "route" },
    { id: "c", kind: "command", commandId: "intake", estDurationS: 0.5 },
    { id: "d2", kind: "composer", composerId: "second" },
  ]);
  useAutoEditorStore.getState().setPlan("route", plan([[2, 2], [3, 2], [4, 2]]));
  useAutoEditorStore.getState().setPlan("second", plan([[6, 4], [7, 4], [8, 4]]));
  render(<AutoCanvas />); drawFrame();
  expect(strokes.every((s) => s.alpha === 1)).toBe(true);
  expect(strokes.some((s) => s.style === SELECTED_RING)).toBe(false);

  // a paused playhead partway through fades nothing either.
  strokes = []; fills = []; texts = [];
  act(() => {
    const st = useAutoEditorStore.getState();
    st.selectNode("d2"); st.setHover("c"); st.setCursorS(1);
  });
  drawFrame();
  expect(strokes.every((s) => s.alpha === 1)).toBe(true);
  expect(fills.every((f) => f.alpha === 1)).toBe(true);
  expect(texts.every((t) => t.alpha === 1)).toBe(true);
  expect(vi.mocked(drawWaypointRobots).mock.calls.every((call) => call[6] === WAYPOINT_ROBOT_ALPHA)).toBe(true);
  // the selected drive widens over a white outline, parted from it by a dark gap; the other keeps the path editor's width.
  expect(solid(SELECTED_RING)[0]).toMatchObject({ width: 10 });
  expect(solid("rgba(8,10,14,0.55)").some((s) => s.width === 6)).toBe(true);
  expect(solid(STEP_PALETTE[1])[0]).toMatchObject({ width: 4 });
  expect(solid(STEP_PALETTE[0])[0]).toMatchObject({ width: ROUTE_LINE_PX });
  // The hovered command's icon is ringed in its own color, the one the step list shares.
  expect(solid(hoverRingColor(commandColor("intake"))).some((stroke) => stroke.width === 1.5)).toBe(true);
  // the selected drive shows its number.
  expect(textAt("3")).toMatchObject({ alpha: 1 });
});

test("while playback runs the steps under the playhead stay lit and the rest fade, and pausing restores them", () => {
  withSecondPath();
  setRoot([
    { id: "drive", kind: "composer", composerId: "route" },
    { id: "d2", kind: "composer", composerId: "second" },
    { id: "c", kind: "command", commandId: "intake", estDurationS: 0.5 },
  ]);
  useAutoEditorStore.getState().setPlan("route", plan([[2, 2], [3, 2], [4, 2]]));
  useAutoEditorStore.getState().setPlan("second", plan([[6, 4], [7, 4], [8, 4]]));
  render(<AutoCanvas />); drawFrame();
  const second = useAutoEditorStore.getState().timeline.drives.find((d) => d.stepId === "d2")!;
  act(() => useAutoEditorStore.getState().setCursorS((second.startS + second.endS) / 2));
  strokes = []; texts = []; vi.mocked(drawWaypointRobots).mockClear();
  act(() => useAutoEditorStore.getState().setPlaying(true)); drawFrame();
  expect(solid(STEP_PALETTE[1])[0]).toMatchObject({ alpha: 1, width: ROUTE_LINE_PX });
  expect(solid(STEP_PALETTE[0])[0]).toMatchObject({ alpha: 0.3 });
  // the command after the playhead's drive fades with the rest.
  expect(solid(commandColor("intake")).every((stroke) => stroke.alpha < 1)).toBe(true);
  expect(vi.mocked(drawWaypointRobots).mock.calls.map((call) => call[6]))
    .toEqual([WAYPOINT_ROBOT_ALPHA * 0.3, WAYPOINT_ROBOT_ALPHA]);

  // selecting during playback rings the step; the fade still follows the playhead.
  strokes = [];
  act(() => useAutoEditorStore.getState().selectNode("drive")); drawFrame();
  expect(solid(STEP_PALETTE[0])[0]).toMatchObject({ alpha: 0.3, width: 4 });
  expect(solid(STEP_PALETTE[1])[0]).toMatchObject({ alpha: 1 });

  strokes = []; texts = [];
  act(() => useAutoEditorStore.getState().setPlaying(false)); drawFrame();
  expect(strokes.every((s) => s.alpha === 1)).toBe(true);
  expect(solid(commandColor("intake")).length).toBeGreaterThan(0);
});

test("steps that start at one place share one plate, a command, then another, then a wait, each icon selecting its own step", () => {
  setRoot([
    { id: "drive", kind: "composer", composerId: "route" },
    { id: "a", kind: "command", commandId: "intake" },
    { id: "b", kind: "command", commandId: "shoot" },
    { id: "w", kind: "wait", seconds: 0.5 },
  ]);
  useAutoEditorStore.getState().setPlan("route", plan([[2, 2], [3, 2], [4, 2]]));
  render(<AutoCanvas />); drawFrame();
  const drawn = icons();
  expect(drawn.map((icon) => [icon.kind, icon.color])).toEqual([
    ["command", commandColor("intake")], ["command", commandColor("shoot")], ["wait", STEP_NEUTRAL],
  ]);
  expect(vi.mocked(drawMarkerPlate)).toHaveBeenCalledTimes(1);
  // one row, in step order, 20 px apart.
  expect(new Set(drawn.map((icon) => Math.round(icon.y))).size).toBe(1);
  expect(drawn[1].x - drawn[0].x).toBeCloseTo(20, 5);
  expect(drawn[2].x - drawn[1].x).toBeCloseTo(20, 5);
  // the commands carry their step numbers; the wait does not.
  expect(texts.filter((text) => /^\+?\d+$/.test(text.text)).map((text) => text.text)).toEqual(["1", "2", "3"]);
  const canvas = screen.getByTestId("auto-canvas");
  for (const [id, icon] of [["a", drawn[0]], ["b", drawn[1]], ["w", drawn[2]]] as const) {
    fireEvent.click(canvas, { clientX: icon.x, clientY: icon.y });
    expect(useAutoEditorStore.getState().selectedNodeId).toBe(id);
  }
  // the selected step's icon takes the white ring.
  strokes = []; drawFrame();
  expect(strokes.some((stroke) => stroke.style === SELECTED_RING && stroke.width === 1.5)).toBe(true);
});

test("a connecting drive draws dashed in its step's color and selects that step", () => {
  withSecondPath();
  setRoot([
    { id: "drive", kind: "composer", composerId: "route" },
    { id: "d2", kind: "composer", composerId: "second" },
  ]);
  useAutoEditorStore.getState().setPlan("route", plan([[2, 2], [3, 2], [4, 2]]));
  useAutoEditorStore.getState().setPlan("second", plan([[6, 4], [7, 4], [8, 4]]));
  useAutoEditorStore.getState().setConnections([{
    nodeId: "d2", routeNodeId: "d2", composerId: "second", toName: "second", to: { xM: 6, yM: 4, headingRad: 0 },
    from: { xM: 4, yM: 2, headingRad: null }, fromName: "route",
    distanceM: Math.hypot(2, 2), headingRad: 0,
  }]);
  useAutoEditorStore.getState().setPlan(connectorKey("d2"), plan([[4, 2], [5, 3], [6, 4]]));
  render(<AutoCanvas />); drawFrame();
  const dashed = strokes.filter((stroke) => stroke.dash.length > 0);
  expect(dashed.map((stroke) => stroke.style)).toContain(STEP_PALETTE[1]);
  expect(strokes.filter((stroke) => stroke.dash.length === 0).map((stroke) => stroke.style)).toContain(STEP_PALETTE[1]);
  const context = vi.mocked(drawFieldBackdrop).mock.calls.at(-1)![0];
  expect(context.lineTo).toHaveBeenCalledWith(...currentTransform().fieldToPx(5, 3));

  // the connector's time belongs to its step, so its badge and the playback move with it.
  expect(useAutoEditorStore.getState().timeline.totalS).toBe(6);
  expect(useAutoEditorStore.getState().timeline.poseAt(3)).toMatchObject({ x: 5, y: 3 });

  const canvas = screen.getByTestId("auto-canvas");
  const [x, y] = currentTransform().fieldToPx(4.5, 2.5);
  pointer(canvas, "pointermove", x, y, 0, 0);
  expect(useAutoEditorStore.getState().hoverNodeId).toBe("d2");
  fireEvent.click(canvas, { clientX: x, clientY: y });
  expect(useAutoEditorStore.getState().selectedNodeId).toBe("d2");

  // with the playhead running the other step, the connector fades with its own step.
  fireEvent.pointerLeave(canvas);
  strokes = [];
  act(() => {
    const st = useAutoEditorStore.getState();
    st.selectNode(null); st.setCursorS(1); st.setPlaying(true);
  });
  drawFrame();
  expect(strokes.some((stroke) => stroke.dash.length > 0)).toBe(true);
  expect(strokes.filter((stroke) => stroke.dash.length > 0).every((stroke) => stroke.alpha === 0.3)).toBe(true);
});

test("a drive step's own commands extend its robot outlines and the playback robot as its run plans them", () => {
  const OUT = { frontM: 0.3, backM: 0, leftM: 0, rightM: 0 };
  useRobotStore.setState((store) => ({ config: { ...store.config, extensions: [{ id: "out", name: "Intake out", extension: OUT }] } }));
  useBindingsStore.setState({ bindings: { version: 1, sensors: [], commands: [
    { id: "deploy", label: "Deploy", effect: { kind: "set", target: { ref: "out" } }, driveOwnership: "none",
      codeRefs: { java: "deployCommand", python: "deploy_command", cpp: "makeDeploy" } },
  ] } });
  const extensions = () => vi.mocked(drawWaypointRobots).mock.calls.flatMap((call) => call[2].map((robot) => robot.extension ?? null));
  render(<AutoCanvas />); drawFrame();
  expect(extensions()).toEqual([null]);
  vi.mocked(drawWaypointRobots).mockClear();
  act(() => setRoot([{ id: "drive", kind: "composer", composerId: "route", commands: [{ id: "r", phase: "during", commandId: "deploy" }] }]));
  act(() => useAutoEditorStore.getState().setPlan("route", plan([[2, 2], [3, 2], [4, 2]])));
  drawFrame();
  expect(extensions()).toEqual([OUT]);
  vi.mocked(drawRobot).mockClear();
  act(() => useAutoEditorStore.getState().setCursorS(1)); drawFrame();
  expect(vi.mocked(drawRobot).mock.calls.at(-1)![6]?.extension).toEqual(OUT);
});


test("places a center-origin pack's field around (0, 0) and its blue side where its blue structures are", () => {
  const pack = { ...centerPack(), fieldLen: 16, fieldWid: 8, shapes: centerPack().shapes.filter((shape) => shape.id === "hub") };
  usePackStore.setState({ packs: { [pack.id]: packDocFromGamePack(pack) }, activePackId: pack.id });
  try {
    render(<AutoCanvas />);
    fireEvent.click(screen.getByRole("button", { name: "Full field" }));
    drawFrame();
    const full = currentTransform();
    expect(full).toMatchObject({ minX: -8, maxX: 8, minY: -4, maxY: 4 });
    expect(full.pxToField(400, 300)).toEqual([0, 0]);
    fireEvent.click(screen.getByRole("button", { name: "Blue side" }));
    drawFrame();
    expect(currentTransform().pxToField(400, 300)).toEqual([4, 0]);
  } finally { usePackStore.setState(usePackStore.getInitialState(), true); }
});
