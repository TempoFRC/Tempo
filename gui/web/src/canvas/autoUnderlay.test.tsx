import { act, cleanup, render } from "@testing-library/react";
import { afterEach, beforeEach, expect, test, vi } from "vitest";
import { useMemo } from "react";
import { CanvasStage } from "./CanvasStage";
import { ROUTE_SHADE, useAutoUnderlay } from "./AutoCanvas";
import { drawFieldBackdrop } from "./field/fieldRender";
import { draw as drawRobot } from "./robot/robotArt";
import { drawRouteLine } from "./path/routeArt";
import type { FieldTransform } from "./view/transform";
import { useAutoEditorStore } from "../features/autos/autoEditorStore";
import { useEditorStore } from "../features/paths/pathEditorStore";
import { useProjectStore, type PathProject } from "../workspace/projectStore";
import { useSettingsStore } from "../features/settings/settingsStore";
import { useRobotStore } from "../features/robot/robotStore";
import { useBindingsStore } from "../features/bindings/bindingsStore";
import { STEP_PALETTE } from "../features/autos/stepStyle";
import type { PlanResult } from "../planner/types";

vi.mock("./field/fieldRender", () => ({ drawFieldBackdrop: vi.fn() }));
vi.mock("./robot/robotArt", async (original) => ({ ...await original<typeof import("./robot/robotArt")>(), draw: vi.fn() }));
vi.mock("./path/routeArt", async (original) => {
  const actual = await original<typeof import("./path/routeArt")>();
  return { ...actual, drawRouteLine: vi.fn(actual.drawRouteLine) };
});

const frames = new Map<number, FrameRequestCallback>();
let nextFrame = 0;
let alphas: number[] = [];
const frame = () => act(() => { const pending = [...frames.values()]; frames.clear(); pending.forEach((f) => f(16)); });
const field = (): FieldTransform => vi.mocked(drawFieldBackdrop).mock.lastCall![1] as FieldTransform;
const path = (id: string, points: [number, number][]): PathProject => ({
  id, name: id, origin: "blue", createdAt: 0, updatedAt: 0, fieldLen: 16, fieldWid: 8, maxV: 4, maxA: 3, maxC: 8,
  waypoints: points.map(([x, y]) => ({ x, y, heading: { fixedRad: 0 } })),
});
const plan = (points: [number, number][]): PlanResult => ({
  samples: new Float64Array(points.flatMap(([x, y], i) => [i, x, y, 0, 1])), count: points.length, stride: 5, duration: points.length - 1,
});
/** the auto's routes the layer drew: each in one color, where the path field's own route is colored by speed. */
const autoRoutes = () => vi.mocked(drawRouteLine).mock.calls.filter(([, , , , color]) => typeof color === "string" && color !== ROUTE_SHADE)
  .map(([, px, count]) => Array.from(px.subarray(0, count * 2)));
/** the routes shaded under the layer, and the opacity each shade drew at. */
const shades = () => vi.mocked(drawRouteLine).mock.calls.filter(([, , , , color]) => color === ROUTE_SHADE)
  .map(([ctx, px, count]) => ({ route: Array.from(px.subarray(0, count * 2)), alpha: ctx.globalAlpha }));
const pixels = (points: [number, number][]) => points.flatMap(([x, y]) => field().fieldToPx(x, y));

function PathBeside({ hidden }: { hidden: string[] }) {
  const steps = useMemo(() => new Set(hidden), [hidden]);
  return <CanvasStage underlay={useAutoUnderlay(steps, 0.35)} />;
}

beforeEach(() => {
  frames.clear(); nextFrame = 0; alphas = [];
  vi.stubGlobal("requestAnimationFrame", (callback: FrameRequestCallback) => { frames.set(++nextFrame, callback); return nextFrame; });
  vi.stubGlobal("cancelAnimationFrame", (id: number) => frames.delete(id));
  vi.spyOn(HTMLCanvasElement.prototype, "getBoundingClientRect").mockReturnValue(new DOMRect(0, 0, 800, 600));
  vi.spyOn(window, "devicePixelRatio", "get").mockReturnValue(1);
  const context = document.createElement("canvas").getContext("2d")!;
  vi.spyOn(HTMLCanvasElement.prototype, "getContext").mockReturnValue({
    ...context, roundRect: vi.fn(),
    drawImage: vi.fn(function (this: CanvasRenderingContext2D) { alphas.push(this.globalAlpha); }),
  } as CanvasRenderingContext2D);
  useSettingsStore.setState(useSettingsStore.getInitialState(), true);
  useRobotStore.setState(useRobotStore.getInitialState(), true);
  useBindingsStore.setState(useBindingsStore.getInitialState(), true);
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  useAutoEditorStore.setState(useAutoEditorStore.getInitialState(), true);
  useProjectStore.setState({ ...useProjectStore.getInitialState(), paths: {
    first: path("first", [[2, 2], [4, 2]]), second: path("second", [[6, 5], [9, 5]]),
  } }, true);
  const auto = useProjectStore.getState().newAuto("Two drives");
  useProjectStore.getState().updateAuto(auto.id, { root: { id: "root", kind: "group", type: "sequence", children: [
    { id: "s1", kind: "composer", composerId: "first" }, { id: "s2", kind: "composer", composerId: "second" },
  ] } });
  useAutoEditorStore.getState().loadAuto(auto.id);
  useAutoEditorStore.getState().setPlan("first", plan([[2, 2], [3, 2], [4, 2]]));
  useAutoEditorStore.getState().setPlan("second", plan([[6, 5], [9, 5]]));
  // the first path is the one edited, on the field under which the auto lies.
  useEditorStore.getState().loadProject(useProjectStore.getState().paths.first);
  vi.mocked(drawFieldBackdrop).mockClear(); vi.mocked(drawRouteLine).mockClear(); vi.mocked(drawRobot).mockClear();
});
afterEach(() => { cleanup(); vi.restoreAllMocks(); vi.unstubAllGlobals(); });

test("draws the rest of the auto under the path, faint, without the edited drive or its start robot", () => {
  render(<PathBeside hidden={["s1"]} />); frame();
  expect(autoRoutes()).toEqual([pixels([[6, 5], [9, 5]])]);
  expect(alphas).toContain(0.35);
  // each route's dark shade, in the layer and again at full strength under it, so a faint route reads over the field's art.
  expect(shades().map(({ route }) => route)).toEqual([pixels([[6, 5], [9, 5]]), pixels([[6, 5], [9, 5]])]);
  expect(alphas.slice(0, 2)).toEqual([1, 0.35]);
  // the start robot stands on the edited drive's start, where the path field draws its own.
  expect(vi.mocked(drawRobot).mock.calls.some(([, , , , , , options]) => options?.chassisStroke === STEP_PALETTE[0])).toBe(false);
});

test("draws a robot outline at every waypoint of the drives beside the edited one, in each route's color", () => {
  const outlines = (color: string) => vi.mocked(drawRobot).mock.calls.filter(([, , , , , , options]) => options?.chassisStroke === color)
    .map(([, x, y]) => [x, y]);
  render(<PathBeside hidden={["s1"]} />); frame();
  expect(outlines(STEP_PALETTE[1])).toEqual([field().fieldToPx(6, 5), field().fieldToPx(9, 5)]);
  expect(outlines(STEP_PALETTE[0])).toEqual([]);
  cleanup(); vi.mocked(drawRobot).mockClear();
  // with nothing hidden, the first drive's end outline and its start robot too.
  render(<PathBeside hidden={[]} />); frame();
  expect(outlines(STEP_PALETTE[0])).toEqual([field().fieldToPx(4, 2), field().fieldToPx(2, 2)]);
  expect(outlines(STEP_PALETTE[1])).toEqual([field().fieldToPx(6, 5), field().fieldToPx(9, 5)]);
});

test("draws every drive with nothing hidden, and again when the auto's plans change", () => {
  render(<PathBeside hidden={[]} />); frame();
  expect(autoRoutes()).toEqual([pixels([[2, 2], [3, 2], [4, 2]]), pixels([[6, 5], [9, 5]])]);
  expect(vi.mocked(drawRobot).mock.calls.some(([, , , , , , options]) => options?.chassisStroke === STEP_PALETTE[0])).toBe(true);
  vi.mocked(drawRouteLine).mockClear();
  frame();
  expect(autoRoutes()).toEqual([]);
  act(() => useAutoEditorStore.getState().setPlan("second", plan([[6, 5], [8, 6]]))); frame();
  expect(autoRoutes()).toEqual([pixels([[2, 2], [3, 2], [4, 2]]), pixels([[6, 5], [8, 6]])]);
});

test("keeps the layer while only the hidden drive's plan changes, and paints again for a change it shows", () => {
  render(<PathBeside hidden={["s1"]} />); frame();
  expect(autoRoutes()).toEqual([pixels([[6, 5], [9, 5]])]);
  vi.mocked(drawRouteLine).mockClear();
  // a live plan for the hidden drive, as each edit of the path drawn over it makes.
  act(() => useAutoEditorStore.getState().setLivePlan("first", plan([[2, 2], [3, 3], [4, 2]]))); frame();
  expect(autoRoutes()).toEqual([]);
  act(() => useAutoEditorStore.getState().setPlan("second", plan([[6, 5], [8, 6]]))); frame();
  expect(autoRoutes()).toEqual([pixels([[6, 5], [8, 6]])]);
});
