import { act, cleanup, fireEvent, render, screen } from "@testing-library/react";
import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { CanvasStage, type CanvasUnderlay } from "./CanvasStage";
import { drawFieldBackdrop } from "./field/fieldRender";
import { drawRotationHandle } from "./input/rotationHandle";
import { draw as drawRobot } from "./robot/robotArt";
import { drawWaypointDot } from "./path/routeArt";
import { pathDisplacement, pathTransform, viewHeading } from "./view/allianceView";
import type { FieldTransform } from "./view/transform";
import { useEditorStore } from "../features/paths/pathEditorStore";
import { useProjectStore, type PathProject } from "../workspace/projectStore";
import { useSettingsStore } from "../features/settings/settingsStore";
import { packDocFromGamePack, usePackStore } from "../features/packs/packStore";
import { PRESETS } from "../features/packs/presets";

vi.mock("./field/fieldRender", () => ({ drawFieldBackdrop: vi.fn() }));
vi.mock("./input/rotationHandle", async (original) => ({ ...await original<typeof import("./input/rotationHandle")>(), drawRotationHandle: vi.fn() }));
vi.mock("./robot/robotArt", async (original) => ({ ...await original<typeof import("./robot/robotArt")>(), draw: vi.fn() }));
vi.mock("./path/routeArt", async (original) => {
  const actual = await original<typeof import("./path/routeArt")>();
  return { ...actual, drawWaypointDot: vi.fn(actual.drawWaypointDot) };
});

const frames = new Map<number, FrameRequestCallback>();
let nextFrame = 0;
let alphas: number[] = [];
const state = () => useEditorStore.getState();
const frame = () => act(() => { const pending = [...frames.values()]; frames.clear(); pending.forEach((f) => f(16)); });
/** the transform the field is drawn with: where each alliance's side of the field is on screen. */
const field = (): FieldTransform => vi.mocked(drawFieldBackdrop).mock.lastCall![1] as FieldTransform;
const at = (canvas: HTMLElement, type: string, x: number, y: number) => {
  const [px, py] = field().fieldToPx(x, y);
  fireEvent(canvas, new MouseEvent(type, { bubbles: true, clientX: px, clientY: py }));
};
const dots = () => vi.mocked(drawWaypointDot).mock.calls.map(([, x, y]) => [x, y]);
const wrap = (angle: number) => Math.atan2(Math.sin(angle), Math.cos(angle));

const red: PathProject = {
  id: "red", name: "Red", origin: "red", createdAt: 0, updatedAt: 0, fieldLen: 16, fieldWid: 8, maxV: 4, maxA: 3, maxC: 8,
  waypoints: [{ id: "a", x: 13, y: 6, heading: { fixedRad: Math.PI } }, { id: "b", x: 12, y: 6, heading: "any" }],
};

beforeEach(() => {
  frames.clear(); nextFrame = 0; alphas = [];
  vi.stubGlobal("requestAnimationFrame", (callback: FrameRequestCallback) => { frames.set(++nextFrame, callback); return nextFrame; });
  vi.stubGlobal("cancelAnimationFrame", (id: number) => frames.delete(id));
  vi.spyOn(HTMLCanvasElement.prototype, "getBoundingClientRect").mockReturnValue(new DOMRect(0, 0, 800, 600));
  vi.spyOn(window, "devicePixelRatio", "get").mockReturnValue(1);
  const context = document.createElement("canvas").getContext("2d")!;
  vi.spyOn(HTMLCanvasElement.prototype, "getContext").mockReturnValue({
    ...context,
    drawImage: vi.fn(function (this: CanvasRenderingContext2D) { alphas.push(this.globalAlpha); }),
  } as CanvasRenderingContext2D);
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  useProjectStore.setState({ ...useProjectStore.getInitialState(), paths: { red: structuredClone(red) } }, true);
  useSettingsStore.setState(useSettingsStore.getInitialState(), true);
  usePackStore.setState(usePackStore.getInitialState(), true);
  useEditorStore.getState().loadProject(structuredClone(red));
  vi.mocked(drawFieldBackdrop).mockClear(); vi.mocked(drawRotationHandle).mockClear();
  vi.mocked(drawRobot).mockClear(); vi.mocked(drawWaypointDot).mockClear();
});
afterEach(() => { cleanup(); vi.restoreAllMocks(); vi.unstubAllGlobals(); });

describe("a path shown for the other alliance", () => {
  it("round-trips a point and a heading through the view", () => {
    const base: FieldTransform = { scale: 40, minX: 0, maxX: 16, minY: 0, maxY: 8,
      fieldToPx: (x, y) => [10 + x * 40, 330 - y * 40], pxToField: (px, py) => [(px - 10) / 40, (330 - py) / 40] };
    for (const symmetry of ["rotational", "mirror"] as const) {
      const v = { origin: "red" as const, view: "blue" as const, geometry: { fieldLen: 16, fieldWid: 8, fieldCenter: [8, 4] as const, symmetry } };
      const t = pathTransform(base, v);
      const px = t.fieldToPx(13, 6);
      expect(px).toEqual(base.fieldToPx(3, symmetry === "mirror" ? 6 : 2));
      expect(t.pxToField(...px)).toEqual([13, 6]);
      expect(viewHeading(viewHeading(0.4, v), v)).toBeCloseTo(0.4);
      expect(viewHeading(0.4, v)).toBeCloseTo(symmetry === "mirror" ? Math.PI - 0.4 : wrap(Math.PI + 0.4));
    }
    expect(pathTransform(base, { origin: "red", view: "red", geometry: { fieldLen: 16, fieldWid: 8 } })).toBe(base);
    expect(pathTransform(base, { origin: "red", view: "neutral", geometry: { fieldLen: 16, fieldWid: 8 } })).toBe(base);
  });

  it("takes a move on screen into the path's frame, as a drag between the same two points stores it", () => {
    const base: FieldTransform = { scale: 40, minX: 0, maxX: 16, minY: 0, maxY: 8,
      fieldToPx: (x, y) => [10 + x * 40, 330 - y * 40], pxToField: (px, py) => [(px - 10) / 40, (330 - py) / 40] };
    for (const symmetry of ["rotational", "mirror"] as const) {
      const v = { origin: "red" as const, view: "blue" as const, geometry: { fieldLen: 16, fieldWid: 8, fieldCenter: [8, 4] as const, symmetry } };
      const t = pathTransform(base, v);
      const [px, py] = t.fieldToPx(13, 6);
      const [x, y] = t.pxToField(px + 0.25 * 40, py - 0.05 * 40);
      const [dx, dy] = pathDisplacement(0.25, 0.05, v);
      expect(dx).toBeCloseTo(x - 13);
      expect(dy).toBeCloseTo(y - 6);
    }
    expect(pathDisplacement(0.25, 0.05, { origin: "red", view: "red", geometry: { fieldLen: 16, fieldWid: 8 } })).toEqual([0.25, 0.05]);
    expect(pathDisplacement(0.25, 0.05, { origin: "blue", view: "neutral", geometry: { fieldLen: 16, fieldWid: 8 } })).toEqual([0.25, 0.05]);
  });

  it("draws the path where the shown alliance runs it, and a drag stores back in the path's frame", () => {
    render(<CanvasStage viewAlliance="blue" />); frame();
    // turned about the field's center: (13, 6) runs at (3, 2) for blue.
    expect(dots()).toEqual([field().fieldToPx(3, 2), field().fieldToPx(4, 2)]);
    const start = vi.mocked(drawRobot).mock.calls.find(([, x, y]) => x === field().fieldToPx(3, 2)[0] && y === field().fieldToPx(3, 2)[1])!;
    expect(start[4]).toBeCloseTo(0);
    const canvas = screen.getByTestId("field-canvas");
    at(canvas, "pointerdown", 4, 2); at(canvas, "pointermove", 5, 3); at(canvas, "pointerup", 5, 3);
    expect(state().waypoints[1]).toMatchObject({ x: 11, y: 5 });
    expect(state().past).toHaveLength(1);
    vi.mocked(drawWaypointDot).mockClear(); frame();
    expect(dots()[1]).toEqual(field().fieldToPx(5, 3));
    // a click on empty field adds a waypoint where the pointer is, stored in the path's frame.
    at(canvas, "pointerdown", 6, 1); at(canvas, "pointerup", 6, 1);
    expect(state().waypoints[2]).toMatchObject({ x: 10, y: 7 });
  });

  it("turns a waypoint in the shown frame and stores the turned heading in the path's", () => {
    useEditorStore.setState({ selected: 0 });
    render(<CanvasStage viewAlliance="blue" />); frame();
    const arc = vi.mocked(drawRotationHandle).mock.lastCall![1];
    // the stored heading faces blue's wall; for blue the robot faces red's, to the right.
    expect(arc.angle).toBeCloseTo(0);
    const canvas = screen.getByTestId("field-canvas");
    const pointer = (type: string, angle: number) => fireEvent(canvas, new MouseEvent(type, { bubbles: true,
      clientX: arc.x + arc.radius * Math.cos(angle), clientY: arc.y + arc.radius * Math.sin(angle) }));
    pointer("pointerdown", arc.angle);
    pointer("pointermove", arc.angle - Math.PI / 4);
    pointer("pointermove", arc.angle - Math.PI / 2); frame();
    const [sx, sy] = field().fieldToPx(3, 2);
    expect(vi.mocked(drawRobot).mock.calls.filter(([, x, y]) => x === sx && y === sy).at(-1)![4]).toBeCloseTo(Math.PI / 2);
    pointer("pointerup", arc.angle - Math.PI / 2);
    expect((state().waypoints[0].heading as { fixedRad: number }).fixedRad).toBeCloseTo(-Math.PI / 2);
  });

  it("reflects across the field's length on a mirror-symmetric pack", () => {
    const pack = { ...structuredClone(PRESETS[0]), fieldLen: 16, fieldWid: 8, fieldCenter: [8, 4] as [number, number], symmetry: "mirror" as const, shapes: [] };
    usePackStore.setState({ packs: { [pack.id]: packDocFromGamePack(pack) }, activePackId: pack.id });
    render(<CanvasStage viewAlliance="blue" />); frame();
    expect(dots()).toEqual([field().fieldToPx(3, 6), field().fieldToPx(4, 6)]);
    const canvas = screen.getByTestId("field-canvas");
    at(canvas, "pointerdown", 4, 6); at(canvas, "pointermove", 5, 3); at(canvas, "pointerup", 5, 3);
    expect(state().waypoints[1]).toMatchObject({ x: 11, y: 3 });
  });

  it("draws the path where it is stored without a view alliance, or with its own", () => {
    const view = render(<CanvasStage />); frame();
    expect(dots()).toEqual([field().fieldToPx(13, 6), field().fieldToPx(12, 6)]);
    view.unmount(); vi.mocked(drawWaypointDot).mockClear();
    render(<CanvasStage viewAlliance="red" />); frame();
    expect(dots()).toEqual([field().fieldToPx(13, 6), field().fieldToPx(12, 6)]);
  });
});

describe("a layer under the path", () => {
  it("paints once per layer with the field's transform, under the path at its opacity", () => {
    const draw = vi.fn<CanvasUnderlay["draw"]>();
    const view = render(<CanvasStage viewAlliance="blue" underlay={{ draw, opacity: 0.4 }} />); frame();
    expect(draw).toHaveBeenCalledOnce();
    expect(draw.mock.calls[0][1]).toBe(field());
    expect(alphas).toContain(0.4);
    // a frame that changes nothing repaints nothing.
    act(() => state().setHover({ kind: "wp", index: 0 })); frame();
    expect(draw).toHaveBeenCalledOnce();
    const next = vi.fn<CanvasUnderlay["draw"]>();
    view.rerender(<CanvasStage viewAlliance="blue" underlay={{ draw: next }} />); frame();
    expect(next).toHaveBeenCalledOnce();
    expect(alphas.at(-2)).toBe(1);
  });

  it("is absent from a path field without one", () => {
    render(<CanvasStage />); frame();
    // the route layer alone is copied in.
    expect(alphas).toEqual([1]);
  });
});
