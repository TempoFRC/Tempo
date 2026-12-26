import { act, cleanup, fireEvent, render, screen } from "@testing-library/react";
import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { CanvasStage } from "./CanvasStage";
import { drawFieldBackdrop } from "./field/fieldRender";
import { drawEventMarks } from "./path/routeEventArt";
import { bandGrips } from "./input/zoneDrag";
import { hitRadiusPx } from "./input/canvasMetrics";
import type { FieldTransform } from "./view/transform";
import { useEditorStore, type Waypoint } from "../features/paths/pathEditorStore";
import { speedZoneLegs } from "../features/paths/zoneEdits";
import { DEFAULT_ROBOT, useRobotStore } from "../features/robot/robotStore";
import { useProjectStore, type PathProject } from "../workspace/projectStore";
import { useSettingsStore } from "../features/settings/settingsStore";
import { usePackStore } from "../features/packs/packStore";

vi.mock("./field/fieldRender", () => ({ drawFieldBackdrop: vi.fn() }));
vi.mock("./robot/robotArt", async (original) => ({ ...await original<typeof import("./robot/robotArt")>(), draw: vi.fn() }));
vi.mock("./path/routeEventArt", async (original) => {
  const actual = await original<typeof import("./path/routeEventArt")>();
  return { ...actual, drawEventMarks: vi.fn() };
});

const frames = new Map<number, FrameRequestCallback>();
let nextFrame = 0;
const state = () => useEditorStore.getState();
const frame = () => act(() => { const pending = [...frames.values()]; frames.clear(); pending.forEach((f) => f(16)); });
/** the field as the view shows it. Without a view alliance the path's own frame. */
const field = (): FieldTransform => vi.mocked(drawFieldBackdrop).mock.lastCall![1] as FieldTransform;
const firePx = (canvas: HTMLElement, type: string, px: number, py: number, init: MouseEventInit = {}) =>
  fireEvent(canvas, new MouseEvent(type, { bubbles: true, clientX: px, clientY: py, ...init }));
const at = (canvas: HTMLElement, type: string, x: number, y: number, init: MouseEventInit = {}) =>
  firePx(canvas, type, ...field().fieldToPx(x, y), init);
/** a press at one field point, a drag through the points after it, and a release at the last. */
const drag = (canvas: HTMLElement, points: [number, number][], init: MouseEventInit = {}) => {
  at(canvas, "pointerdown", ...points[0], init);
  for (const point of points.slice(1)) { at(canvas, "pointermove", ...point, { buttons: 1, ...init }); frame(); }
  at(canvas, "pointerup", ...points[points.length - 1], init);
  frame();
};

const straight: Waypoint[] = [
  { id: "a", x: 2, y: 4, heading: { fixedRad: 0 } },
  { id: "b", x: 8, y: 4, heading: "any" },
  { id: "c", x: 14, y: 4, heading: "any" },
];

function setUp(patch: Partial<ReturnType<typeof state>> = {}) {
  useEditorStore.setState({ fieldLen: 16, fieldWid: 8, waypoints: structuredClone(straight), plan: null, tool: "select", snapEnabled: false, ...patch });
  render(<CanvasStage tools />); frame();
  return screen.getByTestId("field-canvas");
}

beforeEach(() => {
  frames.clear(); nextFrame = 0;
  vi.stubGlobal("requestAnimationFrame", (callback: FrameRequestCallback) => { frames.set(++nextFrame, callback); return nextFrame; });
  vi.stubGlobal("cancelAnimationFrame", (id: number) => frames.delete(id));
  vi.spyOn(HTMLCanvasElement.prototype, "getBoundingClientRect").mockReturnValue(new DOMRect(0, 0, 800, 600));
  vi.spyOn(window, "devicePixelRatio", "get").mockReturnValue(1);
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  useProjectStore.setState(useProjectStore.getInitialState(), true);
  useSettingsStore.setState(useSettingsStore.getInitialState(), true);
  usePackStore.setState(usePackStore.getInitialState(), true);
  useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT) });
  vi.mocked(drawFieldBackdrop).mockClear();
  vi.mocked(drawEventMarks).mockClear();
});
afterEach(() => { cleanup(); vi.restoreAllMocks(); vi.unstubAllGlobals(); });

describe("a zone tool draws the zone a drag spans", () => {
  it("an avoid zone spans the press to the release as one undo step, and the tool hands back to Select", () => {
    const canvas = setUp({ tool: "avoid" });
    drag(canvas, [[3, 1], [4, 1.5], [6, 2.5]]);
    expect(state().avoidZones).toHaveLength(1);
    expect(state().avoidZones[0]).toMatchObject({ kind: "rect" });
    const zone = state().avoidZones[0] as { minX: number; minY: number; maxX: number; maxY: number };
    expect(zone.minX).toBeCloseTo(3, 1); expect(zone.minY).toBeCloseTo(1, 1);
    expect(zone.maxX).toBeCloseTo(6, 1); expect(zone.maxY).toBeCloseTo(2.5, 1);
    expect(state().selectedItem).toEqual({ kind: "avoid", index: 0 });
    expect(state().tool).toBe("select");
    act(() => state().undo());
    expect(state().avoidZones).toEqual([]);
  });

  it("a click with no drag places the 2 m default zone at the click", () => {
    const canvas = setUp({ tool: "avoid" });
    at(canvas, "pointerdown", 5, 2); at(canvas, "pointerup", 5, 2); frame();
    expect(state().avoidZones).toEqual([{ kind: "rect", minX: 4, minY: 1, maxX: 6, maxY: 3 }]);
  });

  it("Shift keeps the tool for the next zone, and Escape mid-drag drops the zone with no undo step", () => {
    const canvas = setUp({ tool: "avoid" });
    drag(canvas, [[3, 1], [5, 2]], { shiftKey: true });
    expect(state().tool).toBe("avoid");
    const past = state().past.length;
    at(canvas, "pointerdown", 9, 1);
    at(canvas, "pointermove", 11, 2, { buttons: 1 }); frame();
    expect(state().avoidZones).toHaveLength(2);
    fireEvent.keyDown(window, { key: "Escape" });
    at(canvas, "pointerup", 11, 2); frame();
    expect(state().avoidZones).toHaveLength(1);
    expect(state().past).toHaveLength(past);
  });

  it("the drawn corner snaps to a waypoint's axis while snapping is on", () => {
    const canvas = setUp({ tool: "avoid", snapEnabled: true });
    drag(canvas, [[5, 1], [7.95, 2]]);
    expect(state().avoidZones[0]).toMatchObject({ maxX: 8 });
  });

  it("a keep-in is drawn on the leg nearest the press, replacing the one that leg had", () => {
    const canvas = setUp({ tool: "keepIn", waypoints: straight.map((w, i) => i === 2 ? { ...w, keepIn: { kind: "zone", id: "hub" } } : { ...w }) });
    drag(canvas, [[10, 3], [13, 5]]);
    expect(state().waypoints[2].keepIn).toMatchObject({ kind: "rect" });
    const keepIn = state().waypoints[2].keepIn as { minX: number; maxX: number };
    expect(keepIn.minX).toBeCloseTo(10, 1); expect(keepIn.maxX).toBeCloseTo(13, 1);
    expect(state().waypoints[1].keepIn).toBeUndefined();
    expect(state().selectedItem).toEqual({ kind: "keepIn", waypointId: "c" });
  });

  it("a speed zone covers every leg from the press to the release", () => {
    const canvas = setUp({ tool: "speed" });
    drag(canvas, [[4, 4], [7, 4], [12, 4]]);
    expect(state().constraintZones).toHaveLength(1);
    expect(speedZoneLegs(state(), state().constraintZones[0].id)).toEqual([1, 2]);
    expect(state().selectedZone).toBe(state().constraintZones[0].id);
    act(() => state().undo());
    expect(state().constraintZones).toEqual([]);
  });
});

describe("the Select tool moves and resizes a zone in place", () => {
  const avoid = { kind: "rect" as const, minX: 4, minY: 1, maxX: 6, maxY: 3 };

  it("the zone's center shows a move cursor and hint, and a drag from it moves the zone as one undo step", () => {
    const canvas = setUp({ avoidZones: [avoid] });
    at(canvas, "pointermove", 5.1, 2);
    expect(canvas.style.cursor).toBe("move");
    expect(canvas.title).toMatch(/Drag to move the zone/);
    drag(canvas, [[5.1, 2], [6, 2.5], [7.1, 3]]);
    expect(state().avoidZones[0]).toMatchObject({ minX: 6, minY: 2, maxX: 8, maxY: 4 });
    expect(state().selectedItem).toEqual({ kind: "avoid", index: 0 });
    act(() => state().undo());
    expect(state().avoidZones[0]).toEqual(avoid);
  });

  it("a press away from the center selects nothing and moves nothing", () => {
    const canvas = setUp({ avoidZones: [avoid] });
    drag(canvas, [[4.3, 1.3], [5, 2]]);
    expect(state().avoidZones[0]).toEqual(avoid);
    expect(state().selectedItem).toBeNull();
  });

  it("a press that does not move only selects the zone", () => {
    const canvas = setUp({ avoidZones: [avoid] });
    const past = state().past.length;
    at(canvas, "pointerdown", 5, 2); at(canvas, "pointerup", 5, 2); frame();
    expect(state().selectedItem).toEqual({ kind: "avoid", index: 0 });
    expect(state().past).toHaveLength(past);
  });

  it("the selected zone's corner grip resizes it against the opposite corner", () => {
    const canvas = setUp({ avoidZones: [avoid], selectedItem: { kind: "avoid", index: 0 } });
    at(canvas, "pointermove", 6, 3);
    expect(canvas.style.cursor).toBe("nesw-resize");
    drag(canvas, [[6, 3], [7, 3.5], [7.5, 3.5]]);
    expect(state().avoidZones[0]).toMatchObject({ minX: 4, minY: 1, maxX: 7.5, maxY: 3.5 });
  });

  it("an edge grip moves one edge", () => {
    const canvas = setUp({ avoidZones: [avoid], selectedItem: { kind: "avoid", index: 0 } });
    drag(canvas, [[4, 2], [3, 2.4]]);
    expect(state().avoidZones[0]).toMatchObject({ minX: 3, minY: 1, maxX: 6, maxY: 3 });
  });

  it("a circle's rim grip sets its radius and its center moves it", () => {
    const circle = { kind: "circle" as const, cx: 11, cy: 6, r: 1 };
    const canvas = setUp({ waypoints: straight.map((w, i) => i === 2 ? { ...w, keepIn: circle } : { ...w }),
      selectedItem: { kind: "keepIn", waypointId: "c" } });
    at(canvas, "pointermove", 12, 6);
    expect(canvas.style.cursor).toBe("ew-resize");
    drag(canvas, [[12, 6], [12.5, 6]]);
    expect(state().waypoints[2].keepIn).toEqual({ ...circle, r: 1.5 });
    drag(canvas, [[11, 6], [10, 5.5]]);
    expect(state().waypoints[2].keepIn).toEqual({ kind: "circle", cx: 10, cy: 5.5, r: 1.5 });
  });

  it("a square resizes about its center from a corner", () => {
    const canvas = setUp({ avoidZones: [{ kind: "square", cx: 5, cy: 2, side: 2 }], selectedItem: { kind: "avoid", index: 0 } });
    drag(canvas, [[6, 3], [6.5, 3.5]]);
    expect(state().avoidZones[0]).toEqual({ kind: "square", cx: 5, cy: 2, side: 3 });
  });

  it("a waypoint on the zone's center wins the press", () => {
    const canvas = setUp({ avoidZones: [{ kind: "rect", minX: 7, minY: 3, maxX: 9, maxY: 5 }] });
    at(canvas, "pointermove", 8, 4);
    expect(canvas.style.cursor).not.toBe("move");
    drag(canvas, [[8, 4], [8.5, 4.5]]);
    expect(state().avoidZones[0]).toMatchObject({ minX: 7, maxX: 9 });
    expect(state().waypoints[1]).toMatchObject({ x: 8.5, y: 4.5 });
  });

  it("a pack zone has no grips to move", () => {
    const canvas = setUp({ avoidZones: [{ kind: "zone", id: "hub" }] });
    at(canvas, "pointermove", 5, 2);
    expect(canvas.style.cursor).not.toBe("move");
  });

  it("a speed zone's band moves it a leg at a time from its middle", () => {
    const canvas = setUp({ constraintZones: [{ id: "z", name: "Slow", startT: 0, endT: 0.5, maxVel: 1 }], selectedZone: "z" });
    const band = vi.mocked(drawEventMarks).mock.lastCall![1].find((mark) => mark.keys[0] === "zone:z")!.band!;
    const middle = bandGrips(band)!.move;
    firePx(canvas, "pointermove", middle.px, middle.py);
    expect(canvas.style.cursor).toBe("move");
    firePx(canvas, "pointerdown", middle.px, middle.py);
    at(canvas, "pointermove", 11, 4, { buttons: 1 }); frame();
    at(canvas, "pointerup", 11, 4); frame();
    expect(speedZoneLegs(state(), "z")).toEqual([2, 2]);
    act(() => state().undo());
    expect(speedZoneLegs(state(), "z")).toEqual([1, 1]);
  });

  it("the selected speed zone's end grip stretches it over the next leg", () => {
    const canvas = setUp({ constraintZones: [{ id: "z", name: "Slow", startT: 0, endT: 0.5, maxVel: 1 }], selectedZone: "z" });
    const band = vi.mocked(drawEventMarks).mock.lastCall![1].find((mark) => mark.keys[0] === "zone:z")!.band!;
    // the end grip sits in from the waypoint the zone ends at.
    const end = bandGrips(band, hitRadiusPx("waypoint", field(), 1) + 8)!.end;
    firePx(canvas, "pointermove", end.px, end.py);
    expect(canvas.style.cursor).toBe("grab");
    firePx(canvas, "pointerdown", end.px, end.py);
    at(canvas, "pointermove", 12, 4, { buttons: 1 }); frame();
    at(canvas, "pointerup", 12, 4); frame();
    expect(speedZoneLegs(state(), "z")).toEqual([1, 2]);
  });

  it("a speed zone stays on its leg while a waypoint is dragged", () => {
    const canvas = setUp({ constraintZones: [{ id: "z", name: "Slow", startT: 0, endT: 0.5, maxVel: 1 }] });
    drag(canvas, [[8, 4], [6, 4], [4, 4]]);
    expect(state().waypoints[1]).toMatchObject({ x: 4, y: 4 });
    expect(speedZoneLegs(state(), "z")).toEqual([1, 1]);
  });

  it("the Waypoint tool leaves zones alone", () => {
    const canvas = setUp({ avoidZones: [avoid], tool: "waypoint" });
    at(canvas, "pointermove", 5, 2);
    expect(canvas.style.cursor).toBe("crosshair");
  });
});

describe("a path shown for the other alliance", () => {
  const red: PathProject = {
    id: "red", name: "Red", origin: "red", createdAt: 0, updatedAt: 0, fieldLen: 16, fieldWid: 8, maxV: 4, maxA: 3, maxC: 8,
    waypoints: [{ id: "a", x: 13, y: 6, heading: { fixedRad: Math.PI } }, { id: "b", x: 12, y: 2, heading: "any" }],
    avoidZones: [{ kind: "rect", minX: 9, minY: 5, maxX: 11, maxY: 7 }],
  };

  it("a zone moved and drawn on the shown field is stored in the path's own frame", () => {
    useProjectStore.setState({ ...useProjectStore.getInitialState(), paths: { red: structuredClone(red) } }, true);
    useEditorStore.getState().loadProject(structuredClone(red));
    useEditorStore.setState({ tool: "select", snapEnabled: false });
    render(<CanvasStage tools viewAlliance="blue" />); frame();
    const canvas = screen.getByTestId("field-canvas");
    // the half turn shows the path's (10, 6) at (6, 2).
    drag(canvas, [[6, 2], [7, 2.5]]);
    expect(state().avoidZones[0]).toMatchObject({ minX: 8, minY: 4.5, maxX: 10, maxY: 6.5 });
    act(() => state().setTool("avoid"));
    drag(canvas, [[2, 1], [4, 2]]);
    expect(state().avoidZones[1]).toMatchObject({ minX: 12, minY: 6, maxX: 14, maxY: 7 });
  });
});
