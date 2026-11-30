import { act, cleanup, fireEvent, render, screen, within } from "@testing-library/react";
import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { PoseCanvas } from "./PoseCanvas";
import { hitRadiusPx } from "./input/canvasMetrics";
import { SNAP_TOLERANCE_M } from "./input/snap";
import { makeTransform } from "./view/transform";
import { usePoseStore, type NamedPose } from "../features/poses/poseStore";
import { usePoseEditorStore } from "../features/poses/poseEditorStore";
import { trackPoseHistory, undoPose, redoPose, usePoseHistoryStore } from "../features/poses/poseHistory";
import { useEditorStore } from "../features/paths/pathEditorStore";
import { useProjectStore, type PathProject } from "../workspace/projectStore";
import { usePackStore } from "../features/packs/packStore";
import { useSettingsStore } from "../features/settings/settingsStore";


const W = 800, H = 600;
const frames = new Map<number, FrameRequestCallback>();
let nextFrame = 0;
let context: CanvasRenderingContext2D;
/** every circle the field drew: its center and radius in canvas pixels. */
let arcs: number[][] = [];
const circleAt = (x: number, y: number, radius: number) =>
  arcs.some(([cx, cy, r]) => Math.abs(cx - x) < 0.5 && Math.abs(cy - y) < 0.5 && r === radius);
const frame = () => act(() => { const pending = [...frames.values()]; frames.clear(); pending.forEach(f => f(16)); });
/** the field at its first view: the whole default field fitted with the shared 16 px margin. */
const base = makeTransform(W, H, 16.541, 8.069, 16);
const px = (x: number, y: number) => base.fieldToPx(x, y);
const poses = () => usePoseStore.getState().poses;
const entry = (id: string, name: string, x: number, y: number, headingRad = 0): NamedPose =>
  ({ id, name, kind: "waypoint", x, y, headingRad, createdAt: 0, updatedAt: 0 });

function pointer(canvas: HTMLElement, type: string, x: number, y: number, init: MouseEventInit = {}, pointerId = 1) {
  const event = new MouseEvent(type, { bubbles: true, cancelable: true, clientX: x, clientY: y, button: 0, ...init });
  Object.defineProperty(event, "pointerId", { value: pointerId });
  fireEvent(canvas, event);
}

/** press on field point (x, y) and move the pointer through `to`, in field metres, then release. */
function drag(canvas: HTMLElement, from: [number, number], to: [number, number][], init: MouseEventInit = {}, release = true) {
  pointer(canvas, "pointerdown", ...px(...from));
  for (const point of to) { pointer(canvas, "pointermove", ...px(...point), init); frame(); }
  if (release) pointer(canvas, "pointerup", ...px(...to.at(-1)!), init);
}

let stopHistory = () => {};
const setup = (props: Parameters<typeof PoseCanvas>[0] = {}) => {
  stopHistory = trackPoseHistory();
  render(<PoseCanvas {...props} />); frame();
  return screen.getByTestId("pose-canvas");
};

beforeEach(() => {
  frames.clear(); nextFrame = 0;
  vi.stubGlobal("requestAnimationFrame", (callback: FrameRequestCallback) => { frames.set(++nextFrame, callback); return nextFrame; });
  vi.stubGlobal("cancelAnimationFrame", (id: number) => frames.delete(id));
  vi.spyOn(HTMLCanvasElement.prototype, "getBoundingClientRect").mockReturnValue(new DOMRect(0, 0, W, H));
  context = document.createElement("canvas").getContext("2d")!;
  context.roundRect = vi.fn();
  arcs = [];
  vi.spyOn(context, "arc").mockImplementation((x: number, y: number, radius: number) => { arcs.push([x, y, radius]); });
  vi.spyOn(HTMLCanvasElement.prototype, "getContext").mockReturnValue(context);
  vi.spyOn(window, "devicePixelRatio", "get").mockReturnValue(1);
  usePackStore.setState({ packs: {}, activePackId: null, hydrated: true });
  useSettingsStore.setState({ units: "m", defaultFieldFocus: "full" });
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  useProjectStore.setState(useProjectStore.getInitialState(), true);
  usePoseStore.setState(usePoseStore.getInitialState(), true);
  usePoseStore.setState({ hydrated: true, poses: {
    shot: entry("shot", "Shot spot", 3, 2, -0.6),
    start: entry("start", "Start center", 3.3, 6),
  } });
  usePoseEditorStore.setState({ selectedId: null, hoverId: null, tool: "select", showUses: true });
});
afterEach(() => { cleanup(); stopHistory(); vi.restoreAllMocks(); vi.unstubAllGlobals(); });

describe("the Waypoints field", () => {
  it("draws each waypoint as a 9 px circle at its center, and a dashed ring only around the selected one", () => {
    setup();
    expect(circleAt(...px(3, 2), 9)).toBe(true);
    expect(circleAt(...px(3.3, 6), 9)).toBe(true);
    expect(arcs.some(([, , r]) => r === 38)).toBe(false);
    act(() => usePoseEditorStore.getState().select("shot")); frame();
    expect(circleAt(...px(3, 2), 38)).toBe(true);
  });

  it("has Focus, zoom, fit, pan, fullscreen and Overlays, as the path field does, and no Key", () => {
    setup();
    const controls = screen.getByRole("toolbar", { name: "View controls" });
    expect(within(controls).getByRole("group", { name: "Focus" })).toHaveTextContent("Full fieldBlue sideRed side");
    expect(within(controls).queryByRole("button", { name: "Field key" })).toBeNull();
    expect(within(controls).getByRole("button", { name: "Fit field" })).toBeEnabled();
    expect(within(controls).getByRole("button", { name: "Pan" })).toBeInTheDocument();
    expect(within(controls).getByRole("button", { name: "Game pack overlays" })).toBeInTheDocument();
  });

  it("moves to the focus its bar picks, and lets it go once the view is zoomed", () => {
    render(<PoseCanvas />); frame();
    const focus = screen.getByRole("group", { name: "Focus" });
    expect(within(focus).getByRole("button", { name: "Full field" })).toHaveAttribute("aria-pressed", "true");
    fireEvent.click(within(focus).getByRole("button", { name: "Blue side" })); frame();
    expect(within(focus).getByRole("button", { name: "Blue side" })).toHaveAttribute("aria-pressed", "true");
    expect(Number.parseInt(screen.getByRole("status", { name: "Field zoom" }).textContent!)).toBeGreaterThan(100);
    fireEvent.click(screen.getByRole("button", { name: "Zoom in" }));
    expect(within(focus).getByRole("button", { name: "Blue side" })).toHaveAttribute("aria-pressed", "false");
  });

  it("zooms with the buttons and the wheel", () => {
    const canvas = setup();
    const zoom = screen.getByRole("status", { name: "Field zoom" });
    expect(zoom).toHaveTextContent("100%");
    fireEvent.click(screen.getByRole("button", { name: "Zoom in" }));
    expect(zoom).toHaveTextContent("125%");
    fireEvent.wheel(canvas, { deltaY: -200, clientX: W / 2, clientY: H / 2 });
    expect(Number.parseInt(zoom.textContent!)).toBeGreaterThan(125);
    // Fit shows the whole field with half a metre around it, for robots at its edges.
    fireEvent.click(screen.getByRole("button", { name: "Fit field" }));
    expect(Number.parseInt(zoom.textContent!)).toBeLessThan(100);
  });

  it("pans in Pan mode and by middle-drag without moving or selecting a saved position", () => {
    const canvas = setup();
    const before = poses().shot;
    fireEvent.click(screen.getByRole("button", { name: "Pan" }));
    drag(canvas, [3, 2], [[5, 3]]);
    expect(poses().shot).toBe(before);
    expect(usePoseEditorStore.getState().selectedId).toBeNull();
    fireEvent.click(screen.getByRole("button", { name: "Pan" }));
    pointer(canvas, "pointerdown", ...px(3, 2), { button: 1 });
    pointer(canvas, "pointermove", ...px(5, 3), { button: 1 });
    pointer(canvas, "pointerup", ...px(5, 3), { button: 1 });
    expect(poses().shot).toBe(before);
    expect(usePoseHistoryStore.getState().past).toHaveLength(0);
  });

  it("picks a saved position within its drawn mark or the shared hit radius, and nowhere farther", () => {
    const canvas = setup();
    const radius = Math.max(hitRadiusPx("waypoint", base, 1), 13);
    const [x, y] = px(3, 2);
    pointer(canvas, "pointerdown", x + radius + 2, y);
    pointer(canvas, "pointerup", x + radius + 2, y);
    expect(usePoseEditorStore.getState().selectedId).toBeNull();
    pointer(canvas, "pointerdown", x + radius - 1, y);
    pointer(canvas, "pointerup", x + radius - 1, y);
    expect(usePoseEditorStore.getState().selectedId).toBe("shot");
    expect(poses().shot).toMatchObject({ x: 3, y: 2 });
  });

  it("gives a press on two entries at one spot to the selected one, which draws on top", () => {
    usePoseStore.setState({ poses: { ...poses(), twin: entry("twin", "Another", 3, 2) } });
    const canvas = setup();
    act(() => usePoseEditorStore.getState().select("shot"));
    pointer(canvas, "pointerdown", ...px(3, 2)); pointer(canvas, "pointerup", ...px(3, 2));
    expect(usePoseEditorStore.getState().selectedId).toBe("shot");
    act(() => usePoseEditorStore.getState().select("twin"));
    pointer(canvas, "pointerdown", ...px(3, 2)); pointer(canvas, "pointerup", ...px(3, 2));
    expect(usePoseEditorStore.getState().selectedId).toBe("twin");
  });

  it("snaps a drag to another saved position's axis, and Shift turns snapping off", () => {
    const canvas = setup();
    const near = 3.3 - SNAP_TOLERANCE_M / 2;
    drag(canvas, [3, 2], [[near, 2.5]]);
    expect(poses().shot.x).toBe(3.3);
    expect(poses().shot.y).toBeCloseTo(2.5, 2);
    drag(canvas, [3.3, 2.5], [[near, 2.5]], { shiftKey: true });
    expect(poses().shot.x).toBeCloseTo(near, 2);
  });

  it("snaps to the field's center lines", () => {
    const canvas = setup();
    drag(canvas, [3, 2], [[8.2, 4]]);
    expect(poses().shot.x).toBe(Math.round(16.541 / 2 * 1000) / 1000);
    expect(poses().shot.y).toBe(Math.round(8.069 / 2 * 1000) / 1000);
  });

  it("moves the entry, the inspector's values and linked paths with the pointer, as one undo step", () => {
    useProjectStore.setState({ paths: { linked: { id: "linked", name: "Linked", createdAt: 0, updatedAt: 0, fieldLen: 16.541, fieldWid: 8.069,
      maxV: 3, maxA: 2, maxC: 2, waypoints: [{ x: 3, y: 2, heading: "any", poseId: "shot" }, { x: 9, y: 2, heading: "any" }] } as PathProject } });
    const canvas = setup();
    drag(canvas, [3, 2], [[4, 2.6], [5, 3.1]], {}, false);
    expect(poses().shot).toMatchObject({ x: 5, y: 3.1 });
    expect(useProjectStore.getState().paths.linked.waypoints[0]).toMatchObject({ x: 5, y: 3.1 });
    expect(usePoseHistoryStore.getState().past).toHaveLength(0);
    pointer(canvas, "pointerup", ...px(5, 3.1));
    expect(usePoseHistoryStore.getState().past).toHaveLength(1);
    act(() => undoPose());
    expect(poses().shot).toMatchObject({ x: 3, y: 2 });
    expect(useProjectStore.getState().paths.linked.waypoints[0]).toMatchObject({ x: 3, y: 2 });
    act(() => redoPose());
    expect(poses().shot).toMatchObject({ x: 5, y: 3.1 });
  });

  it("puts a dragged entry back on Escape, leaving no undo step", () => {
    const canvas = setup();
    const original = poses().shot;
    drag(canvas, [3, 2], [[5, 3]], {}, false);
    expect(poses().shot.x).toBe(5);
    fireEvent.keyDown(window, { key: "Escape" });
    expect(poses().shot).toEqual(original);
    pointer(canvas, "pointerup", ...px(5, 3));
    expect(poses().shot).toEqual(original);
    expect(usePoseHistoryStore.getState().past).toHaveLength(0);
  });

  it("keeps the selection on a press over empty field", () => {
    const canvas = setup();
    act(() => usePoseEditorStore.getState().select("shot"));
    pointer(canvas, "pointerdown", ...px(12, 1));
    pointer(canvas, "pointerup", ...px(12, 1));
    expect(usePoseEditorStore.getState().selectedId).toBe("shot");
    expect(Object.keys(poses())).toHaveLength(2);
  });

  it("places a numbered waypoint where the Waypoint tool presses, selects it and goes back to Select", () => {
    const canvas = setup();
    act(() => usePoseEditorStore.getState().setTool("waypoint"));
    pointer(canvas, "pointerdown", ...px(12, 1));
    const added = Object.values(poses()).find((pose) => pose.name === "Waypoint 1")!;
    expect(added).toMatchObject({ kind: "waypoint", headingRad: 0 });
    expect(added.x).toBeCloseTo(12, 2);
    expect(added.y).toBeCloseTo(1, 2);
    expect(usePoseEditorStore.getState()).toMatchObject({ selectedId: added.id, tool: "select" });
    expect(usePoseHistoryStore.getState().past).toHaveLength(1);
  });

  it("places at the middle of the view on Enter with a placing tool, and nothing on Enter with Select", () => {
    const canvas = setup();
    fireEvent.keyDown(canvas, { key: "Enter" });
    expect(Object.keys(poses())).toHaveLength(2);
    act(() => usePoseEditorStore.getState().setTool("waypoint"));
    fireEvent.keyDown(canvas, { key: "Enter" });
    const added = Object.values(poses()).find((pose) => pose.name === "Waypoint 1")!;
    const [x, y] = base.pxToField(W / 2, H / 2);
    expect(added.x).toBeCloseTo(x, 2);
    expect(added.y).toBeCloseTo(y, 2);
    expect(usePoseEditorStore.getState()).toMatchObject({ selectedId: added.id, tool: "select" });
  });

  it("keeps a zoomed view when it is mounted again", () => {
    const session = {};
    const first = render(<PoseCanvas session={session} />); frame();
    fireEvent.click(screen.getByRole("button", { name: "Blue side" })); frame();
    fireEvent.click(screen.getByRole("button", { name: "Zoom in" }));
    const zoomed = screen.getByRole("status", { name: "Field zoom" }).textContent;
    first.unmount();
    render(<PoseCanvas session={session} />); frame();
    expect(screen.getByRole("status", { name: "Field zoom" })).toHaveTextContent(zoomed!);
  });

  it("keeps placing landmarks while Shift is held", () => {
    const canvas = setup();
    act(() => usePoseEditorStore.getState().setTool("landmark"));
    pointer(canvas, "pointerdown", ...px(12, 1), { shiftKey: true });
    pointer(canvas, "pointerdown", ...px(13, 2), { shiftKey: true });
    expect(Object.values(poses()).filter((pose) => pose.kind === "landmark").map((pose) => pose.name).sort()).toEqual(["Landmark 1", "Landmark 2"]);
    expect(usePoseEditorStore.getState().tool).toBe("landmark");
    pointer(canvas, "pointerdown", ...px(14, 2));
    expect(usePoseEditorStore.getState().tool).toBe("select");
  });

  it("draws the routes of the paths using the selection dashed, while Show uses is on", () => {
    const dashes = vi.spyOn(context, "setLineDash");
    const route = [[1, 1], [3, 2]] as const;
    setup({ uses: [route] });
    expect(dashes.mock.calls.some(([dash]) => dash[0] === 8)).toBe(true);
    dashes.mockClear();
    act(() => usePoseEditorStore.getState().setShowUses(false)); frame();
    expect(dashes.mock.calls.some(([dash]) => dash[0] === 8)).toBe(false);
  });

  it("takes keyboard focus and zooms with the field keys", () => {
    const canvas = setup();
    expect(canvas).toHaveAttribute("tabindex", "0");
    canvas.focus();
    fireEvent.keyDown(canvas, { key: "=" });
    expect(screen.getByRole("status", { name: "Field zoom" })).toHaveTextContent("125%");
    fireEvent.keyDown(canvas, { key: "-" });
    expect(screen.getByRole("status", { name: "Field zoom" })).toHaveTextContent("100%");
  });

  describe("a landmark", () => {
    beforeEach(() => {
      usePoseStore.setState({ poses: { ...poses(),
        hub: { id: "hub", name: "Hub", kind: "landmark", x: 6, y: 4, createdAt: 0, updatedAt: 0 } } });
    });

    it("draws as a diamond with no circle or turn ring", () => {
      const lines = vi.spyOn(context, "lineTo");
      act(() => usePoseEditorStore.getState().select("hub"));
      setup();
      const [x, y] = px(6, 4);
      expect(arcs.some(([cx, cy]) => Math.abs(cx - x) < 0.5 && Math.abs(cy - y) < 0.5)).toBe(false);
      expect(arcs.some(([, , r]) => r === 38)).toBe(false);
      // the diamond's right, bottom and left corners sit level with or under its center.
      const corners = lines.mock.calls.filter(([cx, cy]) => Math.abs(cx - x) < 40 && Math.abs(cy - y) < 40);
      expect(corners.length).toBeGreaterThanOrEqual(3);
    });

    it("drags and snaps like a waypoint, and no path follows it", () => {
      const canvas = setup();
      drag(canvas, [6, 4], [[3.3 + SNAP_TOLERANCE_M / 2, 5]]);
      expect(poses().hub).toMatchObject({ kind: "landmark", x: 3.3, y: 5 });
      expect(poses().hub.headingRad).toBeUndefined();
      act(() => undoPose());
      expect(poses().hub).toMatchObject({ x: 6, y: 4 });
    });
  });
});
