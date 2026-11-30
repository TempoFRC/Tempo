import { quantizeDocument } from "../units/documentPrecision";
import { formatMeasurementValue } from "../units/measurements";
import { RotationTargetRow } from "../features/paths/RotationTargets";
import { WaypointInspector } from "../features/paths/WaypointInspector";
import { buildPlanRequest } from "../planner/buildPlanRequest";
import { buildRoutedPlanRequest } from "../planner/buildRoutedPlanRequest";
import { generatePathCode } from "../code/codegen";
import { parsePathCode } from "../code/lowerComposer";
import { exitHeading } from "../features/autos/pathRoute";
import { UNIT_CHOICES } from "../test/quantityDrafts";
import { act, cleanup, fireEvent, render, screen } from "@testing-library/react";
import { afterEach, beforeEach, expect, it, vi } from "vitest";
import { CanvasStage } from "./CanvasStage";
import { drawRotationHandle, type RotationHandle } from "./input/rotationHandle";
import { drawRotationMarkers } from "./path/rotationMarkers";
import { draw as drawRobot } from "./robot/robotArt";
import { MIN_AIM_WINDOW, useEditorStore, type AimMarker, type HeadingMarker, type RotationTargetMarker } from "../features/paths/pathEditorStore";
import { useRobotStore } from "../features/robot/robotStore";
import { useProjectStore, type PathProject } from "../workspace/projectStore";
import { useSettingsStore } from "../features/settings/settingsStore";

vi.mock("./input/rotationHandle", async original => ({ ...await original<typeof import("./input/rotationHandle")>(), drawRotationHandle: vi.fn() }));
vi.mock("./path/rotationMarkers", async original => ({ ...await original<typeof import("./path/rotationMarkers")>(), drawRotationMarkers: vi.fn() }));
vi.mock("./robot/robotArt", async original => ({ ...await original<typeof import("./robot/robotArt")>(), draw: vi.fn() }));

const frames = new Map<number, FrameRequestCallback>();
let nextFrame = 0;
let dpr = 1;
const state = () => useEditorStore.getState();
const frame = () => act(() => { const pending = [...frames.values()]; frames.clear(); pending.forEach(f => f(16)); });
const handle = () => vi.mocked(drawRotationHandle).mock.lastCall![1];
const pointer = (canvas: HTMLElement, type: string, handle: RotationHandle, angle: number, extra = {}) => {
  fireEvent(canvas, new MouseEvent(type, { bubbles: true, clientX: (handle.x + handle.radius * Math.cos(angle)) / dpr,
    clientY: (handle.y + handle.radius * Math.sin(angle)) / dpr, ...extra }));
};
const setup = () => {
  const view = render(<CanvasStage />); frame();
  return { ...view, canvas: screen.getByTestId("field-canvas"), arc: handle() };
};
/** the field with nothing selected, so no rotation handle is drawn. */
const setupPlain = () => {
  const view = render(<CanvasStage />); frame();
  return { ...view, canvas: screen.getByTestId("field-canvas") };
};

beforeEach(() => {
  frames.clear(); nextFrame = 0; dpr = 1;
  vi.stubGlobal("requestAnimationFrame", (callback: FrameRequestCallback) => { frames.set(++nextFrame, callback); return nextFrame; });
  vi.stubGlobal("cancelAnimationFrame", (id: number) => frames.delete(id));
  vi.spyOn(HTMLCanvasElement.prototype, "getBoundingClientRect").mockReturnValue(new DOMRect(0, 0, 800, 600));
  vi.spyOn(window, "devicePixelRatio", "get").mockImplementation(() => dpr);
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  useProjectStore.setState(useProjectStore.getInitialState(), true);
  useSettingsStore.setState(useSettingsStore.getInitialState(), true);
  useEditorStore.setState({ fieldLen: 16, fieldWid: 8, selected: 0,
    waypoints: [{ id: "a", x: 2, y: 4, heading: { fixedRad: 0 }, poseId: "saved" }, { id: "b", x: 8, y: 4, heading: "any" }],
    plan: { count: 3, stride: 5, duration: 2, samples: new Float64Array([0, 2, 4, 0, 0, 1, 5, 4, 0.3, 1, 2, 8, 4, 0.6, 0]) },
  });
  vi.mocked(drawRotationHandle).mockClear(); vi.mocked(drawRobot).mockClear();
});
afterEach(() => { cleanup(); vi.restoreAllMocks(); vi.unstubAllGlobals(); });

function moveAt(canvas: HTMLElement, type: string, x: number, y: number) {
  const transform = vi.mocked(drawRotationMarkers).mock.lastCall![2];
  const [px, py] = transform.fieldToPx(x, y);
  fireEvent(canvas, new MouseEvent(type, { bubbles: true, clientX: px / dpr, clientY: py / dpr }));
}

it("drags a rotation target along its leg as one undoable edit", () => {
  useEditorStore.setState({ selectedRot: "r", rotTargets: [{ id: "r", kind: "angle", segment: 1, at: 0.5, rad: 90 * (Math.PI / 180), turnRateRadPerSec: 120 * (Math.PI / 180) }] });
  const { canvas } = setup();
  const original = state().rotTargets, points = state().waypoints;
  moveAt(canvas, "pointermove", 5, 4);
  expect(canvas.style.cursor).toBe("grab");
  moveAt(canvas, "pointerdown", 5, 4);
  expect(canvas.style.cursor).toBe("grabbing");
  moveAt(canvas, "pointermove", 6.8, 6); frame();
  expect(vi.mocked(drawRotationMarkers).mock.lastCall![1][0]).toMatchObject({ x: expect.closeTo(6.8), y: 4 });
  expect(state().rotTargets).toBe(original);
  moveAt(canvas, "pointerup", 6.8, 6);
  expect(state().rotTargets[0]).toMatchObject({ ...original[0], at: expect.closeTo(0.8) });
  expect(state().waypoints).toBe(points);
  expect(state().past).toHaveLength(1);
  act(() => state().undo()); expect(state().rotTargets).toBe(original);
  act(() => state().redo()); expect(state().rotTargets[0].at).toBeCloseTo(0.8);
});

it.each([["start", 2 + 6 * 0.2, 2 + 6 * 0.4, { at: 0.4, until: 0.7 }], ["end", 2 + 6 * 0.7, 2 + 6 * 0.9, { at: 0.2, until: 0.9 }]] as const)(
  "drags the %s of an aim's window along its leg as one undoable edit", (_end, from, to, expected) => {
    useEditorStore.setState({ selected: null, rotTargets: [{ id: "a", kind: "aim", segment: 1, at: 0.2, until: 0.7, aimX: 5, aimY: 7 }] });
    const { canvas } = setupPlain();
    const original = state().rotTargets;
    moveAt(canvas, "pointermove", from, 4);
    expect(canvas.style.cursor).toBe("grab");
    moveAt(canvas, "pointerdown", from, 4);
    expect(state().selectedRot).toBe("a");
    expect(canvas.style.cursor).toBe("grabbing");
    moveAt(canvas, "pointermove", to, 5); frame();
    expect(vi.mocked(drawRotationMarkers).mock.lastCall![1][0]).toMatchObject({ kind: "aim" });
    expect(state().rotTargets).toBe(original);
    moveAt(canvas, "pointerup", to, 5);
    expect(state().rotTargets[0]).toMatchObject({ kind: "aim", aimX: 5, aimY: 7 });
    expect(state().rotTargets[0].at).toBeCloseTo(expected.at);
    expect((state().rotTargets[0] as AimMarker).until).toBeCloseTo(expected.until);
    expect(state().past).toHaveLength(1);
    act(() => state().undo()); expect(state().rotTargets).toBe(original);
  });

it("keeps an aim window open when one end is dragged past the other", () => {
  useEditorStore.setState({ selected: null, rotTargets: [{ id: "a", kind: "aim", segment: 1, at: 0.2, until: 0.5, aimX: 5, aimY: 7 }] });
  const { canvas } = setupPlain();
  moveAt(canvas, "pointerdown", 2 + 6 * 0.2, 4); moveAt(canvas, "pointermove", 7.5, 4); moveAt(canvas, "pointerup", 7.5, 4);
  const aim = state().rotTargets[0] as AimMarker;
  expect(aim.until).toBe(0.5);
  expect(aim.at).toBeCloseTo(0.5 - MIN_AIM_WINDOW);
});

it("selects an aim from its bar without moving it, and draws no rotation handle for it", () => {
  useEditorStore.setState({ selected: null, rotTargets: [{ id: "a", kind: "aim", segment: 1, at: 0.2, until: 0.8, aimX: 5, aimY: 7 }] });
  const { canvas } = setupPlain();
  vi.mocked(drawRotationHandle).mockClear();
  moveAt(canvas, "pointerdown", 5, 4); moveAt(canvas, "pointermove", 6, 4); moveAt(canvas, "pointerup", 6, 4); frame();
  expect(state().selectedRot).toBe("a");
  expect(state().rotTargets[0]).toMatchObject({ at: 0.2, until: 0.8 });
  expect(state().past).toHaveLength(0);
  expect(drawRotationHandle).not.toHaveBeenCalled();
});

it("draws no rotation markers for a differential drivetrain", () => {
  useRobotStore.getState().setRobot({ drivetrainType: "differential" });
  try {
    useEditorStore.setState({ selected: null, rotTargets: [{ id: "a", kind: "aim", segment: 1, at: 0.2, until: 0.8, aimX: 5, aimY: 7 },
      { id: "r", kind: "angle", segment: 1, at: 0.5, rad: 1 }] });
    const { canvas } = setupPlain();
    expect(vi.mocked(drawRotationMarkers).mock.lastCall![1]).toEqual([]);
    moveAt(canvas, "pointerdown", 5, 4); moveAt(canvas, "pointerup", 5, 4);
    expect(state().selectedRot).toBeNull();
  } finally {
    useRobotStore.getState().setRobot({ drivetrainType: "swerve" });
  }
});

it("clamps to the leg endpoint and can drag the selected target away from the waypoint again", () => {
  useEditorStore.setState({ selectedRot: "r", rotTargets: [{ id: "r", kind: "angle", segment: 1, at: 0.5, rad: 0 }] });
  const { canvas } = setup();
  moveAt(canvas, "pointerdown", 5, 4); moveAt(canvas, "pointermove", 20, 4); moveAt(canvas, "pointerup", 20, 4); frame();
  expect(state().rotTargets[0].at).toBe(1);
  moveAt(canvas, "pointerdown", 8, 4); moveAt(canvas, "pointermove", 6.5, 4); moveAt(canvas, "pointerup", 6.5, 4);
  expect(state().rotTargets[0].at).toBeCloseTo(0.75);
  expect(state().waypoints[1]).toMatchObject({ x: 8, y: 4 });
});

it.each(["pointercancel", "lostpointercapture", "blur", "Escape", "undo", "unmount", "plan", "document", "external edit"])("cancels target movement on %s without overwriting other work", reason => {
  useEditorStore.setState({ selectedRot: "r", rotTargets: [{ id: "r", kind: "angle", segment: 1, at: 0.5, rad: 0 }] });
  const { canvas, unmount } = setup();
  moveAt(canvas, "pointerdown", 5, 4); moveAt(canvas, "pointermove", 6.5, 5);
  if (reason === "Escape") fireEvent.keyDown(window, { key: "Escape" });
  else if (reason === "undo") fireEvent.keyDown(window, { key: "z", ctrlKey: true });
  else if (reason === "unmount") unmount();
  else if (reason === "blur") fireEvent(window, new Event("blur"));
  else if (reason === "plan") act(() => useEditorStore.setState({ plan: { ...state().plan! } }));
  else if (reason === "document") act(() => useEditorStore.setState({ pathId: "other" }));
  else if (reason === "external edit") act(() => state().updateRotTarget("r", { at: 0.3 }));
  else fireEvent(canvas, new MouseEvent(reason, { bubbles: true }));
  moveAt(canvas, "pointerup", 6.5, 5);
  expect(state().rotTargets[0].at).toBe(reason === "external edit" ? 0.3 : 0.5);
  expect(state().past).toHaveLength(reason === "external edit" ? 1 : 0);
});

it("clicking a rotation target without dragging only selects it", () => {
  useEditorStore.setState({ rotTargets: [{ id: "r", kind: "angle", segment: 1, at: 0.5, rad: 0 }] });
  const { canvas } = setup();
  moveAt(canvas, "pointerdown", 5, 4); moveAt(canvas, "pointerup", 5, 4);
  expect(state().selectedRot).toBe("r"); expect(state().past).toHaveLength(0);
});

it("rotates live from the grabbed angle and saves one undoable heading edit on release", () => {
  const { canvas, arc } = setup();
  const original = state().waypoints;
  pointer(canvas, "pointerdown", arc, arc.angle - 0.3);
  pointer(canvas, "pointermove", arc, arc.angle - 0.3 - Math.PI / 4); frame();
  expect(state().waypoints).toBe(original);
  expect(vi.mocked(drawRobot).mock.calls.at(-2)![4]).toBeCloseTo(Math.PI / 4);
  pointer(canvas, "pointermove", arc, arc.angle - 0.3 - Math.PI / 2); frame();
  pointer(canvas, "pointerup", arc, arc.angle - 0.3 - Math.PI / 2);
  expect(state().waypoints).toHaveLength(2);
  expect(state().waypoints[0]).toMatchObject({ x: 2, y: 4, poseId: "saved" });
  expect((state().waypoints[0].heading as { fixedRad: number }).fixedRad).toBeCloseTo(Math.PI / 2);
  expect(state().past).toHaveLength(1);
  act(() => state().undo());
  expect(state().waypoints).toBe(original);
  act(() => state().redo());
  expect((state().waypoints[0].heading as { fixedRad: number }).fixedRad).toBeCloseTo(Math.PI / 2);
});

it("neither turns a waypoint nor drags a target while the code is blocked", () => {
  useEditorStore.setState({ rotTargets: [{ id: "r", kind: "angle", segment: 1, at: 0.5, rad: 0 }] });
  const { canvas, arc } = setup();
  // through the debounce before a parse the handle stays drawn and takes no turn.
  act(() => state().setCodeBlocked(true, false));
  const waypoints = state().waypoints, targets = state().rotTargets;
  pointer(canvas, "pointerdown", arc, arc.angle - 0.3);
  pointer(canvas, "pointermove", arc, arc.angle - 0.3 - Math.PI / 2);
  pointer(canvas, "pointerup", arc, arc.angle - 0.3 - Math.PI / 2);
  moveAt(canvas, "pointerdown", 5, 4); moveAt(canvas, "pointermove", 6.8, 6); moveAt(canvas, "pointerup", 6.8, 6);
  expect(state().selectedRot).toBe("r");
  expect(state().waypoints).toBe(waypoints);
  expect(state().rotTargets).toBe(targets);
  expect(state().past).toHaveLength(0);
});

it("draws no rotation handle while the code does not parse", () => {
  setup();
  vi.mocked(drawRotationHandle).mockClear();
  act(() => state().setCodeBlocked(true)); frame();
  expect(drawRotationHandle).not.toHaveBeenCalled();
  act(() => state().setCodeBlocked(false)); frame();
  expect(drawRotationHandle).toHaveBeenCalled();
});

it("does not add a waypoint or history when clicking the arc without turning", () => {
  const { canvas, arc } = setup();
  const original = state().waypoints;
  pointer(canvas, "pointerdown", arc, arc.angle);
  pointer(canvas, "pointerup", arc, arc.angle);
  expect(state().waypoints).toBe(original);
  expect(state().past).toHaveLength(0);
});

it("starts an inherited heading from the planned rotation", () => {
  useEditorStore.setState({ selected: 1 });
  const { canvas, arc } = setup();
  expect(arc.angle).toBeCloseTo(-0.6);
  pointer(canvas, "pointerdown", arc, arc.angle);
  pointer(canvas, "pointermove", arc, arc.angle - 0.4);
  pointer(canvas, "pointerup", arc, arc.angle - 0.4);
  expect((state().waypoints[1].heading as { fixedRad: number }).fixedRad).toBeCloseTo(1);
});

it("preserves face-point mode and aim distance", () => {
  useEditorStore.setState({ waypoints: [{ id: "a", x: 2, y: 4, heading: { facePoint: { x: 5, y: 4 } } }] });
  const { canvas, arc } = setup();
  pointer(canvas, "pointerdown", arc, arc.angle);
  pointer(canvas, "pointermove", arc, arc.angle - Math.PI / 2);
  pointer(canvas, "pointerup", arc, arc.angle - Math.PI / 2);
  expect(state().waypoints[0].heading).toEqual({ facePoint: { x: 2, y: 7 } });
});

it("rotates a rotation target without changing its segment, position or turn-rate cap", () => {
  useEditorStore.setState({ selectedRot: "r", rotTargets: [{ id: "r", kind: "angle", segment: 1, at: 0.5, rad: 0, turnRateRadPerSec: 100 * (Math.PI / 180) }] });
  const { canvas, arc } = setup();
  pointer(canvas, "pointerdown", arc, arc.angle);
  pointer(canvas, "pointermove", arc, arc.angle - Math.PI / 2);
  pointer(canvas, "pointerup", arc, arc.angle - Math.PI / 2);
  expect(state().rotTargets[0]).toMatchObject(quantizeDocument({ id: "r", segment: 1, at: 0.5, kind: "angle", turnRateRadPerSec: 100 * (Math.PI / 180) }));
  expect((state().rotTargets[0] as RotationTargetMarker).rad).toBeCloseTo(Math.PI / 2);
  expect(state().waypoints[0].heading).toEqual({ fixedRad: 0 });
  expect(state().past).toHaveLength(1);
  act(() => state().undo());
  expect(state().rotTargets[0]).toMatchObject({ rad: 0 });
});

it.each(["pointercancel", "lostpointercapture", "blur", "Escape", "undo", "unmount"])("cancels without changing history on %s", reason => {
  const { canvas, arc, unmount } = setup();
  const original = state().waypoints;
  pointer(canvas, "pointerdown", arc, arc.angle);
  pointer(canvas, "pointermove", arc, arc.angle - 1);
  if (reason === "Escape") fireEvent.keyDown(window, { key: "Escape" });
  else if (reason === "undo") fireEvent.keyDown(window, { key: "z", ctrlKey: true });
  else if (reason === "unmount") unmount();
  else if (reason === "blur") fireEvent(window, new Event("blur"));
  else fireEvent(canvas, new MouseEvent(reason, { bubbles: true }));
  pointer(canvas, "pointerup", arc, arc.angle - 1);
  expect(state().waypoints).toBe(original);
  expect(state().past).toHaveLength(0);
});

it("does not overwrite an external edit made during rotation", () => {
  const { canvas, arc } = setup();
  pointer(canvas, "pointerdown", arc, arc.angle);
  pointer(canvas, "pointermove", arc, arc.angle - 1);
  act(() => state().updateWaypoint(0, { heading: { fixedRad: 2 } }));
  pointer(canvas, "pointerup", arc, arc.angle - 1);
  expect(state().waypoints[0].heading).toEqual({ fixedRad: 2 });
  expect(state().past).toHaveLength(1);
});

it.each([1, 2, 3])("snaps to 15 degrees after focusing and zooming at DPR %s", ratio => {
  dpr = ratio;
  const { canvas } = setup();
  fireEvent.click(screen.getByRole("button", { name: "Blue side" }));
  fireEvent.click(screen.getByRole("button", { name: "Zoom in" })); frame();
  const arc = handle();
  pointer(canvas, "pointermove", arc, arc.angle);
  expect(canvas.style.cursor).toBe("grab");
  pointer(canvas, "pointerdown", arc, arc.angle);
  pointer(canvas, "pointermove", arc, arc.angle - 38 * Math.PI / 180, { shiftKey: true });
  pointer(canvas, "pointerup", arc, arc.angle - 38 * Math.PI / 180);
  expect((state().waypoints[0].heading as { fixedRad: number }).fixedRad).toBeCloseTo(Math.PI / 4);
});

it("renders the selected robot's rotation before a plan exists", () => {
  useEditorStore.setState({ plan: null });
  const { canvas, arc } = setup();
  pointer(canvas, "pointerdown", arc, arc.angle);
  pointer(canvas, "pointermove", arc, arc.angle - 1); frame();
  expect(vi.mocked(drawRobot).mock.calls.at(-2)![4]).toBeCloseTo(1);
});

it("keeps the dragged heading until a new plan supplies the actual robot heading", () => {
  const { canvas, arc } = setup();
  pointer(canvas, "pointerdown", arc, arc.angle);
  pointer(canvas, "pointermove", arc, arc.angle - 1);
  pointer(canvas, "pointerup", arc, arc.angle - 1); frame();
  expect(handle().angle).toBeCloseTo(-1);
  const samples = state().plan!.samples.slice();
  samples[3] = 0.8;
  act(() => useEditorStore.setState({ plan: { ...state().plan!, samples } })); frame();
  expect(handle().angle).toBeCloseTo(-0.8);
});

it("cancels on a document switch without saving the old rotation into the new path", () => {
  const { canvas, arc } = setup();
  const original = state().waypoints;
  pointer(canvas, "pointerdown", arc, arc.angle);
  pointer(canvas, "pointermove", arc, arc.angle - 1);
  act(() => useEditorStore.setState({ pathId: "other" }));
  pointer(canvas, "pointerup", arc, arc.angle - 1);
  expect(state().waypoints).toBe(original);
  expect(state().past).toHaveLength(0);
});

it.each(["undo", "redo", "Escape"] as const)("cancels a waypoint drag on %s, back where it began with no undo entry", (reason) => {
  const { canvas } = setup();
  const before = state().waypoints;
  moveAt(canvas, "pointerdown", 8, 4); moveAt(canvas, "pointermove", 9.3, 5.6);
  expect(state().waypoints[1]).not.toMatchObject({ x: 8, y: 4 });
  const key = new KeyboardEvent("keydown", reason === "Escape" ? { key: "Escape", cancelable: true }
    : { key: reason === "undo" ? "z" : "y", ctrlKey: true, cancelable: true });
  act(() => { window.dispatchEvent(key); });
  expect(key.defaultPrevented).toBe(true);
  expect(state().waypoints).toEqual(before);
  // the rest of the drag moves nothing, and nothing waits to be undone.
  moveAt(canvas, "pointermove", 10, 6); moveAt(canvas, "pointerup", 10, 6);
  expect(state().waypoints).toEqual(before);
  expect(state().past).toHaveLength(0);
  expect(state()._gesture).toBe(false);
});

it("refreshes the rotation tooltip when units change without pointer movement", () => {
  useSettingsStore.setState({ units: "m", angularUnit: "deg", massUnit: "kg" });
  const { canvas, arc } = setup();
  pointer(canvas, "pointermove", arc, arc.angle);
  expect(canvas).toHaveAttribute("title", "Drag to rotate. Shift snaps to 15°. Escape cancels.");
  for (const preferences of [...UNIT_CHOICES, ...[...UNIT_CHOICES].reverse()]) {
    act(() => useSettingsStore.setState(preferences));
    frame();
    expect(canvas).toHaveAttribute("title", `Drag to rotate. Shift snaps to ${preferences.angularUnit === "deg" ? "15°" : "0.262 rad"}. Escape cancels.`);
  }
});

const angleSubjects = ["start", "waypoint-1", "waypoint-2", "target-1", "target-2"] as const;

type AngleSubject = typeof angleSubjects[number];
function angleAt(path: PathProject, subject: AngleSubject): number {
  return subject.startsWith("target") ? (path.rotTargets![Number(subject.at(-1)) - 1] as RotationTargetMarker).rad
    : (path.waypoints[subject === "start" ? 0 : Number(subject.at(-1))].heading as { fixedRad: number }).fixedRad;
}
function withAngle(path: PathProject, subject: AngleSubject, rad: number): PathProject {
  return subject.startsWith("target") ? { ...path, rotTargets: path.rotTargets!.map((target, i) =>
    i === Number(subject.at(-1)) - 1 ? { ...target, rad } : target) }
    : { ...path, waypoints: path.waypoints.map((point, i) => i === (subject === "start" ? 0 : Number(subject.at(-1)))
      ? { ...point, heading: { fixedRad: rad } } : point) };
}
function AngleInspector({ subject }: { subject: AngleSubject }) {
  const target = useEditorStore((s) => s.rotTargets[Number(subject.at(-1)) - 1]);
  return subject.startsWith("target")
    ? <RotationTargetRow target={target as HeadingMarker} ordinal={1} selected onUpdate={(patch) => state().updateRotTarget(target.id, patch)} onKind={() => {}} />
    : <WaypointInspector index={subject === "start" ? 0 : Number(subject.at(-1))} />;
}

it.each((["rad", "deg"] as const).flatMap(angularUnit => angleSubjects.map(subject => ({ angularUnit, subject }))))(
  "$subject has one angle across every writer and consumer in $angularUnit", ({ angularUnit, subject }) => {
    useSettingsStore.setState({ angularUnit });
    const path: PathProject = { id: "angles", name: "Angles", createdAt: 0, updatedAt: 0,
      fieldLen: 16, fieldWid: 8, maxV: 3, maxA: 3, maxC: 3,
      waypoints: [2, 8, 14].map((x, i) => ({ id: `w${i}`, x, y: 4, heading: { fixedRad: 0 } })),
      rotTargets: [1, 2].map(segment => ({ id: `r${segment}`, kind: "angle" as const, segment, at: 0.5, rad: 0, turnRateRadPerSec: 2 })) };
    useProjectStore.setState({ paths: { [path.id]: path } });
    act(() => {
      state().loadProject(path);
      state().select(subject === "start" ? 0 : Number(subject.at(-1)));
      state().selectRot(subject.startsWith("target") ? `r${subject.at(-1)}` : null);
    });
    const { canvas } = setup();
    render(<AngleInspector subject={subject} />);
    const label = subject.startsWith("target") ? "rotation angle" : "heading angle";
    const current = () => state().currentProject()!;
    const agree = (expected: number) => {
      const doc = current();
      expect(angleAt(doc, subject)).toBe(expected);
      expect(screen.getByLabelText(label)).toHaveValue(formatMeasurementValue(expected, "rad", useSettingsStore.getState()));
      const preview = buildPlanRequest(doc), routed = buildRoutedPlanRequest(doc);
      expect(preview.startHeadingRad).toBe((doc.waypoints[0].heading as { fixedRad: number }).fixedRad);
      expect(routed.start.heading).toBe(preview.startHeadingRad);
      const targets = doc.rotTargets as RotationTargetMarker[];
      const frames = [...targets.map(target => ({ seg: target.segment, at: target.at, angle: target.rad, turn_rate: target.turnRateRadPerSec })),
        ...doc.waypoints.slice(1).map((point, i) => ({ seg: i + 1, at: 1, angle: (point.heading as { fixedRad: number }).fixedRad }))];
      expect(routed.keyframes).toEqual(frames);
      expect(preview.kfAngle).toEqual(frames.map(item => item.angle));
      expect(exitHeading(doc)).toBe((doc.waypoints.at(-1)!.heading as { fixedRad: number }).fixedRad);
      for (const lang of ["java", "python", "cpp"] as const) {
        const code = generatePathCode(doc, lang);
        for (const target of targets) expect(code).toContain(`${lang === "java" ? "rotationTarget" : "rotation_target"}(${target.at}, ${target.rad}, `);
        for (const point of doc.waypoints.slice(1)) {
          const rad = (point.heading as { fixedRad: number }).fixedRad;
          expect(code).toContain(lang === "java" ? `.to(${point.x}, ${point.y}, new Rotation2d(${rad}))` : `.to(${point.x}, ${point.y}, ${rad})`);
        }
        const parsed = parsePathCode(code, lang, { current: doc, effects: new Map() });
        expect(parsed.ok, JSON.stringify(parsed)).toBe(true);
        if (!parsed.ok) throw new Error("Generated angles must parse");
        expect(parsed.doc.waypoints.map(point => point.heading)).toEqual(doc.waypoints.map(point => point.heading));
        expect(parsed.doc.rotTargets).toEqual(doc.rotTargets);
      }
      for (const target of doc.rotTargets!) {
        expect(target).not.toHaveProperty("deg");
        expect(target).not.toHaveProperty("turnRateDegPerSec");
      }
      if (subject.startsWith("target") && !state().plan) act(() => state().setPlan({ count: 3, stride: 5, duration: 2,
        samples: new Float64Array(doc.waypoints.flatMap((point, i) => [i, point.x, point.y, 0, 1])) }));
      frame();
      expect(handle().angle).toBeCloseTo(-expected);
      if (subject.startsWith("target")) {
        expect(vi.mocked(drawRotationMarkers).mock.lastCall![1].find(marker => marker.id === `r${subject.at(-1)}`)?.headingRad).toBe(expected);
      }
    };
    const input = screen.getByLabelText(label);
    fireEvent.change(input, { target: { value: "1 rad" } }); fireEvent.blur(input);
    agree(1);
    const arc = handle();
    pointer(canvas, "pointerdown", arc, arc.angle);
    pointer(canvas, "pointermove", arc, -Math.PI / 2);
    pointer(canvas, "pointerup", arc, -Math.PI / 2);
    const dragged = angleAt(current(), subject);
    expect(dragged).toBeCloseTo(Math.PI / 2);
    agree(dragged);
    act(() => state().undo()); agree(1);
    act(() => state().redo()); agree(dragged);
    for (const [i, lang] of (["java", "python", "cpp"] as const).entries()) {
      const before = current(), expected = 0.2 + i * 0.3;
      const parsed = parsePathCode(generatePathCode(withAngle(before, subject, expected), lang), lang,
        { current: before, effects: new Map() });
      expect(parsed.ok, JSON.stringify(parsed)).toBe(true);
      if (!parsed.ok) throw new Error("Imported angles must parse");
      act(() => state().replaceFromProject(parsed.doc)); agree(expected);
      act(() => state().undo()); agree(angleAt(before, subject));
      act(() => state().redo()); agree(expected);
    }
    const beforeImport = current();
    act(() => state().applyImportedProject(withAngle(beforeImport, subject, 1.25), beforeImport)); agree(1.25);
    act(() => state().undo()); agree(angleAt(beforeImport, subject));
    act(() => state().redo()); agree(1.25);
    act(() => state().mirrorPath()); agree(-1.25);
    act(() => state().undo()); agree(1.25);
    act(() => state().redo()); agree(-1.25);
    act(() => state().saveProject());
    expect(angleAt(useProjectStore.getState().paths[path.id], subject)).toBe(-1.25);
  });

it.each((["rad", "deg"] as const).flatMap(angularUnit => [false].map(target => ({ angularUnit, target }))))(
  "point-facing headings agree across writers in $angularUnit with target=$target", ({ angularUnit, target }) => {
    useSettingsStore.setState({ angularUnit });
    const originX = target ? 5 : 8;
    const path: PathProject = { id: "aim", name: "Aim route", createdAt: 0, updatedAt: 0,
      fieldLen: 16, fieldWid: 8, maxV: 3, maxA: 3, maxC: 3,
      waypoints: [{ id: "start", x: 2, y: 4, heading: { fixedRad: 0 } },
        { id: "end", x: 8, y: 4, heading: target ? "any" : { facePoint: { x: 11, y: 4 } } }],
      rotTargets: target ? [{ id: "r", segment: 1, at: 0.5, until: 1, kind: "aim", aimX: 8, aimY: 4 }] : [] };
    useProjectStore.setState({ paths: { [path.id]: path } });
    act(() => { state().loadProject(path); state().select(1); state().selectRot(target ? "r" : null); });
    function Inspector() {
      const rotation = useEditorStore(s => s.rotTargets[0]);
      return target ? <RotationTargetRow target={rotation as HeadingMarker} ordinal={1} selected onUpdate={patch => state().updateRotTarget("r", patch)} onKind={() => {}} />
        : <WaypointInspector index={1} />;
    }
    const { canvas } = setup(); render(<Inspector />);
    const current = () => state().currentProject()!;
    const point = () => target ? { x: (state().rotTargets[0] as AimMarker).aimX, y: (state().rotTargets[0] as AimMarker).aimY }
      : (state().waypoints[1].heading as { facePoint: { x: number; y: number } }).facePoint;
    const agree = (expected: { x: number; y: number }) => {
      expect(point()).toEqual(expected);
      for (const axis of ["x", "y"] as const) expect(screen.getByLabelText(`${target ? "aim" : "face"} ${axis}`))
        .toHaveValue(formatMeasurementValue(expected[axis], "m", useSettingsStore.getState()));
      const preview = buildPlanRequest(current()), routed = buildRoutedPlanRequest(current());
      expect(preview.kfIsFacing).toEqual([1]);
      expect(preview.kfAimX).toEqual([expected.x]); expect(preview.kfAimY).toEqual([expected.y]);
      expect(routed.keyframes?.[0].aim).toEqual([expected.x, expected.y]);
      for (const lang of ["java", "python", "cpp"] as const) {
        const code = generatePathCode(current(), lang);
        expect(code).toContain(lang === "cpp"
          ? `Translation2d{tempo::wpilib::units::meter_t{${expected.x}}, tempo::wpilib::units::meter_t{${expected.y}}}`
          : `Translation2d(${expected.x}, ${expected.y})`);
        const parsed = parsePathCode(code, lang, { current: current(), effects: new Map() });
        expect(parsed.ok, JSON.stringify(parsed)).toBe(true);
        if (parsed.ok) { expect(parsed.doc.waypoints).toEqual(current().waypoints); expect(parsed.doc.rotTargets).toEqual(current().rotTargets); }
      }
      if (target && !state().plan) act(() => state().setPlan({ count: 2, stride: 5, duration: 1,
        samples: new Float64Array([0, 2, 4, 0, 1, 1, 8, 4, 0, 1]) }));
      frame(); expect(handle().angle).toBeCloseTo(-Math.atan2(expected.y - 4, expected.x - originX));
    };
    const input = screen.getByLabelText(`${target ? "aim" : "face"} y`);
    fireEvent.change(input, { target: { value: "7" } }); fireEvent.blur(input);
    const edited = { x: originX + 3, y: 7 }; agree(edited);
    const arc = handle();
    pointer(canvas, "pointerdown", arc, arc.angle); pointer(canvas, "pointermove", arc, -Math.PI / 2); pointer(canvas, "pointerup", arc, -Math.PI / 2);
    const dragged = point(); agree(dragged);
    expect(dragged.x).toBeCloseTo(originX); expect(dragged.y).toBeCloseTo(4 + Math.sqrt(18));
    act(() => state().undo()); agree(edited); act(() => state().redo()); agree(dragged);
    for (const [i, lang] of (["java", "python", "cpp"] as const).entries()) {
      const expected = { x: originX + i + 1, y: i + 2 }, doc = current(), before = point();
      if (target) doc.rotTargets![0] = { ...doc.rotTargets![0] as AimMarker, aimX: expected.x, aimY: expected.y };
      else doc.waypoints[1] = { ...doc.waypoints[1], heading: { facePoint: expected } };
      const parsed = parsePathCode(generatePathCode(doc, lang), lang, { current: current(), effects: new Map() });
      expect(parsed.ok, JSON.stringify(parsed)).toBe(true);
      if (!parsed.ok) throw new Error("Point aims must parse");
      act(() => state().replaceFromProject(parsed.doc)); agree(expected);
      act(() => state().undo()); agree(before); act(() => state().redo()); agree(expected);
    }
    const before = point();
    act(() => state().mirrorPath()); const mirrored = { x: before.x, y: 8 - before.y }; agree(mirrored);
    act(() => state().undo()); agree(before); act(() => state().redo()); agree(mirrored);
  });
