import { quantizeDocument } from "../../units/documentPrecision";
import { beforeEach } from "vitest";
import { act, render, screen, fireEvent, within } from "@testing-library/react";
import { PathPanel } from "./PathPanel";
import { addRotTargetForSegment } from "./RotationTargets";
import { selectPathItem, useEditorStore, type AimMarker, type RotationTargetMarker, type RotTarget } from "./pathEditorStore";
import { usePoseStore } from "../poses/poseStore";
import { useSettingsStore } from "../settings/settingsStore";

/** the selected rotation marker's editor, as the path panel shows it. */
/** the selected item as the path panel shows it, its head's trash button included. */
function PathRotations() {
  const item = useEditorStore(selectPathItem);
  return item ? <PathPanel issues={[]} onShowCode={() => {}} /> : null;
}

beforeEach(() => {
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  useEditorStore.setState({ waypoints: [
    { id: "start", x: 1, y: 1, heading: { fixedRad: 0 } },
    { id: "one", x: 2, y: 2, heading: "any" },
    { id: "two", x: 3, y: 3, heading: "any" },
  ], selected: 1 });
  useSettingsStore.setState({ units: "m", angularUnit: "deg" });
});

test("successive targets spread along a leg so they do not stack", () => {
  for (let i = 0; i < 3; i++) addRotTargetForSegment(2);
  addRotTargetForSegment(1);
  expect(useEditorStore.getState().rotTargets.map((r) => [r.segment, r.at])).toEqual([[2, 0.5], [2, 0.25], [2, 0.75], [1, 0.5]]);
  expect(useEditorStore.getState().selectedRot).toBe(useEditorStore.getState().rotTargets[3].id);
});

test("editing degrees and in-segment position writes through; delete removes it", () => {
  useEditorStore.setState({ rotTargets: [{ id: "r1", kind: "angle", segment: 1, at: 0.5, rad: 90 * (Math.PI / 180) }], selectedRot: "r1" });
  render(<PathRotations />);
  fireEvent.change(screen.getByLabelText("rotation angle"), { target: { value: "120" } });
  fireEvent.blur(screen.getByLabelText("rotation angle"));
  expect((useEditorStore.getState().rotTargets[0] as RotationTargetMarker).rad).toBe(2.0944);
  fireEvent.change(screen.getByLabelText("rotation position"), { target: { value: "25" } });
  fireEvent.blur(screen.getByLabelText("rotation position")); // 0..100 -> at=0.25
  expect(useEditorStore.getState().rotTargets[0].at).toBeCloseTo(0.25);
  fireEvent.click(screen.getByRole("button", { name: "Remove rotation target" }));
  expect(useEditorStore.getState().rotTargets).toHaveLength(0);
  expect(screen.queryByLabelText("rotation angle")).toBeNull();
});

test("switching kind turns the marker into an aim and back in place, keeping its turn-rate limit", () => {
  useEditorStore.setState({ rotTargets: [{ id: "r", kind: "angle", segment: 1, at: 0.5, rad: 0, turnRateRadPerSec: 1 }], selectedRot: "r" });
  useSettingsStore.setState({ units: "in" });
  render(<PathRotations />);
  fireEvent.click(screen.getByRole("radio", { name: "Aim target" }));
  // the aim looks at the point 2 m along the heading from the leg's end at (2, 2).
  expect(useEditorStore.getState().rotTargets[0]).toEqual({ id: "r", kind: "aim", segment: 1, at: 0.5, until: 1, aimX: 4, aimY: 2, turnRateRadPerSec: 1 });
  expect(screen.getByLabelText("aim x")).toHaveValue("157.48");
  fireEvent.change(screen.getByLabelText("aim y"), { target: { value: "3 m" } });
  fireEvent.blur(screen.getByLabelText("aim y"));
  fireEvent.change(screen.getByLabelText("turn rate cap"), { target: { value: "120" } });
  fireEvent.blur(screen.getByLabelText("turn rate cap"));
  expect(useEditorStore.getState().rotTargets[0]).toMatchObject(quantizeDocument({ kind: "aim", aimX: 4, aimY: 3, turnRateRadPerSec: 2.0944 }));
  fireEvent.click(screen.getByRole("radio", { name: "Rotation target" }));
  expect(useEditorStore.getState().rotTargets[0]).toMatchObject({ kind: "angle", at: 0.5, turnRateRadPerSec: 2.0944 });
  expect((useEditorStore.getState().rotTargets[0] as RotationTargetMarker).rad).toBeCloseTo(Math.atan2(1, 2));
  expect(useEditorStore.getState().rotTargets[0]).not.toHaveProperty("aimX");
  expect(screen.getByLabelText("turn rate cap")).toHaveValue("120");
  fireEvent.change(screen.getByLabelText("turn rate cap"), { target: { value: "0" } });
  fireEvent.blur(screen.getByLabelText("turn rate cap"));
  expect(useEditorStore.getState().rotTargets[0].turnRateRadPerSec).toBeNull();
});

test("an aim edits its window's start and end, which never cross", () => {
  useEditorStore.setState({ rotTargets: [{ id: "a", kind: "aim", segment: 1, at: 0.2, until: 0.7, aimX: 5, aimY: 5 }], selectedRot: "a" });
  render(<PathRotations />);
  fireEvent.change(screen.getByLabelText("aim start"), { target: { value: "40" } });
  fireEvent.change(screen.getByLabelText("aim end"), { target: { value: "100" } });
  expect(useEditorStore.getState().rotTargets[0]).toMatchObject({ at: 0.4, until: 1 });
  act(() => useEditorStore.getState().updateRotTarget("a", { at: 0.95 }));
  act(() => useEditorStore.getState().updateRotTarget("a", { until: 0.5 }));
  const aim = useEditorStore.getState().rotTargets[0] as AimMarker;
  expect(aim.until).toBeGreaterThan(aim.at);
});

test("an aim at a saved point follows it; a custom point unlinks it", () => {
  usePoseStore.setState({ poses: { spk: { id: "spk", name: "Speaker", kind: "landmark", x: 0.5, y: 5.5, createdAt: 0, updatedAt: 0 } } });
  useEditorStore.setState({ rotTargets: [{ id: "a", kind: "aim", segment: 1, at: 0, until: 1, aimX: 1, aimY: 1 }], selectedRot: "a" });
  render(<PathRotations />);
  fireEvent.click(screen.getByLabelText("aim point source"));
  fireEvent.click(screen.getByRole("option", { name: "Speaker" }));
  expect(useEditorStore.getState().rotTargets[0]).toMatchObject({ poseId: "spk", aimX: 0.5, aimY: 5.5 });
  expect(screen.queryByLabelText("aim x")).toBeNull();
  act(() => usePoseStore.getState().updatePose("spk", { x: 1.5 }));
  expect(useEditorStore.getState().rotTargets[0]).toMatchObject({ poseId: "spk", aimX: 1.5, aimY: 5.5 });
  act(() => usePoseStore.getState().deletePose("spk"));
  expect(useEditorStore.getState().rotTargets[0]).toMatchObject({ poseId: null, aimX: 1.5, aimY: 5.5 });
  expect(screen.getByLabelText("aim x")).toBeVisible();
});

test.each(["angle", "aim"] as const)("%s target caps retain existing values on unit switches and commit radians", (kind) => {
  const target: RotTarget = kind === "angle"
    ? { id: "r", kind, segment: 1, at: 0.5, rad: 45 * (Math.PI / 180), turnRateRadPerSec: 90 * (Math.PI / 180) }
    : { id: "r", kind, segment: 1, at: 0.5, until: 1, aimX: 1, aimY: 2, turnRateRadPerSec: 90 * (Math.PI / 180) };
  useEditorStore.setState({ rotTargets: [target], selectedRot: "r" });
  useSettingsStore.setState({ angularUnit: "rad" });
  render(<PathRotations />);
  expect(screen.getByLabelText("turn rate cap")).toHaveValue("1.571");
  expect(screen.getByText("rad/s")).toBeVisible();
  if (kind === "angle") expect(screen.getByLabelText("rotation angle")).toHaveValue("0.785");
  const before = useEditorStore.getState();
  act(() => useSettingsStore.setState({ angularUnit: "deg" }));
  expect(screen.getByLabelText("turn rate cap")).toHaveValue("90");
  expect(useEditorStore.getState()).toBe(before);
  act(() => useSettingsStore.setState({ angularUnit: "rad" }));
  expect(useEditorStore.getState()).toBe(before);
  const cap = screen.getByLabelText("turn rate cap");
  fireEvent.change(cap, { target: { value: "1.5" } });
  fireEvent.blur(cap);
  expect(useEditorStore.getState().rotTargets[0].turnRateRadPerSec).toBe(1.5);
  fireEvent.keyDown(cap, { key: "ArrowUp" });
  expect(useEditorStore.getState().rotTargets[0].turnRateRadPerSec).toBe(1.6);
  if (kind === "angle") expect((useEditorStore.getState().rotTargets[0] as RotationTargetMarker).rad).toBe(0.7854);
  fireEvent.change(cap, { target: { value: "0" } });
  fireEvent.blur(cap);
  expect(useEditorStore.getState().rotTargets[0].turnRateRadPerSec).toBeNull();
});

test("the editor keeps its target selected and unit changes do not change its values", () => {
  const targets: RotTarget[] = [{ id: "r1", kind: "angle", segment: 1, at: 0.25, rad: 45 * (Math.PI / 180) }, { id: "r2", kind: "angle", segment: 1, at: 0.75, rad: 90 * (Math.PI / 180) }];
  useEditorStore.setState({ rotTargets: targets, selectedRot: "r2" });
  render(<PathRotations />);
  const row = within(screen.getByTestId("rot-row-r2"));
  expect(screen.getByTestId("rot-row-r2")).toHaveAttribute("data-selected", "true");
  expect(screen.queryByTestId("rot-row-r1")).toBeNull();
  expect(row.getByRole("slider")).toHaveAttribute("aria-valuetext", "75% of the way here");
  fireEvent.focus(row.getByLabelText("rotation angle"));
  expect(useEditorStore.getState().selectedRot).toBe("r2");
  act(() => useSettingsStore.setState({ units: "in" }));
  expect(useEditorStore.getState().rotTargets).toEqual(quantizeDocument(targets));
});
