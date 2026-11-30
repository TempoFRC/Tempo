import { quantizeDocument } from "../../units/documentPrecision";
import { migratePath, useProjectStore, type PathProject } from "../../workspace/projectStore";
import { buildWorkspace, parseWorkspace } from "../../workspace/workspace";
import { useState } from "react";
import { act, cleanup, fireEvent, render } from "@testing-library/react";
import { afterEach, expect, test } from "vitest";
import { UNIT_CHOICES } from "../../test/quantityDrafts";
import { formatMeasurementValue, parseMeasurementInput, roundCommittedValue } from "../../units/measurements";
import { useSettingsStore } from "../settings/settingsStore";
import { RotationTargetRow } from "./RotationTargets";
import { SegmentTolerance } from "./SegmentCommands";
import { useEditorStore, type RotationTargetMarker } from "./pathEditorStore";
import { rotationRadians, toleranceRadians, turnRateRadians } from "./angleStorage";

afterEach(cleanup);

test.each(UNIT_CHOICES)("rotation controls commit radians and keep repeated edits stable under %j", (preferences) => {
  useSettingsStore.setState({ ...preferences, simpleNames: false });
  let stored: RotationTargetMarker = { id: "turn", kind: "angle", segment: 1, at: 0.5, rad: 90 * (Math.PI / 180), turnRateRadPerSec: 45 * (Math.PI / 180) };
  function Target() {
    const [target, setTarget] = useState(stored);
    return <RotationTargetRow target={target} ordinal={1} selected onUpdate={(patch) => {
      stored = { ...stored, ...patch } as RotationTargetMarker; setTarget(stored);
    }} onKind={() => {}} />;
  }
  useEditorStore.setState({ waypoints: [{ x: 1, y: 2, heading: "any", tolerance: { transM: 0.05, rotRad: 3 * (Math.PI / 180) } }] });
  const view = render(<><Target /><SegmentTolerance index={0} /></>);
  for (const [label, source, read] of [
    ["rotation angle", "rad", () => rotationRadians(stored)],
    ["turn rate cap", "rad/s", () => turnRateRadians(stored)],
    [/rotation error$/, "rad", () => toleranceRadians(useEditorStore.getState().waypoints[0].tolerance!)],
  ] as const) {
    const input = view.getByLabelText(label) as HTMLInputElement;
    const suffix = source === "rad/s" ? "deg/s" : "deg";
    const text = `45.123456789 ${suffix}`;
    const value = roundCommittedValue(parseMeasurementInput(text, source, preferences)!, source, preferences);
    act(() => input.focus());
    fireEvent.change(input, { target: { value: text } });
    act(() => input.blur());
    expect(read()).toBe(value);
    for (let cycle = 0; cycle < 3; cycle++) {
      const shown = formatMeasurementValue(value, source, preferences);
      act(() => input.focus());
      fireEvent.change(input, { target: { value: "" } });
      fireEvent.change(input, { target: { value: shown } });
      act(() => input.blur());
      expect(read()).toBe(value);
      expect(input.value).toBe(shown);
    }
  }
  expect(stored.rad).toBeDefined();
  expect(stored.turnRateRadPerSec).toBeDefined();
  expect(useEditorStore.getState().waypoints[0].tolerance?.rotRad).toBeDefined();
});

test("legacy angles migrate once at every document boundary without retaining shadow fields", async () => {
  let seed = 0x5120a;
  const random = () => { seed = (Math.imul(seed, 1664525) + 1013904223) >>> 0; return seed / 0x100000000; };
  for (let iteration = 0; iteration < 60; iteration++) {
    const degree = (random() - 0.5) * 720, radians = (random() - 0.5) * 6;
    const canonical = iteration % 3 !== 0, legacy = iteration % 3 !== 1;
    const expected = canonical ? radians : degree * (Math.PI / 180);
    const rate = iteration % 4 === 0 ? null : expected;
    const target = { id: "turn", segment: 1, at: 0.5,
      ...(legacy ? { deg: degree, turnRateDegPerSec: rate === null ? null : degree } : {}),
      ...(canonical ? { rad: radians, turnRateRadPerSec: rate } : {}) };
    const tolerance = { transM: 0.05, ...(legacy ? { rotDeg: degree } : {}), ...(canonical ? { rotRad: radians } : {}) };
    const path = { id: "migration", name: "Migration", createdAt: 0, updatedAt: 0, fieldLen: 16, fieldWid: 8, maxV: 3, maxA: 3, maxC: 3,
      waypoints: [{ x: 2, y: 4, heading: { fixedRad: radians } }, { x: 8, y: 4, heading: "any", tolerance }],
      rotTargets: [target] } as PathProject;
    const check = (doc: PathProject) => {
      expect(doc.rotTargets).toEqual(quantizeDocument([{ id: "turn", kind: "angle", segment: 1, at: 0.5, rad: expected, turnRateRadPerSec: rate }]));
      expect(doc.waypoints[1].tolerance).toEqual(quantizeDocument({ transM: 0.05, rotRad: expected }));
      expect(migratePath(doc)).toBe(doc);
    };
    check(migratePath(path));
    useProjectStore.setState({ paths: { [path.id]: path } });
    act(() => useEditorStore.getState().loadProject(path));
    check(useEditorStore.getState().currentProject()!);
    act(() => useEditorStore.getState().replaceFromProject(path));
    check(useEditorStore.getState().currentProject()!);
    act(() => useEditorStore.getState().applyImportedProject(path, migratePath(path)));
    check(useEditorStore.getState().currentProject()!);
    act(() => useEditorStore.getState().undo());
    check(useEditorStore.getState().currentProject()!);
    act(() => useEditorStore.getState().redo());
    check(useEditorStore.getState().currentProject()!);
    const workspace = parseWorkspace(JSON.stringify({ ...buildWorkspace(0), paths: { [path.id]: path } }));
    expect(workspace.ok).toBe(true);
    if (workspace.ok) check(workspace.bundle.paths[path.id]);
    localStorage.setItem("tempo.paths.v2", JSON.stringify({ [path.id]: path }));
    await useProjectStore.getState().hydrate();
    check(useProjectStore.getState().paths[path.id]);
  }
});
