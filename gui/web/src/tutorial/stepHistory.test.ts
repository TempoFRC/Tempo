import { afterEach, beforeEach, expect, it } from "vitest";
import { setWorkspaceActivity } from "../workspace/activity";
import { seedPath } from "./lessons";
import { capturePractice, decodePractice, seedPractice, restorePractice } from "./practiceWorkspace";
import { decodeUndo, encodeStarts, restoreStarts, type StepSnapshot } from "./stepHistory";
import { ALL_UNIT_CHOICES, ALL_ROBOT_UNIT_CHOICES } from "../test/quantityDrafts";
import { useSettingsStore } from "../features/settings/settingsStore";

beforeEach(() => { setWorkspaceActivity("practice"); seedPractice(seedPath("draw-route"), "draw-route"); });
afterEach(() => setWorkspaceActivity("workspace"));
const snapshot = (): StepSnapshot => ({ workspace: capturePractice(), codeDrafts: {}, document: "tutorial-route", selected: null });

it.each(ALL_ROBOT_UNIT_CHOICES)("practice checkpoints leave current editor and robot quantities intact under %j", (robotUnits) => {
  const editor = ALL_UNIT_CHOICES[31 - (ALL_ROBOT_UNIT_CHOICES.indexOf(robotUnits) % 32)];
  useSettingsStore.setState({ ...editor, robotUnits });
  seedPractice(seedPath("draw-route"), "draw-route");
  const saved = decodePractice(JSON.parse(JSON.stringify(capturePractice())))!;
  expect(saved.settings).not.toHaveProperty("units");
  expect(saved.settings).not.toHaveProperty("robotUnits");
  restorePractice(saved);
  expect(useSettingsStore.getState()).toMatchObject({ ...editor, robotUnits });
  useSettingsStore.setState(useSettingsStore.getInitialState(), true);
});

it("reconstructs document, preference, supporting-store and invalid-code edits from reverse changes", () => {
  const first = snapshot(), second = structuredClone(first), current = structuredClone(first);
  second.workspace.bundle.paths["tutorial-route"].waypoints.push({ id: "last", x: 9.5, y: 6, heading: "any" });
  second.workspace.settings.defaultLang = "python";
  second.workspace.bundle.poses = { pickup: { id: "pickup", name: "Pickup", kind: "waypoint", x: 8, y: 6, headingRad: 0, createdAt: 0, updatedAt: 0 } };
  second.codeDrafts["tutorial-route:java"] = { document: "tutorial-route", language: "java", text: "broken code", valid: false };
  second.selected = 2;
  current.workspace.bundle.robot.drivetrain.length = "0.8 m";
  const starts = [{ id: "first", snapshot: first }, { id: "second", snapshot: second }];
  const encoded = encodeStarts(starts, current);
  const decoded = restoreStarts(decodeUndo(JSON.parse(JSON.stringify(encoded)), ["first", "second"]), current);
  expect(decoded).toEqual(starts.map((start) => ({ ...start, snapshot: { ...start.snapshot, workspace: decodePractice(start.snapshot.workspace) } })));
  expect(JSON.stringify(encoded).length).toBeLessThan(JSON.stringify(starts).length / 4);
});

it("rejects unordered, missing and unsafe patch paths without changing the current snapshot", () => {
  const current = snapshot(), before = structuredClone(current);
  expect(decodeUndo([{ id: "second", changes: [] }, { id: "first", changes: [] }], ["first", "second"])).toEqual([]);
  expect(decodeUndo([{ id: "unknown", changes: [] }], ["first"])).toEqual([]);
  expect(decodeUndo([{ id: "first", changes: [{ path: ["__proto__", "polluted"], value: true }] }], ["first"])).toEqual([]);
  expect(restoreStarts([{ id: "first", changes: [{ path: ["absent", "field"], value: true }] }], current)).toEqual([]);
  expect(restoreStarts([{ id: "first", changes: [{ path: ["workspace", "bundle"], value: {} }] }], current)).toEqual([]);
  expect(current).toEqual(before);
  expect(Object.prototype).not.toHaveProperty("polluted");
});
