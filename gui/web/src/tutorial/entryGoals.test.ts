import { scopedUnits } from "../units/preferences";
import { afterEach, beforeEach, expect, it, vi } from "vitest";
import { useSettingsStore } from "../features/settings/settingsStore";
import { SCOPED_UNIT_CHOICES, canonicalFactor } from "../test/quantityDrafts";
import { stepInUnits } from "./stepModel";
import { practiceQuantity } from "./quantities";
import { evalNumeric } from "../units/evalNumeric";
import { useEditorStore } from "../features/paths/pathEditorStore";
import { useAutoEditorStore } from "../features/autos/autoEditorStore";
import { usePackEditorStore } from "../features/packs/packEditorStore";
import { useRobotStore } from "../features/robot/robotStore";
import { setWorkspaceActivity } from "../workspace/activity";
import * as controls from "./controlState";
import { entrySatisfied, goalSatisfied } from "./goals";
import { LESSONS, type LessonStep } from "./lessons";
import { TutorialRuntime } from "./runtime";

const entries = LESSONS.flatMap((lesson) => lesson.steps.filter((step) => ["type", "replace"].includes(step.action.kind))
  .map((step) => ({ lesson: lesson.id, step, name: `${lesson.id}/${step.id}` })));
const source: Record<string, string> = {
  "code-round-trip/java": "Composer route = Composer.start(3, 3).to(8, 4);",
  "code-round-trip/invalid": "Composer route = Composer.start(3, 3).to(8.5, 4);",
  "code-round-trip/repair": "Composer route = Composer.start(3, 3).to(?, 4);",
  "code-round-trip/python": "route = Composer.start(3, 3).to(8.5, 4)",
  "code-round-trip/cpp": "auto route = Composer::start(3, 3).to(9, 4);",
  "packs-and-zones/toml": '[meta]\nname = "REBUILT practice"\nyear = 2026',
  "save-and-deploy/code-name": "Composer route = Composer.start(3, 3).to(8, 4);",
};
let runtime: TutorialRuntime;
beforeEach(() => {
  useSettingsStore.setState({ units: "m", angularUnit: "deg", massUnit: "kg", speedUnit: undefined, accelerationUnit: undefined, robotUnits: "editor" });
  localStorage.clear(); setWorkspaceActivity("practice");
  runtime = new TutorialRuntime({ init: vi.fn(), parsePack: vi.fn(), loadPack: vi.fn(), planPreview: vi.fn(), planRouted: vi.fn() });
});
afterEach(() => { runtime.dispose(); setWorkspaceActivity("workspace"); vi.restoreAllMocks(); });

/** Delete the old entry, correct a character twice, then type the requested text. */
function drafts(before: string, after: string) {
  let from = 0, end = before.length, to = after.length;
  while (from < end && from < to && before[from] === after[from]) from++;
  while (end > from && to > from && before[end - 1] === after[to - 1]) { end--; to--; }
  const states: string[] = [];
  for (let index = end - 1; index >= from; index--) states.push(before.slice(0, index) + before.slice(end));
  const left = before.slice(0, from), right = before.slice(end), insertion = after.slice(from, to);
  const correction = insertion.length > 1 ? insertion[0] : insertion === "7" ? "6" : "7";
  for (let repeat = 0; repeat < 2; repeat++) states.push(left + correction + right, left + right);
  for (let index = 1; index <= insertion.length; index++) states.push(left + insertion.slice(0, index) + right);
  expect(states.at(-1)).toBe(after);
  return states;
}

function prepare(lesson: string, step: LessonStep) {
  runtime.open(lesson, true);
  if (step.screen === "auto") useAutoEditorStore.getState().loadAuto(step.document!);
  if (step.screen === "packs") usePackEditorStore.setState({ id: step.document });
  if (step.screen === "path" && step.document) useEditorStore.setState({ pathId: step.document });
  const editor = useEditorStore.getState();
  if (lesson === "draw-route") editor.addWaypoint(practiceQuantity(9.5, "m", useSettingsStore.getState()).value, practiceQuantity(6, "m", useSettingsStore.getState()).value);
  if (lesson === "heading-and-aim") editor.updateWaypoint(1, { heading: { facePoint: { x: practiceQuantity(8, "m", useSettingsStore.getState()).value, y: practiceQuantity(7, "m", useSettingsStore.getState()).value } } });
  if (lesson === "robot-settings") {
    const robot = useRobotStore.getState();
    robot.setRobot({ drivetrain: { ...robot.config.drivetrain, length: `${practiceQuantity(0.7, "m", scopedUnits(useSettingsStore.getState(), "robot")).value} m` } });
  }
  if (lesson === "save-and-deploy") controls.practiceViews.setState({ home: { draftName: "Practice" } });
  return { ...useEditorStore.getState().currentProject()!, id: step.document ?? "tutorial-route" };
}

it.each(entries.flatMap((entry) => SCOPED_UNIT_CHOICES.map((preferences) => ({ ...entry, preferences }))))(
  "$name completes only at the instructed end of typing with $preferences", ({ lesson, step: authored, name, preferences }) => {
  useSettingsStore.setState(preferences);
  const step = stepInUnits(authored, preferences);
  const displayed = scopedUnits(preferences, authored.unitsScope ?? "editor");
  const path = prepare(lesson, step), action = step.action;
  if (action.kind !== "type" && action.kind !== "replace") throw new Error("Expected text entry");
  const before = action.kind === "replace" ? source[name] : "old";
  expect(before, "Every code exercise needs a source fixture").toBeDefined();
  const after = action.kind === "replace" ? before.replace(new RegExp(action.find, "m"), action.value) : action.value;
  expect(after).not.toBe(before);
  let control: controls.ControlState;
  vi.spyOn(controls, "controlState").mockImplementation((selector) => selector === step.target ? control : undefined);
  const sequence = drafts(before, after);
  for (const [index, text] of sequence.entries()) {
    const final = index === sequence.length - 1;
    expect(text === after).toBe(final);
    const number = evalNumeric(text);
    const quantity = action.kind === "type" ? action.quantity : undefined;
    control = quantity ? { value: number ?? "", draft: text, quantity: number === null ? null
      : { value: number * canonicalFactor(quantity.unit, displayed), unit: quantity.unit } } : { value: text };
    expect(goalSatisfied(lesson, step, path), `live value ${JSON.stringify(text)}`).toBe(final);
    if (action.kind === "type") {
      control = { value: action.value, quantity: action.quantity, draft: text, matches: () => true };
      expect(goalSatisfied(lesson, step, path), `draft over a satisfied document: ${JSON.stringify(text)}`).toBe(final);
    }
  }
});

it.each(entries.filter(({ step }) => step.action.kind === "type"))("$name rejects values outside the instructed precision", ({ step }) => {
  const action = stepInUnits(step, useSettingsStore.getState()).action;
  if (action.kind !== "type" || !Number.isFinite(Number(action.value))) return;
  for (const direction of [-1, 1]) {
    const offset = direction * (action.tolerance ?? 0.01) * 1.01;
    expect(entrySatisfied(step, { value: Number(action.value) + offset,
      quantity: action.quantity && { ...action.quantity, value: action.quantity.value + offset } })).toBe(false);
  }
});
