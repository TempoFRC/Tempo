import { checkIssue } from "./checks";
import { goalSatisfied } from "./goals";
import { useEditorStore } from "../features/paths/pathEditorStore";
import { scopedUnits } from "../units/preferences";
import { useState } from "react";
import { act, cleanup, fireEvent, render, screen } from "@testing-library/react";
import { afterEach, beforeEach, expect, it, vi } from "vitest";
import { NumberField } from "../components/form/NumberField";
import { UnitLengthField } from "../components/form/UnitLengthField";
import { LenField, MassField } from "../components/form/Controls";
import { OptionalNumberField } from "../features/paths/OptionalNumberField";
import { useSettingsStore } from "../features/settings/settingsStore";
import { ALL_UNIT_PAIRS, UNIT_PAIRS, SCOPED_UNIT_CHOICES, canonicalFactor } from "../test/quantityDrafts";
import { measurementUnit, parseLen, parseMass, roundCommittedValue, sameQuantity } from "../units/measurements";
import { MeasurementScope, useMeasurements } from "../units/useMeasurements";
import { setWorkspaceActivity } from "../workspace/activity";
import { LESSONS } from "./lessons";
import { applyPracticePreferences, practicePreferencesQuery } from "./practicePreferences";
import { capturePractice, decodePractice, restorePractice, seedPractice } from "./practiceWorkspace";
import { seedPath } from "./lessons";
import { stepInUnits, typeQuantity } from "./stepModel";
import { TutorialRuntime } from "./runtime";

const fields = [
  { kind: "number", unit: "m", value: 9.5 },
  { kind: "number", unit: "deg", value: 45 },
  { kind: "number", unit: "m/s", value: 3 },
  { kind: "number", unit: "m/s²", value: 6 },
  { kind: "number", unit: "rad/s", value: 2 },
  { kind: "number", unit: "kg·m²", value: 5 },
  { kind: "optional", unit: "m/s", value: 2 },
  { kind: "length", unit: "m", value: 9.5 },
  { kind: "frame", unit: "m", value: 0.7 },
  { kind: "mass", unit: "kg", value: 55 },
] as const;
let runtime: TutorialRuntime;
beforeEach(() => {
  localStorage.clear(); setWorkspaceActivity("practice");
  runtime = new TutorialRuntime({ init: vi.fn(), parsePack: vi.fn(), loadPack: vi.fn(), planPreview: vi.fn(), planRouted: vi.fn() });
});
afterEach(() => { cleanup(); runtime.dispose(); setWorkspaceActivity("workspace"); });

it.each(fields.flatMap((field) => SCOPED_UNIT_CHOICES.flatMap((preferences) =>
  (["editor", "robot"] as const).map((scope) => ({ ...field, preferences, scope })))))(
  "$kind $unit commits only the complete instructed draft under $preferences in $scope", async ({ kind, unit, value, preferences, scope }) => {
    useSettingsStore.setState(preferences);
    runtime.open("first-motion");
    const authored = typeQuantity(unit, "quantity", "Enter {value} in Value.", 'input[aria-label="Value"]', value, { unitsScope: scope });
    const step = stepInUnits(authored, preferences);
    if (step.action.kind !== "type") throw new Error("Expected a quantity input");
    const text = step.action.value;
    const displayed = scopedUnits(preferences, scope);
    expect(roundCommittedValue(Number(text) * canonicalFactor(unit, displayed), unit, displayed)).toBeCloseTo(step.action.quantity!.value, 12);
    const lesson = { ...LESSONS[0], id: "quantity", steps: [authored] };
    runtime.state.setState((state) => ({ lesson, record: { ...state.record!, stepId: step.id } }));
    let stored = 0;
    function Input() {
      const measure = useMeasurements();
      const [current, setCurrent] = useState(0);
      const update = (next: number) => { stored = next; setCurrent(next); };
      if (kind === "length") return <UnitLengthField ariaLabel="Value" valueM={current} unit={measure.preferences.units} onChangeM={update} />;
      if (kind === "frame") return <LenField ariaLabel="Value" value={`${current} m`} defaultUnit={measure.preferences.units} onChange={(next) => update(parseLen(next))} />;
      if (kind === "mass") return <MassField ariaLabel="Value" value={`${current} kg`} defaultUnit={measure.preferences.massUnit} onChange={(next) => update(parseMass(next))} />;
      if (kind === "optional") return <OptionalNumberField ariaLabel="Value" value={current} si={unit} onChange={(next) => update(next ?? 0)} />;
      return <NumberField ariaLabel="Value" value={current} si={unit} onChange={update} />;
    }
    render(<MeasurementScope value={scope}><Input /></MeasurementScope>);
    const input = screen.getByRole("textbox", { name: "Value" });
    const wrong = String(Number(text) + 123);
    const drafts = ["", wrong, "", wrong, "", ...Array.from(text, (_, index) => text.slice(0, index + 1))];
    for (const [index, draft] of drafts.entries()) {
      await act(async () => { fireEvent.change(input, { target: { value: draft } }); });
      expect(runtime.state.getState().passed, JSON.stringify(draft)).toBe(index === drafts.length - 1);
    }
    expect(sameQuantity({ value: stored, unit }, step.action.quantity!)).toBe(true);
    for (const draft of [text.slice(0, -1), "", "-"]) {
      await act(async () => { fireEvent.change(input, { target: { value: draft } }); });
      expect(runtime.state.getState().passed, `unfinished draft over ${stored}`).toBe(false);
    }
  });

it.each(SCOPED_UNIT_CHOICES)("preserves %j across the practice boundary, lesson reset and restore", (preferences) => {
  for (const simpleNames of [false, true]) {
    const chosen = { ...preferences, simpleNames };
    const query = practicePreferencesQuery(chosen);
    useSettingsStore.setState({ units: "m", angularUnit: "deg", massUnit: "kg", robotUnits: "editor", simpleNames: false });
    applyPracticePreferences(query);
    expect(useSettingsStore.getState()).toMatchObject(chosen);
    for (const lesson of LESSONS) {
      seedPractice(seedPath(lesson.id), lesson.id);
      expect(useSettingsStore.getState()).toMatchObject(chosen);
      const snapshot = decodePractice(JSON.parse(JSON.stringify(capturePractice())))!;
      expect(snapshot.settings).not.toHaveProperty("units");
      expect(snapshot.settings).not.toHaveProperty("simpleNames");
      restorePractice(snapshot);
      expect(useSettingsStore.getState()).toMatchObject(chosen);
      for (const authored of lesson.steps) {
        const step = stepInUnits(authored, preferences);
        const lengthUnit = scopedUnits(preferences, authored.unitsScope ?? "editor").units;
        if (step.choice?.lengthUnit) expect(step.choice.value).toBe(lengthUnit);
        if (step.screen === "robot" && step.action.kind === "type" && step.action.quantity) expect(step.unitsScope).toBe("robot");
      }
    }
  }
});

it("ignores invalid unit query values", () => {
  const chosen = SCOPED_UNIT_CHOICES.at(-1)!;
  useSettingsStore.setState(chosen);
  applyPracticePreferences("?lengthUnit=ft&angleUnit=turn&massUnit=g&speedUnit=mph&accelerationUnit=G&robotUnits=feet");
  expect(useSettingsStore.getState()).toMatchObject(chosen);
});

it("carries every independent unit pair through the practice URL", () => {
  for (const preferences of [...ALL_UNIT_PAIRS, ...UNIT_PAIRS]) for (const simpleNames of [false, true]) {
    const chosen = { ...preferences, simpleNames };
    useSettingsStore.setState(useSettingsStore.getInitialState(), true);
    applyPracticePreferences(practicePreferencesQuery(chosen));
    expect(useSettingsStore.getState()).toMatchObject(chosen);
    for (const scope of ["editor", "robot"] as const)
      expect(scopedUnits(useSettingsStore.getState(), scope)).toEqual(scopedUnits(preferences, scope));
  }
});

it("clears explicit rate choices when practice uses length-system defaults", () => {
  useSettingsStore.setState({ speedUnit: "m/s", accelerationUnit: "ft/s²" });
  const chosen = { units: "in", angularUnit: "rad", massUnit: "lb", robotUnits: "editor", simpleNames: true } as const;
  applyPracticePreferences(practicePreferencesQuery(chosen));
  expect(useSettingsStore.getState()).toMatchObject({ ...chosen, speedUnit: undefined, accelerationUnit: undefined });
});

it("uses imperial rates for an imperial practice link without explicit rate preferences", () => {
  useSettingsStore.setState({ units: "m", speedUnit: "m/s", accelerationUnit: "m/s²", robotUnits: "editor" });
  applyPracticePreferences("?lengthUnit=in");
  seedPractice(seedPath("draw-route"), "draw-route");
  const settings = useSettingsStore.getState();
  expect(measurementUnit("m/s", settings).unit).toBe("ft/s");
  expect(measurementUnit("m/s²", settings).unit).toBe("ft/s²");
  expect(scopedUnits(settings, "robot").units).toBe("in");
});

it.each(["m/s", "ft/s"] as const)("rejects a visibly different %s speed after blur in both completion checks", async (speedUnit) => {
  useSettingsStore.setState({ units: "m", speedUnit, angularUnit: "rad", robotUnits: "editor" });
  const lesson = LESSONS.find((entry) => entry.id === "speed-and-scope")!;
  const authored = lesson.steps.find((step) => step.action.kind === "type" && step.action.quantity?.unit === "m/s")!;
  runtime.open(lesson.id, true);
  const step = stepInUnits(authored, useSettingsStore.getState());
  if (step.action.kind !== "type") throw new Error("Expected a speed input");
  runtime.state.setState((state) => ({ record: { ...state.record!, stepId: authored.id } }));
  const editor = useEditorStore.getState();
  editor.select(1);
  function Input() {
    const speed = useEditorStore((state) => state.waypoints[1].maxVel ?? 0);
    return <NumberField ariaLabel="max vel" value={speed} si="m/s"
      onChange={(maxVel) => editor.updateWaypoint(1, { maxVel, inheritLimits: false, preset: undefined })} />;
  }
  render(<Input />);
  const input = screen.getByRole("textbox");
  const center = Number(step.action.value);
  const rejected = [center - 0.4, center + 0.005, ...(speedUnit === "m/s" ? [center - 0.005] : [])];
  for (const [text, passed] of [...rejected.map((value) => [String(value), false] as const), [step.action.value, true] as const]) {
    await act(async () => { editor.updateWaypoint(1, { maxVel: 2 }); });
    await act(async () => { fireEvent.change(input, { target: { value: text } }); fireEvent.blur(input); });
    const path = useEditorStore.getState().currentProject()!;
    expect(goalSatisfied(lesson.id, authored, path), text).toBe(passed);
    expect(checkIssue(path, "speed", null) === null, text).toBe(passed);
    expect(runtime.state.getState().passed, `runtime: ${text}`).toBe(passed);
  }
});
