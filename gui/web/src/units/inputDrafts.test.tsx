import { roundCommittedValue } from "./measurements";
import { useState, type ReactNode } from "react";
import { afterEach, expect, test } from "vitest";
import { cleanup, fireEvent, render } from "@testing-library/react";
import { LenField, MassField, UnitField } from "../components/form/Controls";
import { NumberField } from "../components/form/NumberField";
import { UnitLengthField } from "../components/form/UnitLengthField";
import { OptionalNumberField } from "../features/paths/OptionalNumberField";
import { useSettingsStore } from "../features/settings/settingsStore";
import { RobotConfig } from "../features/robot/RobotConfig";
import { DEFAULT_ROBOT, useRobotStore } from "../features/robot/robotStore";
import { robotConfigCode } from "../features/robot/code/robotCodegen";
import { UNIT_CHOICES, randomDrafts, canonicalFactor, selectedUnit } from "../test/quantityDrafts";

const sources = ["m", "deg", "rad", "m/s", "m/s²", "deg/s", "rad/s", "rad/s²", "kg", "kg·m²"];

afterEach(cleanup);

test.each(UNIT_CHOICES)("all quantity controls reject incomplete drafts under %j", (preferences) => {
  useSettingsStore.setState(preferences);
  const factories: { name: string; source: string; serialized?: boolean; optional?: boolean;
    control: (value: number | string | null, write: (value: number | string | null) => void) => ReactNode }[] = sources.flatMap((source) => [
    { name: `number ${source}`, source, control: (value, write) => <NumberField value={value as number} onChange={write} si={source} ariaLabel="quantity" /> },
    { name: `optional ${source}`, source, optional: true, control: (value, write) => <OptionalNumberField value={value as number | null} onChange={write} si={source} ariaLabel="quantity" /> },
    { name: `unit ${source}`, source, serialized: true, control: (value, write) => <UnitField value={value as string} onChange={write} unit={source} ariaLabel="quantity" /> },
  ]);
  factories.push(
    { name: "length", source: "m", serialized: true, control: (value, write) => <LenField value={value as string} onChange={write} defaultUnit={preferences.units} ariaLabel="quantity" /> },
    { name: "unit length", source: "m", control: (value, write) => <UnitLengthField valueM={value as number} onChangeM={write} unit={preferences.units} ariaLabel="quantity" /> },
    { name: "mass", source: "kg", serialized: true, control: (value, write) => <MassField value={value as string} onChange={write} defaultUnit={preferences.massUnit} ariaLabel="quantity" /> },
  );
  for (const field of factories) {
    let stored: number | string | null = field.serialized ? `1.234 ${field.source}` : 1.234;
    let expected: number | null = 1.234;
    function Harness() {
      const [value, setValue] = useState(stored);
      return field.control(value, (next) => { stored = next; setValue(next); });
    }
    const view = render(<Harness />);
    const input = view.getByLabelText("quantity");
    const factor = canonicalFactor(field.source, preferences);
    const drafts = [...randomDrafts(), { text: `100. ${selectedUnit(field.source, preferences)}`, value: 100 }, { text: `100. ${field.source}`, value: 100 / factor },
      { text: "100. unsupported", value: null }];
    for (const draft of drafts) {
      const previous = stored;
      fireEvent.focus(input);
      fireEvent.change(input, { target: { value: draft.text } });
      expect(stored, `${field.name}: ${draft.text} before blur`).toBe(previous);
      fireEvent.blur(input);
      if (draft.value !== null) expected = roundCommittedValue(draft.value * factor, field.source, preferences);
      else if (field.optional && draft.text.trim() === "") expected = null;
      else { expect(stored, `${field.name}: ${draft.text}`).toBe(previous); continue; }
      if (field.serialized) {
        expect(stored).toMatch(new RegExp(`^[+-]?[\\d.e+-]+ ${field.source.replace(/[.*+?^${}()|[\]\\]/g, "\\$&")}$`));
      } else expect(typeof stored === "number" || stored === null).toBe(true);
      const number = stored === null ? null : typeof stored === "number" ? stored : Number(stored.slice(0, -field.source.length - 1));
      if (expected === null) expect(number).toBeNull();
      else expect(number, `${field.name}: ${draft.text}`).toBeCloseTo(expected, 8);
    }
    view.unmount();
  }
}, 30000);

test("a trailing decimal in measured feet per second generates canonical speed", () => {
  useSettingsStore.setState({ units: "in", angularUnit: "rad", massUnit: "kg", hydrated: true });
  useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT), slip: "300" }, hydrated: true });
  const view = render(<RobotConfig />);
  const input = view.getByLabelText("Measured speed at 12 V");
  fireEvent.change(input, { target: { value: "100." } });
  fireEvent.blur(input);
  const config = useRobotStore.getState().config;
  expect(config.driveSpeedAt12V).toMatch(/ m\/s$/);
  expect(Number(config.driveSpeedAt12V!.slice(0, -4))).toBeCloseTo(30.48, 12);
  expect(robotConfigCode(config, "java")).toContain(".topSpeed(30.48)");
  for (const text of ["100,", "100. m", "", "-", "100 in 2025"]) {
    fireEvent.change(input, { target: { value: text } }); fireEvent.blur(input);
    expect(useRobotStore.getState().config.driveSpeedAt12V).toBe(config.driveSpeedAt12V);
  }
  fireEvent.click(view.getByRole("button", { name: "Use motor estimate" }));
  expect(useRobotStore.getState().config.driveSpeedAt12V).toBe("");
});
