import { renderToStaticMarkup } from "react-dom/server";
import { expect, test } from "vitest";
import { ALL_UNIT_PAIRS, UNIT_PAIRS } from "../test/quantityDrafts";
import { assertRoundTarget, assertShortNumbers, precisionForUnit } from "../test/numberDisplay";
import { formatQuantityText, measurementUnit, parseMeasurementInput } from "../units/measurements";
import { scopedUnits } from "../units/preferences";
import { LESSONS } from "./lessons";
import { matchesPracticeQuantity } from "./quantities";
import { entrySatisfied } from "./goals";
import { useSettingsStore } from "../features/settings/settingsStore";
import { stepInUnits } from "./stepModel";

test("every lesson instruction stays short and typeable under every editor and robot unit combination", () => {
  for (const settings of [...UNIT_PAIRS, ...ALL_UNIT_PAIRS]) {
    useSettingsStore.setState(settings);
    for (const lesson of LESSONS) for (const authored of lesson.steps) {
      const preferences = scopedUnits(settings, authored.unitsScope ?? "editor");
      const step = stepInUnits(authored, settings);
      const action = step.action;
      const unit = action.kind === "type" && action.quantity ? measurementUnit(action.quantity.unit, preferences).unit : "";
      const context = `${lesson.id}/${step.id} ${JSON.stringify(settings)}`;
      const instruction = renderToStaticMarkup(<h2>{step.goal}</h2>);
      const explanation = renderToStaticMarkup(<p>{formatQuantityText(step.why, preferences)}</p>);
      assertShortNumbers(instruction, unit, context);
      assertShortNumbers(explanation, "", context);
      if (action.kind !== "type" || !action.quantity) continue;
      assertRoundTarget(action.value, unit);
      const value = parseMeasurementInput(action.value, action.quantity.unit, preferences)!;
      const target = { ...action.quantity, tolerance: action.tolerance! };
      const increment = 10 ** -precisionForUnit(unit) / measurementUnit(target.unit, preferences).scale;
      for (const offset of [-1, -0.5001, -0.5, -0.4999, 0, 0.4999, 0.5, 0.5001, 1]) {
        const quantity = { value: value + offset * increment, unit: target.unit };
        const expected = Math.abs(offset) < 0.5;
        expect(matchesPracticeQuantity(quantity, target), `${context} offset ${offset}`).toBe(expected);
        expect(entrySatisfied(authored, { value: quantity.value, quantity }), `${context} entry offset ${offset}`).toBe(expected);
      }
      expect(matchesPracticeQuantity(target, target), context).toBe(true);
    }
  }
}, 60000);

test("the display audit rejects long converted instructions and coordinates", () => {
  for (const text of ["Enter 374.01574803149606 in X.", "353.717621083011"])
    expect(() => assertShortNumbers(text, "in")).toThrow();
  for (const text of ["Angle 45.12 deg", "Speed 4.567 ft/s", "Mass 61.234 kg", "1234567"])
    expect(() => assertShortNumbers(text)).toThrow();
});
