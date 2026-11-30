import { quantize } from "./precision";
import { act, cleanup, fireEvent, render, screen } from "@testing-library/react";
import { afterEach, beforeEach, expect, test } from "vitest";
import { RobotConfig } from "../features/robot/RobotConfig";
import { DEFAULT_ROBOT, useRobotStore } from "../features/robot/robotStore";
import { useSettingsStore } from "../features/settings/settingsStore";
import { equationText } from "../components/math/expression";
import { SCOPED_UNIT_CHOICES } from "../test/quantityDrafts";
import { assertShortNumbers } from "../test/numberDisplay";
import { equationInUnits } from "./calculationUnits";
import { massConversion, massConversionStep } from "./conversionCalculation";
import { parseMass } from "./measurements";
import { scopedUnits } from "./preferences";

const values = [1.23456789, 6.122448979591836, ...Array.from({ length: 12 }, (_, i) => (i + 1) * Math.PI)];
const aliases = ["kg", "kgs", "kilogram", "kilograms", "g", "gram", "grams", "lb", "lbs", "pound", "pounds", "oz", "ounce", "ounces"];
beforeEach(() => { sessionStorage.clear(); useSettingsStore.setState(useSettingsStore.getInitialState(), true); });
afterEach(cleanup);

test("mixed module hardware renders scalar ratios with bounded precision", () => {
  sessionStorage.setItem("tempo-robot-section", "modules");
  render(<RobotConfig />);
  for (const [index, preferences] of SCOPED_UNIT_CHOICES.entries()) {
    const ratio = values[index % values.length];
    const config = structuredClone(DEFAULT_ROBOT);
    config.modules[0].gearing = String(ratio);
    config.modules[1].gearing = "6.75";
    act(() => { useSettingsStore.setState(preferences); useRobotStore.setState({ config }); });
    const table = screen.getByRole("table", { name: "Stored module hardware" });
    for (const cell of table.querySelectorAll("td")) assertShortNumbers(cell.textContent!);
    expect(useRobotStore.getState().config.modules[0].gearing).toBe(String(quantize(ratio, 4)));
  }
}, 60000);

test("every accepted mass alias has mass precision in conversion text and scoped equations", () => {
  for (const preferences of SCOPED_UNIT_CHOICES) for (const alias of aliases) for (const spelling of [alias, alias.toUpperCase()]) {
    const input = `135.123 ${spelling}`;
    const step = massConversionStep(input)!;
    assertShortNumbers(massConversion(input)!);
    assertShortNumbers(massConversion(input)!.split(" ")[0], "kg");
    for (const scope of ["editor", "robot"] as const) {
      const equation = equationInUnits(step, scopedUnits(preferences, scope));
      for (const expression of equation.right) assertShortNumbers(equationText({ ...equation, right: [expression] }), "kg");
      expect(equationText(equation)).not.toMatch(/\(0\s(?:kg|lb)\)/);
    }
    expect(step.right.at(-1)?.measurement?.value).toBe(parseMass(input));
  }
});

test.each(["kg", "lb"] as const)("loaded mass aliases render bounded conversion help in %s", (massUnit) => {
  useSettingsStore.setState({ massUnit });
  const config = { ...structuredClone(DEFAULT_ROBOT), mass: "135.123 lbs" };
  useRobotStore.setState({ config });
  render(<RobotConfig />);
  fireEvent.mouseEnter(screen.getByRole("button", { name: "Robot mass units" }));
  const math = screen.getByRole("tooltip").querySelector("math")!;
  assertShortNumbers(math.getAttribute("aria-label")!, massUnit);
  expect(math.textContent).toContain(massUnit === "lb" ? "135.12" : "61.29");
  expect(math.textContent).not.toContain("lbs");
  expect(useRobotStore.getState().config.mass).toBe("61.291 kg");
});
