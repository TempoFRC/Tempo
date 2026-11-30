import { quantizeDocument } from "./documentPrecision";
import { afterEach, beforeEach, expect, test } from "vitest";
import { act, cleanup, fireEvent, render, within } from "@testing-library/react";
import { NumberField } from "../components/form/NumberField";
import { UnitField } from "../components/form/Controls";
import { RobotConfig } from "../features/robot/RobotConfig";
import { DEFAULT_ROBOT, useRobotStore } from "../features/robot/robotStore";
import { UnitSettings } from "../features/settings/UnitSettings";
import { useSettingsStore } from "../features/settings/settingsStore";
import { selectOption } from "../test/select";
import { UNIT_CHOICES, ROBOT_UNIT_CHOICES } from "../test/quantityDrafts";
import { MeasurementScope } from "./useMeasurements";

beforeEach(() => {
  localStorage.clear();
  sessionStorage.clear();
  useSettingsStore.setState(useSettingsStore.getInitialState(), true);
  useRobotStore.setState({ config: { ...structuredClone(DEFAULT_ROBOT), driveSpeedAt12V: "3.048 m/s" }, hydrated: true });
});
afterEach(cleanup);

test("the Units tab's robot column and Robot Configuration's own unit choices share all robot preferences", () => {
  useSettingsStore.setState({ units: "in", angularUnit: "deg" });
  const view = render(<><section aria-label="App settings"><UnitSettings /></section><RobotConfig /></>);
  const app = within(view.getByRole("region", { name: "Robot configuration" }));
  const editor = within(view.getByRole("region", { name: "Paths and field" }));
  const robot = within(view.getByTestId("robot-config"));
  expect(robot.queryByRole("combobox", { name: "Robot Configuration units" })).toBeNull();
  const config = useRobotStore.getState().config;
  const linked = app.getByRole("switch", { name: "Same units as paths" });
  expect(linked).toBeChecked();
  for (const radio of app.getAllByRole("radio")) expect(radio).toBeDisabled();
  fireEvent.click(linked);
  fireEvent.click(app.getByRole("radio", { name: "m" }));
  fireEvent.click(app.getByRole("radio", { name: "lb" }));
  fireEvent.click(app.getByRole("radio", { name: "rad" }));
  expect(robot.getByLabelText("Length")).toHaveValue("0.66");
  expect(robot.getByLabelText("Measured speed at 12 V")).toHaveValue("3.05");
  expect(robot.getByRole("combobox", { name: "Mass unit" })).toHaveValue("lb");
  expect(useSettingsStore.getState()).toMatchObject({ units: "in", massUnit: "kg", angularUnit: "deg" });
  fireEvent.click(app.getByRole("radio", { name: "in" }));
  fireEvent.click(app.getByRole("radio", { name: "ft/s" }));
  expect(robot.getByLabelText("Length")).toHaveValue("25.98");
  expect(Number((robot.getByLabelText("Measured speed at 12 V") as HTMLInputElement).value)).toBeCloseTo(10, 12);
  selectOption(robot.getByRole("combobox", { name: "Mass unit" }), "kg");
  expect(app.getByRole("radio", { name: "kg" })).toBeChecked();
  fireEvent.click(editor.getByRole("radio", { name: "m" }));
  expect(Number((robot.getByLabelText("Measured speed at 12 V") as HTMLInputElement).value)).toBeCloseTo(10, 12);
  fireEvent.click(linked);
  expect(app.getByRole("switch", { name: "Same units as paths" })).toBeChecked();
  // linked, the robot group lists only mass and rotational inertia and follows the paths units.
  expect(app.queryByRole("radio", { name: "m" })).toBeNull();
  expect(editor.getByRole("radio", { name: "m" })).toBeChecked();
  expect(editor.getByRole("radio", { name: "deg" })).toBeChecked();
  expect(robot.getByLabelText("Measured speed at 12 V")).toHaveValue("3.05");
  expect(useRobotStore.getState().config).toBe(config);
});

test.each(ROBOT_UNIT_CHOICES)("robot dimension unit controls override %s without changing editor units", (robotUnits) => {
  useSettingsStore.setState({ units: "in", robotUnits });
  const config = useRobotStore.getState().config;
  const view = render(<RobotConfig />);
  for (const [name, unit] of [["Length unit", "m"], ["Front left X unit", "in"], ["Width unit", "m"]]) {
    selectOption(view.getByRole("combobox", { name }), unit);
    expect(useSettingsStore.getState()).toMatchObject({ units: "in", robotUnits: { units: unit } });
    expect(view.getByRole("combobox", { name: "Length unit" })).toHaveValue(unit);
    expect(useRobotStore.getState().config).toBe(config);
  }
});

test.each(UNIT_CHOICES)("unit switches and untouched blurs preserve robot and editor storage under %j", (preferences) => {
  useSettingsStore.setState(preferences);
  const config = useRobotStore.getState().config;
  const limits = { maxV: 3.123456789, maxA: 6.234567891, maxC: 9.345678912, autoPathLimits: false as const };
  useSettingsStore.setState(limits);
  const view = render(<><RobotConfig /><NumberField ariaLabel="editor speed" si="m/s" value={1.23456789} onChange={() => { throw Error("Untouched editor field committed"); }} /></>);
  for (let cycle = 0; cycle < 6; cycle++) {
    const units = cycle % 2 ? "m" : "in";
    for (const robotUnits of ROBOT_UNIT_CHOICES) {
      act(() => useSettingsStore.getState().update({ units, robotUnits }));
      const metric = (robotUnits === "editor" ? units : robotUnits.units) === "m";
      expect(Number((view.getByLabelText("Measured speed at 12 V") as HTMLInputElement).value)).toBeCloseTo(metric ? 3.048 : 10, 2);
      expect(Number((view.getByLabelText("editor speed") as HTMLInputElement).value)).toBeCloseTo(1.23456789 / (units === "m" ? 1 : 0.3048), 2);
      for (const name of ["Length", "Measured speed at 12 V", "default max velocity", "Preferred obstacle gap", "editor speed"]) {
        const input = view.getByLabelText(name);
        fireEvent.focus(input); fireEvent.blur(input);
      }
      expect(useRobotStore.getState().config).toBe(config);
      expect(useSettingsStore.getState()).toMatchObject(quantizeDocument(limits));
    }
  }
});

test("drafts follow the effective unit of their scope", () => {
  useSettingsStore.getState().updateUnits("robot", { units: "m" });
  const writes: number[] = [];
  const view = render(<MeasurementScope value="robot">
    <NumberField ariaLabel="robot speed" si="m/s" value={3} onChange={(value) => writes.push(value)} />
    <UnitField ariaLabel="measured speed" unit="m/s" value="3 m/s" onChange={() => { throw Error("Invalid draft committed"); }} />
  </MeasurementScope>);
  const speed = view.getByLabelText("robot speed");
  fireEvent.change(speed, { target: { value: "12.5 / 2" } });
  act(() => useSettingsStore.getState().update({ units: "m" }));
  expect(speed).toHaveValue("12.5 / 2");
  fireEvent.blur(speed);
  expect(writes).toEqual([6.25]);
  fireEvent.change(speed, { target: { value: "100" } });
  fireEvent.change(view.getByLabelText("measured speed"), { target: { value: "-" } });
  act(() => useSettingsStore.getState().updateUnits("robot", { units: "in" }));
  fireEvent.blur(speed);
  fireEvent.blur(view.getByLabelText("measured speed"));
  expect(writes).toEqual([6.25]);
  expect(Number((speed as HTMLInputElement).value)).toBeCloseTo(3 / 0.3048, 2);
});
