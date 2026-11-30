import { beforeEach, expect, test } from "vitest";
import { act, fireEvent, render, within } from "@testing-library/react";
import { ALL_UNIT_CHOICES, ALL_ROBOT_UNIT_CHOICES, UNIT_PAIRS, expectedRobotUnits, selectedUnit } from "../../test/quantityDrafts";
import { editorUnits } from "../../units/preferences";
import { UnitSettings } from "./UnitSettings";
import { useSettingsStore } from "./settingsStore";

beforeEach(() => {
  localStorage.clear();
  useSettingsStore.setState(useSettingsStore.getInitialState(), true);
});

const PATHS = "Paths and field", ROBOT = "Robot configuration";
const SAME = "Same units as paths";

test.each([...UNIT_PAIRS, ...ALL_ROBOT_UNIT_CHOICES.map((robotUnits, index) => ({ ...ALL_UNIT_CHOICES[index % 32], robotUnits }))])(
  "each group shows its own choices under %j", (settings) => {
    useSettingsStore.setState(settings);
    const view = render(<UnitSettings />);
    for (const scope of [PATHS, ROBOT] as const) {
      const panel = within(view.getByRole("region", { name: scope }));
      const linked = scope === ROBOT && settings.robotUnits === "editor";
      const expected = scope === PATHS || settings.robotUnits === "editor" ? settings : settings.robotUnits;
      const selected = (name: string) => within(panel.getByRole("radiogroup", { name })).getByRole("radio", { checked: true });
      if (scope === ROBOT) expect(selected("Rotational inertia units")).toHaveTextContent(expectedRobotUnits(expected).inertiaUnit!);
      else expect(panel.queryByRole("radiogroup", { name: "Rotational inertia units" })).toBeNull();
      expect(selected("Mass units")).toHaveTextContent(expected.massUnit === "lb" ? "lb" : "kg");
      if (linked) {
        // linked, Robot configuration lists only its mass and inertia, following the paths units.
        for (const name of ["Length units", "Speed units", "Acceleration units", "Rotation units"]) expect(panel.queryByRole("radiogroup", { name })).toBeNull();
      } else {
        expect(selected("Length units")).toHaveTextContent(expected.units === "in" ? "in" : "m");
        expect(selected("Speed units")).toHaveTextContent(selectedUnit("m/s", expected));
        expect(selected("Acceleration units")).toHaveTextContent(selectedUnit("m/s²", expected));
        expect(selected("Rotation units")).toHaveTextContent(expected.angularUnit === "rad" ? "rad" : "deg");
      }
      for (const radio of panel.getAllByRole("radio")) expect(radio.hasAttribute("disabled")).toBe(linked);
    }
  });

test.each(ALL_UNIT_CHOICES)("linked robot choices follow live editor values and copy on unlink under %j", (preferences) => {
  const view = render(<UnitSettings />);
  act(() => useSettingsStore.getState().update(preferences));
  const robot = () => within(view.getByRole("region", { name: ROBOT }));
  const followed = robot().getAllByRole("radio", { checked: true }).map((radio) => radio.textContent);
  fireEvent.click(view.getByRole("switch", { name: SAME }));
  const paths = within(view.getByRole("region", { name: PATHS }));
  const checked = (scope: typeof paths) => scope.getAllByRole("radio", { checked: true }).map((radio) => radio.textContent);
  expect(checked(robot()).slice(0, 5)).toEqual(checked(paths));
  expect(checked(robot()).slice(4)).toEqual(followed);
  expect(useSettingsStore.getState().robotUnits).toEqual(expectedRobotUnits(editorUnits(preferences)));
  for (const radio of view.getAllByRole("radio")) expect(radio).toBeEnabled();
  fireEvent.click(robot().getByRole("radio", { name: preferences.massUnit === "lb" ? "kg" : "lb" }));
  fireEvent.click(robot().getByRole("radio", { name: preferences.angularUnit === "rad" ? "deg" : "rad" }));
  expect(useSettingsStore.getState()).toMatchObject(preferences);
  expect(useSettingsStore.getState().robotUnits).toMatchObject({
    massUnit: preferences.massUnit === "lb" ? "kg" : "lb", angularUnit: preferences.angularUnit === "rad" ? "deg" : "rad",
  });
});

test("the groups stack in editor-first reading order", () => {
  const view = render(<UnitSettings />);
  const units = within(view.getByRole("region", { name: "Units" }));
  expect(units.getAllByRole("region").map((region) => region.textContent?.startsWith(PATHS) ? PATHS : region.textContent?.startsWith(ROBOT) ? ROBOT : "?"))
    .toEqual([PATHS, ROBOT]);
  expect(units.queryByRole("tablist")).toBeNull();
  for (const heading of units.getAllByRole("heading")) expect(heading).toBeVisible();
});

test.each([PATHS, ROBOT])("%s rate choices update independently of dimensions", (scope) => {
  const view = render(<UnitSettings />);
  if (scope === ROBOT) fireEvent.click(view.getByRole("switch", { name: SAME }));
  const column = within(view.getByRole("region", { name: scope }));
  fireEvent.click(column.getByRole("radio", { name: "in" }));
  fireEvent.click(column.getByRole("radio", { name: "m/s" }));
  const state = useSettingsStore.getState();
  const preferences = scope === PATHS ? state : state.robotUnits;
  expect(preferences).toMatchObject({ units: "in", speedUnit: "m/s" });
  expect(column.getByRole("radio", { name: "ft/s²" })).toBeChecked();
  fireEvent.click(column.getByRole("radio", { name: "m/s²" }));
  fireEvent.click(column.getByRole("radio", { name: "ft/s" }));
  expect(column.getByRole("radio", { name: "m/s²" })).toBeChecked();
  expect(column.getByRole("radio", { name: "in" })).toBeChecked();
});

test.each(["kg·m²", "lb·ft²", "lb·in²"])("MOI choice %s persists independently of mass and rotation", (inertiaUnit) => {
  const view = render(<UnitSettings />);
  fireEvent.click(view.getByRole("switch", { name: SAME }));
  const robot = within(view.getByRole("region", { name: ROBOT }));
  fireEvent.click(robot.getByRole("radio", { name: inertiaUnit }));
  fireEvent.click(robot.getByRole("radio", { name: "lb" }));
  fireEvent.click(robot.getByRole("radio", { name: "rad" }));
  expect(robot.getByRole("radio", { name: inertiaUnit })).toBeChecked();
  expect(JSON.parse(localStorage.getItem("tempo.settings.v2")!).robotUnits).toMatchObject({ inertiaUnit, massUnit: "lb", angularUnit: "rad" });
  expect(useSettingsStore.getState()).toMatchObject({ units: "m", massUnit: "kg", angularUnit: "rad" });
});

test("fresh settings select SI, metric first, with robot units linked", () => {
  const view = render(<UnitSettings />);
  const paths = within(view.getByRole("region", { name: PATHS }));
  for (const [name, value] of Object.entries({ Length: "m", Speed: "m/s", Acceleration: "m/s²", Mass: "kg", Rotation: "rad" })) {
    const group = within(paths.getByRole("radiogroup", { name: `${name} units` }));
    expect(group.getByRole("radio", { checked: true }).textContent).toBe(value);
    expect(group.getAllByRole("radio")[0].textContent).toBe(value);
  }
  expect(view.getByRole("switch", { name: SAME })).toBeChecked();
  const robot = within(view.getByRole("region", { name: ROBOT }));
  expect(within(robot.getByRole("radiogroup", { name: "Mass units" })).getByRole("radio", { checked: true }).textContent).toBe("kg");
  expect(within(view.getByRole("radiogroup", { name: "Rotational inertia units" })).getByRole("radio", { checked: true }).textContent).toBe("kg·m²");
});

const ROWS = ["Length", "Speed", "Acceleration", "Rotation", "Mass", "Rotational inertia"];
const PATH_ROWS = ROWS.slice(0, -1);
const rowsOf = (group: HTMLElement) => [...group.querySelectorAll(".app-settings-row__label")].map((label) => label.textContent);

test("the paths group lists every quantity but rotational inertia; Rotation names what it covers", () => {
  const view = render(<UnitSettings />);
  const paths = view.getByRole("region", { name: PATHS });
  expect(rowsOf(paths)).toEqual(PATH_ROWS);
  expect(within(paths).queryByText("Robot only")).toBeNull();
  expect(within(paths).getByText("Headings and angular limits")).toBeInTheDocument();
  expect(within(paths).queryByRole("radiogroup", { name: "Rotational inertia units" })).toBeNull();
  const rotation = within(paths).getAllByRole("note").filter((note) => note.closest(".app-settings-row")!.textContent!.startsWith("Rotation"));
  expect(rotation).toHaveLength(1);
  expect(rotation[0]).toHaveAccessibleName(expect.stringContaining("Generated code writes angles in this unit."));
  expect(rotation[0].getAttribute("aria-label")).not.toMatch(/Rotation2d|Degrees\.of/);
  const robot = view.getByRole("region", { name: ROBOT });
  const link = within(robot).getAllByRole("note").find((note) => note.closest(".app-settings-row")!.textContent!.startsWith(SAME))!;
  expect(link).toHaveAccessibleName(expect.stringContaining("copies them and resets rotational inertia to its default unit"));
});

test("with Same units as paths on, the robot group follows the paths units and lists mass and inertia", () => {
  useSettingsStore.setState({ units: "in", angularUnit: "deg", massUnit: "lb" });
  const view = render(<UnitSettings />);
  const robot = view.getByRole("region", { name: ROBOT });
  expect(within(robot).getByRole("switch", { name: SAME })).toBeChecked();
  expect(rowsOf(robot)).toEqual([SAME, "Mass", "Rotational inertia"]);
  const selected = () => within(within(robot).getByRole("radiogroup", { name: "Mass units" })).getByRole("radio", { checked: true }).textContent;
  expect(selected()).toBe("lb");
  act(() => useSettingsStore.getState().update({ massUnit: "kg" }));
  expect(selected()).toBe("kg");
  for (const radio of within(robot).getAllByRole("radio")) expect(radio).toBeDisabled();
});

test("with Same units as paths off, the robot group lists every quantity at full strength and leaves the paths group alone", () => {
  const view = render(<UnitSettings />);
  fireEvent.click(view.getByRole("switch", { name: SAME }));
  const robot = view.getByRole("region", { name: ROBOT });
  expect(rowsOf(robot)).toEqual([SAME, ...ROWS]);
  for (const name of ["in", "lb", "lb·in²"]) fireEvent.click(within(robot).getByRole("radio", { name }));
  for (const radio of within(robot).getAllByRole("radio")) expect(radio).toBeEnabled();
  expect(useSettingsStore.getState().robotUnits).toMatchObject({ units: "in", massUnit: "lb", inertiaUnit: "lb·in²" });
  expect(useSettingsStore.getState()).toMatchObject({ units: "m", massUnit: "kg" });
  const paths = within(view.getByRole("region", { name: PATHS }));
  expect(within(paths.getByRole("radiogroup", { name: "Length units" })).getByRole("radio", { checked: true })).toHaveTextContent("m");
  // turning Same units back on follows the paths units again.
  fireEvent.click(within(robot).getByRole("switch", { name: SAME }));
  expect(useSettingsStore.getState().robotUnits).toBe("editor");
  expect(rowsOf(view.getByRole("region", { name: ROBOT }))).toEqual([SAME, "Mass", "Rotational inertia"]);
});
