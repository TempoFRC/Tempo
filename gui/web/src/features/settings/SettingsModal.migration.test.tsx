import { afterEach, beforeEach, expect, test, vi } from "vitest";
import { act, fireEvent, render, screen, within } from "@testing-library/react";
import { SettingsModal } from "./SettingsModal";
import { useSettingsStore } from "./settingsStore";
import { COLORS_KEY, useColorStore } from "../colors/colorStore";
import { KEYBINDS_KEY, useKeybindStore } from "../keybinds/keybindStore";
import { PRESET_BY_ID } from "../colors/palette";

// Every value a team saved under the previous App Settings layout (General,
// Robot project, Colors, Keybinds) keeps its storage key and shows on the tab
// that now holds it. The stored files are read as they are; nothing is rewritten.
const PREVIOUS_SETTINGS = {
  team: "254", codebaseDir: "/home/team/Robot", defaultLang: "cpp", wpilibYear: "2027",
  units: "in", massUnit: "lb", angularUnit: "deg", speedUnit: "m/s",
  robotUnits: { units: "m", massUnit: "kg", angularUnit: "rad", inertiaUnit: "lb·in²" },
  defaultFieldFocus: "alliance", homeLayout: "tabs", showLearn: false, showDonate: false, simpleNames: true, tourSeen: true,
};
const PREVIOUS_COLORS = { version: 1, active: "pit", customs: [{ id: "pit", name: "Pit lights", base: "tritanopia", colors: PRESET_BY_ID.get("tritanopia")!.colors }] };
const PREVIOUS_KEYBINDS = { version: 1, bindings: { undo: { 1: "Ctrl+u" } } };

beforeEach(async () => {
  localStorage.clear();
  localStorage.setItem("tempo.settings.v2", JSON.stringify(PREVIOUS_SETTINGS));
  localStorage.setItem(COLORS_KEY, JSON.stringify(PREVIOUS_COLORS));
  localStorage.setItem(KEYBINDS_KEY, JSON.stringify(PREVIOUS_KEYBINDS));
  useSettingsStore.setState(useSettingsStore.getInitialState(), true);
  await act(async () => {
    await useSettingsStore.getState().hydrate();
    await useColorStore.getState().hydrate();
    await useKeybindStore.getState().hydrate();
  });
});
afterEach(() => { vi.unstubAllGlobals(); });

const checked = (group: HTMLElement) => within(group).getAllByRole("radio").find((radio) => radio.getAttribute("aria-checked") === "true")?.textContent;

test("settings saved under the previous layout show on their new tabs", () => {
  vi.stubGlobal("__TAURI__", { core: { invoke: vi.fn().mockResolvedValue(undefined) } });
  render(<SettingsModal onClose={() => {}} />);

  expect(screen.getByRole("textbox", { name: "Team number" })).toHaveValue("254");
  expect(checked(screen.getByRole("radiogroup", { name: "Open the field on" }))).toBe("Alliance side");
  expect(checked(screen.getByRole("radiogroup", { name: "Paths and autos" }))).toBe("Separate tabs");
  expect(screen.getByRole("switch", { name: "Simple names" })).toBeChecked();
  expect(screen.getByRole("switch", { name: "Learn button" })).not.toBeChecked();
  expect(screen.getByRole("switch", { name: "Donate button" })).not.toBeChecked();

  fireEvent.click(screen.getByRole("tab", { name: "Units" }));
  const paths = screen.getByRole("region", { name: "Paths and field" });
  const robot = screen.getByRole("region", { name: "Robot configuration" });
  expect(checked(within(paths).getByRole("radiogroup", { name: "Length units" }))).toBe("in");
  expect(checked(within(paths).getByRole("radiogroup", { name: "Speed units" }))).toBe("m/s");
  expect(checked(within(paths).getByRole("radiogroup", { name: "Mass units" }))).toBe("lb");
  expect(checked(within(paths).getByRole("radiogroup", { name: "Rotation units" }))).toBe("deg");
  expect(within(robot).getByRole("switch", { name: "Same units as paths" })).not.toBeChecked();
  expect(checked(within(robot).getByRole("radiogroup", { name: "Length units" }))).toBe("m");
  expect(checked(within(robot).getByRole("radiogroup", { name: "Rotation units" }))).toBe("rad");
  expect(checked(within(robot).getByRole("radiogroup", { name: "Rotational inertia units" }))).toBe("lb·in²");

  fireEvent.click(screen.getByRole("tab", { name: "Appearance" }));
  expect(screen.getByRole("combobox", { name: "Theme" })).toHaveTextContent("Pit lights");

  fireEvent.click(screen.getByRole("tab", { name: "Shortcuts" }));
  expect(screen.getByRole("button", { name: /^Undo \(Global\) second shortcut: Ctrl\+U$/i })).toBeInTheDocument();

  fireEvent.click(screen.getByRole("tab", { name: "Robot code" }));
  expect(checked(screen.getByRole("radiogroup", { name: "Robot code language" }))).toBe("C++");
  expect(checked(screen.getByRole("radiogroup", { name: "WPILib year" }))).toBe("2027");
  expect(useSettingsStore.getState()).toMatchObject({ defaultLang: "cpp", wpilibYear: "2027" });
});

test("opening and leaving every tab writes nothing back over the stored files", () => {
  vi.stubGlobal("__TAURI__", { core: { invoke: vi.fn().mockResolvedValue(undefined) } });
  const before = [localStorage.getItem(COLORS_KEY), localStorage.getItem(KEYBINDS_KEY)];
  const settings = JSON.parse(localStorage.getItem("tempo.settings.v2")!);
  render(<SettingsModal onClose={() => {}} />);
  for (const tab of within(screen.getByRole("tablist", { name: "Settings sections" })).getAllByRole("tab")) fireEvent.click(tab);
  fireEvent.click(screen.getByRole("button", { name: "Done" }));
  expect([localStorage.getItem(COLORS_KEY), localStorage.getItem(KEYBINDS_KEY)]).toEqual(before);
  expect(JSON.parse(localStorage.getItem("tempo.settings.v2")!)).toEqual(settings);
  expect(settings).toMatchObject({ ...PREVIOUS_SETTINGS, robotUnits: { ...PREVIOUS_SETTINGS.robotUnits } });
});
