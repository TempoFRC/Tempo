import { beforeEach, describe, expect, it, vi } from "vitest";
import { act, fireEvent, render, screen, waitFor, within } from "@testing-library/react";
import { ColorSettings, readThemeFile, themeFile } from "./ColorSettings";
import { COLORS_KEY, activeTheme, useColorStore } from "./colorStore";
import { DEFAULT_COLORS, PRESET_BY_ID } from "./palette";
import { SettingsModal } from "../settings/SettingsModal";
import { downloadTextFile } from "../../platform/saveFile";
import { selectOption } from "../../test/select";

vi.mock("../../platform/saveFile", async (original) => ({ ...await original<typeof import("../../platform/saveFile")>(), downloadTextFile: vi.fn() }));

beforeEach(() => {
  localStorage.clear();
  document.documentElement.style.cssText = "";
  useColorStore.setState(useColorStore.getInitialState(), true);
  vi.mocked(downloadTextFile).mockClear();
});

const choice = (id: string) => document.querySelector<HTMLElement>(`[data-choice="${id}"]`)!;
const theme = () => screen.getByRole("combobox", { name: "Theme" });
const choose = (id: string) => selectOption(theme(), id);
const hex = (label: string) => screen.getByRole("textbox", { name: `${label} hex` });
const setHex = (label: string, value: string) => { fireEvent.change(hex(label), { target: { value } }); fireEvent.keyDown(hex(label), { key: "Enter" }); };

describe("the presets", () => {
  it("Settings lists every preset under Appearance as a theme row, the one in use marked", () => {
    render(<SettingsModal onClose={() => {}} />);
    fireEvent.click(screen.getByRole("tab", { name: "Appearance" }));
    const themes = screen.getByRole("region", { name: "Themes" });
    expect([...themes.querySelectorAll("[data-choice]")].map((row) => row.getAttribute("data-choice")))
      .toEqual(["default", "deuteranopia", "protanopia", "tritanopia", "highContrast"]);
    expect(theme()).toHaveTextContent("Default");
    expect(within(choice("default")).getByText("In use")).toBeInTheDocument();
    expect(within(choice("protanopia")).queryByText("In use")).toBeNull();
    for (const row of themes.querySelectorAll<HTMLElement>("[data-choice]")) {
      expect(within(row).getAllByRole("button").map((button) => button.textContent)).toEqual(expect.arrayContaining(["Edit", "Export"]));
      expect(within(row).queryByRole("button", { name: /^Delete/ })).toBeNull();
    }
    expect(within(themes).getByRole("button", { name: "New theme" })).toBeInTheDocument();
    expect(within(themes).getByRole("button", { name: "Import" })).toBeInTheDocument();
  });

  it("choosing one applies it at once and keeps it", () => {
    render(<ColorSettings />);
    choose("protanopia");
    expect(activeTheme().colors).toBe(PRESET_BY_ID.get("protanopia")!.colors);
    expect(document.documentElement.style.getPropertyValue("--tempo-accent")).toBe("#f1ac0b");
    expect(JSON.parse(localStorage.getItem(COLORS_KEY)!).active).toBe("protanopia");
    expect(theme()).toHaveTextContent("Protanopia");
    expect(within(choice("protanopia")).getByText("In use")).toBeInTheDocument();
  });

  it("a preset's Edit opens a copy of it, and its Export saves its colors", () => {
    render(<ColorSettings />);
    fireEvent.click(screen.getByRole("button", { name: "Export Tritanopia" }));
    expect(JSON.parse(vi.mocked(downloadTextFile).mock.lastCall![1])).toMatchObject({ tempoColorTheme: 1, name: "Tritanopia", base: "tritanopia" });
    fireEvent.click(screen.getByRole("button", { name: "Edit Tritanopia" }));
    expect(useColorStore.getState().customs[0]).toMatchObject({ name: "Custom", base: "tritanopia", colors: PRESET_BY_ID.get("tritanopia")!.colors });
    expect(screen.getByRole("textbox", { name: "Theme name" })).toHaveFocus();
  });
});

describe("a custom theme", () => {
  it("starts from the chosen preset, applies as it is edited, and returns to the list", async () => {
    render(<ColorSettings />);
    choose("tritanopia");
    fireEvent.click(screen.getByRole("button", { name: "New theme" }));
    expect(screen.getByText("Changes apply as you edit")).toBeInTheDocument();
    expect(screen.getByRole("textbox", { name: "Theme name" })).toHaveFocus();
    expect(screen.getByRole("textbox", { name: "Theme name" })).toHaveValue("Custom");
    const created = useColorStore.getState().customs[0];
    expect(created).toMatchObject({ name: "Custom", base: "tritanopia", colors: PRESET_BY_ID.get("tritanopia")!.colors });
    expect(useColorStore.getState().active).toBe(created.id);

    setHex("Planned route", "#2266DD");
    expect(activeTheme().colors.trajectory).toBe("#2266dd");
    expect(screen.getByRole("img", { name: "Preview of Custom" })).toBeInTheDocument();
    // an unreadable value goes back to the colour it had.
    setHex("Robot", "orange");
    expect(hex("Robot")).toHaveValue(PRESET_BY_ID.get("tritanopia")!.colors.robot);
    fireEvent.change(screen.getByLabelText("Planned route color"), { target: { value: "#112233" } });
    expect(activeTheme().colors.trajectory).toBe("#112233");
    fireEvent.click(screen.getByRole("button", { name: "Reset Planned route" }));
    expect(activeTheme().colors.trajectory).toBe(PRESET_BY_ID.get("tritanopia")!.colors.trajectory);

    fireEvent.change(screen.getByRole("textbox", { name: "Theme name" }), { target: { value: "Pit lights" } });
    fireEvent.keyDown(screen.getByRole("textbox", { name: "Theme name" }), { key: "Enter" });
    expect(useColorStore.getState().customs[0].name).toBe("Pit lights");

    fireEvent.click(screen.getByRole("button", { name: "Back to themes" }));
    await waitFor(() => expect(within(choice(created.id)).getByRole("button", { name: "Edit Pit lights" })).toHaveFocus());
    expect(choice(created.id)).toHaveTextContent("Pit lights");
  });

  it("Start from replaces every colour with that preset's", () => {
    render(<ColorSettings />);
    fireEvent.click(screen.getByRole("button", { name: "New theme" }));
    selectOption(screen.getByLabelText("Start from"), "highContrast");
    expect(useColorStore.getState().customs[0]).toMatchObject({ base: "highContrast", colors: PRESET_BY_ID.get("highContrast")!.colors });
  });

  it("warns when two colours look alike, naming the colour vision", () => {
    render(<ColorSettings />);
    choose("deuteranopia");
    fireEvent.click(screen.getByRole("button", { name: "New theme" }));
    expect(screen.getByText("No colors look alike in normal vision or with deuteranopia.")).toBeInTheDocument();
    setHex("Commands", "#3f84f0");
    const list = screen.getByRole("list", { name: "Colors that look alike" });
    expect(list).toHaveTextContent("Planned route and Commands look alike");
    setHex("Commands", PRESET_BY_ID.get("deuteranopia")!.colors.command);
    expect(screen.queryByRole("list", { name: "Colors that look alike" })).toBeNull();
  });

  it("exports as a file and imports one back, as a new theme", () => {
    render(<ColorSettings />);
    fireEvent.click(screen.getByRole("button", { name: "New theme" }));
    fireEvent.click(screen.getByRole("button", { name: "Back to themes" }));
    const theme = useColorStore.getState().customs[0];
    fireEvent.click(screen.getByRole("button", { name: `Export ${theme.name}` }));
    const [filename, text] = vi.mocked(downloadTextFile).mock.lastCall!;
    expect(filename).toBe("Custom.json");
    expect(JSON.parse(text)).toEqual(themeFile(theme));
    const imported = readThemeFile(text, "fresh");
    expect(imported).toEqual({ ...theme, id: "fresh" });
    expect(readThemeFile("{", "x")).toBe("That file is not a color theme.");
    expect(readThemeFile(JSON.stringify({ name: "x", colors: {} }), "x")).toBe("That file is not a color theme.");
  });

  it("asks before deleting, then falls back to the default", () => {
    render(<ColorSettings />);
    fireEvent.click(screen.getByRole("button", { name: "New theme" }));
    fireEvent.click(screen.getByRole("button", { name: "Back to themes" }));
    fireEvent.click(screen.getByRole("button", { name: "Delete Custom" }));
    fireEvent.click(within(screen.getByRole("group", { name: "Delete Custom" })).getByRole("button", { name: "Delete" }));
    expect(useColorStore.getState()).toMatchObject({ active: "default", customs: [] });
    expect(screen.getByRole("status")).toHaveTextContent('Deleted "Custom".');
  });

  it("keeps focus in the dialog through a delete: on its confirm, back on Delete, then on the chosen theme", () => {
    const onClose = vi.fn();
    render(<SettingsModal onClose={onClose} />);
    fireEvent.click(screen.getByRole("tab", { name: "Appearance" }));
    fireEvent.click(screen.getByRole("button", { name: "New theme" }));
    fireEvent.click(screen.getByRole("button", { name: "Back to themes" }));
    act(() => useColorStore.getState().choose("tritanopia"));

    fireEvent.click(screen.getByRole("button", { name: "Delete Custom" }));
    const confirm = () => screen.getByRole("group", { name: "Delete Custom" });
    expect(within(confirm()).getByRole("button", { name: "Cancel" })).toHaveFocus();
    fireEvent.click(within(confirm()).getByRole("button", { name: "Cancel" }));
    expect(screen.getByRole("button", { name: "Delete Custom" })).toHaveFocus();

    fireEvent.click(screen.getByRole("button", { name: "Delete Custom" }));
    fireEvent.keyDown(within(confirm()).getByRole("button", { name: "Cancel" }), { key: "Escape" });
    expect(onClose).not.toHaveBeenCalled();
    expect(screen.queryByRole("group", { name: "Delete Custom" })).toBeNull();
    expect(screen.getByRole("button", { name: "Delete Custom" })).toHaveFocus();

    fireEvent.click(screen.getByRole("button", { name: "Delete Custom" }));
    fireEvent.click(within(confirm()).getByRole("button", { name: "Delete" }));
    expect(theme()).toHaveFocus();
    expect(theme()).toHaveTextContent("Tritanopia");
    fireEvent.keyDown(document.activeElement!, { key: "Escape" });
    expect(onClose).toHaveBeenCalledTimes(1);
  });

  it("keeps focus on a colour's hex field when its reset turns off", () => {
    render(<ColorSettings />);
    fireEvent.click(screen.getByRole("button", { name: "New theme" }));
    expect(screen.getByRole("button", { name: "Reset Robot" })).toBeDisabled();
    setHex("Robot", "#123456");
    expect(screen.getByRole("button", { name: "Reset Robot" })).toHaveAttribute("title", "Reset to the starting theme");
    fireEvent.click(screen.getByRole("button", { name: "Reset Robot" }));
    expect(screen.getByRole("button", { name: "Reset Robot" })).toBeDisabled();
    expect(hex("Robot")).toHaveFocus();
    expect(hex("Robot")).toHaveValue(DEFAULT_COLORS.robot);
  });

  it("Escape in the editor goes back to the list, keeping what was typed, and leaves Settings open", () => {
    const onClose = vi.fn();
    render(<SettingsModal onClose={onClose} />);
    fireEvent.click(screen.getByRole("tab", { name: "Appearance" }));
    fireEvent.click(screen.getByRole("button", { name: "New theme" }));
    const created = useColorStore.getState().customs[0];
    fireEvent.change(screen.getByRole("textbox", { name: "Theme name" }), { target: { value: "Pit lights" } });
    fireEvent.keyDown(screen.getByRole("textbox", { name: "Theme name" }), { key: "Escape" });
    expect(onClose).not.toHaveBeenCalled();
    expect(screen.queryByRole("group", { name: /^Edit / })).toBeNull();
    expect(useColorStore.getState().customs[0].name).toBe("Pit lights");
    expect(within(choice(created.id)).getByRole("button", { name: "Edit Pit lights" })).toHaveFocus();

    fireEvent.click(screen.getByRole("button", { name: "Edit Pit lights" }));
    act(() => hex("Robot").focus());
    fireEvent.change(hex("Robot"), { target: { value: "#48e" } });
    fireEvent.keyDown(hex("Robot"), { key: "Escape" });
    expect(onClose).not.toHaveBeenCalled();
    expect(activeTheme().colors.robot).toBe("#4488ee");
  });

  it("reads a three-digit hex as its six-digit colour, typed or in a theme file", () => {
    render(<ColorSettings />);
    fireEvent.click(screen.getByRole("button", { name: "New theme" }));
    setHex("Planned route", "#48E");
    expect(activeTheme().colors.trajectory).toBe("#4488ee");
    expect(hex("Planned route")).toHaveValue("#4488ee");
    setHex("Robot", "f80");
    expect(activeTheme().colors.robot).toBe("#ff8800");
    const file = JSON.stringify({ tempoColorTheme: 1, name: "Short", base: "default", colors: { trajectory: "#4ae", robot: "#12" } });
    expect(readThemeFile(file, "short")).toMatchObject({ colors: { trajectory: "#44aaee", robot: DEFAULT_COLORS.robot } });
  });

  it("names a second new theme apart from the first", () => {
    render(<ColorSettings />);
    fireEvent.click(screen.getByRole("button", { name: "New theme" }));
    fireEvent.click(screen.getByRole("button", { name: "Back to themes" }));
    act(() => useColorStore.getState().choose("default"));
    fireEvent.click(screen.getByRole("button", { name: "New theme" }));
    expect(screen.getByRole("textbox", { name: "Theme name" })).toHaveValue("Custom 2");
  });
});
