import { beforeEach, describe, expect, it } from "vitest";
import { COLORS_KEY, activeTheme, completeColors, readCustom, readStored, useColorStore, type CustomTheme } from "./colorStore";
import { DEFAULT_COLORS, PRESET_BY_ID } from "./palette";

const stored = () => JSON.parse(localStorage.getItem(COLORS_KEY)!);
const custom = (overrides: Partial<CustomTheme> = {}): CustomTheme =>
  ({ id: "c1", name: "Pit lights", base: "deuteranopia", colors: { ...PRESET_BY_ID.get("deuteranopia")!.colors, trajectory: "#123456" }, ...overrides });

beforeEach(() => {
  localStorage.clear();
  document.documentElement.style.cssText = "";
  useColorStore.setState(useColorStore.getInitialState(), true);
});

describe("choosing colours", () => {
  it("a preset applies at once, persists, and comes back after a reload", async () => {
    useColorStore.getState().choose("tritanopia");
    expect(activeTheme().colors).toBe(PRESET_BY_ID.get("tritanopia")!.colors);
    expect(document.documentElement.style.getPropertyValue("--tempo-blue")).toBe(PRESET_BY_ID.get("tritanopia")!.colors.trajectory);
    expect(stored()).toEqual({ version: 1, active: "tritanopia", customs: [] });
    useColorStore.setState(useColorStore.getInitialState(), true);
    await useColorStore.getState().hydrate();
    expect(useColorStore.getState()).toMatchObject({ active: "tritanopia", hydrated: true });
    expect(activeTheme().colors.trajectory).toBe(PRESET_BY_ID.get("tritanopia")!.colors.trajectory);
  });

  it("an unknown id changes nothing", () => {
    useColorStore.getState().choose("sepia");
    expect(useColorStore.getState().active).toBe("default");
    expect(localStorage.getItem(COLORS_KEY)).toBeNull();
  });

  it("a saved custom theme becomes the active one, and removing it goes back to the default", () => {
    useColorStore.getState().saveCustom(custom());
    expect(useColorStore.getState().active).toBe("c1");
    expect(activeTheme().colors.trajectory).toBe("#123456");
    useColorStore.getState().saveCustom(custom({ name: "Pit lights 2", colors: { ...custom().colors, trajectory: "#654321" } }));
    expect(useColorStore.getState().customs).toHaveLength(1);
    expect(activeTheme().colors.trajectory).toBe("#654321");
    useColorStore.getState().removeCustom("c1");
    expect(useColorStore.getState()).toMatchObject({ active: "default", customs: [] });
    expect(activeTheme().isDefault).toBe(true);
    expect(document.documentElement.style.getPropertyValue("--tempo-blue")).toBe("");
  });
});

describe("the saved file", () => {
  it("fills a custom theme's missing or unreadable colours from its preset", () => {
    const theme = readCustom({ id: "x", name: "  Mine  ", base: "protanopia", colors: { trajectory: "#ABCDEF", robot: "orange", line: 3 } })!;
    expect(theme.name).toBe("Mine");
    expect(theme.colors.trajectory).toBe("#abcdef");
    expect(theme.colors.robot).toBe(PRESET_BY_ID.get("protanopia")!.colors.robot);
    expect(theme.colors.line).toBe(PRESET_BY_ID.get("protanopia")!.colors.line);
    expect(readCustom({ id: "y", name: "No base", base: "sepia", colors: {} })!.base).toBe("default");
    expect(completeColors(null)).toEqual(DEFAULT_COLORS);
  });

  it.each([null, 3, "x", [], { version: 2, active: "tritanopia", customs: [] }, { version: 1, active: "missing", customs: "no" }])("%j reads as the default", (value) => {
    expect(readStored(value)).toEqual({ active: "default", customs: [] });
  });

  it("drops customs it cannot read and a second theme with the same id", () => {
    expect(readStored({ version: 1, active: "c1", customs: [custom(), { id: "", name: "x" }, custom({ name: "Twin" }), 7] }))
      .toEqual({ active: "c1", customs: [custom()] });
  });

  it("a file from a newer format is neither used nor written over", async () => {
    const newer = JSON.stringify({ version: 2, active: "tritanopia", customs: [], gradients: {} });
    localStorage.setItem(COLORS_KEY, newer);
    await useColorStore.getState().hydrate();
    expect(useColorStore.getState()).toMatchObject({ active: "default", newerFile: true });
    useColorStore.getState().choose("protanopia");
    expect(activeTheme().colors.selection).toBe("#f1ac0b");
    expect(localStorage.getItem(COLORS_KEY)).toBe(newer);
  });
});
