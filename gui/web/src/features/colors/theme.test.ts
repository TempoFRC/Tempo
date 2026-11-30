import { beforeEach, describe, expect, it } from "vitest";
import { readFileSync } from "node:fs";
import { resolve } from "node:path";
import { DEFAULT_COLORS, PRESET_BY_ID } from "./palette";
import { DEFAULT_THEME, labelInk, quietInk, resolveTheme } from "./theme";
import { applyThemeCss } from "./css";
import { speedColorNorm } from "../../canvas/colors";
import { hoverRingColor, STEP_NEUTRAL, STEP_PALETTE } from "../autos/stepStyle";

describe("the default theme", () => {
  it("is the palette tokens.css declares, so the chrome keeps its colours", () => {
    const tokens = readFileSync(resolve(__dirname, "../../styles/tokens.css"), "utf8");
    const token = (name: string) => new RegExp(`${name}:\\s*(#[0-9a-f]{6})`, "i").exec(tokens)?.[1]?.toLowerCase();
    expect({
      trajectory: token("--tempo-blue"), robot: token("--tempo-orange"), success: token("--tempo-green"), obstacle: token("--tempo-red"),
      command: token("--tempo-purple"), rotation: token("--tempo-teal"), selection: token("--tempo-accent"),
      allianceBlue: token("--tempo-alliance-blue"), allianceRed: token("--tempo-alliance-red"),
      text: token("--tempo-ink"), mutedText: token("--tempo-muted"), line: token("--tempo-line"),
    }).toEqual({
      trajectory: DEFAULT_COLORS.trajectory, robot: DEFAULT_COLORS.robot, success: DEFAULT_COLORS.success, obstacle: DEFAULT_COLORS.obstacle,
      command: DEFAULT_COLORS.command, rotation: DEFAULT_COLORS.rotation, selection: DEFAULT_COLORS.selection,
      allianceBlue: DEFAULT_COLORS.allianceBlue, allianceRed: DEFAULT_COLORS.allianceRed,
      text: DEFAULT_COLORS.text, mutedText: DEFAULT_COLORS.mutedText, line: DEFAULT_COLORS.line,
    });
    expect(token("--tempo-accent-hi")).toBe(DEFAULT_THEME.accentHi);
    expect(token("--tempo-accent-dim")).toBe(DEFAULT_THEME.accentDim);
    expect(token("--tempo-on-accent")).toBe(DEFAULT_THEME.onAccent);
    expect(token("--tempo-line-hi")).toBe(DEFAULT_THEME.lineHi);
    const scrollbars = readFileSync(resolve(__dirname, "../../styles/scrollbars.css"), "utf8");
    expect(/--scrollbar-thumb:\s*(#[0-9a-f]{6})/i.exec(scrollbars)?.[1]).toBe(DEFAULT_THEME.scrollThumb);
  });

  it("derives the editor's own shades", () => {
    expect(DEFAULT_THEME).toMatchObject({
      isDefault: true, commandMark: "#b794e6", avoid: "#d27378", errorText: "#e26b78", poseOutline: "#5aa9ff",
      allianceBlueOn: "#1f2168", allianceRedOn: "#692325", tagMark: "#22d36a", bumper: "#c8202e", keyRoute: "#8fa3b8", scrollThumb: "#737373",
      steps: ["#99f617", "#e737d4", "#f0f9bb", "#66a70c"], stepNeutral: "#b6bec9",
    });
    expect(STEP_PALETTE).toEqual(DEFAULT_THEME.steps);
    expect(STEP_NEUTRAL).toBe("#b6bec9");
  });

  it("keeps the speed scale's red, orange, gold and green", () => {
    expect([0, 0.4, 0.7, 1].map((u) => speedColorNorm(u, DEFAULT_THEME))).toEqual(["#cf6679", "#e8834a", "#ffc544", "#4caf7d"]);
    expect(speedColorNorm(0.2, DEFAULT_THEME)).toBe("#dc7562");
  });
});

describe("another theme", () => {
  const deutan = resolveTheme(PRESET_BY_ID.get("deuteranopia")!.colors);

  it("derives each shade from its own colour", () => {
    expect(deutan.isDefault).toBe(false);
    expect(deutan.steps).toEqual(["#03bd00", "#f156e6", "#f3ffe3", "#2c9854"]);
    expect(deutan.commandMark).not.toBe(DEFAULT_THEME.commandMark);
    expect(deutan.allianceRedOn).not.toBe(DEFAULT_THEME.allianceRedOn);
    // a colour the theme leaves at its default keeps the default's shade.
    expect(deutan.accentHi).toBe(DEFAULT_THEME.accentHi);
    expect([0, 1].map((u) => speedColorNorm(u, deutan))).toEqual([deutan.colors.obstacle, deutan.colors.success]);
  });

  it("draws the robot's bumpers in its red alliance colour", () => {
    expect(deutan.bumper).toBe(deutan.colors.allianceRed);
  });

  it("brings its text colours to labels drawn on the field, which keep their own inks in the default theme", () => {
    const high = resolveTheme(PRESET_BY_ID.get("highContrast")!.colors);
    expect(labelInk(DEFAULT_THEME, "#e5e5e5")).toBe("#e5e5e5");
    expect(quietInk(DEFAULT_THEME, "#a3a3a3")).toBe("#a3a3a3");
    expect(labelInk(deutan, "#e5e5e5")).toBe("#e5e5e5");
    expect(labelInk(high, "#e5e5e5")).toBe(high.colors.text);
    expect(quietInk(high, "#a3a3a3")).toBe(high.colors.mutedText);
    expect(high.scrollThumb).not.toBe(DEFAULT_THEME.scrollThumb);
  });

  it("rings a step that does not parse in its own neutral", () => {
    expect(hoverRingColor("nope", deutan)).toBe(deutan.stepNeutral);
  });
});

describe("the CSS tokens", () => {
  const root = document.documentElement.style;
  beforeEach(() => root.cssText = "");

  it("the default theme writes the accent only and leaves the rest to tokens.css", () => {
    applyThemeCss(resolveTheme(PRESET_BY_ID.get("tritanopia")!.colors));
    applyThemeCss(DEFAULT_THEME);
    const written = [...Array(root.length).keys()].map((i) => root.item(i)).sort();
    expect(written).toEqual(["--tempo-accent", "--tempo-accent-dim", "--tempo-accent-hi", "--tempo-on-accent"]);
    expect(root.getPropertyValue("--tempo-accent")).toBe("#ffc544");
  });

  it("another theme writes its meaning, alliance and interface colours", () => {
    const high = resolveTheme(PRESET_BY_ID.get("highContrast")!.colors);
    applyThemeCss(high);
    expect({
      blue: root.getPropertyValue("--tempo-blue"), red: root.getPropertyValue("--tempo-red"), ink: root.getPropertyValue("--tempo-ink"),
      muted: root.getPropertyValue("--tempo-muted"), line: root.getPropertyValue("--tempo-line"), alliance: root.getPropertyValue("--tempo-alliance-red"),
      tint: root.getPropertyValue("--tint-selection"), thumb: root.getPropertyValue("--scrollbar-thumb"),
    }).toEqual({
      blue: high.colors.trajectory, red: high.colors.obstacle, ink: high.colors.text, muted: high.colors.mutedText, line: high.colors.line,
      alliance: high.colors.allianceRed, tint: `${high.colors.selection}0f`, thumb: high.scrollThumb,
    });
  });
});
