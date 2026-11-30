// labels drawn on the fields and the robot diagram, and the diagram's
// bumpers, follow the colour theme; the default theme keeps their own inks.
import { afterEach, describe, expect, it, vi } from "vitest";
import { drawPathRegions } from "./path/pathRegions";
import { draw as drawRobot, parse } from "./robot/robotArt";
import { makeTransform } from "./view/transform";
import { activeTheme, useColorStore } from "../features/colors/colorStore";
import { DEFAULT_ROBOT } from "../features/robot/robotStore";

/** a context that records the fill style each text and each filled shape is drawn in. */
function recorder() {
  const texts: Record<string, string> = {};
  const fills: string[] = [];
  const target = { fillStyle: "", strokeStyle: "", font: "", lineWidth: 1, globalAlpha: 1, textAlign: "", textBaseline: "" } as Record<string, unknown>;
  const ctx = new Proxy(target, {
    get: (state, key) => {
      if (key in state) return state[key as string];
      if (key === "measureText") return (text: string) => ({ width: text.length * 6 });
      if (key === "fillText") return (text: string) => { texts[text] = String(state.fillStyle); };
      if (key === "fill") return () => fills.push(String(state.fillStyle));
      return vi.fn();
    },
    set: (state, key, value) => { state[key as string] = value; return true; },
  });
  return { ctx: ctx as unknown as CanvasRenderingContext2D, texts, fills };
}

function drawLabels() {
  const { ctx, texts } = recorder(), t = makeTransform(1600, 800, 16, 8, 0);
  drawPathRegions(ctx, t, [{ kind: "rect", minX: 2, minY: 1, maxX: 4, maxY: 3 }], [], 1);
  return texts;
}

afterEach(() => useColorStore.setState(useColorStore.getInitialState(), true));

describe("labels on the field", () => {
  it("keep their own inks in the default theme", () => {
    expect(drawLabels()).toEqual({ "Avoid 1": "#e5e5e5" });
  });

  it("take High contrast's brighter text", () => {
    useColorStore.getState().choose("highContrast");
    const { text } = activeTheme().colors;
    expect(drawLabels()).toEqual({ "Avoid 1": text });
  });
});

describe("the robot drawn whole", () => {
  const bumper = () => {
    const { ctx, fills } = recorder();
    drawRobot(ctx, 200, 200, 50, Math.PI / 2, parse(DEFAULT_ROBOT), { team: "10219", accent: "#ffc544" });
    return fills[0];
  };

  it("has the default red bumpers, or the theme's red alliance colour", () => {
    expect(bumper()).toBe("#c8202e");
    useColorStore.getState().choose("deuteranopia");
    expect(bumper()).toBe(activeTheme().colors.allianceRed);
  });
});
