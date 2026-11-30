// every preset keeps its colours apart as the colour vision it is made for
// sees them, and as normal vision does, for the people sharing a screen.
import { describe, expect, it } from "vitest";
import { MEANING_NAMES, PRESETS, STEP_NAMES, type ColorName, type Preset } from "./palette";
import { contrast, difference, hueGap, type Vision } from "./vision";
import { stepStyles } from "../autos/stepStyle";
import { resolveTheme } from "./theme";

const visionsOf = (preset: Preset): Vision[] => preset.vision === "normal" ? ["normal"] : [preset.vision, "normal"];
const smallest = (preset: Preset, a: readonly ColorName[], b: readonly ColorName[]) => {
  let min = { gap: Infinity, pair: "" };
  for (const vision of visionsOf(preset)) for (const x of a) for (const y of b) {
    if (x === y) continue;
    const gap = difference(preset.colors[x], preset.colors[y], vision);
    if (gap < min.gap) min = { gap, pair: `${x} beside ${y}, ${vision}` };
  }
  return min;
};
const STEPS_AND_NEUTRAL: readonly ColorName[] = [...STEP_NAMES, "stepNeutral"];
const COLOR_VISION = PRESETS.filter((preset) => preset.vision !== "normal");

describe.each(PRESETS.map((preset) => [preset.label, preset] as const))("%s", (_label, preset) => {
  it("keeps the step colours and the neutral 15 CIEDE2000 apart", () => {
    const { gap, pair } = smallest(preset, STEPS_AND_NEUTRAL, STEPS_AND_NEUTRAL);
    expect(gap, pair).toBeGreaterThanOrEqual(15);
  });

  it("keeps every step colour 25 degrees of hue and 15 CIEDE2000 from each meaning colour in normal vision", () => {
    for (const step of STEP_NAMES) for (const meaning of MEANING_NAMES) {
      const pair = `${step} beside ${meaning}`;
      expect(hueGap(preset.colors[step], preset.colors[meaning]), pair).toBeGreaterThanOrEqual(25);
      expect(difference(preset.colors[step], preset.colors[meaning]), pair).toBeGreaterThanOrEqual(15);
    }
  });

  it("stays readable on the field and the panels", () => {
    for (const name of [...MEANING_NAMES, ...STEPS_AND_NEUTRAL, "allianceBlue", "allianceRed", "pathStart", "pathEnd", "text"] as const) {
      expect(contrast(preset.colors[name], "#111214"), name).toBeGreaterThanOrEqual(3);
    }
    expect(contrast(preset.colors.mutedText, "#161616")).toBeGreaterThanOrEqual(4.5);
  });

  it("colours the steps of an auto from its own palette", () => {
    const drive = (id: string) => ({ kind: "composer" as const, id, composerId: `p-${id}` });
    const styles = stepStyles({ kind: "group", id: "root", type: "sequence", children: [drive("a"), drive("b"), { kind: "wait", id: "w", seconds: 1 }] },
      "a", () => undefined, resolveTheme(preset.colors));
    expect([...styles.byId.values()].map((style) => style.color)).toEqual([preset.colors.step1, preset.colors.step2, preset.colors.stepNeutral]);
  });
});

describe.each(COLOR_VISION.map((preset) => [preset.label, preset] as const))("%s, as its colour vision sees it", (_label, preset) => {
  it("keeps the meaning colours 12 CIEDE2000 apart", () => {
    const { gap, pair } = smallest(preset, MEANING_NAMES, MEANING_NAMES);
    expect(gap, pair).toBeGreaterThanOrEqual(12);
  });

  it("keeps every meaning colour 12 CIEDE2000 from the step colours and the neutral", () => {
    const { gap, pair } = smallest(preset, MEANING_NAMES, STEPS_AND_NEUTRAL);
    expect(gap, pair).toBeGreaterThanOrEqual(12);
  });

  it("keeps the alliances and the path ends 20 apart, and the ends 12 from the route, selection and rotation colours", () => {
    expect(smallest(preset, ["allianceBlue"], ["allianceRed"]).gap).toBeGreaterThanOrEqual(20);
    expect(smallest(preset, ["pathStart"], ["pathEnd"]).gap).toBeGreaterThanOrEqual(20);
    const ends = smallest(preset, ["pathStart", "pathEnd"], ["trajectory", "selection", "rotation"]);
    expect(ends.gap, ends.pair).toBeGreaterThanOrEqual(12);
  });

  it("does better than the default colours at what it is for", () => {
    const own = smallest(preset, MEANING_NAMES, MEANING_NAMES).gap;
    const defaults = smallest({ ...PRESETS[0], vision: preset.vision }, MEANING_NAMES, MEANING_NAMES).gap;
    expect(own).toBeGreaterThan(defaults);
  });
});

describe("High contrast", () => {
  const high = PRESETS.find((preset) => preset.id === "highContrast")!;
  const base = PRESETS[0];

  it("keeps the meaning colours 15 CIEDE2000 apart", () => {
    const { gap, pair } = smallest(high, MEANING_NAMES, MEANING_NAMES);
    expect(gap, pair).toBeGreaterThanOrEqual(15);
  });

  it("raises the contrast of text, secondary text and borders over the default", () => {
    for (const name of ["text", "mutedText", "line"] as const) {
      expect(contrast(high.colors[name], "#161616"), name).toBeGreaterThan(contrast(base.colors[name], "#161616"));
    }
  });
});
