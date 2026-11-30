// pairs of a theme's colours that look too much alike: the check a custom
// theme shows while it is edited, with the limits the presets keep.
import { COLOR_SPECS, MEANING_NAMES, STEP_NAMES, type ColorName, type ThemeColors } from "./palette";
import { difference, type Vision } from "./vision";

/** the least CIEDE2000 between two meaning colours, and between a meaning colour and a step colour. */
export const MEANING_GAP = 12;
/** the least CIEDE2000 between two step colours, or a step colour and the neutral. */
export const STEP_GAP = 15;

export interface Likeness { a: ColorName; b: ColorName; vision: Vision; gap: number; least: number }

const STEPS_AND_NEUTRAL: readonly ColorName[] = [...STEP_NAMES, "stepNeutral"];

/**
 * every pair that falls under its limit for any of `visions`, the closest
 * vision's reading for each pair, most alike first.
 */
export function likenesses(colors: ThemeColors, visions: readonly Vision[]): Likeness[] {
  const found = new Map<string, Likeness>();
  const check = (a: ColorName, b: ColorName, least: number) => {
    for (const vision of visions) {
      const gap = difference(colors[a], colors[b], vision);
      const key = `${a} ${b}`;
      if (gap < least && gap < (found.get(key)?.gap ?? Infinity)) found.set(key, { a, b, vision, gap, least });
    }
  };
  MEANING_NAMES.forEach((a, i) => MEANING_NAMES.slice(i + 1).forEach((b) => check(a, b, MEANING_GAP)));
  for (const a of MEANING_NAMES) for (const b of STEPS_AND_NEUTRAL) check(a, b, MEANING_GAP);
  STEPS_AND_NEUTRAL.forEach((a, i) => STEPS_AND_NEUTRAL.slice(i + 1).forEach((b) => check(a, b, STEP_GAP)));
  return [...found.values()].sort((x, y) => x.gap - y.gap);
}

const LABEL = new Map(COLOR_SPECS.map((spec) => [spec.name, spec.label]));
const VISION_WORDS: Record<Vision, string> = {
  normal: "in normal vision", protanopia: "with protanopia", deuteranopia: "with deuteranopia", tritanopia: "with tritanopia",
};

/** a likeness as a sentence, such as "Planned route and Commands look alike with deuteranopia." */
export function likenessText(likeness: Likeness): string {
  return `${LABEL.get(likeness.a)} and ${LABEL.get(likeness.b)} look alike ${VISION_WORDS[likeness.vision]}.`;
}
