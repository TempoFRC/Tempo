// small text that carries a reading, not a disabled state, meets WCAG AA
// (4.5:1) on the chrome it sits on, in every preset's colours.
import { describe, expect, it } from "vitest";
import { readFileSync } from "node:fs";
import { resolve } from "node:path";
import { PRESETS } from "../features/colors/palette";
import { resolveTheme } from "../features/colors/theme";
import { applyThemeCss } from "../features/colors/css";
import { contrast } from "../features/colors/vision";

const read = (path: string) => readFileSync(resolve(__dirname, path), "utf8");
const tokens = read("./tokens.css");

/** the colour a rule's `color` resolves to through tokens.css and a theme's written tokens. */
function colorOf(css: string, selector: string, written: CSSStyleDeclaration): string {
  const rule = new RegExp(`${selector.replace(/[.*+?^${}()|[\]\\]/g, "\\$&")}\\s*\\{([^}]*)\\}`).exec(css)?.[1] ?? "";
  let value = /(?:^|;)\s*color:\s*([^;]+)/.exec(rule)?.[1]?.trim() ?? "";
  for (let depth = 0; value.startsWith("var(") && depth < 8; depth++) {
    const name = value.slice(4, -1).trim();
    value = written.getPropertyValue(name) || (new RegExp(`${name}:\\s*([^;]+);`).exec(tokens)?.[1]?.trim() ?? "");
  }
  return value;
}

const READINGS = [
  { name: "the playback clock", css: read("../features/paths/timeline.css"), selector: ".path-timeline__clock" },
  { name: "the Library tab counts", css: read("../features/bindings/bindingLibrary.css"), selector: ".binding-library__tab-count" },
  { name: "the found entries' sources", css: read("../features/bindings/bindingLibrary.css"), selector: ".binding-found__source" },
  { name: "the details panel's read-only values", css: read("../features/bindings/bindingLibrary.css"), selector: ".binding-detail__text" },
];

describe.each(PRESETS.map((preset) => [preset.label, preset] as const))("%s", (_label, preset) => {
  it.each(READINGS)("$name reads at 4.5:1 on the panel", ({ css, selector }) => {
    const written = document.createElement("div").style;
    applyThemeCss(resolveTheme(preset.colors), written);
    const color = colorOf(css, selector, written);
    expect(color).toMatch(/^#[0-9a-f]{6}$/i);
    expect(contrast(color, "#161616")).toBeGreaterThanOrEqual(4.5);
  });
});
