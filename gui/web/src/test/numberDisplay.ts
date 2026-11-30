import { expect } from "vitest";

/** Independent display limits catch raw floats even when the formatter changes. */
export function precisionForUnit(unit: string): number {
  if (/[·*]/.test(unit) || /^rad/.test(unit)) return 3;
  if (/^(deg|°)/.test(unit)) return 1;
  if (/^(in|ft|kg|lb)$/.test(unit) || /^(ft|m|in)\/s/.test(unit)) return 2;
  return 3;
}

export function assertShortNumbers(text: string, unit = "", context = text, places?: number): void {
  for (const match of text.matchAll(/[+-]?(?:\d+\.?\d*|\.\d+)(?:e[+-]?\d+)?/gi)) {
    const suffix = text.slice(match.index! + match[0].length).match(/^\s*((?:kg|lb)·(?:m|ft|in)²|(?:m|ft|in|rad|deg|°)(?:\/s²?)?|kg|lb)(?=$|[\s,.;)])/);
    const displayedUnit = unit || suffix?.[1] || "";
    const [mantissa, exponent = "0"] = match[0].toLowerCase().split("e");
    const decimals = Math.max(0, (mantissa.split(".")[1]?.length ?? 0) - Number(exponent));
    const significant = mantissa.replace(/[^0-9]/g, "").replace(/^0+|0+$/g, "").length;
    if (decimals > Math.max(precisionForUnit(displayedUnit), places ?? 0) || significant > 6)
      throw new Error(`${context}: ${match[0]} exceeds ${displayedUnit || "scalar"} display precision`);
  }
}

export function assertRoundTarget(text: string, unit: string): void {
  assertShortNumbers(text, unit);
  for (const token of text.match(/[+-]?(?:\d+\.?\d*|\.\d+)(?:e[+-]?\d+)?/gi) ?? []) {
    expect(token).not.toMatch(/e/i);
    expect(token.replace(/\D/g, "").replace(/^0+/, "").length).toBeLessThanOrEqual(4);
    expect(token.split(".")[1]?.length ?? 0).toBeLessThanOrEqual(2);
  }
}
