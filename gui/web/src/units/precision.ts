/** Authored SI quantities use millimeters and ten-thousandths of a radian. */
export function quantityPrecision(unit: string): number {
  return /^rad(?:\/|$)/.test(unit) || unit === "" || unit === "ratio" ? 4 : 3;
}

/** Decimal midpoint ties round away from zero, including negative field coordinates. */
export function quantize(value: number, places = 3): number {
  if (!Number.isFinite(value)) return value;
  if (value === Number(value.toFixed(places))) return value === 0 ? 0 : value;
  const scale = 10 ** places;
  const magnitude = Math.abs(value) * scale;
  if (!Number.isSafeInteger(Math.trunc(magnitude))) return value;
  const rounded = Math.sign(value) * Math.round(magnitude + Number.EPSILON * magnitude) / scale;
  return rounded === 0 ? 0 : rounded;
}

/** Source literals have bounded decimal places, no padding, and no negative zero. */
export function decimalLiteral(value: number, places = 4): string {
  const rounded = quantize(value, places);
  return String(rounded);
}

/** Exact conversion factors use double-valued ratios instead of long decimal literals. */
export function decimalRatios(expression: string): string {
  return expression.replace(/(?<![\w.$])(?:\d+\.?\d*|\.\d+)(?:e[+-]?\d+)?/gi, (literal) => {
    const [coefficient, exponent = "0"] = literal.toLowerCase().split("e");
    const places = (coefficient.split(".")[1]?.length ?? 0) - Number(exponent);
    if (places <= 4) return literal;
    const numerator = coefficient.replace(".", "").replace(/^0+(?=\d)/, "");
    return `(${numerator}d / 1${"0".repeat(places)}d)`;
  });
}
