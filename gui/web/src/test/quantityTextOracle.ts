import { precisionForUnit } from "./numberDisplay";
import { INERTIA_FACTORS } from "./quantityDrafts";
import type { QuantityText, UnitPreferences } from "../units/measurements";

function roundedDecimal(value: number, places: number): number {
  const [coefficient, exponent = "0"] = Math.abs(value).toPrecision(15).split("e");
  const digits = BigInt(coefficient.replace(".", ""));
  const shift = (coefficient.split(".")[1]?.length ?? 0) - Number(exponent) - places;
  const divisor = 10n ** BigInt(Math.max(0, shift));
  const rounded = shift > 0 ? (digits + divisor / 2n) / divisor : digits * 10n ** BigInt(-shift);
  return Math.sign(value) * Number(rounded) / 10 ** places;
}

/** Builds expected text from authored fragments without interpreting literal prose. */
export function expectedQuantityText(text: QuantityText, preferences: UnitPreferences): string {
  if (typeof text === "string") return text;
  const atoms: Record<string, [string, number]> = {
    m: [preferences.units, preferences.units === "in" ? 1 / 0.0254 : 1],
    in: [preferences.units, preferences.units === "in" ? 1 : 0.0254],
    cm: [preferences.units, preferences.units === "in" ? 0.01 / 0.0254 : 0.01],
    mm: [preferences.units, preferences.units === "in" ? 0.001 / 0.0254 : 0.001],
    ft: [preferences.units, preferences.units === "in" ? 12 : 0.3048],
    deg: [preferences.angularUnit === "rad" ? "rad" : "°", preferences.angularUnit === "rad" ? Math.PI / 180 : 1],
    rad: [preferences.angularUnit === "rad" ? "rad" : "°", preferences.angularUnit === "rad" ? 1 : 180 / Math.PI],
    kg: [preferences.massUnit ?? "kg", preferences.massUnit === "lb" ? 1 / 0.45359237 : 1],
    lb: [preferences.massUnit ?? "kg", preferences.massUnit === "lb" ? 1 : 0.45359237],
  };
  return text.map((part) => {
    if (typeof part === "string") return part;
    const rates: Record<string, number> = { "m/s": 1, "in/s": 0.0254, "ft/s": 0.3048, "cm/s": 0.01, "mm/s": 0.001,
      "m/s²": 1, "in/s²": 0.0254, "ft/s²": 0.3048, "cm/s²": 0.01, "mm/s²": 0.001 };
    let factor = 1;
    let unit = part.unit.split("/").map((group, denominator) => group.split(/[·*]/).map((atom) => {
      const power = atom.endsWith("²") ? 2 : atom.endsWith("³") ? 3 : 1;
      const base = power === 1 ? atom : atom.slice(0, -1);
      const target = atoms[base] ?? [base, 1];
      factor *= Number(target[1]) ** (power * (denominator ? -1 : 1));
      return target[0] + (power === 2 ? "²" : power === 3 ? "³" : "");
    }).join("·")).join("/");
    if (rates[part.unit]) {
      const selected = part.unit.endsWith("²") ? preferences.accelerationUnit : preferences.speedUnit;
      const length = selected ? selected.split("/")[0] : preferences.units === "in" ? "ft" : "m";
      factor = rates[part.unit] / (length === "ft" ? 0.3048 : 1);
      unit = `${length}/${part.unit.split("/")[1]}`;
    }
    if (part.unit === "kg·m²" && preferences.inertiaUnit) {
      unit = preferences.inertiaUnit;
      factor = 1 / INERTIA_FACTORS[preferences.inertiaUnit];
    }
    const converted = part.value * factor;
    const precision = part.places ?? Math.min(part.precision ?? precisionForUnit(unit), precisionForUnit(unit));
    const number = String(Number(roundedDecimal(converted, precision).toPrecision(Math.min(part.significant ?? 6, 6))));
    return part.suffix === false ? number : number + (unit === "°" ? "" : " ") + unit;
  }).join("");
}
