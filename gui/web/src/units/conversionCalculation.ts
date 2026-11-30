import { displayPrecision, formatNumber, METERS_PER_INCH, normalizeUnit, parseLengthInput, parseMass, type LengthUnit } from "./measurements";
import { fraction, product, quantity, symbol, type EquationStep } from "../components/math/expression";

interface Conversion {
  input: string;
  unit: string;
  scale: number;
  result: number;
  resultUnit: string;
}

function lengthDetails(value: string, activeUnit: LengthUnit): Conversion | null {
  const meters = parseLengthInput(value, activeUnit);
  if (meters == null) return null;
  const match = value.trim().match(/^([+-]?(?:\d+\.?\d*|\.\d+)(?:e[+-]?\d+)?)\s*(m|in|ft|cm|mm|"|″)?$/i);
  if (!match) return null;
  const unit = (match[2] || activeUnit).toLowerCase();
  const normalized = unit === '"' || unit === "″" ? "in" : unit;
  const scale = normalized === "in" ? METERS_PER_INCH : normalized === "ft" ? 0.3048
    : normalized === "cm" ? 0.01 : normalized === "mm" ? 0.001 : 1;
  return { input: match[1], unit: normalized, scale, result: meters, resultUnit: "m" };
}

function massDetails(value: string): Conversion | null {
  const match = value.trim().match(/^([+-]?(?:\d+\.?\d*|\.\d+)(?:e[+-]?\d+)?)\s*(kg|kgs|kilograms?|g|grams?|lb|lbs|pounds?|oz|ounces?)?$/i);
  if (!match || !Number.isFinite(Number(match[1]))) return null;
  const unit = normalizeUnit(match[2] ?? "kg");
  const scale = /^(lb|lbs|pounds?)$/.test(unit) ? 0.45359237 : /^(oz|ounces?)$/.test(unit) ? 0.45359237 / 16
    : /^(g|grams?)$/.test(unit) ? 0.001 : 1;
  const kg = parseMass(value);
  if (!Number.isFinite(Number(match[1]) * scale)) return null;
  return { input: match[1], unit, scale, result: kg, resultUnit: "kg" };
}

function conversionText(conversion: Conversion | null): string | null {
  if (!conversion) return null;
  const { input, unit, scale, result, resultUnit } = conversion;
  return `${formatNumber(Number(input), displayPrecision(unit))} ${unit} × ${formatNumber(scale)} ${resultUnit}/${unit} = ${formatNumber(result, displayPrecision(resultUnit))} ${resultUnit}`;
}

function conversionStep(conversion: Conversion | null, label: string, variable: string): EquationStep | null {
  if (!conversion) return null;
  const { input, unit, scale, result, resultUnit } = conversion;
  const wholeUnit = scale < 10 ** -displayPrecision(resultUnit);
  return {
    label,
    left: { ...symbol(variable, resultUnit), unitSubscript: { variable, unit: resultUnit } },
    right: [
      product(quantity(input, unit), fraction(quantity(wholeUnit ? 1 : scale, resultUnit), quantity(wholeUnit ? 1 / scale : 1, unit))),
      quantity(result, resultUnit),
    ],
  };
}

export function lengthConversion(value: string, activeUnit: LengthUnit = "m"): string | null {
  return conversionText(lengthDetails(value, activeUnit));
}

export function massConversion(value: string): string | null {
  return conversionText(massDetails(value));
}

export function lengthConversionStep(value: string, activeUnit: LengthUnit = "m"): EquationStep | null {
  return conversionStep(lengthDetails(value, activeUnit), "Length conversion", "l");
}

export function massConversionStep(value: string): EquationStep | null {
  return conversionStep(massDetails(value), "Mass conversion", "m");
}
