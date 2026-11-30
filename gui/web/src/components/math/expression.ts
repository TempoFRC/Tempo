import { displayPrecision, formatNumber } from "../../units/measurements";

export type MathTag = "mi" | "mn" | "mo" | "mtext" | "mrow" | "mfrac" | "msub" | "msup";
export interface MathExpression {
  tag: MathTag;
  children: (MathExpression | string)[];
  measurement?: { value: number | string; unit: string };
  unitSubscript?: { variable: string; unit: string };
}
export interface EquationStep {
  label: string;
  left: MathExpression;
  right: MathExpression[];
  description?: string;
}

const node = (tag: MathTag, ...children: (MathExpression | string)[]): MathExpression => ({ tag, children });
export const row = (...children: MathExpression[]) => node("mrow", ...children);
export const text = (value: string) => node("mtext", value);
export const op = (value: string) => node("mo", value);
export const sub = (base: MathExpression, index: MathExpression) => node("msub", base, index);
export const power = (base: MathExpression, exponent: MathExpression) => node("msup", base, exponent);
export const symbol = (value: string, index?: string) => index ? sub(node("mi", value), text(index)) : node("mi", value);
export const fraction = (numerator: MathExpression, denominator: MathExpression) => node("mfrac", numerator, denominator);
export const parentheses = (value: MathExpression) => row(op("("), value, op(")"));

export function number(value: number | string, precision = 3): MathExpression {
  const formatted = Number.isFinite(Number(value)) ? formatNumber(Number(value), precision) : String(value);
  const scientific = formatted.match(/^([+-]?[\d.]+)e([+-]?\d+)$/i);
  return scientific ? row(number(scientific[1]), op("×"), power(number(10), number(String(Number(scientific[2])))))
    : node("mn", formatted.replace(/^-/, "−"));
}

const join = (operator: string, values: MathExpression[]) => row(...values.flatMap((value, index) => index ? [op(operator), value] : [value]));
export const sum = (...values: MathExpression[]) => join("+", values);
export const product = (...values: MathExpression[]) => join("×", values);
export const difference = (left: MathExpression, right: MathExpression) => row(left, op("−"), right);
export const call = (name: string, ...args: MathExpression[]) => row(text(name), parentheses(join(",", args)));

export function unit(value: string): MathExpression {
  const [numerator, denominator] = value.split("/");
  const part = (source: string) => row(...source.split("·").flatMap((factor, index) => {
    const match = factor.match(/^(.*?)([²³])$/);
    const term = match ? power(text(match[1]), number(match[2] === "²" ? 2 : 3)) : text(factor);
    return index ? [op("·"), term] : [term];
  }));
  return denominator ? fraction(part(numerator), part(denominator)) : part(numerator);
}
export const quantity = (value: number | string, units: string): MathExpression => ({
  ...row(number(value, displayPrecision(units)), text("\u00a0"), unit(units)), measurement: { value, unit: units },
});

export function expressionText(expression: MathExpression): string {
  const parts = expression.children.map((child) => typeof child === "string" ? child : expressionText(child));
  if (expression.tag === "mfrac") return `(${parts[0]}) / (${parts[1]})`;
  if (expression.tag === "msub") return `${parts[0]}_${parts[1]}`;
  if (expression.tag === "msup") return `${parts[0]}^${parts[1]}`;
  return parts.join("");
}

export function equationText(step: EquationStep): string {
  const equation = `${step.label}: ${expressionText(step.left)} = ${step.right.map(expressionText).join(" = ")}`;
  return step.description ? `${equation}. ${step.description}` : equation;
}
