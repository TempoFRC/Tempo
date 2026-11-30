import { quantity, symbol, type EquationStep, type MathExpression } from "../components/math/expression";
import { formatQuantityText, measurementUnit, type UnitPreferences } from "./measurements";

export function equationInUnits(step: EquationStep, preferences: UnitPreferences): EquationStep {
  const convert = (expression: MathExpression): MathExpression => {
    if (expression.unitSubscript) {
      const { variable, unit } = expression.unitSubscript;
      return symbol(variable, measurementUnit(unit, preferences).unit);
    }
    if (expression.measurement) {
      const { value, unit } = expression.measurement;
      const target = measurementUnit(unit, preferences);
      if (target.scale === 1 && target.unit === unit) return expression;
      if (Number.isFinite(Number(value))) return quantity(Number(value) * target.scale, target.unit);
    }
    return { ...expression, children: expression.children.map((child) => typeof child === "string" ? child : convert(child)) };
  };
  return { ...step, left: convert(step.left), right: step.right.map(convert),
    description: step.description && formatQuantityText(step.description, preferences) };
}
