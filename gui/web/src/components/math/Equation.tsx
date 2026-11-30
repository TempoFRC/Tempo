import { createElement, type ReactElement } from "react";
import { equationText, type EquationStep, type MathExpression } from "./expression";
import "./equation.css";

function renderExpression(expression: MathExpression, key?: number): ReactElement {
  return createElement(expression.tag, { key }, ...expression.children.map((child, index) =>
    typeof child === "string" ? child : renderExpression(child, index)));
}

export function Equation({ step }: { step: EquationStep }) {
  return <div className="equation">
    <div className="equation__label">{step.label}</div>
    <div className="equation__scroll">
      {createElement("math", { display: "block", role: "math", "aria-label": equationText(step), className: "equation__math" },
        createElement("mtable", { columnalign: "right center left", columnspacing: "0.35em", rowspacing: "0.5em" },
          ...step.right.map((expression, index) => createElement("mtr", { key: index },
            createElement("mtd", null, index === 0 ? renderExpression(step.left) : null),
            createElement("mtd", null, createElement("mo", null, "=")),
            createElement("mtd", null, renderExpression(expression))))))}
    </div>
    {step.description && <div className="equation__description">{step.description}</div>}
  </div>;
}
