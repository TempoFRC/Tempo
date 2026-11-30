import { cleanup, render, screen } from "@testing-library/react";
import { afterEach, describe, expect, it } from "vitest";
import { Equation } from "./Equation";
import { fraction, number, power, product, quantity, symbol, text, type EquationStep } from "./expression";

const step: EquationStep = {
  label: "Drive acceleration",
  left: symbol("a", "drive"),
  right: [
    fraction(product(symbol("τ", "wheel"), number(4)), product(symbol("m"), symbol("r"))),
    fraction(product(quantity(2.8, "N·m"), number(4)), product(quantity(50, "kg"), quantity(0.05, "m"))),
    quantity(4.48, "m/s²"),
  ],
};

afterEach(cleanup);

describe("Equation", () => {
  it("renders structured fractions, Greek symbols, subscripts, and powers in the MathML namespace", () => {
    const { container } = render(<Equation step={step} />);
    const math = container.querySelector("math")!;
    expect(math.localName).toBe("math");
    for (const element of [math, ...math.querySelectorAll("*")]) {
      expect(element.namespaceURI).toBe("http://www.w3.org/1998/Math/MathML");
    }
    expect(math.querySelectorAll("mfrac")).toHaveLength(3);
    expect(math.querySelector("msub mi")).toHaveTextContent("a");
    expect(math.querySelector("msub mtext")).toHaveTextContent("drive");
    expect(math.querySelector("msup mtext")).toHaveTextContent("s");
    expect(math.querySelector("msup mn")).toHaveTextContent("2");
    expect(math).toHaveTextContent("τ");
    expect(math).toHaveTextContent("N·m");
    expect(math.getAttribute("display")).toBe("block");
    expect(math.getAttribute("role")).toBe("math");
  });

  it("aligns the formula, substitution, and result at their equals signs", () => {
    const { container } = render(<Equation step={step} />);
    const table = container.querySelector("mtable")!;
    expect(table.getAttribute("columnalign")).toBe("right center left");
    expect(table.children).toHaveLength(3);
    for (const [index, row] of [...table.children].entries()) {
      expect(row.children).toHaveLength(3);
      expect(row.children[0].textContent).toBe(index === 0 ? "adrive" : "");
      expect(row.children[1]).toHaveTextContent("=");
      expect(row.children[2].textContent).not.toBe("");
    }
    expect(screen.getByText(step.label)).toHaveClass("equation__label");
  });

  it("gives the equation a text alternative containing its label and all equal values", () => {
    const { container } = render(<Equation step={{ label: "Squared radius", left: power(symbol("r"), number(2)),
      right: [power(quantity(0.5, "m"), number(2)), quantity(0.25, "m²")] }} />);
    expect(container.querySelector("math")?.getAttribute("aria-label"))
      .toBe("Squared radius: r^2 = 0.5\u00a0m^2 = 0.25\u00a0m^2");
  });

  it("shows supporting descriptions and includes them in the equation's text alternative", () => {
    const description = "Drive acceleration equals wheel torque times four, divided by mass times radius: 4.48 meters per second squared.";
    const { container } = render(<Equation step={{ ...step, description }} />);
    const explanation = screen.getByText(description);
    const math = container.querySelector("math")!;
    expect(explanation).toHaveClass("equation__description");
    expect(math.getAttribute("aria-label")).toContain("Drive acceleration: a_drive =");
    expect(math.getAttribute("aria-label")).toContain(description);
  });

  it("escapes text from calculation inputs without interpreting markup", () => {
    const input = '<img src="x" onerror="alert(1)">';
    const { container } = render(<Equation step={{ label: input, left: symbol("x"), right: [text(input)] }} />);
    expect(container.querySelector("img")).toBeNull();
    expect(container.querySelector("math mtext")?.textContent).toBe(input);
    expect(container.querySelector("math")?.getAttribute("aria-label")).toBe(`${input}: x = ${input}`);
  });
});
