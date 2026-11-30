import { describe, expect, it } from "vitest";
import { equationText, expressionText, fraction, number, product, quantity, symbol, unit } from "./expression";

describe("math expressions", () => {
  it("keeps subscripts, fractions and units in the text alternative", () => {
    const step = {
      label: "Motor acceleration",
      left: symbol("a", "motor"),
      right: [fraction(symbol("F"), symbol("m")), quantity(8.25, "m/s²")],
      description: "F is net drive force; m is robot mass.",
    };
    expect(equationText(step)).toBe("Motor acceleration: a_motor = (F) / (m) = 8.25\u00a0(m) / (s^2). F is net drive force; m is robot mass.");
  });

  it("represents scientific notation as a power of ten", () => {
    const result = number("1.25e21");
    expect(expressionText(result)).toBe("1.25×10^21");
    expect(result.children[2]).toMatchObject({ tag: "msup" });
    expect(expressionText(number("1.25e-8"))).toBe("0");
  });

  it("rounds numeric strings while preserving the canonical operand", () => {
    const value = quantity("0.45359237", "kg/lb");
    expect(expressionText(value)).toContain("0.454");
    expect(value.measurement).toEqual({ value: "0.45359237", unit: "kg/lb" });
    expect(expressionText(product(number(2), number(3)))).toBe("2×3");
  });

  it("keeps compound units upright and powers structured", () => {
    const result = unit("N·m/s²");
    expect(result.tag).toBe("mfrac");
    expect(expressionText(result)).toBe("(N·m) / (s^2)");
  });
});
