import { describe, expect, it } from "vitest";
import { lengthConversion, lengthConversionStep, massConversion, massConversionStep } from "./conversionCalculation";
import { parseLengthInput, parseMass } from "./measurements";
import { expressionText } from "../components/math/expression";

describe("conversion calculations", () => {
  it.each([
    ["26 in", 0.66], ['26"', 0.66], ["26″", 0.66], ["3 ft", 0.914], ["40 cm", 0.4], ["500 mm", 0.5],
    ["1.5875 m", 1.588], ["-1.5875 m", -1.588], ["62.5 in", 1.588], ["-2 IN", -0.051], ["0 in", 0], [".5", 0.5], ["+26 in", 0.66],
  ] as const)("uses the parsed length for %s", (value, displayed) => {
    const result = lengthConversion(value)!;
    expect(Number(result.split(" = ")[1].split(" ")[0])).toBe(displayed);
    const step = lengthConversionStep(value)!;
    expect(Number(expressionText(step.right.at(-1)!).split(/\s+/)[0].replace("−", "-"))).toBe(displayed);
    expect(step.right.at(-1)!.measurement?.value).toBe(parseLengthInput(value, "m"));
  });
  it("includes the scale and honors a bare length's active unit", () => {
    expect(lengthConversion("26 in")).toBe("26 in × 0.025 m/in = 0.66 m");
    expect(lengthConversion("26", "in")).toBe(lengthConversion("26 in"));
    expect(lengthConversionStep("26", "in")).toEqual(lengthConversionStep("26 in"));
  });
  it.each([
    ["135 lbs", 61.23], ["135 pounds", 61.23], ["54 kg", 54], ["54 kgs", 54], ["54 kilograms", 54], ["54000 g", 54], ["54000 grams", 54],
    ["1904 oz", 53.98], ["1904 ounces", 53.98], ["54", 54], ["5.4e1 KG", 54], ["0 kg", 0], ["1.235 kg", 1.24], ["-1.235 kg", -1.24],
  ] as const)("uses the parsed mass for %s", (value, displayed) => {
    const result = massConversion(value)!;
    expect(Number(result.split(" = ")[1].split(" ")[0])).toBe(displayed);
    const step = massConversionStep(value)!;
    expect(Number(expressionText(step.right.at(-1)!).split(/\s+/)[0].replace("−", "-"))).toBe(displayed);
    expect(step.right.at(-1)!.measurement?.value).toBe(parseMass(value));
  });
  it("shows the pound conversion factor", () => {
    expect(massConversion("135 lbs")).toBe("135 lb × 0.454 kg/lb = 61.23 kg");
  });
  it("represents the length conversion factor as a unit fraction", () => {
    const step = lengthConversionStep('26"')!;
    expect(step.label).toBe("Length conversion");
    expect(expressionText(step.left)).toBe("l_m");
    const factor = step.right[0].children[2];
    expect(factor).toMatchObject({ tag: "mfrac" });
    expect(expressionText(step.right[0])).toBe("26\u00a0in×(0.025\u00a0m) / (1\u00a0in)");
    expect(expressionText(step.right[1])).toBe("0.66\u00a0m");
  });
  it("retains exact measurements behind rounded mass factors and results", () => {
    const pounds = massConversionStep("135 lbs")!;
    expect(expressionText(pounds.left)).toBe("m_kg");
    expect(expressionText(pounds.right[0])).toBe("135\u00a0lb×(0.45\u00a0kg) / (1\u00a0lb)");
    expect(expressionText(pounds.right[1])).toBe("61.23\u00a0kg");
    expect(pounds.right[1].measurement?.value).toBe(parseMass("135 lbs"));
    const ounces = massConversionStep("1904 oz")!;
    expect(expressionText(ounces.right[0])).toBe("1904\u00a0oz×(0.03\u00a0kg) / (1\u00a0oz)");
    expect(expressionText(ounces.right[1])).toBe("53.98\u00a0kg");
  });
  it("normalizes a short scientific mass input", () => {
    const step = massConversionStep("5.4e1 KG")!;
    expect(expressionText(step.right[0])).toBe("54\u00a0kg×(1\u00a0kg) / (1\u00a0kg)");
    expect(expressionText(step.right[1])).toBe("54\u00a0kg");
  });
  it.each(["", "invalid", "2 bananas", "Infinity", "NaN", "1e309 kg"])("has no calculation for invalid input %s", (value) => {
    expect(lengthConversion(value)).toBeNull();
    expect(massConversion(value)).toBeNull();
    expect(lengthConversionStep(value)).toBeNull();
    expect(massConversionStep(value)).toBeNull();
  });
});
