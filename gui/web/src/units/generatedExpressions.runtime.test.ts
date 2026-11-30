import { expect, test } from "vitest";
import { join } from "node:path";
import { bindRobotConstant, robotConstantExpression } from "../features/robot/constantBindings";
import { DEFAULT_ROBOT } from "../features/robot/robotStore";
import { robotConfigCode } from "../features/robot/code/robotCodegen";
import { CPP_COMPILER, JAVAC, PYTHON, runAll } from "../test/stubToolchains";

const inputs = [-0, -0.000001, 0.000001, 0.1015, -0.1015, 1.00005, 1.00105, 1.23456789,
  ...Array.from({ length: 128 }, (_, i) => (i - 64) / 1000 + 0.0005)];
const cases = inputs.flatMap((input, i) => [
  { declaration: `static final double d${i} = ${Object.is(input, -0) ? "-0.0" : input};`, expression: `Numbers.d${i}`, value: input },
  { declaration: `static final float f${i} = ${Object.is(input, -0) ? "-0.0" : input}f;`, expression: `Numbers.f${i}`, value: Math.fround(input) },
]);
cases.push(
  { declaration: "static final int inches = 17;", expression: "(Numbers.inches / 2)", value: 8 },
  { declaration: "static final double pounds = 125;", expression: "(Numbers.pounds * 0.45359237)", value: 125 * 0.45359237 },
  { declaration: "static final float inchesFloat = 10.1f;", expression: "(Numbers.inchesFloat * 0.0254)", value: Math.fround(10.1) * 0.0254 },
  { declaration: "static final int millimeters = 101;", expression: "(Numbers.millimeters / 1000.0)", value: 0.101 },
);

test.each(["java", "python", "cpp"] as const)("generated %s expressions execute with the stored double value", (language) => {
  expect({ java: JAVAC, python: PYTHON, cpp: CPP_COMPILER }[language], `${language} compiler is required`).not.toBeNull();
  const assertions = cases.flatMap((entry) => [
    { ...entry, key: "module.FL.x" },
    ...(entry.value >= 0.001 ? [{ ...entry, key: "gearing" }] : []),
  ]).map(({ expression, value, key }, index) => {
    const config = bindRobotConstant(structuredClone(DEFAULT_ROBOT), key, { expression, value });
    const stored = Number.parseFloat(config.modules[0][key === "gearing" ? "gearing" : "x"]);
    const generated = robotConstantExpression(config, key, language, String(stored));
    expect(robotConfigCode(config, language)).toContain(generated);
    if (language === "java") return `check(${generated}, ${stored}, ${index});`;
    if (language === "cpp") return `check(${generated}, ${stored}, ${index});`;
    return `assert struct.pack('!d', ${generated}) == struct.pack('!d', ${stored}), ${index}`;
  }).join("\n");
  const java = `class Numbers { ${cases.map(({ declaration }) => declaration).join("\n")} }
public class Precision {
  static void check(double actual, double expected, int index) {
    if (Double.doubleToRawLongBits(actual) != Double.doubleToRawLongBits(expected))
      throw new AssertionError(index + ": " + actual + " != " + expected);
  }
  public static void main(String[] args) { ${assertions} }
}`;
  const cpp = `#include <bit>
#include <cstdint>
#include <stdexcept>
#include <string>
void check(double actual, double expected, int index) {
  if (std::bit_cast<uint64_t>(actual) != std::bit_cast<uint64_t>(expected))
    throw std::runtime_error(std::to_string(index));
}
int main() { ${assertions} }`;
  const files: Record<string, string> = language === "java" ? { "Precision.java": java }
    : language === "cpp" ? { "precision.cpp": cpp } : { "precision.py": `import struct\n${assertions}\n` };
  expect(runAll(files, (dir) => language === "java"
    ? [[JAVAC!, ["Precision.java"]], ["java", ["-cp", dir, "Precision"]]]
    : language === "cpp" ? [[CPP_COMPILER!, ["-std=c++20", "precision.cpp", "-o", "precision"]], [join(dir, "precision"), []]]
      : [[PYTHON!, ["precision.py"]]])).toBe("");
}, 30000);
