import { evalNumeric } from "./evalNumeric";

test("plain numbers parse", () => {
  expect(evalNumeric("4.5")).toBe(4.5);
  expect(evalNumeric(" 26 ")).toBe(26);
  expect(evalNumeric("-1.25")).toBe(-1.25);
  expect(evalNumeric(".5")).toBe(0.5);
  expect(evalNumeric("1e3")).toBe(1000);
});

test("arithmetic works, with precedence and parentheses", () => {
  expect(evalNumeric("2*3")).toBe(6);
  expect(evalNumeric("26/2")).toBe(13);
  expect(evalNumeric("1.5+0.25")).toBe(1.75);
  expect(evalNumeric("2+3*4")).toBe(14);
  expect(evalNumeric("(2+3)*4")).toBe(20);
  expect(evalNumeric("-(2+3)")).toBe(-5);
});

test("junk, partial expressions, and division by zero return null", () => {
  for (const bad of ["", "  ", "abc", "2+", "*3", "(2+3", "2)", "4/0", "2 3", "1,5", "0x10"]) {
    expect(evalNumeric(bad)).toBeNull();
  }
});

test("code-shaped input is rejected rather than evaluated", () => {
  for (const hostile of [
    "process.exit(1)",
    "globalThis",
    "(()=>1)()",
    "1;alert(1)",
    "__proto__",
    "constructor",
  ]) {
    expect(evalNumeric(hostile)).toBeNull();
  }
});

test("non-finite results are rejected", () => {
  expect(evalNumeric("1e400")).toBeNull();
});

test.each([
  ["1.", 1], ["100.", 100], ["100. + .5", 100.5],
  ["+3", 3],
  ["--2", 2],
  ["-+-2", 2],
  ["1\t+\t2", 3],
  ["1e3*2", 2000],
  ["2.5e-1+1", 1.25],
  [".5+.5", 1],
  ["((((1))))", 1],
  ["-(-(2+3))", 5],
  ["8/2/2", 2],
  ["2-3-4", -5],
])("grammar corner %s evaluates to %s", (input, expected) => {
  expect(evalNumeric(input)).toBe(expected);
});

test.each(["2(3)", "3 -", "(2)(3)", "1e",  "+", "()", "2**3", "1 2 3"])("%s is not an expression", (input) => {
  expect(evalNumeric(input)).toBeNull();
});
