import { describe, it, expect } from "vitest";
import { parseLen, parseMass, parseMassInput, fmtLen, formatLengthValue, parseLengthInput, inchesToMeters, metersToInches } from "./measurements";

describe("units", () => {
  it.each(["24 IN", '24"', "24″", "2 FT", "60.96 CM", "609.6 MM"])("shares strict length parsing for %s", (value) => {
    expect(parseLen(value)).toBeCloseTo(0.6096, 12);
    expect(parseLen(value)).toBe(parseLengthInput(value, "m"));
  });
  it.each(["26 in garbage", "length 26 in", "0x10", "1.2.3", "Infinity", "5 m/s"])("does not read %s as a length", (value) => {
    expect(parseLen(value)).toBe(0);
  });
  it("parseLen converts to metres by unit", () => {
    expect(parseLen("26 in")).toBeCloseTo(0.6604, 4);
    expect(parseLen("100 cm")).toBeCloseTo(1, 6);
    expect(parseLen("50 mm")).toBeCloseTo(0.05, 6);
    expect(parseLen("1 ft")).toBeCloseTo(0.3048, 4);
    expect(parseLen("0.6")).toBeCloseTo(0.6, 6);     // bare -> metres
    expect(parseLen("")).toBe(0);
  });
  it.each([
    ["54 kg", 54], ["48", 48], ["61.23496995 kilograms", 61.23496995],
    ["135 lb", 61.23496995], ["135 lbs", 61.23496995],
    ["135 pounds", 61.23496995], ["1 pound", 0.45359237],
    ["  135LBS  ", 61.23496995], ["+135 lb", 61.23496995],
    ["6.123496995e1 kg", 61.23496995], ["54000 g", 54],
    ["54000 grams", 54], ["2160 oz", 61.23496995], ["16 ounces", 0.45359237],
    [".5 kg", 0.5], ["0 kg", 0],
  ])("parseMass converts %s to kilograms", (text, expected) => {
    expect(parseMass(text)).toBeCloseTo(expected, 10);
  });
  it.each(["", "abc", "135 lbs extra", "mass 135 lbs", "1 2 kg", "1.2.3 kg", "135 m", "135 lbf", "NaN", "Infinity kg", "1e309 kg"])(
    "parseMass does not interpret %s as kilograms", (text) => {
      expect(parseMass(text)).toBe(0);
    },
  );
  it("fmtLen renders inches or metres", () => {
    expect(fmtLen(0.6604, "in")).toBe("26 in");
    expect(fmtLen(0.6604, "m")).toBe("0.66 m");
  });
  it("reads bare masses in the selected unit while explicit suffixes take precedence", () => {
    expect(parseMassInput("135", "lb")).toBeCloseTo(61.23496995, 12);
    expect(parseMassInput("135 kg", "lb")).toBe(135);
    expect(parseMassInput("135 lbs", "kg")).toBeCloseTo(61.23496995, 12);
    expect(parseMassInput("2160 oz", "kg")).toBeCloseTo(61.23496995, 12);
    expect(parseMassInput("61234.96995 g", "lb")).toBeCloseTo(61.23496995, 12);
    expect(parseMassInput("6.123496995e1")).toBeCloseTo(61.23496995, 12);
  });
  it("distinguishes an invalid mass draft from zero", () => {
    for (const text of ["", "-", "invalid kg", "135 lb kg", "Infinity", "1e309 kg"]) {
      expect(parseMassInput(text, "lb")).toBeNull();
    }
    expect(parseMassInput("0 kg")).toBe(0);
  });
});

describe("length editing helpers", () => {
  it("inches<->meters round-trip", () => {
    expect(inchesToMeters(62.5)).toBeCloseTo(1.5875, 6);
    expect(metersToInches(1.5875)).toBeCloseTo(62.5, 6);
    expect(metersToInches(inchesToMeters(37.3))).toBeCloseTo(37.3, 9);
  });
  it("formatLengthValue rounds by unit and trims trailing zeros", () => {
    expect(formatLengthValue(1.5875, "in")).toBe("62.5");
    expect(formatLengthValue(0.6604, "m")).toBe("0.66");
    expect(formatLengthValue(0, "in")).toBe("0");
    expect(formatLengthValue(0, "m")).toBe("0");
  });
  it("parseLengthInput: bare numbers read in the active unit", () => {
    expect(parseLengthInput("62.5", "in")).toBeCloseTo(1.5875, 6);
    expect(parseLengthInput("1.5875", "m")).toBeCloseTo(1.5875, 6);
    expect(parseLengthInput("-3", "m")).toBeCloseTo(-3, 6);
    expect(parseLengthInput(".5", "in")).toBeCloseTo(0.0127, 6);
  });
  it("parseLengthInput: explicit suffix beats the active unit", () => {
    expect(parseLengthInput("62.5 in", "m")).toBeCloseTo(1.5875, 6);
    expect(parseLengthInput('62.5"', "m")).toBeCloseTo(1.5875, 6);
    expect(parseLengthInput("1.5875 m", "in")).toBeCloseTo(1.5875, 6);
    expect(parseLengthInput("1 ft", "m")).toBeCloseTo(0.3048, 6);
    expect(parseLengthInput("40cm", "in")).toBeCloseTo(0.4, 6);
    expect(parseLengthInput("500 mm", "in")).toBeCloseTo(0.5, 6);
  });
  it("parseLengthInput: rejects non-lengths", () => {
    expect(parseLengthInput("", "m")).toBeNull();
    expect(parseLengthInput("abc", "m")).toBeNull();
    expect(parseLengthInput("1.2 kg", "m")).toBeNull();
    expect(parseLengthInput("1 2", "m")).toBeNull();
  });
});
