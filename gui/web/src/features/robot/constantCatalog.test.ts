import { describe, expect, it } from "vitest";
import { catalogRobotConstants } from "./constantCatalog";

const file = (body: string) => `package frc.robot;\npublic final class Constants {\n${body}\n}`;

describe("robot constants catalog", () => {
  it("lists public numeric constants with qualified references and private dependencies", () => {
    const result = catalogRobotConstants(file(`
      private static final double inches = 26;
      public static final double frame = Units.inchesToMeters(inches);
      public static final int count = 4;
      public static double mutable = 3;
      public final double instance = 2;
      private static final double hidden = 5;
      public double method() { final double local = 9; return local; }
    `));
    expect(result.className).toBe("Constants");
    expect(result.packageName).toBe("frc.robot");
    expect(result.constants.map((entry) => [entry.name, entry.expression, entry.value, entry.unit]))
      .toEqual([["frame", "frc.robot.Constants.frame", 0.6604, undefined], ["count", "frc.robot.Constants.count", 4, undefined]]);
  });

  it("resolves forward references and arithmetic", () => {
    const result = catalogRobotConstants(file(`
      public static final double radius = diagonal / 2;
      private static final double diagonal = Math.sqrt(width * width + length * length);
      private static final double width = 3;
      private static final double length = 4;
    `));
    expect(result.constants[0].value).toBe(2.5);
  });

  it("retains Java integer division and rejects integer overflow", () => {
    const result = catalogRobotConstants(file(`
      private static final int integer = 5;
      private static final double floating = 5;
      public static final double truncated = integer / 2;
      public static final double fractional = floating / 2;
      public static final double fractionalLiteral = 5 / 2.0;
      public static final double overflow = (2147483647 * 2) / 2;
      public static final long imprecise = 9007199254740993L;
    `));
    expect(result.constants.slice(0, 3).map((entry) => entry.value)).toEqual([2, 2.5, 2.5]);
    expect(result.constants.slice(3).every((entry) => entry.value === undefined && entry.problem)).toBe(true);
  });

  it("retains float literal precision and leaves float arithmetic unresolved", () => {
    const result = catalogRobotConstants(file(`
      private static final float large = 100000000f;
      public static final double literal = 0.1f;
      public static final double folded = (100000000f + 1f) - 100000000f;
      public static final double referenced = (large + 1) - large;
    `));
    expect(result.constants[0].value).toBe(Math.fround(0.1));
    expect(result.constants.slice(1).every((entry) => entry.value === undefined && /32-bit float/.test(entry.problem!))).toBe(true);
  });

  it("resolves nested constants through their lexical class scopes", () => {
    const result = catalogRobotConstants(file(`
      private static final double offset = 2;
      public static class Drive {
        private static final double offset = 3;
        public static final double width = offset * 2;
        public static class Module {
          public static final double radius = width / 4;
        }
      }
      public static class Intake {
        public static final double width = offset + Drive.width;
      }
      private static class Hidden {
        public static final double value = 100;
      }
    `));
    expect(result.constants.map((entry) => [entry.name, entry.value])).toEqual([["Drive.width", 6], ["Drive.Module.radius", 1.5], ["Intake.width", 8]]);
    expect(result.constants[1].expression).toBe("frc.robot.Constants.Drive.Module.radius");
  });

  it("does not substitute a resolved outer variable for an unresolved shadow", () => {
    const result = catalogRobotConstants(file(`
      private static final double value = 3;
      public static class Drive {
        private static final double value = readHardware();
        public static final double speed = value * 2;
      }
    `));
    expect(result.constants[0].value).toBeUndefined();
    expect(result.constants[0].problem).toMatch(/cannot be resolved/);
  });

  it("converts typed measures into SI values and qualified accessors", () => {
    const result = catalogRobotConstants(file(`
      public static final Mass mass = Pounds.of(120);
      public static final Distance radius = Inches.of(2);
      public static final LinearVelocity speed = FeetPerSecond.of(20);
      public static final AngularVelocity turn = DegreesPerSecond.of(180);
      public static final Current current = Amps.of(120);
      public static final double feet = speed.in(FeetPerSecond);
    `));
    expect(result.constants.map((entry) => entry.unit)).toEqual(["kg", "m", "m/s", "rad/s", "A", undefined]);
    expect(result.constants.map((entry) => entry.value)).toEqual([54.4310844, 0.0508, 6.096, Math.PI, 120, 20]);
    expect(result.constants[2].expression).toBe("frc.robot.Constants.speed.in(edu.wpi.first.units.Units.MetersPerSecond)");
  });

  it("preserves the 2027 WPILib units namespace", () => {
    const result = catalogRobotConstants(`package frc.robot;\nimport static org.wpilib.units.Units.*;\npublic class Constants {
      public static final Distance width = Meters.of(1);
    }`);
    expect(result.constants[0].expression).toBe("frc.robot.Constants.width.in(org.wpilib.units.Units.Meters)");
  });

  it("exposes unresolved runtime getters and cycles without inventing values", () => {
    const result = catalogRobotConstants(file(`
      public static final double speed = hardware.getSpeed();
      public static final double first = second;
      public static final double second = first;
      public static final double infinite = 1 / 0;
    `));
    expect(result.constants).toHaveLength(4);
    expect(result.constants.every((entry) => entry.value === undefined && entry.problem)).toBe(true);
    expect(result.constants[0].initializer).toBe("hardware.getSpeed()");
  });

  it("does not cross incompatible measure dimensions", () => {
    const result = catalogRobotConstants(file("public static final Mass mass = Inches.of(2);"));
    expect(result.constants[0].value).toBeUndefined();
    expect(result.constants[0].problem).toMatch(/supported unit factory/);
  });

  it.each([
    ["other.Units", "double value = Units.inchesToMeters(2)"],
    ["other.Math", "double value = Math.sqrt(4)"],
    ["other.Mass", "Mass value = Kilograms.of(54)"],
    ["other.Kilograms", "Mass value = Kilograms.of(54)"],
  ])("leaves conflicting imported %s numeric semantics unresolved", (owner, declaration) => {
    const result = catalogRobotConstants(`import ${owner};\npublic class Constants { public static final ${declaration}; }`);
    expect(result.constants[0].value).toBeUndefined();
    expect(result.constants[0].problem).toMatch(/unsupported imported or local type/);
  });

  it("does not interpret a locally shadowed Math class as java.lang.Math", () => {
    const result = catalogRobotConstants(file(`
      private static class Math { private static final double PI = readPI(); }
      public static final double angle = Math.PI * 2;
    `));
    expect(result.constants[0].value).toBeUndefined();
  });

  it("supports public interface constants and excludes local classes", () => {
    const result = catalogRobotConstants(`public interface Constants {
      double width = 1;
      interface Drive { double speed = width * 2; }
      default void initialize() { class Local { public static final double hidden = 3; } }
    }`);
    expect(result.constants.map((entry) => entry.name)).toEqual(["width", "Drive.speed"]);
    expect(result.constants[1].value).toBe(2);
  });

  it("ignores comments and strings containing fake declarations", () => {
    const result = catalogRobotConstants(file(`
      // public static final double fake = 1;
      private static final String text = "public static final double fake = 2;";
      public static final double real = 3;
    `));
    expect(result.constants.map((entry) => entry.name)).toEqual(["real"]);
  });

  it("marks duplicate field names as unresolved", () => {
    const result = catalogRobotConstants(file("public static final double value = 1;\npublic static final double value = 2;"));
    expect(result.constants.every((entry) => entry.value === undefined && /duplicated/.test(entry.problem!))).toBe(true);
  });

  it.each(["class Constants {}", "public class Constants {", "public class Constants {} public class Other {}"])
    ("rejects malformed or inaccessible constants file %s", (source) => expect(() => catalogRobotConstants(source)).toThrow());
});
