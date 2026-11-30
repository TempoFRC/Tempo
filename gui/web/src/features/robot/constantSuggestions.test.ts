import { describe, expect, it } from "vitest";
import { catalogRobotConstants } from "./constantCatalog";
import { mergeCatalogs } from "./constantStore";
import { nameWords, shortConstantName, skipKey, sourceReading, suggestConstants } from "./constantSuggestions";
import { DEFAULT_ROBOT, type RobotConfig } from "./robotStore";

const catalog = (body: string) => mergeCatalogs([{ path: "Constants.java", lang: "java",
  catalog: catalogRobotConstants(`package frc.robot;\npublic class Constants {\n${body}\n}`) }]);
const robot = (patch: Partial<RobotConfig> = {}): RobotConfig => ({ ...structuredClone(DEFAULT_ROBOT), ...patch });
const by = (list: ReturnType<typeof suggestConstants>, key: string) => list.find((entry) => entry.field.key === key);

describe("constant suggestions", () => {
  it("splits a Java name into words, dropping a leading k", () => {
    expect(nameWords("kSpeedAt12Volts")).toEqual(["speed", "at", "12", "volts"]);
    expect(nameWords("wheelRadiusInches")).toEqual(["wheel", "radius", "inches"]);
    expect(nameWords("ROBOT_MASS_LBS")).toEqual(["robot", "mass", "lbs"]);
  });

  it("reads a raw number's unit from the last word of its name only", () => {
    const list = suggestConstants(catalog(`  public static final double frameLengthInFeet = 3;
  public static final double wheelRadiusInMillimeters = 50;`), robot());
    expect(by(list, "frameLength")).toMatchObject({ sourceUnit: "ft", expression: "(frc.robot.Constants.frameLengthInFeet * 0.3048)" });
    expect(by(list, "frameLength")?.value).toBeCloseTo(0.9144, 12);
    expect(by(list, "wheelRadius")?.sourceUnit).toBe("mm");
    expect(by(list, "wheelRadius")?.value).toBeCloseTo(0.05, 12);
  });

  it("does not suggest a raw length whose name gives no unit", () => {
    expect(by(suggestConstants(catalog("  public static final double wheelRadius = 2;"), robot()), "wheelRadius")).toBeUndefined();
  });

  it("takes a measure constant's own unit and a unitless ratio as they are", () => {
    const list = suggestConstants(catalog(`  public static final LinearVelocity kSpeedAt12Volts = MetersPerSecond.of(4.73);
  public static final double kDriveGearRatio = 6.75;`), robot());
    expect(by(list, "driveSpeedAt12V")).toMatchObject({ value: 4.73, reason: "speed + 12" });
    expect(by(list, "gearing")).toMatchObject({ value: 6.75, expression: "frc.robot.Constants.kDriveGearRatio", reason: "drive + gear + ratio" });
  });

  it("marks private constants, skips bound properties and skipped pairs, and keeps other mechanisms out", () => {
    const source = catalog(`  private static final double kDriveGearRatio = 6.75;
  public static final double robotMassKg = 54;
  public static final double armMassKg = 4;`);
    const list = suggestConstants(source, robot());
    expect(by(list, "gearing")).toMatchObject({ private: true, expression: undefined });
    expect(by(list, "mass")?.name).toBe("Constants.robotMassKg");
    const bound = robot({ constantBindings: { mass: { expression: "frc.robot.Constants.robotMassKg", value: 54 } } });
    expect(by(suggestConstants(source, bound), "mass")).toBeUndefined();
    expect(by(suggestConstants(source, robot(), new Set([skipKey("mass", "Constants.robotMassKg")])), "mass")).toBeUndefined();
  });

  it("offers only the properties the drivetrain has", () => {
    const source = catalog("  public static final double trackWidthMeters = 0.6;");
    expect(by(suggestConstants(source, robot()), "trackWidth")).toBeUndefined();
    expect(by(suggestConstants(source, robot({ drivetrainType: "differential" })), "trackWidth")).toMatchObject({ value: 0.6 });
  });

  it("reads a bound value back in its source unit and shortens its name", () => {
    expect(sourceReading("m", "(frc.robot.Constants.wheelRadiusInches * 0.0254)", 0.0508)).toEqual({ value: 2, unit: "in" });
    expect(sourceReading("kg", "frc.robot.Constants.mass.in(edu.wpi.first.units.Units.Kilograms)", 60)).toEqual({ value: 60, unit: "kg" });
    expect(shortConstantName("(frc.robot.Constants.DriveConstants.wheelRadiusInches * 0.0254)")).toBe("Constants.DriveConstants.wheelRadiusInches");
    expect(shortConstantName("frc.robot.Constants.mass.in(edu.wpi.first.units.Units.Kilograms)")).toBe("Constants.mass");
  });
});
