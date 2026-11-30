import { describe, expect, it } from "vitest";
import {
  DEFAULT_WPILIB_YEAR,
  JAVA_NAMES,
  WPILIB_YEARS,
  asWpilibYear,
  cppInclude,
  cppWpilibName,
  javaImport,
  javaStaticImport,
  javaWpilibName,
} from "./wpilibNames";

describe("the WPILib year table", () => {
  it("passes 2026 names through untouched", () => {
    expect(javaImport("edu.wpi.first.math.geometry.Rotation2d", "2026"))
      .toBe("import edu.wpi.first.math.geometry.Rotation2d;");
    expect(javaStaticImport("edu.wpi.first.units.Units", "*", "2026"))
      .toBe("import static edu.wpi.first.units.Units.*;");
    expect(cppInclude("frc2/command/Requirements.h", "2026"))
      .toBe("#include <frc2/command/Requirements.h>");
    expect(cppWpilibName("frc2::Requirements", "2026")).toBe("frc2::Requirements");
  });

  it("carries the four separate things 2027 did, not one prefix swap", () => {
    // prefix only.
    expect(javaWpilibName("edu.wpi.first.math.geometry.Pose2d", "2027"))
      .toBe("org.wpilib.math.geometry.Pose2d");
    // subpackage moved: wpilibj -> system, wpilibj2.command -> command2.
    expect(javaWpilibName("edu.wpi.first.wpilibj.Timer", "2027")).toBe("org.wpilib.system.Timer");
    expect(javaWpilibName("edu.wpi.first.wpilibj2.command.Command", "2027"))
      .toBe("org.wpilib.command2.Command");
    expect(javaWpilibName("edu.wpi.first.wpilibj.DriverStation", "2027"))
      .toBe("org.wpilib.driverstation.DriverStation");
    // flattened: math.system.plant -> math.system.
    expect(javaWpilibName("edu.wpi.first.math.system.plant.DCMotor", "2027"))
      .toBe("org.wpilib.math.system.DCMotor");
    // renamed outright.
    expect(javaWpilibName("edu.wpi.first.math.kinematics.ChassisSpeeds", "2027"))
      .toBe("org.wpilib.math.kinematics.ChassisVelocities");
  });

  it("moves the C++ command headers into wpi/commands2 and the namespace to wpi::cmd", () => {
    expect(cppInclude("frc2/command/Requirements.h", "2027"))
      .toBe("#include <wpi/commands2/Requirements.hpp>");
    expect(cppWpilibName("frc2::Requirements", "2027")).toBe("wpi::cmd::Requirements");
  });

  it("leaves no half-renamed row behind", () => {
    const rows = Object.entries(JAVA_NAMES);
    expect(rows.length).toBe(32);
    for (const [name2026, name2027] of rows) {
      expect(name2026.startsWith("edu.wpi.first.")).toBe(true);
      expect(name2027.startsWith("org.wpilib.")).toBe(true);
      expect(name2027).not.toContain("edu.wpi.first");
      // 2027 has no package called wpilibj or wpilibj2; a row still naming one never resolves.
      expect(name2027).not.toMatch(/\bwpilibj2?\./);
    }
  });

  it("defaults to 2026 and reads an unknown persisted year as the default", () => {
    expect(DEFAULT_WPILIB_YEAR).toBe("2026");
    expect(WPILIB_YEARS).toEqual(["2026", "2027"]);
    expect(asWpilibYear("2027")).toBe("2027");
    expect(asWpilibYear("2026")).toBe("2026");
    expect(asWpilibYear("2028")).toBe("2026");
    expect(asWpilibYear(2027)).toBe("2026");
    expect(asWpilibYear(undefined)).toBe("2026");
  });
});
