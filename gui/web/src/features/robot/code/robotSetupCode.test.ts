import { describe, expect, it } from "vitest";
import { DEFAULT_ROBOT } from "../robotStore";
import { robotSetupCode } from "./robotSetupCode";

const config = () => structuredClone(DEFAULT_ROBOT);
const CONSTANT = {
  java: "public static final TempoConfig CONFIG = new TempoConfig()\n",
  python: "CONFIG = (TempoConfig()\n",
  cpp: "inline const tempo::TempoConfig kConfig = tempo::TempoConfig{}\n",
} as const;
const DRIVE_CALL = {
  java: { swerve: ".withModule(", differential: ".withTank(", mecanum: ".withMecanum(" },
  python: { swerve: ".with_module(", differential: ".with_tank(", mecanum: ".with_mecanum(" },
  cpp: { swerve: ".with_module(", differential: ".with_tank(", mecanum: ".with_mecanum(" },
} as const;

describe("robot config code", () => {
  it.each(["swerve", "differential", "mecanum"] as const)("writes a Java %s robot as one constant", (drivetrainType) => {
    const result = robotSetupCode({ ...config(), drivetrainType }, "java", "2026", { maxV: 3, maxA: 4, maxC: 5 });
    expect(result.ready).toBe(true);
    expect(result.config.startsWith(CONSTANT.java)).toBe(true);
    expect(result.config).toContain(DRIVE_CALL.java[drivetrainType]);
    expect(result.config).toContain(".withFrame(0.66, 0.66)");
    expect(result.config).toContain(".maxVelocity(3)");
    expect(result.config).toContain(".maxAcceleration(4)");
    expect(result.config).toContain(".maxCentripetal(5)");
    expect(result.config.endsWith(";")).toBe(true);
    expect(result.config.match(/;/g)).toHaveLength(1);
  });

  it.each(["swerve", "differential", "mecanum"] as const)("writes a Python %s robot as one constant", (drivetrainType) => {
    const result = robotSetupCode({ ...config(), drivetrainType }, "python", "2026");
    expect(result.config.startsWith(CONSTANT.python)).toBe(true);
    expect(result.config).toContain(DRIVE_CALL.python[drivetrainType]);
    expect(result.config).toContain(".with_frame(0.66, 0.66)");
    expect(result.config.endsWith(")")).toBe(true);
  });

  it.each(["swerve", "differential", "mecanum"] as const)("writes a C++ %s robot as one constant", (drivetrainType) => {
    const result = robotSetupCode({ ...config(), drivetrainType }, "cpp", "2026");
    expect(result.config.startsWith(CONSTANT.cpp)).toBe(true);
    expect(result.config).toContain(DRIVE_CALL.cpp[drivetrainType]);
    expect(result.config.endsWith(";")).toBe(true);
    expect(result.config.match(/;/g)).toHaveLength(1);
  });

  describe.each(["java", "python", "cpp"] as const)("%s config", (language) => {
    it.each(["swerve", "differential", "mecanum"] as const)("holds no call that configures Tempo and names no drivetrain for %s", (drivetrainType) => {
      for (const defaults of [undefined, { maxV: 2.7, maxA: 4.2, maxC: 8.6 }]) {
        const result = robotSetupCode({ ...config(), drivetrainType }, language, "2026", defaults);
        expect(result.ready).toBe(true);
        for (const code of [result.config, result.imports]) {
          expect(code).not.toMatch(/\.build\s*\(|(?:Tempo\.|wpi::)configure\(|\bthis\b|\bself\b|getPose|get_pose|GetPose|Setlist\.h/);
        }
        expect(result.config).not.toMatch(/\breturn\b/);
        expect(result.config.match(/\b(?:CONFIG|kConfig)\b/g)).toHaveLength(1);
        expect(result.config.startsWith(CONSTANT[language])).toBe(true);
      }
    });
  });

  it.each(["java", "python", "cpp"] as const)("imports only used %s drivetrain and corner types", (language) => {
    const cfg = { ...config(), drivetrainType: "differential" as const, wheelTread: null, cof: "1.1" };
    cfg.bumper.perCorner = true;
    cfg.bumper.corners.fl = "round";
    const { imports, config: body } = robotSetupCode(cfg, language, "2026");
    expect(body).toContain(language === "cpp" ? "tempo::TankConfigs{}" : "TankConfigs()");
    expect(body).toContain(language === "cpp" ? "tempo::TankSideConfigs{}" : "TankSideConfigs()");
    if (language === "cpp") {
      expect(imports).toBe("#include <tempo/TempoConfig.h>");
    } else {
      expect(imports).toContain("TankConfigs");
      expect(imports).toContain("TankSideConfigs");
      expect(imports).toMatch(/\bCorner\b/);
    }
    expect(imports).not.toContain("SwerveModules");
    expect(imports).not.toMatch(/\bModuleConfigs\b/);
    expect(imports).not.toContain("Translation2d");
    expect(imports).not.toContain("WheelTread");
    expect(body).toContain(language === "cpp" ? "tempo::Corner::FrontLeft" : "Corner.FRONT_LEFT");
  });

  it("imports named module and tread APIs for Python and C++", () => {
    const cfg = { ...config(), wheelTread: "spikeGrip" as const, cof: "1.6" };
    const python = robotSetupCode(cfg, "python", "2026").imports;
    expect(python).toContain("    SwerveModules,\n    WheelTread)");
    const cpp = robotSetupCode(cfg, "cpp", "2026").imports;
    expect(cpp).toContain("#include <tempo/SwerveModules.h>");
    expect(cpp).toContain("#include <tempo/WheelTread.h>");
  });

  it("formats Python imports with one symbol per line and no Tempo facade", () => {
    expect(robotSetupCode(config(), "python", "2026").imports).toBe([
      "from tempo import (",
      "    TempoConfig,",
      "    BumperConfigs,",
      "    SwerveModules)",
      "from wpimath.system.plant import DCMotor",
    ].join("\n"));
  });

  it.each(["java", "python", "cpp"] as const)("exports selected path defaults without changing the %s hardware calibration", (language) => {
    const cfg = config();
    const defaults = { maxV: 2.3, maxA: 4.7, maxC: 6.8 };
    const result = robotSetupCode(cfg, language, "2026", defaults);
    const original = robotSetupCode(cfg, language, "2026");
    expect(result.ready).toBe(true);
    expect(result.config).toContain(language === "java" ? ".maxVelocity(2.3)" : ".max_velocity(2.3)");
    expect(result.config).toContain(language === "java" ? ".maxAcceleration(4.7)" : ".max_acceleration(4.7)");
    expect(result.config).toContain(language === "java" ? ".maxCentripetal(6.8)" : ".max_centripetal(6.8)");
    const split = language === "java" ? ".withLimits(" : ".with_limits(";
    expect(result.config.split(split)[0].trimEnd()).toBe(original.config.slice(0, -1));
    expect(robotSetupCode(cfg, language, "2026", { ...defaults, maxA: NaN }).ready).toBe(false);
  });

  it.each(["java", "python", "cpp"] as const)("does not emit a partial %s config when calibration is invalid", (language) => {
    const result = robotSetupCode({ ...config(), driveSpeedAt12V: "invalid" }, language, "2026");
    expect(result.config).toContain("Configuration unavailable");
    expect(result.config).not.toMatch(/return |TempoConfig/);
    expect(result.ready).toBe(false);
    expect(result.configurationError).not.toBeNull();
  });

  for (const lang of ["java", "python", "cpp"] as const) {
    it(`states the complete outline after the drivetrain in ${lang}`, () => {
      const { config: body } = robotSetupCode(config(), lang, "2026");
      const drive = body.indexOf(DRIVE_CALL[lang].swerve);
      const frame = body.indexOf(lang === "java" ? ".withFrame(" : ".with_frame(");
      const bumpers = body.indexOf(lang === "java" ? ".withBumpers(" : ".with_bumpers(");
      expect(drive).toBeGreaterThan(0);
      expect(frame).toBeGreaterThan(drive);
      expect(bumpers).toBeGreaterThan(frame);
    });
  }

  it("uses the selected season's Java imports", () => {
    const result = robotSetupCode({ ...config(), tuning: { toleranceM: 0.03, toleranceRad: 2 * Math.PI / 180 } }, "java", "2027");
    expect(result.imports).toContain("import org.wpilib.math.system.DCMotor;");
    expect(result.imports).toContain("import static org.wpilib.units.Units.Degrees;");
    expect(result.imports).not.toContain(".*;");
    expect(result.imports).not.toContain("edu.wpi.first");
    expect(result.imports).not.toContain("com.tempo.Tempo;");
  });
});

test("obstacle clearance overrides are exported in every language", () => {
  const cfg = { ...config(), obstacleMarginM: 0.12 };
  const java = robotSetupCode(cfg, "java", "2026");
  expect(java.config).toContain(".withObstacleMargin(0.12);");
  expect(java.imports).not.toContain("Meters");
  expect(robotSetupCode(cfg, "python", "2026").config).toContain(".with_obstacle_margin(0.12)");
  expect(robotSetupCode(cfg, "cpp", "2026").config).toContain(".with_obstacle_margin(0.12)");
  expect(robotSetupCode({ ...cfg, obstacleMarginM: 0 }, "java", "2027").config).toContain(".withObstacleMargin(0)");
});
