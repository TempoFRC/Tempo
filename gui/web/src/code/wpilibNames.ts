// WPILib names used by the emitters for the 2026 and 2027 releases.
//
// The 2027 mappings include the prefix edu.wpi.first -> org.wpilib,
// subpackages wpilibj -> system and wpilibj2.command -> command2,
// math.system.plant -> math.system, and ChassisSpeeds -> ChassisVelocities.
//
// The Java table matches java/wpilib2027Imports.tsv, checked against the
// 2027.1-1.0-beta jars. C++ mappings come from the published commandsv2-cpp
// headers: frc2/command/*.h -> wpi/commands2/*.hpp and frc2 -> wpi::cmd.
//
// RobotPy 2027 exports every wpimath class from the top of `wpimath`
// (`wpimath.geometry`, `wpimath.kinematics` and `wpimath.system.plant` are
// gone), and from 2027.0.0a7 spells methods in snake_case; 2027.0.0a6 keeps
// the 2026 camelCase. PYTHON_MEMBERS holds the snake_case spellings, and
// test/robotpy2027Names.json the names read from the installed wheels.
//
// Tempo names (Composer, Setlist, Speed, tempo::) are unchanged between years
// and are omitted.
//
// Tables use 2026 names as keys and `as const` to restrict callers to listed
// names. Add new WPILib types here before using them in an emitter.

/** the WPILib release the generated robot code has to compile against. */
export type WpilibYear = "2026" | "2027";

export const WPILIB_YEARS = ["2026", "2027"] as const satisfies readonly WpilibYear[];

/** 2027 is a beta, so it stays opt-in and a workspace that never chose lands on 2026. */
export const DEFAULT_WPILIB_YEAR: WpilibYear = "2026";

/** persisted settings and URL state are untrusted, so an unknown value reads as the default. */
export function asWpilibYear(value: unknown): WpilibYear {
  return value === "2027" ? "2027" : DEFAULT_WPILIB_YEAR;
}

/** Exported for validation of the complete name mapping. */
export const JAVA_NAMES = {
  "edu.wpi.first.math.geometry.Pose2d": "org.wpilib.math.geometry.Pose2d",
  "edu.wpi.first.math.geometry.Rotation2d": "org.wpilib.math.geometry.Rotation2d",
  "edu.wpi.first.math.geometry.Translation2d": "org.wpilib.math.geometry.Translation2d",
  "edu.wpi.first.math.kinematics.ChassisSpeeds": "org.wpilib.math.kinematics.ChassisVelocities",
  "edu.wpi.first.math.kinematics.SwerveDriveKinematics": "org.wpilib.math.kinematics.SwerveDriveKinematics",
  "edu.wpi.first.math.kinematics.SwerveModuleState": "org.wpilib.math.kinematics.SwerveModuleState",
  "edu.wpi.first.math.system.plant.DCMotor": "org.wpilib.math.system.DCMotor",
  "edu.wpi.first.networktables.BooleanPublisher": "org.wpilib.networktables.BooleanPublisher",
  "edu.wpi.first.networktables.DoubleEntry": "org.wpilib.networktables.DoubleEntry",
  "edu.wpi.first.networktables.DoublePublisher": "org.wpilib.networktables.DoublePublisher",
  "edu.wpi.first.networktables.IntegerPublisher": "org.wpilib.networktables.IntegerPublisher",
  "edu.wpi.first.networktables.NetworkTableInstance": "org.wpilib.networktables.NetworkTableInstance",
  "edu.wpi.first.networktables.StringArrayPublisher": "org.wpilib.networktables.StringArrayPublisher",
  "edu.wpi.first.networktables.StringPublisher": "org.wpilib.networktables.StringPublisher",
  "edu.wpi.first.networktables.StructArrayPublisher": "org.wpilib.networktables.StructArrayPublisher",
  "edu.wpi.first.networktables.StructPublisher": "org.wpilib.networktables.StructPublisher",
  "edu.wpi.first.units.Units": "org.wpilib.units.Units",
  "edu.wpi.first.units.measure.Angle": "org.wpilib.units.measure.Angle",
  "edu.wpi.first.units.measure.AngularVelocity": "org.wpilib.units.measure.AngularVelocity",
  "edu.wpi.first.units.measure.Current": "org.wpilib.units.measure.Current",
  "edu.wpi.first.units.measure.Distance": "org.wpilib.units.measure.Distance",
  "edu.wpi.first.units.measure.Mass": "org.wpilib.units.measure.Mass",
  "edu.wpi.first.units.measure.Time": "org.wpilib.units.measure.Time",
  "edu.wpi.first.wpilibj.DriverStation": "org.wpilib.driverstation.DriverStation",
  "edu.wpi.first.wpilibj.Filesystem": "org.wpilib.system.Filesystem",
  "edu.wpi.first.wpilibj.RobotController": "org.wpilib.system.RobotController",
  "edu.wpi.first.wpilibj.Timer": "org.wpilib.system.Timer",
  "edu.wpi.first.wpilibj2.command.Command": "org.wpilib.command2.Command",
  "edu.wpi.first.wpilibj2.command.CommandScheduler": "org.wpilib.command2.CommandScheduler",
  "edu.wpi.first.wpilibj2.command.Commands": "org.wpilib.command2.Commands",
  "edu.wpi.first.wpilibj2.command.InstantCommand": "org.wpilib.command2.InstantCommand",
  "edu.wpi.first.wpilibj2.command.Subsystem": "org.wpilib.command2.Subsystem",
} as const;

const CPP_INCLUDES = {
  "frc2/command/Requirements.h": "wpi/commands2/Requirements.hpp",
} as const;

const CPP_NAMES = {
  "frc2::Requirements": "wpi::cmd::Requirements",
} as const;

/**
 * the WPILib command framework Java robot code uses. 2027 ships Commands v2
 * (`org.wpilib.command2`) and Commands v3 (`org.wpilib.command3`) as
 * vendordeps that conflict; 2026 has Commands v2 alone, and Tempo's Python
 * and C++ bindings take Commands v2 alone.
 */
export type CommandsVersion = "v2" | "v3";

export const DEFAULT_COMMANDS_VERSION: CommandsVersion = "v2";

/** persisted settings are untrusted, so an unknown value reads as the default. */
export function asCommandsVersion(value: unknown): CommandsVersion {
  return value === "v3" ? "v3" : DEFAULT_COMMANDS_VERSION;
}

/** the Java command type robot code passes for `year` and `version`, written in full. */
export function javaCommandName(year: WpilibYear, version: CommandsVersion = DEFAULT_COMMANDS_VERSION): string {
  return year === "2027" && version === "v3" ? "org.wpilib.command3.Command" : javaWpilibName("edu.wpi.first.wpilibj2.command.Command", year);
}

export type JavaWpilibName = keyof typeof JAVA_NAMES;
export type CppWpilibInclude = keyof typeof CPP_INCLUDES;
export type CppWpilibName = keyof typeof CPP_NAMES;

/** the Java type as this year spells it, for a name used inline rather than imported. */
export function javaWpilibName(name: JavaWpilibName, year: WpilibYear): string {
  return year === "2027" ? JAVA_NAMES[name] : name;
}

export function javaImport(name: JavaWpilibName, year: WpilibYear): string {
  return `import ${javaWpilibName(name, year)};`;
}

/** `member` is a field or method on the class, or `*` for the whole static surface. */
export function javaStaticImport(name: JavaWpilibName, member: string, year: WpilibYear): string {
  return `import static ${javaWpilibName(name, year)}.${member};`;
}

export function cppInclude(path: CppWpilibInclude, year: WpilibYear): string {
  return `#include <${year === "2027" ? CPP_INCLUDES[path] : path}>`;
}

export function cppWpilibName(name: CppWpilibName, year: WpilibYear): string {
  return year === "2027" ? CPP_NAMES[name] : name;
}

let projectGradleRio: string | null = null;

/** the GradleRIO version of the connected Java project, or null with none; it picks between the 2027 spellings. */
export function setProjectGradleRio(version: string | null): void {
  projectGradleRio = version;
}

/** the Java wpimath members generated code calls that WPILib 2027 beta 1 renamed, 2026 name -> beta name. */
export const JAVA_MEMBERS = {
  getNEO: "getNeo",
} as const;

export type JavaWpilibMember = keyof typeof JAVA_MEMBERS;

/** whether Java code for `year` takes the beta 1 names; a 2027 project on an alpha keeps the 2026 ones. */
const javaBetaNames = (year: WpilibYear, release: string | null) => year === "2027" && !release?.trim().startsWith("2027.0.0-alpha-");

/**
 * where the WPILib of a GradleRIO (`2027.1-1.0-beta`) or RobotPy (`2027.1.0b1`)
 * version measures poses from: the blue corner in 2026 and the 2027 alphas, and
 * the field center, with +x toward the blue wall, since 2027 beta 1. Null with
 * no version to read.
 */
export function wpilibPoseOrigin(version: string | null | undefined): "alwaysBlue" | "fieldCenter" | null {
  const release = version?.trim() ?? "";
  if (!/^20\d\d\./.test(release)) return null;
  return release < "2027." || /^2027\.0\.0-?a/.test(release) ? "alwaysBlue" : "fieldCenter";
}

/** a wpimath member as this year's Java WPILib spells it. */
export function javaMember(name: JavaWpilibMember, year: WpilibYear, release: string | null = projectGradleRio): string {
  return javaBetaNames(year, release) ? JAVA_MEMBERS[name] : name;
}

/** wpimath's Java class of unit converters, which WPILib 2027 beta 1 renamed from `Units`. */
export function javaUnitConverters(year: WpilibYear, release: string | null = projectGradleRio): string {
  return javaBetaNames(year, release) ? "UnitConversions" : "Units";
}

/** how one RobotPy release spells wpimath: 2026, 2027.0.0a6 (top-level imports, camelCase) or later 2027 (top-level imports, snake_case). */
export type RobotpyNames = "2026" | "2027a6" | "2027";

let projectRobotpy: string | null = null;

/** the `robotpy_version` of the connected robot project, or null with none; it picks between the 2027 spellings. */
export function setProjectRobotpy(version: string | null): void {
  projectRobotpy = version;
}

/** the wpimath spellings Python code for `year` uses; a 2027 project on 2027.0.0a6 or earlier keeps camelCase. */
export function robotpyNames(year: WpilibYear, release: string | null = projectRobotpy): RobotpyNames {
  if (year !== "2027") return "2026";
  return release != null && /^2027\.0\.0a[1-6](?!\d)/.test(release.trim()) ? "2027a6" : "2027";
}

/** the wpimath class members generated Python calls, 2026 name -> snake_case name. */
export const PYTHON_MEMBERS = {
  fromDegrees: "from_degrees",
  withReduction: "with_reduction",
  krakenX60FOC: "kraken_x60_foc",
  krakenX60: "kraken_x60",
  falcon500FOC: "falcon500_foc",
  falcon500: "falcon500",
  neoVortex: "neo_vortex",
  NEO: "neo",
  CIM: "cim",
  miniCIM: "mini_cim",
} as const;

export type PythonWpilibMember = keyof typeof PYTHON_MEMBERS;

/** a wpimath method or factory as this year's RobotPy spells it. */
export function pythonMember(name: PythonWpilibMember, year: WpilibYear): string {
  return robotpyNames(year) === "2027" ? PYTHON_MEMBERS[name] : name;
}

/** a `wpimath.units` converter as this year's RobotPy spells it: `inchesToMeters`, or `inches_to_meters` from 2027.0.0a7. */
export function pythonUnitConverter(name: string, year: WpilibYear): string {
  const snake = name.replace(/[A-Z]/g, (letter) => `_${letter.toLowerCase()}`);
  return robotpyNames(year) === "2027" ? snake : snake.replace(/_([a-z])/g, (_match, letter: string) => letter.toUpperCase());
}

/** the modules generated Python imports wpimath classes from, by the 2026 module. */
const PYTHON_MODULES = ["wpimath.geometry", "wpimath.kinematics", "wpimath.system.plant"] as const;

/** `from <module> import <names>` for wpimath classes, from the module this year's RobotPy keeps them in. */
export function pythonWpimathImport(module: (typeof PYTHON_MODULES)[number], names: readonly string[], year: WpilibYear): string {
  return `from ${year === "2027" ? "wpimath" : module} import ${names.join(", ")}`;
}
