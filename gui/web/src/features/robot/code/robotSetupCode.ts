import type { Lang } from "../../../planner/types";
import type { RobotConfig } from "../robotStore";
import type { KeptCall } from "../tuning";
import {
  JAVA_MEMBERS, javaImport, javaMember, javaStaticImport, type JavaWpilibMember, javaWpilibName,
  PYTHON_MEMBERS, pythonMember, type PythonWpilibMember, pythonWpimathImport, type WpilibYear,
} from "../../../code/wpilibNames";
import { sourceMask } from "../../../code/existing";
import { SWERVE_PRESETS } from "../swervePresets";
import { robotConfigText, robotConfigurationIssue, type RobotPathLimits } from "./robotCodegen";
import { respellForYear } from "./yearSpelling";

/** Tempo's config types, by the package Java imports them from. */
export const CONFIG_TYPES = ["TempoConfig", "ModuleConfigs", "TankConfigs", "TankSideConfigs", "MecanumConfigs", "BumperConfigs", "Corner",
  "LimitsConfigs", "MeasuredConfigs", "PlanningConfigs", "ReplanningConfigs", "TerrainConfigs", "SwerveModules", "WheelTread", "Sensitivity"];
export const CORE_TYPES = ["PIDConstants", "ReplanMode", "GamePacks"];
const UNITS = ["Degrees"];

/** Java's imports for a preset named by its short names: `SDS` and its gear member. */
function presetImports(config: RobotConfig): string[] {
  const selected = config.drivetrainType === "swerve" ? config.swervePreset : null;
  const preset = SWERVE_PRESETS.find((entry) => entry.label === selected?.label);
  const ratio = preset?.ratios.find((entry) => entry.name === selected?.ratio);
  if (!preset || !ratio) return [];
  return [`import com.tempo.config.SwerveModules.${preset.factory.split(".")[0]};`,
    `import static com.tempo.config.SwerveModules.${preset.gearEnum}.${ratio.member};`];
}

/** How the file a config goes to is spelled. */
export interface CodeSpelling {
  /** the user changed the WPILib year since the file was last read or written, so the team's text takes the new year's names. */
  respell?: boolean;
  /** the one WPILib year the file's names are spelled for, which new code follows. */
  fileYear?: WpilibYear | null;
}

/**
 * The config with the team's recorded text in `year`'s names, once a change of
 * year has been written: later saves edit it in the spelling the file now has.
 */
export function withRespelledCode(config: RobotConfig, language: Lang, year: WpilibYear): RobotConfig {
  const written = config.writtenCode?.[language], kept = config.keptCode?.[language];
  const scope = [...written?.unitImports ?? kept?.unitImports ?? [], ...written?.imports ?? kept?.imports ?? []].join("\n");
  const inYear = (text: string) => respellForYear(text, language, year, new Set(), scope);
  const calls = (entries: readonly KeptCall[]) => entries.map((entry) => ({ ...entry, text: inYear(entry.text) }));
  const next = { ...config };
  if (written) {
    next.writtenCode = { ...config.writtenCode, [language]: { ...written, statement: inYear(written.statement), kept: calls(written.kept), imports: written.imports.map(inYear),
      values: Object.fromEntries(Object.entries(written.values).map(([key, value]) => [key, { ...value, text: inYear(value.text),
        ...(value.unit ? { unit: { ...value.unit, prefix: inYear(value.unit.prefix) } } : {}) }])),
      years: [year], ...(written.unitImports ? { unitImports: written.unitImports.map(inYear) } : {}) } };
  }
  if (kept) {
    next.keptCode = { ...config.keptCode, [language]: { ...kept, calls: calls(kept.calls), imports: kept.imports.map(inYear), years: [year],
      ...(kept.unitImports ? { unitImports: kept.unitImports.map(inYear) } : {}) } };
  }
  return next;
}

/**
 * The robot config as the generated setup file holds it: `config`, the
 * constant the team's own configure call passes, and the imports it needs,
 * the kept lines' imports among them. The team's text changes spelling only
 * on a recorded change of year; otherwise new code follows the file.
 */
export function robotSetupCode(config: RobotConfig, language: Lang, year: WpilibYear, defaults?: RobotPathLimits, spelling: CodeSpelling = {}) {
  const team = config.writtenCode?.[language] ?? config.keptCode?.[language];
  const named = spelling.respell ? year : spelling.fileYear ?? (team?.years?.length === 1 ? team.years[0] : year);
  // the config emitter writes the 2026 names; a DCMotor factory is the only wpimath member a Java or Python config calls by a name that changes.
  const pythonMotors = new RegExp(String.raw`\bDCMotor\.(${Object.keys(PYTHON_MEMBERS).join("|")})\(`, "g");
  const javaMotors = new RegExp(String.raw`\bDCMotor\.(${Object.keys(JAVA_MEMBERS).join("|")})\(`, "g");
  const forYear = (code: string) => language === "java" ? code.replace(
    /\.in\(\s*(?:edu\.wpi\.first|org\.wpilib)\.units\.Units\./g,
    `.in(${javaWpilibName("edu.wpi.first.units.Units", named)}.`,
  ).replace(javaMotors, (_written, member: JavaWpilibMember) => `DCMotor.${javaMember(member, named)}(`) : language === "python" ? code.replace(pythonMotors, (_written, member: PythonWpilibMember) => `DCMotor.${pythonMember(member, named)}(`) : code;
  // a WPILib name with no translation for the new year is reported.
  const scope = [...team?.unitImports ?? [], ...team?.imports ?? []].join("\n");
  const untranslated = new Set<string>();
  const respell = (text: string) => spelling.respell ? respellForYear(text, language, year, untranslated, scope) : text;
  const written = robotConfigText(config, language, defaults, forYear);
  const configuration = respell(written.text);
  const configurationError = robotConfigurationIssue(config, defaults);
  const code = sourceMask(configuration, language).code;
  const used = (name: string) => new RegExp(`\\b${name}\\b`).test(code);
  const keptImports = [...config.keptCode?.[language]?.imports ?? [], ...config.writtenCode?.[language]?.imports ?? []].map(respell);
  const configTypes = CONFIG_TYPES.filter(used);
  const imports = language === "java" ? [
    ...configTypes.map((name) => `import com.tempo.config.${name};`),
    ...CORE_TYPES.filter(used).map((name) => `import com.tempo.${name};`),
    ...(configurationError ? [] : presetImports(config).filter((line) => used(/(\w+);$/.exec(line)![1]))),
    ...["Translation2d", "DCMotor"].filter(used).map((name) => javaImport(name === "DCMotor"
      ? "edu.wpi.first.math.system.plant.DCMotor" : "edu.wpi.first.math.geometry.Translation2d", named)),
    ...UNITS.filter(used).map((name) => javaStaticImport("edu.wpi.first.units.Units", name, named)),
  ] : language === "python" ? [
    ...(used("math") ? ["import math"] : []),
    `from tempo import (\n${[...configTypes, ...CORE_TYPES.filter(used)].map((name) => `    ${name}`).join(",\n")})`,
    ...(used("DCMotor") ? [pythonWpimathImport("wpimath.system.plant", ["DCMotor"], named)] : []),
  ] : [
    ...(used("numbers") ? ["#include <numbers>"] : []),
    "#include <tempo/TempoConfig.h>",
    ...["SwerveModules", "WheelTread"].filter(used).map((name) => `#include <tempo/${name}.h>`),
  ];
  // a Java import kept from the team's file gives way to one of the config's own that brings the same name from
  // elsewhere, as a gear's member does after the module changes, so the name has one meaning.
  const javaName = (line: string) => /([\w$]+)\s*;\s*$/.exec(line)?.[1];
  const own = new Set(language === "java" ? imports.map(javaName) : []);
  const kept = keptImports.filter((line) => imports.includes(line) || !own.has(javaName(line)));
  return { config: configuration, imports: [...new Set([...imports, ...kept])].join("\n"), configurationError, ready: configurationError === null,
    untranslated: [...untranslated], edit: written.edit, saveError: written.saveError };
}
