import { DEFAULT_ROBOT, type RobotConfig } from "../../features/robot/robotStore";
import { robotSetupCode } from "../../features/robot/code/robotSetupCode";
import { importedPathLimits, pathLimitsForCode, type DefaultPathLimits } from "../../features/robot/defaultLimits";
import { discoverRobotConfig } from "../../features/sync/configSource";

export type L = "java" | "python" | "cpp";
export const base: DefaultPathLimits = { maxV: 4, maxA: 3, maxC: 5, autoPathLimits: true };

/** a chain in the language's declaration form. */
export function file(lang: L, calls: string[]): string {
  const body = calls.map((call) => `    ${call}`).join("\n");
  if (lang === "java") return `public final class TempoSetup {\n    public static final TempoConfig CONFIG = new TempoConfig()\n${body.replace(/^/gm, "    ")};\n}\n`;
  if (lang === "python") return `CONFIG = (TempoConfig()\n${body})\n`;
  return `inline const tempo::TempoConfig kConfig = tempo::TempoConfig{}\n${body};\n`;
}

export interface Session { cfg: RobotConfig; limits: DefaultPathLimits; lang: L; year: "2026" | "2027"; /** the user changed the year since the file was read. */ respell?: boolean }

export function read(text: string, lang: L, current: RobotConfig = structuredClone(DEFAULT_ROBOT), constants?: Record<string, number>, limits: DefaultPathLimits = base, year: "2026" | "2027" = "2026"): Session {
  const found = discoverRobotConfig(text, lang, current, constants)!;
  return { cfg: found.config, limits: importedPathLimits(found.defaults, limits, found.config, found.heldLimits), lang, year };
}

export const write = (s: Session) => robotSetupCode(s.cfg, s.lang, s.year, pathLimitsForCode(s.limits, s.cfg), { respell: s.respell });
export const edit = (s: Session, patch: Partial<RobotConfig> | ((c: RobotConfig) => RobotConfig)): Session =>
  ({ ...s, cfg: typeof patch === "function" ? patch(structuredClone(s.cfg)) : { ...structuredClone(s.cfg), ...patch } });
/** the chain as a file holds it, written then read again. */
export const cycle = (s: Session, constants?: Record<string, number>): Session => {
  const text = write(s).config;
  return read(text, s.lang, s.cfg, constants, s.limits, s.year);
};
export const M = {
  java: ".withModule(SDS.MK4i(L3, DCMotor.getKrakenX60Foc(1), 60))",
  python: ".with_module(SwerveModules.SDS.MK4i(SwerveModules.SdsMk4iGear.L3, DCMotor.krakenX60FOC(1), 60))",
  cpp: ".with_module(tempo::SwerveModules::SDS::MK4i(tempo::SwerveModules::SdsMk4iGear::L3, tempo::DcMotor::kraken_x60_foc(), 60.0))",
} as const;
export const O = {
  java: ".withModuleOffsets(new Translation2d(0.279, 0.279), new Translation2d(0.279, -0.279), new Translation2d(-0.279, 0.279), new Translation2d(-0.279, -0.279))",
  python: ".with_module_offsets((0.279, 0.279), (0.279, -0.279), (-0.279, 0.279), (-0.279, -0.279))",
  cpp: ".with_module_offsets({{0.279, 0.279}, {0.279, -0.279}, {-0.279, 0.279}, {-0.279, -0.279}})",
} as const;
export const mass = (l: L, v: string | number) => l === "java" ? `.withMass(${v})` : `.with_mass(${v})`;
export const frame = (l: L, v = "0.66, 0.66") => l === "java" ? `.withFrame(${v})` : `.with_frame(${v})`;
export const swerve = (l: L, ...extra: string[]) => [M[l], O[l], mass(l, 54), frame(l), ...extra];
