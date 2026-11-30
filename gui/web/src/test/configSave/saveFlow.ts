import { pathLimitsForCode } from "../../features/robot/defaultLimits";
import { robotSetupCode } from "../../features/robot/code/robotSetupCode";
import { checkConfigSave } from "../../features/robotCode/configGuard";
import { editedSetupFile } from "../../features/robotCode/setupEdit";
import { DEFAULT_ROBOT, type RobotConfig } from "../../features/robot/robotStore";
import { edit, read, type L, type Session } from "./harness";

export interface Saved { s: Session; after: string | null; refused: string | null; statement: string; saveError: string | null | undefined }

/** One save as projectSync runs it for a whole file: read, edit, generate, splice, guard. */
export function save(source: string, lang: L, patch: Partial<RobotConfig> | ((c: RobotConfig) => RobotConfig), options: { year?: "2026" | "2027"; start?: RobotConfig; constants?: Record<string, number>; written?: string } = {}): Saved {
  const year = options.year ?? "2026";
  const first = read(source, lang, options.start ?? structuredClone(DEFAULT_ROBOT), options.constants);
  const s = edit(first, patch);
  const limits = pathLimitsForCode(s.limits, s.cfg);
  const made = robotSetupCode(s.cfg, lang, year, limits);
  const after = editedSetupFile(source, lang, year, made.config, made.imports, options.written, made.edit ? made.edit.inserted : null);
  let refused: string | null = null;
  if (after === null) refused = "no single statement";
  else {
    try { checkConfigSave({ file: "Setup", lang, year, config: s.cfg, limits, before: source, after, block: false, edit: made.edit }); }
    catch (error) { refused = error instanceof Error ? error.message : String(error); }
  }
  return { s, after, refused, statement: made.config, saveError: made.saveError };
}

export const java = (calls: string[], head = "import com.tempo.config.*;\n\n") => `${head}public final class TempoSetup {\n    public static final TempoConfig CONFIG = new TempoConfig()\n${calls.map((call) => `        ${call}`).join("\n")};\n}\n`;
export const python = (calls: string[], head = "from tempo import TempoConfig\n\n") => `${head}CONFIG = (TempoConfig()\n${calls.map((call) => `    ${call}`).join("\n")})\n`;
export const cpp = (calls: string[], head = "#include <tempo/TempoConfig.h>\n\n") => `${head}inline const tempo::TempoConfig kConfig = tempo::TempoConfig{}\n${calls.map((call) => `    ${call}`).join("\n")};\n`;
