import { importsFor } from "../../features/sync/sourceImports";
import type { RobotConfig } from "../../features/robot/robotStore";
import type { KeptCall } from "../../features/robot/tuning";

/** The Remove button on the Robot screen's kept code: RobotTuning.tsx withoutKept, which is not exported. */
export function withoutKept(config: RobotConfig, lang: "java" | "python" | "cpp", call: KeptCall): RobotConfig {
  const source = config.keptCode?.[lang];
  if (!source) return config;
  const calls = source.calls.filter((entry) => entry !== call);
  const keptCode = { ...config.keptCode };
  if (calls.length) {
    const text = calls.filter((entry) => entry.name).map((entry) => entry.text).join("\n");
    keptCode[lang] = { calls, imports: importsFor(text, source.imports.join("\n"), lang).filter((line) => source.imports.includes(line)) };
  } else delete keptCode[lang];
  const next = { ...config };
  if (Object.keys(keptCode).length) next.keptCode = keptCode; else delete next.keptCode;
  return next;
}
