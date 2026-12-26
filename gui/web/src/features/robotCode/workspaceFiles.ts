import { errorText, type QuantityText } from "../../units/measurements";
import { useSettingsStore } from "../settings/settingsStore";
import { useRobotStore } from "../robot/robotStore";
import { pathLimitsForCode } from "../robot/defaultLimits";
import { activePackOrigin } from "../packs/packStore";
import { sortedPoses, usePoseStore } from "../poses/poseStore";
import { autosFileCode } from "../sync/syncPayload";
import type { CodeDestinations } from "./destinations";
import type { CodeSpelling } from "../robot/code/robotSetupCode";
import { copyPieces, robotProjectFiles, type CodePiece, type RobotCodeFile } from "./projectFiles";
import { configSpelling } from "./writtenFiles";

/**
 * The generated robot code as the workspace makes it now: `files`, the pieces
 * that have a file, as Tempo writes them, and `pieces`, every piece as it is
 * shown to copy. An auto that cannot be generated leaves the autos not ready
 * and reports why; homes that can't be written leave no files.
 * `destinations`: the homes to generate for in place of the stored ones, as
 * when a piece is about to get a home. `spelling`: how the config's file is
 * spelled, for a file Tempo doesn't track yet.
 */
export function workspaceRobotFiles(destinations?: CodeDestinations, spelling?: CodeSpelling): { files: RobotCodeFile[]; pieces: CodePiece[]; error: QuantityText | null } {
  const settings = useSettingsStore.getState();
  const lang = settings.defaultLang;
  const robot = useRobotStore.getState().config;
  let payload = { imports: "", body: "" }, error: QuantityText | null = null;
  try { payload = autosFileCode(lang); }
  catch (cause) { error = errorText(cause); }
  const poses = sortedPoses(usePoseStore.getState().poses);
  const limits = pathLimitsForCode(settings, robot);
  const format = { angleUnit: settings.angularUnit, origin: activePackOrigin() };
  let files: RobotCodeFile[] = [];
  const autosError = error;
  try { files = robotProjectFiles(robot, lang, settings.wpilibYear, destinations ?? settings.robotCode[lang], payload, poses, limits, format, spelling ?? configSpelling(destinations)); }
  catch (cause) { error = errorText(cause); }
  let pieces: CodePiece[] = [];
  try { pieces = copyPieces(files, robot, lang, settings.wpilibYear, payload, poses, limits, format); }
  catch (cause) { error ??= errorText(cause); }
  if (autosError) for (const entry of [...files, ...pieces]) if (entry.id === "autos") entry.ready = false;
  return { files, pieces, error };
}
