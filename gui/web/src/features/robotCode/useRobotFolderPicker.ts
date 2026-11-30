import { useState } from "react";
import { pickProjectPath } from "../../platform/projectPicker";
import { useSettingsStore } from "../settings/settingsStore";
import { desktopFolderLister, resolveRobotFolder, type RobotProject } from "./robotFolder";
import { adoptProjectYear } from "./projectFacts";

/**
 * Choosing the robot project: the picked folder, or a folder that holds it,
 * resolves to the project's code folder and language, and the WPILib year
 * follows the project's GradleRIO or RobotPy version. A folder holding
 * several projects offers them as `choices`.
 */
export function useRobotFolderPicker() {
  const [busy, setBusy] = useState(false);
  const [error, setError] = useState<string | null>(null);
  const [choices, setChoices] = useState<{ from: string; projects: RobotProject[] } | null>(null);
  const choose = (from: string, project: RobotProject) => {
    setChoices(null);
    const current = useSettingsStore.getState();
    if (current.codebaseDir !== from) return;
    current.update({ codebaseDir: project.codeDir, defaultLang: project.lang });
    void adoptProjectYear(project.codeDir).catch(() => undefined);
  };
  const browse = async () => {
    setBusy(true); setError(null); setChoices(null);
    const initial = useSettingsStore.getState();
    try {
      const picked = await pickProjectPath(true, initial.codebaseDir);
      if (picked === null || initial.codebaseDir !== useSettingsStore.getState().codebaseDir) return;
      const found = await resolveRobotFolder(picked, desktopFolderLister, initial.defaultLang);
      if ("error" in found) setError(found.error);
      else if ("choices" in found) setChoices({ from: initial.codebaseDir, projects: found.choices });
      else choose(initial.codebaseDir, found.project);
    } catch (cause) { setError(cause instanceof Error ? cause.message : String(cause)); }
    finally { setBusy(false); }
  };
  return { busy, error, choices, browse, choose };
}
