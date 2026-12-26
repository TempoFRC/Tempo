import { useState } from "react";
import { useWorkspaceActivity, workspaceGeneration } from "../../workspace/activity";
import { useProjectStore } from "../../workspace/projectStore";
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
type FolderScope = {
  realm: number; revision: number; root: string; lang: ReturnType<typeof useSettingsStore.getState>["defaultLang"];
};

function scope(): FolderScope {
  const { codebaseDir: root, defaultLang: lang } = useSettingsStore.getState();
  return { realm: workspaceGeneration(), revision: useProjectStore.getState().generation, root, lang };
}

function current(from: FolderScope): boolean {
  const now = scope();
  return from.realm === now.realm && from.revision === now.revision && from.root === now.root && from.lang === now.lang;
}

export function useRobotFolderPicker() {
  useWorkspaceActivity();
  useProjectStore((state) => state.generation);
  useSettingsStore((state) => state.codebaseDir);
  useSettingsStore((state) => state.defaultLang);
  const [reading, setReading] = useState<FolderScope | null>(null);
  const [problem, setProblem] = useState<{ from: FolderScope; text: string } | null>(null);
  const [foundChoices, setChoices] = useState<{ from: FolderScope; projects: RobotProject[] } | null>(null);
  const choose = (from: FolderScope, project: RobotProject) => {
    if (!current(from)) return;
    setChoices(null);
    useSettingsStore.getState().update({ codebaseDir: project.codeDir, defaultLang: project.lang });
    void adoptProjectYear(project.codeDir).catch(() => undefined);
  };
  const browse = async () => {
    const from = scope();
    setReading(from); setProblem(null); setChoices(null);
    try {
      const picked = await pickProjectPath(true, from.root);
      if (picked === null || !current(from)) return;
      const found = await resolveRobotFolder(picked, desktopFolderLister, from.lang);
      if (!current(from)) return;
      if ("error" in found) setProblem({ from, text: found.error });
      else if ("choices" in found) setChoices({ from, projects: found.choices });
      else choose(from, found.project);
    } catch (cause) {
      if (current(from)) setProblem({ from, text: cause instanceof Error ? cause.message : String(cause) });
    } finally { setReading((pending) => pending === from ? null : pending); }
  };
  return { busy: !!reading && current(reading),
    error: problem && current(problem.from) ? problem.text : null,
    choices: foundChoices && current(foundChoices.from) ? foundChoices : null, browse, choose };
}
