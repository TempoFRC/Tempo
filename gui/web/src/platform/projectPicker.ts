import { invoke, isTauri } from "./tauriBridge";
import { practiceRealm, workspaceWritable } from "../workspace/activity";
import { pickPracticeFolder } from "../tutorial/practiceProject";

/** Robot project folders and files are picked through the desktop app; the browser build has none. */
export function canPickProjectPaths(): boolean {
  if (practiceRealm()) return isTauri();
  return workspaceWritable() && isTauri();
}

export async function pickProjectPath(directory: boolean, codebaseDir: string): Promise<string | null> {
  // a desktop lesson picks only inside the practice project it created.
  if (practiceRealm()) return directory && isTauri() ? pickPracticeFolder() : null;
  if (!workspaceWritable() || !isTauri()) return null;
  return invoke<string | null>("pick_codebase_path", { directory, codebaseDir });
}
