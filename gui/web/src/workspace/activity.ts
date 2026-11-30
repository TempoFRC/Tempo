import { useSyncExternalStore } from "react";

type Activity = "workspace" | "suspended" | "practice";
let activity: Activity = "workspace";
let generation = 0;
/** The practice robot project a desktop lesson writes into; null outside that lesson. */
let practiceFolder: string | null = null;
const listeners = new Set<() => void>();

/** Each realm owns its activity. Practice never hydrates or persists a workspace. */
export function setWorkspaceActivity(next: Activity): void {
  activity = next;
  if (next !== "practice") practiceFolder = null;
  generation++;
  listeners.forEach((listener) => listener());
}

/** Robot files are reachable in practice only through the folder a lesson made for them. */
export function setPracticeFolder(folder: string | null): void {
  if (folder !== null && activity !== "practice") throw new Error("A practice folder requires a practice realm.");
  practiceFolder = folder;
  generation++;
  listeners.forEach((listener) => listener());
}

export const workspaceWritable = () => activity === "workspace";
export const workspaceGeneration = () => generation;
export const workspaceCurrent = (value: number) => workspaceWritable() && generation === value;
export const practiceRealm = () => activity === "practice";
export const currentPracticeFolder = () => activity === "practice" ? practiceFolder : null;
/** Robot code reads and writes run in the workspace, or in practice against its practice folder. */
export const robotFilesWritable = () => workspaceWritable() || currentPracticeFolder() !== null;
export const robotFilesCurrent = (value: number) => robotFilesWritable() && generation === value;

const subscribe = (listener: () => void) => {
  listeners.add(listener);
  return () => { listeners.delete(listener); };
};
export function useWorkspaceActivity(): Activity {
  return useSyncExternalStore(subscribe, () => activity);
}
export function useRobotFilesWritable(): boolean {
  return useSyncExternalStore(subscribe, robotFilesWritable);
}
