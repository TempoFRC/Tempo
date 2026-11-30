import { isTauri } from "../../platform/tauriBridge";
import { useProjectStore } from "../../workspace/projectStore";
import { useSettingsStore } from "../settings/settingsStore";
import { useRobotStore } from "../robot/robotStore";
import { useBindingsStore } from "../bindings/bindingsStore";
import { constantsBlocker } from "../robot/constantStore";

/** The workspace inputs generated robot code depends on; a write checks that none changed while it ran. */
export function syncContext(): readonly unknown[] {
  const projects = useProjectStore.getState();
  const settings = useSettingsStore.getState();
  return [projects.paths, projects.autos, useRobotStore.getState().config,
    useBindingsStore.getState().bindings, settings.codebaseDir, settings.codebaseFile, settings.defaultLang, settings.wpilibYear,
    settings.maxV, settings.maxA, settings.maxC, settings.autoPathLimits, settings.robotCode, settings.angularUnit];
}

/** Why robot code cannot be written now, or null. */
export function codeBlocker(): string | null {
  if (!isTauri()) return "Writing robot code requires the desktop app.";
  const constants = constantsBlocker();
  if (constants) return constants;
  const bindings = useBindingsStore.getState();
  if (bindings.replacementPending || bindings.recoveryRequired || bindings.migrationError) return "Workspace is not ready to sync.";
  return null;
}

let writes: Promise<unknown> = Promise.resolve();

/** Runs reads and writes of robot project files one at a time. */
export function withSourceLock<T>(operation: () => Promise<T>): Promise<T> {
  const next = writes.catch(() => {}).then(operation);
  writes = next;
  return next;
}
