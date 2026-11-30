// A robot project written before the setup file held only the config has a
// block of Tempo's in a team class: the config with the configure call, or a
// call to a setup class's `configure(...)`. This finds that block; the setup
// file is not written while Tempo still tracks one.
import { create } from "zustand";
import type { Lang } from "../../planner/types";
import { useSettingsStore } from "../settings/settingsStore";
import { inspectManagedSource } from "../sync/managedSource";
import { keyInProject, readTracking, type WrittenFiles } from "./writtenFiles";

/** The team file that still holds Tempo's old setup block. */
export interface OldSetup {
  root: string;
  path: string;
  /** the file's name, as messages show it. */
  name: string;
  /** the tracking record of the block; absent for a block the file marks with tempo:begin and tempo:end comments. */
  key?: string;
}

export const CONFIG_IDS: ReadonlySet<string> = new Set(["config-imports", "config-declaration", "config"]);

/** The old setup block Tempo tracks in a team file of the open project, in the current language. */
export function trackedOldSetup(tracking: WrittenFiles = readTracking()): OldSetup | null {
  const settings = useSettingsStore.getState();
  if (!settings.codebaseDir) return null;
  for (const [key, entry] of Object.entries(tracking)) {
    const [root, lang, path] = key.split("\n");
    if (path === undefined || lang !== settings.defaultLang || !entry.slices?.some((slice) => slice.id === "config")) continue;
    if (!keyInProject(key, settings.codebaseDir)) continue;
    return { root, path, name: path.split("/").at(-1)!, key };
  }
  return null;
}

/**
 * Whether a source file marks an old setup block with tempo:begin and
 * tempo:end comments: a config block that holds a configure call, or a call
 * to a setup class. A marked block that holds only the config is the current
 * form.
 */
export function hasMarkedSetup(source: string, lang: Lang): boolean {
  if (!/tempo:begin/.test(source)) return false;
  try {
    return inspectManagedSource(source, lang).some((region) => region.id === "config"
      && /\b(?:Tempo\s*\.|tempo\s*::\s*wpi\s*::|[A-Za-z_]\w*\s*(?:\.|::)\s*)\s*configure\s*\(/.test(region.body));
  } catch { return false; }
}

/** The file is the reason the setup file is not written: its block must be migrated first. */
export class OldSetupError extends Error {
  constructor(readonly old: OldSetup) {
    super(`${old.name} still has Tempo's old setup block.`);
    this.name = "OldSetupError";
  }
}

/** An old setup block the migration could not read, and what finishes the migration by hand. */
export interface UnreadSetup {
  /** the team file that holds the block. */
  root: string;
  path: string;
  name: string;
  /** the 1-based line that is not as Tempo wrote it, and what it holds, when one line can be named. */
  line?: number;
  text?: string;
  /** what about the block could not be read, as a sentence. */
  reason: string;
  /** the call to paste over the old block, with its imports. */
  call: string;
}

/** The migration that stopped because it could not read the old block; the setup file's card asks for the call to be pasted by hand. */
export const useSetupMigration = create<{ unread: UnreadSetup | null }>(() => ({ unread: null }));
