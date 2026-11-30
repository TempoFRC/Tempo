import type { Lang } from "../../planner/types";
import { readPreference } from "../../workspace/preferences";
import { validPlainSlices } from "../sync/plainSource";
import { addSyncNotices, LEGACY_KEY, LEGACY_KIND_FILES, reloadLiveUpdates, saveLiveUpdates, useCodeSyncStore, type FileSyncs } from "../sync/syncStore";
import { validRelativeSource } from "./destinations";
import { legacyLiveScope, legacyPlace, type LegacySettings } from "./homeMigration";
import { sourceLocation } from "./where";
import { readTracking, saveTracking, trackingKey } from "./writtenFiles";

const record = (value: unknown): value is Record<string, unknown> =>
  value !== null && typeof value === "object" && !Array.isArray(value);

/**
 * Moves Code sync connections that kept their own source locations onto the
 * destinations `tempo.settings.v2` stored, which `homesFromLegacy` then turns
 * into homes. A connected autos file in the robot folder becomes the
 * autos destination, the blocks a connection tracked become what Tempo wrote
 * there, and a connection with Live update on keeps it on for the current
 * folder and language. When Robot Code already writes a different autos file,
 * Robot Code's destination stays and a notice names the file no longer
 * written. Connections in another folder keep only their tracked blocks, so
 * that folder's files stay protected. Source files are not touched; the caller
 * forgets the old connections once the settings are saved.
 */
export function migrateCodeSyncConnections(robotCode: LegacySettings, root: string, language: Lang): { robotCode: LegacySettings; migrated: boolean } {
  let raw: unknown;
  try { raw = JSON.parse(readPreference(LEGACY_KEY) ?? "null"); } catch { raw = null; }
  if (!record(raw)) return { robotCode, migrated: false };
  const result = structuredClone(robotCode);
  const tracking = readTracking();
  const writtenBefore = new Set(Object.keys(tracking));
  const notices: string[] = [];
  const live: FileSyncs = { ...useCodeSyncStore.getState().live };
  const kept: Partial<Record<keyof typeof LEGACY_KIND_FILES, { enabled: boolean; backupPath?: string }>> = {};
  for (const kind of ["autos", "config"] as const) {
    const target = raw[kind];
    if (!record(target) || typeof target.root !== "string" || !target.root || typeof target.path !== "string"
      || !validRelativeSource(target.path) || (target.language !== "java" && target.language !== "python" && target.language !== "cpp")) continue;
    const lang = target.language;
    const tracked = validPlainSlices(target.slices);
    if (tracked) {
      const location = sourceLocation(target.root, lang, target.path);
      tracking[trackingKey(location.root, lang, location.path)] ??= { slices: target.slices as never };
    }
    if (target.root !== root) continue;
    // a robot configuration connection keeps its tracked block, which the setup migration replaces with the configure call.
    if (kind === "autos") {
      const destinations = result[lang];
      const current = legacyPlace("autos", lang, destinations).path;
      const location = sourceLocation(root, lang, current);
      if (current === target.path) { /* Robot Code already writes the connected file. */ }
      else if (writtenBefore.has(trackingKey(location.root, lang, location.path))) {
        notices.push(`Live update no longer writes ${target.path}. Paths and autos go to ${current}, set on the Robot Code page; Tempo's code left in ${target.path} can be removed.`);
      } else destinations.files = { ...destinations.files, autos: target.path };
    }
    if (lang === language) {
      kept[kind] = { enabled: tracked && target.enabled === true,
        ...(typeof target.backupPath === "string" ? { backupPath: target.backupPath } : {}) };
    }
  }
  saveTracking(tracking);
  for (const kind of ["autos", "config"] as const) {
    const entry = kept[kind];
    if (!entry) continue;
    for (const id of LEGACY_KIND_FILES[kind]) live[id] ??= { ...entry, scope: legacyLiveScope(root, language, result[language]) };
  }
  saveLiveUpdates({ master: useCodeSyncStore.getState().master, files: live });
  reloadLiveUpdates();
  addSyncNotices(notices);
  return { robotCode: result, migrated: true };
}
