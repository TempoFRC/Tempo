// The class each team file declares around a config or waypoints block of
// Tempo's. Code that names the block's members from outside (the configure
// call naming the config, autos naming a waypoint) spells all of it: a C++
// class by its namespaces, a Java class by the package its file declares and
// the classes it is nested in. The block's home stores it (`CodeHome.holder`),
// so the names are right before the robot project is read again, and every
// read of the file brings the home up to date.
import type { Lang } from "../../planner/types";
import { isTauri } from "../../platform/tauriBridge";
import { useSettingsStore } from "../settings/settingsStore";
import { withSourceLock } from "../sync/codeSync";
import { readCodeFile } from "../sync/sourceFiles";
import { fileStem, sameFile, type Piece } from "./destinations";
import { blockHolder, type ConfigHolder, type MarkedBlock } from "./setupBlock";
import { fileLocation } from "./where";

/** A team file as a home or placement names it, with the class its block is in when one is known. */
export interface TeamFileAt { path: string; beside?: boolean; className?: string }

const pieceOf = (id: MarkedBlock): Piece => id === "config" ? "setup" : "poses";

export const sameHolder = (a: ConfigHolder | null | undefined, b: ConfigHolder | null | undefined): boolean =>
  JSON.stringify(a ?? null) === JSON.stringify(b ?? null);

/**
 * The class `source`, the team file `at`, declares around the block `id`. A
 * file that does not hold the block yet is read for the class named for it,
 * else the class the file is named for.
 */
export function readBlockHolder(lang: Lang, at: TeamFileAt, source: string, id: MarkedBlock): ConfigHolder | null {
  return blockHolder(source, lang, id, at.className ?? fileStem(at.path));
}

/**
 * Stores `holder` in the home of the block `id` when that home is the block
 * in the file `at` of the code folder `codebaseDir` and holds another.
 * A file that declares no class around the block leaves the home without one.
 */
export function keepBlockHolder(codebaseDir: string, lang: Lang, at: TeamFileAt, id: MarkedBlock, holder: ConfigHolder | null): void {
  const settings = useSettingsStore.getState();
  const piece = pieceOf(id);
  const home = settings.robotCode[lang].homes[piece];
  if (settings.codebaseDir !== codebaseDir || home?.kind !== "block" || !sameFile(home, at) || sameHolder(home.holder, holder)) return;
  const { holder: _old, ...rest } = home;
  settings.update({ robotCode: { ...settings.robotCode, [lang]: { ...settings.robotCode[lang],
    homes: { ...settings.robotCode[lang].homes, [piece]: holder ? { ...rest, holder } : rest } } } });
}

/** Reads the class `source` declares around the block `id` and stores it in the block's home (`keepBlockHolder`). */
export function noteBlockHolder(codebaseDir: string, lang: Lang, at: TeamFileAt, source: string, id: MarkedBlock): ConfigHolder | null {
  const holder = readBlockHolder(lang, at, source, id);
  keepBlockHolder(codebaseDir, lang, at, id, holder);
  return holder;
}

/**
 * Reads the file of each config or waypoints block home of the current
 * language and stores the class its block is in now, so a block cut and
 * pasted into another class is named by that class in the code generated
 * next. Every write runs it before it generates. A file that can't be read
 * leaves its home as it is, and settings changed while the files were read
 * are left alone. Returns the settings with the homes it changed, or null
 * when it changed none.
 */
export async function refreshHolders(): Promise<ReturnType<typeof useSettingsStore.getState> | null> {
  const settings = useSettingsStore.getState();
  const lang = settings.defaultLang, root = settings.codebaseDir;
  // a Python block is a function or constants of its module, in no class.
  if (!isTauri() || !root || lang === "python") return null;
  const read: { id: MarkedBlock; at: TeamFileAt; source: string }[] = [];
  for (const id of ["config", "poses"] as const) {
    const home = settings.robotCode[lang].homes[pieceOf(id)];
    if (home?.kind !== "block") continue;
    const location = fileLocation(root, lang, home);
    const source: unknown = await withSourceLock(() => readCodeFile(location.root, location.path)).catch(() => null);
    if (typeof source === "string") read.push({ id, at: { path: home.path, beside: home.beside, className: home.holder?.classes.at(-1) }, source });
  }
  if (useSettingsStore.getState() !== settings) return null;
  for (const { id, at, source } of read) noteBlockHolder(root, lang, at, source, id);
  const now = useSettingsStore.getState();
  return now === settings ? null : now;
}
