// Destinations as they were stored before pieces had homes: a package and a
// class name per piece, from which each file's name and folder were spelled.
// On load they become homes for the files Tempo wrote or a team connected, so
// a project keeps writing the files it has; nothing on disk is rewritten.
import type { Lang } from "../../planner/types";
import { robotProjectRoot } from "../bindings/codeImport";
import type { FileSyncs } from "../sync/syncStore";
import {
  defaultDestinations, homeClassName, PIECES, validRelativeSource,
  type CodeDestinations, type CodeHome, type Piece, type RobotCodeSettings,
} from "./destinations";
import { sourceLocation } from "./where";
import { wrotePiece, type WrittenFile, type WrittenFiles } from "./writtenFiles";

/** One language's destinations as `tempo.settings.v2` stored them. */
export interface LegacyDestinations {
  packageName: string;
  setupClass: string;
  autosClass: string;
  posesClass: string;
  /** files named by path: a class of the team's for the config or the autos, or a waypoints file. */
  files?: Partial<Record<Piece, string>>;
  chooser?: false;
}
export type LegacySettings = Record<Lang, LegacyDestinations>;

const LEGACY_DEFAULTS: LegacyDestinations = { packageName: "", setupClass: "TempoSetup", autosClass: "TempoPaths", posesClass: "FieldPoses" };

const record = (value: unknown): Record<string, unknown> =>
  value !== null && typeof value === "object" && !Array.isArray(value) ? value as Record<string, unknown> : {};

const withinPackage = (name: string, packageName: string) =>
  packageName && name.startsWith(`${packageName}.`) ? name.slice(packageName.length + 1) : name;

/**
 * Stored legacy destinations with the defaults they were read with. Before
 * destinations were stored at all, a connected autos file was named by
 * `legacyFile` or by the autos connection of `legacyTargets`.
 */
export function legacySettings(value: unknown, language: Lang, legacyFile = "", legacyTargets?: unknown): LegacySettings {
  const result: LegacySettings = { java: { ...LEGACY_DEFAULTS, packageName: "frc.robot" }, python: { ...LEGACY_DEFAULTS }, cpp: { ...LEGACY_DEFAULTS } };
  const saved = record(value);
  for (const lang of ["java", "python", "cpp"] as const) {
    const source = record(saved[lang]);
    for (const key of ["packageName", "setupClass", "autosClass", "posesClass"] as const) {
      if (typeof source[key] === "string") result[lang][key] = source[key];
    }
    for (const key of ["setupClass", "autosClass", "posesClass"] as const) {
      result[lang][key] = withinPackage(result[lang][key], result[lang].packageName);
    }
    if (source.chooser === false) result[lang].chooser = false;
    const files = record(source.files);
    for (const key of PIECES) {
      if (typeof files[key] === "string" && validRelativeSource(files[key])) (result[lang].files ??= {})[key] = files[key];
    }
  }
  if (Object.keys(saved).length) return result;
  const target = record(record(legacyTargets).autos);
  const lang = target.language === "java" || target.language === "python" || target.language === "cpp" ? target.language : language;
  const file = typeof target.path === "string" ? target.path : legacyFile;
  if (file && validRelativeSource(file)) {
    result[lang].autosClass = withinPackage(file.replace(/\.(?:java|py|cpp|cc|cxx|h|hpp|hh)$/, "").replaceAll("/", "."), result[lang].packageName);
    (result[lang].files ??= {}).autos = file;
  }
  return result;
}

/** Where legacy destinations put a piece, and what the file declared. */
export interface LegacyPlace {
  path: string;
  /** Tempo wrote every line of the file; false for a block in a class of the team's. */
  whole: boolean;
  /** the file was named by path in `files`, or the autos went into RobotContainer. */
  connected: boolean;
  className: string;
  packageName: string;
}

/** The file legacy destinations spelled for a piece: its package as folders, its class as the name. */
export function legacyPlace(piece: Piece, lang: Lang, legacy: LegacyDestinations): LegacyPlace {
  const parts = (legacy[`${piece}Class`] || "RobotContainer").split(".");
  const className = parts.pop()!;
  const packageName = [...legacy.packageName.split(".").filter(Boolean), ...parts].join(".");
  const named = legacy.files?.[piece];
  const whole = piece === "poses" || (piece === "setup" ? !named : !!legacy.autosClass && !named);
  if (named) return { path: named, whole, connected: true, className: named.split("/").at(-1)!.replace(/\.[^.]+$/, ""), packageName: "" };
  const basename = lang === "python" && piece !== "poses"
    ? className.replace(/([a-z0-9])([A-Z])/g, "$1_$2").toLowerCase().replace(/^robot_container$/, "robotcontainer") : className;
  const extension = lang === "java" ? ".java" : lang === "python" ? ".py" : whole ? ".h" : ".cpp";
  const path = [legacy.packageName.replaceAll(".", "/"), ...parts, basename + extension].filter(Boolean).join("/");
  return { path, whole, connected: !whole, className, packageName };
}

/** What a migration reads beside the stored destinations. */
export interface MigrationContext {
  codebaseDir: string;
  /** the language the stored Live update entries were for. */
  lang: Lang;
  /** `tempo.robotCodeWrites.v1`: what Tempo wrote, keyed by code folder, language and path. */
  local: WrittenFiles;
  /** `tempo.codeTracking.v1`: the same kept with the workspace, keyed by language and path in the robot project. */
  workspace: WrittenFiles;
  /** the pieces `tempo.codeSync.v3` stored as stopped by hand (`storedStopped`). */
  stopped: readonly string[];
}

const slashes = (path: string) => path.replace(/\\/g, "/").replace(/\/+$/, "");

/** The record that shows Tempo wrote this piece to the file at `path` of the code folder, from this computer's or the workspace's. */
export function legacyRecord(piece: Piece, lang: Lang, path: string, context: MigrationContext): WrittenFile | undefined {
  const location = sourceLocation(context.codebaseDir, lang, path);
  const absolute = `${location.root}\n${lang}\n${location.path}`;
  const base = context.codebaseDir ? slashes(robotProjectRoot(context.codebaseDir)) : null;
  const file = `${slashes(location.root)}/${location.path}`;
  const relative = base !== null && file.startsWith(`${base}/`) ? `${lang}\n${file.slice(base.length + 1)}` : null;
  return [context.local[absolute], context.workspace[absolute], relative === null ? undefined : context.workspace[relative]]
    .find((entry) => wrotePiece(entry, piece));
}

/**
 * Legacy destinations as homes. A piece gets the file its destination
 * spelled when a team named that file by path, or when a record shows Tempo
 * wrote the piece there; a destination nothing was written to was only a
 * default, and its piece starts with no file. A piece stopped by hand stays
 * without one. A whole file keeps the package or namespace and the class
 * legacy destinations gave it, so its next write changes nothing. A block
 * home names its file alone; the class the block is in is read from the
 * file afterwards (`readBlockClasses`).
 */
export function homesFromLegacy(legacy: LegacySettings, context: MigrationContext): RobotCodeSettings {
  const result = defaultDestinations();
  for (const lang of ["java", "python", "cpp"] as const) {
    const destinations: CodeDestinations = result[lang];
    for (const piece of PIECES) {
      const place = legacyPlace(piece, lang, legacy[lang]);
      if (!validRelativeSource(place.path)) continue;
      if (lang === context.lang && context.stopped.includes(piece)) continue;
      if (!legacy[lang].files?.[piece] && !legacyRecord(piece, lang, place.path, context)) continue;
      const home: CodeHome = { path: place.path, kind: place.whole ? "file" : "block" };
      if (place.whole && !place.connected) {
        const scope = lang === "java" || lang === "cpp" ? place.packageName : "";
        if (scope) home.scope = scope;
        if (homeClassName(piece, lang, home) !== place.className && !(lang === "python" && piece !== "autos")) home.className = place.className;
      }
      destinations.homes[piece] = home;
    }
    if (legacy[lang].chooser === false) destinations.chooser = false;
  }
  return result;
}

/** The scope Live update kept for a file under legacy destinations, as `tempo.codeSync.v3` stored it. */
export function legacyLiveScope(root: string, lang: Lang, legacy: LegacyDestinations): string {
  const { packageName, setupClass, autosClass, posesClass, files } = legacy;
  return JSON.stringify([root, lang, packageName, setupClass, autosClass, posesClass, files?.autos ?? null, files?.poses ?? null, files?.setup ?? null]);
}

const LEGACY_SCOPE_PARTS: Record<Piece, readonly number[]> = { autos: [0, 1, 2, 4, 6], poses: [0, 1, 2, 5, 7], setup: [0, 1, 2, 3, 8] };

/**
 * Live update entries with the scope of each file that legacy destinations
 * still placed where it was turned on rewritten as `scope`, the scope of the
 * homes they became, so the upgrade does not pause it.
 */
export function migrateLiveScopes(live: FileSyncs, legacyScope: string, scope: string): FileSyncs {
  const now: unknown[] = JSON.parse(legacyScope);
  const result: FileSyncs = { ...live };
  for (const piece of PIECES) {
    const entry = live[piece];
    if (!entry) continue;
    let before: unknown;
    try { before = JSON.parse(entry.scope); } catch { continue; }
    if (!Array.isArray(before) || before.length !== now.length) continue;
    if (LEGACY_SCOPE_PARTS[piece].every((index) => JSON.stringify(before[index]) === JSON.stringify(now[index]))) result[piece] = { ...entry, scope };
  }
  return result;
}
