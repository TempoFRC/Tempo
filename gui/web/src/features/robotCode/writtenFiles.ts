// What Tempo last wrote to each Robot Code destination. Writes compare a file
// against it before replacing anything, and read-back imports the difference
// when the file was edited outside Tempo. It is kept on this computer, or with
// the workspace when New code tracking is on, so it travels with a workspace
// export.
import { create } from "zustand";
import { readPreference, writePreference } from "../../workspace/preferences";
import { loadPersisted, save } from "../../workspace/persist";
import { practiceRealm } from "../../workspace/activity";
import { validAnchor, validPlainSlices, type BlockAnchor, type PlainSlice } from "../sync/plainSource";
import { useSettingsStore } from "../settings/settingsStore";
import { robotProjectRoot } from "../bindings/codeImport";
import type { WpilibYear } from "../../code/wpilibNames";
import type { Lang } from "../../planner/types";
import type { CodeSpelling } from "../robot/code/robotSetupCode";
import { fileYears } from "../robot/code/yearSpelling";
import { fileLocation, placement, sourceLocation } from "./where";
import type { RobotCodeFile } from "./projectFiles";
import type { CodeDestinations, Piece } from "./destinations";

/** where tracking lives with New code tracking off: this computer's preferences. */
export const LOCAL_TRACKING_KEY = "tempo.robotCodeWrites.v1";
/** where tracking lives with New code tracking on: the workspace. */
export const WORKSPACE_TRACKING_KEY = "tempo.codeTracking.v1";
export const WORKSPACE_TRACKING_FILE = "tempo-code-tracking-v1.json";

/**
 * What Tempo last wrote to a file: a whole file's text, or the blocks it keeps
 * in a team file. A team file can hold a block of each piece, and each
 * piece's part of the record is read and replaced on its own (`pieceRecord`).
 */
export interface WrittenFile {
  text?: string;
  slices?: PlainSlice[];
  /** the robot config block Tempo last wrote or read between its markers in a class of the team's. */
  block?: string;
  /** the waypoints block Tempo last wrote between its markers in a class of the team's. */
  poses?: string;
  /** each path and auto definition's statement as Tempo generated it, parsed back to tell whether Tempo changed it since. */
  generated?: Record<string, string>;
  /** the robot setup Tempo generated for this file, compared with the workspace's to tell whether Tempo changed it since. */
  setup?: string;
  /** the setup imports Tempo last wrote to this file; a write replaces them while they still stand as written. */
  setupImports?: string;
  /** the GUI's WPILib year when the config in this file was last read or written. */
  year?: WpilibYear;
  /** the WPILib years the file's names were spelled for then. */
  spelled?: WpilibYear[];
  /** the year the user changed away from since then: the next write respells the config from it. */
  respellFrom?: WpilibYear;
  /** which path each Composer symbol in the file stood for when Tempo wrote it. */
  pathLinks?: { id: string; symbol: string }[];
  /** which waypoint each constant in the file stood for when Tempo wrote it, or read it back. */
  poseLinks?: { id: string; name: string }[];
  /**
   * The spot chosen in Place for Tempo's main block, which the next write
   * moves it to. Before the first write it is where that write places it.
   * Kept with New code tracking on only.
   */
  place?: BlockAnchor;
  /**
   * The autos blocks Tempo wrote into a team file and left there when Stop
   * writing took the autos' file away. Tempo writes none of it; adding the
   * autos to the file again finds the blocks by it and takes them over.
   */
  left?: LeftAutos;
}

/** The autos' part of a team file's record, as it was when Tempo stopped writing the autos there. */
export interface LeftAutos { slices: PlainSlice[]; generated?: Record<string, string>; pathLinks?: { id: string; symbol: string }[] }

export type WrittenFiles = Record<string, WrittenFile>;

/**
 * This computer's key for a file: the code folder (or the C++ include
 * folder's parent), the language and the path in that folder. The workspace
 * keys a file by its language and its path in the robot project instead, so
 * the record holds no absolute path and fits the project wherever it is.
 */
export const trackingKey = (root: string, lang: string, path: string) => `${root}\n${lang}\n${path}`;

/** where a robot code file sits in the project in the current language, with its tracking key. */
export function trackedLocation(file: RobotCodeFile) {
  const lang = useSettingsStore.getState().defaultLang;
  const location = fileLocation(useSettingsStore.getState().codebaseDir, lang, file.destination);
  return { ...location, lang, key: trackingKey(location.root, lang, location.path) };
}

/** a robot code file's name, the last part of its destination. */
export const destinationName = (file: RobotCodeFile) => file.destination.file;

/** Whether a record holds what Tempo wrote, beyond a spot chosen for the first write. */
export const hasWritten = (entry: WrittenFile | undefined): entry is WrittenFile => !!entry
  && (entry.text !== undefined || !!entry.slices || entry.block !== undefined || entry.poses !== undefined);

/**
 * Whether a record shows Tempo wrote `piece` to its file. A team file's
 * record can hold blocks of several pieces, and the slices of a file that
 * held the old setup block are not autos: the autos are there only when a
 * slice is one of theirs.
 */
export function wrotePiece(entry: WrittenFile | undefined, piece: Piece): boolean {
  if (!entry) return false;
  if (entry.text !== undefined) return true;
  return piece === "autos" ? !!entry.slices?.some((slice) => slice.id.startsWith("autos")) : piece === "setup" ? entry.block !== undefined : entry.poses !== undefined;
}

/** The fields of a team file's record that each piece's block keeps. */
const PIECE_FIELDS: Record<Piece, readonly (keyof WrittenFile)[]> = {
  autos: ["slices", "generated", "pathLinks", "place"], setup: ["block", "setup", "setupImports", "year", "spelled", "respellFrom"], poses: ["poses", "poseLinks"],
};

/** One piece's part of a file's record. A whole file holds one piece, so its record is that piece's. */
export function pieceRecord(entry: WrittenFile | undefined, piece: Piece): WrittenFile | undefined {
  if (!entry || entry.text !== undefined) return entry;
  const part = Object.fromEntries(PIECE_FIELDS[piece].flatMap((field) => entry[field] !== undefined ? [[field, entry[field]]] : [])) as WrittenFile;
  return Object.keys(part).length ? part : undefined;
}

/** A file's record without one piece's part; undefined when nothing is left. */
export function withoutPiece(entry: WrittenFile | undefined, piece: Piece): WrittenFile | undefined {
  if (!entry || entry.text !== undefined) return undefined;
  const rest = Object.fromEntries(Object.entries(entry).filter(([field]) => !PIECE_FIELDS[piece].includes(field as keyof WrittenFile))) as WrittenFile;
  // an old setup block is tracked among the slices; it stays until its migration, whatever happens to the autos.
  const setup = piece === "autos" ? entry.slices?.filter((slice) => !slice.id.startsWith("autos")) : undefined;
  if (setup?.length) rest.slices = setup;
  return Object.keys(rest).length ? rest : undefined;
}

/**
 * A file's record with one piece's part replaced by `part`; a whole file's
 * record replaces everything. Autos written to the file replace what was
 * left behind there.
 */
export function withPiece(entry: WrittenFile | undefined, piece: Piece, part: WrittenFile): WrittenFile {
  if (part.text !== undefined) return part;
  const { left, ...rest } = withoutPiece(entry, piece) ?? {};
  return { ...rest, ...(left && piece !== "autos" ? { left } : {}), ...part };
}

/** Whether a record holds anything to keep: what Tempo wrote, a spot chosen for the first write, or autos left behind. */
const worthKeeping = (entry: WrittenFile): boolean => !!entry.place || !!entry.left || hasWritten(entry);

/** The entries of stored tracking that are well formed. */
export function validTracking(parsed: unknown): WrittenFiles {
  if (!parsed || typeof parsed !== "object" || Array.isArray(parsed)) return {};
  return Object.fromEntries(Object.entries(parsed).filter(([, entry]) => entry && typeof entry === "object"
    && (typeof entry.text === "string" || validPlainSlices(entry.slices) || typeof entry.block === "string" || typeof entry.poses === "string"
      || entry.text === undefined && entry.slices === undefined && (validAnchor(entry.place) || validLeft(entry.left)))
    && (entry.left === undefined || validLeft(entry.left))
    && (entry.slices === undefined || validPlainSlices(entry.slices))
    && (entry.setup === undefined || typeof entry.setup === "string")
    && (entry.setupImports === undefined || typeof entry.setupImports === "string")
    && (entry.year === undefined || isYear(entry.year)) && (entry.respellFrom === undefined || isYear(entry.respellFrom))
    && (entry.spelled === undefined || Array.isArray(entry.spelled) && entry.spelled.every(isYear))
    && (entry.place === undefined || validAnchor(entry.place))));
}

const isYear = (value: unknown): value is WpilibYear => value === "2026" || value === "2027";

function validLeft(left: unknown): left is LeftAutos {
  return !!left && typeof left === "object" && validPlainSlices((left as LeftAutos).slices);
}

/** Tracking kept with the workspace, keyed by language and path in the robot project. */
export const useWorkspaceTracking = create<{ files: WrittenFiles }>(() => ({ files: {} }));

/** Whether tracking is kept with the workspace now. Practice lessons always keep theirs in practice preferences. */
export const trackingInWorkspace = (): boolean => useSettingsStore.getState().newCodeTracking && !practiceRealm();

const slashes = (path: string) => path.replace(/\\/g, "/").replace(/\/+$/, "");

/** the robot project folder the workspace's keys are relative to; null with no project chosen. */
function projectBase(): string | null {
  const dir = useSettingsStore.getState().codebaseDir;
  return dir ? slashes(robotProjectRoot(dir)) : null;
}

/** The workspace's key for a file this computer keys as `key`; null for a file outside the robot project open now. */
export function projectKey(key: string): string | null {
  const parts = key.split("\n");
  const base = projectBase();
  if (parts.length !== 3 || base === null) return null;
  const file = `${slashes(parts[0])}/${parts[2]}`;
  return file.startsWith(`${base}/`) ? `${parts[1]}\n${file.slice(base.length + 1)}` : null;
}

/**
 * Whether this computer's `key` names a file of the robot project that holds
 * the code folder `codebaseDir`. This computer's record holds every project
 * written from it, so anything that walks the record keeps to one project.
 */
export function keyInProject(key: string, codebaseDir: string): boolean {
  const parts = key.split("\n");
  if (parts.length !== 3 || !codebaseDir) return false;
  return `${slashes(parts[0])}/`.startsWith(`${slashes(robotProjectRoot(codebaseDir))}/`);
}

/**
 * This computer's key for a workspace key, in the robot project open now: the
 * code folder that holds the file, the narrowest when several do. A key a
 * record kept before keys were relative is used as it is while it lies in
 * that project.
 */
function localKey(key: string): string | null {
  const parts = key.split("\n");
  if (parts.length === 3) return projectKey(key) !== null ? key : null;
  const base = projectBase();
  if (parts.length !== 2 || base === null) return null;
  const [lang, relative] = parts;
  const dir = useSettingsStore.getState().codebaseDir;
  let best: { root: string; path: string } | null = null;
  for (const root of new Set([dir, sourceLocation(dir, "cpp", "x.h").root])) {
    const folder = slashes(root);
    const within = folder === base ? "" : folder.startsWith(`${base}/`) ? folder.slice(base.length + 1) : null;
    if (within === null || within && !relative.startsWith(`${within}/`)) continue;
    const path = within ? relative.slice(within.length + 1) : relative;
    if (!best || path.length < best.path.length) best = { root, path };
  }
  return best && trackingKey(best.root, lang, best.path);
}

/** A record keyed as this computer keys it, in the workspace's keys; entries outside the robot project open now are left out. */
function toProject(tracking: WrittenFiles): WrittenFiles {
  return Object.fromEntries(Object.entries(tracking).flatMap(([key, entry]) => {
    const relative = projectKey(key);
    return relative === null ? [] : [[relative, entry]];
  }));
}

/** the workspace's record in this computer's keys, for the robot project open now; relative keys win over older absolute ones. */
function fromProject(tracking: WrittenFiles): WrittenFiles {
  const result: WrittenFiles = {};
  const entries = Object.entries(validTracking(tracking)).sort(([a], [b]) => b.split("\n").length - a.split("\n").length);
  for (const [key, entry] of entries) {
    const local = localKey(key);
    if (local !== null) result[local] = entry;
  }
  return result;
}

/** An entry as tracking with New code tracking off keeps it: no anchors, and no spot chosen in Place. */
export function asLocal(entry: WrittenFile): WrittenFile {
  const { place: _place, ...rest } = entry;
  const bare = (slices: PlainSlice[]) => slices.map(({ anchor: _anchor, ...slice }) => slice);
  return { ...rest, ...(rest.slices ? { slices: bare(rest.slices) } : {}), ...(rest.left ? { left: { ...rest.left, slices: bare(rest.left.slices) } } : {}) };
}

/** A record as tracking with New code tracking off keeps it. */
function withoutPlacement(tracking: WrittenFiles): WrittenFiles {
  return Object.fromEntries(Object.entries(tracking).flatMap(([key, entry]) => entry.left || hasWritten(entry) ? [[key, asLocal(entry)]] : []));
}

/** This computer's record, whatever New code tracking is set to. */
export const readLocalTracking = (): WrittenFiles => readLocal();

function readLocal(): WrittenFiles {
  try { return validTracking(JSON.parse(readPreference(LOCAL_TRACKING_KEY) ?? "{}")); } catch { return {}; }
}

function saveWorkspace(tracking: WrittenFiles): void {
  useWorkspaceTracking.setState({ files: tracking });
  save(WORKSPACE_TRACKING_KEY, WORKSPACE_TRACKING_FILE, tracking);
}

export function readTracking(): WrittenFiles {
  return trackingInWorkspace() ? fromProject(useWorkspaceTracking.getState().files) : readLocal();
}

/** Saves a record keyed as this computer keys it. In the workspace, only the robot project open now is kept. */
export function saveTracking(tracking: WrittenFiles): void {
  // with no robot project chosen nothing maps to the workspace's keys, so its record stays as it is.
  if (trackingInWorkspace()) { if (projectBase() !== null) saveWorkspace({ ...unmapped(), ...toProject(tracking) }); }
  else writePreference(LOCAL_TRACKING_KEY, JSON.stringify(tracking));
}

/**
 * The workspace's entries for files of the robot project that no code folder
 * of this computer's holds, as when the code folder chosen is narrower than
 * the project. Saving keeps them, since nothing here could have changed them.
 */
function unmapped(): WrittenFiles {
  if (projectBase() === null) return {};
  return Object.fromEntries(Object.entries(validTracking(useWorkspaceTracking.getState().files))
    .filter(([key]) => key.split("\n").length === 2 && localKey(key) === null));
}

/** The workspace's record as an export carries it: relative keys only. */
export function workspaceTrackingRecord(): WrittenFiles {
  const stored = validTracking(useWorkspaceTracking.getState().files);
  const relative = Object.fromEntries(Object.entries(stored).filter(([key]) => key.split("\n").length === 2));
  return { ...relative, ...toProject(fromProject(stored)) };
}

/** What Tempo last wrote of one piece to a file. */
export function writtenFile(key: string, piece: Piece): WrittenFile | undefined {
  return pieceRecord(readTracking()[key], piece);
}

/**
 * Records what a file now holds of one piece as Tempo's, once an import made
 * the workspace agree with it. A spot chosen in Place stays. `source`: the
 * file a config was read from, whose spelling the record keeps.
 */
export function adoptWritten(key: string, entry: WrittenFile, piece: Piece, source?: string): void {
  const tracking = readTracking();
  const place = tracking[key]?.place;
  const settings = useSettingsStore.getState();
  const spelling = piece === "setup" && source !== undefined ? spelledRecord(tracking[key], source, settings.defaultLang, settings.wpilibYear) : {};
  tracking[key] = withPiece(tracking[key], piece, place && !entry.place && piece === "autos" && entry.text === undefined && trackingInWorkspace() ? { ...entry, place } : { ...entry, ...spelling });
  saveTracking(tracking);
}

/**
 * The year fields of a config's record for a file read or written now under
 * `year`. A change of year not yet written stays recorded through a read.
 */
export function spelledRecord(previous: WrittenFile | undefined, source: string, lang: Lang, year: WpilibYear): Pick<WrittenFile, "year" | "spelled" | "respellFrom"> {
  const spelled = fileYears(source, lang);
  const from = previous?.respellFrom !== undefined && previous.respellFrom !== year ? previous.respellFrom : undefined;
  return { year: from ? previous!.year ?? from : year, ...(spelled.length ? { spelled } : {}), ...(from ? { respellFrom: from } : {}) };
}

/** The file holding the config as last read, and the WPILib years its names are spelled for. */
export const useConfigSpelling = create<{ key: string | null; file: string | null; years: readonly WpilibYear[] }>(() => ({ key: null, file: null, years: [] }));

/** Records how the file holding the config spells WPILib's names, each time it is read. */
export function noteConfigSpelling(key: string, file: string, source: string, lang: Lang, year: WpilibYear): void {
  const years = fileYears(source, lang), shown = useConfigSpelling.getState();
  if (shown.key !== key || shown.file !== file || shown.years.join() !== years.join()) useConfigSpelling.setState({ key, file, years });
  const tracking = readTracking();
  const entry = tracking[key];
  if (!entry || entry.setup === undefined) return;
  const next = spelledRecord(entry, source, lang, year);
  if (entry.year === next.year && entry.respellFrom === next.respellFrom && (entry.spelled ?? []).join() === (next.spelled ?? []).join()) return;
  const { year: _year, spelled: _spelled, respellFrom: _from, ...rest } = entry;
  tracking[key] = { ...rest, ...next };
  saveTracking(tracking);
}

/** The tracking key of the file the config is written to, or null with no home. */
export function configKey(destinations?: CodeDestinations): string | null {
  const settings = useSettingsStore.getState();
  const lang = settings.defaultLang;
  const at = placement("setup", lang, destinations ?? settings.robotCode[lang]);
  if (!at || !settings.codebaseDir) return null;
  const location = fileLocation(settings.codebaseDir, lang, at);
  return trackingKey(location.root, lang, location.path);
}

/** How the config's file is spelled and whether a recorded change of year applies to it. */
export function configSpelling(destinations?: CodeDestinations): CodeSpelling {
  const key = configKey(destinations);
  const entry = key === null ? undefined : readTracking()[key];
  if (!entry) return {};
  return { respell: entry.respellFrom !== undefined && entry.respellFrom !== useSettingsStore.getState().wpilibYear, fileYear: entry.spelled?.length === 1 ? entry.spelled[0] : null };
}

/**
 * The user changes the WPILib year. A config file last read or written under
 * the year left is recorded for respelling on its next write, and going back
 * before that write clears the record.
 */
export function changeWpilibYear(year: WpilibYear): void {
  const settings = useSettingsStore.getState();
  const from = settings.wpilibYear;
  if (from === year) return;
  const tracking = readTracking();
  let changed = false;
  for (const [key, entry] of Object.entries(tracking)) {
    if (entry.setup === undefined || !keyInProject(key, settings.codebaseDir)) continue;
    if (entry.respellFrom === year) {
      const { respellFrom: _from, ...rest } = entry;
      tracking[key] = rest;
      changed = true;
    } else if (entry.respellFrom === undefined && entry.year === from) {
      tracking[key] = { ...entry, respellFrom: from };
      changed = true;
    }
  }
  if (changed) saveTracking(tracking);
  settings.update({ wpilibYear: year });
}

/** Forgets what Tempo wrote of one piece to a file; the file itself is left as it is. */
export function forgetTracking(key: string, piece: Piece): void {
  const tracking = readTracking();
  if (!(key in tracking)) return;
  const rest = withoutPiece(tracking[key], piece);
  if (rest) tracking[key] = rest; else delete tracking[key];
  saveTracking(tracking);
}

/**
 * Stop writing the autos in a team file: what Tempo tracked of them there
 * becomes the record of what it left behind (`WrittenFile.left`), and the
 * spot chosen in Place goes. The file itself is left as it is.
 */
export function leaveAutos(key: string): void {
  const tracking = readTracking();
  const entry = tracking[key];
  if (!entry) return;
  const slices = entry.text === undefined ? entry.slices?.filter((slice) => slice.id.startsWith("autos")) : undefined;
  const rest = withoutPiece(entry, "autos") ?? {};
  const next: WrittenFile = slices?.length ? { ...rest, left: { slices, ...(entry.generated ? { generated: entry.generated } : {}),
    ...(entry.pathLinks ? { pathLinks: entry.pathLinks } : {}) } } : rest;
  if (worthKeeping(next)) tracking[key] = next; else delete tracking[key];
  saveTracking(tracking);
}

/**
 * Moves tracking between this computer and the workspace when New code
 * tracking changes: the side that kept the record while the setting was the
 * other way replaces the other side's for the robot project open now,
 * forgotten entries included. A computer that never kept a record leaves the
 * workspace's as it is. Turned off, anchors and spots chosen in Place stay
 * with the workspace, and this computer's entries for other projects stay.
 */
export function moveTracking(toWorkspace: boolean): void {
  if (practiceRealm()) return;
  if (toWorkspace) {
    if (readPreference(LOCAL_TRACKING_KEY) !== null && projectBase() !== null) saveWorkspace({ ...unmapped(), ...toProject(readLocal()) });
  } else {
    const others = Object.fromEntries(Object.entries(readLocal()).filter(([key]) => projectKey(key) === null));
    writePreference(LOCAL_TRACKING_KEY, JSON.stringify({ ...others, ...withoutPlacement(fromProject(useWorkspaceTracking.getState().files)) }));
  }
}

/** Turns New code tracking on or off, moving what Tempo wrote to where it is kept from now on. */
export function setNewCodeTracking(on: boolean): void {
  if (useSettingsStore.getState().newCodeTracking === on) return;
  moveTracking(on);
  useSettingsStore.getState().update({ newCodeTracking: on });
}

/**
 * Loads the workspace's tracking at startup. With New code tracking on and no
 * record in the workspace yet, this computer's record moves in.
 */
export async function hydrateCodeTracking(): Promise<void> {
  if (practiceRealm()) return;
  const stored = await loadPersisted<unknown>(WORKSPACE_TRACKING_KEY, WORKSPACE_TRACKING_FILE);
  useWorkspaceTracking.setState({ files: validTracking(stored) });
  if (stored == null && useSettingsStore.getState().newCodeTracking) moveTracking(true);
}

/** Replaces the workspace's tracking with an imported workspace's. */
export function replaceWorkspaceTracking(tracking: WrittenFiles): void {
  if (practiceRealm()) return;
  useWorkspaceTracking.setState({ files: validTracking(tracking) });
}
