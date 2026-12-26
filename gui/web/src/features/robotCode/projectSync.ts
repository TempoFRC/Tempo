import { isTauri, invoke } from "../../platform/tauriBridge";
import { robotFilesCurrent, workspaceGeneration } from "../../workspace/activity";
import type { Lang } from "../../planner/types";
import { useSettingsStore } from "../settings/settingsStore";
import { useRobotStore } from "../robot/robotStore";
import { readCodeFile, createCodeFile, writeCodeFile } from "../sync/sourceFiles";
import { codeBlocker, syncContext, withSourceLock } from "../sync/codeSync";
import { prepareSyncSections } from "../sync/syncSource";
import { adoptPlainSourceEdit, convertManagedSource, inspectPlainSource, LostBlockError, patchPlainSource, type BlockAnchor, type EditFinder, type PlainSlice } from "../sync/plainSource";
import { findSourceDestinations, initializeAtDestination, sameSpot } from "../sync/sourceDestinations";
import { inspectManagedSource, type ManagedSection } from "../sync/managedSource";
import { StaleImportError } from "../sync/staleImport";
import { useCodeSyncStore } from "../sync/syncStore";
import { definitionSources } from "../../code";
import { autosRegister, sameFile, validRelativeSource } from "./destinations";
import { fileLocation, placement } from "./where";
import { asLocal, keyInProject, noteConfigSpelling, pieceRecord, readTracking, saveTracking, spelledRecord, trackingInWorkspace, trackingKey, withoutPiece, withPiece, type WrittenFile, type WrittenFiles } from "./writtenFiles";
import { anchorSlices, autosFinder, mainAnchor, placeBlock, UnplacedError, withAnchors } from "./blockPlacement";
import { configMember, type RobotCodeFile } from "./projectFiles";
import { editedSetupFile, respellConfigImports, teamBlockImports, withMissingImports } from "./setupEdit";
import { checkConfigSave, ConfigSaveError } from "./configGuard";
import { withRespelledCode } from "../robot/code/robotSetupCode";
import { respellForYear } from "../robot/code/yearSpelling";
import { withStatement } from "../robot/code/chainSyntax";
import { plainBlockNames } from "../sync/sourceImports";
import { OldSetupError, trackedOldSetup, type OldSetup } from "./oldSetup";
import { blockRegions, blockText, withBlock, withoutConfigBlock } from "./setupBlock";
import { heldCheckImports } from "./configureCall";
import { keepBlockHolder, readBlockHolder, refreshHolders } from "./blockHolders";
import { workspaceRobotFiles } from "./workspaceFiles";
import type { ConfigHolder, MarkedBlock } from "./setupBlock";

/** Every extension a robot source file can have; listing them finds an existing destination of any spelling. */
export const SOURCE_EXTENSIONS = ["java", "py", "cpp", "cc", "cxx", "h", "hpp", "hh"];

/**
 * Generated whole files (the autos class, the setup file and the poses) that
 * changed outside Tempo in a way read-back did not take: an edit it blocked or
 * a conflict, or any edit of the poses. Writing them again needs an explicit
 * Overwrite, which keeps a backup of each.
 */
export class ExternalEditsError extends Error {
  constructor(readonly paths: readonly string[], names: readonly string[]) {
    super(`${names.join(" and ")} changed outside Tempo. Overwrite replaces ${names.length === 1 ? "its" : "their"} edits with Tempo's and keeps a backup, or revert ${names.length === 1 ? "it" : "them"} to write.`);
    this.name = "ExternalEditsError";
  }
}

/** A file a write was to create that something else created first. Nothing is written. */
export class AppearedFileError extends Error {
  constructor(file: string) {
    super(`${file} was created by something else after it was named. Nothing was written. Create the file again to replace it.`);
    this.name = "AppearedFileError";
  }
}

export interface WriteResult {
  /** the backups of files whose external edits an Overwrite replaced. */
  backups: { file: string; path: string }[];
  /** the latest backup the desktop shell kept of any file this write changed. */
  lastBackup: string | null;
  /** the shell's id of that backup, which Restore takes. */
  lastBackupId: string | null;
  /** the files whose edits made outside Tempo the write replaced, because Tempo does not read them back. */
  replaced: string[];
  /** where the robot config was before its destination changed: files a block was removed from, and setup files left for the team to delete. */
  moved: { removed: string[]; left: string[] };
}

type Location = { root: string; path: string };
type Prepared = { file: RobotCodeFile; source: string | null; contents: string; owned: WrittenFile; location: Location; replaced?: true;
  spot?: BlockSpot; moves?: true; unplaced?: string;
  /** an earlier piece of the same write shares the file; `source` is the file on disk and `contents` holds both pieces. */
  shares?: true;
  /** a marked block as `contents` holds it with its marker lines' body, for the Code screen to band. */
  marked?: PlainSlice[] };
/** Where the main block of a team file sits now and where the write leaves it, with New code tracking on. */
export interface BlockSpot { now?: BlockAnchor; next?: BlockAnchor }
/** A whole generated file edited outside Tempo: what it holds now, and what an Overwrite would write. */
type Edited = { file: RobotCodeFile; source: string; contents: string; location: Location; edited: true };

interface PrepareContext {
  root: string;
  lang: Lang;
  tracking: WrittenFiles;
  exists: (location: Location) => Promise<boolean>;
  overwrite?: readonly string[];
  /** files the write creates: one that exists by now was made by something else, and stops the write. */
  fresh?: readonly string[];
  /** files whose edits are not read back, so Tempo's version replaces them. */
  tempoWins: readonly string[];
  /**
   * The class each config or waypoints block was read in. A preview stores
   * them in the homes once it is done. A write has stored them before it
   * generated (`refreshHolders`); one that reads another class by the time
   * it holds the source lock stores that and stops as stale, so no file is
   * written naming the class the block left.
   */
  holders: { at: RobotCodeFile["destination"]; id: MarkedBlock; holder: ConfigHolder | null }[];
}

/** Brings each block's home up to date with the class its file was read to declare around it. */
function keepHolders({ root, lang, holders }: PrepareContext): void {
  for (const { at, id, holder } of holders) keepBlockHolder(root, lang, at, id, holder);
}

/**
 * The setup file when Read edits back is off for it: its edits are not
 * imported, so Tempo's version replaces them on the next write.
 */
function tempoWinsPaths(root: string, lang: Lang): string[] {
  if (useCodeSyncStore.getState().live.setup?.readBack !== false) return [];
  const setup = placement("setup", lang, useSettingsStore.getState().robotCode[lang]);
  return setup ? [fileLocation(root, lang, setup).path] : [];
}

/** Tempo's blocks found again after an edit inside one of them, or null when every block is as Tempo wrote it or can't be found. */
function editedBlocks(source: string, lang: Lang, slices: readonly PlainSlice[], finder?: EditFinder): PlainSlice[] | null {
  try { inspectPlainSource(source, lang, slices); return null; } catch { /* an edited block lies between its unchanged neighbors. */ }
  for (const slice of slices) {
    if (slice.id.endsWith("imports")) continue;
    try {
      const edit = adoptPlainSourceEdit(source, lang, slices, slice.id, finder);
      if (edit) return edit.slices;
    } catch { /* another block may hold the edit. */ }
  }
  return null;
}

/** Every write of the robot config goes through the guard: `before` and `after` are the whole file. */
export function guardSetup(file: RobotCodeFile, before: string | null, after: string,
  { block = false, edit = null, tempoImports, replaces, keeps }: { block?: boolean; edit?: RobotCodeFile["setupEdit"]; tempoImports?: string; replaces?: boolean; keeps?: boolean } = {}): void {
  if (file.saveError) throw new ConfigSaveError(file.destination.file, "the config");
  const intent = file.setupIntent;
  if (!intent) return;
  checkConfigSave({ file: file.destination.file, lang: useSettingsStore.getState().defaultLang, year: intent.year, config: intent.config, limits: intent.limits,
    before, after, block, edit: edit ?? null, tempoImports, replaces, keeps, respelled: intent.respell });
}

/** A place the robot config was written before the destination changed: a block in a class, or a setup file. */
export interface StaleSetup { key: string; root: string; path: string; name: string; kind: "block" | "file" }

/**
 * The other places Tempo tracks the robot config in, in the robot project
 * that holds the code folder `codebaseDir`, which a write to `current` leaves
 * behind. The record on this computer holds other projects too; their files
 * are no part of this one's config.
 */
export function staleSetups(tracking: WrittenFiles, lang: Lang, current: string, codebaseDir: string): StaleSetup[] {
  return Object.entries(tracking).flatMap(([key, entry]) => {
    const [root, language, path] = key.split("\n");
    if (key === current || language !== lang || path === undefined || entry.setup === undefined || !keyInProject(key, codebaseDir)) return [];
    if (entry.block === undefined && entry.text === undefined) return [];
    return [{ key, root, path, name: path.split("/").at(-1)!, kind: entry.block !== undefined ? "block" as const : "file" as const }];
  });
}

/** whether a destination exists, listing each root's source files once. */
function fileLister(): (location: Location) => Promise<boolean> {
  const listed = new Map<string, Set<string>>();
  return async (location) => {
    if (!listed.has(location.root)) {
      listed.set(location.root, new Set(await invoke<string[]>("list_code_files", { root: location.root, extensions: SOURCE_EXTENSIONS })));
    }
    return listed.get(location.root)!.has(location.path);
  };
}

/**
 * What writing one piece puts in its file, from the file as it is now and
 * what Tempo last wrote of that piece there. `held`: the file as an earlier
 * piece of the same write leaves it, which this piece's block is written
 * into in turn.
 */
async function prepareFile(file: RobotCodeFile, { root, lang, tracking, exists, overwrite, tempoWins, holders, fresh }: PrepareContext, held?: string): Promise<Prepared | Edited> {
  const definitions = (text: string) => Object.fromEntries([...definitionSources(text, lang)].map(([symbol, range]) => [symbol, range.text]));
  const links = (entry: RobotCodeFile) => ({ ...(entry.pathLinks ? { pathLinks: [...entry.pathLinks] } : {}),
    ...(entry.poseLinks ? { poseLinks: [...entry.poseLinks] } : {}) });
  const whole = (entry: RobotCodeFile): WrittenFile => ({ text: entry.text, generated: definitions(entry.text), ...links(entry),
    ...(entry.setup !== undefined ? { setup: entry.setup, setupImports: entry.imports } : {}) });
  const sliced = (entry: RobotCodeFile, slices: WrittenFile["slices"]): WrittenFile => ({ slices, generated: definitions(entry.body), ...links(entry) });
  const anchored = trackingInWorkspace();
  const location = fileLocation(root, lang, file.destination);
  const path = location.path;
  // a team file that still holds the old setup block keeps the setup file unwritten until the block is migrated.
  const old = file.id === "setup" ? trackedOldSetup(tracking) : null;
  if (old) throw new OldSetupError(old);
  const source = held ?? (await exists(location) ? await readCodeFile(location.root, path) : null);
  if (file.id === "setup" && file.saveError) throw new ConfigSaveError(file.destination.file, "the config");
  if (source === null) {
    if (!file.wholeFile) throw new Error(`${file.destination.path} does not exist in the robot folder.`);
    if (file.id === "setup") guardSetup(file, null, file.text);
    return { file, location, source, contents: file.text, owned: whole(file) };
  }
  if (fresh?.includes(path)) throw new AppearedFileError(file.destination.file);
  const owned = pieceRecord(tracking[trackingKey(location.root, lang, path)], file.id);
  if (owned?.text !== undefined) {
    const wins = tempoWins.includes(path);
    if (source !== owned.text && !overwrite?.includes(path) && !wins) return { file, location, source, contents: file.text, edited: true };
    // a config already in the file is edited in place; what Tempo's version replaces is written whole.
    const replacing = wins || !!overwrite?.includes(path);
    const kept = file.id === "setup" && file.setup !== undefined && !replacing
      ? editedSetupFile(source, lang, useSettingsStore.getState().wpilibYear, file.setup, file.imports, owned.setupImports, file.setupEdit ? file.setupEdit.inserted : null, !!file.setupIntent?.respell) : null;
    const contents = kept ?? file.text;
    if (file.id === "setup") guardSetup(file, kept !== null ? source : null, contents, { edit: kept !== null ? file.setupEdit : null, tempoImports: owned.setupImports });
    return { file, location, source, contents, owned: { ...whole(file), text: contents }, ...(wins && source !== owned.text ? { replaced: true as const } : {}) };
  }
  if (file.id !== "autos" && !file.wholeFile) {
    // the config or waypoints block in a class of the team's: only what is between Tempo's markers is compared and written.
    const id = file.id === "setup" ? "config" : "poses";
    const { block: region, imports: heldImports } = blockRegions(source, lang, id);
    const current = region && blockText(region);
    // the waypoints win over an edit when Overwrite asks; the config also when its edits are not read back.
    const wins = file.id === "setup" && tempoWins.includes(path) || !!overwrite?.includes(path);
    // the autos' blocks in the same file are Tempo's too, and carry no markers to tell them by.
    const autos = tracking[trackingKey(location.root, lang, path)]?.slices?.map((slice) => slice.text) ?? [];
    // an import the team's alliance check needs may sit in Tempo's imports block, which a write regenerates around it.
    const lastImports = file.id === "setup" ? owned?.setupImports : undefined;
    const year = useSettingsStore.getState().wpilibYear;
    // with no record of what Tempo wrote there, every line in the block counts as the team's.
    const inYear = (line: string) => file.setupIntent?.respell ? respellForYear(line, lang, year, new Set(), source) : line;
    const teamImports = file.id === "setup" && heldImports ? teamBlockImports(blockText(heldImports), lastImports ?? "", lang).map(inYear) : [];
    const kept = file.id === "setup" && heldImports ? [...heldCheckImports(source, blockText(heldImports), lang), ...teamImports] : [];
    // a config already in the block is edited in place, with whatever the team wrote beside it.
    const body = file.id === "setup" && file.setup !== undefined && current !== undefined && !wins
      ? withStatement(current, lang, configMember(file.setup, lang)) ?? file.body
      // a block going into another file takes that file's forms of Tempo's names; a Java qualifier compiles anywhere.
      : current === undefined && lang !== "java" ? plainBlockNames(file.body, lang) : file.body;
    const teamStatement = file.id === "setup" && current !== undefined && !wins && !!file.setupEdit;
    const placed = withBlock(source, lang, id, file.imports, body, file.destination.className, undefined, autos, kept,
      teamStatement ? { teamImports: heldImports ? blockText(heldImports) : "" } : {});
    // a block whose imports markers were taken out gets what a new call names beside the file's other imports.
    const imported = file.id === "setup" && current !== undefined && !heldImports
      ? withMissingImports(placed, lang, file.imports, file.setupEdit ? file.setupEdit.inserted : null) : placed;
    const contents = file.id === "setup" && file.setupIntent?.respell && current !== undefined
      ? respellConfigImports(imported, lang, year, blockText(blockRegions(imported, lang, id).block!)) : imported;
    holders.push({ at: file.destination, id, holder: readBlockHolder(lang, file.destination, contents, id) });
    const next = blockText(blockRegions(contents, lang, id).block!);
    const last = file.id === "setup" ? owned?.block : owned?.poses;
    // a block Tempo does not track yet is Tempo's when it holds the generated code, as generated or as this file needs its names written.
    const mine = last !== undefined ? current === last : current === file.body || current === next;
    if (current !== undefined && !mine && !wins) return { file, location, source, contents: source, edited: true };
    if (file.id === "setup") guardSetup(file, source, contents, { block: true, edit: current !== undefined && !wins ? file.setupEdit : null, tempoImports: lastImports, replaces: wins });
    return { file, location, source, contents, owned: file.id === "setup" ? { block: next, setup: file.setup, setupImports: file.imports } : { poses: next, ...links(file) },
      marked: [{ id, text: blockRegions(contents, lang, id).block!.body, before: "", after: "", indent: "", newline: "\n" }],
      ...(wins && current !== undefined && current !== last ? { replaced: true as const } : {}) };
  }
  // an Overwrite takes a whole file Tempo does not track yet, keeping a backup of what it held.
  if (file.wholeFile && overwrite?.includes(path) && file.id === "setup") guardSetup(file, null, file.text);
  if (file.wholeFile && overwrite?.includes(path)) return { file, location, source, contents: file.text, owned: whole(file), replaced: true };
  // a setup file already in the project is read back before anything is written to it.
  if (file.id === "setup") return { file, location, source, contents: file.text, edited: true };
  if (file.id !== "autos") throw new Error(`${file.destination.file} already exists and Tempo has not written it. Stop writing it, then create the file again to replace it.`);
  // Sections a file still marks with tempo:begin and tempo:end comments are Tempo's; they become tracked blocks without the comments.
  const marked = owned?.slices ? [] : inspectManagedSource(source, lang).filter((region) => region.id.startsWith("autos"));
  const adopted = marked.length ? convertManagedSource(source, lang, marked.map((region) => region.id),
    Object.fromEntries(marked.map((region) => [region.id, region.body]))) : null;
  const text = adopted?.contents ?? source;
  // an edited block is replaced by Tempo's when its edits are not read back, or on "Use Tempo's version".
  const taken = owned?.slices && (tempoWins.includes(path) || overwrite?.includes(path)) ? editedBlocks(text, lang, owned.slices, anchored ? autosFinder(lang) : undefined) : null;
  const slices = taken ?? owned?.slices ?? adopted?.slices;
  const sections: ManagedSection[] = [{ id: "autos-imports", text: file.imports }, { id: "autos", text: file.body }];
  // New code tracking on: every block carries its anchor, found where it is now; a block that can't be found throws LostBlockError.
  const className = file.destination.className;
  const now = anchored && slices ? anchorSlices(text, lang, withAnchors(text, lang, slices, className), className) : undefined;
  // a spot chosen in Place that can't take the block now stays chosen, and the block is written where it is.
  let unplaced: string | undefined;
  const done = (contents: string, written: PlainSlice[], moves = false): Prepared => {
    const final = anchored ? anchorSlices(contents, lang, written, className) : written;
    const owns = sliced(file, final);
    return { file, location, source, contents, owned: unplaced && place ? { ...owns, place } : owns, ...(taken ? { replaced: true as const } : {}),
      ...(anchored ? { spot: { now: mainAnchor(now), next: mainAnchor(final) } } : {}), ...(moves ? { moves: true as const } : {}),
      ...(unplaced ? { unplaced } : {}) };
  };
  const place = anchored ? owned?.place : undefined;
  if (place && !(now && sameSpot(mainAnchor(now), place))) {
    // a move is the block removed where it is and inserted at the chosen spot; with nothing written yet, the first write goes there.
    const prepared = prepareSyncSections(text, lang, sections, now ? { slices: now } : undefined);
    try {
      const placed = placeBlock(text, { lang, sections: prepared, className }, now, place);
      return done(placed.contents, placed.slices, !!now);
    } catch (cause) {
      const reason = cause instanceof Error ? cause.message : String(cause);
      // with no block written yet there is nothing to keep, so nothing is written until another spot is chosen.
      if (!now) throw new UnplacedError(reason);
      unplaced = reason;
    }
  }
  if (slices) {
    const tracked = now ?? slices;
    // Java autos the first write inserted as class fields stay fields on every later write; a legacy
    // block of constructor locals stays locals.
    const fields = lang === "java" && /^\s*public final\s/m.test(tracked.find((slice) => slice.id === "autos")?.text ?? "");
    const members = fields ? { autosPlacement: "members" as const } : {};
    // locals of a constructor outlive it only through the chooser's registry.
    if (lang === "java" && !fields && /\bSetlist\s+\w+\s*=/.test(file.body) && tracked.some((slice) => slice.id === "autos")
      && !autosRegister(useSettingsStore.getState().robotCode.java, "java")) {
      throw new Error(`The autos in ${file.destination.file} are locals of its constructor, which only the auto chooser keeps. Turn Add autos to the chooser on for this file.`);
    }
    const patched = patchPlainSource(text, lang, prepareSyncSections(text, lang, sections, { slices: tracked, ...members }), tracked);
    return done(patched.contents, patched.slices);
  }
  const choices = findSourceDestinations(source, lang, "autos").filter((entry) => entry.kind === file.destination.spot
    && (file.destination.connected || entry.className === file.destination.className));
  if (choices.length !== 1) throw new Error(`Tempo can't tell where its autos go in ${file.destination.file}. Stop writing it, then add the autos to the file again to choose the spot.`);
  const sectionsToInsert = prepareSyncSections(source, lang, sections);
  const initialized = initializeAtDestination(source, lang, sectionsToInsert, choices[0]);
  const converted = convertManagedSource(initialized.contents, lang, sectionsToInsert.map((section) => section.id), initialized.baseline);
  return done(converted.contents, converted.slices);
}

/**
 * Writes Robot Code's destination files. Every file is prepared before any is
 * written, and each write also checks its exact read snapshot in the desktop
 * shell, so an edit made meanwhile is never overwritten. `overwrite`: files
 * whose edits made outside Tempo the write replaces. `fresh`: files the
 * write creates, which stops it when one of them exists by now. A config or
 * waypoints block found in another class than its home stores is stored
 * there first, and `files` are generated again to name that class.
 */
export async function writeRobotProject(files: readonly RobotCodeFile[],
  options: { overwrite?: readonly string[]; fresh?: readonly string[]; proceed?: () => boolean } = {}): Promise<WriteResult> {
  if (!isTauri()) throw new Error("Writing robot files requires the desktop app.");
  const generation = workspaceGeneration();
  const entered = useSettingsStore.getState();
  const inputs = syncContext();
  const corrected = await refreshHolders();
  const settings = corrected ?? entered;
  const snapshot = syncContext();
  // `files` were generated before the call: any change since but the holders stored just now makes them stale.
  const overtaken = useSettingsStore.getState() !== settings || snapshot.some((value, index) => value !== inputs[index] && value !== settings.robotCode);
  if (corrected && !overtaken) {
    const fresh = workspaceRobotFiles().files;
    files = files.map((file) => fresh.find((entry) => entry.id === file.id && entry.wholeFile === file.wholeFile && sameFile(entry.destination, file.destination)) ?? file);
  }
  const root = settings.codebaseDir;
  const lang = settings.defaultLang;
  const current = () => !overtaken && robotFilesCurrent(generation)
    && useSettingsStore.getState() === settings && snapshot.every((value, index) => syncContext()[index] === value);
  const result: WriteResult = { backups: [], lastBackup: null, lastBackupId: null, replaced: [], moved: { removed: [], left: [] } };
  await withSourceLock(async () => {
    if (!current()) throw new StaleImportError("The project changed before writing.");
    const blocker = codeBlocker();
    if (blocker) throw new Error(blocker);
    if (!files.length || files.some((file) => !file.ready)) throw new Error("Robot code is incomplete.");
    // a workspace that left out the team's kept lines would write the config without them.
    if (useRobotStore.getState().config.keptCodeWithheld) files = files.filter((file) => file.id !== "setup");
    if (files.some((file) => !validRelativeSource(file.destination.path))) throw new Error("Each file must be inside the robot folder.");
    // a file can hold a block of each piece; a whole file holds one piece and nothing else.
    const shared = files.find((file) => file.wholeFile && files.some((other) => other !== file && sameFile(other.destination, file.destination)));
    if (shared) throw new Error(`Tempo writes every line of ${shared.destination.file}, so it can hold one piece.`);
    const tracking = readTracking();
    const inWorkspace = trackingInWorkspace();
    saveTracking(tracking);
    const context: PrepareContext = { root, lang, tracking, exists: fileLister(), overwrite: options.overwrite, fresh: options.fresh,
      tempoWins: tempoWinsPaths(root, lang), holders: [] };
    const edited: { path: string; file: string }[] = [];
    const prepared: Prepared[] = [];
    for (const file of files) {
      // a piece that shares its file with one prepared before it writes its block into what that one leaves.
      const before = prepared.filter((entry) => sameFile(entry.file.destination, file.destination)).at(-1);
      const entry = await prepareFile(file, context, before?.contents);
      if ("edited" in entry) edited.push({ path: entry.location.path, file: file.destination.file });
      else prepared.push(before ? { ...entry, source: before.source, shares: true } : entry);
    }
    // a block that changed class since the files were generated makes them stale: its home takes the class, and nothing is written.
    keepHolders(context);
    if (!current()) throw new StaleImportError("The project changed while preparing robot files.");
    if (edited.length) throw new ExternalEditsError(edited.map((entry) => entry.path), edited.map((entry) => entry.file));
    for (const entry of prepared) {
      if (!current()) throw new StaleImportError("The project changed while writing robot files.");
      // pieces that share a file are written together, as the last of them leaves it.
      const last = prepared.filter((other) => sameFile(other.file.destination, entry.file.destination)).at(-1)!;
      if (last !== entry) continue;
      // `proceed`: the caller's own condition, such as Live update still being on, checked under the lock.
      if (options.proceed && !options.proceed()) throw new Error(`Writing ${entry.file.destination.file} was called off.`);
      const { root: base, path } = entry.location;
      const written = entry.source === null ? await createCodeFile(base, path, entry.contents)
        : await writeCodeFile(base, path, entry.source, entry.contents);
      const together = prepared.filter((other) => sameFile(other.file.destination, entry.file.destination));
      if (written.changed) for (const other of together) if (other.replaced) result.replaced.push(`${other.file.destination.file}`);
      if (written.backupId) result.lastBackupId = written.backupId;
      if (written.backupPath) {
        result.lastBackup = written.backupPath;
        if (options.overwrite?.includes(path)) result.backups.push({ file: entry.file.destination.file, path: written.backupPath });
      }
      if (together.some((other) => other.file.id === "setup")) {
        // the config moved here: its block comes out of the class it was in, keeping a backup; a setup file is left for the team to delete.
        const now = readTracking();
        for (const stale of staleSetups(now, lang, trackingKey(base, lang, path), root)) {
          if (stale.kind === "block") {
            const before = await readCodeFile(stale.root, stale.path).catch(() => null);
            const record = pieceRecord(now[stale.key], "setup");
            const region = before === null ? undefined : blockRegions(before, lang, "config").block;
            // a block edited since Tempo wrote it holds edits nothing has taken, so it stays for the team.
            if (region && record?.block !== undefined && blockText(region) !== record.block) result.moved.left.push(stale.name);
            else {
              const after = before === null ? null : withoutConfigBlock(before, lang, record?.setupImports);
              if (before !== null && after !== before) { await writeCodeFile(stale.root, stale.path, before, after!); result.moved.removed.push(stale.name); }
            }
          } else result.moved.left.push(stale.name);
          for (const record of [now, tracking]) {
            const rest = withoutPiece(record[stale.key], "setup");
            if (rest) record[stale.key] = rest; else delete record[stale.key];
          }
        }
        saveTracking(now);
      }
      // New code tracking turned on or off while this write waited records into the store in use now, as that store keeps it.
      const now = inWorkspace || trackingInWorkspace() ? readTracking() : tracking;
      for (const other of together) {
        // a written config is under the year set now, with any change of year applied.
        const part = other.file.id === "setup" ? { ...other.owned, ...spelledRecord(undefined, entry.contents, lang, settings.wpilibYear) } : other.owned;
        now[trackingKey(base, lang, path)] = withPiece(now[trackingKey(base, lang, path)], other.file.id,
          inWorkspace || trackingInWorkspace() ? trackingInWorkspace() ? part : asLocal(part) : part);
      }
      saveTracking(now);
      if (together.some((other) => other.file.id === "setup")) noteConfigSpelling(trackingKey(base, lang, path), entry.file.destination.file, entry.contents, lang, settings.wpilibYear);
    }
    // a change of year is written: the team's recorded text takes the new names, so the next save doesn't bring the old ones back.
    if (prepared.some((entry) => entry.file.id === "setup" && entry.file.setupIntent?.respell)) {
      useRobotStore.getState().setRobot((config) => withRespelledCode(config, lang, settings.wpilibYear));
    }
  });
  return result;
}

/** One destination file as it is on disk now and as the next write would leave it. */
export interface FilePreview {
  id: RobotCodeFile["id"];
  location: Location;
  /** the file now, or null when it does not exist yet. */
  source: string | null;
  /** what the next write puts in the file; absent when it cannot be prepared. */
  contents?: string;
  /** Tempo's blocks in `contents`, for a file Tempo writes blocks into. */
  slices?: readonly PlainSlice[];
  /** a whole generated file edited outside Tempo, which only an Overwrite replaces. */
  edited?: boolean;
  /** the write replaces an edit made outside Tempo, because Tempo does not read the file's edits back. */
  replaces?: boolean;
  error?: string;
  /** New code tracking on: where Tempo's main block sits now and after the write, which moves it when the two differ. */
  spot?: BlockSpot;
  moves?: boolean;
  /** New code tracking on: why the spot chosen in Place can't take the block now; the block stays where it is. */
  unplaced?: string;
  /** New code tracking on: a block of Tempo's that can't be found, which Place asks to be pointed to. */
  lost?: boolean;
  /** the team file whose old setup block keeps the setup file from being written. */
  oldSetup?: OldSetup;
  /** where the robot config is now, when the next write of the setup file moves it. */
  movesFrom?: StaleSetup[];
}

/**
 * What a write of each file would do, read from the robot project without
 * writing anything or changing what Tempo tracks. A config or waypoints
 * block read in another class than its home stores updates the home. A file that cannot be
 * prepared reports why and leaves the others shown.
 */
export async function previewRobotProject(files: readonly RobotCodeFile[]): Promise<FilePreview[]> {
  if (!isTauri()) throw new Error("Reading robot files requires the desktop app.");
  const settings = useSettingsStore.getState();
  const context: PrepareContext = { root: settings.codebaseDir, lang: settings.defaultLang, tracking: readTracking(), exists: fileLister(),
    tempoWins: tempoWinsPaths(settings.codebaseDir, settings.defaultLang), holders: [] };
  return withSourceLock(async () => {
    const previews: FilePreview[] = [];
    for (const file of files) {
      const location = fileLocation(context.root, context.lang, file.destination);
      try {
        if (!validRelativeSource(file.destination.path)) throw new Error("Each file must be inside the robot folder.");
        const entry = await prepareFile(file, context);
        const stale = file.id === "setup" ? staleSetups(context.tracking, context.lang, trackingKey(entry.location.root, context.lang, entry.location.path), context.root) : [];
        previews.push({ id: file.id, location: entry.location, source: entry.source, contents: entry.contents, ...(stale.length ? { movesFrom: stale } : {}),
          ...("edited" in entry ? { edited: true } : { slices: entry.owned.slices ?? entry.marked, ...(entry.replaced ? { replaces: true } : {}),
            ...(entry.spot ? { spot: entry.spot } : {}), ...(entry.moves ? { moves: true } : {}), ...(entry.unplaced ? { unplaced: entry.unplaced } : {}) }) });
      } catch (cause) {
        // the file as it is still shows beside the reason it can't be written.
        const source = await context.exists(location).then((found) => found ? readCodeFile(location.root, location.path) : null).catch(() => null);
        previews.push({ id: file.id, location, source, error: cause instanceof Error ? cause.message : String(cause),
          ...(cause instanceof LostBlockError ? { lost: true } : {}), ...(cause instanceof UnplacedError ? { unplaced: cause.message } : {}),
          ...(cause instanceof OldSetupError ? { oldSetup: cause.old } : {}) });
      }
    }
    keepHolders(context);
    return previews;
  });
}
