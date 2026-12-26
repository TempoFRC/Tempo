// Giving a piece of generated code a file and taking it away again. Create a
// file: a save dialog names a new file, which Tempo then writes whole. Add to
// a file: a file of the team's is picked, a spot in it is chosen, and Tempo
// keeps one block there. Stop writing: the piece goes back to being shown to
// copy, and the file keeps the code it holds. A file that already holds the
// piece is taken over where the code is, so no name is ever defined twice.
// Code that states what Tempo would write is taken over as it is. Code that
// differs is taken over only with a choice made: the file's version is
// imported into the workspace, or Tempo's is written into the file.
import { invoke, isTauri } from "../../platform/tauriBridge";
import { pickProjectPath } from "../../platform/projectPicker";
import { practiceRealm } from "../../workspace/activity";
import type { Lang } from "../../planner/types";
import { definitionSources } from "../../code";
import { sourceMask } from "../../code/existing";
import { configStatement } from "../robot/code/chainSyntax";
import { useRobotStore } from "../robot/robotStore";
import { useSettingsStore } from "../settings/settingsStore";
import { discoverRobotConfig } from "../sync/configSource";
import { identifiers, plainBlockNames } from "../sync/sourceImports";
import { withSourceLock } from "../sync/codeSync";
import { StaleImportError } from "../sync/staleImport";
import { readCodeFile, writeCodeFile } from "../sync/sourceFiles";
import { prepareSyncSections } from "../sync/syncSource";
import { locatePlainSource, patchPlainSource, trackPlainSource, type OwnedRange, type PlainSlice } from "../sync/plainSource";
import { blockSlots, findSourceDestinations, type BlockSlot } from "../sync/sourceDestinations";
import { declaredSourceSymbols } from "../sync/sourceValidation";
import { readBackOf, useCodeSyncStore } from "../sync/syncStore";
import { autosFileCode } from "../sync/syncPayload";
import { CPP_HEADER, destinationIssue, folderPackage, PIECE_NAME, PIECES, sameFile, type CodeHome, type Piece } from "./destinations";
import { setHome } from "./destinationEdits";
import { anchorSlices, placeBlock, slotOptions } from "./blockPlacement";
import { readBlockHolder, refreshHolders } from "./blockHolders";
import { classAround } from "./homeHolders";
import { logActivity } from "./codeActivity";
import { autosDifference, existingAutos, posesDifference, settleConfigForMove, setupDifference, takeFileVersion, useReadBackStore, type HeldDifference } from "./readBack";
import type { RobotCodeFile } from "./projectFiles";
import { guardSetup, writeRobotProject } from "./projectSync";
import { importedNames, importStatements } from "./setupEdit";
import { blockRegions, blockText, existingMembers, memberSlots, withBlock, wrapMembers, type MarkedBlock, type MemberSlot } from "./setupBlock";
import { cppConstant, screamingSnake, uniqueNames } from "../poses/poseConstantNames";
import { sortedPoses, usePoseStore } from "../poses/poseStore";
import { fileLocation, homePath, pickRoot } from "./where";
import { folderSeparator } from "./robotFolder";
import { desktopCodeReader } from "../bindings/codeImport";
import { workspaceRobotFiles } from "./workspaceFiles";
import { asLocal, forgetTracking, leaveAutos, readTracking, saveTracking, spelledRecord, trackingInWorkspace, trackingKey, withPiece, type LeftAutos, type WrittenFile } from "./writtenFiles";
import { fileYears } from "../robot/code/yearSpelling";
import type { CodeSpelling } from "../robot/code/robotSetupCode";

const EXTENSION: Record<Lang, RegExp> = { java: /\.java$/, python: /\.py$/, cpp: /\.(?:h|hpp|hh|cpp|cc|cxx)$/ };
const LANG_NAME: Record<Lang, string> = { java: "Java", python: "Python", cpp: "C++" };

/** The name a save dialog opens with for a piece's new file; the dialog's own field changes it. */
export function suggestedFileName(piece: Piece, lang: Lang): string {
  const name = { setup: "TempoSetup", autos: "TempoPaths", poses: "FieldPoses" }[piece];
  if (lang === "python") return `${name.replace(/([a-z])([A-Z])/g, "$1_$2").toLowerCase()}.py`;
  return `${name}${lang === "java" ? ".java" : ".h"}`;
}

/** The marked block a piece is kept as in a team file; the autos are tracked by their text and carry no markers. */
const markedBlock = (piece: Piece): MarkedBlock | null => piece === "setup" ? "config" : piece === "poses" ? "poses" : null;
/** which waypoint each constant of a generated waypoints block stands for, as the block's tracking record keeps it. */
const posesFor = (block: RobotCodeFile): Pick<WrittenFile, "poseLinks"> => block.poseLinks ? { poseLinks: [...block.poseLinks] } : {};

const context = () => {
  const settings = useSettingsStore.getState();
  return { settings, lang: settings.defaultLang, root: settings.codebaseDir, destinations: settings.robotCode[settings.defaultLang] };
};

function sourceCheck(lang: Lang, path: string): void {
  if (!EXTENSION[lang].test(path)) throw new Error(`${path.split("/").at(-1)} is not a ${LANG_NAME[lang]} source file.`);
}

/** Turns off whatever Live update, pending writes and read-back reports a piece had for the file it leaves. */
function clearSync(piece: Piece): void {
  useCodeSyncStore.getState().remove(piece);
  const kind = readBackOf(piece);
  if (kind && useReadBackStore.getState().status[kind]) useReadBackStore.getState().report(kind, null);
}

/** Whether `text` declares `name` as a constant, field, function or variable of its own. */
function declares(text: string, lang: Lang, name: string): boolean {
  const code = sourceMask(text, lang).code;
  if (lang === "python") return new RegExp(String.raw`^(?:${name}[\t ]*(?::[^=\n]+)?=(?!=)|(?:def|class)[\t ]+${name}\b)`, "m").test(code);
  return [...code.matchAll(new RegExp(String.raw`([\w$.:<>\[\],]+)[\t ]+${name}[\t ]*(?:=|;|\(|\{)`, "g"))].some((match) => !/^(?:return|new|throw|else|case|delete)$/.test(match[1]));
}

/**
 * Stops a config moving to another file while its text names something only
 * the file it leaves declares or imports, which the new file couldn't compile
 * or run with. A C++ include names no symbols to compare, so only declarations
 * count there.
 */
async function refuseStrandedNames(block: RobotCodeFile, lang: Lang, root: string, from: CodeHome | null, to: { path: string; beside?: true }, target: string): Promise<void> {
  if (!from || sameFile(from, to)) return;
  const location = fileLocation(root, lang, from);
  const left = await readCodeFile(location.root, location.path).catch(() => null);
  if (left === null) return;
  const imported = (text: string) => new Set(lang === "cpp" ? [] : importStatements(text, lang).flatMap((entry) => importedNames(entry.text, lang)));
  const had = imported(left), has = new Set([...imported(target), ...imported(block.imports)]);
  const names = [...new Set(identifiers(block.body, lang).map((entry) => entry.name))];
  const stranded = names.filter((name) => (declares(left, lang, name) || had.has(name)) && !has.has(name) && !declares(block.body, lang, name) && !declares(target, lang, name));
  if (stranded.length) {
    throw new Error(`The robot config uses ${stranded.join(", ")}, which ${from.path.split("/").at(-1)} has and ${to.path.split("/").at(-1)} doesn't. Add ${stranded.length === 1 ? "it" : "them"} there, then move the config.`);
  }
}

/**
 * A team's statement placed in a file that needs some of its names written
 * in full: the workspace takes the text as placed, so a later save edits that
 * text instead of writing the short names back.
 */
function adoptPlacedText(contents: string, lang: Lang): void {
  const { config } = useRobotStore.getState();
  const written = config.writtenCode?.[lang];
  const region = blockRegions(contents, lang, "config").block;
  if (!written || !region) return;
  const text = blockText(region);
  if (configStatement(text, lang)?.text === written.statement) return;
  let found;
  try { found = discoverRobotConfig(plainBlockNames(text, lang), lang, config, {}, text, contents); } catch { return; }
  if (!found) return;
  const { keptCode, writtenCode } = found.config;
  useRobotStore.getState().setRobot(({ keptCode: _kept, writtenCode: _written, ...rest }) => ({ ...rest, ...(keptCode ? { keptCode } : {}), ...(writtenCode ? { writtenCode } : {}) }));
}

/** New code in a team's file follows the one WPILib year the file shows. */
const spellingOf = (source: string, lang: Lang): CodeSpelling => {
  const years = fileYears(source, lang);
  return { fileYear: years.length === 1 ? years[0] : null };
};

/** What the save dialog returned: the file's path below the folder it opened in, and whether the file existed then. */
interface NewFile { path: string; existed: boolean }

/**
 * The folder a Java project's Robot.java is in, below `root`, or null when
 * the project has none there. A Java file Tempo creates goes in a package,
 * which code in another package can import; the default package can't be.
 */
async function robotPackageFolder(root: string): Promise<string | null> {
  const files = await desktopCodeReader.list(root, ["java"]).catch(() => [] as string[]);
  const robot = files.filter((path) => /(?:^|\/)Robot\.java$/.test(path)).sort((a, b) => a.split("/").length - b.split("/").length)[0];
  return robot?.includes("/") ? robot.slice(0, robot.lastIndexOf("/")) : null;
}

/**
 * Create a file: asks for the new file's name and folder, then writes the
 * piece there as a whole file and makes it the piece's home. A file that
 * existed when the dialog closed is replaced, as the dialog confirmed, and a
 * backup is kept. A file that did not exist then and does by the time of
 * the write stops the create: nothing is written and the piece keeps no
 * home. Returns the file's name, or null when the dialog was cancelled.
 */
export async function createFile(piece: Piece): Promise<string | null> {
  if (!isTauri()) throw new Error("Creating a file requires the desktop app.");
  const { lang, root, destinations } = context();
  if (!root) throw new Error("Choose the robot project first.");
  // a lesson's practice project takes the suggested name, beside the Java template's classes; it has no dialog to leave
  // the project through, and a file of that name there is the lesson's own to replace.
  const dialogRoot = pickRoot(root, lang);
  // a Java file opens beside the robot's classes, in their package.
  const start = lang === "java" && !practiceRealm() ? await robotPackageFolder(dialogRoot) : null;
  const picked: NewFile | null = practiceRealm() ? { path: `${lang === "java" ? "frc/robot/" : ""}${suggestedFileName(piece, lang)}`, existed: true }
    : await invoke<NewFile | null>("pick_new_code_file", { codebaseDir: dialogRoot, suggested: suggestedFileName(piece, lang),
      ...(start ? { startDir: [dialogRoot, ...start.split("/")].join(folderSeparator(dialogRoot)) } : {}) });
  if (!picked) return null;
  const at = practiceRealm() ? { path: picked.path } : homePath(root, lang, picked.path);
  const path = at.path;
  sourceCheck(lang, path);
  if (lang === "cpp" && !CPP_HEADER.test(path)) throw new Error("Tempo writes C++ code to a header. Name it .h or .hpp.");
  const scope = lang === "java" ? folderPackage(root, path) : "";
  const home: CodeHome = { ...at, kind: "file", ...(scope ? { scope } : {}) };
  const issue = destinationIssue({ ...destinations, homes: { ...destinations.homes, [piece]: home } }, lang);
  if (issue) throw new Error(issue);
  const before = destinations.homes[piece] ?? null;
  setHome(piece, home);
  clearSync(piece);
  try {
    const generated = workspaceRobotFiles();
    const file = generated.files.find((entry) => entry.id === piece);
    if (!file?.ready) throw new Error("This code can't be generated yet. Fix what the Code screen reports, then create the file.");
    if (piece === "setup") await refuseStrandedNames(file, lang, root, before, home, "");
    const written = fileLocation(root, lang, home).path;
    await writeRobotProject([file], picked.existed ? { overwrite: [written] } : { fresh: [written] });
  } catch (cause) {
    setHome(piece, before);
    throw cause;
  }
  const name = path.split("/").at(-1)!;
  logActivity({ tone: "success", icon: "check", title: `Created ${name}`, detail: `Tempo writes the ${PIECE_NAME[piece].toLowerCase()} there.`, actions: [], file: piece });
  return name;
}

/** A file of the team's picked to hold a block, as it is on disk. `beside`: a C++ header kept beside the sources (`CodeHome.beside`). */
export interface TeamFile { path: string; name: string; source: string; beside?: true }

/** Why `at` can't hold a block of `piece` beside the homes the other pieces have, or null when it can. */
function blockIssue(piece: Piece, at: { path: string; beside?: true }): string | null {
  const { lang, destinations } = context();
  return destinationIssue({ ...destinations, homes: { ...destinations.homes, [piece]: { ...at, kind: "block" } } }, lang);
}

/**
 * Add to a file, first step: the team picks an existing file. Null when the
 * dialog was cancelled. A file that can't hold the piece is refused here,
 * before a spot is chosen in it.
 */
export async function pickTeamFile(piece: Piece): Promise<TeamFile | null> {
  const { lang, root, destinations } = context();
  if (!root) throw new Error("Choose the robot project first.");
  const picked = await pickProjectPath(false, pickRoot(root, lang));
  if (!picked) return null;
  const at = homePath(root, lang, picked);
  sourceCheck(lang, at.path);
  const issue = blockIssue(piece, at);
  if (issue) throw new Error(issue);
  const name = at.path.split("/").at(-1)!;
  const whole = PIECES.find((other) => other !== piece && destinations.homes[other]?.kind === "file" && sameFile(destinations.homes[other], at));
  if (whole) throw new Error(`Tempo writes all of ${name} for the ${PIECE_NAME[whole].toLowerCase()}. Pick another file.`);
  const location = fileLocation(root, lang, at);
  return { ...at, name, source: await readCodeFile(location.root, location.path) };
}

/** A spot in a team file a piece's block can take, as the Add to a file dialog lists it. */
export interface HomeSpot {
  key: string;
  label: string;
  /** the line the spot comes before, counted from 1, and its depth in the outline. */
  line: number;
  depth: number;
  /** why the block can't go here, when it can't. */
  invalid?: string;
}

/** What a team file already holds of the config or the waypoints, which decides how adding the piece to it goes. */
export type HeldBlock =
  /** the piece's block between Tempo's markers. */
  | { kind: "block" }
  /** a config constant, or constants under the names Tempo declares, in whole lines Tempo can put its markers around. */
  | { kind: "replace"; names: string[] }
  /** such declarations, spread over the file or sharing lines with other code. */
  | { kind: "clash"; names: string[] };

/** The names the waypoints block declares: one constant per saved waypoint and landmark. */
function poseNames(lang: Lang): string[] {
  return [...uniqueNames(sortedPoses(usePoseStore.getState().poses), lang === "cpp" ? cppConstant : screamingSnake).values()];
}

/** The code outside Tempo's markers that declares what the block `id` declares. */
const existing = (source: string, lang: Lang, id: MarkedBlock) => existingMembers(source, lang, id, id === "poses" ? poseNames(lang) : []);

/**
 * What `file` already holds of the config or the waypoints: the block
 * between Tempo's markers, else code that declares the block's names, which
 * is one run of whole lines Tempo can mark as its block or is not. Null for
 * the autos, and for a file that holds none of it, which takes the block at
 * a spot chosen in it.
 */
export function heldBlock(piece: Piece, lang: Lang, file: TeamFile): HeldBlock | null {
  const id = markedBlock(piece);
  if (!id) return null;
  if (blockRegions(file.source, lang, id).block) return { kind: "block" };
  const found = existing(file.source, lang, id);
  return found && { kind: found.lines ? "replace" : "clash", names: found.names };
}

/**
 * Tempo's config or waypoints block as the record of a block taken over
 * where it is. Read-back imports an edit made in the file only while
 * everything else in the block is as Tempo wrote it, so the lines Tempo
 * writes around the members (the comment, a C++ `public:`) are kept where
 * the file's block has them and left out where it does not.
 */
function adopted(tempos: string, held: string): string {
  const has = new Set(held.split("\n").map((line) => line.trim()));
  return tempos.split("\n").filter((line) => !/^(?:\/\/|#|public:)/.test(line.trim()) || has.has(line.trim())).join("\n");
}

const lineOf = (text: string, offset: number) => text.slice(0, offset).split("\n").length;

/** The generated autos, or nothing while they can't be generated; the write reports what can't be. */
function autosBody(lang: Lang): string {
  try { return autosFileCode(lang).body; } catch { return ""; }
}

/**
 * The spots `file` offers the autos: those of every class with a constructor
 * in the file, each naming its class in its anchor. With several such
 * classes, each spot's label starts with its class.
 */
function autosSlots(lang: Lang, file: TeamFile): BlockSlot[] {
  const body = autosBody(lang);
  const classes = [...new Set(findSourceDestinations(file.source, lang, "autos").filter((entry) => entry.kind === "constructor").map((entry) => entry.className))];
  return classes.flatMap((className) => blockSlots(file.source, lang, slotOptions(lang, className || undefined, body))
    .map((slot) => classes.length > 1 && className ? { ...slot, label: `${className} · ${slot.label}` } : slot));
}

/** What a team file already holds of the autos, which decides how adding them to it goes. */
export type HeldAutos =
  /** the blocks Tempo left there when it stopped writing the autos, found as it left them. */
  | { kind: "left" }
  /** paths or autos under names Tempo would write, in code Tempo can track as one block. */
  | { kind: "replace"; names: string[] }
  /** such definitions, where Tempo can't tell one block of autos from the code around it. */
  | { kind: "clash"; names: string[] };

/** The left-behind blocks tracked where `source` holds them now, or null when it does not hold them. */
function leftSlices(source: string, lang: Lang, slices: readonly PlainSlice[]): PlainSlice[] | null {
  try {
    const regions: OwnedRange[] = locatePlainSource(source, lang, slices).regions.map(({ id, start, end, indent, newline }) => ({ id, start, end, indent, newline }));
    try { return trackPlainSource(source, lang, regions).slices; } catch { return [...slices]; }
  } catch { return null; }
}

/** The paths and autos a file defines, tracked as one block of Tempo's, or null when they can't be told from the code around them. */
function existingBlock(source: string, lang: Lang): PlainSlice[] | null {
  const ranges = existingAutos(source, lang);
  if (!ranges) return null;
  try { return trackPlainSource(source, lang, ranges).slices; } catch { return null; }
}

/**
 * What `file` already holds of the autos. In order: the blocks Tempo left
 * there, found as it left them; else definitions of names Tempo would write,
 * which are one block Tempo can track or are not. Null for a file that
 * defines none of those names, which takes the autos at a spot chosen in it.
 */
export function heldAutos(lang: Lang, file: TeamFile): HeldAutos | null {
  const location = fileLocation(context().root, lang, file);
  const left = readTracking()[trackingKey(location.root, lang, location.path)]?.left;
  if (left && leftSlices(file.source, lang, left.slices)) return { kind: "left" };
  const defined = declaredSourceSymbols(file.source, lang);
  const names = [...declaredSourceSymbols(autosBody(lang), lang)].filter((name) => defined.has(name));
  if (!names.length) return null;
  return existingBlock(file.source, lang) ? { kind: "replace", names } : { kind: "clash", names };
}

export type { HeldDifference };

/** Which version stays where a file's code and Tempo's differ: the file's, imported into the workspace, or Tempo's, written into the file. */
export type TakeOver = "file" | "tempo";

const definitionsOf = (text: string, lang: Lang) => Object.fromEntries([...definitionSources(text, lang)].map(([symbol, range]) => [symbol, range.text]));

/** A config or waypoints block a file holds, as taking it over finds it. */
interface MarkedTakeOver {
  /** the file with Tempo's markers around the code: `source` itself when it has them. */
  marked: string;
  /** the file with Tempo's version between the markers. */
  written: string;
  /** Tempo's version of the block. */
  tempos: string;
  /** the record of Tempo's version that the file's reads back against (`adopted`). */
  record: string;
  difference: HeldDifference | null;
}

/** The config or waypoints block `source` holds (`held`), beside the block `block` that Tempo would write in its place. */
async function markedTakeOver(piece: Piece, lang: Lang, file: TeamFile, source: string, held: HeldBlock, block: RobotCodeFile): Promise<MarkedTakeOver> {
  const id = markedBlock(piece)!;
  const location = fileLocation(context().root, lang, file);
  // the autos' blocks in the same file are Tempo's too, and carry no markers to tell them by.
  const autos = readTracking()[trackingKey(location.root, lang, location.path)]?.slices?.map((slice) => slice.text) ?? [];
  const marked = held.kind === "block" ? source : wrapMembers(source, lang, id, existing(source, lang, id)!.lines!);
  const written = withBlock(marked, lang, id, block.imports, block.body, undefined, undefined, autos);
  const text = (of: string) => blockText(blockRegions(of, lang, id).block!);
  const mine = text(marked), tempos = text(written), record = adopted(tempos, mine);
  const difference = piece === "setup" ? await setupDifference(mine, tempos, record, lang, location.root, file.name, marked)
    : posesDifference(mine, tempos, record, lang, file.name);
  return { marked, written, tempos, record, difference };
}

/** The autos a file holds, as taking them over finds them. */
interface AutosTakeOver {
  /** the record of what Tempo left there, when the autos are found as it left them. */
  left?: LeftAutos;
  /** the blocks tracked as the file holds them. */
  slices: PlainSlice[];
  /** Tempo's version of the main block, as a write would leave it in the file. */
  tempos: string;
  difference: HeldDifference | null;
}

/** The autos `source` holds (`held`), beside the block `block` that Tempo would write in their place. */
function autosTakeOver(lang: Lang, file: TeamFile, source: string, held: HeldAutos, block: RobotCodeFile): AutosTakeOver {
  const location = fileLocation(context().root, lang, file);
  const left = held.kind === "left" ? readTracking()[trackingKey(location.root, lang, location.path)]!.left! : undefined;
  const slices = left ? leftSlices(source, lang, left.slices)! : existingBlock(source, lang)!;
  const mine = slices.find((slice) => slice.id === "autos")?.text ?? "";
  // Java autos kept as class fields stay fields in Tempo's version.
  const fields = lang === "java" && /^\s*public final\s/m.test(mine);
  const sections = prepareSyncSections(source, lang, [{ id: "autos-imports", text: block.imports }, { id: "autos", text: block.body }],
    { slices, ...(fields ? { autosPlacement: "members" as const } : {}) });
  const tempos = patchPlainSource(source, lang, sections, slices).slices.find((slice) => slice.id === "autos")?.text ?? "";
  return { left, slices, tempos, difference: autosDifference(mine, tempos, lang, file.name, definitionsOf(block.body, lang), block.pathLinks ?? []) };
}

/**
 * How what `file` already holds of a piece differs from what Tempo would
 * write there now, for the Add to a file dialog to ask which stays. Null
 * when the file holds none of the piece, holds a clash, or holds what Tempo
 * would write: the config as read back, the waypoint constants, the path
 * and auto definitions. Names Tempo writes in full for the file, its comment
 * line and blank lines are no difference.
 */
export async function heldDifference(piece: Piece, lang: Lang, file: TeamFile): Promise<HeldDifference | null> {
  const { destinations } = context();
  const home: CodeHome = { path: file.path, kind: "block", ...(file.beside ? { beside: true as const } : {}) };
  const block = workspaceRobotFiles({ ...destinations, homes: { ...destinations.homes, [piece]: home } }, spellingOf(file.source, lang)).files.find((entry) => entry.id === piece);
  if (!block?.ready) return null;
  if (piece === "autos") {
    const held = heldAutos(lang, file);
    return held && held.kind !== "clash" ? autosTakeOver(lang, file, file.source, held, block).difference : null;
  }
  const held = heldBlock(piece, lang, file);
  return held && held.kind !== "clash" ? (await markedTakeOver(piece, lang, file, file.source, held, block)).difference : null;
}

/** Why a file whose definitions clash with Tempo's can't take a piece. */
export const clashText = (piece: Piece, name: string, names: readonly string[]) =>
  `${name} already defines ${names.join(", ")}. Remove or rename ${names.length === 1 ? "it" : "them"} there, then add the ${piece === "autos" ? "autos" : PIECE_NAME[piece].toLowerCase()} again.`;

/**
 * The spots `file` offers a piece. The autos go between the statements of a
 * constructor, and in Java also among the class's members or in a method of
 * their own. The config and the waypoints are members, so they go between a
 * class's members (Python: between the statements of the module).
 */
export function fileSpots(piece: Piece, lang: Lang, file: TeamFile): HomeSpot[] {
  if (piece === "autos") {
    return autosSlots(lang, file).map((slot, index) => ({ key: String(index), label: slot.label, line: lineOf(file.source, slot.offset),
      depth: slot.anchor.region === "constructor" ? 2 : 1, ...(slot.invalid ? { invalid: slot.invalid } : {}) }));
  }
  return memberSlots(file.source, lang).map((slot: MemberSlot, index) => ({ key: String(index), label: slot.label, line: slot.line + 1, depth: slot.depth + 1 }));
}

/** The version a take-over keeps, checked against how the file's and Tempo's differ: none is asked for when they don't. */
function chosen(difference: HeldDifference | null, choice: TakeOver | undefined, name: string): TakeOver | undefined {
  if (!difference) return undefined;
  if (!choice) throw new Error(`${name} and Tempo differ. Choose which version to keep.`);
  if (choice === "file" && difference.unreadable) throw new Error(difference.unreadable);
  return choice;
}

/**
 * Add to a file, last step: writes the piece's block at the spot chosen and
 * makes the file the piece's home, recording the class the block is in. A
 * backup of the file is kept. What the file already holds of the piece is
 * taken over where it is: a config or waypoints block between Tempo's
 * markers; a config constant or waypoint constants, which get Tempo's
 * markers around them (`heldBlock`); the autos Tempo left there, or code
 * defining the autos' names that Tempo can track as one block (`heldAutos`).
 * Code that states what Tempo would write is taken over with nothing else
 * changed. Code that differs (`heldDifference`) needs `choice`, and nothing
 * changes without it: "file" imports the file's version into the workspace
 * through read-back and leaves the code as it is, and "tempo" writes Tempo's
 * version over it. An import or write that fails leaves the file, the
 * record and the piece's home as they were. A file whose definitions clash
 * with the piece's and can't be taken over is refused. The file must still
 * be as `file` read it.
 */
export async function addToFile(piece: Piece, file: TeamFile, spot: string | null, choice?: TakeOver): Promise<void> {
  if (!isTauri()) throw new Error("Writing robot files requires the desktop app.");
  // the autos name the waypoints by the class their block is in now.
  await refreshHolders();
  // a config with edits nothing has taken stays where it is until they are resolved.
  if (piece === "setup") await settleConfigForMove();
  const { lang, root, destinations } = context();
  const before = destinations.homes[piece] ?? null;
  const base: CodeHome = { path: file.path, kind: "block", ...(file.beside ? { beside: true as const } : {}) };
  const issue = blockIssue(piece, file);
  if (issue) throw new Error(issue);
  const location = fileLocation(root, lang, file);
  const key = trackingKey(location.root, lang, location.path);
  setHome(piece, base);
  clearSync(piece);
  let took: HeldAutos["kind"] | HeldBlock["kind"] | undefined;
  let kept: TakeOver | undefined;
  /** the file and its record as they were, once this add changed either. */
  let applied: { source: string; contents: string; entry: WrittenFile | undefined } | undefined;
  try {
    const generated = workspaceRobotFiles(undefined, spellingOf(file.source, lang));
    const block = generated.files.find((entry) => entry.id === piece);
    if (!block?.ready) throw new Error("This code can't be generated yet. Fix what the Code screen reports, then add it.");
    await withSourceLock(async () => {
      const source = await readCodeFile(location.root, location.path);
      if (source !== file.source) throw new Error(`${file.name} changed while the spot was being chosen. Pick the file again.`);
      if (piece === "setup") {
        await refuseStrandedNames(block, lang, root, before, file, source);
        // a move changes no spelling, so a config can't go into a file that uses the other year's names.
        const has = fileYears(source, lang), holds = fileYears(block.body, lang);
        if (has.length && holds.some((year) => !has.includes(year))) throw new Error(`The robot config uses WPILib ${holds.join(" and ")} names and ${file.name} uses ${has.join(" and ")}. Make them match, then move the config.`);
      }
      let contents: string, owned: WrittenFile, home = base;
      const id = markedBlock(piece);
      if (id) {
        const held = heldBlock(piece, lang, file);
        if (held?.kind === "clash") throw new Error(clashText(piece, file.name, held.names));
        if (held) {
          const taken = await markedTakeOver(piece, lang, file, source, held, block);
          kept = chosen(taken.difference, choice, file.name);
          // the file's code stays as it is, between Tempo's markers, unless Tempo's version was chosen over it.
          contents = kept === "tempo" ? taken.written : taken.marked;
          const record = kept === "tempo" ? taken.tempos : taken.record;
          owned = piece === "setup" ? { block: record, setup: block.setup, setupImports: block.imports, ...spelledRecord(undefined, contents, lang, useSettingsStore.getState().wpilibYear) } : { poses: record, ...posesFor(block) };
          if (piece === "setup") guardSetup(block, source, contents, { block: true, ...(kept === "tempo" ? { replaces: true } : { keeps: true }) });
        } else {
          const slot = memberSlots(source, lang)[Number(spot)];
          if (!slot) throw new Error("Choose a spot for the block.");
          // the autos' blocks in the same file are Tempo's too, and carry no markers to tell them by.
          const autos = readTracking()[key]?.slices?.map((slice) => slice.text) ?? [];
          contents = withBlock(source, lang, id, block.imports, block.body, slot.className, slot, autos);
          const tempos = blockText(blockRegions(contents, lang, id).block!);
          owned = piece === "setup" ? { block: tempos, setup: block.setup, setupImports: block.imports, ...spelledRecord(undefined, contents, lang, useSettingsStore.getState().wpilibYear) } : { poses: tempos, ...posesFor(block) };
          if (piece === "setup") guardSetup(block, source, contents, { block: true });
        }
        const holder = readBlockHolder(lang, file, contents, id);
        if (holder) home = { ...base, holder };
        took = held?.kind;
      } else {
        let className: string | undefined;
        const held = heldAutos(lang, file);
        if (held?.kind === "clash") throw new Error(clashText(piece, file.name, held.names));
        if (held) {
          const taken = autosTakeOver(lang, file, source, held, block);
          kept = chosen(taken.difference, choice, file.name);
          const { left, slices } = taken;
          const main = locatePlainSource(source, lang, slices).regions.find((region) => region.id === "autos");
          className = left?.slices.find((slice) => slice.id === "autos")?.anchor?.className || (main && classAround(source, lang, main.start, main.end));
          contents = source;
          const tracked = trackingInWorkspace() ? anchorSlices(source, lang, slices, className) : slices;
          // the file's version is imported against Tempo's as the record: the main block reads back as an edit of it.
          owned = kept === "file" ? { slices: tracked.map((slice) => slice.id === "autos" ? { ...slice, text: taken.tempos } : slice),
            generated: definitionsOf(block.body, lang), ...(block.pathLinks ? { pathLinks: [...block.pathLinks] } : {}) }
            // the code is tracked as it is; the autos Tempo left there keep what read-back knew of them.
            : { slices: tracked, ...(left?.generated ? { generated: left.generated } : {}), ...(left?.pathLinks ? { pathLinks: left.pathLinks } : {}) };
          took = held.kind;
        } else {
          const slot = autosSlots(lang, file)[Number(spot)];
          if (!slot) throw new Error("Choose a spot for the block.");
          if (slot.invalid) throw new Error(`${slot.invalid}. Choose another spot.`);
          className = slot.anchor.className || undefined;
          const sections = prepareSyncSections(source, lang, [{ id: "autos-imports", text: block.imports }, { id: "autos", text: block.body }]);
          const placed = placeBlock(source, { lang, sections, className }, undefined, slot.anchor);
          contents = placed.contents;
          owned = { slices: trackingInWorkspace() ? anchorSlices(contents, lang, placed.slices, className) : placed.slices,
            generated: definitionsOf(block.body, lang), ...(block.pathLinks ? { pathLinks: [...block.pathLinks] } : {}) };
        }
        if (className) home = { ...base, className };
      }
      // the class the block is in is the home's from here on; nothing later reads it from the file's name.
      if (home !== base) setHome(piece, home);
      const tracking = readTracking();
      applied = { source, contents, entry: tracking[key] };
      if (contents !== source) await writeCodeFile(location.root, location.path, source, contents);
      tracking[key] = withPiece(tracking[key], piece, trackingInWorkspace() ? owned : asLocal(owned));
      saveTracking(tracking);
      if (piece === "setup" && kept !== "file") adoptPlacedText(contents, lang);
    });
    if (kept === "file") await takeFileVersion(readBackOf(piece)!);
    else if (kept === "tempo" && piece === "autos") {
      const autos = workspaceRobotFiles().files.find((entry) => entry.id === "autos");
      if (!autos?.ready) throw new StaleImportError("The autos changed while they were added. Add them again.");
      await writeRobotProject([autos]);
    }
  } catch (cause) {
    const undo = applied;
    if (undo) {
      await withSourceLock(async () => {
        // the markers this add put in come out again while the file is still as it left it.
        const now = await readCodeFile(location.root, location.path).catch(() => null);
        if (undo.contents !== undo.source && now === undo.contents) await writeCodeFile(location.root, location.path, now, undo.source);
        const tracking = readTracking();
        if (undo.entry) tracking[key] = undo.entry; else delete tracking[key];
        saveTracking(tracking);
      }).catch(() => { /* the home still goes back, and the reason the add failed is the one reported. */ });
    }
    setHome(piece, before);
    clearSync(piece);
    throw cause;
  }
  const marked = piece !== "autos";
  logActivity({ tone: "success", icon: "check", title: `Added the ${PIECE_NAME[piece].toLowerCase()} to ${file.name}`,
    detail: kept === "file" ? `Kept the file's version${took === "replace" && marked ? " and added Tempo's marker comments. A backup was kept." : ". The file was not changed."}`
      : kept === "tempo" ? "Tempo's version replaced the code there. A backup was kept."
        : took === "replace" && marked ? "Added Tempo's marker comments around the code there. A backup was kept."
          : took ? "The file was not changed." : "A backup was kept.", actions: [], file: piece });
}

/**
 * Stop writing: the piece has no file any more and is shown to copy. Live
 * update, Write and read-back leave the file alone, and the file keeps the
 * code it holds now. What Tempo wrote there is forgotten, except autos in a
 * team file: the record of them stays as what Tempo left behind, so adding
 * the autos to that file again takes them over.
 */
export async function removeHome(piece: Piece): Promise<void> {
  const { lang, root, destinations } = context();
  const home = destinations.homes[piece];
  if (!home) return;
  const location = fileLocation(root, lang, home);
  const key = trackingKey(location.root, lang, location.path);
  // the home goes first, so a write waiting for the source lock finds nothing to write.
  setHome(piece, null);
  clearSync(piece);
  await withSourceLock(async () => piece === "autos" && home.kind === "block" ? leaveAutos(key) : forgetTracking(key, piece));
  logActivity({ tone: "muted", icon: "pause", title: `Stopped writing ${home.path.split("/").at(-1)}`,
    detail: "The file was left as it is.", actions: [] });
}
