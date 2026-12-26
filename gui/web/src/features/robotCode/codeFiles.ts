// The Code screen's list: the pieces of generated code, then each other file
// Tempo writes or reads in the robot project. A piece with a file shows its
// status, the event that needs attention and the two texts its diff compares;
// one without shows its code to copy. Live update runs per file, and each
// read-back reports on the file it reads.
import type { Lang } from "../../planner/types";
import { plural } from "../../vocabulary/text";
import type { IconName } from "../../icons";
import type { SyntaxLanguage } from "../../components/code/SyntaxCode";
import { fileDiff } from "./codeDiff";
import { defaultSymbol } from "../../code/autoIr";
import type { AutoProject, PathProject } from "../../workspace/projectStore";
import type { PlainSlice } from "../sync/plainSource";
import { liveOn, readBackOf, readBackOn, type FileSyncs, type SyncFileId, type SyncStatus } from "../sync/syncStore";
import type { BlockSpot, FilePreview, StaleSetup } from "./projectSync";
import type { OldSetup, UnreadSetup } from "./oldSetup";
import type { CodePiece, RobotCodeFile } from "./projectFiles";
import { PIECE_NAME, type Piece } from "./destinations";
import type { ReadBackKind, ReadBackStatus, RemovedDocuments } from "./readBack";
import type { CodeFileId } from "./codeScreenStore";
import { constantsFileId } from "./constantsFiles";
import type { DiscoveredBinding } from "../bindings/codeDiscovery";
import type { ProcessorState } from "./buildGradle";
import { bindingsFile } from "./bindingsCodeFile";
import { packBehindSummary } from "../packs/packDiff";
import type { AutosCreation, FoundCreation } from "./autosCreation";

export type Tone = "danger" | "info" | "accent" | "success" | "muted";

export type CardActionId = "write-now" | "overwrite" | "forget" | "place" | "restore-removed" | "copy-field" | "live-on"
  | "open-doc" | "open-robot" | "open-library" | "add-library" | "rescan" | "choose-project" | "setup-docs"
  | "add-processor" | "undo-processor" | "dismiss-processor" | "show-gradle" | "mark-command" | "dismiss-mark"
  | "use-file" | "always-code" | "undo-import" | "migrate-setup" | "confirm-setup" | "copy-call" | "keep-code" | "create-file" | "add-to-file" | "export-pack";

export interface CardAction {
  id: CardActionId;
  label: string;
  title?: string;
  primary?: boolean;
  /** the lesson hook on the button. */
  tutorial?: string;
  /** the document `open-doc` opens. */
  doc?: { view: "path" | "auto"; id: string };
  /** the command `mark-command` marks. */
  name?: string;
  disabled?: boolean;
  /** the import `undo-import` puts back. */
  importId?: number;
}

/** An import a file's card offers to undo, in display words. */
export interface ImportView {
  id: number;
  /** a conflict settled with the file's version, and who chose it. */
  resolved?: "you" | "policy";
  names: string[];
  /** each changed setting as the card shows it, "label old -> new", and the Robot card it landed on; empty for documents. */
  changes: { text: string; card: string; before: string }[];
}

export interface FileCard {
  tone: Tone;
  icon: IconName;
  title: string;
  lines: { key?: string; text: string }[];
  actions: CardAction[];
}

export interface CodeFile {
  id: CodeFileId;
  group: "writes" | "reads";
  /** the file's name, or for a piece with no file, the configure call and the game pack, what the row is. */
  name: string;
  /** the piece of generated code this row is. */
  piece?: Piece;
  /** code that is only shown to copy: nothing in the robot project to compare it with or write. */
  copyOnly?: boolean;
  /** the folder the file sits in, relative to the robot project, ending in a slash. */
  dir: string;
  /** what the file feeds and its state, under its name in the list: set for the files Tempo reads and for build.gradle. */
  what?: string;
  /** the row's state in the list; its text is empty for code that is only shown. */
  chip: { text: string; tone: Tone };
  needs: boolean;
  /** runs of lines the next write adds or removes. */
  changes: number;
  card: FileCard | null;
  /** the file as Live update knows it, for a file Tempo writes code into. */
  sync?: SyncFileId;
  /** Tempo writes every line of the file. */
  whole: boolean;
  /** the file has a block of Tempo's that Place can show. */
  place: boolean;
  /** the file now (null: not there yet, or not read) and as the next write leaves it. */
  before: string | null;
  after: string | null;
  slices?: readonly PlainSlice[];
  /** New code tracking on: where Tempo's block sits now and after the next write, which moves it when they differ. */
  spot?: BlockSpot;
  moves?: boolean;
  /** New code tracking on: Tempo can't find its block in the file, and Place asks to be pointed to it. */
  lost?: boolean;
  /** New code tracking on: why the spot chosen in Place can't take the block. */
  unplaced?: string;
  generated?: RobotCodeFile;
  packId?: string | null;
  language: SyntaxLanguage;
  location?: { root: string; path: string };
  /** the team file that still holds Tempo's old setup block, on the setup file. */
  oldSetup?: OldSetup;
  /** where the robot config is now, when the next write of the setup file moves it. */
  movesFrom?: StaleSetup[];
}

export interface DeployState {
  /** the robot project's copy, null when it has none, undefined while it is read. */
  copy: string | null | undefined;
  contents: string;
  path: string;
  root: string;
  error?: string;
}

/** one connected constants file; `path` is relative to `root`. */
export interface ConstantsState {
  path: string;
  root: string;
  source: string | null;
  /** how many of its constants a binding reads. */
  bound: number;
  /** the binding expressions that read this file's constants. */
  names: readonly string[];
  /** the public constants it declares that resolve; undefined until it is read. */
  count?: number;
  error?: string | null;
}

export interface BindingsState {
  state: "unconfigured" | "reading" | "error" | "ready";
  setup: boolean;
  /** what robot code marks, then the commands Tempo's autos use that nothing marks (`spotted`). */
  found: readonly (DiscoveredBinding & { inLibrary: boolean })[];
  problems: readonly string[];
  /** the annotation processor in build.gradle; null when that isn't known (not Java, or not read yet). */
  processor: ProcessorState | null;
  /** Library commands Tempo's autos use that carry no @TempoCommand, offered for marking. */
  markable: readonly { name: string; call: boolean; line: number; file: string }[];
}

export interface CodeFilesInput {
  desktop: boolean;
  /** the browser build, which only shows and copies the code. */
  browser?: boolean;
  root: string;
  lang: Lang;
  generated: readonly RobotCodeFile[];
  /** every piece as it is shown to copy. */
  pieces: readonly CodePiece[];
  /** the configure call. */
  call?: string;
  /** the line that creates the autos class, when Tempo writes the autos as a whole file. */
  creation?: AutosCreation | null;
  /** where the robot project creates that class; undefined while it is not read. */
  created?: readonly FoundCreation[];
  /** the active game pack's TOML, which the browser build exports. */
  pack?: string | null;
  packId?: string | null;
  generationError: string | null;
  previews: ReadonlyMap<RobotCodeFile["id"], FilePreview> | null;
  /** the switch for every file. */
  master: boolean;
  live: FileSyncs;
  status: Partial<Record<SyncFileId, SyncStatus>>;
  /** files Live update writes in a moment. */
  pending: Partial<Record<SyncFileId, number>>;
  /** sync status messages as display text. */
  statusText: (status: SyncStatus) => string;
  readBack: Partial<Record<ReadBackKind, ReadBackStatus | null>>;
  removed: RemovedDocuments | null;
  forgettable: (kind: ReadBackKind) => boolean;
  deploy: DeployState | null;
  constants: readonly ConstantsState[];
  bindings: BindingsState | null;
  /** a team file that marks an old setup block with comments, which nothing tracks. */
  markedSetup?: OldSetup | null;
  /** the old setup block a migration stopped at because it could not read it. */
  unreadSetup?: UnreadSetup | null;
  /** the build.gradle row, made by buildGradle.ts. */
  gradle?: CodeFile | null;
  paths: Readonly<Record<string, PathProject>>;
  autos: Readonly<Record<string, AutoProject>>;
  /** the import a read-back status reports, while Undo can still put it back. */
  imports?: (id: number | undefined) => ImportView | null;
}

export const changesText = (count: number) => plural(count, "change");
const splitPath = (path: string) => {
  const at = path.lastIndexOf("/");
  return { dir: at >= 0 ? path.slice(0, at + 1) : "", name: at >= 0 ? path.slice(at + 1) : path };
};
const syntaxOf = (lang: Lang): SyntaxLanguage => lang;

/** the document a symbol in the autos file defines, matched by its code name. */
function documentOf(symbol: string, input: CodeFilesInput, file?: RobotCodeFile): CardAction["doc"] | undefined {
  const link = file?.pathLinks?.find((entry) => entry.symbol === symbol);
  if (link && input.paths[link.id]) return { view: "path", id: link.id };
  const named = <T extends { id: string; name: string; codeName?: string }>(docs: Record<string, T>, fallback: string) =>
    Object.values(docs).find((doc) => (doc.codeName || defaultSymbol(doc.name, fallback, input.lang)) === symbol);
  const auto = named(input.autos, "auto");
  if (auto) return { view: "auto", id: auto.id };
  const path = named(input.paths, "path");
  return path ? { view: "path", id: path.id } : undefined;
}

/** "Open in Autos" or "Open in Paths" for the document a read-back message names first. */
function openDocument(message: string, input: CodeFilesInput, file?: RobotCodeFile): CardAction[] {
  const symbol = /^(\w+) (?:changed in both|was removed from)/.exec(message)?.[1];
  const doc = symbol ? documentOf(symbol, input, file) : undefined;
  return doc ? [{ id: "open-doc", doc, label: doc.view === "auto" ? "Open in Autos" : "Open in Paths" }] : [];
}

/** what a both-changed conflict names first: the document's name, the robot setup, or the constant. */
function conflictSubject(message: string, input: CodeFilesInput, file?: RobotCodeFile): string {
  if (/^Robot configuration /.test(message)) return "The robot config";
  const symbol = /^(\w+) (?:changed in both|was (?:removed from|renamed in))/.exec(message)?.[1];
  const doc = symbol ? documentOf(symbol, input, file) : undefined;
  const name = doc && (doc.view === "auto" ? input.autos[doc.id]?.name : input.paths[doc.id]?.name);
  return name ?? symbol ?? "This code";
}

/** Keep my code, on the robot config's file: Tempo stops writing it, and Robot stops being the source of the config in it. */
const KEEP_CODE: CardAction = { id: "keep-code", label: "Keep my code",
  title: "Tempo stops writing this file and leaves it as it is" };

/** Where an exported game pack goes for the robot to read it: the title of the game pack row's card. */
export const PACK_GOES = "The robot reads this from deploy/tempo/game.toml";

/** The card that offers to split an old setup block in the team file `name`. */
const splitCard = (name: string): FileCard => ({ tone: "accent", icon: "warning", title: `${name} still has Tempo's old setup block`,
  lines: [{ text: "Splitting it leaves the configure call as your code and the robot config as a block Tempo writes. Backups are kept." }],
  actions: [{ id: "migrate-setup", label: "Split the block…", primary: true }] });

/** The card for a definition the file and Tempo both changed: keep either version, or let code win from now on. */
function versionsCard(readBack: ReadBackStatus, input: CodeFilesInput, file: RobotCodeFile): FileCard {
  return { tone: "danger", icon: "error", title: `${conflictSubject(readBack.message, input, file)} changed in this file and in Tempo`,
    lines: [{ key: "What changed:", text: readBack.message },
      { key: "Until you pick one,", text: "Live update skips this file. Other files keep updating." }],
    actions: [
      { id: "use-file", label: "Use the file's version", title: "Imports the file edit into Tempo and drops the Tempo change" },
      { id: "overwrite", label: "Use Tempo's version", primary: true, title: "Overwrites the edit; the file is backed up first" },
      { id: "always-code", label: "Always use my code",
        title: "Turns on My code wins for this project: edits in your code are taken as correct unless Tempo can't read them" },
      ...(file.id === "setup" ? [KEEP_CODE] : []),
      ...openDocument(readBack.message, input, file)] };
}

/** The card for an import Undo can still put back. */
function importCard(readBack: ReadBackStatus, view: ImportView | null, input: CodeFilesInput): FileCard {
  const restore = input.removed && /^Removed/.test(readBack.message)
    ? [{ id: "restore-removed" as const, label: "Restore", title: "Puts back what the file no longer defines" }] : [];
  if (!view) return { tone: "info", icon: "import", title: "Imported from this file", lines: [{ text: readBack.message }], actions: restore };
  const undo = (label: string, title: string): CardAction => ({ id: "undo-import", label, title, importId: view.id });
  const names = view.names.join(", ");
  if (view.resolved) {
    const docs = view.names.flatMap((name) => {
      const auto = Object.values(input.autos).find((entry) => entry.name === name);
      return auto ? [{ id: "open-doc" as const, label: "Open in Autos", doc: { view: "auto" as const, id: auto.id } }] : [];
    }).slice(0, 1);
    return { tone: "info", icon: "import", title: `Imported ${names} from this file`,
      lines: [{ key: view.resolved === "policy" ? "Your code won:" : "You picked the file's version:", text: `${names} now matches ${readBack.file}.` },
        { key: "Dropped:", text: `the Tempo edit to ${names}. Undo puts it back and asks you instead.` }],
      actions: [undo("Undo", "Puts the Tempo edit back and shows the conflict"), ...docs] };
  }
  if (view.changes.length) {
    const one = view.changes.length === 1 && view.changes[0].before;
    return { tone: "info", icon: "import", title: `Imported ${plural(view.changes.length, "edit")} from this file`,
      lines: view.changes.map((change) => ({ text: `${change.text}, now in Robot › ${change.card}.` })),
      actions: [undo("Undo import", one ? `Puts ${one} back and rewrites the file` : "Puts the old values back and rewrites the file"),
        { id: "open-robot", label: "Open Robot" }] };
  }
  return { tone: "info", icon: "import", title: "Imported from this file", lines: [{ text: readBack.message }],
    actions: [undo("Undo import", "Puts back what Tempo had and rewrites the file"), ...restore] };
}

function writtenFile(file: RobotCodeFile, input: CodeFilesInput): CodeFile {
  const preview = input.previews?.get(file.id);
  const location = preview?.location;
  const { dir, name } = splitPath(location?.path ?? file.destination.path);
  // with no robot project to read (the web build, or none chosen yet) the code shows as generated, with nothing to change.
  const reads = input.desktop && !!input.root;
  // a file that can't be prepared shows as it is now, with nothing to change.
  const after = !file.ready ? null : preview?.contents ?? (preview?.error ? preview.source : reads ? null : file.text);
  const before = preview ? preview.source : reads ? null : after;
  const changes = preview && !preview.error && after !== null ? fileDiff(before ?? "", after).changes : 0;
  const live = input.live[file.id];
  const on = liveOn(input, file.id);
  const status = input.status[file.id];
  const kind = readBackOf(file.id);
  const readBack = kind && readBackOn(input, kind) ? input.readBack[kind] : undefined;
  const old = file.id === "setup" ? preview?.oldSetup ?? input.markedSetup ?? undefined : undefined;
  const migrate = (blocked: boolean): FileCard => {
    const card = splitCard(old!.name);
    return blocked ? { ...card, tone: "danger", lines: [...card.lines, { key: "Until then,", text: "Tempo doesn't write this file." }] } : card;
  };
  const unread = old && input.unreadSetup?.root === old.root && input.unreadSetup.path === old.path ? input.unreadSetup : null;
  const pasteByHand = (stopped: UnreadSetup): FileCard => ({ tone: "danger", icon: "error", title: `Tempo can't read its old setup block in ${stopped.name}`,
    lines: [stopped.line ? { key: `Line ${stopped.line}:`, text: `${stopped.text} ${stopped.reason}` } : { key: "Why:", text: stopped.reason },
      { key: "Nothing was changed.", text: `Paste the new call over the old block in ${stopped.name} by hand, then confirm.` },
      { key: "Until then,", text: "Tempo doesn't write this file." }],
    actions: [{ id: "confirm-setup", label: "I pasted the call", primary: true, title: `Checks the call in ${stopped.name}, then writes the config. A backup of each file replaced is kept.` },
      { id: "copy-call", label: "Copy the call" }, { id: "migrate-setup", label: "Try again…" }] });
  const base: CodeFile = {
    id: file.id, group: "writes", name, dir, piece: file.id, what: PIECE_NAME[file.id],
    chip: { text: "Up to date", tone: "success" }, needs: false, changes, card: null, sync: file.id, whole: file.wholeFile,
    place: !file.wholeFile && file.id === "autos", before, after, slices: preview?.slices ?? (preview?.error ? [] : undefined), generated: file, language: syntaxOf(input.lang), location,
    ...(preview?.spot ? { spot: preview.spot } : {}), ...(preview?.moves ? { moves: true } : {}),
    ...(preview?.lost || readBack?.lost ? { lost: true } : {}), ...(preview?.unplaced ? { unplaced: preview.unplaced } : {}),
    ...(old ? { oldSetup: old } : {}), ...(preview?.movesFrom ? { movesFrom: preview.movesFrom } : {}),
  };
  const needs = (card: FileCard): CodeFile => ({ ...base, needs: true, chip: { text: "Needs you", tone: "danger" }, card });
  if (!file.ready) {
    const card: FileCard = { tone: "danger", icon: "error", title: "This code can't be generated yet",
      lines: [{ text: input.generationError ?? "Robot code is incomplete." }], actions: [] };
    return input.desktop && input.root ? needs(card) : { ...base, chip: { text: "Can't generate", tone: "danger" }, card };
  }
  if (!input.root) {
    return { ...base, chip: { text: "No project", tone: "muted" }, card: { tone: "info", icon: "info", title: "Choose the robot project",
      lines: [],
      actions: [{ id: "choose-project", label: "Open Project", primary: true, title: "Choose the robot project on the Project tab" }] } };
  }
  if (readBack?.state === "conflict" && readBack.versions) return needs(versionsCard(readBack, input, file));
  if (preview?.edited) {
    return needs({ tone: "danger", icon: "error", title: `${name} changed outside Tempo`,
      lines: [{ key: "In the file:", text: readBack && readBack.state !== "imported" ? readBack.message
        : "edits Tempo couldn't read back." },
        { key: "Until you pick one,", text: "Tempo doesn't write this file." }],
      actions: [{ id: "overwrite", label: "Use Tempo's version", primary: true, title: "Overwrites the edit; the file is backed up first" },
        ...(file.id === "setup" ? [KEEP_CODE] : []), ...(readBack ? openDocument(readBack.message, input, file) : [])] });
  }
  if (base.lost) {
    return needs({ tone: "danger", icon: "search", title: "Tempo can't find its block",
      lines: [{ key: "Why:", text: `the code Tempo wrote in ${name} was moved or edited where Tempo can't match it.` },
        { key: "Until then,", text: "Live update skips this file. Other files keep updating." }],
      actions: [{ id: "place", label: "Point to it in Place", primary: true, title: "Shows the file's outline to choose where Tempo's block is now, or a spot to place it again" }] });
  }
  if (readBack && readBack.state !== "imported") {
    const conflict = readBack.state === "conflict";
    return needs({ tone: "danger", icon: "error", title: conflict ? "Changed in this file and in Tempo" : "Tempo can't read this file's edit",
      lines: [{ key: conflict ? "What changed:" : "Why:", text: readBack.message },
        { key: "Until then,", text: "Live update skips this file. Other files keep updating." }],
      actions: [...(!conflict && kind && input.forgettable(kind) ? [{ id: "forget" as const, label: "Forget what Tempo wrote",
        title: "Takes the Tempo code the file holds now as what Tempo wrote, or forgets it when there is none. The next write replaces that code with Tempo's and keeps a backup, or places it again." }] : []),
      ...openDocument(readBack.message, input, file)] });
  }
  if (unread) return needs(pasteByHand(unread));
  if (preview?.oldSetup) return needs(migrate(true));
  if (preview?.error && preview.unplaced) {
    return needs({ tone: "danger", icon: "warning", title: "The spot chosen in Place can't take the block",
      lines: [{ key: "Why:", text: preview.unplaced }, { key: "Until then,", text: "Tempo doesn't write this file." }],
      actions: [{ id: "place", label: "Place…", primary: true, title: "Choose another spot" }] });
  }
  if (preview?.error) {
    return needs({ tone: "danger", icon: "error", title: "Tempo can't write this file", lines: [{ text: preview.error }], actions: [] });
  }
  if (live?.paused === "scope") {
    return needs({ tone: "danger", icon: "pause", title: "Live update paused",
      lines: [{ text: "The robot project, the language or this code's file changed. Check where it is written now, then turn Live update on." }],
      actions: [{ id: "live-on", label: "Turn Live update on", primary: true }] });
  }
  if (status?.state === "blocked") {
    return needs({ tone: "danger", icon: "error", title: "Live update stopped", lines: [{ text: input.statusText(status) },
      { key: "Until then,", text: "Live update skips this file. Other files keep updating." }],
      actions: [{ id: "write-now", label: "Try again", title: "Reads the file back and writes this file" }] });
  }
  const chip = { text: changesText(changes), tone: "accent" as const };
  if (changes > 0 && on && (input.pending[file.id] !== undefined || status?.state === "pending")) {
    return { ...base, chip, card: { tone: "accent", icon: "pencil", title: "Writing in a moment",
      lines: [],
      actions: [{ id: "write-now", label: "Write now", title: "Writes this file only" }] } };
  }
  if (changes > 0 && preview?.movesFrom?.length) {
    const from = preview.movesFrom.map((stale) => stale.name).join(", ");
    return { ...base, chip, card: { tone: "accent", icon: "grip", title: `The robot config moves here from ${from}`,
      lines: [{ text: preview.movesFrom.some((stale) => stale.kind === "block") ? `Writing takes the config block out of ${from} and keeps a backup.`
        : `${from} is no longer written. Delete it once your call stops using it.` },
      { key: "After writing,", text: "change the fifth argument of your configure call. Checks shows what it passes." }],
      actions: [{ id: "write-now", label: "Write now", primary: !on, title: "Writes this file only" }] } };
  }
  if (changes > 0 && preview?.replaces) {
    return { ...base, chip, card: { tone: "accent", icon: "warning", title: "Tempo's version replaces an edit",
      lines: [{ key: "In the file:", text: "the robot config was edited outside Tempo." },
        { key: "Read edits back is off,", text: "so the next write replaces that edit with Tempo's and keeps a backup." }],
      actions: [{ id: "write-now", label: "Write now", primary: !on, title: "Writes this file only" }] } };
  }
  if (preview?.unplaced) {
    return { ...base, chip: changes > 0 ? { text: changesText(changes), tone: "accent" } : base.chip, card: { tone: "accent", icon: "warning",
      title: "The spot chosen in Place can't take the block",
      lines: [{ key: "Why:", text: preview.unplaced }, { key: "Until then,", text: "Tempo writes the block where it is now." }],
      actions: [{ id: "place", label: "Place…", primary: true, title: "Choose another spot" }] } };
  }
  if (changes > 0 && preview?.moves) {
    return { ...base, chip, card: { tone: "accent", icon: "grip", title: "Moves on the next write",
      lines: [{ text: `Tempo's block moves to the spot chosen in Place. Moving it rewrites ${name} once. A backup is kept.` }],
      actions: [{ id: "place", label: "Place…", title: "Shows where the block goes" }, { id: "write-now", label: "Write now", primary: !on, title: "Writes this file only" }] } };
  }
  if (changes > 0) {
    return { ...base, chip, card: { tone: "accent", icon: "pencil",
      title: before === null ? "Not written yet" : "Changes waiting",
      lines: [{ text: on ? "Live update writes them with the next change."
        : input.master ? "Live update is off for this file. Write now to apply them." : "Live update is off for every file. Write now to apply them." }],
      actions: [{ id: "write-now", label: "Write now", primary: !on, title: "Writes this file only" }] } };
  }
  if (old) return { ...base, card: migrate(false) };
  if (readBack?.state === "imported" && /^(Imported|Removed)/.test(readBack.message)) {
    return { ...base, chip: { text: "Imported", tone: "info" }, card: importCard(readBack, input.imports?.(readBack.importId) ?? null, input) };
  }
  return base;
}

/**
 * The field copy: the active game pack's TOML in the robot project's deploy
 * folder. Its Live update is its own and starts off; while the copy is behind,
 * the card says what changed in Field.
 */
function deployFile(input: CodeFilesInput, deploy: DeployState): CodeFile {
  const { dir, name } = splitPath(deploy.path);
  const changes = deploy.copy === undefined || deploy.error ? 0 : fileDiff(deploy.copy ?? "", deploy.contents).changes;
  const base: CodeFile = {
    id: "deploy", group: "writes", name, dir, packId: input.packId,
    chip: { text: "Up to date", tone: "success" }, needs: false, changes, card: null, sync: "deploy", whole: true, place: false,
    before: deploy.copy ?? null, after: deploy.contents, language: "toml", location: { root: deploy.root, path: deploy.path },
  };
  const needs = (card: FileCard): CodeFile => ({ ...base, needs: true, chip: { text: "Needs you", tone: "danger" }, card });
  if (deploy.error) return { ...base, chip: { text: "Can't read", tone: "danger" }, needs: true,
    card: { tone: "danger", icon: "error", title: "Tempo can't read the robot's field copy", lines: [{ text: deploy.error }], actions: [] } };
  if (deploy.copy === undefined) return { ...base, chip: { text: "Reading", tone: "muted" } };
  const on = liveOn(input, "deploy");
  const status = input.status.deploy;
  const copy: CardAction = { id: "copy-field", label: "Copy field", primary: true, title: "Replaces the file and keeps a backup", tutorial: "code-copy-field" };
  if (input.live.deploy?.paused === "scope") {
    return needs({ tone: "danger", icon: "pause", title: "Live update paused",
      lines: [{ text: "The robot project or language changed. Check the destination, then turn Live update on to copy the field there." }],
      actions: [{ id: "live-on", label: "Turn Live update on", primary: true }] });
  }
  if (on && status?.state === "blocked") {
    return needs({ tone: "danger", icon: "error", title: "Live update stopped", lines: [{ text: input.statusText(status) },
      { key: "Until then,", text: "Live update skips this file. Other files keep updating." }],
      actions: [{ ...copy, label: "Try again", primary: false }] });
  }
  if (!changes) return base;
  const summary = packBehindSummary(deploy.copy, deploy.contents);
  const behind = summary ? [{ key: "In Field:", text: summary.replace(/ in Field\.$/, ".") }] : [];
  const chip = { text: changesText(changes), tone: "accent" as const };
  if (on && (input.pending.deploy !== undefined || status?.state === "pending")) {
    return { ...base, chip, card: { tone: "accent", icon: "pencil", title: "Writing in a moment",
      lines: behind,
      actions: [{ ...copy, label: "Write now", primary: false, title: "Writes this file only" }] } };
  }
  if (on) {
    return { ...base, chip, card: { tone: "accent", icon: "pencil", title: deploy.copy === null ? "Not written yet" : "Changes waiting",
      lines: [...behind, { text: "Live update writes them with the next change." }],
      actions: [{ ...copy, label: "Write now", primary: false, title: "Writes this file only" }] } };
  }
  return { ...base, chip: { text: "Not live · differs", tone: "accent" }, card: { tone: "accent", icon: "warning",
    title: deploy.copy === null ? "The robot has no field copy" : "The robot's field is behind",
    lines: [...behind, { text: input.master ? "Live update is off for this file. Copy the field to update the robot."
      : "Live update is off for every file. Copy the field to update the robot." }],
    actions: [copy] } };
}

function constantsFile(input: CodeFilesInput, constants: ConstantsState, index: number): CodeFile {
  const { dir, name } = splitPath(constants.path);
  const bound = constants.count === undefined ? `${plural(constants.bound, "constant")} bound`
    : constants.count === 0 ? "no constants to bind" : `${constants.bound} of ${plural(constants.count, "constant")} bound`;
  return {
    id: constantsFileId(index, constants.path), group: "reads", name, dir, what: `Feeds Robot · ${bound}`,
    chip: constants.error ? { text: "Can't read", tone: "danger" } : { text: "Read just now", tone: "muted" },
    needs: false, changes: 0, whole: false, place: false, before: constants.source, after: constants.source,
    language: syntaxOf(input.lang), location: { root: constants.root, path: constants.path },
    card: constants.error ? { tone: "danger", icon: "error", title: "Tempo can't read this file", lines: [{ text: constants.error }],
      actions: [{ id: "open-robot", label: "Open Robot" }] } : null,
  };
}

/** A row whose code is only shown: nothing in a robot project to compare it with. */
function shownRow(id: CodeFileId, name: string, text: string | null, input: CodeFilesInput, rest: Partial<CodeFile> = {}): CodeFile {
  return { id, group: "writes", name, dir: "", chip: { text: "", tone: "muted" }, needs: false, changes: 0, card: null, whole: true, place: false,
    before: text, after: text, language: syntaxOf(input.lang), copyOnly: true, ...rest };
}

/** "1 argument", "3 arguments". */
const argumentsText = (count: number) => plural(count, "argument");

/**
 * The line that creates the autos class, to copy. With the robot project read,
 * it needs the team until the project creates the class with as many
 * arguments as its constructor takes: the autos register only once it is
 * created, and a command first used or last removed changes what it takes.
 */
function creationRow(creation: AutosCreation, input: CodeFilesInput): CodeFile {
  const base = shownRow("create", "Create the autos", creation.text, input);
  if (!input.desktop || input.browser || !input.root || !input.created) return base;
  const taken = creation.parameters.length;
  const right = input.created.find((found) => found.arguments === taken);
  if (right) return { ...base, what: `${right.file}, line ${right.line}`, chip: { text: "In your code", tone: "success" } };
  const needs = ({ what, ...card }: FileCard & { what: string }): CodeFile => ({ ...base, what, needs: true, chip: { text: "Needs you", tone: "danger" }, card });
  const wrong = input.created[0];
  if (wrong) {
    return needs({ tone: "danger", icon: "error", title: `${creation.className} takes ${argumentsText(taken)} now`,
      what: `${wrong.file}, line ${wrong.line} · passes ${argumentsText(wrong.arguments)}, takes ${taken}`,
      lines: [{ key: `${wrong.file}, line ${wrong.line}:`, text: `passes ${argumentsText(wrong.arguments)}. Change it to the line shown here.` }], actions: [] });
  }
  return needs({ tone: "danger", icon: "warning", title: `Your code doesn't create ${creation.className} yet`, what: "not found",
    lines: [{ text: `Its autos reach the chooser once it's created. ${input.lang === "cpp" ? "Copy this into the class that holds your drivetrain, below the drivetrain member."
      : "Copy this into your robot code where it runs once at startup, after the configure call."}` }],
    actions: [] });
}

/**
 * A piece with no file: its code to copy. With a robot project open in the
 * desktop app, a card offers the two ways to give it a file.
 */
function copyRow(piece: CodePiece, input: CodeFilesInput): CodeFile {
  const base = shownRow(piece.id, PIECE_NAME[piece.id], piece.ready ? piece.text : null, input, { piece: piece.id });
  if (!piece.ready) {
    return { ...base, chip: { text: "Can't generate", tone: "danger" }, card: { tone: "danger", icon: "error", title: "This code can't be generated yet",
      lines: [{ text: input.generationError ?? "Robot code is incomplete." }], actions: [] } };
  }
  if (input.browser || !input.desktop) return base;
  if (!input.root) {
    return { ...base, chip: { text: "No project", tone: "muted" }, card: { tone: "info", icon: "info", title: "Choose the robot project to write this to a file",
      lines: [], actions: [{ id: "choose-project", label: "Open Project", primary: true, title: "Choose the robot project on the Project tab" }] } };
  }
  return { ...base, chip: { text: "No file", tone: "muted" }, card: { tone: "info", icon: "info", title: "Write this to a file",
    lines: [],
    actions: [{ id: "create-file", label: "Create a file…", primary: true, tutorial: `code-create-${piece.id}`, title: "Choose the new file's name and folder" },
      { id: "add-to-file", label: "Add to a file…", tutorial: `code-add-${piece.id}`, title: "Pick one of your files and the spot for Tempo's block" }] } };
}

/** Every row the Code screen lists: the pieces of generated code first. */
export function codeFiles(input: CodeFilesInput): CodeFile[] {
  const homed = (id: Piece) => input.desktop && !input.browser ? input.generated.find((entry) => entry.id === id) : undefined;
  const files: CodeFile[] = (["autos", "poses", "setup"] as const).flatMap((id) => {
    const file = homed(id);
    if (file) return [writtenFile(file, input)];
    const piece = input.pieces.find((entry) => entry.id === id);
    if (!piece) return [];
    const row = copyRow(piece, input);
    // an old setup block in a team file is split before the config gets a file any other way.
    const old = id === "setup" && input.desktop && input.root ? input.markedSetup : null;
    return [old ? { ...row, oldSetup: old, card: splitCard(old.name) } : row];
  });
  if (input.call) files.push(shownRow("call", "Configure call", input.call, input));
  if (input.creation) files.push(creationRow(input.creation, input));
  if (input.browser && input.pack) {
    files.push(shownRow("pack", "Game pack", input.pack, input, { language: "toml", packId: input.packId,
      card: { tone: "info", icon: "info", title: PACK_GOES, lines: [], actions: [{ id: "export-pack", label: "Export TOML", primary: true }] } }));
  }
  if (input.deploy) files.push(deployFile(input, input.deploy));
  if (input.gradle) files.push(input.gradle);
  input.constants.forEach((constants, index) => files.push(constantsFile(input, constants, index)));
  if (input.bindings && input.bindings.state !== "unconfigured") files.push(bindingsFile(input.lang, input.bindings));
  return files;
}
