// Desktop read-back for the files Robot Code writes. When a destination on
// disk no longer matches what Tempo wrote there, the edited path and auto
// definitions, or the edited robot config, are parsed and applied to the
// workspace; the file then becomes Tempo's again, so the next write proceeds.
// The autos class, the setup file and the poses are whole files; autos
// written into a team class are the blocks Tempo tracks there.
import { useEffect } from "react";
import { escapeRegExp } from "../../code/codeSyntax";
import { create } from "zustand";
import type { Lang } from "../../planner/types";
import { formatQuantityText, type QuantityText } from "../../units/measurements";
import { invoke, isTauri } from "../../platform/tauriBridge";
import { robotFilesCurrent, robotFilesWritable, useRobotFilesWritable, workspaceGeneration } from "../../workspace/activity";
import { useProjectStore, type AutoProject, type PathProject } from "../../workspace/projectStore";
import { definitionSources, definitionStatements, emitDocumentCode, parseAutoCode, parsePathCode } from "../../code";
import type { SourceFormat } from "../../code/sourceFormat";
import { activePackOrigin } from "../packs/packStore";
import { sourceMask, statementSpelling, withoutWhitespace } from "../../code/existing";
import { buildCommandCallMap, buildEffectMap } from "../bindings/extensionResolve";
import { buildNamedCommandLookup } from "../bindings/commandLookup";
import { buildSensorLookup } from "../bindings/sensorLookup";
import { useBindingsStore } from "../bindings/bindingsStore";
import { emptySetlistGroup } from "../autos/tree";
import { useRobotStore, type RobotConfig } from "../robot/robotStore";
import { robotSetupCode } from "../robot/code/robotSetupCode";
import { defaultPathLimits, importedPathLimits, pathLimitsForCode, type DefaultPathLimits } from "../robot/defaultLimits";
import { readConnectedConstants, sourceConstantScope } from "../robot/constantStore";
import { useSettingsStore } from "../settings/settingsStore";
import { isPathOpen, useEditorStore } from "../paths/pathEditorStore";
import { useAutoEditorStore } from "../autos/autoEditorStore";
import { readCodeFile } from "../sync/sourceFiles";
import { withSourceLock } from "../sync/codeSync";
import { applyImportedPaths } from "../sync/pathUpdates";
import { applyImportedConfig } from "../sync/configUpdates";
import { discoverRobotConfig, type DiscoveredRobotConfig } from "../sync/configSource";
import { adoptPlainSourceEdit, inspectPlainSource, trackPlainSource, type EditFinder, type OwnedRange, type PlainSlice } from "../sync/plainSource";
import type { SectionId } from "../sync/managedSource";
import { defaultImportLine } from "../sync/importPlacement";
import { draftHeld } from "../sync/draftHold";
import { StaleImportError } from "../sync/staleImport";
import { autosFileCode, autosFormat } from "../sync/syncPayload";
import { readBackOn, useCodeSyncStore, type ReadBackSource } from "../sync/syncStore";
import { fileLocation, placement } from "./where";
import { workspaceRobotFiles } from "./workspaceFiles";
import { blockRegions, blockText, configRegions } from "./setupBlock";
import type { Piece } from "./destinations";
import { plainBlockNames } from "../sync/sourceImports";
import { autosClassSource } from "./autosClass";
import { adoptWritten, hasWritten, readTracking, saveTracking, trackingInWorkspace, trackingKey, withoutPiece, withPiece, writtenFile, type WrittenFile, configSpelling, noteConfigSpelling } from "./writtenFiles";
import { autosFinder, definitionStart, refindBlocks } from "./blockPlacement";
import { changeText, configChanges, configUndo, documentsUndo, fileWins, noteImport, type ImportEvent } from "./importEvents";
import { planPoseReadBack, PoseReadBackError, same as samePose, savePoses, type PosePlan } from "./poseReadBack";
import { sortedPoses, usePoseStore, type NamedPose } from "../poses/poseStore";
import { poseConstantSpans, posesFile } from "../poses/PoseCodeMode";

/** the paths and autos destination, the robot setup destination, or the poses file. */
export type ReadBackKind = ReadBackSource;

export interface ReadBackStatus {
  /** imported: the workspace now matches the file. conflict or blocked: the file keeps edits Tempo did not take. */
  state: "imported" | "conflict" | "blocked";
  message: string;
  file: string;
  /** a conflict where the file and Tempo both changed the same definition, so either version can be kept. */
  versions?: true;
  /** the import event an imported status reports, which Undo puts back. */
  importId?: number;
  /** blocked: New code tracking can't find Tempo's block in the file, and Place asks to be pointed to it. */
  lost?: true;
}

/** the paths and autos read-back last removed because the file no longer defined them, in the workspace it removed them from. */
export interface RemovedDocuments { file: string; paths: PathProject[]; autos: AutoProject[]; workspace?: number }

/** a block read-back found again after the code around it changed. */
export interface FoundBlock { kind: ReadBackKind; file: string; at: number }

export const useReadBackStore = create<{
  status: Partial<Record<ReadBackKind, ReadBackStatus | null>>;
  removed: RemovedDocuments | null;
  found: FoundBlock | null;
  report: (kind: ReadBackKind, status: ReadBackStatus | null) => void;
  clear: () => void;
  noteRemoved: (removed: RemovedDocuments | null) => void;
  noteFound: (kind: ReadBackKind, file: string) => void;
}>((set, get) => ({
  status: {},
  removed: null,
  found: null,
  report: (kind, status) => set({ status: { ...get().status, [kind]: status } }),
  clear: () => set({ status: {}, removed: null }),
  noteRemoved: (removed) => set({ removed: removed && { ...removed, workspace: workspaceGeneration() } }),
  noteFound: (kind, file) => set({ found: { kind, file, at: Date.now() } }),
}));

// removed documents belong to the workspace they were removed from; replacing it forgets them.
useProjectStore.subscribe((state, previous) => {
  if (state.generation !== previous.generation && useReadBackStore.getState().removed) useReadBackStore.getState().noteRemoved(null);
});

/** the removed documents Restore can put back in the current workspace, if any. */
export function restorable(removed: RemovedDocuments | null): RemovedDocuments | null {
  return removed && removed.workspace === workspaceGeneration() ? removed : null;
}

/**
 * Puts back the paths and autos read-back last removed. The next write defines
 * them in the file again.
 */
export function restoreRemoved(): void {
  const removed = restorable(useReadBackStore.getState().removed);
  if (!removed) { useReadBackStore.getState().noteRemoved(null); return; }
  useProjectStore.getState().addProjects(removed.paths, removed.autos);
  useReadBackStore.getState().noteRemoved(null);
}

const messageText = (message: QuantityText) => formatQuantityText(message, useSettingsStore.getState());

class ReadBackError extends Error {
  constructor(readonly state: "conflict" | "blocked", message: string, readonly versions = false, readonly lost = false) { super(message); }
}

/** a conflict the file and Tempo made by changing the same definition, which picking either version settles. */
const bothChanged = (message: string) => new ReadBackError("conflict", `${message} Pick a version, or undo one of the two changes.`, true);

/** The workspace a read-back is planned against: documents, lookups and what the editors hold unsaved. */
export interface ReadBackContext {
  lang: Lang;
  paths: Readonly<Record<string, PathProject>>;
  autos: Readonly<Record<string, AutoProject>>;
  /** each path definition the autos file carries, by symbol. */
  pathLinks: readonly { id: string; symbol: string }[];
  /** each auto's own Setlist the autos file carries, by symbol; intermediates are not listed. */
  autoLinks?: readonly { id: string; symbol: string }[];
  /** each definition's statement as the workspace generates it now, in the current format. */
  generated: ReadonlyMap<string, string>;
  format: SourceFormat;
  unsavedPath: string | null;
  unsavedAuto: string | null;
  /** the path and the auto open in an editor, which read-back neither renames nor removes. */
  openPath: string | null;
  openAuto: string | null;
}

export interface ReadBackPlan {
  /** paths whose definitions changed, were renamed or were added in the file. */
  paths: PathProject[];
  /** autos whose definitions changed, were renamed or were added in the file. */
  autos: AutoProject[];
  /** the paths and autos whose definitions were removed from the file. */
  removedPaths: string[];
  removedAutos: string[];
  /** the file's symbols whose definitions are imported: changed, renamed and added ones. */
  imported: string[];
  /** whether any definition changed in Tempo since the file became Tempo's. */
  tempoChanged: boolean;
  /** which path each Composer symbol, and which auto each auto's own Setlist, in the file stands for once the plan applies. */
  links: { id: string; symbol: string }[];
  /** the file's symbols whose import dropped a change Tempo made, because the file's version wins. */
  overrode: string[];
}

/**
 * Source with every path and auto definition taken out, with the code an autos
 * class keeps for each one (its field, assignment or returned value) and the
 * imports, and with whitespace dropped; `symbols` are those of both versions compared: what read-back requires unchanged, so
 * definitions can be added, removed and renamed and the next write puts back
 * what goes with them.
 */
const skeleton = (source: string, lang: Lang, symbols: Iterable<string>) => {
  const definitions = definitionSources(source, lang);
  let text = source;
  for (const [, range] of [...definitions].sort((a, b) => b[1].start - a[1].start)) {
    const modifiers = lang === "java" ? /(?:(?:public|private|protected|static|final)\s+)*$/.exec(text.slice(0, range.start))![0].length : 0;
    text = text.slice(0, range.start - modifiers) + text.slice(range.end);
  }
  for (const symbol of symbols) {
    const name = escapeRegExp(symbol);
    text = lang === "java"
      ? text.replace(new RegExp(`\\bpublic\\s+final\\s+(?:Composer|Setlist)\\s+${name}\\s*;`, "g"), "")
        .replace(new RegExp(`\\bthis\\s*\\.\\s*${name}\\s*=\\s*${name}\\s*;`, "g"), "")
      // a formatter wraps the assigned name in parentheses when the line is too long.
      : lang === "python" ? text.replace(new RegExp(`\\bself\\s*\\.\\s*${name}\\s*=\\s*(?:\\(\\s*${name}\\s*\\)|${name}\\b)`, "g"), "")
        : text.replace(new RegExp(`\\bstd\\s*::\\s*move\\s*\\(\\s*${name}\\s*\\)`, "g"), "");
  }
  text = lang === "java" ? text.replace(/^\s*import\s[^;]*;/gm, "")
    : lang === "python" ? text.replace(/^from\s+\S+\s+import\s*\([^)]*\)/gm, "").replace(/^(?:from|import)\s[^\n]*/gm, "")
      : text.replace(/^\s*#\s*include[^\n]*/gm, "");
  return withoutWhitespace(text, lang, (run) => run.replace(/,{2,}/g, ",").replace(/\(,/g, "(").replace(/,\)/g, ")"));
};

const SETLIST_NAME = /\bSetlist\s*(?:\.|::)\s*named\s*\(\s*"((?:[^"\\]|\\.)*)"/;
const setlistName = (text: string) => SETLIST_NAME.exec(text)?.[1];
/** a Setlist made by name, or unnamed (`Setlist()`, `tempo::Setlist()`), as a definition's first statement writes it. */
const SETLIST_HEAD = /\bSetlist\s*(?:(?:\.|::)\s*named\s*\(|[({])/;
const isComposer = (text: string, lang: Lang) => lang === "java" ? /^\s*Composer\b/.test(text)
  : !SETLIST_HEAD.test(text.split(/[\n;]/)[0]) && /\bComposer\s*(?:\.|::)/.test(text);
/** `code` with every use of `symbol` written as `to`. */
const respelled = (code: string, symbol: string, to: string) => code.replace(new RegExp(`\\b${escapeRegExp(symbol)}\\b`, "g"), to);
/** a definition as definitions are compared, with every use of its own symbol in code masked, so a rename alone compares equal. */
const masked = (text: string, symbol: string, lang: Lang) => statementSpelling(text, lang, (run) => respelled(run, symbol, "\u0000"));

/** the ids of the paths and autos an auto's steps use. */
function references(auto: AutoProject): { paths: Set<string>; autos: Set<string> } {
  const found = { paths: new Set<string>(), autos: new Set<string>() };
  const walk = (value: unknown) => {
    if (Array.isArray(value)) { value.forEach(walk); return; }
    if (!value || typeof value !== "object") return;
    const node = value as Record<string, unknown>;
    if (typeof node.composerId === "string") found.paths.add(node.composerId);
    if (typeof node.setlistId === "string") found.autos.add(node.setlistId);
    Object.values(node).forEach(walk);
  };
  walk(auto.root);
  return found;
}

/**
 * Decides what an external edit of the autos file changes. Definitions edited,
 * renamed, added or removed in the file update, rename, add or remove their
 * paths and autos. A change is imported only when Tempo has not changed the
 * same definition since the file became Tempo's and no editor holds it;
 * otherwise both sides changed and the edit is a conflict. A removed
 * definition still used by an auto is a conflict too.
 *
 * A removed and an added definition are one rename when their statements match
 * with the symbol masked, or, for autos, when they name the same Setlist. A
 * rename alone changes only the code name, so a Tempo change not yet written
 * stays; an auto renamed by its Setlist whose steps also changed is an edit of
 * the old one. A path renamed and edited at once is a removal and an addition.
 *
 * Whether Tempo changed a definition is decided on documents, not on text: the
 * statement Tempo generated then is parsed back and both it and the workspace
 * document are emitted in the current format. Changing the Angle unit or the
 * WPILib year therefore changes no definition.
 *
 * With `fileWins`, a definition both sides changed takes the file's version,
 * edited or removed, and the Tempo change it drops is listed in `overrode`.
 */
export function planReadBack(written: string, source: string, file: string, context: ReadBackContext,
  baseline?: Readonly<Record<string, string>>, writtenLinks?: readonly { id: string; symbol: string }[], fileWins = false): ReadBackPlan {
  const { lang, format } = context;
  const before = definitionStatements(written, lang), after = definitionStatements(source, lang);
  const symbols = new Set([...before.keys(), ...after.keys()]);
  if (skeleton(written, lang, symbols) !== skeleton(source, lang, symbols)) {
    throw new ReadBackError("blocked", `Only path and auto definitions in ${file} can be edited outside Tempo.`);
  }
  const sources = definitionSources(source, lang), writtenSources = definitionSources(written, lang);
  // a step naming another definition of either version, such as an intermediate Setlist, is not code only.
  const defined = new Set([...sources.keys(), ...writtenSources.keys()]);
  const pathIds = new Map(context.pathLinks.map((link) => [link.symbol, link.id]));
  const writtenIds = new Map((writtenLinks ?? []).filter((link) => context.paths[link.id]).map((link) => [link.symbol, link.id]));
  // an unnamed auto is the one Tempo wrote under its symbol, even one deleted since. With no record
  // of what was written, it is the auto Tempo writes there now.
  const autoIds = new Map((writtenLinks ? writtenLinks.filter((link) => !context.paths[link.id]) : context.autoLinks ?? [])
    .map((link) => [link.symbol, link.id]));
  const bindings = useBindingsStore.getState().bindings;
  const effects = buildEffectMap(bindings.commands, useRobotStore.getState().config.extensions ?? []);
  const calls = buildCommandCallMap(bindings.commands, bindings.sensors);
  const sensors = buildSensorLookup(bindings.sensors);
  const commands = buildNamedCommandLookup(bindings.commands);
  const autoLookup = { composer: (id: string) => context.paths[id], setlist: (id: string) => context.autos[id], namedCommands: commands, sensors };
  type Owner = { kind: "path"; current: PathProject } | { kind: "auto"; current: AutoProject };
  /** each renamed definition's symbol in the file, by the symbol Tempo wrote. */
  const renamedTo = new Map<string, string>();
  /** the workspace document a definition Tempo wrote stands for. */
  const owner = (symbol: string): Owner => {
    // a path whose rename an earlier read-back of this file saved goes by its new symbol already.
    // the path Tempo wrote the symbol for, though a rename in Tempo since then gives it another symbol now.
    const pathId = writtenIds.get(symbol) ?? pathIds.get(symbol) ?? pathIds.get(renamedTo.get(symbol) ?? "");
    if (pathId) {
      const current = context.paths[pathId];
      if (!current) throw new ReadBackError("blocked", `${symbol} no longer matches a path in the workspace.`);
      return { kind: "path", current };
    }
    // a named Setlist is the auto of that name; an unnamed one, written while autos stay out
    // of the chooser, is the auto the workspace writes under that symbol, never an intermediate.
    const name = setlistName(writtenSources.get(symbol)?.text ?? "");
    const linked = name === undefined ? autoIds.get(symbol) : undefined;
    if (linked !== undefined && !context.autos[linked]) throw new ReadBackError("blocked", `${symbol} no longer matches an auto in the workspace.`);
    const autos = Object.values(context.autos).filter((auto) => name === undefined ? auto.id === linked : auto.name === name);
    if (autos.length !== 1) throw new ReadBackError("blocked", `Edit ${symbol} in Tempo; it is part of an auto, not an auto of its own.`);
    return { kind: "auto", current: autos[0] };
  };
  const canonical = (target: Owner, doc: PathProject | AutoProject) => {
    const emitted = target.kind === "path" ? emitDocumentCode("path", doc as PathProject, lang, { effects, calls, sensors, ...format })
      : emitDocumentCode("auto", doc as AutoProject, lang, { auto: autoLookup, ...format });
    return emitted.ok ? statementSpelling(emitted.regions.filter((region) => region.kind === "authored").map((region) => region.text).join(""), lang) : null;
  };
  const parseAs = (text: string, target: Owner, paths = context.paths) => target.kind === "path"
    ? parsePathCode(text, lang, { current: target.current, effects, calls, sensors })
    : parseAutoCode(text, lang, { current: target.current, paths, autos: context.autos, commands, sensors, year: format.year, defined });
  /** whether the workspace document differs from the one Tempo generated the definition `symbol` from. */
  const tempoChanged = (symbol: string) => {
    const generated = baseline?.[symbol] ?? writtenSources.get(symbol)?.text;
    if (generated === undefined) return true;
    // the workspace still generates the same statement in the same format.
    const now = context.generated.get(symbol);
    if (now !== undefined && statementSpelling(now, lang) === statementSpelling(generated, lang)) return false;
    const target = owner(symbol);
    const then = parseAs(generated, target);
    if (!then.ok) return true;
    // a new name or code name is no change to the definition's body.
    const current = canonical(target, target.current);
    return current === null || canonical(target, { ...then.doc, name: target.current.name, codeName: target.current.codeName }) !== current;
  };
  const holds = (target: Owner) => target.kind === "path"
    ? context.unsavedPath === target.current.id || context.openPath === target.current.id
    : context.unsavedAuto === target.current.id || context.openAuto === target.current.id;

  // pair removed and added symbols into renames.
  const removed = [...before.keys()].filter((symbol) => !after.has(symbol));
  const added = [...after.keys()].filter((symbol) => !before.has(symbol));
  const renamedFrom = new Map<string, string>();
  for (const previous of removed) {
    const statement = masked(writtenSources.get(previous)!.text, previous, lang);
    let matches = added.filter((symbol) => !renamedFrom.has(symbol) && masked(sources.get(symbol)!.text, symbol, lang) === statement);
    if (matches.length !== 1) {
      const name = setlistName(writtenSources.get(previous)!.text);
      matches = name === undefined ? [] : added.filter((symbol) => !renamedFrom.has(symbol) && setlistName(sources.get(symbol)!.text) === name);
    }
    if (matches.length === 1) renamedFrom.set(matches[0], previous);
  }
  for (const [next, previous] of renamedFrom) renamedTo.set(previous, next);
  /** a definition's text as it would read under the symbols Tempo wrote: its own masked, renamed ones it uses put back. */
  const asWritten = (text: string, own: string) => statementSpelling(text, lang, (run) => {
    let result = respelled(run, own, "\u0000");
    for (const [next, previous] of renamedFrom) if (next !== own) result = respelled(result, next, previous);
    return result;
  });
  const deleted = removed.filter((symbol) => ![...renamedFrom.values()].includes(symbol));
  const created = added.filter((symbol) => !renamedFrom.has(symbol));

  const plan: ReadBackPlan = { paths: [], autos: [], removedPaths: [], removedAutos: [], imported: [], tempoChanged: false, links: [], overrode: [] };
  const conflict = (message: string) => new ReadBackError("conflict", message);
  const changed: { symbol: string; target: Owner; previous: string; renameOnly: boolean }[] = [];
  for (const [symbol, statement] of after) {
    const previous = renamedFrom.get(symbol) ?? (before.has(symbol) ? symbol : undefined);
    if (previous === undefined || before.get(previous) === statement) continue;
    // a definition that differs only by renamed symbols changes no document but the renamed one's code name,
    // which leaves any Tempo change not yet written in place.
    const renameOnly = asWritten(sources.get(symbol)!.text, symbol) === masked(writtenSources.get(previous)!.text, previous, lang);
    if (renameOnly && previous === symbol) continue;
    const target = owner(previous);
    if (!renameOnly && tempoChanged(previous)) {
      if (!fileWins) throw bothChanged(`${symbol} changed in both Tempo and ${file}.`);
      plan.overrode.push(symbol);
    }
    if (target.kind === "path" ? context.unsavedPath === target.current.id : context.unsavedAuto === target.current.id) {
      throw conflict(`${target.current.name} has unsaved changes in the editor. Save or undo them to import ${file}.`);
    }
    changed.push({ symbol, target, previous, renameOnly });
  }
  // a definition this file added that an earlier read-back saved only in part is that document, not a new one.
  const ownImport = <T extends { id: string; codeName?: string }>(docs: Readonly<Record<string, T>>, symbol: string, suffix: string) =>
    Object.values(docs).find((doc) => doc.codeName === symbol && new RegExp(`^source-${escapeRegExp(symbol)}(?:-${suffix})*$`).test(doc.id));
  for (const symbol of [...created]) {
    const composer = isComposer(sources.get(symbol)!.text, lang);
    const current = composer ? ownImport(context.paths, symbol, "path") : ownImport(context.autos, symbol, "auto");
    if (!current) continue;
    created.splice(created.indexOf(symbol), 1);
    changed.push({ symbol, previous: symbol, renameOnly: false,
      target: composer ? { kind: "path", current: current as PathProject } : { kind: "auto", current: current as AutoProject } });
  }
  const taken = new Set([...context.pathLinks.map((link) => link.symbol), ...context.generated.keys()]);
  for (const symbol of [...renamedFrom.values(), ...deleted, ...renamedFrom.keys()]) taken.delete(symbol);
  for (const symbol of created) {
    if (taken.has(symbol)) throw conflict(`${symbol} in ${file} has the code name of a path or auto added in Tempo. Rename one of them to continue.`);
  }

  // paths first: the autos that use them parse against the paths as the file leaves them.
  const nextPaths: Record<string, PathProject> = { ...context.paths };
  const blocked = (symbol: string, line: number, message: QuantityText) =>
    new ReadBackError("blocked", `${symbol}, line ${line + 1}: ${messageText(message)}`);
  for (const { symbol, target, renameOnly, previous } of changed) {
    if (target.kind !== "path") continue;
    if (renameOnly) {
      const doc = { ...target.current, codeName: symbol };
      nextPaths[doc.id] = doc;
      plan.paths.push(doc);
      plan.imported.push(symbol);
      continue;
    }
    const parsed = parsePathCode(sources.get(symbol)!.text, lang, { current: target.current, effects, calls, sensors });
    if (!parsed.ok) throw blocked(symbol, parsed.line, parsed.message);
    // a name the file leaves as Tempo wrote it keeps the workspace's name, which may be newer.
    const then = writtenSources.has(previous) ? parsePathCode(writtenSources.get(previous)!.text, lang, { current: target.current, effects, calls, sensors }) : null;
    const name = then?.ok && then.doc.name === parsed.doc.name ? target.current.name : parsed.doc.name;
    // the file's symbol is the code name when the file renamed the definition; otherwise Tempo's stays. A path
    // the file renamed through `Composer.named(...)` alone keeps the file's symbol, which would follow the name.
    const doc: PathProject = { ...(parsed.doc as PathProject), id: target.current.id, name,
      codeName: previous !== symbol ? symbol : target.current.codeName ?? (name !== target.current.name ? symbol : undefined) };
    if (doc.codeName === undefined) delete doc.codeName;
    nextPaths[doc.id] = doc;
    plan.paths.push(doc);
    plan.imported.push(symbol);
  }
  for (const symbol of created) {
    if (!isComposer(sources.get(symbol)!.text, lang)) continue;
    const parsed = parsePathCode(sources.get(symbol)!.text, lang, { current: newSourcePath(symbol, lang, nextPaths), effects, calls, sensors });
    if (!parsed.ok) throw blocked(symbol, parsed.line, parsed.message);
    const doc = { ...(parsed.doc as PathProject), codeName: symbol };
    nextPaths[doc.id] = doc;
    plan.paths.push(doc);
    plan.imported.push(symbol);
  }
  const names = new Set(Object.values(context.autos).map((auto) => auto.name));
  const nextAutos: Record<string, AutoProject> = { ...context.autos };
  /** the auto each imported Setlist symbol was read into. */
  const importedAutos = new Map<string, string>();
  const importAuto = (symbol: string, current: AutoProject, renameOnly = false, renamed = true) => {
    const text = sources.get(symbol)!.text;
    const parsed = renameOnly ? { ok: true as const, doc: current }
      : parseAutoCode(text, lang, { current, paths: nextPaths, autos: nextAutos, commands, sensors, year: format.year, defined });
    if (!parsed.ok || "pathWaypoints" in parsed && parsed.pathWaypoints) {
      throw new ReadBackError("blocked", `Edit ${current.name} in Tempo: ${parsed.ok ? "its waypoints changed" : messageText(parsed.message)}`);
    }
    const name = setlistName(text) ?? current.name;
    if (name !== current.name && names.has(name)) throw conflict(`${file} names an auto "${name}", which Tempo already has. Rename one of them to continue.`);
    names.delete(current.name);
    names.add(name);
    // an auto the file renamed through its Setlist's name alone keeps the file's symbol, as a path does.
    const doc: AutoProject = { ...(parsed.doc as AutoProject), name,
      codeName: renamed ? symbol : current.codeName ?? (name !== current.name ? symbol : undefined) };
    if (doc.codeName === undefined) delete doc.codeName;
    nextAutos[doc.id] = doc;
    plan.autos.push(doc);
    plan.imported.push(symbol);
    importedAutos.set(symbol, doc.id);
  };
  for (const { symbol, target, renameOnly, previous } of changed) if (target.kind === "auto") importAuto(symbol, target.current, renameOnly, previous !== symbol);
  for (const symbol of created) {
    if (isComposer(sources.get(symbol)!.text, lang)) continue;
    // an unnamed Setlist is an auto only while autos stay out of the chooser, and never one another definition runs.
    if (setlistName(sources.get(symbol)!.text) === undefined && (format.chooser !== false
      || [...sources].some(([other, range]) => other !== symbol && new RegExp(`\\b${escapeRegExp(symbol)}\\b`).test(range.text)))) {
      throw new ReadBackError("blocked", `Edit ${symbol} in Tempo; it is part of an auto, not an auto of its own.`);
    }
    const name = setlistName(sources.get(symbol)!.text) ?? symbol;
    if (names.has(name)) throw conflict(`${file} adds an auto "${name}", which Tempo already has. Rename one of them to continue.`);
    importAuto(symbol, newSourceAuto(symbol, name, nextAutos));
  }

  for (const symbol of deleted) {
    const target = owner(symbol);
    if (tempoChanged(symbol)) {
      if (!fileWins) throw bothChanged(`${symbol} was removed from ${file} but changed in Tempo.`);
      plan.overrode.push(symbol);
    }
    if (holds(target)) throw conflict(`${target.current.name} is open in an editor. Close it to import its removal from ${file}.`);
    if (target.kind === "path") plan.removedPaths.push(target.current.id);
    else plan.removedAutos.push(target.current.id);
  }
  for (const id of plan.removedAutos) delete nextAutos[id];
  for (const auto of Object.values(nextAutos)) {
    const uses = references(auto);
    const still = [...plan.removedPaths.filter((id) => uses.paths.has(id)).map((id) => context.paths[id].name),
      ...plan.removedAutos.filter((id) => uses.autos.has(id)).map((id) => context.autos[id].name)];
    if (still.length) throw conflict(`${still.join(" and ")} ${still.length === 1 ? "was" : "were"} removed from ${file} but ${auto.name} still uses ${still.length === 1 ? "it" : "them"}. Remove the step or restore the definition to continue.`);
  }
  plan.tempoChanged = [...after.keys()].some((symbol) => before.has(symbol) && !plan.imported.includes(symbol) && tempoChanged(symbol));
  const imported = new Map(changed.filter((entry) => entry.target.kind === "path").map((entry) => [entry.symbol, entry.target.current.id]));
  for (const doc of plan.paths) if (doc.codeName && !imported.has(doc.codeName)) imported.set(doc.codeName, doc.id);
  for (const symbol of after.keys()) {
    if (!isComposer(sources.get(symbol)!.text, lang)) {
      // each auto's own Setlist keeps its link, so an unnamed one is still known by it.
      let id = importedAutos.get(symbol);
      if (id === undefined) { try { const target = owner(symbol); if (target.kind === "auto") id = target.current.id; } catch { /* a piece of an auto. */ } }
      if (id !== undefined) plan.links.push({ id, symbol });
      continue;
    }
    let id = imported.get(symbol);
    if (id === undefined) { try { const target = owner(symbol); if (target.kind === "path") id = target.current.id; } catch { /* not a path Tempo knows. */ } }
    if (id !== undefined) plan.links.push({ id, symbol });
  }
  return plan;
}

/** a workspace path for a Composer definition added in the file, filled in by parsing it. */
function newSourcePath(symbol: string, lang: Lang, paths: Readonly<Record<string, PathProject>>): PathProject {
  const settings = useSettingsStore.getState();
  let id = `source-${symbol}`;
  while (Object.hasOwn(paths, id)) id += "-path";
  return { id, name: symbol, codeName: symbol, lang, createdAt: 0, updatedAt: 0,
    fieldLen: settings.fieldLen, fieldWid: settings.fieldWid,
    ...defaultPathLimits(settings, useRobotStore.getState().config), waypoints: [] };
}

/** a workspace auto for a Setlist definition added in the file, filled in by parsing it. */
function newSourceAuto(symbol: string, name: string, autos: Readonly<Record<string, AutoProject>>): AutoProject {
  let id = `source-${symbol}`;
  while (Object.hasOwn(autos, id)) id += "-auto";
  return { id, name, codeName: symbol, createdAt: 0, updatedAt: 0,
    root: emptySetlistGroup("sequence") as AutoProject["root"], semanticRevision: 0, startPose: null, resetOdometry: true };
}

/**
 * The baseline once the file becomes Tempo's: imported definitions take what
 * the workspace now generates; every other definition keeps what Tempo
 * generated before, so a Tempo change not yet written still counts as one.
 */
export function adoptedBaseline(written: string, lang: Lang, previous: Readonly<Record<string, string>> | undefined,
  imported: readonly string[], generated: ReadonlyMap<string, string>): Record<string, string> {
  const result: Record<string, string> = {};
  for (const [symbol, range] of definitionSources(written, lang)) result[symbol] = previous?.[symbol] ?? range.text;
  for (const symbol of imported) {
    const now = generated.get(symbol);
    if (now !== undefined) result[symbol] = now;
  }
  return result;
}

/** The path and the auto open in an editor, which read-back neither renames nor removes. */
function openDocuments(): { path: string | null; auto: string | null } {
  const editor = useEditorStore.getState();
  return { path: isPathOpen(editor) ? editor.pathId : null,
    auto: editor.screen.view === "auto" ? useAutoEditorStore.getState().auto?.id ?? null : null };
}

/** The current workspace's read-back context; `generated` is the autos code this workspace writes now. */
function currentContext(lang: Lang, inserted: boolean): ReadBackContext {
  const projects = useProjectStore.getState();
  const editor = useEditorStore.getState();
  const autoEditor = useAutoEditorStore.getState();
  const open = openDocuments();
  const payload = autosFileCode(lang);
  const settings = useSettingsStore.getState();
  const target = placement("autos", lang, settings.robotCode[lang]);
  const text = inserted || !target ? payload.body : autosClassSource(payload.imports, payload.body, lang, settings.wpilibYear, target, payload.typedNames);
  return {
    lang, paths: projects.paths, autos: projects.autos, pathLinks: payload.pathLinks ?? [], autoLinks: payload.autoLinks ?? [],
    generated: new Map([...definitionSources(text, lang)].map(([symbol, range]) => [symbol, range.text])),
    format: { year: settings.wpilibYear, angleUnit: settings.angularUnit, ...autosFormat(settings.robotCode[lang], lang) },
    unsavedPath: isPathOpen(editor) && editor.dirty ? editor.pathId : null,
    unsavedAuto: autoEditor.dirty ? autoEditor.auto?.id ?? null : null,
    openPath: open.path,
    openAuto: open.auto,
  };
}

/** The file text and workspace a status was decided for; an unchanged pair keeps its status without planning again. */
const decided = new Map<ReadBackKind, { key: string; source: string; written: string; workspace: readonly unknown[]; wins: boolean; status: ReadBackStatus | null }>();

// a removal waits while its document is open in an editor, so closing the editor is a change to decide on again.
const workspaceToken = (): readonly unknown[] => [useProjectStore.getState().paths, useProjectStore.getState().autos,
  useEditorStore.getState().dirty, useAutoEditorStore.getState().dirty, openDocuments().path, openDocuments().auto,
  useBindingsStore.getState().bindings, useRobotStore.getState().config, useSettingsStore.getState(), usePoseStore.getState().poses];

/** A check the workspace overtook; whatever was shown stays until the next check decides. */
export const KEEP = Symbol("keep the shown read-back status");

type ReadBackResult = ReadBackStatus | null | typeof KEEP;

/** `fileWins`: take the file's version of what both sides changed, once, whatever the file's setting. */
export interface ReadBackOptions { fileWins?: boolean }

/** The piece a read-back reads. */
const pieceOf = (kind: ReadBackKind): Piece => kind === "config" ? "setup" : kind;

/** Whether a listing of the project says the file does not exist. A listing that fails says nothing. */
async function fileIsGone(root: string, path: string): Promise<boolean> {
  try { return !(await invoke<string[]>("list_code_files", { root, extensions: [path.split(".").at(-1) ?? ""] })).includes(path); }
  catch { return false; }
}

/** The file a read-back checks, and the key of what Tempo last wrote there; null while the piece has no file. */
function destination(kind: ReadBackKind) {
  const settings = useSettingsStore.getState();
  const lang = settings.defaultLang;
  const target = placement(pieceOf(kind), lang, settings.robotCode[lang]);
  if (!target) return null;
  const { root, path } = fileLocation(settings.codebaseDir, lang, target);
  return { settings, lang, target, root, path, key: trackingKey(root, lang, path) };
}

/**
 * Runs one read-back under the source lock. `plan` decides on the changed file
 * text and applies what it imports; an unchanged file and workspace keep the
 * status decided before without planning again. `fileWins`: what both sides
 * changed takes the file's version, as "Use the file's version" asks or as
 * My code wins decides for the file.
 */
async function readBack(kind: ReadBackKind, options: ReadBackOptions, plan: (context: {
  source: string; owned: WrittenFile; lang: Lang; file: string; root: string; key: string; fileWins: boolean;
  stillCurrent: () => boolean; unchanged: () => Promise<boolean>; pathsSaved: () => void;
}) => Promise<ReadBackResult>): Promise<ReadBackResult> {
  if (!isTauri()) return null;
  const at = destination(kind);
  if (!at || !at.settings.codebaseDir) return null;
  const { settings, lang, target, root, path, key } = at;
  const piece = pieceOf(kind);
  const generation = workspaceGeneration();
  return withSourceLock(async (): Promise<ReadBackResult> => {
    if (!readBackRuns(kind)) return null;
    let owned = writtenFile(key, piece);
    let source: string;
    try { source = await readCodeFile(root, path); }
    catch {
      // with no file, nothing holds the lines a workspace left out and the config can be written; a file that failed to read may still hold them.
      if (kind === "config" && useRobotStore.getState().config.keptCodeWithheld && await fileIsGone(root, path)) {
        useRobotStore.getState().setRobot(({ keptCodeWithheld: _withheld, ...config }) => config);
      }
      return null;
    }
    if (kind === "config") {
      noteConfigSpelling(key, target.file, source, lang, settings.wpilibYear);
      owned = writtenFile(key, piece);
    }
    // a setup file found in a project Tempo has not written to is read as an edit of the file Tempo would write.
    if (!hasWritten(owned) && kind === "config") {
      const setup = workspaceRobotFiles().files.find((file) => file.id === "setup");
      if (setup?.ready) {
        owned = setup.wholeFile ? { text: setup.text, setup: setup.setup } : { block: setup.body, setup: setup.setup };
      }
    }
    if (!hasWritten(owned)) return null;
    if (owned.text !== undefined && source === owned.text && !(kind === "config" && useRobotStore.getState().config.keptCodeWithheld)) return null;
    if (trackingInWorkspace() && owned.slices) owned = trackFound(kind, key, source, lang, owned, target,
      () => robotFilesCurrent(generation) && useSettingsStore.getState() === settings);
    const written = owned.text ?? owned.block ?? owned.poses ?? JSON.stringify(owned.slices);
    const workspace = workspaceToken();
    const wins = !!options.fileWins || fileWins(kind, source);
    const previous = decided.get(kind);
    if (previous && previous.key === key && previous.source === source && previous.written === written && previous.wins === wins
      && previous.workspace.every((value, index) => value === workspace[index])) return previous.status;
    const projects = useProjectStore.getState();
    const editor = useEditorStore.getState(), autoEditor = useAutoEditorStore.getState();
    const robot = useRobotStore.getState().config;
    const open = openDocuments();
    let paths = projects.paths;
    // turning the read-back off, or stopping its file, while it runs leaves the workspace as it was.
    const stillCurrent = () => robotFilesCurrent(generation) && !draftHeld() && readBackRuns(kind)
      && useSettingsStore.getState() === settings && useProjectStore.getState().paths === paths
      && useProjectStore.getState().autos === projects.autos && useEditorStore.getState().dirty === editor.dirty
      && useAutoEditorStore.getState().dirty === autoEditor.dirty && useRobotStore.getState().config === robot
      && openDocuments().path === open.path && openDocuments().auto === open.auto;
    const unchanged = async () => stillCurrent() && await readCodeFile(root, path) === source;
    const pathsSaved = () => { paths = useProjectStore.getState().paths; };
    let result: ReadBackResult;
    try { result = await plan({ source, owned, lang, file: target.file, root, key, fileWins: wins, stillCurrent, unchanged, pathsSaved }); }
    catch (error) {
      if (error instanceof ReadBackError) {
        result = { state: error.state, message: error.message, file: target.file, ...(error.versions ? { versions: true as const } : {}),
          ...(error.lost ? { lost: true as const } : {}) };
      }
      // the workspace moved while the import was saved; the next check plans again.
      else if (error instanceof StaleImportError) return KEEP;
      else throw error;
    }
    if (result === KEEP) return KEEP;
    if (result?.state === "imported") decided.delete(kind);
    else decided.set(kind, { key, source, written, workspace, wins, status: result });
    return result;
  });
}

/**
 * What an import that dropped a Tempo change keeps for Undo: who took the
 * file's version, and what Tempo tracked in the file before and after, so
 * Undo can show the conflict again. Nothing when the import dropped none.
 */
function resolution(overrode: boolean, options: ReadBackOptions, key: string, tracking: WrittenFile, after: WrittenFile, source: string)
  : Pick<ImportEvent, "resolved"> {
  return overrode ? { resolved: { by: options.fileWins ? "you" : "policy", key, tracking, after, source } } : {};
}

/**
 * New code tracking on: the record with its blocks tracked where they are
 * found now, after the code around them changed, with anchors added to a
 * record kept before them. A main block found after a move is reported.
 */
function trackFound(kind: ReadBackKind, key: string, source: string, lang: Lang, owned: WrittenFile, target: { file: string; className?: string },
  current: () => boolean): WrittenFile {
  const found = refindBlocks(source, lang, owned.slices!, target.className);
  // a workspace, project or record replaced while the file was read keeps what it holds.
  if (!found || !current() || JSON.stringify(writtenFile(key, "autos")) !== JSON.stringify(owned)) return owned;
  const next = { ...owned, slices: found.slices };
  adoptWritten(key, next, "autos");
  if (found.moved.some((id) => id === kind || id === "autos-call")) useReadBackStore.getState().noteFound(kind, target.file);
  return next;
}

/** New code tracking on: how an edited block whose surroundings changed is found, and what it is called when it can't be. */
interface Anchored { finder: EditFinder; name: string; kind: ReadBackKind }

/** Tempo's block in a team file after an edit inside it, or null when every block is as Tempo wrote it. */
function editedBlock(source: string, lang: Lang, slices: readonly PlainSlice[], ids: readonly PlainSlice["id"][], file: string, what: string,
  anchored?: Anchored) {
  try { inspectPlainSource(source, lang, slices); return null; }
  catch { /* an edited block is located between its unchanged neighbors. */ }
  for (const id of ids) {
    try {
      const edit = adoptPlainSourceEdit(source, lang, slices, id, anchored?.finder);
      if (edit?.moved) useReadBackStore.getState().noteFound(anchored!.kind, file);
      if (edit) return edit;
    } catch { /* another block may hold the edit. */ }
  }
  if (anchored) throw new ReadBackError("blocked", `Tempo can't find its ${anchored.name} in ${file}. Point to it in Place, or place it again.`, false, true);
  throw new ReadBackError("blocked", `Only ${what} in ${file} can be edited outside Tempo, and the code around Tempo's must stay as it is. `
    + "Undo the other edits, or forget what Tempo wrote there to place its code again.");
}

/**
 * Tempo's autos block grown over path and auto definitions written right
 * beside it, with nothing but whitespace between: definitions added in the
 * file next to Tempo's. Null when there are none.
 */
function definitionsBeside(source: string, lang: Lang, slices: readonly PlainSlice[]) {
  const regions = inspectPlainSource(source, lang, slices);
  const block = regions.find((region) => region.id === "autos");
  if (!block) return null;
  const code = sourceMask(source, lang).code;
  const outside = [...definitionSources(source, lang).values()].map((range) => ({ ...range, start: definitionStart(source, range.start) }))
    .filter((range) => range.end <= block.start || range.start >= block.end);
  let start = block.start, end = block.end, grown = false;
  for (let more = true; more;) {
    more = false;
    for (const range of outside) {
      if (range.end <= start && !code.slice(range.end, start).trim()) { start = range.start; more = grown = true; }
      else if (range.start >= end && !code.slice(end, range.start).trim()) { end = range.end; more = grown = true; }
    }
    outside.splice(0, outside.length, ...outside.filter((range) => range.end <= start || range.start >= end));
  }
  if (!grown) return null;
  const head = start === block.start ? null : lineRange(source, "autos", start, start);
  const rest = end === block.end ? null : /^[\t ]*(\r\n|\r|\n|$)/.exec(source.slice(end));
  if (start !== block.start && !head || end !== block.end && !rest) return null;
  const body: OwnedRange = { id: "autos", start: head?.start ?? block.start, end: rest ? end + rest[0].length : block.end,
    indent: block.indent, newline: block.newline };
  const others: OwnedRange[] = regions.filter((region) => region.id !== "autos");
  try { return trackPlainSource(source, lang, [...others, body]); } catch { return null; }
}

/** The file the autos are written to, when they have one. */
function autosBlockFile() {
  const settings = useSettingsStore.getState();
  const lang = settings.defaultLang;
  const target = placement("autos", lang, settings.robotCode[lang]);
  if (!target) return null;
  const { root, path } = fileLocation(settings.codebaseDir, lang, target);
  return { root, path, lang, key: trackingKey(root, lang, path) };
}

/**
 * Whether Tempo tracks blocks it wrote into a team class for this kind, where
 * forgetting what Tempo wrote lets the next write place them again. Only the
 * autos go into a team class; the setup file and the poses are whole files,
 * which Overwrite recovers.
 */
export function forgettable(kind: ReadBackKind): boolean {
  const file = kind === "autos" ? autosBlockFile() : null;
  return !!file && !!writtenFile(file.key, "autos")?.slices;
}

/** a line-aligned range of `source` from the start of `start`'s line through the end of `end`'s line. */
function lineRange(source: string, id: SectionId, start: number, end: number): OwnedRange | null {
  const lineStart = Math.max(source.lastIndexOf("\n", start - 1), source.lastIndexOf("\r", start - 1)) + 1;
  const indent = source.slice(lineStart, start);
  const rest = /^[\t ]*(\r\n|\r|\n|$)/.exec(source.slice(end));
  if (!/^[\t ]*$/.test(indent) || !rest) return null;
  return { id, start: lineStart, end: end + rest[0].length, indent, newline: source.match(/\r\n|\r|\n/)?.[0] ?? "\n" };
}

/** an empty imports block where generated imports go, so the next write adds its imports there. */
function importsRange(source: string, lang: Lang, id: SectionId): OwnedRange {
  const line = defaultImportLine(source, lang);
  const breaks = [...source.matchAll(/\r\n|\n|\r/g)].map((match) => match.index + match[0].length);
  const offset = line === 0 ? 0 : breaks[line - 1] ?? source.length;
  return { id, start: offset, end: offset, indent: "", newline: source.match(/\r\n|\r|\n/)?.[0] ?? "\n" };
}

/**
 * Tempo's autos a team class holds, found by the path and auto definitions it
 * declares. Null when the file holds none or they cannot be told apart from
 * team code.
 */
export function existingAutos(source: string, lang: Lang): OwnedRange[] | null {
  const code = sourceMask(source, lang).code;
  const definitions = [...definitionSources(source, lang).values()].map((range) => ({ ...range, start: definitionStart(source, range.start) }))
    .sort((a, b) => a.start - b.start);
  if (!definitions.length || definitions.some((entry, index) => index > 0 && code.slice(definitions[index - 1].end, entry.start).trim())) return null;
  const body = lineRange(source, "autos", definitions[0].start, definitions.at(-1)!.end);
  // a definition starts at its line's start, so the block's indent is read from the line itself.
  return body && [importsRange(source, lang, "autos-imports"), { ...body, indent: /^[\t ]*/.exec(source.slice(body.start))![0] }];
}

/**
 * Forgets the autos blocks Tempo wrote into a team class, after they were
 * removed or the code around them changed, and takes the autos the file still
 * holds as Tempo's own. The file is left as it is; the next write replaces
 * that code with the workspace's, keeping a backup, or places Tempo's code at
 * its destination again when the file holds none.
 */
export async function forgetWritten(): Promise<void> {
  await trackExisting(true);
  decided.delete("autos");
  useReadBackStore.getState().report("autos", null);
}

/**
 * Takes the autos a team class holds as Tempo's own while Tempo tracks
 * nothing there. Returns whether the
 * file holds such code; when it holds none, the next write places Tempo's
 * code at its destination.
 */
export async function adoptExistingAutos(): Promise<boolean> {
  const adopted = await trackExisting(false);
  decided.delete("autos");
  return adopted;
}

/**
 * Replaces what Tempo tracks in the team class the autos go into with the
 * autos the file holds now. `tracked`: only when Tempo tracks blocks there
 * already.
 */
async function trackExisting(tracked: boolean): Promise<boolean> {
  const file = autosBlockFile();
  if (!file) return false;
  const { root, path, lang, key } = file;
  return withSourceLock(async () => {
    const tracking = readTracking();
    if (tracked && !tracking[key]?.slices) return false;
    const rest = withoutPiece(tracking[key], "autos");
    if (rest) tracking[key] = rest; else delete tracking[key];
    let source: string | null = null;
    try { source = await readCodeFile(root, path); } catch { /* a missing file is placed again by the next write. */ }
    const ranges = source === null ? null : existingAutos(source, lang);
    let adopted = false;
    if (source !== null && ranges) {
      try { tracking[key] = withPiece(tracking[key], "autos", { slices: trackPlainSource(source, lang, ranges).slices }); adopted = true; }
      catch { /* code Tempo cannot identify uniquely stays the team's. */ }
    }
    saveTracking(tracking);
    return adopted;
  });
}

/**
 * Imports external edits of the autos destination: the autos class, or the
 * autos block in a team class. Returns null when there is nothing to read
 * back, so a reverted edit clears an earlier report.
 */
export async function readBackAutosFile(options: ReadBackOptions = {}): Promise<ReadBackResult> {
  return readBack("autos", options, async ({ source, owned, lang, file, key, fileWins, stillCurrent, unchanged, pathsSaved }) => {
    let written: string, edited: string, slices: PlainSlice[] | undefined;
    if (owned.text !== undefined) { written = owned.text; edited = source; }
    else {
      const edit = editedBlock(source, lang, owned.slices!, ["autos"], file, "path and auto definitions",
        trackingInWorkspace() ? { finder: autosFinder(lang), name: "autos", kind: "autos" } : undefined)
        ?? definitionsBeside(source, lang, owned.slices!);
      if (!edit) return null;
      written = owned.slices!.find((slice) => slice.id === "autos")?.text ?? "";
      edited = edit.slices.find((slice) => slice.id === "autos")?.text ?? "";
      slices = edit.slices;
    }
    const inserted = owned.text === undefined;
    const plan = planReadBack(written, edited, file, currentContext(lang, inserted), owned.generated, owned.pathLinks, fileWins);
    if (!await unchanged()) return KEEP;
    const before = { paths: useProjectStore.getState().paths, autos: useProjectStore.getState().autos };
    await applyImportedPaths(plan.paths, stillCurrent);
    pathsSaved();
    if (!stillCurrent()) return KEEP;
    const store = useProjectStore.getState();
    const now = Date.now();
    store.addProjects([], plan.autos.filter((auto) => !store.autos[auto.id]).map((auto) => ({ ...auto, createdAt: now, updatedAt: now })));
    for (const auto of plan.autos.filter((entry) => store.autos[entry.id])) {
      const saved = store.autos[auto.id];
      store.updateAuto(auto.id, { root: auto.root, name: auto.name, codeName: auto.codeName,
        semanticRevision: (saved.semanticRevision ?? 0) + 1 });
      const open = useAutoEditorStore.getState();
      if (open.auto?.id === auto.id && !open.dirty) open.loadAuto(auto.id);
    }
    // autos before the paths they used, so no saved auto points at a removed path.
    const removed = { file, paths: plan.removedPaths.map((id) => store.paths[id]).filter(Boolean),
      autos: plan.removedAutos.map((id) => store.autos[id]).filter(Boolean) };
    if (removed.autos.length) store.deleteProjects("autos", removed.autos.map((auto) => auto.id));
    if (removed.paths.length) store.deleteProjects("paths", removed.paths.map((path) => path.id));
    if (removed.autos.length || removed.paths.length) useReadBackStore.getState().noteRemoved(removed);
    const generated = adoptedBaseline(edited, lang, owned.generated, plan.imported, currentContext(lang, inserted).generated);
    const pathLinks = plan.links;
    const adopted: WrittenFile = slices ? { slices, generated, pathLinks } : { text: source, generated, pathLinks };
    adoptWritten(key, adopted, "autos");
    const changed = plan.imported.length;
    const gone = [...removed.paths, ...removed.autos].map((doc) => doc.name);
    if (changed || gone.length) {
      const after = useProjectStore.getState();
      const importId = noteImport({ source: "autos", file, changes: [],
        names: [...plan.paths, ...plan.autos].map((doc) => doc.name).concat(gone),
        undo: documentsUndo(before, after, [...plan.paths.map((doc) => doc.id), ...plan.removedPaths], [...plan.autos.map((doc) => doc.id), ...plan.removedAutos]),
        ...resolution(plan.overrode.length > 0, options, key, owned, adopted, source) });
      return { state: "imported", file, importId, message: [changed ? `Imported ${changed} ${changed === 1 ? "edit" : "edits"} from ${file}.` : "",
        gone.length ? `Removed ${gone.join(", ")}, as ${file} no longer defines ${gone.length === 1 ? "it" : "them"}.` : ""].filter(Boolean).join(" ") };
    }
    // only formatting changed; Tempo's own unwritten changes stay to be written.
    return plan.tempoChanged ? null : { state: "imported", file, message: `${file} matches Tempo.` };
  });
}

/** The robot config a configuration generates, as the setup file states it. */
function setupText(config: RobotConfig, limits: DefaultPathLimits): string {
  const settings = useSettingsStore.getState();
  return robotSetupCode(config, settings.defaultLang, settings.wpilibYear, pathLimitsForCode(limits, config), configSpelling()).config;
}

/** The config's settings as Tempo spells them, so two spellings of the same settings compare equal. */
const settingsText = (config: RobotConfig, limits: DefaultPathLimits) => setupText({ ...config, writtenCode: undefined }, limits);

/**
 * Source with the configuration's statements and the imports removed and
 * whitespace dropped: what read-back requires unchanged. An option added by
 * hand may need an import of its own, so imports are free to change.
 */
function outsideConfig(source: string, lang: Lang, range: DiscoveredRobotConfig["range"]): string {
  const code = sourceMask(source.slice(0, range.start) + source.slice(range.end), lang).code;
  const imports = lang === "java" ? /\bimport\s+(?:static\s+)?[\w.$*]+\s*;/g : lang === "python" ? /^(?:from\s+[\w.]+\s+import\s+(?:\([^)]*\)|[^\n]*)|import\s+[^\n]*)$/gm : /^[ \t]*#include[^\n]*$/gm;
  return code.replace(imports, "").replace(/\s+/g, "");
}

/**
 * Imports external edits of the setup file's robot config. The edit is
 * imported only when Tempo has not changed the configuration since the file
 * became Tempo's, or changed it the same way; otherwise both sides changed and
 * the edit is a conflict.
 */
export async function readBackSetupFile(options: ReadBackOptions = {}): Promise<ReadBackResult> {
  return readBack("config", options, async ({ source, owned, lang, file, root, key, fileWins, stillCurrent, unchanged }) => {
    // a block in a class of the team's: what is between Tempo's markers is the editable text, and the rest of the file is the team's.
    const inClass = owned.block !== undefined;
    let edited = source;
    if (inClass) {
      const { config: region } = configRegions(source, lang);
      if (!region) throw new ReadBackError("blocked", `Tempo can't find its config block in ${file}. Put the block back between its tempo:begin and tempo:end comments, or use Tempo's version.`);
      edited = blockText(region);
      if (edited === owned.block && !useRobotStore.getState().config.keptCodeWithheld) return null;
    }
    // a block names a generated type in full where its file gives the short name another meaning; the config is read in the short names.
    const held = edited;
    if (inClass) edited = plainBlockNames(edited, lang);
    const wrote = inClass ? plainBlockNames(owned.block!, lang) : owned.text;
    if (wrote === undefined) return null;
    const robot = useRobotStore.getState().config;
    const catalog = await readConnectedConstants(root);
    // a block's names are the file's: its imports and the scopes around it.
    const scope = catalog ? sourceConstantScope(source, catalog, lang) : undefined;
    const discover = (text: string) => {
      try {
        const found = discoverRobotConfig(text, lang, robot, scope?.values, text === edited ? held : text, source, scope);
        if (!found) throw new Error(`${file} no longer holds the robot config.`);
        return found;
      } catch (error) { throw new ReadBackError("blocked", error instanceof Error ? error.message : String(error)); }
    };
    // a workspace that left out the team's kept lines takes them back from the file and nothing else.
    if (robot.keptCodeWithheld) {
      let back: Pick<RobotConfig, "keptCode" | "writtenCode" | "constantBindings"> = {};
      try {
        const found = discover(edited).config;
        back = { ...(found.keptCode ? { keptCode: found.keptCode } : {}), ...(found.writtenCode ? { writtenCode: found.writtenCode } : {}),
          ...(found.constantBindings ? { constantBindings: found.constantBindings } : {}) };
      } catch { back = {}; }
      if (!await unchanged()) return KEEP;
      useRobotStore.getState().setRobot(({ keptCodeWithheld: _withheld, keptCode: _kept, writtenCode: _written, ...config }) => ({ ...config, ...back }));
      return null;
    }
    const incoming = discover(edited);
    if (outsideConfig(edited, lang, incoming.range) !== outsideConfig(wrote, lang, discover(wrote).range)) {
      throw new ReadBackError("blocked", `Only the robot config in ${file} can be edited outside Tempo.`);
    }
    const settings = useSettingsStore.getState();
    const now = setupText(robot, settings);
    const limits = importedPathLimits(incoming.defaults, settings, incoming.config, incoming.heldLimits);
    const next = setupText(incoming.config, limits);
    const sameSettings = settingsText(incoming.config, limits) === settingsText(robot, settings);
    const tempoChanged = owned.setup !== now;
    // an edit of the file's form alone: its settings are the ones Tempo wrote, so an unwritten change in Tempo stands and is edited into the new text.
    const lastWritten = discover(wrote);
    const sameAsWritten = settingsText(incoming.config, limits)
      === settingsText(lastWritten.config, importedPathLimits(lastWritten.defaults, settings, lastWritten.config, lastWritten.heldLimits));
    if (tempoChanged && !sameSettings && sameAsWritten) {
      if (!await unchanged()) return KEEP;
      useRobotStore.getState().setRobot(({ writtenCode: _written, ...config }) => incoming.config.writtenCode ? { ...config, writtenCode: incoming.config.writtenCode } : config);
      adoptWritten(key, inClass ? { block: held, setup: next, setupImports: owned.setupImports } : { text: source, setup: next, setupImports: owned.setupImports }, "setup", source);
      return null;
    }
    if (tempoChanged && !sameSettings && !fileWins) {
      // what differs between the two versions, each as "setting Tempo's value -> the file's value".
      const differs = configChanges(configUndo(robot, settings), configUndo(incoming.config, limits))
        .map((change) => changeText(change, (text) => formatQuantityText(text, settings)));
      throw bothChanged(`Robot configuration changed in both Tempo and ${file}.${differs.length ? ` Tempo → ${file}: ${differs.join("; ")}.` : ""}`);
    }
    if (!await unchanged()) return KEEP;
    const before = configUndo(robot, settings);
    if (!sameSettings) await applyImportedConfig(incoming, stillCurrent);
    // the same settings in other words: the team's spelling is kept for the next write, with nothing to report.
    else if (next !== now) useRobotStore.getState().setRobot(({ writtenCode: _written, ...config }) => incoming.config.writtenCode ? { ...config, writtenCode: incoming.config.writtenCode } : config);
    const entry: WrittenFile = inClass ? { block: held, setup: next, setupImports: owned.setupImports } : { text: source, setup: next, setupImports: owned.setupImports };
    adoptWritten(key, entry, "setup", source);
    if (!sameSettings) {
      const after = configUndo(useRobotStore.getState().config, useSettingsStore.getState());
      const changes = configChanges(before, after);
      const importId = noteImport({ source: "config", file, changes, names: changes.map((change) => change.label),
        undo: { kind: "config", before, after }, ...resolution(tempoChanged, options, key, owned, entry, source) });
      return { state: "imported", file, importId, message: `Imported robot configuration edits from ${file}.` };
    }
    return tempoChanged ? null : { state: "imported", file, message: `${file} matches Tempo.` };
  });
}

/**
 * Imports external edits of the poses file into Waypoints: constants edited,
 * renamed, added or removed update, rename, add or remove their poses, unless
 * Tempo changed the same pose since the file became Tempo's.
 */
export async function readBackPosesFile(options: ReadBackOptions = {}): Promise<ReadBackResult> {
  return readBack("poses", options, async ({ source, owned, lang, file, key, fileWins, stillCurrent, unchanged }) => {
    // a block in a class of the team's: what is between Tempo's markers is the editable text, and the rest of the file is the team's.
    const inClass = owned.poses !== undefined;
    let edited = source;
    if (inClass) {
      const region = blockRegions(source, lang, "poses").block;
      if (!region) throw new ReadBackError("blocked", `Tempo can't find its waypoints block in ${file}. Put the block back between its tempo:begin and tempo:end comments, or use Tempo's version.`);
      edited = blockText(region);
      if (edited === owned.poses) return null;
    }
    const wrote = inClass ? owned.poses : owned.text;
    if (wrote === undefined) return null;
    const settings = useSettingsStore.getState();
    const before = usePoseStore.getState().poses;
    const written = posesFile(sortedPoses(before), lang, settings.wpilibYear, settings.robotCode[lang],
      { angleUnit: settings.angularUnit, origin: activePackOrigin() });
    if (!written) return null;
    const generated = inClass ? written.body : written.text;
    let plan: PosePlan;
    try {
      // a stored record is read as it is, so only links of the right shape count.
      const links = Array.isArray(owned.poseLinks)
        ? owned.poseLinks.filter((link) => typeof link?.id === "string" && typeof link.name === "string") : undefined;
      plan = planPoseReadBack(wrote, edited, file, lang, generated, sortedPoses(before), useProjectStore.getState().paths, fileWins, (name) => {
        let id = `source-${name}`;
        while (Object.hasOwn(before, id)) id += "-pose";
        return id;
      }, links);
    } catch (error) {
      if (error instanceof PoseReadBackError) throw new ReadBackError(error.state, error.message, error.versions);
      throw error;
    }
    if (!await unchanged() || usePoseStore.getState().poses !== before) return KEEP;
    if (!stillCurrent()) return KEEP;
    // added poses keep the ids the plan gave them, so Undo and later imports find them.
    const now = Date.now();
    const next: Record<string, NamedPose> = { ...before };
    for (const pose of plan.poses) next[pose.id] = before[pose.id] ? { ...pose, updatedAt: now } : { ...pose, createdAt: now, updatedAt: now };
    for (const id of plan.removed) delete next[id];
    if (!await savePoses(next, () => stillCurrent() && usePoseStore.getState().poses === before)) return KEEP;
    const adopted: WrittenFile = inClass ? { poses: edited, poseLinks: plan.links } : { text: source, poseLinks: plan.links };
    adoptWritten(key, adopted, "poses");
    if (!plan.imported.length) return plan.tempoChanged ? null : { state: "imported", file, message: `${file} matches Tempo.` };
    const after = usePoseStore.getState().poses;
    const touched = [...plan.poses.map((pose) => pose.id), ...plan.removed];
    const importId = noteImport({ source: "poses", file, changes: [],
      names: touched.map((id) => after[id]?.name ?? before[id]?.name ?? id),
      undo: { kind: "poses", poses: Object.fromEntries(touched.map((id) => [id, { before: before[id] ?? null, after: after[id] ?? null }])) },
      ...resolution(plan.overrode.length > 0, options, key, owned, adopted, source) });
    const count = plan.imported.length;
    return { state: "imported", file, importId, message: `Imported ${count} ${count === 1 ? "edit" : "edits"} from ${file}.` };
  });
}

/** How what a file holds of a piece differs from what Tempo would write there now. */
export interface HeldDifference {
  /** what differs, one line each, as a dialog lists it. */
  lines: string[];
  /** why the file's version can't be imported into the workspace, when it can't. */
  unreadable?: string;
}

const reason = (error: unknown) => error instanceof Error ? error.message : String(error);

/** The names two versions declare differently: those only Tempo's has, those only the file's has, and those both have with other values. */
function namedDifferences<T>(tempos: ReadonlyMap<string, T>, files: ReadonlyMap<string, T>, same: (a: T, b: T) => boolean, file: string): string[] {
  const listed = (label: string, names: readonly string[]) => names.length ? [`${label}: ${names.join(", ")}`] : [];
  return [...listed("Only in Tempo", [...tempos.keys()].filter((name) => !files.has(name))),
    ...listed(`Only in ${file}`, [...files.keys()].filter((name) => !tempos.has(name))),
    ...listed("Different", [...tempos.keys()].filter((name) => files.has(name) && !same(tempos.get(name)!, files.get(name)!)))];
}

/**
 * How the config block `held`, as a file holds it, differs from `tempos`,
 * the block Tempo would write there: the settings that differ, each with
 * Tempo's value and the file's. Null when both state the same config, read
 * as read-back reads them. `wrote` is the record a take-over keeps of
 * Tempo's block; a file's version read-back could not import against it is
 * `unreadable`. `root` is the folder the file's constants are read from, and
 * `containing` the file that holds the block, whose imports and scopes give
 * its names their meaning.
 */
export async function setupDifference(held: string, tempos: string, wrote: string, lang: Lang, root: string, file: string, containing = held): Promise<HeldDifference | null> {
  if (held === tempos) return null;
  const robot = useRobotStore.getState().config;
  const settings = useSettingsStore.getState();
  try {
    const catalog = await readConnectedConstants(root);
    const scope = catalog ? sourceConstantScope(containing, catalog, lang) : undefined;
    const discover = (text: string) => {
      const found = discoverRobotConfig(text, lang, robot, scope?.values, text, containing, scope);
      if (!found) throw new Error(`${file} holds no robot config Tempo can read.`);
      return found;
    };
    const edited = plainBlockNames(held, lang), written = plainBlockNames(wrote, lang);
    const incoming = discover(edited);
    const limits = importedPathLimits(incoming.defaults, settings, incoming.config, incoming.heldLimits);
    const readable = outsideConfig(edited, lang, incoming.range) === outsideConfig(written, lang, discover(written).range);
    if (readable && settingsText(incoming.config, limits) === settingsText(robot, settings)) return null;
    const lines = configChanges(configUndo(robot, settings), configUndo(incoming.config, limits)).map((change) => change.before === "" ? change.label
      : `${change.label}: ${formatQuantityText(change.before, settings)} in Tempo, ${formatQuantityText(change.after, settings)} in ${file}`);
    return { lines: lines.length ? lines : ["The robot config differs."],
      ...(readable ? {} : { unreadable: `Only the robot config in ${file} can be edited outside Tempo.` }) };
  } catch (error) { return { lines: ["The robot config differs."], unreadable: reason(error) }; }
}

/**
 * How the waypoints block `held`, as a file holds it, differs from `tempos`,
 * the block Tempo would write there: the constants only one of them
 * declares and those they give other values. Null when both declare the
 * same constants. `wrote` is the record a take-over keeps of Tempo's block;
 * a file's version read-back could not import against it is `unreadable`.
 */
export function posesDifference(held: string, tempos: string, wrote: string, lang: Lang, file: string): HeldDifference | null {
  if (held === tempos) return null;
  const lines: string[] = [];
  try {
    const constants = (text: string) => new Map(poseConstantSpans(text, lang).map((span) => [span.constant.name, span.constant]));
    lines.push(...namedDifferences(constants(tempos), constants(held), samePose, file));
    const poses = usePoseStore.getState().poses;
    planPoseReadBack(wrote, held, file, lang, tempos, sortedPoses(poses), useProjectStore.getState().paths, true, (name) => `source-${name}`);
    return lines.length ? { lines } : null;
  } catch (error) { return { lines: lines.length ? lines : ["The waypoints differ."], unreadable: reason(error) }; }
}

/**
 * How the autos block `held`, as a file holds it, differs from `tempos`,
 * the block Tempo would write in its place: the paths and autos only one of
 * them defines and those they define differently. Null when both hold the
 * same code but for whitespace. `generated` and `links` are what Tempo
 * generates now; a file's version read-back could not import against
 * `tempos` is `unreadable`.
 */
export function autosDifference(held: string, tempos: string, lang: Lang, file: string, generated: Readonly<Record<string, string>>,
  links: readonly { id: string; symbol: string }[]): HeldDifference | null {
  const lines = namedDifferences(definitionStatements(tempos, lang), definitionStatements(held, lang), (a, b) => a === b, file);
  if (!lines.length) {
    if (withoutWhitespace(tempos, lang) === withoutWhitespace(held, lang)) return null;
    lines.push("The code around the paths and autos differs.");
  }
  try {
    planReadBack(tempos, held, file, currentContext(lang, true), generated, links, true);
    return { lines };
  } catch (error) { return { lines, unreadable: reason(error) }; }
}

const sameStatus = (a: ReadBackStatus | null | undefined, b: ReadBackStatus | null) =>
  (a ?? null) === b || !!a && !!b && a.state === b.state && a.message === b.message && a.file === b.file
    && a.importId === b.importId && a.versions === b.versions;

/**
 * One read-back check of each destination, reported only when its outcome
 * differs from what is shown. Returns false when the workspace overtook a
 * check, which then decides again on the next one.
 */
export async function checkReadBack(kinds: readonly ReadBackKind[] = ["autos", "config", "poses"]): Promise<boolean> {
  let settled = true;
  for (const kind of kinds) {
    // the setup with Read edits back off is not read; what was reported about it goes.
    if (!readBackRuns(kind)) {
      if (useReadBackStore.getState().status[kind]) useReadBackStore.getState().report(kind, null);
      continue;
    }
    if (!await checkOne(kind)) settled = false;
  }
  return settled;
}

const READ_BACKS = { autos: readBackAutosFile, config: readBackSetupFile, poses: readBackPosesFile } as const;

/** One read-back reported when its outcome differs from what is shown; false when the workspace overtook it. */
async function checkOne(kind: ReadBackKind, options: ReadBackOptions = {}): Promise<boolean> {
  let status: ReadBackStatus | null;
  try {
    const result = await READ_BACKS[kind](options);
    if (result === KEEP) return false;
    status = result;
  }
  catch (error) { status = { state: "blocked", message: error instanceof Error ? error.message : String(error), file: "" }; }
  const store = useReadBackStore.getState();
  // an import stays reported until something else is; any other status follows the file.
  if (status === null && store.status[kind]?.state === "imported") return true;
  if (!sameStatus(store.status[kind], status)) store.report(kind, status);
  return true;
}

/**
 * "Use the file's version": imports the file's edit even where Tempo changed
 * the same definition, dropping the Tempo change. An edit Tempo can't read,
 * or any other conflict, is still reported instead.
 */
export async function takeFileVersion(kind: ReadBackKind): Promise<void> {
  if (!readBackRuns(kind)) return;
  if (!await checkOne(kind, { fileWins: true })) throw new StaleImportError("The workspace changed while reading back. Try again.");
  const status = useReadBackStore.getState().status[kind];
  if (status && status.state !== "imported") throw new Error(status.message);
}

/**
 * Stops a move of the robot config while its file holds edits nothing has
 * taken: what the file holds is read first, and a conflict that is still open
 * leaves everything where it is.
 */
export async function settleConfigForMove(): Promise<void> {
  if (readBackRuns("config")) await checkReadBack(["config"]);
  const status = useReadBackStore.getState().status.config;
  if (status && status.state !== "imported") throw new Error(`The robot config in ${status.file || "its file"} has edits Tempo hasn't taken. Resolve them on the Code screen, then move it.`);
  if (useRobotStore.getState().config.keptCodeWithheld) throw new Error("Tempo is missing the lines this config keeps from the team's code. Read the file back or choose Write without them, then move it.");
}

/** Whether a read-back runs for its file now. */
export function readBackRuns(kind: ReadBackKind): boolean {
  return readBackOn(useCodeSyncStore.getState(), kind);
}

/** Desktop: checks the written destinations every second and on focus. */
export function useRobotCodeReadBack(): void {
  const writable = useRobotFilesWritable();
  useEffect(() => {
    if (!isTauri() || !writable) return;
    let stopped = false, running = false;
    const poll = async () => {
      if (stopped || running || !robotFilesWritable() || draftHeld()) return;
      running = true;
      try { if (!stopped) await checkReadBack(); } finally { running = false; }
    };
    const interval = setInterval(() => { void poll(); }, 1000);
    const focused = () => { void poll(); };
    window.addEventListener("focus", focused);
    return () => { stopped = true; clearInterval(interval); window.removeEventListener("focus", focused); };
  }, [writable]);
}
