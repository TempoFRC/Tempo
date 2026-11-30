// The one migration of an old setup block (oldSetup.ts): once confirmed, the
// block in the team class becomes the configure call alone, which is robot
// code's from then on, and the setup file is written. Nothing else reads the
// block. The migration is whole or not at all: a block it cannot read stops
// it before anything changes, and a write that fails puts back what the
// writes before it changed.
import type { Lang } from "../../planner/types";
import { useSettingsStore } from "../settings/settingsStore";
import { withSourceLock } from "../sync/codeSync";
import { inspectManagedSource } from "../sync/managedSource";
import { adoptPlainSourceEdit, convertManagedSource, importOffset, inspectPlainSource, type PlainRegion, type PlainSlice } from "../sync/plainSource";
import { readCodeFile, writeCodeFile } from "../sync/sourceFiles";
import { sourceMask } from "../../code/existing";
import { allianceCheck, callWithSetup, configureCalls, configureSnippet, setupReference, type SetupReference } from "./configureCall";
import { useRobotStore } from "../robot/robotStore";
import { readBlockHolder } from "./blockHolders";
import { logActivity } from "./codeActivity";
import { writeRobotProject } from "./projectSync";
import { setHome } from "./destinationEdits";
import { workspaceRobotFiles } from "./workspaceFiles";
import { fileLocation, placement, sourceLocation } from "./where";
import { readTracking, saveTracking, type WrittenFile } from "./writtenFiles";
import { CONFIG_IDS, useSetupMigration, type OldSetup, type UnreadSetup } from "./oldSetup";

const lines = (text: string, indent: string, newline: string) => text.split("\n").map((line) => (line ? indent + line : line) + newline).join("");

/** a `drive` parameter of an old setup class's method, as the constructor names the subsystem. */
const asSubsystem = (call: string, lang: Lang) => call.replace(/(?<![.:>]\s*)\bdrive\b/g, lang === "python" ? "self" : "this");

/**
 * How the configure call names the config where it is chosen to go. `own`:
 * the config stays in the call's own class, which names it without an import
 * (Python: as the module's own constant).
 */
function chosenReference(lang: Lang, own: boolean): SetupReference {
  const named = setupReference(lang, useSettingsStore.getState().robotCode[lang]);
  return own ? { ...named, imports: "", expression: lang === "python" ? "CONFIG" : named.expression } : named;
}

/** The setup class an old block calls: `TempoSetup.configure(this)` names `TempoSetup`. */
function calledSetupClass(source: string): string | null {
  return /\b([A-Za-z_]\w*)\s*(?:\.|::)\s*configure\s*\(\s*(?:this|self)\s*\)/.exec(source)?.[1] ?? null;
}

/**
 * The team file with the old block replaced by the configure call. The call
 * keeps the drivetrain arguments the block had and takes the setup file's
 * config; a block that called an old setup class takes that class's call,
 * read from `setupClass`. Null when the block is not found as Tempo wrote it,
 * or calls a setup class whose own call cannot be read.
 */
export function withoutOldSetup(source: string, lang: Lang, slices: readonly PlainSlice[] | undefined, setupClass: string | null, own = false): string | null {
  const settings = useSettingsStore.getState();
  const destinations = settings.robotCode[lang];
  const named = setupReference(lang, destinations);
  const reference = chosenReference(lang, own);
  let text = source, regions: PlainRegion[];
  try {
    if (!slices) {
      const marked = inspectManagedSource(source, lang).filter((region) => CONFIG_IDS.has(region.id));
      const converted = convertManagedSource(source, lang, marked.map((region) => region.id), Object.fromEntries(marked.map((region) => [region.id, region.body])));
      text = converted.contents;
      slices = converted.slices;
    }
    regions = inspectPlainSource(text, lang, slices).filter((region) => CONFIG_IDS.has(region.id));
  } catch { return null; }
  const block = regions.find((region) => region.id === "config");
  if (!block) return null;
  const snippet = configureSnippet(lang, settings.wpilibYear, destinations);
  const fromClass = setupClass === null ? null : callWithSetup(setupClass, lang, reference);
  const written = callWithSetup(block.body, lang, reference) ?? (fromClass && asSubsystem(fromClass, lang));
  // a block that calls a setup class has its drivetrain arguments there and nowhere else.
  if (written === null && calledSetupClass(block.body)) return null;
  const call = written ?? snippet.call;
  const newline = block.newline;
  const outside = regions.reduceRight((rest, region) => rest.slice(0, region.start) + rest.slice(region.end), text);
  const imports = snippet.imports.split("\n").filter((line) => !(own && line === named.imports)).filter((line) => !outside.split(/\r\n|\n|\r/).some((other) => other.trim() === line));
  const importsRegion = regions.find((region) => region.id === "config-imports");
  const at = importsRegion ?? { start: importOffset(text, lang), end: importOffset(text, lang) };
  const edits = [
    { start: at.start, end: at.end, text: imports.length ? lines(imports.join("\n"), "", newline) : "" },
    ...regions.filter((region) => region.id === "config-declaration").map((region) => ({ start: region.start, end: region.end, text: "" })),
    { start: block.start, end: block.end, text: lines(call, block.indent, newline) },
  ].sort((a, b) => b.start - a.start);
  return edits.reduce((rest, edit) => rest.slice(0, edit.start) + edit.text + rest.slice(edit.end), text);
}

/** The migration stopped before changing anything: the old block is not as Tempo wrote it. */
export class UnreadSetupError extends Error {
  constructor(readonly unread: UnreadSetup) {
    super(`${unread.line ? `${unread.name}, line ${unread.line}: ` : ""}${unread.reason} Nothing was changed. Paste the new call over the old block by hand, then confirm.`);
    this.name = "UnreadSetupError";
  }
}

type Unread = Pick<UnreadSetup, "line" | "text" | "reason">;
const lineAt = (source: string, offset: number) => source.slice(0, offset).split(/\r\n|\n|\r/).length;
const lineText = (source: string, line: number) => source.split(/\r\n|\n|\r/)[line - 1]?.trim() ?? "";

/** The first line of a tracked block that is not as Tempo wrote it, found between the code that was on each side of the block. */
function editedLine(source: string, lang: Lang, slices: readonly PlainSlice[]): Unread | null {
  for (const id of ["config", "config-declaration", "config-imports"] as const) {
    const saved = slices.find((slice) => slice.id === id);
    if (!saved?.text) continue;
    let region: PlainRegion | undefined;
    try {
      const found = adoptPlainSourceEdit(source, lang, slices, id)?.slices;
      region = found && inspectPlainSource(source, lang, found).find((entry) => entry.id === id);
    } catch { continue; }
    if (!region) continue;
    const wrote = saved.text.split(/\r\n|\n|\r/), holds = region.body.split(/\r\n|\n|\r/);
    const differs = holds.findIndex((line, index) => line.trim() !== (wrote[index] ?? "").trim());
    const line = lineAt(source, region.start) + Math.max(0, differs);
    return { line, text: lineText(source, line), reason: "this line is not as Tempo wrote it." };
  }
  return null;
}

/** Why `withoutOldSetup` could not take the block, naming the line when one can be named. */
function whyUnread(source: string, lang: Lang, slices: readonly PlainSlice[] | undefined, oldClassFile: string): Unread {
  const edited = slices && editedLine(source, lang, slices);
  if (edited) return edited;
  const code = sourceMask(source.replace(/\r\n?/g, "\n"), lang).code;
  const call = /\b[A-Za-z_]\w*\s*(?:\.|::)\s*configure\s*\(\s*(?:this|self)\s*\)/.exec(code);
  if (call) {
    const line = lineAt(code, call.index);
    return { line, text: lineText(source.replace(/\r\n?/g, "\n"), line),
      reason: `this line calls ${oldClassFile}, which has no single configure call to take the drivetrain arguments from.` };
  }
  return { reason: "Tempo can't find its old setup block as it wrote it." };
}

/**
 * What still keeps a call pasted by hand from standing in for the old block:
 * the file must pass the config where it is chosen to go, and must no longer
 * call the setup class the setup file replaces. Null when the file is ready.
 */
function notPasted(source: string, lang: Lang, reference: SetupReference, replacedClass: string | null): Unread | null {
  const text = source.replace(/\r\n?/g, "\n");
  const code = sourceMask(text, lang).code;
  const stale = replacedClass === null ? null
    : new RegExp(`\\b${replacedClass.replace(/[$]/g, "\\$")}\\s*(?:\\.|::)\\s*configure\\s*\\(`).exec(code);
  if (stale) {
    const line = lineAt(code, stale.index);
    return { line, text: lineText(text, line), reason: `this line still calls ${replacedClass}'s configure, which the new config does not have.` };
  }
  const calls = configureCalls(text, lang, reference);
  if (calls.some((call) => call.config.kind === "gui")) return null;
  if (!calls.length) return { reason: `no configure call that passes ${reference.expression} is in the file yet.` };
  return { line: calls[0].line, text: lineText(text, calls[0].line), reason: `this call does not pass ${reference.expression} as its config.` };
}

export interface MigrationResult {
  /** the team file whose block became the call; null when the call was pasted by hand and the file was left as it is. */
  replaced: string | null;
  setupFile: string;
}

/**
 * The one migration of an old setup block: the team file keeps the configure
 * call, outside anything Tempo tracks, and the config is written again in
 * the class the block was in, as a marked member, which becomes the config's
 * home. Each file replaced keeps a backup.
 *
 * A block that is not found as Tempo wrote it stops the migration with
 * `UnreadSetupError` before anything changes: both files, the tracking and
 * the destination stay as they were. `byHand` finishes such a migration once
 * the new call is pasted over the old block: the team file is checked and
 * left as it is. A write that fails after another succeeded puts the team
 * file, the tracking and the destination back.
 */
export async function migrateOldSetup(old: OldSetup, byHand = false): Promise<MigrationResult> {
  const before = useSettingsStore.getState();
  const lang = before.defaultLang;
  // an old setup class is read from the whole file the config has been written to, before the config moves into the class.
  const oldPlace = placement("setup", lang, before.robotCode[lang]);
  const oldClass = oldPlace && !oldPlace.connected ? fileLocation(before.codebaseDir, lang, oldPlace) : null;
  // C++ declares the class in the header beside the source the block is in.
  const classFile = lang === "cpp" ? old.path.replace(/^cpp\//, "").replace(/\.(?:cpp|cc|cxx)$/, ".h") : old.path;
  // the call names the config by the class this file declares.
  const holder = sourceLocation(before.codebaseDir, lang, classFile);
  const declares = await readCodeFile(holder.root, holder.path).catch(() => {
    throw new Error(lang === "cpp" ? `${classFile} was not found. Add the robot config to a header of yours from the Code screen instead.` : `${classFile} could not be read.`);
  });
  const declared = readBlockHolder(lang, { path: classFile }, declares, "config");
  const restoreDestination = () => useSettingsStore.getState().update({ robotCode: before.robotCode });
  setHome("setup", { path: classFile, kind: "block", ...(declared ? { holder: declared } : {}) });
  const setup = workspaceRobotFiles().files.find((file) => file.id === "setup");
  if (!setup) { restoreDestination(); throw new Error("The robot config can't be generated yet."); }
  const settings = useSettingsStore.getState();
  const destination = sourceLocation(settings.codebaseDir, lang, classFile);
  const own = lang !== "cpp";
  const reference = chosenReference(lang, own);
  let written: { source: string; contents: string } | null = null;
  let forgotten: WrittenFile | undefined;
  try {
    const replaced = await withSourceLock(async () => {
      const source = await readCodeFile(old.root, old.path);
      const tracking = readTracking();
      const slices = old.key ? tracking[old.key]?.slices : undefined;
      // a block that calls an old setup class takes the call from that class, read before the new setup file replaces it.
      let setupClass: string | null = null;
      const called = calledSetupClass(source);
      if (called && oldClass) {
        try { setupClass = await readCodeFile(oldClass.root, oldClass.path); } catch { setupClass = null; }
      }
      const contents = old.key && !slices ? null : withoutOldSetup(source, lang, slices, setupClass, own);
      const unread = contents !== null ? null
        : byHand ? notPasted(source, lang, reference, null)
          : whyUnread(source, lang, slices, oldClass?.path.split("/").at(-1) ?? `${called ?? "the setup class"}`);
      if (unread) {
        throw new UnreadSetupError({ ...unread, root: old.root, path: old.path, name: old.name,
          call: configureSnippet(lang, settings.wpilibYear, settings.robotCode[lang], reference, allianceCheck(useRobotStore.getState().config, lang)).text });
      }
      if (contents !== null && contents !== source) { await writeCodeFile(old.root, old.path, source, contents); written = { source, contents }; }
      if (old.key) { forgotten = tracking[old.key]; delete tracking[old.key]; saveTracking(tracking); }
      return contents !== null;
    });
    await writeRobotProject([setup], { overwrite: [destination.path] });
    useSetupMigration.setState({ unread: null });
    const setupFile = destination.path.split("/").at(-1)!;
    logActivity({ tone: "success", icon: "pencil", title: `Kept the robot config in ${setupFile}, as its own block`,
      detail: replaced ? `${old.name} keeps the configure call, which is yours to edit. Backups kept.`
        : `${old.name} keeps the call pasted there by hand and was left as it is.`, actions: [] });
    return { replaced: replaced ? old.name : null, setupFile };
  } catch (cause) {
    await withSourceLock(async () => {
      const undo = written as { source: string; contents: string } | null;
      // the team file goes back while it still holds what this migration wrote.
      if (undo && await readCodeFile(old.root, old.path).catch(() => null) === undo.contents) {
        await writeCodeFile(old.root, old.path, undo.contents, undo.source).catch(() => undefined);
      }
      if (old.key && forgotten) {
        const tracking = readTracking();
        if (!(old.key in tracking)) { tracking[old.key] = forgotten; saveTracking(tracking); }
      }
    });
    restoreDestination();
    if (cause instanceof UnreadSetupError) useSetupMigration.setState({ unread: cause.unread });
    throw cause;
  }
}
