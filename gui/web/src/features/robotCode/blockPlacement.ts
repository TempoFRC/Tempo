// Where Tempo's block sits in a team file with New code tracking on: the
// anchors that let a block be found again after the code around it moved,
// the spots Place lists, a move to the spot chosen there, written as a
// removal plus an insertion, and the code Place offers when a block can't be
// found.
import type { Lang } from "../../planner/types";
import { definitionSources } from "../../code";
import { sourceMask } from "../../code/existing";
import { useSettingsStore } from "../settings/settingsStore";
import { autosRegister } from "./destinations";
import { connection } from "./configureScan";
import { useProjectFactsStore } from "./projectFacts";
import { javaAutoMembers } from "../sync/javaAutoMembers";
import type { ManagedSection } from "../sync/managedSource";
import {
  importOffset, locatePlainSource, patchPlainSource, trackPlainSource,
  type BlockAnchor, type BlockId, type EditFinder, type OwnedRange, type PlainRegion, type PlainSlice, type PlainSourceResult,
} from "../sync/plainSource";
import {
  anchorAt, assignedNames, blockSlots, calledNames, findSourceDestinations, indentationUnit, insertAtSlot, referencedNames, slotOf,
  validateAutosMemberNames, type SlotOptions,
} from "../sync/sourceDestinations";

/** the method a Java autos block placed in a method of its own goes in. */
export const AUTOS_METHOD = "buildAutos";

/** The ids that move together as one block: the block and the call to its method. */
const MOVING: ReadonlySet<BlockId> = new Set(["autos", "autos-call"]);

/** Where a definition starts: its line, when only Java modifiers come before it there, as on Tempo's `public final` autos fields. */
export function definitionStart(source: string, start: number): number {
  const line = source.lastIndexOf("\n", start - 1) + 1;
  return /^[\t ]*(?:(?:public|private|protected|static|final)\s+)*$/.test(source.slice(line, start)) ? line : start;
}

/** identifiers a block reads that it doesn't set itself. */
export function usedNames(text: string, lang: Lang, className?: string): string[] {
  const code = sourceMask(text, lang).code;
  const own = new Set<string>();
  for (const statement of code.split(lang === "python" ? /\n/ : /;/)) for (const name of assignedNames(statement)) own.add(name);
  return [...referencedNames(code, className)].filter((name) => !own.has(name));
}

const escapedName = (name: string) => name.replace(/[$]/g, "\\$&");

/** The configure call as each language writes it. */
const CONFIGURE_CALL: Record<Lang, string> = {
  java: String.raw`\bTempo\s*\.\s*configure\s*\(`,
  python: String.raw`\bTempo\s*\.\s*configure\s*\(`,
  cpp: String.raw`\btempo\s*::\s*wpi\s*::\s*configure\s*\(`,
};

/**
 * Code that configures Tempo when a constructor runs it, from the project's
 * last read: the configure call, or creating the class whose constructor
 * holds it. The autos build their paths when they are created, and a path
 * needs the config the call installs: Java and Python throw without it.
 * Undefined while no call is known.
 */
function configuredBy(lang: Lang): SlotOptions["configured"] {
  const facts = useProjectFactsStore.getState().facts;
  const configure = facts?.lang === lang ? facts.configure : null;
  const found = configure ? connection(configure) : null;
  if (!configure || !found || found.state === "missing") return undefined;
  const name = found.call.holder && escapedName(found.call.holder);
  const creates = !name ? null : {
    java: String.raw`\bnew\s+${name}\s*[(<]|\b${name}(?:\s*<[^;=()]*>)?\s+[A-Za-z_$][\w$]*\s*=(?!=)`,
    python: String.raw`\b${name}\s*\(|:\s*${name}\s*=(?!=)`,
    cpp: String.raw`\b${name}\s*[({]|\bmake_(?:unique|shared)\s*<\s*${name}\b|\bnew\s+${name}\b`,
  }[lang];
  // a function of the project that returns a new instance creates it too.
  const factories = [...new Set((configure.factories ?? []).filter((entry) => entry.creates === found.call.holder).map((entry) => escapedName(entry.name)))];
  const made = factories.length ? String.raw`(?:\.|::)\s*(?:${factories.join("|")})\s*\(` : null;
  return { creates: new RegExp([CONFIGURE_CALL[lang], creates, made].filter(Boolean).join("|")), reason: `Can't go here: Tempo is configured later, in ${found.call.file}` };
}

/** What Place offers for an autos block whose text is `text`. */
export function slotOptions(lang: Lang, className: string | undefined, text: string): SlotOptions {
  // Java autos as locals outlive the constructor only by registering in the auto chooser.
  const membersOnly = lang === "java" && !autosRegister(useSettingsStore.getState().robotCode.java, "java")
    ? "Can't go here: autos in a constructor or method last only through the auto chooser, which is off" : undefined;
  const configured = configuredBy(lang);
  return { className, uses: usedNames(text, lang, className), calls: calledNames(sourceMask(text, lang).code), ...(membersOnly ? { membersOnly } : {}),
    ...(lang === "java" ? { members: true, method: AUTOS_METHOD } : {}), ...(configured ? { configured } : {}) };
}

const blank = (source: string, start: number, end: number) => source.slice(0, start) + source.slice(start, end).replace(/[^\r\n]/g, " ") + source.slice(end);

/** The anchor of a block at `start`..`end` of `contents`. */
export function rangeAnchor(contents: string, lang: Lang, id: BlockId, start: number, end: number, className?: string): BlockAnchor {
  return id.endsWith("imports") ? { region: "imports" } : anchorAt(blank(contents, start, end), lang, start, end, { className });
}

/** Each block's anchor in `contents`, where `slices` find them now. */
export function anchorSlices(contents: string, lang: Lang, slices: readonly PlainSlice[], className?: string): PlainSlice[] {
  const regions = locatePlainSource(contents, lang, slices).regions;
  return slices.map((slice): PlainSlice => {
    const region = regions.find((entry) => entry.id === slice.id)!;
    return { ...slice, anchor: rangeAnchor(contents, lang, slice.id, region.start, region.end, className) };
  });
}

/** A record's slices without its main block and what moves with it, as when the block is to be placed again. */
export function withoutBlock(slices: readonly PlainSlice[]): PlainSlice[] {
  return slices.filter((slice) => !MOVING.has(slice.id));
}

/**
 * A record's slices with anchors. A record kept before anchors existed gets
 * them from where its blocks are found now; a block it can't find yet takes
 * the whole file as its region, so its text alone can find it.
 */
export function withAnchors(source: string, lang: Lang, slices: readonly PlainSlice[], className?: string): PlainSlice[] {
  if (slices.every((slice) => slice.anchor)) return [...slices];
  try { return anchorSlices(source, lang, slices, className); }
  catch {
    return slices.map((slice) => slice.anchor ? slice : { ...slice, anchor: slice.id.endsWith("imports") ? { region: "imports" as const } : { region: "file" as const } });
  }
}

/**
 * The blocks of a record found after the code around them changed, tracked
 * where they are now, and which of them moved. Null when the record is as
 * it was: every block where Tempo left it, or one of them not found.
 */
export function refindBlocks(source: string, lang: Lang, slices: readonly PlainSlice[], className?: string): { slices: PlainSlice[]; moved: BlockId[] } | null {
  const anchored = withAnchors(source, lang, slices, className);
  const added = anchored.some((slice, index) => slice !== slices[index]);
  let located: { regions: PlainRegion[]; moved: BlockId[] };
  try { located = locatePlainSource(source, lang, anchored); } catch { return added ? { slices: anchored, moved: [] } : null; }
  if (!located.moved.length) return added ? { slices: anchored, moved: [] } : null;
  const ranges: OwnedRange[] = located.regions.map(({ id, start, end, indent, newline }) => ({ id, start, end, indent, newline }));
  return { slices: anchorSlices(source, lang, trackPlainSource(source, lang, ranges).slices, className), moved: located.moved };
}

/** the region of the file an anchor names: a constructor's, a method's or a class's body, or the whole file. */
export function anchorRegion(source: string, lang: Lang, anchor: BlockAnchor): { start: number; end: number } {
  const destinations = findSourceDestinations(source, lang, "autos");
  const ofClass = (entry: { className: string }) => !anchor.className || entry.className === anchor.className;
  const name = (label: string) => /([A-Za-z_$][\w$]*)\s*\(/.exec(label)?.[1];
  if (anchor.region === "constructor" || anchor.region === "class") {
    const ctor = destinations.find((entry) => entry.kind === "constructor" && ofClass(entry));
    if (ctor) return anchor.region === "constructor" ? { start: ctor.bodyStart, end: ctor.bodyEnd } : { start: ctor.classBodyStart, end: ctor.classBodyEnd };
  }
  if (anchor.region === "method") {
    const method = destinations.find((entry) => entry.kind === "method" && ofClass(entry) && name(entry.label) === anchor.method);
    if (method) return { start: method.bodyStart, end: method.bodyEnd };
  }
  return { start: 0, end: source.length };
}

/** runs of path and auto definitions with nothing but whitespace between them, inside `region`. */
function definitionRuns(source: string, lang: Lang, region: { start: number; end: number }): Array<{ start: number; end: number; symbols: string[] }> {
  const code = sourceMask(source, lang).code;
  // definitionSources keeps the first definition of each name; blanking those finds copies further on.
  const all: Array<{ symbol: string; start: number; end: number }> = [];
  for (let rest = source; ;) {
    const found = [...definitionSources(rest, lang)].map(([symbol, range]) => ({ symbol, start: range.start, end: range.end }));
    if (!found.length) break;
    all.push(...found);
    rest = found.reduce((text, range) => text.slice(0, range.start) + text.slice(range.start, range.end).replace(/[^\r\n]/g, " ") + text.slice(range.end), rest);
  }
  const definitions = all.map((range) => ({ ...range, start: definitionStart(source, range.start) }))
    .filter((range) => range.start >= region.start && range.end <= region.end).sort((a, b) => a.start - b.start);
  const runs: Array<{ start: number; end: number; symbols: string[] }> = [];
  for (const definition of definitions) {
    const last = runs.at(-1);
    if (last && !code.slice(last.end, definition.start).trim()) { last.end = definition.end; last.symbols.push(definition.symbol); }
    else runs.push({ start: definition.start, end: definition.end, symbols: [definition.symbol] });
  }
  return runs;
}

/** whether `range` lies in the anchor's region with its brackets balanced, and still reads as the block (`reads`). */
function holds(lang: Lang, reads: (code: string, text: string) => boolean): EditFinder["holds"] {
  return (source, slice, range) => {
    const region = anchorRegion(source, lang, slice.anchor!);
    if (range.start < region.start || range.end > region.end) return false;
    const text = source.slice(range.start, range.end);
    const code = sourceMask(text, lang).code;
    let depth = 0;
    for (const char of code) {
      if ("([{".includes(char)) depth++;
      else if (")]}".includes(char) && --depth < 0) return false;
    }
    return depth === 0 && reads(code, text);
  };
}

/**
 * Finds an autos block whose body was edited and whose surroundings changed:
 * the one run of definitions inside its anchor's region that defines one of
 * the paths or autos it held.
 */
export function autosFinder(lang: Lang): EditFinder {
  return {
    find: (source, slice) => {
      const held = new Set(definitionSources(slice.text, lang).keys());
      return definitionRuns(source, lang, anchorRegion(source, lang, slice.anchor!)).filter((run) => run.symbols.some((symbol) => held.has(symbol)));
    },
    holds: holds(lang, (_code, text) => definitionSources(text, lang).size > 0),
  };
}

/**
 * Code in a file that reads as an autos block, for Place to offer when Tempo
 * can't find its block: runs of definitions. Ranges the record's other blocks
 * hold are left out.
 */
export function lostCandidates(source: string, lang: Lang, others: readonly PlainRegion[]): Array<{ start: number; end: number }> {
  return definitionRuns(source, lang, { start: 0, end: source.length })
    .filter((range) => !others.some((other) => range.start < other.end && other.start < range.end));
}

/** the file without a method of the class that is now empty, and the blank line written before it. */
function withoutEmptyMethod(source: string, lang: Lang, className: string | undefined, name: string): string {
  const method = findSourceDestinations(source, lang, "autos").find((entry) => entry.kind === "method"
    && (!className || entry.className === className) && /([A-Za-z_$][\w$]*)\s*\(/.exec(entry.label)?.[1] === name);
  if (!method || source.slice(method.bodyStart, method.bodyEnd).trim()) return source;
  const header = source.lastIndexOf(`${name}(`, method.bodyStart);
  if (header < 0) return source;
  const lineOf = (offset: number) => Math.max(source.lastIndexOf("\n", offset - 1), source.lastIndexOf("\r", offset - 1)) + 1;
  let start = lineOf(header);
  // only the method as Tempo writes it, alone on its line, is Tempo's to remove.
  if (source.slice(start, method.bodyStart).trim() !== `private void ${name}() {`) return source;
  const previous = start > 0 ? lineOf(start - 1) : start;
  if (start > 0 && !source.slice(previous, start).trim()) start = previous;
  const rest = /^\}[\t ]*(?:\r\n|\n|\r)?/.exec(source.slice(method.bodyEnd));
  return rest ? source.slice(0, start) + source.slice(method.bodyEnd + rest[0].length) : source;
}

/** Python can't hold a compound statement with nothing under it, as removing a block from one would leave. */
function emptySuite(source: string): void {
  const lines = source.split(/\r\n|\n|\r/);
  const code = sourceMask(source, "python").code.split(/\r\n|\n|\r/);
  const width = (line: string) => line.replace(/\t/g, "        ").search(/\S|$/);
  code.forEach((line, index) => {
    if (!/^\s*(?:if|elif|else|for|while|try|except|finally|with|def|class|async)\b.*:\s*$/.test(line)) return;
    // a docstring is a statement; a comment is not.
    const next = lines.slice(index + 1).findIndex((entry) => entry.trim() && !entry.trim().startsWith("#"));
    if (next < 0 || width(lines[index + 1 + next]) <= width(lines[index])) {
      throw new Error(`Moving the block would leave "${line.trim()}" with nothing under it. Move it by hand, then point to it in Place.`);
    }
  });
}

const hasMethod = (source: string, lang: Lang, className: string | undefined, name: string) => findSourceDestinations(source, lang, "autos")
  .some((entry) => entry.kind === "method" && (!className || entry.className === className) && /([A-Za-z_$][\w$]*)\s*\(/.exec(entry.label)?.[1] === name);

/** The spot chosen in Place for a block not written yet can't take it. */
export class UnplacedError extends Error {
  constructor(message: string) { super(message); this.name = "UnplacedError"; }
}

export interface BlockPlan {
  lang: Lang;
  /** the generated sections, prepared for the file: the imports, then the block. */
  sections: readonly ManagedSection[];
  className?: string;
}

/**
 * Writes the block at the spot `place` names: removed from where `slices`
 * find it and inserted there, or inserted for the first time when `slices`
 * hold none. A block in a method of its own also writes the method and one
 * call to it at the end of the constructor; leaving that spot removes both.
 * A legacy empty declaration is dropped with the move.
 */
export function placeBlock(text: string, plan: BlockPlan, slices: readonly PlainSlice[] | undefined, place: BlockAnchor): PlainSourceResult {
  const { lang, className } = plan;
  const tracked = slices ?? [];
  const regions = tracked.length ? locatePlainSource(text, lang, tracked).regions : [];
  const staying = tracked.filter((slice) => !MOVING.has(slice.id));
  const cut = (ids: ReadonlySet<BlockId>) => [...regions].filter((entry) => ids.has(entry.id)).sort((a, b) => b.start - a.start)
    .reduce((source, region) => source.slice(0, region.start) + source.slice(region.end), text);
  let base = cut(MOVING);
  const previous = tracked.find((slice) => slice.id === "autos")?.anchor;
  if (previous?.region === "method" && previous.method === AUTOS_METHOD) {
    const emptied = withoutEmptyMethod(base, lang, previous.className ?? className, previous.method);
    // a method still holding the team's code keeps the call that runs it.
    base = emptied !== base ? emptied : cut(new Set([...MOVING].filter((id) => id !== "autos-call")));
  }
  if (lang === "python") emptySuite(base);
  const body = plan.sections.find((section) => section.id === "autos")?.text ?? "";
  const slot = slotOf(blockSlots(base, lang, slotOptions(lang, className, body)), place);
  if (!slot) throw new Error("The spot chosen in Place is gone. Choose a spot again in Place.");
  if (slot.invalid) throw new Error(`${slot.invalid}. Choose another spot in Place.`);
  const newline = base.match(/\r\n|\n|\r/)?.[0] ?? "\n";
  let contents: string;
  const ranges: OwnedRange[] = [];
  if (slot.anchor.region === "method" && slot.call) {
    const name = slot.anchor.method!;
    if (hasMethod(base, lang, slot.anchor.className, name)) throw new Error(`${slot.anchor.className || "The class"} already has a method named ${name}. Choose another spot in Place.`);
    const unit = indentationUnit(base, lang);
    const header = `private void ${name}() {`;
    const lines = body.split(/\r\n|\n|\r/);
    if (lines.at(-1) === "") lines.pop();
    const method = insertAtSlot(base, lang, slot.offset, slot.indent, ["", header, ...lines.map((line) => line ? unit + line : ""), "}"].join("\n"));
    const start = method.start + newline.length + slot.indent.length + header.length + newline.length;
    const end = method.end - slot.indent.length - 1 - newline.length;
    const call = insertAtSlot(method.contents, lang, slot.call.offset, slot.call.indent, `${name}();`);
    // the call may also add a line break and the indentation of code it splits off.
    const shift = call.start <= start ? call.contents.length - method.contents.length : 0;
    contents = call.contents;
    ranges.push({ id: "autos", start: start + shift, end: end + shift, indent: slot.indent + unit, newline },
      { id: "autos-call", start: call.start, end: call.end, indent: slot.call.indent, newline });
  } else {
    let insert = body;
    if (slot.anchor.region === "class") {
      insert = javaAutoMembers(body);
      const target = findSourceDestinations(base, "java", "autos").find((entry) => entry.kind === "class" && (!className || entry.className === className));
      if (target) validateAutosMemberNames(base, target, insert);
    }
    const inserted = insertAtSlot(base, lang, slot.offset, slot.indent, insert);
    contents = inserted.contents;
    ranges.push({ id: "autos", start: inserted.start, end: inserted.end, indent: slot.indent, newline });
  }
  const others: OwnedRange[] = staying.length ? locatePlainSource(contents, lang, staying).regions : [];
  const importsId = "autos-imports" as const;
  if (!others.some((range) => range.id === importsId)) {
    const offset = importOffset(contents, lang);
    others.push({ id: importsId, start: offset, end: offset, indent: "", newline });
  }
  const placed = trackPlainSource(contents, lang, [...others, ...ranges]);
  return patchPlainSource(contents, lang, plan.sections.filter((section) => section.id === importsId), placed.slices);
}

/** the main block's anchor among anchored slices, as Place and the bands name its spot. */
export function mainAnchor(slices: readonly PlainSlice[] | undefined): BlockAnchor | undefined {
  return slices?.find((slice) => slice.id === "autos")?.anchor;
}

/** a spot named in a sentence: "at the end of the constructor", "in buildAutos()". */
export function spotWords(anchor: BlockAnchor | undefined, lang: Lang): string | null {
  const ctor = lang === "python" ? "__init__" : "the constructor";
  if (!anchor) return null;
  if (anchor.region === "class") return anchor.before === "" ? "as fields at the end of the class" : anchor.after === "" ? "as fields at the top of the class" : "as fields in the class";
  if (anchor.region === "constructor") return anchor.before === "" ? `at the end of ${ctor}` : anchor.after === "" ? `at the start of ${ctor}` : `in ${ctor}`;
  if (anchor.region === "method") return `in ${anchor.method}()`;
  return null;
}
