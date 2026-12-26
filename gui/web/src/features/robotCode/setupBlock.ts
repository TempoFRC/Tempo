// A piece kept as a marked block in a class of the team's: the robot config
// between Tempo's `tempo:begin config` and `tempo:end config` comments, the
// waypoints between the `poses` ones, and each block's imports between its
// `-imports` ones. Tempo reads and writes what is between a block's markers
// and nothing else in the file, so a file can hold both blocks and the autos.
import type { Lang } from "../../planner/types";
import { sourceMask } from "../../code/existing";
import { defaultImportLine } from "../sync/importPlacement";
import { initializeManagedSource, inspectManagedSource, patchManagedSource, type ManagedRegion } from "../sync/managedSource";
import { indentationUnit, withoutDirectives } from "../sync/sourceDestinations";
import { adaptBlockSections, importsFor, usesName } from "../sync/sourceImports";
import { importedNames, importStatements, importsStillNeeded, missingImports, usedBy } from "./setupEdit";

/** The pieces written between markers: the robot config and the waypoints. */
export type MarkedBlock = "config" | "poses";

/** A marked block in a file and its imports block, when the file has them. */
export function blockRegions(source: string, lang: Lang, id: MarkedBlock): { block?: ManagedRegion; imports?: ManagedRegion } {
  let regions: ManagedRegion[];
  try { regions = inspectManagedSource(source, lang); } catch { return {}; }
  return { block: regions.find((region) => region.id === id), imports: regions.find((region) => region.id === `${id}-imports`) };
}

/** The config block in a file and its imports block, when the file has them. */
export function configRegions(source: string, lang: Lang): { config?: ManagedRegion; imports?: ManagedRegion } {
  const { block, imports } = blockRegions(source, lang, "config");
  return { config: block, imports };
}

/** A block's text without the indent its lines carry in the file. */
export function blockText(region: ManagedRegion): string {
  return region.body.split(/\r\n|\n|\r/).map((line) => line.startsWith(region.indent) ? line.slice(region.indent.length) : line).join("\n").replace(/\n$/, "");
}

/** `text` with `\n` line breaks, masked; a C++ macro's lines read as blank, since no block can go in the code it holds. */
function maskedCode(text: string, lang: Lang): string {
  const code = sourceMask(text, lang).code;
  return lang === "cpp" ? withoutDirectives(code) : code;
}

/**
 * A class or struct declaration up to its opening brace. `enum class`
 * declares no class, and `class T` in a template's parameters names none. An
 * all-caps word before the name is a C++ export macro (`class TEAM_API Name`).
 */
const CLASS = /(?<!\benum\s+)(?<![<,]\s*)\b(?:class|struct)\s+(?:[A-Z_][A-Z0-9_]*\s+)*(?!(?:final|extends|implements|permits)\b)([A-Za-z_$][\w$]*)[^;{]*\{/g;

/** The class a config block goes into: the one named `className`, or the file's first. */
function holderClass(code: string, className?: string): RegExpMatchArray | undefined {
  const declared = [...code.matchAll(CLASS)];
  return declared.find((match) => match[1] === className) ?? declared[0];
}

/** The class that holds a file's config block, as the file declares it. */
export interface ConfigHolder {
  /** the Java package, or the C++ namespaces around the class, outermost first. */
  scope: string[];
  /** the class, after the classes it is nested in. */
  classes: string[];
}

/**
 * The class a config block goes into in `source`, with the package or
 * namespaces and the outer classes its file declares around it. Null for
 * Python, whose block is a constant of the module, and for a file that
 * declares no class.
 */
export function configHolder(source: string, lang: Lang, className?: string): ConfigHolder | null {
  return blockHolder(source, lang, "config", className);
}

/**
 * The class that holds the marked block `id` in `source`: the class its
 * markers sit in, or before the block is written, the class named
 * `className`, else the file's first.
 */
export function blockHolder(source: string, lang: Lang, id: MarkedBlock, className?: string): ConfigHolder | null {
  if (lang === "python") return null;
  const text = source.replace(/\r\n?/g, "\n");
  const code = maskedCode(text, lang);
  const region = blockRegions(text, lang, id).block;
  const at = region ? text.split("\n").slice(0, region.startLine).join("\n").length : undefined;
  const found = at === undefined ? holderClass(code, className) : undefined;
  if (at === undefined && !found) return null;
  // every brace open at the block or the class, with the namespace or class it opens.
  const open: ({ kind: "scope" | "class"; name: string } | null)[] = [];
  const tokens = new RegExp(`\\bnamespace\\s+([A-Za-z_][\\w:]*)\\s*\\{|${CLASS.source}|[{}]`, "g");
  for (const token of code.slice(0, at ?? found!.index).matchAll(tokens)) {
    if (token[0] === "}") open.pop();
    else open.push(token[1] && lang === "cpp" ? { kind: "scope", name: token[1] } : token[2] ? { kind: "class", name: token[2] } : null);
  }
  const names = (kind: "scope" | "class") => open.flatMap((entry) => entry?.kind === kind ? [entry.name] : []);
  const declaredPackage = lang === "java" ? /(?:^|\n)\s*package\s+([\w$]+(?:\s*\.\s*[\w$]+)*)\s*;/.exec(code)?.[1].replace(/\s+/g, "") : undefined;
  const scope = lang === "java" ? declaredPackage?.split(".") ?? [] : names("scope").flatMap((name) => name.split("::")).filter(Boolean);
  const classes = [...names("class"), ...(found ? [found[1]] : [])];
  return classes.length ? { scope, classes } : null;
}

/**
 * Where a class member goes in a file that has no block yet: the line of the
 * closing brace of the class named `className`, or of the file's first class,
 * and a member's indent there. Python has no such line: its block is a
 * constant of the module and goes at the end of the file.
 */
function memberSpot(source: string, lang: Lang, className?: string): { line: number; indent: string } {
  const lines = source.split(/\r\n|\n|\r/);
  if (lang === "python") return { line: source.endsWith("\n") ? lines.length - 1 : lines.length, indent: "" };
  const code = maskedCode(source.replace(/\r\n?/g, "\n"), lang);
  const found = holderClass(code, className);
  if (!found || found.index === undefined) throw new Error("This file declares no class to hold the block. Choose the file that declares the class.");
  let depth = 0, close = -1;
  for (let offset = found.index + found[0].length - 1; offset < code.length; offset++) {
    if (code[offset] === "{") depth++;
    else if (code[offset] === "}" && --depth === 0) { close = offset; break; }
  }
  if (close < 0) throw new Error(`The class ${found[1]} is not closed.`);
  const line = code.slice(0, close).split("\n").length - 1;
  const before = code.split("\n")[line].slice(0, close - code.lastIndexOf("\n", close - 1) - 1);
  if (before.trim()) throw new Error(`Put the closing brace of ${found[1]} on a line of its own, then write again.`);
  return { line, indent: before + indentationUnit(source, lang) };
}

/** A spot between the members of a class (Python: between the statements of a module) where a marked block can go. */
export interface MemberSlot {
  /** the line the block's first marker takes, counted from 0. */
  line: number;
  indent: string;
  /** the spot named by the code around it. */
  label: string;
  /** the class the spot is in; absent for a Python module. */
  className?: string;
  /** how many classes the spot is nested in, for the outline. */
  depth: number;
}

const summary = (code: string) => {
  const line = code.split("\n").map((entry) => entry.trim()).find(Boolean) ?? "";
  const short = line.replace(/\s*[;{:]\s*$/, "").replace(/\s+/g, " ");
  return short.length > 40 ? `${short.slice(0, 39).trimEnd()}…` : short;
};

/**
 * The lines module-level statements of masked Python `lines` start on. A
 * decorator starts the statement of the definition it decorates, and the
 * decorators after it and the definition belong to that statement.
 */
function moduleStatements(lines: readonly string[]): number[] {
  const starts: number[] = [];
  let depth = 0, decorated = false;
  lines.forEach((line, index) => {
    if (depth === 0 && line.trim() && !/^[\t ]/.test(line) && !/^(?:else|elif|except|finally)\b/.test(line)) {
      if (!decorated) starts.push(index);
      decorated = /^@/.test(line);
    }
    for (const ch of line) { if ("([{".includes(ch)) depth++; else if (")]}".includes(ch)) depth = Math.max(0, depth - 1); }
  });
  return starts;
}

/** The first and last line of each string literal of Python `text`, in order. */
function stringLines(text: string): [number, number][] {
  const starts = [0, ...[...text.matchAll(/\n/g)].map((match) => match.index + 1)];
  const lineOf = (offset: number) => {
    let low = 0, high = starts.length - 1;
    while (low < high) { const middle = (low + high + 1) >> 1; if (starts[middle] <= offset) low = middle; else high = middle - 1; }
    return low;
  };
  return sourceMask(text, "python").literals.map(([from, to]) => [lineOf(from), lineOf(to - 1)]);
}

/**
 * The line a module statement that starts on line `start` of masked Python
 * `lines` ends on, before line `next`: its last line of code, or the last
 * line of a string it opens there (`strings`), which reads as blank once masked.
 */
function statementEnd(lines: readonly string[], strings: readonly [number, number][], start: number, next: number): number {
  let last = next - 1;
  while (last > start && !lines[last].trim()) last--;
  for (const [first, end] of strings) {
    if (first > last) break;
    if (first >= start) last = Math.max(last, end);
  }
  return last;
}

/** The members of the class whose body opens at `open` of masked `code`, and the offset of its closing brace, or -1 when it is not closed. */
function classBody(code: string, open: number): { close: number; members: { start: number; end: number }[] } {
  let depth = 0, start = -1;
  const members: { start: number; end: number }[] = [];
  for (let offset = open; offset < code.length; offset++) {
    const ch = code[offset];
    if (ch === "{") depth++;
    else if (ch === "}") {
      if (--depth === 0) return { close: offset, members };
      // a method or nested class body ends its member, unless an initializer or call chain goes on to a semicolon.
      if (depth === 1 && start >= 0 && !/^\s*[;,=).]/.test(code.slice(offset + 1))) { members.push({ start, end: offset + 1 }); start = -1; }
    } else if (depth === 1 && ch === ";") { if (start >= 0) members.push({ start, end: offset + 1 }); start = -1; }
    else if (depth === 1 && start < 0 && ch.trim()) start = offset;
  }
  return { close: -1, members };
}

/**
 * The spots a marked block can take in `source`. Java: the top of each class,
 * after each of its members and its end. C++: the end of each class, since
 * the block opens a `public:` section that members after it would fall under.
 * Python: after each statement of the module from its last leading import on.
 * A spot is a line of its own; code that shares a line with a member's end
 * or a closing brace gets none.
 */
export function memberSlots(source: string, lang: Lang): MemberSlot[] {
  const text = source.replace(/\r\n?/g, "\n");
  const code = maskedCode(text, lang);
  const lineOf = (offset: number) => code.slice(0, offset).split("\n").length - 1;
  const lines = code.split("\n");
  const unit = indentationUnit(source, lang);
  if (lang === "python") {
    const starts = moduleStatements(lines), strings = stringLines(text);
    const firstCode = starts.findIndex((line) => !/^(?:import|from)\b/.test(lines[line]));
    const from = Math.max(0, (firstCode < 0 ? starts.length : firstCode) - 1);
    return outsideBlocks(starts.slice(from).map((start, index, shown): MemberSlot => {
      const last = statementEnd(lines, strings, start, shown[index + 1] ?? lines.length);
      const end = index === shown.length - 1;
      return { line: last + 1, indent: "", depth: 0, label: end ? "End of the file" : `After ${summary(text.split("\n").slice(start, last + 1).join("\n"))}` };
    }), source, lang);
  }
  const slots: MemberSlot[] = [];
  const classes = [...code.matchAll(CLASS)].map((match) => ({ name: match[1], open: match.index + match[0].length - 1 }));
  for (const entry of classes) {
    const { close, members } = classBody(code, entry.open);
    if (close < 0) continue;
    const nesting = classes.filter((other) => other.open < entry.open && balancedClose(code, other.open) > close).length;
    const closeLine = lineOf(close);
    const indent = /^[\t ]*/.exec(lines[closeLine])![0] + unit;
    const alone = (line: number, offset: number) => !lines[line].slice(offset).trim();
    const column = (offset: number) => offset - (code.lastIndexOf("\n", offset - 1) + 1);
    if (lang === "java") {
      const openLine = lineOf(entry.open);
      if (alone(openLine, column(entry.open) + 1) && openLine + 1 <= closeLine) {
        slots.push({ line: openLine + 1, indent, depth: nesting, className: entry.name, label: `Top of ${entry.name}` });
      }
      for (const member of members.slice(0, -1)) {
        const line = lineOf(member.end - 1);
        if (alone(line, column(member.end))) {
          slots.push({ line: line + 1, indent, depth: nesting, className: entry.name, label: `In ${entry.name}, after ${summary(text.slice(member.start, member.end))}` });
        }
      }
    }
    if (!lines[closeLine].slice(0, column(close)).trim()) {
      slots.push({ line: closeLine, indent, depth: nesting, className: entry.name, label: `End of ${entry.name}` });
    }
  }
  return outsideBlocks(slots, source, lang);
}

/** Code a file holds outside Tempo's markers that declares what a marked block declares. */
export interface ExistingMembers {
  /** what the code declares, as a dialog lists it: the config constant, or the waypoint constants. */
  names: string[];
  /**
   * The whole lines that hold the declarations and nothing else, first and
   * last counted from 0, when they are one member or one run of members
   * Tempo can put its markers around. Absent for declarations spread over a
   * file or sharing a line with other code.
   */
  lines?: { first: number; last: number };
}

const escaped = (text: string) => text.replace(/[.*+?^${}()|[\]\\]/g, "\\$&");

/**
 * What `source` declares outside Tempo's markers that the marked block `id`
 * would declare again: for the config, a `CONFIG` member of a class (C++
 * `kConfig`, as a member or defined outside its class; Python a module's
 * `CONFIG`); for the waypoints, members named as `constants`, the names
 * Tempo declares. Null when the file declares none.
 */
export function existingMembers(source: string, lang: Lang, id: MarkedBlock, constants: readonly string[] = []): ExistingMembers | null {
  const text = source.replace(/\r\n?/g, "\n");
  const code = maskedCode(text, lang);
  const lines = code.split("\n");
  const lineOf = (offset: number) => code.slice(0, offset).split("\n").length - 1;
  let marked: ManagedRegion[] = [];
  try { marked = inspectManagedSource(source, lang); } catch { /* a file whose markers don't pair up has no blocks of Tempo's. */ }
  const tempos = (first: number, last: number) => marked.some((region) => first > region.startLine && last < region.endLine);
  const member = lang === "cpp" ? "kConfig" : "CONFIG";
  const wanted = id === "config" ? [member] : constants;
  if (!wanted.length) return null;
  const names = wanted.map(escaped).join("|");
  /** each declaration found: its name, its first and last line, the group it is in and its place there. */
  const found: { name: string; first: number; last: number; group: number; index: number; whole: boolean }[] = [];
  if (lang === "python") {
    const declares = new RegExp(`^(${names})\\s*(?::[^=\\n]*)?=(?!=)`);
    const starts = moduleStatements(lines), strings = stringLines(text);
    starts.forEach((start, index) => {
      const last = statementEnd(lines, strings, start, starts[index + 1] ?? lines.length);
      const match = declares.exec(lines.slice(start, last + 1).join("\n"));
      if (match && !tempos(start, last)) found.push({ name: match[1], first: start, last, group: 0, index, whole: true });
    });
  } else {
    // a field's head ends at its initializer or its semicolon.
    const declares = new RegExp(`\\b(${names})\\s*$`);
    [...code.matchAll(CLASS)].forEach((entry, group) => {
      const { close, members } = classBody(code, entry.index + entry[0].length - 1);
      if (close < 0) return;
      members.forEach((member, index) => {
        // a C++ access label opens the member that follows it.
        const label = lang === "cpp" ? /^(?:\s*(?:public|private|protected)\s*:(?!:))+\s*/.exec(code.slice(member.start, member.end))?.[0].length ?? 0 : 0;
        const start = member.start + label;
        const head = /^[^={;]*/.exec(code.slice(start, member.end))![0];
        const match = declares.exec(head);
        if (!match) return;
        const first = lineOf(start), last = lineOf(member.end - 1);
        if (tempos(first, last)) return;
        const column = (offset: number) => offset - (code.lastIndexOf("\n", offset - 1) + 1);
        const whole = !lines[first].slice(0, column(start)).trim() && !lines[last].slice(column(member.end)).trim();
        found.push({ name: match[1], first, last, group, index, whole });
      });
    });
    if (lang === "cpp" && id === "config") {
      // a C++ `kConfig` defined outside its class (`Type Constants::kConfig = ...`) is no member Tempo can put its markers around.
      for (const match of code.matchAll(/\b[A-Za-z_]\w*\s*::\s*kConfig\s*(?:=|\{)/g)) {
        const first = lineOf(match.index), last = lineOf(match.index + match[0].length - 1);
        if (!tempos(first, last)) found.push({ name: member, first, last, group: -1, index: 0, whole: false });
      }
    }
  }
  if (!found.length) return null;
  const result: ExistingMembers = { names: [...new Set(found.map((entry) => entry.name))] };
  const run = found.every((entry, at) => entry.whole && entry.group === found[0].group && entry.index === found[0].index + at);
  // one name declared twice is not one block of Tempo's, which declares each once.
  if (run && new Set(found.map((entry) => entry.name)).size === found.length) result.lines = { first: found[0].first, last: found.at(-1)!.last };
  return result;
}

/**
 * The file with the lines `first`..`last` between the markers of the block
 * `id`, at the indent of the first of them. The lines themselves stay as
 * they are.
 */
export function wrapMembers(source: string, lang: Lang, id: MarkedBlock, { first, last }: { first: number; last: number }): string {
  const lines = source.split(/(?<=\n)/);
  const newline = /\r\n$/.test(lines[first]) ? "\r\n" : "\n";
  if (!/\n$/.test(lines[last])) lines[last] += newline;
  const indent = /^[\t ]*/.exec(lines[first])![0];
  const mark = lang === "python" ? "#" : "//";
  lines.splice(last + 1, 0, `${indent}${mark} tempo:end ${id}${newline}`);
  lines.splice(first, 0, `${indent}${mark} tempo:begin ${id}${newline}`);
  return lines.join("");
}

/**
 * Slots in line order, one per line, none of them inside a marked block: a
 * spot after the last member of another block of Tempo's is the line after
 * that block's end marker.
 */
function outsideBlocks(slots: MemberSlot[], source: string, lang: Lang): MemberSlot[] {
  let marked: ManagedRegion[] = [];
  try { marked = inspectManagedSource(source, lang); } catch { /* a file whose markers don't pair up has no blocks to keep out of. */ }
  const moved = slots.map((slot) => {
    const region = marked.find((entry) => slot.line > entry.startLine && slot.line <= entry.endLine);
    return region ? { ...slot, line: region.endLine + 1 } : slot;
  });
  const seen = new Set<number>();
  return moved.sort((a, b) => a.line - b.line).filter((slot) => !seen.has(slot.line) && !!seen.add(slot.line));
}

/** the offset of the brace that closes the one at `open`, or the end of the code. */
function balancedClose(code: string, open: number): number {
  let depth = 0;
  for (let offset = open; offset < code.length; offset++) {
    if (code[offset] === "{") depth++;
    else if (code[offset] === "}" && --depth === 0) return offset;
  }
  return code.length;
}

/**
 * The file with the marked block `id` holding `body` and its imports block
 * holding the imports the file lacks. A file with no block yet gets one at
 * `slot`, or without one as the last member of its class (Python: at the end
 * of the module). A generated name the file's own code gives another meaning
 * is written so the body still means Tempo's (`adaptBlockSections`). The
 * file's own code is what no piece of Tempo's wrote: every marked block is
 * left out of it, and so is each text in `tempos`, the blocks of another
 * piece that carry no markers. Each block then brings the imports it needs
 * itself, whichever other blocks share its file. `kept` are lines of the
 * team's that stay in the imports block as they are. `verbatim` writes both
 * texts exactly as given, for a block moved within its file, and an imports
 * block only where the file had one. `teamImports` marks `body` as the team's
 * own statement: it keeps its names, and where the file gives one of them
 * another meaning the imports block stays as this text holds it.
 */
export function withBlock(source: string, lang: Lang, id: MarkedBlock, imports: string, body: string, className?: string, slot?: MemberSlot,
  tempos: readonly string[] = [], kept: readonly string[] = [], { verbatim, teamImports }: { verbatim?: { imports: boolean }; teamImports?: string } = {}): string {
  const importsId = `${id}-imports` as const;
  const regions = blockRegions(source, lang, id);
  let marked: ManagedRegion[] = [];
  try { marked = inspectManagedSource(source, lang); } catch { /* a file whose markers don't pair up is read as the team's code throughout. */ }
  const stray = strayImportLines(source, lang, importsId);
  let outside = source.split(/(?<=\n)/).map((line, index) => !stray.has(index)
    && marked.some((region) => index >= region.startLine && index <= region.endLine) ? "\n" : line).join("");
  for (const text of tempos) {
    const at = text ? outside.indexOf(text) : -1;
    if (at >= 0) outside = outside.slice(0, at) + text.replace(/[^\n]/g, "") + outside.slice(at + text.length);
  }
  // what Tempo's imports blocks and its autos' imports give a name now is what the file's own code means by it.
  const held = [...marked.filter((region) => region.id.endsWith("-imports")).map((region) => region.body), ...tempos].join("\n");
  const sectionsRead = verbatim ? [{ text: imports }, { text: body }] : adaptBlockSections(outside, lang, [{ id: importsId, text: imports }, { id, text: body }], held);
  const renamed = teamImports !== undefined && sectionsRead[1].text !== body;
  const adapted = renamed ? teamImports : sectionsRead[0].text;
  // an import line of this block's that the file's own code names stays, unless that code imports the name itself
  // or the block's new imports bring in every name it does. A C++ include brings in what its file is named for.
  const names = (line: string) => lang === "cpp" ? importedNames(line, lang).slice(-1) : importedNames(line, lang);
  const fresh = new Set(importStatements(adapted, lang).flatMap((entry) => names(entry.text)));
  // an import serves a name that code uses as itself, as a type, a call or a default value, wherever the code also declares
  // the name: whether a generated reference needs another spelling is the adaptation's question, not this one.
  const relies = (name: string) => !fresh.has(name) && usesName(outside, lang, name);
  // a Python statement keeps only the names that code relies on.
  const own = (line: string) => {
    const from = lang === "python" ? /^from[\t ]+([\w.]+)[\t ]+import[\t ]+\(?([^)]*?)\)?\s*$/.exec(line.trim()) : null;
    if (!from) return lang === "java" && !names(line).some((name) => usesName(outside, lang, name)) ? "" : line;
    const kept = from[2].replace(/#[^\n]*/g, "").split(",").map((entry) => entry.trim()).filter((entry) => entry && relies(entry.split(/\s+as\s+/).at(-1)!));
    return kept.length ? `from ${from[1]} import ${kept.join(", ")}` : "";
  };
  const relied = regions.imports && !verbatim
    ? missingImports(outside, lang, importsFor(outside, blockText(regions.imports), lang, false, true).join("\n"))
      .filter((line) => !names(line).every((name) => fresh.has(name))).map(own).filter(Boolean)
    : [];
  const wanted = [adapted, ...[...kept, ...relied].filter((line, index, lines) => !adapted.split("\n").includes(line) && lines.indexOf(line) === index)]
    .filter(Boolean).join("\n");
  // the same lines in the team's order stay in it.
  const present = regions.imports ? blockText(regions.imports) : null;
  const inOrder = (text: string) => text.split("\n").filter((line) => line.trim()).sort().join("\n");
  const needed = present !== null && inOrder(present) === inOrder(wanted) ? present : wanted;
  if (!renamed) body = sectionsRead[1].text;
  if (regions.block) {
    const sections = [...(regions.imports ? [{ id: importsId, text: needed }] : []), { id, text: body }];
    return patchManagedSource(source, lang, sections, Object.fromEntries(sections.map((section) =>
      [section.id, (section.id === id ? regions.block! : regions.imports!).body]))).contents;
  }
  let spaced = source, spot: { line: number; indent: string };
  const newline = source.match(/\r\n|\n/)?.[0] ?? "\n";
  if (slot) {
    spot = { line: slot.line, indent: slot.indent };
    if (lang === "python") {
      // a Python block sits two blank lines from the code on each side of it, in the file's line breaks.
      const lines = source.split(/(?<=\n)/);
      if (lines.length && !lines.at(-1)!.endsWith("\n")) lines[lines.length - 1] += newline;
      const head = lines.slice(0, slot.line).join("").trim() ? `${lines.slice(0, slot.line).join("").replace(/(?:\r?\n)*$/, newline)}${newline}${newline}` : "";
      const rest = lines.slice(slot.line).join("").replace(/^(?:\r?\n)+/, "");
      spaced = `${head}${rest ? `${newline}${newline}${rest}` : ""}`;
      spot.line = head ? head.split(/(?<=\n)/).length : 0;
    }
  } else {
    // a Python block sits two blank lines below the code before it.
    spaced = lang === "python" && source.trim() ? source.replace(/(?:\r?\n)*$/, newline.repeat(3)) : source;
    spot = memberSpot(spaced, lang, className);
  }
  // an imports block the file already has for this piece stays where it is.
  const sections = [...(regions.imports || verbatim && !verbatim.imports ? [] : [{ id: importsId, text: needed, line: defaultImportLine(spaced, lang), indent: "" }]),
    { id, text: body, line: spot.line, indent: spot.indent }];
  const placed = initializeManagedSource(spaced, lang, sections).contents;
  return regions.imports ? patchManagedSource(placed, lang, [{ id: importsId, text: needed }], { [importsId]: regions.imports.body }).contents : placed;
}

/**
 * The lines of `source` inside the imports blocks of Tempo's marked blocks,
 * but `except`, that import no name their block's code uses: imports of the
 * team's that a formatter sorting the file's imports moved between Tempo's
 * markers. A wildcard is taken as Tempo's.
 */
export function strayImportLines(source: string, lang: Lang, except?: string): Set<number> {
  let regions: ManagedRegion[];
  try { regions = inspectManagedSource(source, lang); } catch { return new Set(); }
  const lines = source.split(/(?<=\n)/);
  const stray = new Set<number>();
  for (const imports of regions.filter((region) => region.id.endsWith("-imports") && region.id !== except)) {
    const block = regions.find((region) => `${region.id}-imports` === imports.id);
    const code = block ? blockText(block) : "";
    for (let index = imports.startLine + 1; index < imports.endLine; index++) {
      const statement = importStatements(lines[index], lang)[0];
      if (statement && !importedNames(statement.text, lang).includes("*") && !usedBy(statement.text, code, lang)) stray.add(index);
    }
  }
  return stray;
}

/** The file with the config block holding `body`, as `withBlock` writes it. */
export function withConfigBlock(source: string, lang: Lang, imports: string, body: string, className?: string): string {
  return withBlock(source, lang, "config", imports, body, className);
}

/** A file's lines without the marked block `id` and its imports block, and the line the block's first marker came out of. */
function lifted(source: string, lang: Lang, id: MarkedBlock): { lines: string[]; seam: number } | null {
  const { block, imports } = blockRegions(source, lang, id);
  if (!block) return null;
  const lines = source.split(/(?<=\n)/);
  for (const region of [block, imports].filter((entry): entry is ManagedRegion => !!entry).sort((a, b) => b.startLine - a.startLine)) {
    lines.splice(region.startLine, region.endLine - region.startLine + 1);
  }
  let seam = block.startLine - (imports && imports.startLine < block.startLine ? imports.endLine - imports.startLine + 1 : 0);
  if (lang === "python") {
    // the blank lines that set a Python block off from the code on each side go with it: two stay between code, none at the end of the file.
    let first = seam, last = seam;
    while (first > 0 && !lines[first - 1].trim()) first--;
    while (last < lines.length && !lines[last].trim()) last++;
    const keep = first === 0 || last === lines.length ? 0 : Math.min(2, last - first);
    lines.splice(first, last - first, ...Array<string>(keep).fill(source.match(/\r\n|\n/)?.[0] ?? "\n"));
    seam = first;
  }
  return { lines, seam };
}

/** The file without the marked block `id`, its imports block and their marker lines. */
export function withoutBlock(source: string, lang: Lang, id: MarkedBlock): string {
  const without = lifted(source, lang, id);
  if (without) return without.lines.join("");
  // a file with the imports block alone loses that.
  const { imports } = blockRegions(source, lang, id);
  if (!imports) return source;
  const lines = source.split(/(?<=\n)/);
  lines.splice(imports.startLine, imports.endLine - imports.startLine + 1);
  return lines.join("");
}

/** Where the marked block of a file can go, as Place lists it. */
export interface BlockSpots {
  /** the file without the block and its imports block, which the spots are lines of. */
  stripped: string;
  slots: MemberSlot[];
  /** the spot the block is in now among `slots`, or -1 when it sits where no spot is listed. */
  own: number;
  /** the line of `stripped` the block's first marker came out of, counted from 0. */
  line: number;
}

/**
 * The spots the marked block `id` of `source` can move to: the member slots
 * of the file with the block taken out, and the one the block is in now,
 * which is the spot in the run of blank lines the block came out of. Null
 * for a file without the block.
 */
export function blockSpots(source: string, lang: Lang, id: MarkedBlock): BlockSpots | null {
  const without = lifted(source, lang, id);
  if (!without) return null;
  const { lines, seam } = without;
  const stripped = lines.join("");
  const slots = memberSlots(stripped, lang);
  let first = seam, last = seam;
  while (first > 0 && !lines[first - 1].trim()) first--;
  while (last < lines.length && !lines[last].trim()) last++;
  const near = slots.map((slot, index) => ({ slot, index })).filter(({ slot }) => slot.line >= first && slot.line <= last);
  const own = near.find(({ slot }) => slot.line === seam) ?? near.filter(({ slot }) => slot.line < seam).at(-1) ?? near[0];
  return { stripped, slots, own: own?.index ?? -1, line: seam };
}

/**
 * The file without the config block, its imports block and their marker
 * lines. Import lines that block held for the team's code stay where the
 * block was: any that isn't in `tempoImports`, what Tempo last wrote there,
 * and any of Tempo's that the code left in the file names.
 */
export function withoutConfigBlock(source: string, lang: Lang, tempoImports = ""): string {
  const { imports } = blockRegions(source, lang, "config");
  const stripped = withoutBlock(source, lang, "config");
  if (!imports) return stripped;
  const kept = importsStillNeeded(blockText(imports), tempoImports, stripped, lang);
  if (!kept.length) return stripped;
  const newline = source.match(/\r\n|\n|\r/)?.[0] ?? "\n";
  const lines = source.split(/(?<=\n)/);
  lines.splice(imports.startLine, imports.endLine - imports.startLine + 1, ...kept.map((line) => `${line.replace(/\n/g, newline)}${newline}`));
  return withoutBlock(lines.join(""), lang, "config");
}
