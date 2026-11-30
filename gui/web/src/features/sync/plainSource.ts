import {
  inspectManagedSource, regionBody, SECTION_IDS, sourceBoundaryCheck,
  type ManagedBaseline, type ManagedSection, type SectionId, type SourceLanguage,
} from "./managedSource";
import { sourceMask } from "../../code/existing";
import { defaultImportLine } from "./importPlacement";

/**
 * A tracked block: a managed section, or the one-line call to the method a
 * block of autos sits in when it is placed in a method of its own.
 */
export type BlockId = SectionId | "autos-call";
const BLOCK_IDS: ReadonlySet<string> = new Set([...SECTION_IDS, "autos-call"]);

/**
 * Where a block sits in its file: the structural region holding it and the
 * code on each side of it there, with whitespace removed. `after` is "" when
 * the block opens its region and `before` is "" when it closes it.
 */
export interface BlockAnchor {
  region: "imports" | "class" | "constructor" | "method" | "file";
  /** the class whose body, constructor or method holds the block. */
  className?: string;
  /** the method holding the block, for a block placed in a method of its own. */
  method?: string;
  after?: string;
  before?: string;
}

const ANCHOR_REGIONS: ReadonlySet<string> = new Set(["imports", "class", "constructor", "method", "file"]);

export function validAnchor(value: unknown): value is BlockAnchor {
  if (!value || typeof value !== "object" || Array.isArray(value)) return false;
  const entry = value as Record<string, unknown>;
  return typeof entry.region === "string" && ANCHOR_REGIONS.has(entry.region)
    && ["className", "method", "after", "before"].every((key) => entry[key] === undefined || typeof entry[key] === "string");
}

export interface PlainSlice {
  id: BlockId;
  text: string;
  before: string;
  after: string;
  indent: string;
  newline: string;
  /**
   * Where the block sat when it was tracked. Blocks with an anchor are found
   * again by their text alone when the code around them changed.
   */
  anchor?: BlockAnchor;
}

export interface PlainRegion {
  id: BlockId;
  start: number;
  end: number;
  body: string;
  indent: string;
  newline: string;
  startLine: number;
  endLine: number;
}

export interface PlainSourceResult {
  contents: string;
  baseline: ManagedBaseline;
  slices: PlainSlice[];
}

interface SourceLine { start: number; end: number; newline: string }
export interface OwnedRange { id: BlockId; start: number; end: number; indent: string; newline: string }
interface Replacement extends OwnedRange { text: string }

function sourceLines(source: string): SourceLine[] {
  const lines: SourceLine[] = [];
  let start = 0;
  for (const match of source.matchAll(/\r\n|\n|\r/g)) {
    const end = match.index + match[0].length;
    lines.push({ start, end, newline: match[0] });
    start = end;
  }
  if (start < source.length) lines.push({ start, end: source.length, newline: "" });
  return lines;
}

function validateIds(ids: readonly BlockId[]): void {
  if (new Set(ids).size !== ids.length || ids.some((id) => !BLOCK_IDS.has(id))) {
    throw new Error("Generated code sections must have unique supported names.");
  }
}

export function validPlainSlices(value: unknown): value is PlainSlice[] {
  if (!Array.isArray(value)) return false;
  const seen = new Set<string>();
  return value.every((slice: unknown) => {
    if (!slice || typeof slice !== "object" || Array.isArray(slice)) return false;
    const entry = slice as Record<string, unknown>;
    if (typeof entry.id !== "string" || !BLOCK_IDS.has(entry.id) || seen.has(entry.id)
      || entry.anchor !== undefined && !validAnchor(entry.anchor)
      || typeof entry.text !== "string" || typeof entry.before !== "string" || typeof entry.after !== "string"
      || typeof entry.indent !== "string" || !/^[\t ]*$/.test(entry.indent)
      || typeof entry.newline !== "string" || !/^(?:\r\n|\n|\r)$/.test(entry.newline)
      || !(entry.text.length + entry.before.length + entry.after.length)) return false;
    seen.add(entry.id);
    return true;
  });
}

function occurrences(source: string, text: string, before: number, length: number, safe: (offset: number) => boolean): number[] {
  if (!text) return [];
  const result: number[] = [];
  let found = source.indexOf(text);
  while (found >= 0) {
    const start = found + before;
    if (safe(start) && safe(start + length)) {
      result.push(start);
      if (result.length > 1) break;
    }
    found = source.indexOf(text, found + 1);
  }
  return result;
}

function identifyingContext(code: string): boolean {
  const keywords = new Set(["return", "class", "public", "private", "protected", "void", "const", "static", "final", "def", "self", "this", "pass", "true", "false", "null", "None"]);
  return (code.match(/[A-Za-z_$][\w$]*/g) ?? []).some((identifier) => !keywords.has(identifier));
}

function matches(source: string, slice: PlainSlice, safe: (offset: number) => boolean, code?: string): number[] {
  const needle = slice.before + slice.text + slice.after;
  const exact = occurrences(source, needle, slice.before.length, slice.text.length, safe);
  if (exact.length || !code || !slice.text) return exact;
  const bodies = occurrences(source, slice.text, 0, slice.text.length, safe);
  if (bodies.length !== 1) return [];
  const start = bodies[0], end = start + slice.text.length;
  const before = start >= slice.before.length && source.slice(start - slice.before.length, start) === slice.before;
  const after = source.slice(end, end + slice.after.length) === slice.after;
  const knownBefore = before && (start === slice.before.length || identifyingContext(code.slice(start - slice.before.length, start)));
  const knownAfter = after && (end + slice.after.length === source.length || identifyingContext(code.slice(end, end + slice.after.length)));
  return knownBefore || knownAfter ? bodies : [];
}

interface BlankLineSource { text: string; offsets: number[]; cuts: number[] }

function withoutBlankLines(source: string, language: SourceLanguage, safe: (offset: number) => boolean,
  completeFirstLine = true): BlankLineSource {
  let text = "", continued = false;
  const offsets: number[] = [], cuts: number[] = [];
  for (const line of sourceLines(source)) {
    const content = source.slice(line.start, line.end - line.newline.length);
    const blank = /^[\t ]*$/.test(content);
    if (blank && line.newline && (line.start > 0 || completeFirstLine) && !continued
      && safe(line.start) && safe(line.end)) {
      cuts.push(text.length);
      continue;
    }
    for (let offset = line.start; offset < line.end; offset++) {
      text += source[offset];
      offsets.push(offset);
    }
    if (!blank) continued = language !== "java" && content.trimEnd().endsWith("\\");
  }
  return { text, offsets, cuts };
}

function blankLineMatches(source: string, language: SourceLanguage, slice: PlainSlice, safe: (offset: number) => boolean,
  normalized: BlankLineSource): Array<{ start: number; end: number }> {
  if (!slice.text) return [];
  const bodyStart = slice.before.length, bodyEnd = bodyStart + slice.text.length;
  const bodySafe = sourceBoundaryCheck(slice.text, language);
  const afterSafe = sourceBoundaryCheck(slice.after, language);
  const needle = withoutBlankLines(slice.before + slice.text + slice.after, language,
    (offset) => offset < bodyStart || (offset <= bodyEnd ? bodySafe(offset - bodyStart) : afterSafe(offset - bodyEnd)), !slice.before);
  const boundary = (offset: number) => {
    const found = needle.offsets.findIndex((original) => original >= offset);
    return found < 0 ? needle.offsets.length : found;
  };
  const begin = boundary(bodyStart), finish = boundary(bodyEnd);
  if (begin === finish) return [];
  const left = (offset: number) => offset === 0 ? 0 : normalized.offsets[offset - 1] + 1;
  const right = (offset: number) => normalized.offsets[offset] ?? source.length;
  const found: Array<{ start: number; end: number }> = [];
  for (let offset = normalized.text.indexOf(needle.text); offset >= 0; offset = normalized.text.indexOf(needle.text, offset + 1)) {
    if (begin === 0 && offset !== 0 || finish === needle.text.length && offset + finish !== normalized.text.length) continue;
    const start = right(offset + begin), end = left(offset + finish);
    if (!safe(start) || !safe(end)) continue;
    // Saved context can start inside a literal; live lexical boundaries validate every skipped line.
    if (needle.cuts.some((cut) => !safe(left(offset + cut)) || !safe(right(offset + cut)))) continue;
    found.push({ start, end });
    if (found.length > 1) break;
  }
  return found;
}

function sortedRanges<T extends OwnedRange>(ranges: readonly T[]): T[] {
  const sorted = [...ranges].sort((a, b) => a.start - b.start);
  for (let index = 1; index < sorted.length; index++) {
    if (sorted[index].start < sorted[index - 1].end) throw new Error("Generated code sections overlap. Reconnect the file.");
  }
  return sorted;
}

interface Lexed { safe: (offset: number) => boolean; code: string; normalized: BlankLineSource }

function lexed(source: string, language: SourceLanguage): Lexed {
  const safe = sourceBoundaryCheck(source, language);
  return { safe, code: sourceMask(source, language).code, normalized: withoutBlankLines(source, language, safe) };
}

/** a slice found by its text and surrounding context, as a record without anchors finds it. */
function contextRange(source: string, language: SourceLanguage, slice: PlainSlice, { safe, code, normalized }: Lexed): { start: number; end: number } {
  const positions = matches(source, slice, safe, code);
  const spaced = positions.length > 1 ? [] : blankLineMatches(source, language, slice, safe, normalized);
  const differentBodies = positions.length === 1 && spaced.length === 1
    && (spaced[0].start < positions[0] || spaced[0].end > positions[0] + slice.text.length);
  if (positions.length > 1 || spaced.length > 1 || differentBodies || positions.length !== 1 && spaced.length !== 1) {
    throw new Error(`Generated code "${slice.id}" was edited, moved, or is ambiguous. Reconnect after reviewing the source.`);
  }
  return positions.length === 1 ? { start: positions[0], end: positions[0] + slice.text.length } : spaced[0];
}

function plainRegion(source: string, slice: PlainSlice, start: number, end: number, indent = slice.indent): PlainRegion {
  return {
    id: slice.id, start, end, body: source.slice(start, end), indent, newline: slice.newline,
    startLine: (source.slice(0, start).match(/\r\n|\n|\r/g)?.length ?? 0),
    endLine: (source.slice(0, Math.max(start, end - 1)).match(/\r\n|\n|\r/g)?.length ?? 0),
  };
}

/** Source and surrounding context identify owned code; blank lines outside literals and comments may vary. */
export function inspectPlainSource(source: string, language: SourceLanguage, slices: readonly PlainSlice[]): PlainRegion[] {
  return locatePlainSource(source, language, slices).regions;
}

/** A block an anchored record can no longer find in its file. */
export class LostBlockError extends Error {
  constructor(readonly id: BlockId) {
    super(`Tempo can't find its code "${id}" in the file. It was moved or edited where Tempo can't match it.`);
    this.name = "LostBlockError";
  }
}

/** the one place the slice's text occurs in the source, at safe boundaries. */
function textRange(source: string, slice: PlainSlice, safe: (offset: number) => boolean): { start: number; end: number } | null {
  // a block tracked from the start of a line is found only from the start of one, so no indentation is left behind.
  const fromLine = !slice.before || /[\r\n]$/.test(slice.before);
  const found: number[] = [];
  for (let offset = source.indexOf(slice.text); offset >= 0 && found.length < 2; offset = source.indexOf(slice.text, offset + 1)) {
    if (fromLine && offset > 0 && !/[\r\n]/.test(source[offset - 1])) continue;
    if (safe(offset) && safe(offset + slice.text.length)) found.push(offset);
  }
  return found.length === 1 ? { start: found[0], end: found[0] + slice.text.length } : null;
}

const trimmedLines = (text: string) => text.split(/\r\n|\n|\r/).map((line) => line.trim());

/** the one run of whole lines that reads as the slice's text with blank lines and indentation ignored. */
function looseRange(source: string, slice: PlainSlice, safe: (offset: number) => boolean): { start: number; end: number; indent: string } | null {
  const wanted = trimmedLines(slice.text).filter(Boolean);
  if (!wanted.length) return null;
  const lines = sourceLines(source);
  const content = lines.map((line) => source.slice(line.start, line.end - line.newline.length).trim());
  const hits: Array<{ first: number; last: number }> = [];
  for (let first = 0; first < lines.length && hits.length < 2; first++) {
    if (content[first] !== wanted[0]) continue;
    let line = first, matched = 0, last = first;
    while (line < lines.length && matched < wanted.length) {
      if (!content[line]) { line++; continue; }
      if (content[line] !== wanted[matched]) break;
      last = line++;
      matched++;
    }
    // inside a multi-line string, indentation is the string's content, so a block holding one is found only by its exact text.
    if (matched === wanted.length && safe(lines[last].end) && lines.slice(first, last + 1).every((entry) => safe(entry.start))) hits.push({ first, last });
  }
  if (hits.length !== 1) return null;
  const { first, last } = hits[0];
  const start = lines[first].start;
  const end = /(?:\r\n|\n|\r)$/.test(slice.text) ? lines[last].end : lines[last].end - lines[last].newline.length;
  return { start, end, indent: /^[\t ]*/.exec(source.slice(start))![0] };
}

/** where generated imports go when the file has none of Tempo's: its default import line. */
export function importOffset(source: string, language: SourceLanguage): number {
  const line = defaultImportLine(source, language);
  const breaks = [...source.matchAll(/\r\n|\n|\r/g)].map((match) => match.index + match[0].length);
  return line === 0 ? 0 : breaks[line - 1] ?? source.length;
}

/**
 * An imports block whose lines all still stand among the file's own lines,
 * as after the imports were sorted: those lines are the file's now, and
 * Tempo's imports block starts again, empty, at the default import line.
 */
function dissolvedImports(source: string, language: SourceLanguage, slice: PlainSlice, safe: (offset: number) => boolean): number | null {
  if (!slice.id.endsWith("imports")) return null;
  const lines = new Set(sourceLines(source).filter((line) => safe(line.start))
    .map((line) => source.slice(line.start, line.end - line.newline.length).trim()));
  return trimmedLines(slice.text).filter(Boolean).every((line) => lines.has(line)) ? importOffset(source, language) : null;
}

/**
 * Finds each tracked block in a file. A record whose blocks carry anchors
 * finds a block by, in order: its text and context; its text alone where it
 * occurs once; its lines where they occur once with blank lines and
 * indentation ignored. An empty imports block, or one whose lines now stand
 * among the file's own, starts at the default import line, and an empty
 * legacy declaration at the setup block. `moved` lists the blocks found only
 * after the code around them changed. A block found none of these ways
 * throws `LostBlockError`.
 */
export function locatePlainSource(source: string, language: SourceLanguage, slices: readonly PlainSlice[]): { regions: PlainRegion[]; moved: BlockId[] } {
  if (!validPlainSlices(slices)) throw new Error("The saved source connection is invalid. Reconnect the file.");
  const lex = lexed(source, language);
  if (!slices.some((slice) => slice.anchor)) {
    return { regions: sortedRanges(slices.map((slice) => {
      const { start, end } = contextRange(source, language, slice, lex);
      return plainRegion(source, slice, start, end);
    })), moved: [] };
  }
  const moved: BlockId[] = [];
  const regions: PlainRegion[] = [];
  const declarations: PlainSlice[] = [];
  for (const slice of slices) {
    try {
      const { start, end } = contextRange(source, language, slice, lex);
      regions.push(plainRegion(source, slice, start, end));
      continue;
    } catch { /* the code around the block changed; its text finds it. */ }
    if (!slice.text && slice.id === "config-declaration") { declarations.push(slice); continue; }
    const exact = slice.text ? textRange(source, slice, lex.safe) : null;
    const loose = exact ? null : looseRange(source, slice, lex.safe);
    const empty = exact || loose || slice.text || !slice.id.endsWith("imports") ? null : importOffset(source, language);
    const dissolved = exact || loose || empty !== null ? null : dissolvedImports(source, language, slice, lex.safe);
    if (exact) regions.push(plainRegion(source, slice, exact.start, exact.end));
    else if (loose) regions.push(plainRegion(source, slice, loose.start, loose.end, loose.indent));
    else if (empty !== null || dissolved !== null) {
      const offset = (empty ?? dissolved)!;
      regions.push(plainRegion(source, slice, offset, offset));
    } else throw new LostBlockError(slice.id);
    moved.push(slice.id);
  }
  for (const slice of declarations) {
    const setup = regions.find((region) => region.id === "config");
    if (!setup) throw new LostBlockError(slice.id);
    regions.push(plainRegion(source, slice, setup.start, setup.start));
    moved.push(slice.id);
  }
  // an empty block sharing its start with another goes first.
  return { regions: sortedRanges(regions.sort((a, b) => a.start - b.start || a.end - b.end)), moved };
}

/** the context widths tracking tries, narrowest first, until a block's text and context are unique. */
const CONTEXT_WIDTHS = [64, 128, 256, 512];

/** `saved`: the slices tracked before, whose anchors carry over to the blocks of the same name. */
function track(source: string, language: SourceLanguage, ranges: readonly OwnedRange[], saved: readonly PlainSlice[] = []): PlainSlice[] {
  const safe = sourceBoundaryCheck(source, language);
  return sortedRanges(ranges).map((range) => {
    if (!safe(range.start) || !safe(range.end)) throw new Error("Generated code would lie inside a string or comment.");
    const anchor = saved.find((slice) => slice.id === range.id)?.anchor;
    for (const width of CONTEXT_WIDTHS) {
      const slice: PlainSlice = {
        id: range.id, text: source.slice(range.start, range.end), indent: range.indent, newline: range.newline,
        before: source.slice(Math.max(0, range.start - width), range.start),
        after: source.slice(range.end, range.end + width),
        ...(anchor ? { anchor } : {}),
      };
      const positions = matches(source, slice, safe);
      if (positions.length === 1 && positions[0] === range.start) return slice;
    }
    throw new Error(`Generated code "${range.id}" cannot be identified uniquely. Choose another location.`);
  });
}

/** Tracks the given ranges of a file as its generated blocks, as they read now. */
export function trackPlainSource(source: string, language: SourceLanguage, ranges: readonly OwnedRange[]): PlainSourceResult {
  validateIds(ranges.map((range) => range.id));
  for (const range of ranges) {
    if (range.start < 0 || range.end < range.start || range.end > source.length) throw new Error("Source ownership lies outside the file.");
  }
  const slices = track(source, language, ranges);
  return { contents: source, slices, baseline: Object.fromEntries(slices.map((slice) => [slice.id, slice.text])) };
}

/**
 * Where an anchored block's edited body may stand now: the candidate ranges
 * of code that reads as that block inside its anchor's region, given the
 * other blocks as found.
 */
export interface EditFinder {
  find: (source: string, slice: PlainSlice, others: readonly PlainRegion[]) => Array<{ start: number; end: number }>;
  /** whether a range the block's saved context bounds lies in its anchor's region, as one stretch of whole statements. */
  holds: (source: string, slice: PlainSlice, range: { start: number; end: number }) => boolean;
}

/** the whole lines a range covers, when only whitespace shares its first and last lines. */
function wholeLines(source: string, start: number, end: number): { start: number; end: number; indent: string } | null {
  const lineStart = Math.max(source.lastIndexOf("\n", start - 1), source.lastIndexOf("\r", start - 1)) + 1;
  const rest = end > start && /[\r\n]/.test(source[end - 1]) ? [""] : /^[\t ]*(\r\n|\r|\n|$)/.exec(source.slice(end));
  if (!/^[\t ]*$/.test(source.slice(lineStart, start)) || !rest) return null;
  return { start: lineStart, end: end + rest[0].length, indent: /^[\t ]*/.exec(source.slice(lineStart))![0] };
}

/**
 * An edited body requires unique, unchanged context on both sides, or the
 * file's edge, and intact peer sections. For an anchored block, that range
 * must also lie in its anchor's region; otherwise, or when the context
 * changed too, the block is taken where `finder` finds exactly one candidate
 * for it, and the result is `moved`.
 */
export function adoptPlainSourceEdit(source: string, language: SourceLanguage, savedSlices: readonly PlainSlice[], id: BlockId,
  finder?: EditFinder): (PlainSourceResult & { moved?: true }) | null {
  if (!validPlainSlices(savedSlices)) throw new Error("The saved source connection is invalid. Reconnect the file.");
  try { inspectPlainSource(source, language, savedSlices); return null; }
  catch { /* Edited bodies are located through both saved boundaries. */ }
  const slice = savedSlices.find((entry) => entry.id === id);
  if (!slice?.anchor || !finder) return contextEdit(source, language, savedSlices, id)?.result ?? null;
  try {
    const edit = contextEdit(source, language, savedSlices, id);
    if (!edit || finder.holds(source, slice, edit)) return edit?.result ?? null;
  } catch { /* the code around the block changed as well; its anchor's region holds it. */ }
  const others = locatePlainSource(source, language, savedSlices.filter((entry) => entry.id !== id)).regions;
  const candidates = finder.find(source, slice, others).flatMap((range) => wholeLines(source, range.start, range.end) ?? [])
    .filter((range) => !others.some((other) => range.start < other.end && other.start < range.end));
  if (candidates.length !== 1) throw new LostBlockError(id);
  const found = candidates[0];
  const slices = track(source, language, [...others, { id, start: found.start, end: found.end, indent: found.indent, newline: slice.newline }], savedSlices);
  return { contents: source, slices, baseline: Object.fromEntries(slices.map((entry) => [entry.id, entry.text])), moved: true };
}

function contextEdit(source: string, language: SourceLanguage, savedSlices: readonly PlainSlice[], id: BlockId): { result: PlainSourceResult; start: number; end: number } | null {
  const slice = savedSlices.find((entry) => entry.id === id);
  // tracking records a context shorter than its narrowest width only where it reaches the start or end of the file.
  if (!slice || !slice.before && !slice.after) throw new Error("The edited source needs unchanged context on both sides. Reconnect after reviewing the source.");
  const safe = sourceBoundaryCheck(source, language);
  const anchors = (text: string, boundary: number): number[] => {
    const found: number[] = [];
    for (let offset = source.indexOf(text); offset >= 0; offset = source.indexOf(text, offset + 1)) {
      if (safe(offset + boundary)) found.push(offset + boundary);
      if (found.length > 1) break;
    }
    return found;
  };
  const starts = slice.before.length >= CONTEXT_WIDTHS[0] ? anchors(slice.before, slice.before.length)
    : source.startsWith(slice.before) ? [slice.before.length] : [];
  const ends = slice.after.length >= CONTEXT_WIDTHS[0] ? anchors(slice.after, 0)
    : source.endsWith(slice.after) ? [source.length - slice.after.length] : [];
  if (starts.length !== 1 || ends.length !== 1 || starts[0] > ends[0]) {
    throw new Error("The edited source was moved or its surrounding context is ambiguous. Reconnect after reviewing the source.");
  }
  const start = starts[0], end = ends[0];
  if (!source.slice(start, end).trim()) return null;
  const ranges: OwnedRange[] = inspectPlainSource(source, language, savedSlices.filter((entry) => entry.id !== id));
  ranges.push({ id, start, end, indent: slice.indent, newline: slice.newline });
  const slices = track(source, language, ranges, savedSlices);
  return { result: { contents: source, slices, baseline: Object.fromEntries(slices.map((entry) => [entry.id, entry.text])) }, start, end };
}

/**
 * The record with block `id` taken to be at `range` of the file, as when it
 * was pointed to there. Its last written text stays, with the context around
 * `range`, so the difference reads back as an edit; the other blocks are
 * tracked where they are found.
 */
export function pointPlainSource(source: string, language: SourceLanguage, slices: readonly PlainSlice[], id: BlockId,
  range: { start: number; end: number }): PlainSlice[] {
  const slice = slices.find((entry) => entry.id === id);
  if (!slice) throw new Error(`Tempo doesn't track "${id}" in this file.`);
  const others = locatePlainSource(source, language, slices.filter((entry) => entry.id !== id)).regions;
  const lines = wholeLines(source, range.start, range.end);
  if (!lines || others.some((other) => lines.start < other.end && other.start < lines.end)) {
    throw new Error("Tempo's code can't be taken from there. Choose the whole lines that hold it.");
  }
  const tracked = track(source, language, [...others, { id, start: lines.start, end: lines.end, indent: lines.indent, newline: slice.newline }], slices);
  if (source.slice(lines.start, lines.end) === slice.text) return tracked;
  const safe = sourceBoundaryCheck(source, language);
  const unique = (text: string) => {
    let count = 0;
    for (let offset = source.indexOf(text); offset >= 0 && count < 2; offset = source.indexOf(text, offset + 1)) count++;
    return count === 1;
  };
  for (const width of CONTEXT_WIDTHS) {
    const before = source.slice(Math.max(0, lines.start - width), lines.start);
    const after = source.slice(lines.end, lines.end + width);
    if ((before.length < CONTEXT_WIDTHS[0] || unique(before)) && (after.length < CONTEXT_WIDTHS[0] || unique(after))
      && safe(lines.start) && safe(lines.end) && (before || after)) {
      return tracked.map((entry) => entry.id === id ? { ...slice, before, after, indent: lines.indent } : entry);
    }
  }
  throw new Error("The code around that spot repeats elsewhere in the file. Choose another spot.");
}

function replace(source: string, replacements: readonly Replacement[]): { contents: string; ranges: OwnedRange[] } {
  let contents = "", cursor = 0;
  const ranges: OwnedRange[] = [];
  for (const replacement of sortedRanges(replacements)) {
    contents += source.slice(cursor, replacement.start);
    const start = contents.length;
    contents += replacement.text;
    ranges.push({ ...replacement, start, end: contents.length });
    cursor = replacement.end;
  }
  return { contents: contents + source.slice(cursor), ranges };
}

function legacyReplacements(source: string, language: SourceLanguage, ids: readonly SectionId[], baseline: ManagedBaseline): Replacement[] {
  validateIds(ids);
  const regions = inspectManagedSource(source, language);
  const lines = sourceLines(source);
  return ids.map((id) => {
    const region = regions.find((candidate) => candidate.id === id);
    if (!region || typeof baseline[id] !== "string" || region.body !== baseline[id]) {
      throw new Error(`Tempo section "${id}" does not match its saved source. Resolve the conflict before reconnecting.`);
    }
    const first = lines[region.startLine], last = lines[region.endLine];
    const bom = region.startLine === 0 && source.startsWith("\uFEFF") ? 1 : 0;
    return { id, start: first.start + bom, end: last.end, text: region.body, indent: region.indent, newline: first.newline || "\n" };
  });
}

export function convertManagedSource(source: string, language: SourceLanguage, ids: readonly SectionId[], baseline: ManagedBaseline): PlainSourceResult {
  const { contents, ranges } = replace(source, legacyReplacements(source, language, ids, baseline));
  const slices = track(contents, language, ranges);
  return { contents, slices, baseline: Object.fromEntries(slices.map((slice) => [slice.id, slice.text])) };
}

/** Owned bytes are blanked without changing offsets or line numbers. */
export function withoutPlainSource(source: string, language: SourceLanguage, slices: readonly PlainSlice[], ids?: readonly BlockId[]): string {
  if (ids) validateIds(ids);
  const regions = inspectPlainSource(source, language, slices).filter((region) => !ids || ids.includes(region.id));
  return replace(source, regions.map((region) => ({ ...region, text: region.body.replace(/[^\r\n]/g, " ") }))).contents;
}

/** `text` with every line that holds only spaces or tabs emptied, outside literals and comments. */
function emptyBlankLines(text: string, language: SourceLanguage): string {
  const safe = sourceBoundaryCheck(text, language);
  return sourceLines(text).map((line) => {
    const content = text.slice(line.start, line.end - line.newline.length);
    return /^[\t ]+$/.test(content) && line.newline && safe(line.start) && safe(line.end) ? line.newline : text.slice(line.start, line.end);
  }).join("");
}

export function patchPlainSource(source: string, language: SourceLanguage, sections: readonly ManagedSection[], savedSlices: readonly PlainSlice[]): PlainSourceResult {
  validateIds(sections.map((section) => section.id));
  const regions = inspectPlainSource(source, language, savedSlices);
  for (const section of sections) {
    if (!regions.some((region) => region.id === section.id)) throw new Error(`Missing generated code "${section.id}". Reconnect the destination.`);
  }
  const { contents, ranges } = replace(source, regions.map((region) => {
    const section = sections.find((entry) => entry.id === region.id);
    let text = section ? regionBody(section.text, region.indent, region.newline) : region.body;
    // a block that differs from the generated one by blank lines alone keeps the blank lines it has; those that carry
    // an indent are emptied, as Tempo writes them.
    if (text !== region.body && withoutBlankLines(text, language, sourceBoundaryCheck(text, language)).text
      === withoutBlankLines(region.body, language, sourceBoundaryCheck(region.body, language)).text) text = emptyBlankLines(region.body, language);
    return { ...region, text };
  }));
  const slices = track(contents, language, ranges, savedSlices);
  return { contents, slices, baseline: Object.fromEntries(slices.map((slice) => [slice.id, slice.text])) };
}
