// The shape of a `TempoConfig` statement in source: its chain calls, their
// arguments and any builder inside them, each by its offsets in the text.
// Read-back reads settings from this shape and a save edits the text at it.
import { sourceMask } from "../../../code/existing";
import type { Lang } from "../../../planner/types";

export function unsupported(detail: string): never {
  throw new Error(`Existing Tempo configuration cannot be imported: ${detail}`);
}

const camel = (name: string) => name.replace(/_([a-z])/g, (_, letter: string) => letter.toUpperCase());

/** A chain method's Java spelling. */
export const javaName = (name: string) => camel(name).replace(/^(with(?:Tunable)?)Pid$/, "$1PID");

/** A method call in a chain, by offsets into the scanned text. */
export interface ScannedCall { name: string; start: number; open: number; close: number; end: number }
/** A comment between a chain's calls. */
export interface ScannedComment { start: number; end: number; trailing: boolean }
export type ScannedItem = { call: ScannedCall } | { comment: ScannedComment };

/** the offset of the bracket that closes the one at `open` in masked code, or -1. */
export function closingBracket(code: string, open: number): number {
  let depth = 0;
  for (let offset = open; offset < code.length; offset++) {
    if ("([{".includes(code[offset])) depth++;
    else if (")]}".includes(code[offset]) && --depth === 0) return offset;
  }
  return -1;
}

/**
 * The calls and comments of a chain from `from` up to the first thing that
 * continues no chain, in masked `code` of `text`. `continues` says a line break
 * can't end the chain, as inside brackets; a Python chain outside them goes on
 * only through a backslash, so a line break or comment ends it. `lastEnd` is
 * where its last call ends.
 */
export function scanChain(text: string, code: string, from: number, language: Lang, continues = true): { items: ScannedItem[]; end: number; lastEnd: number } {
  const items: ScannedItem[] = [];
  let offset = from, lastEnd = from;
  for (;;) {
    if (continues) while (offset < code.length && /\s/.test(code[offset]) && /\s/.test(text[offset])) offset++;
    else while (offset < code.length && (text[offset] === " " || text[offset] === "\t")) offset++;
    if (language === "python" && code[offset] === "\\" && /^\\\r?\n/.test(text.slice(offset, offset + 3))) {
      offset += text[offset + 1] === "\r" ? 3 : 2;
      if (!continues) while (offset < code.length && (text[offset] === " " || text[offset] === "\t")) offset++;
      continue;
    }
    if (offset >= code.length) break;
    if (code[offset] === " " && text[offset] !== " ") {
      if (!continues) break;
      const line = language === "python" || text.startsWith("//", offset);
      const stop = line ? text.slice(offset).search(/\r?\n/) : text.indexOf("*/", offset) + 2 - offset;
      const end = line ? (stop < 0 ? text.length : offset + stop) : offset + stop;
      items.push({ comment: { start: offset, end, trailing: items.length > 0 && !/\n/.test(text.slice(lastEnd, offset)) } });
      offset = end;
      continue;
    }
    if (code[offset] !== ".") break;
    const name = /^\.\s*([A-Za-z_$][\w$]*)\s*\(/.exec(code.slice(offset));
    if (!name) break;
    const open = offset + name[0].length - 1;
    const close = closingBracket(code, open);
    if (close < 0) break;
    items.push({ call: { name: name[1], start: offset, open, close, end: close + 1 } });
    offset = lastEnd = close + 1;
  }
  return { items, end: offset, lastEnd };
}

/** The top-level arguments between `from` and `to`, split in masked `code` and trimmed in `text`, where a string is not blank. */
function argumentSpans(text: string, code: string, from: number, to: number): { start: number; end: number }[] {
  const spans: { start: number; end: number }[] = [];
  const push = (start: number, end: number) => {
    while (start < end && /\s/.test(text[start])) start++;
    while (end > start && /\s/.test(text[end - 1])) end--;
    if (end > start) spans.push({ start, end });
  };
  let depth = 0, start = from;
  for (let offset = from; offset < to; offset++) {
    if ("([{".includes(code[offset])) depth++;
    else if (")]}".includes(code[offset])) depth--;
    else if (code[offset] === "," && depth === 0) { push(start, offset); start = offset + 1; }
  }
  push(start, to);
  return spans;
}

/** The top-level arguments of `text`, trimmed. */
export function splitArguments(text: string, language: Lang): string[] {
  const code = sourceMask(text, language).code;
  const parts: string[] = [];
  let depth = 0, start = 0;
  for (let offset = 0; offset < code.length; offset++) {
    if ("([{".includes(code[offset])) depth++;
    else if (")]}".includes(code[offset])) depth--;
    else if (code[offset] === "," && depth === 0) { parts.push(text.slice(start, offset).trim()); start = offset + 1; }
  }
  const last = text.slice(start).trim();
  if (last) parts.push(last);
  return parts;
}

/** One `.name(args)` of a chain, in the `text` it was parsed from. `trailingEnd` is past any comment that follows it on its line. */
export interface ChainNode { name: string; start: number; end: number; open: number; close: number; trailingEnd: number; args: ExprNode[] }

/** A comment between the calls of a chain. */
export interface CommentNode { comment: true; start: number; end: number; trailing: boolean }

/** A chain's calls and comments in source order. */
export type ChainEntry = ChainNode | CommentNode;

export const isComment = (entry: ChainEntry): entry is CommentNode => "comment" in entry;

/**
 * An expression in a chain. A call or construction has a `callee` (empty for
 * a bare tuple or brace list), the arguments of its first bracket in
 * `headArgs`, and what is chained after it in `members` and, with comments,
 * `entries`. Anything else, a name, a number, a lambda, an operator
 * expression, is a leaf with no callee.
 */
export interface ExprNode {
  start: number;
  end: number;
  callee: string | null;
  calleeEnd: number;
  headOpen: number;
  headClose: number;
  headArgs: ExprNode[];
  members: ChainNode[];
  entries: ChainEntry[];
}

function parseNode(text: string, code: string, call: ScannedCall, language: Lang): ChainNode {
  return { name: javaName(call.name), start: call.start, end: call.end, open: call.open, close: call.close, trailingEnd: call.end,
    args: argumentSpans(text, code, call.open + 1, call.close).map((span) => parseExpression(text, code, span.start, span.end, language)) };
}

/** Scanned chain items as nodes, each call knowing the comments that trail it. */
function entriesOf(text: string, code: string, items: readonly ScannedItem[], language: Lang): ChainEntry[] {
  const entries: ChainEntry[] = [];
  let call: ChainNode | null = null;
  for (const item of items) {
    if ("call" in item) { call = parseNode(text, code, item.call, language); entries.push(call); continue; }
    entries.push({ comment: true, ...item.comment });
    if (item.comment.trailing && call) call.trailingEnd = item.comment.end;
    else call = null;
  }
  return entries;
}

const callsOf = (entries: readonly ChainEntry[]) => entries.filter((entry): entry is ChainNode => !isComment(entry));

/** Parses the expression between `start` and `end` of `text`, whose masked form is `code`. */
export function parseExpression(text: string, code: string, start: number, end: number, language: Lang): ExprNode {
  const leaf: ExprNode = { start, end, callee: null, calleeEnd: start, headOpen: start, headClose: start, headArgs: [], members: [], entries: [] };
  const head = /^(?:new\s+)?(?:::\s*)?[A-Za-z_$][\w$]*(?:\s*(?:\.|::)\s*[A-Za-z_$][\w$]*)*\s*(?=[({])/.exec(code.slice(start, end));
  const open = head ? start + head[0].length : code[start] === "(" || code[start] === "{" ? start : -1;
  if (open < 0) return leaf;
  const close = closingBracket(code, open);
  if (close < 0 || close >= end) return leaf;
  const { items, end: chainEnd } = scanChain(text.slice(0, end), code.slice(0, end), close + 1, language);
  if (chainEnd < end) return leaf;
  const entries = entriesOf(text, code, items, language);
  return { start, end, callee: head ? head[0].trim() : "", calleeEnd: start + (head ? head[0].trimEnd().length : 0), headOpen: open, headClose: close,
    headArgs: argumentSpans(text, code, open + 1, close).map((span) => parseExpression(text, code, span.start, span.end, language)),
    members: callsOf(entries), entries };
}

/** The chain calls of `text` from `from`, parsed. */
export function parseCalls(text: string, language: Lang, from = 0): ChainNode[] {
  const code = sourceMask(text, language).code;
  return callsOf(entriesOf(text, code, scanChain(text, code, from, language).items, language));
}

/** The chain the constructor at `head` starts: its items, whether it sits inside brackets, and where its statement ends. */
export function chainAt(source: string, code: string, head: { index: number; length: number }, language: Lang) {
  const from = head.index + head.length;
  const bracketed = language !== "python" || /\(\s*$/.test(code.slice(0, head.index));
  const { items, end: chainEnd, lastEnd } = scanChain(source, code, from, language, bracketed);
  const end = language !== "python" ? statementEnd(code, chainEnd, language)
    : bracketed ? lastEnd + /^(?:\s*\))*/.exec(code.slice(lastEnd))![0].length : lastEnd;
  return { items, from, bracketed, end };
}

/** The one config statement in `text`, parsed. Null without one. */
export function parseStatement(text: string, language: Lang): { entries: ChainEntry[]; calls: ChainNode[]; head: number; bracketed: boolean } | null {
  const code = sourceMask(text, language).code;
  const heads = [...code.matchAll(CONSTRUCTOR[language])];
  if (heads.length !== 1) return null;
  try {
    const { items, from, bracketed } = chainAt(text, code, { index: heads[0].index, length: heads[0][0].length }, language);
    const entries = entriesOf(text, code, items, language);
    return { entries, calls: callsOf(entries), head: from, bracketed };
  } catch { return null; }
}

export const CONSTRUCTOR: Record<Lang, RegExp> = {
  java: /\bnew\s+(?:com\s*\.\s*tempo\s*\.\s*config\s*\.\s*)?TempoConfig\s*\(\s*\)/g,
  python: /(?<![\w.])(?:tempo\s*\.\s*)?TempoConfig\s*\(\s*\)/g,
  cpp: /(?<![\w:])(?:::\s*)?(?:tempo\s*::\s*)?TempoConfig\s*(?:\{\s*\}|\(\s*\))/g,
};

/** Where the statement that holds the constructor at `head` starts, and that it declares or returns the config. */
export function statementStart(code: string, head: number, language: Lang): number {
  const before = code.slice(0, head);
  if (language === "python") {
    const assigned = /(?:^|\n)([\t ]*)(?:[A-Za-z_]\w*\s*(?::[^=\n]+)?=|return\b)[\s(]*$/.exec(before);
    if (!assigned) unsupported("TempoConfig must be assigned to a name or returned.");
    return assigned.index + (assigned[0].startsWith("\n") ? 1 : 0) + assigned[1].length;
  }
  if (!/(?:=|\breturn)\s*$/.test(before)) unsupported("TempoConfig must be declared or returned.");
  // a preprocessor line ends at its line, with no semicolon to find.
  const directive = language === "cpp" ? [...before.matchAll(/^[\t ]*#.*$/gm)].at(-1) : undefined;
  const stop = Math.max(before.lastIndexOf(";"), before.lastIndexOf("{"), before.lastIndexOf("}"), directive ? directive.index + directive[0].length - 1 : -1);
  const start = stop + 1 + /^\s*/.exec(before.slice(stop + 1))![0].length;
  const lineStart = before.lastIndexOf("\n", start - 1) + 1;
  return /^[\t ]*$/.test(code.slice(lineStart, start)) ? start : lineStart + /^[\t ]*/.exec(code.slice(lineStart))![0].length;
}

/** Where the statement ends: its semicolon, or in Python the end of its closing brackets. */
export function statementEnd(code: string, chainEnd: number, language: Lang): number {
  if (language === "python") {
    const closes = /^(?:\s*\))*/.exec(code.slice(chainEnd))![0];
    return chainEnd + closes.length;
  }
  const end = /^\s*;/.exec(code.slice(chainEnd));
  if (!end) unsupported("a configuration statement is incomplete.");
  return chainEnd + end[0].length;
}

/**
 * How a statement's lines sit in its file. Its text drops the indent its first
 * line starts at and normalizes line endings only where that can be undone
 * exactly: a line indented less than the declaration, a whitespace-only line or
 * mixed line endings keep the statement as it is.
 */
function statementForm(raw: string, indent: string): { newline: string | null; strip: string } {
  const breaks = raw.match(/\r\n|\r|\n/g) ?? [];
  const newline = breaks[0] ?? "\n";
  if (breaks.some((entry) => entry !== newline)) return { newline: null, strip: "" };
  const fits = raw.split(/\r\n|\r|\n/).slice(1).every((line) => line === "" || line.trim() !== "" && line.startsWith(indent));
  return { newline, strip: fits ? indent : "" };
}

/** `raw`, a statement as its file holds it, as the text Tempo edits. */
export function statementText(raw: string, indent: string): string {
  const { newline, strip } = statementForm(raw, indent);
  if (newline === null) return raw;
  return raw.split(newline).map((line, index) => index && line ? line.slice(strip.length) : line).join("\n");
}

/** Text from `statementText`, edited or not, as its file holds it. */
function placedStatement(text: string, raw: string, indent: string): string {
  const { newline, strip } = statementForm(raw, indent);
  if (newline === null) return text;
  return text.split("\n").map((line, index) => index && line ? strip + line : line).join(newline);
}

/** The one config statement `source` holds, by its offsets and the indent of its line. Null with none or several. */
export function configStatement(source: string, language: Lang): { start: number; end: number; indent: string; text: string } | null {
  const code = sourceMask(source, language).code;
  const heads = [...code.matchAll(CONSTRUCTOR[language])];
  if (heads.length !== 1) return null;
  try {
    const head = heads[0];
    // a C++ access label before the declaration belongs to the class around it.
    const at = statementStart(code, head.index, language);
    const start = at + (/^(?:(?:public|private|protected)\s*:(?!:)\s*)+/.exec(code.slice(at))?.[0].length ?? 0);
    const { end } = chainAt(source, code, { index: head.index, length: head[0].length }, language);
    const lineStart = Math.max(source.lastIndexOf("\n", start - 1), source.lastIndexOf("\r", start - 1)) + 1;
    const indent = /^[\t ]*/.exec(source.slice(lineStart, start))![0];
    return { start, end, indent, text: statementText(source.slice(start, end), indent) };
  } catch { return null; }
}

/**
 * `source` with its one config statement replaced by `statement`, every byte
 * around it left as it was. Null when `source` holds no single statement.
 */
export function withStatement(source: string, language: Lang, statement: string): string | null {
  const found = configStatement(source, language);
  if (!found) return null;
  const raw = source.slice(found.start, found.end);
  return source.slice(0, found.start) + placedStatement(statement, raw, found.indent) + source.slice(found.end);
}

const CANONICAL_HEAD: Record<Lang, string> = {
  java: "public static final TempoConfig CONFIG = ", python: "CONFIG = ", cpp: "inline const tempo::TempoConfig kConfig = ",
};

/**
 * A statement declared the way a setup file or block of Tempo's declares it,
 * for a config going where no statement of the team's is: the team's own name
 * and modifiers belong to the class it was read from.
 */
export function canonicalDeclaration(statement: string, language: Lang): string {
  const code = sourceMask(statement, language).code;
  const heads = [...code.matchAll(CONSTRUCTOR[language])];
  if (heads.length !== 1) return statement;
  const open = language === "python" && /\(\s*$/.test(code.slice(0, heads[0].index)) ? "(" : "";
  return `${CANONICAL_HEAD[language]}${open}${statement.slice(heads[0].index)}`;
}
