// highlighting uses absolute source spans; block ranges and error locations stay line-based.
import { bracketDebt, keyLine, keyName, type KeyLine } from "./tomlKeys";

export type TokenKind = "comment" | "table" | "key" | "identifier" | "string" | "number" | "bool" | "punct" | "text";
export interface Token { readonly kind: TokenKind; readonly from: number; readonly to: number; }

function stringEnd(source: string, start: number): number {
  const quote = source[start];
  const triple = source.startsWith(quote.repeat(3), start);
  let at = start + (triple ? 3 : 1);
  while (at < source.length) {
    if (quote === '"' && source[at] === "\\") { at = Math.min(source.length, at + 2); continue; }
    if (source[at] === quote) {
      if (!triple) return at + 1;
      let end = at;
      while (source[end] === quote && end - at < 5) end++;
      if (end - at >= 3) return end;
    }
    if (!triple && (source[at] === "\n" || source[at] === "\r")) return at;
    at++;
  }
  return at;
}

// one keystroke in the pack editor lexes the document for the highlighter, the
// block map, comment normalization and comment stripping. The last few results
// are kept so those readers share one pass.
const lexCache = new Map<string, readonly Token[]>();
const LEX_CACHE_MAX = 8;

/**
 * full-document visual lexing tracks multiline strings, arrays and inline-table
 * keys. The returned array is the cache entry every caller of this source
 * shares.
 */
export function tokenizeToml(source: string): readonly Token[] {
  const hit = lexCache.get(source);
  if (hit !== undefined) return hit;
  const tokens = lexToml(source);
  if (lexCache.size >= LEX_CACHE_MAX) lexCache.delete(lexCache.keys().next().value as string);
  lexCache.set(source, tokens);
  return tokens;
}

function lexToml(source: string): Token[] {
  const out: Token[] = [];
  const push = (kind: TokenKind, from: number, to: number) => { if (to > from) out.push({ kind, from, to }); };
  const number = /[+-]?(?:inf\b|nan\b|0x[0-9A-Fa-f_]+|0o[0-7_]+|0b[01_]+|\d{4}-\d{2}-\d{2}(?:[Tt ]\d{2}:\d{2}:\d{2}(?:\.\d+)?(?:[Zz]|[+-]\d{2}:\d{2})?)?|\d{2}:\d{2}:\d{2}(?:\.\d+)?|\d[\d_]*(?:\.[\d_]+)?(?:[eE][+-]?[\d_]+)?)/y;
  const valueWord = /[A-Za-z_][A-Za-z0-9_-]*/y;
  const stack: ("[" | "{")[] = [];
  let key = true;
  let lineStart = true;
  let i = 0;
  while (i < source.length) {
    const c = source[i];
    if (c === "\n" || c === "\r") { i++; lineStart = true; if (stack.length === 0) key = true; continue; }
    if (/\s/.test(c)) { i++; continue; }
    if (c === "#" || source.startsWith("//", i)) {
      let end = i;
      while (end < source.length && source[end] !== "\n" && source[end] !== "\r") end++;
      push("comment", i, end); i = end; continue;
    }
    if (lineStart && stack.length === 0 && c === "[") {
      let at = i + (source[i + 1] === "[" ? 2 : 1);
      while (at < source.length && source[at] !== "\n" && source[at] !== "\r") {
        if (source[at] === '"' || source[at] === "'") { at = stringEnd(source, at); continue; }
        if (source[at] === "#" || source.startsWith("//", at)) break;
        if (source[at] === "]") { at++; if (source[at] === "]") at++; break; }
        at++;
      }
      push("table", i, at); i = at; lineStart = false; key = false; continue;
    }
    lineStart = false;
    if (c === "]" || c === "}") {
      push("punct", i, i + 1);
      if ((c === "]" && stack.at(-1) === "[") || (c === "}" && stack.at(-1) === "{")) stack.pop();
      key = false; i++; continue;
    }
    if (c === ",") { push("punct", i, i + 1); key = stack.at(-1) === "{"; i++; continue; }
    if (key && c !== "=") {
      const start = i;
      while (i < source.length && !"=#\r\n".includes(source[i])) {
        if (source.startsWith("//", i)) break;
        if (source[i] === '"' || source[i] === "'") i = stringEnd(source, i);
        else if ("{}[],".includes(source[i])) break;
        else i++;
      }
      const end = trimEnd(source, start, i);
      push("key", start, end);
      if (i > start) continue;
    }
    if (c === "=") { push("punct", i, i + 1); key = false; i++; continue; }
    if (c === '"' || c === "'") { const end = stringEnd(source, i); push("string", i, end); i = end; continue; }
    if (c === "[" || c === "{") { stack.push(c); key = c === "{"; push("punct", i, i + 1); i++; continue; }
    number.lastIndex = i;
    if (number.exec(source)) { push("number", i, number.lastIndex); i = number.lastIndex; continue; }
    valueWord.lastIndex = i;
    const word = valueWord.exec(source);
    if (word) {
      push(word[0] === "true" || word[0] === "false" ? "bool" : "text", i, valueWord.lastIndex);
      i = valueWord.lastIndex; continue;
    }
    push("text", i, i + 1); i++;
  }
  return out;
}

/** replace editor slash comments with standard TOML markers, preserving source offsets. */
export function normalizeTomlComments(source: string): string {
  if (!source.includes("//")) return source;
  let result = "", cursor = 0;
  for (const token of tokenizeToml(source)) {
    if (token.kind !== "comment" || !source.startsWith("//", token.from)) continue;
    result += source.slice(cursor, token.from) + "# ";
    cursor = token.from + 2;
  }
  return result + source.slice(cursor);
}

/** mask comments with spaces so parsing retains the authored line and column positions. */
export function stripTomlComments(source: string): string {
  let result = "", cursor = 0;
  for (const token of tokenizeToml(source)) {
    if (token.kind !== "comment") continue;
    result += source.slice(cursor, token.from) + " ".repeat(token.to - token.from);
    cursor = token.to;
  }
  return result + source.slice(cursor);
}

function trimEnd(s: string, from: number, to: number): number {
  let end = to;
  while (end > from && /\s/.test(s[end - 1])) end--;
  return end;
}

/** a `key = value` in a document: where it is and the table it belongs to. */
export interface TomlKeyLine extends KeyLine {
  /** 0-based line of the key. */
  line: number;
  /** 0-based last line of its value; an array may continue over the following lines. */
  endLine: number;
  /** the `[table]` or `[[table]]` the key is in; "" before any. */
  table: string;
}

/**
 * every `key = value` in `toml`, in order, with each key read as TOML reads
 * it, bare or quoted. Lines split on "\n" and comments are masked, so line
 * numbers and columns are the document's own.
 */
export function tomlKeyLines(toml: string): TomlKeyLine[] {
  const lines = stripTomlComments(toml).split("\n");
  const out: TomlKeyLine[] = [];
  let table = "";
  for (let n = 0; n < lines.length; n++) {
    const code = lines[n].trimEnd();
    const header = /^\s*\[\[?\s*([^\[\]]+?)\s*\]\]?$/.exec(code);
    if (header) { table = keyName(header[1]) ?? header[1]; continue; }
    const parts = keyLine(code);
    if (!parts) continue;
    let endLine = n;
    for (let debt = bracketDebt(parts.value); debt > 0 && endLine + 1 < lines.length;) debt += bracketDebt(lines[++endLine]);
    out.push({ ...parts, line: n, endLine, table });
    n = endLine;
  }
  return out;
}

/** one `[[obstacles]]`-style block: which lines it spans and the id it declares. */
export interface TomlBlock {
  /** array-table name, e.g. "obstacles". */
  table: string;
  /** the block's `id = "..."` value, when it has one. */
  id: string | null;
  /** the generated same-alliance copy, when `mirrorH` is present. */
  mirrorH?: string;
  mirrorHLine?: number;
  alliance?: string;
  effect?: string;
  /** 0-based inclusive line range. */
  startLine: number;
  endLine: number;
}

/**
 * array-of-table blocks in document order. Used for both directions of the
 * canvas linkage: a cursor line maps to the shape it sits in, and a shape id
 * maps back to the lines that declare it.
 */
export function tomlBlocks(toml: string): TomlBlock[] {
  const lines = toml.split("\n");
  const tokens = tokenizeToml(toml);
  const atOffset = new Map(tokens.map((token, index) => [token.from, index]));
  const blocks: TomlBlock[] = [];
  let open: TomlBlock | null = null;
  let offset = 0;
  for (let n = 0; n < lines.length; n++) {
    const line = lines[n];
    const index = atOffset.get(offset + line.search(/\S/));
    const token = index === undefined ? undefined : tokens[index];
    offset += line.length + 1;
    const header = token?.kind === "table" ? /^\s*\[\[\s*([A-Za-z_][\w.-]*)\s*\]\]/.exec(line) : null;
    const anyTable = token?.kind === "table";
    if (header) {
      if (open) { open.endLine = n - 1; blocks.push(open); }
      open = { table: header[1], id: null, startLine: n, endLine: n };
      continue;
    }
    if (anyTable && open) { open.endLine = n - 1; blocks.push(open); open = null; continue; }
    if (open) {
      open.endLine = n;
      if (token?.kind === "key" && index !== undefined) {
        const rawKey = toml.slice(token.from, token.to);
        const key = keyName(rawKey) ?? rawKey;
        const equal = tokens[index + 1], valueToken = tokens[index + 2];
        if (equal && toml.slice(equal.from, equal.to) === "=" && valueToken?.kind === "string") {
          const value = blockString(toml.slice(valueToken.from, valueToken.to));
          if (value !== undefined) {
            if (key === "id" && open.id === null) open.id = value;
            if (key === "mirrorH") { open.mirrorH = value; open.mirrorHLine = n; }
            if (key === "alliance") open.alliance = value;
            if (key === "effect") open.effect = value;
          }
        }
      }
    }
  }
  if (open) blocks.push(open);
  // trailing blank lines belong to the document, not the block.
  for (const b of blocks) {
    while (b.endLine > b.startLine && lines[b.endLine].trim() === "") b.endLine--;
  }
  return blocks;
}

function blockString(source: string): string | undefined {
  if (source.startsWith("'''") || source.startsWith('"""')) return undefined;
  if (source.startsWith("'") && source.endsWith("'")) return source.slice(1, -1);
  if (source.startsWith('"')) {
    try { return JSON.parse(source) as string; } catch { /* incomplete string while typing. */ }
  }
  return undefined;
}

/** the block containing a 0-based line, or null between blocks. */
export function blockAtLine(blocks: TomlBlock[], line: number): TomlBlock | null {
  return blocks.find((b) => line >= b.startLine && line <= b.endLine) ?? null;
}

export interface ErrorLocation {
  /** 0-based line, or null when nothing in the message could be matched. */
  line: number | null;
  /** true when the line came from the message itself rather than a key guess. */
  exact: boolean;
}

/**
 * where an error message points.
 *
 * the core reports TOML failures with a `line N` / `at line N, column M`
 * shape; when it does, that line wins. Otherwise a quoted or backticked key
 * name from the message is looked up in the document and its first use is
 * pointed at. `exact` says which of the two happened, so a guess is never
 * shown as a certainty.
 */
export function locateError(toml: string, message: string): ErrorLocation {
  const explicit = /(?:line|row)\s*[:#]?\s*(\d+)/i.exec(message);
  if (explicit) {
    const n = Number(explicit[1]) - 1;
    if (Number.isFinite(n) && n >= 0) return { line: n, exact: true };
  }
  const lines = toml.split("\n");
  for (const quoted of message.matchAll(/[`"']([A-Za-z_][\w.-]{1,63})[`"']/g)) {
    const needle = quoted[1];
    const at = lines.findIndex((l) => l.includes(needle));
    if (at >= 0) return { line: at, exact: false };
  }
  // bare identifiers the pack dialect uses as keys, e.g. `lengthM` in prose.
  const keys = tomlKeyLines(toml);
  for (const word of message.matchAll(/\b([a-z][A-Za-z]*M|[a-z]+[A-Z]\w*)\b/g)) {
    const at = keys.find((entry) => entry.key === word[1]);
    if (at) return { line: at.line, exact: false };
  }
  return { line: null, exact: false };
}
