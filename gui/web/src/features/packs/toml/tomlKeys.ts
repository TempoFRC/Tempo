// reading keys in TOML text as TOML reads them: bare, or quoted as a basic or
// literal string. The pack reader, the conversion for the core and every
// reader or rewriter of pack text find a key through these.

export interface Cur { s: string; i: number }

/**
 * a key as TOML reads it: a bare key, or one quoted as a basic or literal
 * string (`"id" = ...`, `'id' = ...`). Null for anything else, such as a
 * dotted key.
 */
export function keyName(text: string): string | null {
  if (/^[A-Za-z0-9_-]+$/.test(text)) return text;
  if (text.length >= 2 && text.endsWith(text[0]) && (text[0] === '"' || text[0] === "'")) {
    try {
      const cur = { s: text, i: 0 };
      const key = text[0] === '"' ? readString(cur, refuse) : readLiteralString(cur, refuse);
      return cur.i === text.length ? key : null;
    } catch { return null; }
  }
  return null;
}

const refuse = (why: string): never => { throw new Error(why); };

/**
 * walks `text` outside its strings, basic (`"..."`, with escapes) and literal
 * (`'...'`, without), and calls `visit` with each character there and its
 * index; a true return stops the walk.
 */
function outsideStrings(text: string, visit: (ch: string, i: number) => boolean | void): void {
  let quote: string | null = null;
  for (let i = 0; i < text.length; i++) {
    const ch = text[i];
    if (quote) {
      if (quote === '"' && ch === "\\") i++;
      else if (ch === quote) quote = null;
    } else if (ch === '"' || ch === "'") quote = ch;
    else if (visit(ch, i)) return;
  }
}

/** index of the first `=` outside a quoted string, or -1. */
export function findAssignEquals(line: string): number {
  let at = -1;
  outsideStrings(line, (ch, i) => { if (ch === "=") { at = i; return true; } });
  return at;
}

/** net open brackets outside strings; positive while an array is unfinished. */
export function bracketDebt(text: string): number {
  let debt = 0;
  outsideStrings(text, (ch) => { if (ch === "[") debt++; else if (ch === "]") debt--; });
  return debt;
}

/** a basic string, `"..."`, with its escapes read. */
export function readString(cur: Cur, fail: (why: string) => never): string {
  cur.i++; // opening quote
  let out = "";
  while (cur.i < cur.s.length) {
    const ch = cur.s[cur.i++];
    if (ch === '"') return out;
    if (ch === "\\") {
      const esc = cur.s[cur.i++];
      if (esc === "n") out += "\n";
      else if (esc === "t") out += "\t";
      else if (esc === "r") out += "\r";
      else if (esc === "b") out += "\b";
      else if (esc === "f") out += "\f";
      else if (esc === '"') out += '"';
      else if (esc === "\\") out += "\\";
      else if (esc === "u") {
        const hex = cur.s.slice(cur.i, cur.i + 4);
        if (!/^[0-9a-fA-F]{4}$/.test(hex)) fail("bad \\u escape in a string");
        out += String.fromCharCode(parseInt(hex, 16));
        cur.i += 4;
      } else fail(`unknown escape "\\${esc ?? ""}" in a string`);
    } else {
      out += ch;
    }
  }
  return fail("a string is missing its closing quote");
}

/** a literal string, `'...'`: every character up to the closing quote as written. */
export function readLiteralString(cur: Cur, fail: (why: string) => never): string {
  const end = cur.s.indexOf("'", cur.i + 1);
  if (end < 0) return fail("a string is missing its closing quote");
  const out = cur.s.slice(cur.i + 1, end);
  cur.i = end + 1;
  return out;
}


/** one `key = value` line, its parts as written. */
export interface KeyLine {
  /** the whitespace before the key. */
  indent: string;
  /** the key as written, quotes included. */
  keyText: string;
  /** the key as TOML reads it. */
  key: string;
  /** the text from the end of the key through the space after `=`. */
  equals: string;
  /** the value's text to the end of the line. */
  value: string;
}

/** `line`, with its comment masked, as a `key = value` line; null for any other line. */
export function keyLine(line: string): KeyLine | null {
  const eq = findAssignEquals(line);
  if (eq < 0) return null;
  const indent = /^\s*/.exec(line)![0];
  const keyText = line.slice(indent.length, eq).trimEnd();
  const key = keyName(keyText);
  if (key === null) return null;
  const valueStart = eq + 1 + /^\s*/.exec(line.slice(eq + 1))![0].length;
  return { indent, keyText, key, equals: line.slice(indent.length + keyText.length, valueStart), value: line.slice(valueStart) };
}
