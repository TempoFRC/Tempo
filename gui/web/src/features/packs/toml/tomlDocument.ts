import { stripTomlComments } from "./tomlSyntax";
import { IN_KEY_FOR, M_KEY_FOR } from "./units";

type TomlValue = string | number | boolean | TomlValue[];
export type TomlTable = Record<string, TomlValue>;

interface Document {
  tables: { meta?: TomlTable; field?: TomlTable };
  arrays: { obstacles: TomlTable[]; terrain: TomlTable[]; regions: TomlTable[] };
}

/** Drafts with missing values, unfinished arrays, or incomplete expressions retain their text. */
export function isCompletePackToml(source: string): boolean {
  try {
    const doc = parseDocument(source);
    const number = (value: TomlValue) => typeof value === "number" && Number.isFinite(value);
    const pair = (value: TomlValue) => Array.isArray(value) && value.length === 2 && value.every(number);
    return [...Object.values(doc.tables), ...Object.values(doc.arrays).flat()].every((table) =>
      Object.entries(table).every(([key, value]) => {
        const canonical = M_KEY_FOR[key] ?? key;
        if (canonical === "verticesM") return Array.isArray(value) && value.length >= 3 && value.every(pair);
        if (["minM", "maxM", "centerM", "fieldCenterM"].includes(canonical)) return pair(value);
        return !(canonical in IN_KEY_FOR) && canonical !== "rotationDeg" || number(value);
      }));
  }
  catch { return false; }
}

export function parseDocument(src: string): Document {
  const doc: Document = { tables: {}, arrays: { obstacles: [], terrain: [], regions: [] } };
  let current: TomlTable | null = null;
  let currentName = "";

  const lines = stripTomlComments(src).split(/\r\n|\r|\n/);
  for (let li = 0; li < lines.length; li++) {
    const startLine = li + 1;
    const line = lines[li].trim();
    if (!line) continue;

    if (line.startsWith("[[")) {
      const m = /^\[\[\s*([A-Za-z0-9_-]+)\s*\]\]$/.exec(line);
      if (!m) throw new Error(`Line ${startLine}: could not read the section header "${line}".`);
      const section = m[1];
      if (section !== "obstacles" && section !== "terrain" && section !== "regions") {
        throw new Error(`Line ${startLine}: unknown section [[${section}]]. Expected [[obstacles]], [[terrain]], or [[regions]].`);
      }
      current = {};
      currentName = section;
      doc.arrays[section].push(current);
      continue;
    }
    if (line.startsWith("[")) {
      const m = /^\[\s*([A-Za-z0-9_-]+)\s*\]$/.exec(line);
      if (!m) throw new Error(`Line ${startLine}: could not read the section header "${line}".`);
      const section = m[1];
      if (section !== "meta" && section !== "field") {
        throw new Error(`Line ${startLine}: unknown section [${section}]. Expected [meta] or [field].`);
      }
      current = doc.tables[section] ?? {};
      currentName = section;
      doc.tables[section] = current;
      continue;
    }

    const eq = findAssignEquals(line);
    if (eq < 0) {
      throw new Error(`Line ${startLine}: expected "key = value" but found "${truncate(line)}".`);
    }
    const key = line.slice(0, eq).trim();
    if (!/^[A-Za-z0-9_-]+$/.test(key)) {
      throw new Error(`Line ${startLine}: "${truncate(key)}" is not a valid key name.`);
    }
    let valueText = line.slice(eq + 1).trim();
    // arrays may span multiple lines; keep consuming until brackets balance.
    while (bracketDebt(valueText) > 0 && li + 1 < lines.length) {
      li++;
      valueText += " " + lines[li].trim();
    }
    if (!current) {
      throw new Error(`Line ${startLine}: "${key}" appears before any section. Start with [meta], [field], or a [[obstacles]] entry.`);
    }
    if (key in current) {
      throw new Error(`Line ${startLine}: "${key}" is set twice in the same ${currentName ? `[${currentName}]` : ""} section.`);
    }
    current[key] = parseValueText(valueText, startLine, key);
  }
  return doc;
}

/** index of the first `=` outside a quoted string, or -1. */
function findAssignEquals(line: string): number {
  let inString = false;
  for (let i = 0; i < line.length; i++) {
    const ch = line[i];
    if (inString) {
      if (ch === "\\") i++;
      else if (ch === '"') inString = false;
    } else if (ch === '"') inString = true;
    else if (ch === "=") return i;
  }
  return -1;
}

/** net open brackets outside strings; positive while an array is unfinished. */
export function bracketDebt(text: string): number {
  let debt = 0, inString = false;
  for (let i = 0; i < text.length; i++) {
    const ch = text[i];
    if (inString) {
      if (ch === "\\") i++;
      else if (ch === '"') inString = false;
    } else if (ch === '"') inString = true;
    else if (ch === "[") debt++;
    else if (ch === "]") debt--;
  }
  return debt;
}

function parseValueText(text: string, line: number, key: string): TomlValue {
  const cur = { s: text, i: 0 };
  const fail = (why: string): never => {
    throw new Error(`Line ${line}: could not read the value of "${key}": ${why}.`);
  };
  const value = readValue(cur, fail);
  skipWs(cur);
  if (cur.i !== cur.s.length) fail(`unexpected text after the value: "${truncate(cur.s.slice(cur.i))}"`);
  return value;
}

interface Cur { s: string; i: number }

function skipWs(cur: Cur): void { while (cur.i < cur.s.length && /\s/.test(cur.s[cur.i])) cur.i++; }

function readValue(cur: Cur, fail: (why: string) => never): TomlValue {
  skipWs(cur);
  const ch = cur.s[cur.i];
  if (ch === undefined) fail("the value is missing after the equals sign");
  if (ch === '"') return readString(cur, fail);
  if (ch === "[") return readArray(cur, fail);
  const m = /^[^,\]\s]+/.exec(cur.s.slice(cur.i));
  const word = m ? m[0] : "";
  cur.i += word.length;
  if (word === "true") return true;
  if (word === "false") return false;
  if (/^[+-]?(\d+\.?\d*|\.\d+)([eE][+-]?\d+)?$/.test(word.replace(/_/g, ""))) {
    return Number(word.replace(/_/g, ""));
  }
  return fail(`"${truncate(word)}" is not a number, string, boolean, or array`);
}

function readString(cur: Cur, fail: (why: string) => never): string {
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

function readArray(cur: Cur, fail: (why: string) => never): TomlValue[] {
  cur.i++; // [
  const out: TomlValue[] = [];
  skipWs(cur);
  if (cur.s[cur.i] === "]") { cur.i++; return out; }
  for (;;) {
    out.push(readValue(cur, fail));
    skipWs(cur);
    const ch = cur.s[cur.i];
    if (ch === ",") { cur.i++; skipWs(cur); if (cur.s[cur.i] === "]") { cur.i++; return out; } continue; }
    if (ch === "]") { cur.i++; return out; }
    fail("an array is missing a comma or its closing bracket");
  }
}

function truncate(s: string): string { return s.length > 40 ? s.slice(0, 37) + "…" : s; }
