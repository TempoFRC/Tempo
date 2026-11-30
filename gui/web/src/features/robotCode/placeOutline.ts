// A short outline of a team file for the Place view: the file's imports,
// class headers, members and constructor statements, with method bodies and
// runs of fields folded, Tempo's blocks where they sit, and the spots a block
// can go.
import { sourceMask } from "../../code/existing";
import type { Lang } from "../../planner/types";

export type OutlineRow =
  | { kind: "code"; text: string; depth: number }
  | { kind: "fixed"; text: string; note: string; depth: number }
  | { kind: "block"; depth: number; key: string }
  | { kind: "slot"; depth: number; key: string };

/** lines `first`..`last` (1-based) shown as one block row. */
export interface OutlineBlock { first: number; last: number; key: string }
/** a spot shown before line `line` (1-based), at `depth`. */
export interface OutlineSlot { line: number; depth: number; key: string }

const MAX_ROWS = 80;
const IMPORT = /^\s*(?:import\s|from\s+\S+\s+import\s|#include\s)/;
const FIELD = /^\s*(?:(?:public|private|protected|static|final|const|mutable|inline)\s+)*[\w:<>,.[\]\s*&]+\s+\w+\s*(?:=[^;]*)?;\s*$/;

/** each line's brace depth at its start, read with comments and strings blanked. */
function braceDepths(text: string, lang: Lang): number[] {
  const masked = sourceMask(text, lang === "python" ? "python" : lang).code.split("\n");
  let depth = 0;
  return masked.map((line) => {
    const start = depth;
    for (const ch of line) {
      if (ch === "{") depth++;
      else if (ch === "}") depth = Math.max(0, depth - 1);
    }
    return start;
  });
}

const indentOf = (line: string) => Math.floor(line.replace(/\t/g, "    ").search(/\S|$/) / 4);

/**
 * The outline of `text` with each of `blocks` shown as one block row and
 * each of `slots` as a row before its line. `importsNote` marks the file's
 * imports when Tempo writes its own among them.
 */
export function placeOutline(text: string, lang: Lang, blocks: readonly OutlineBlock[], importsNote?: string, slots: readonly OutlineSlot[] = []): OutlineRow[] {
  const lines = text.replace(/\r\n?/g, "\n").replace(/\n$/, "").split("\n");
  const depths = lang === "python" ? lines.map(indentOf) : braceDepths(text, lang);
  const rows: OutlineRow[] = [];
  const waiting = [...slots].sort((a, b) => a.line - b.line);
  let constructorDepth: number | null = null;
  // a C++ source defines methods at file level; their bodies fold into the header row.
  let skipping = false;
  let fields = 0;
  let imports = 0;
  const flushFields = () => {
    const last = rows.at(-1);
    if (fields > 1 && last?.kind === "code") last.text += `   + ${fields - 1} more fields`;
    fields = 0;
  };
  const flushImports = () => {
    if (!imports) return;
    const text = `${lang === "cpp" ? "#include" : "import"} …  (${imports} of yours)`;
    rows.push(importsNote ? { kind: "fixed", text, note: importsNote, depth: 0 } : { kind: "code", text, depth: 0 });
    imports = 0;
  };
  const flushSlots = (line: number) => {
    if (!waiting.length || waiting[0].line > line) return;
    flushFields(); flushImports();
    while (waiting.length && waiting[0].line <= line) {
      const slot = waiting.shift()!;
      rows.push({ kind: "slot", depth: slot.depth, key: slot.key });
    }
  };
  for (let index = 0; index < lines.length && rows.length < MAX_ROWS; index++) {
    const number = index + 1;
    flushSlots(number);
    const line = lines[index];
    const trimmed = line.trim();
    const depth = depths[index];
    const block = blocks.find((entry) => entry.first === number);
    if (block) {
      flushFields(); flushImports();
      rows.push({ kind: "block", depth, key: block.key });
      index = Math.max(index, block.last - 1);
      continue;
    }
    if (skipping && depth > 0) continue;
    skipping = false;
    if (!trimmed || /^(?:\/\/|#(?!include)|\*|\/\*)/.test(trimmed)) continue;
    if (IMPORT.test(line)) { imports++; continue; }
    flushImports();
    // a line back at the constructor's own depth ends it: the next member, or a top-level definition after a C++ constructor.
    if (constructorDepth !== null && depth <= constructorDepth) constructorDepth = null;
    const member = depth === 1;
    const inConstructor = constructorDepth !== null && depth === constructorDepth + 1;
    if (depth === 0) {
      flushFields();
      if (trimmed === "}" || trimmed === "};") continue;
      if (lang === "cpp" && /^(\w+)::\1\s*\(/.test(trimmed)) constructorDepth = 0;
      else if (lang === "cpp" && /\)\s*(?:const\s*)?\{\s*$/.test(trimmed)) {
        rows.push({ kind: "code", text: `${trimmed.replace(/\s*\{\s*$/, "")} { … }`, depth: 0 });
        skipping = true;
        continue;
      }
      rows.push({ kind: "code", text: trimmed, depth: 0 });
      continue;
    }
    if (inConstructor) {
      if (!trimmed.startsWith("}")) { flushFields(); rows.push({ kind: "code", text: trimmed.replace(/\{\s*$/, "{ … }"), depth: 2 }); }
      continue;
    }
    if (member && !trimmed.startsWith("}")) {
      const constructor = lang === "python" ? /^def\s+__init__\s*\(/.test(trimmed) : /^(?:public|protected|private)?\s*(\w+)\s*\([^;]*$/.test(trimmed)
        && !/^(?:public|protected|private)?\s*(?:static\s+)?(?:void|int|double|boolean|bool|float|auto)\b/.test(trimmed);
      if (lang !== "python" && FIELD.test(line)) {
        if (fields === 0) rows.push({ kind: "code", text: trimmed, depth: 1 });
        fields++;
        continue;
      }
      flushFields();
      if (constructor) {
        constructorDepth = depth;
        rows.push({ kind: "code", text: trimmed, depth: 1 });
      } else if (lang === "python" ? /^def\s/.test(trimmed) : /\)\s*(?:const\s*)?\{?\s*$/.test(trimmed)) {
        rows.push({ kind: "code", text: `${trimmed.replace(/\s*\{?\s*$/, "").replace(/:$/, "")}${lang === "python" ? ": …" : " { … }"}`, depth: 1 });
      } else if (lang === "python" && depth === 1) {
        rows.push({ kind: "code", text: trimmed, depth: 1 });
      }
      continue;
    }
  }
  flushSlots(Number.POSITIVE_INFINITY);
  flushFields();
  flushImports();
  return rows;
}
