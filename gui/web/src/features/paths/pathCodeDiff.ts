// what writing a path's code would change in its destination file: the lines
// of the path's definition that are new, and the lines of the file's current
// definition that would go, placed where the editable code shows them.
import { definitionSources, type CodeLang } from "../../code";
import { diffCounts, lineDiff } from "../../code/lineDiff";

export interface SourceDiff {
  /** 0-based lines of the editable code that the file does not have. */
  added: readonly number[];
  /** runs of file lines that would go, each shown above editable line `before` (the line count places it after the last). */
  removed: readonly { before: number; lines: readonly string[] }[];
  counts: { added: number; removed: number };
}

const indentOf = (line: string) => /^[ \t]*/.exec(line)![0].length;
const lineAt = (text: string, offset: number) => text.slice(0, offset).split("\n").length - 1;

/** the smallest indent of the lines after the first, which start mid-line at the definition. */
function continuationIndent(lines: readonly string[]): number {
  const indents = lines.slice(1).filter((line) => line.trim() !== "").map(indentOf);
  return indents.length ? Math.min(...indents) : 0;
}

/**
 * the diff of the first definition in `authored` against the file's
 * definition of the same name. `file` is the file's definitions by symbol, or
 * null where the file cannot be read, which shows no diff. A definition the
 * file lacks is all added lines. Lines compare without their indentation, and
 * removed lines take the editable code's indentation.
 */
export function pathCodeDiff(authored: string, file: ReadonlyMap<string, { text: string }> | null, lang: CodeLang): SourceDiff | null {
  return codeDiff(authored, file, lang, false);
}

/**
 * the diff of the definitions in `authored`, each against the file's
 * definition of the same name: the first only, or `every` one in turn, as an
 * auto's code holds its intermediate Setlists before its own.
 */
export function codeDiff(authored: string, file: ReadonlyMap<string, { text: string }> | null, lang: CodeLang, every: boolean): SourceDiff | null {
  if (!file) return null;
  const all = [...definitionSources(authored, lang)];
  const own = every ? all : all.slice(0, 1);
  if (own.length === 0) return null;
  const added: number[] = [];
  const removed: { before: number; lines: string[] }[] = [];
  const counts = { added: 0, removed: 0 };
  for (const [symbol, { start, end }] of own) {
    const first = lineAt(authored, start), last = lineAt(authored, Math.max(start, end - 1));
    const lines = authored.split("\n").slice(first, last + 1);
    const existing = file.get(symbol);
    if (!existing) {
      lines.forEach((_, index) => added.push(first + index));
      counts.added += lines.length;
      continue;
    }
    const fileLines = existing.text.split("\n");
    const shift = continuationIndent(lines), fileShift = continuationIndent(fileLines);
    const shown = fileLines.map((line, index) => index === 0 ? line.trimStart()
      : " ".repeat(shift) + line.slice(Math.min(fileShift, indentOf(line))));
    const ops = lineDiff(shown, lines, (a, b) => a.trim() === b.trim());
    let pending: string[] = [];
    let next = first;
    for (const op of ops) {
      if (op.kind === "removed") { pending.push(shown[op.from]); continue; }
      if (pending.length) { removed.push({ before: next, lines: pending }); pending = []; }
      if (op.kind === "added") added.push(first + op.to);
      next = first + op.to + 1;
    }
    if (pending.length) removed.push({ before: next, lines: pending });
    const changed = diffCounts(ops);
    counts.added += changed.added;
    counts.removed += changed.removed;
  }
  return { added, removed, counts };
}
