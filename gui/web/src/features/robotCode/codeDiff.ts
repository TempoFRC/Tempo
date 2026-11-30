// A robot file's pending write as the code editor's inline diff: the file as
// the write leaves it, its added lines, the lines it removes, and the runs of
// unchanged lines a Changes view folds.
import { lineDiff, type LineDiffOp } from "../../code/lineDiff";

const MAX_CELLS = 4_000_000;

export interface FileDiff {
  /** 0-based lines of the new text that the old one does not have. */
  added: number[];
  /** runs of old lines that go, each shown above new line `before`. */
  removed: { before: number; lines: string[] }[];
  /** runs of added or removed lines: what a change count counts. */
  changes: number;
  /** new lines next to a change, which a fold keeps in view. */
  touched: Set<number>;
}

/** a text's lines; a trailing newline is not a line. */
export const textLines = (text: string): string[] => {
  if (text === "") return [];
  const lines = text.replace(/\r\n?/g, "\n").split("\n");
  if (lines.at(-1) === "") lines.pop();
  return lines;
};

/** The diff from `before` to `after`, with the common head and tail set aside before the line diff runs. */
export function fileDiff(before: string, after: string): FileDiff {
  const a = textLines(before), b = textLines(after);
  let head = 0;
  while (head < a.length && head < b.length && a[head] === b[head]) head++;
  let tail = 0;
  while (tail < a.length - head && tail < b.length - head && a[a.length - 1 - tail] === b[b.length - 1 - tail]) tail++;
  const midA = a.slice(head, a.length - tail), midB = b.slice(head, b.length - tail);
  // past this size the middle shows as removed then added, rather than allocate a table this large.
  const ops: LineDiffOp[] = midA.length * midB.length > MAX_CELLS
    ? [...midA.map((text, from): LineDiffOp => ({ kind: "removed", from, text })), ...midB.map((text, to): LineDiffOp => ({ kind: "added", to, text }))]
    : lineDiff(midA, midB);
  const diff: FileDiff = { added: [], removed: [], changes: 0, touched: new Set() };
  let pending: string[] = [];
  let next = head;
  let inside = false;
  for (const op of ops) {
    const changed = op.kind !== "same";
    if (changed && !inside) diff.changes++;
    inside = changed;
    if (op.kind === "removed") { pending.push(op.text); continue; }
    if (pending.length) {
      diff.removed.push({ before: next, lines: pending });
      diff.touched.add(next - 1).add(next);
      pending = [];
    }
    if (op.kind === "added") { diff.added.push(head + op.to); diff.touched.add(head + op.to); }
    next = head + op.to + 1;
  }
  if (pending.length) { diff.removed.push({ before: next, lines: pending }); diff.touched.add(next - 1); }
  return diff;
}

/**
 * Runs of lines more than `context` lines from any touched line, as folds.
 * `keep` lines (where a band sits) never fold. Nothing folds when nothing
 * changed.
 */
export function foldRuns(lineCount: number, touched: ReadonlySet<number>, keep: ReadonlySet<number> = new Set(), context = 2): { from: number; to: number }[] {
  if (![...touched].some((line) => line >= 0 && line < lineCount)) return [];
  const near = (line: number) => {
    for (let d = -context; d <= context; d++) if (touched.has(line + d)) return true;
    return false;
  };
  const runs: { from: number; to: number }[] = [];
  let start = -1;
  for (let line = 0; line <= lineCount; line++) {
    const folded = line < lineCount && !near(line) && !keep.has(line);
    if (folded && start < 0) start = line;
    if (!folded && start >= 0) { runs.push({ from: start, to: line - 1 }); start = -1; }
  }
  return runs;
}
