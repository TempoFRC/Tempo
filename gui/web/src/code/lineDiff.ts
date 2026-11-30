// a line diff from one text to another by longest common subsequence, as a
// version control diff shows it: lines both keep, lines only the old text has
// (removed) and lines only the new text has (added). Definitions are tens of
// lines, so the quadratic table stays small.

export type LineDiffOp =
  | { kind: "same"; from: number; to: number }
  | { kind: "removed"; from: number; text: string }
  | { kind: "added"; to: number; text: string };

/**
 * the ops that turn `before` into `after`, in order. `from` indexes `before`
 * and `to` indexes `after`. Within a changed run the removed lines come
 * first. `same` decides whether two lines match; exact by default.
 */
export function lineDiff(before: readonly string[], after: readonly string[],
  same: (a: string, b: string) => boolean = (a, b) => a === b): LineDiffOp[] {
  const n = before.length, m = after.length;
  // lengths[i][j]: the common subsequence of before[i..] and after[j..].
  const lengths: Uint32Array[] = Array.from({ length: n + 1 }, () => new Uint32Array(m + 1));
  for (let i = n - 1; i >= 0; i--) {
    for (let j = m - 1; j >= 0; j--) {
      lengths[i][j] = same(before[i], after[j]) ? lengths[i + 1][j + 1] + 1 : Math.max(lengths[i + 1][j], lengths[i][j + 1]);
    }
  }
  const ops: LineDiffOp[] = [];
  let i = 0, j = 0;
  while (i < n || j < m) {
    if (i < n && j < m && same(before[i], after[j])) { ops.push({ kind: "same", from: i++, to: j++ }); continue; }
    if (i < n && (j >= m || lengths[i + 1][j] >= lengths[i][j + 1])) { ops.push({ kind: "removed", from: i, text: before[i++] }); continue; }
    ops.push({ kind: "added", to: j, text: after[j++] });
  }
  return ops;
}

/** how many lines `ops` add and remove. */
export function diffCounts(ops: readonly LineDiffOp[]): { added: number; removed: number } {
  let added = 0, removed = 0;
  for (const op of ops) {
    if (op.kind === "added") added++;
    else if (op.kind === "removed") removed++;
  }
  return { added, removed };
}
