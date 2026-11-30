/** how far past a mark the playhead may stand and still step back past it, s. */
const BACK_SLACK_S = 0.25;
/** marks closer than this to the playhead count as where it stands, s. */
const SAME_S = 1e-6;

/** the first mark after `t`, or null at or past the last. */
export function nextMark(marks: readonly number[], t: number): number | null {
  let best: number | null = null;
  for (const mark of marks) if (mark > t + SAME_S && (best == null || mark < best)) best = mark;
  return best;
}

/**
 * the mark before `t`, or null at or before the first. A playhead just past a
 * mark, as one is once playback has run on from it, steps to the one before.
 */
export function previousMark(marks: readonly number[], t: number): number | null {
  let best: number | null = null;
  for (const mark of marks) if (mark < t - BACK_SLACK_S && (best == null || mark > best)) best = mark;
  return best;
}

/**
 * `value` with `decimals` places, and the width in characters that `widest`
 * takes, so a readout set that wide keeps its width as the value changes.
 * With `signed` a place stays for a minus sign. A value that rounds to zero
 * shows no sign.
 */
export function steadyNumber(value: number, decimals: number, widest: number, signed = false): { text: string; width: number } {
  const width = Math.abs(widest).toFixed(decimals).length + (signed ? 1 : 0);
  if (!Number.isFinite(value)) return { text: "—", width };
  const factor = 10 ** decimals;
  const rounded = Math.round(value * factor) / factor;
  return { text: (rounded === 0 ? 0 : rounded).toFixed(decimals), width };
}
