// inches alongside metres.
//
// FRC field drawings are dimensioned in inches, as are the published field
// image configs: AdvantageScope records the 2026 field as 651.22 x 317.677 in.
// every metre-valued key therefore has an `In` twin, lengthIn beside lengthM,
// holding the same quantity in the other unit; a table carries one or the
// other.
//
// the core accepts metres only and rejects unknown keys, so packTomlForCore
// converts before a pack reaches it.

export const IN_TO_M = 0.0254;

/** metre-valued key -> its inches twin. Every entry in one map is in the other. */
export const IN_KEY_FOR: Readonly<Record<string, string>> = {
  lengthM: "lengthIn", widthM: "widthIn", fieldCenterM: "fieldCenterIn",
  minM: "minIn", maxM: "maxIn", verticesM: "verticesIn",
  centerM: "centerIn", radiusM: "radiusIn", diameterM: "diameterIn",
};
export const M_KEY_FOR: Readonly<Record<string, string>> =
  Object.fromEntries(Object.entries(IN_KEY_FOR).map(([m, inch]) => [inch, m]));

/** every inches key, for the parser's allow-lists. */
export const IN_KEYS: readonly string[] = Object.values(IN_KEY_FOR);

const scale = (v: unknown, k: number): unknown =>
  typeof v === "number" ? v * k : Array.isArray(v) ? v.map((x) => scale(x, k)) : v;

/**
 * A table with its inches keys rewritten as the metre keys the rest of the
 * editor reads. Giving both forms of one quantity is an error rather than a
 * silent winner: the two disagree, and picking one hides which.
 */
export function metersFromInches<T extends Record<string, unknown>>(t: T, label: string): T {
  let out: Record<string, unknown> | null = null;
  for (const [inchKey, mKey] of Object.entries(M_KEY_FOR)) {
    if (!(inchKey in t)) continue;
    if (mKey in t) {
      throw new Error(`${label} gives both "${mKey}" and "${inchKey}", the same measurement twice. Keep one.`);
    }
    out ??= { ...t };
    out[mKey] = scale(out[inchKey], IN_TO_M);
    delete out[inchKey];
  }
  return (out ?? t) as T;
}

/** inches, rounded the way a field drawing quotes them. */
export const toInches = (m: number): number => Math.round((m / IN_TO_M) * 1000) / 1000;
