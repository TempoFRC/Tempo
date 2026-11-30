// Values with identical source literals retain the document's stored value.

/** `current` when both spell the same in source, else `parsed`. */
export function keepNumber(
  current: number | null | undefined,
  parsed: number,
  format: (value: number) => string,
): number {
  if (current == null || !Number.isFinite(current)) return parsed;
  return format(current) === format(parsed) ? current : parsed;
}

/** A shallow copy without the keys whose value is `undefined`. */
export function compact<T extends object>(value: T): T {
  const out: Record<string, unknown> = {};
  for (const [key, entry] of Object.entries(value)) if (entry !== undefined) out[key] = entry;
  return out as T;
}

/** deletes `keys` from a shallow copy. */
export function without<T extends object>(value: T, ...keys: (keyof T)[]): T {
  const out = { ...value };
  for (const key of keys) delete out[key];
  return out;
}

export const deg2rad = (deg: number): number => (deg * Math.PI) / 180;
export const rad2deg = (rad: number): number => (rad * 180) / Math.PI;
