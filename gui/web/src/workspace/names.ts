// names for new and copied projects: the first free one among those taken,
// and a list of names as a sentence names them.
import { MAX_SETLIST_STRING_LENGTH } from "../features/autos/tree";

/** `base`, or `base 2`, `base 3` and so on, whichever is first not in `taken`. */
export function uniqueName(base: string, taken: Iterable<string>): string {
  const names = new Set(taken);
  if (!names.has(base)) return base;
  let n = 2;
  while (names.has(`${base} ${n}`)) n++;
  return `${base} ${n}`;
}

/**
 * `name copy`, or `name copy 2` and on, whichever is first not in `taken`.
 * The name is shortened as needed so the result stays within
 * MAX_SETLIST_STRING_LENGTH, which saved autos are checked against on load.
 */
export function copyName(name: string, taken: Iterable<string>): string {
  const names = new Set(taken);
  for (let n = 1; ; n++) {
    const suffix = n === 1 ? " copy" : ` copy ${n}`;
    const candidate = `${name.slice(0, MAX_SETLIST_STRING_LENGTH - suffix.length).trimEnd()}${suffix}`;
    if (!names.has(candidate)) return candidate;
  }
}

/** "A"; "A" and "B"; "A", "B" and "C"; or "A", "B" and 2 more. */
export function namesOf(names: readonly string[]): string {
  const quoted = names.map((name) => `"${name}"`);
  if (quoted.length <= 2) return quoted.join(" and ");
  if (quoted.length === 3) return `${quoted[0]}, ${quoted[1]} and ${quoted[2]}`;
  return `${quoted[0]}, ${quoted[1]} and ${quoted.length - 2} more`;
}
