// Packs are stored as TOML. Names and drawing models are derived from that text.

import { parsePackToml } from "./toml/parseToml";
import { tomlValue } from "./toml/tomlDocument";
import { stripTomlComments, tomlKeyLines } from "./toml/tomlSyntax";
import type { GamePack } from "./packStore";

/** the `[meta] name` lines of a pack, its key read as TOML reads it, bare or quoted. */
const metaNames = (toml: string) => tomlKeyLines(toml).filter((entry) => entry.table === "meta" && entry.key === "name");

/** the `[meta] name` of a pack, for list cards and titles. */
export function packName(toml: string): string {
  const entry = metaNames(toml)[0];
  const value = entry ? tomlValue(entry.value) : undefined;
  const name = typeof value === "string" ? value.trim() : "";
  return name || "Untitled pack";
}

/** rewrite `[meta] name`, so renaming a pack edits the document like anything else. */
export function renameToml(toml: string, name: string): string {
  const escaped = name.replace(/\\/g, "\\\\").replace(/"/g, '\\"');
  const names = metaNames(toml);
  if (names.length) {
    const lines = toml.split("\n");
    const code = stripTomlComments(toml).split("\n");
    // the key keeps its spelling, and a comment after the value stays.
    for (const entry of names) {
      const end = code[entry.line].trimEnd().length;
      lines[entry.line] = `${entry.indent}${entry.keyText}${entry.equals}"${escaped}"${lines[entry.line].slice(end)}`;
    }
    return lines.join("\n");
  }
  if (/^\s*\[meta\]/m.test(toml)) return toml.replace(/^(\s*\[meta\][^\n]*\n)/m, `$1name = "${escaped}"\n`);
  return `[meta]\nname = "${escaped}"\n\n${toml}`;
}

/** A new pack: a valid, empty, full-size field, ready to draw on by typing. */
export function newPackToml(name: string): string {
  const escaped = name.replace(/\\/g, "\\\\").replace(/"/g, '\\"');
  return `[meta]
name = "${escaped}"
year = 2026
version = 1

[field]
lengthM = 16.541
widthM = 8.0693
origin = "alwaysBlue"
symmetry = "rotational"
`;
}

/** blocks the insert menu drops at the cursor, with placeholder geometry on the field. */
export interface Snippet { key: string; label: string; group: string; text: string; }

export const SNIPPETS: Snippet[] = [
  {
    key: "obstacle-rect", group: "Obstacle", label: "Rectangle",
    text: `[[obstacles]]\nid = "wall"\nshape = "rectangle"\nminM = [4.0, 3.0]\nmaxM = [5.0, 5.0]\nalliance = "blue"\n`,
  },
  {
    key: "obstacle-circle", group: "Obstacle", label: "Circle",
    text: `[[obstacles]]\nid = "post"\nshape = "circle"\ncenterM = [4.5, 4.0]\nradiusM = 0.5\nalliance = "blue"\n`,
  },
  {
    key: "obstacle-poly", group: "Obstacle", label: "Polygon",
    text: `[[obstacles]]\nid = "tower"\nshape = "polygon"\nverticesM = [\n  [4.0, 3.5],\n  [5.0, 3.5],\n  [5.0, 4.5],\n  [4.0, 4.5],\n]\nalliance = "blue"\n`,
  },
  {
    key: "terrain-rect", group: "Terrain", label: "Rectangle",
    text: `[[terrain]]\nid = "ramp"\nshape = "rectangle"\nminM = [6.0, 3.0]\nmaxM = [7.0, 5.0]\nalliance = "neutral"\n`,
  },
  {
    key: "region-rect", group: "Region", label: "Rectangle",
    text: `[[regions]]\nid = "scoringZone"\nshape = "rectangle"\nminM = [1.0, 2.0]\nmaxM = [3.0, 6.0]\nalliance = "blue"\n`,
  },
  {
    key: "region-avoid", group: "Region", label: "Avoid zone",
    text: `[[regions]]\nid = "keepOut"\nshape = "rectangle"\nminM = [7.5, 3.0]\nmaxM = [9.0, 5.0]\nalliance = "neutral"\neffect = "avoid"\n`,
  },
];

/**
 * Cache the pack model used to draw thumbnails and the field backdrop, keyed
 * by TOML text so rerendering cards does not parse it again. The model is
 * derived from the same text the core parses and is never persisted. The core
 * supplies the geometry used for planning.
 */
const viewCache = new Map<string, GamePack | null>();
const VIEW_CACHE_MAX = 64;

export function packView(toml: string): GamePack | null {
  const hit = viewCache.get(toml);
  if (hit !== undefined) return hit;
  let parsed: GamePack | null = null;
  try { parsed = parsePackToml(toml); } catch { parsed = null; }
  if (viewCache.size >= VIEW_CACHE_MAX) viewCache.delete(viewCache.keys().next().value as string);
  viewCache.set(toml, parsed);
  return parsed;
}

/** test seam: drop the memo so a test can observe a re-parse. */
export function clearPackViewCache(): void { viewCache.clear(); }
