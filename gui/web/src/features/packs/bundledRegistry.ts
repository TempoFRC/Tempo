import manifest from "@assets/fields/manifest.tsv?raw";
import defaults from "@assets/fields/DEFAULT?raw";

import { CENTER_PACK_SOURCES, PACK_SOURCES } from "./bundledData";

export interface BundledPack {
  id: string; gameName: string; year: number;
  /** the field from the blue corner, which WPILib 2026 and the 2027 alphas measure from. */
  toml: string;
  /** the same field from its center with +x toward the blue wall, which WPILib measures from since 2027 beta 1. */
  centerToml: string;
}

export const BUNDLED_PACKS: BundledPack[] = manifest.trim().split(/\r?\n/).filter((line) => line && !line.startsWith("#")).map((line) => {
  const [id, gameName, yearText] = line.split("\t");
  const year = Number(yearText);
  const toml = PACK_SOURCES[id], centerToml = CENTER_PACK_SOURCES[id];
  if (!/^[a-z][a-z0-9]*(?:-[a-z0-9]+)*$/.test(id) || !gameName || !Number.isInteger(year) || !toml || !centerToml) {
    throw new Error(`Invalid bundled pack manifest entry: ${line}`);
  }
  return { id, gameName, year, toml, centerToml };
});
if (new Set(BUNDLED_PACKS.map((pack) => pack.id)).size !== BUNDLED_PACKS.length) throw new Error("Duplicate bundled pack id");

const seasons = Object.fromEntries(defaults.trim().split(/\r?\n/).filter((line) => line && !line.startsWith("#")).map((line) => line.split("=")));

export function defaultBundledPack(year: number): BundledPack {
  const id = seasons[year];
  const candidates = id === "latest" ? BUNDLED_PACKS.filter((pack) => pack.year <= year) : [];
  const newest = Math.max(...candidates.map((pack) => pack.year));
  const matches = id === "latest" ? candidates.filter((pack) => pack.year === newest) : BUNDLED_PACKS.filter((pack) => pack.id === id);
  if (matches.length !== 1) throw new Error(`No unique bundled pack default for WPILib ${year}`);
  return matches[0];
}

export const DEFAULT_BUNDLED_PACK = defaultBundledPack(2026);
