import { expect, test } from "vitest";
import { BUNDLED_PACKS, defaultBundledPack } from "./bundledRegistry";
import { PRESETS } from "./presets";
import { parsePackToml } from "./toml/parseToml";
import practice from "../../tutorial/practice-pack.toml?raw";

test("every registry entry has a distinct selectable preset for each origin, with matching metadata", () => {
  expect(PRESETS.map((pack) => pack.id)).toEqual([...BUNDLED_PACKS.map((pack) => `preset-${pack.id}`), ...BUNDLED_PACKS.map((pack) => `preset-${pack.id}-center`)]);
  for (const pack of BUNDLED_PACKS) {
    expect(parsePackToml(pack.toml)).toMatchObject({ year: pack.year, origin: "alwaysBlue" });
    expect(parsePackToml(pack.centerToml)).toMatchObject({ year: pack.year, origin: "fieldCenter" });
  }
  for (const year of [2026, 2027]) expect(BUNDLED_PACKS).toContain(defaultBundledPack(year));
  expect(() => defaultBundledPack(1900)).toThrow();
});

test("tutorial practice remains pinned to its own season", () => {
  expect(parsePackToml(practice).year).toBe(2026);
  expect(parsePackToml(practice).name).toBe("REBUILT 2026");
});
