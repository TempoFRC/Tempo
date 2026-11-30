import type { GamePack, PackDoc } from "./packStore";
import { BUILTIN_FIELDS_BY_YEAR } from "./images/fieldImages";
import { alignFromFieldCorners } from "./images/fieldCalibration";
import { parsePackToml } from "./toml/parseToml";
import { BUNDLED_PACKS } from "./bundledRegistry";

export const BUNDLED_TOML: Record<string, string> = Object.fromEntries(BUNDLED_PACKS.map((pack) => {
  const field = BUILTIN_FIELDS_BY_YEAR[pack.year];
  if (!field) return [pack.id, pack.toml];
  const c = field.corners;
  return [pack.id, pack.toml.replace("\n[field]", `
fieldImage = "${field.src}"
fieldImageCorners = [${c.left}, ${c.top}, ${c.right}, ${c.bottom}]

[field]`)];
}));

export const PRESETS: GamePack[] = BUNDLED_PACKS.map((pack) => {
  const parsed = parsePackToml(BUNDLED_TOML[pack.id]);
  const field = BUILTIN_FIELDS_BY_YEAR[pack.year];
  return {
    ...parsed, id: `preset-${pack.id}`, name: `${pack.gameName} ${pack.year}`, year: pack.year,
    ...(field ? { fieldImage: {
      dataUrl: field.src,
      align: alignFromFieldCorners(field.corners, parsed.fieldLen, parsed.fieldWid, parsed.origin),
      opacity: 0.6, locked: false,
    } } : {}),
    createdAt: 0, updatedAt: 0,
  };
});

/** Bundled documents retain the artifact bytes; backdrop calibration is stored separately. */
export const PRESET_DOCS: PackDoc[] = BUNDLED_PACKS.map((pack, index) => ({
  id: PRESETS[index].id, toml: pack.toml, presetSource: pack.toml,
  fieldImage: PRESETS[index].fieldImage, createdAt: 0, updatedAt: 0,
}));
