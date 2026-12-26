import type { GamePack, PackDoc } from "./packStore";
import { BUILTIN_CENTER_FIELDS_BY_YEAR, BUILTIN_FIELDS_BY_YEAR } from "./images/fieldImages";
import { alignFromFieldCorners } from "./images/fieldCalibration";
import { renameToml } from "./packDoc";
import { parsePackToml } from "./toml/parseToml";
import { BUNDLED_PACKS } from "./bundledRegistry";

// each bundled pack is a default twice: as WPILib 2026 and the 2027 alphas
// measure the field, then as WPILib has since 2027 beta 1. The second is renamed,
// since both artifacts carry the game's own name.
const SOURCES = [
  ...BUNDLED_PACKS.map((pack) => ({ id: pack.id, year: pack.year, name: `${pack.gameName} ${pack.year}`,
    toml: pack.toml, field: BUILTIN_FIELDS_BY_YEAR[pack.year] })),
  ...BUNDLED_PACKS.map((pack) => {
    const name = `${pack.gameName} ${pack.year} (field center)`;
    return { id: `${pack.id}-center`, year: pack.year, name,
      toml: renameToml(pack.centerToml, name), field: BUILTIN_CENTER_FIELDS_BY_YEAR[pack.year] };
  }),
];

export const BUNDLED_TOML: Record<string, string> = Object.fromEntries(SOURCES.map(({ id, toml, field }) => {
  if (!field) return [id, toml];
  const c = field.corners;
  return [id, toml.replace("\n[field]", `
fieldImage = "${field.src}"
fieldImageCorners = [${c.left}, ${c.top}, ${c.right}, ${c.bottom}]

[field]`)];
}));

export const PRESETS: GamePack[] = SOURCES.map(({ id, year, name, field }) => {
  const parsed = parsePackToml(BUNDLED_TOML[id]);
  return {
    ...parsed, id: `preset-${id}`, name, year,
    ...(field ? { fieldImage: {
      dataUrl: field.src,
      align: alignFromFieldCorners(field.corners, parsed.fieldLen, parsed.fieldWid, parsed.origin),
      opacity: 0.6, locked: false,
    } } : {}),
    createdAt: 0, updatedAt: 0,
  };
});

/** Bundled documents retain the artifact bytes, apart from a center pack's name; backdrop calibration is stored separately. */
export const PRESET_DOCS: PackDoc[] = SOURCES.map(({ toml }, index) => ({
  id: PRESETS[index].id, toml, presetSource: toml,
  fieldImage: PRESETS[index].fieldImage, createdAt: 0, updatedAt: 0,
}));
