import { isDefaultPackMissing, usePackStore, packDocName, type PackDoc } from "./packStore";
import { uniqueName } from "../../workspace/names";
import { PRESET_DOCS } from "./presets";

/**
 * The default packs are the bundled packs registered in
 * `assets/fields/manifest.tsv`, stored as ordinary packs under their
 * `preset-` ids. These are the ones `packs` lacks.
 */
export const missingDefaultPacks = (packs: Record<string, PackDoc>): PackDoc[] =>
  PRESET_DOCS.filter((preset) => isDefaultPackMissing(packs, preset));

/** adds back the missing default packs, leaving every stored pack as it is. Returns the ids added. */
export const restoreDefaultPacks = (): string[] => usePackStore.getState().restoreDefaults(PRESET_DOCS);

/** a copy of a pack, stored and editable, named "{name} copy". */
export function duplicatePackDoc(source: PackDoc): PackDoc {
  const store = usePackStore.getState();
  const name = uniqueName(`${packDocName(source)} copy`, Object.values(store.packs).map(packDocName));
  return store.duplicatePack(source, name);
}
