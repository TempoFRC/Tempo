import { DEFAULT_BUNDLED_PACK } from "./bundledRegistry";
import { create } from "zustand";
import { save, loadPersisted } from "../../workspace/persist";
import { uid } from "../paths/pathEditorStore";
import { emitPackToml } from "./toml/emitToml";
import { newPackToml, packName, packView, renameToml } from "./packDoc";
import { BUILTIN_FIELD_IMAGE_2026, BUILTIN_CENTER_FIELDS_BY_YEAR, BUILTIN_FIELD_IMAGES, BUILTIN_FIELDS_BY_YEAR } from "./images/fieldImages";
import { alignFromFieldCorners } from "./images/fieldCalibration";
import { fieldBounds } from "../../canvas/view/transform";
import { blueEnd, type FieldFrameSource } from "../../canvas/view/fieldFrame";
import { packTomlForCore } from "./toml/forCore";

export type Alliance = "blue" | "red" | "neutral";
export type Bucket = "obstacle" | "terrain" | "region";
export type Geom =
  | {
      kind: "rect"; minM: [number, number]; maxM: [number, number];
      /** preserves center-based rectangle syntax when saving. */
      authored?: Extract<AuthoredGeom, { as: "cRect" }>;
    }
  | { kind: "circle"; centerM: [number, number]; radiusM: number }
  | {
      kind: "poly";
      verticesM: [number, number][];
      /** preserves regular-polygon and rotated-shape syntax when saving, and
       *  supplies the construction circle for display. Drawing and planning use verticesM. */
      authored?: AuthoredGeom;
    };

/** the shorthand a polygon's vertices were derived from. */
export type AuthoredGeom =
  | { as: "regular"; sides: number; centerM: [number, number]; diameterM: number; rotationDeg: number }
  | { as: "rect"; minM: [number, number]; maxM: [number, number]; rotationDeg: number }
  | { as: "cRect"; centerM: [number, number]; lengthM: number; widthM: number; rotationDeg: number }
  | { as: "poly"; verticesM: [number, number][]; rotationDeg: number };

export interface PackShape {
  /** stable internal identity for a parsed shape; derived, never persisted. */
  uid?: string;
  /** the shape's `id` in the TOML. */
  id: string;
  bucket: Bucket;
  alliance: Alliance;
  mirror?: boolean;
  /** ID of the same-alliance copy reflected across the horizontal field centerline. */
  mirrorH?: string;
  geom: Geom;
  region?: { effect?: "avoid"; enabled?: boolean };
}

let shapeUidSeq = 0;
/** A fresh shape uid. Uses crypto.randomUUID when available; time+counter otherwise. */
export function newShapeUid(): string {
  const c = globalThis.crypto as Crypto | undefined;
  return typeof c?.randomUUID === "function" ? c.randomUUID() : `su-${Date.now().toString(36)}-${(shapeUidSeq++).toString(36)}`;
}

/** migration: give every shape a uid, preserving existing ones (same array when nothing is missing). */
export function ensureShapeUids(shapes: PackShape[]): PackShape[] {
  return shapes.every((s) => s.uid) ? shapes : shapes.map((s) => (s.uid ? s : { ...s, uid: newShapeUid() }));
}

export interface PaintCell { ix: number; iy: number; sub?: [boolean, boolean, boolean, boolean]; }

/**
 * parsed geometry returned by `packView(toml)` for the canvas and thumbnails.
 * persistence stores the TOML document.
 */
export interface GamePack {
  id: string; name: string; year: number; version: 1;
  fieldLen: number; fieldWid: number;
  origin: "alwaysBlue" | "fieldCenter";
  symmetry: "rotational" | "mirror" | "none";
  fieldCenter?: [number, number];
  fieldImage?: FieldImage | null;
  /** optional [meta] image links and calibration, preserved by parse/emit round trips. */
  links?: PackLinks;
  shapes: PackShape[];
  paint?: { cellM: number; cells: PaintCell[] };
  createdAt: number; updatedAt: number;
}

/** surveyed tag positions from an attached WPILib layout, in field metres. */
export interface PackTags {
  /** file the points came from, shown so a stale attachment is recognisable. */
  source: string;
  points: { id: number; x: number; y: number }[];
  /** the field size the layout states, for comparing against the pack's. */
  fieldLen: number;
  fieldWid: number;
}

export interface PackLinks {
  fieldImage?: string;
  /** [left, top, right, bottom] in image pixels. */
  fieldImageCorners?: [number, number, number, number];
}

export interface FieldImage {
  dataUrl: string;
  align: { p0: [number, number]; p1: [number, number] };
  opacity?: number;
  locked?: boolean;
}

/**
 * A stored pack. The TOML is the document; the backdrop is editor-only chrome
 * that assists tracing a field, and is not part of the pack.
 */
export interface PackDoc {
  id: string;
  toml: string;
  /** Autosaved text retains its spelling until the editing buffer is committed. */
  tomlDraft?: boolean;
  fieldImage?: FieldImage | null;
  createdAt: number;
  updatedAt: number;
  /** original builtin preset text. `hydrate` upgrades unchanged copies and
   *  preserves edited ones. Absent on locally authored packs. */
  presetSource?: string;
  /** surveyed points attached for checking the backdrop against. */
  tags?: PackTags | null;
}

/** maximum persisted field-image data URL length (8 MiB of text, roughly a 6 MiB image payload).
 * Both the editor and the workspace import enforce it. */
export const MAX_FIELD_IMAGE_DATA_URL_LENGTH = 8 * 1024 * 1024;

export { BUILTIN_FIELD_IMAGE_2026, BUILTIN_FIELD_IMAGES };

/**
 * accepted backdrop sources: a path the app serves, which covers the bundled
 * renders, or a data URL carrying the bytes. Both are same-origin, which
 * readImagePixels depends on.
 *
 * A web link is rejected. Backdrops are needed on competition networks with no
 * route to the internet, and the published tools reference a local file rather
 * than fetching one.
 */
export function fieldImageSourceIssue(value: unknown): string | null {
  if (typeof value !== "string" || !value.trim()) return "Field image must be a path or a data URL.";
  if (BUILTIN_FIELD_IMAGES.includes(value)) return null;
  if (value.startsWith("/")) return null;
  if (/^https?:\/\//i.test(value)) {
    return "A field image cannot be a web link: it would need the network at a competition. Save the picture, then use \"Choose image…\".";
  }
  if (!value.startsWith("data:")) return "Field image must be a path the app serves, or a data URL.";
  if (value.length > MAX_FIELD_IMAGE_DATA_URL_LENGTH) {
    return `Field image exceeds the ${MAX_FIELD_IMAGE_DATA_URL_LENGTH}-character data URL limit.`;
  }
  return null;
}

/**
 * the bundled field render for `year`, fit to the full field of a corner-origin
 * pack. A season with no render takes the 2026 one, for tracing a new game.
 */
export function defaultFieldImage(fieldLen: number, fieldWid: number, year = 2026): FieldImage {
  const { src, corners } = BUILTIN_FIELDS_BY_YEAR[year] ?? BUILTIN_FIELDS_BY_YEAR[2026];
  return {
    dataUrl: src,
    align: alignFromFieldCorners(corners, fieldLen, fieldWid),
    opacity: 0.6, locked: false,
  };
}

/**
 * the bundled render that faces this pack's way, or null. A corner origin has
 * the blue wall at low x, and takes the render as it is. A `fieldCenter` origin
 * fixes no axis direction, so the pack's alliance tags decide: with blue at
 * high x, WPILib's field center frame, it takes the turned render. Otherwise
 * the pack takes an image drawn in its own frame.
 */
export function bundledFieldImage(pack: FieldFrameSource, year = 2026): FieldImage | null {
  if (pack.origin !== "fieldCenter") return defaultFieldImage(pack.fieldLen, pack.fieldWid, year);
  if (blueEnd(pack) !== "high") return null;
  const { src, corners } = BUILTIN_CENTER_FIELDS_BY_YEAR[year] ?? BUILTIN_CENTER_FIELDS_BY_YEAR[2026];
  return {
    dataUrl: src,
    align: alignFromFieldCorners(corners, pack.fieldLen, pack.fieldWid, "fieldCenter"),
    opacity: 0.6, locked: false,
  };
}

const KEY = "tempo.packs.v3", FILE = "tempo-packs-v3.json";
/** pre-TOML storage, read once so a pack authored against it survives the migration. */
const LEGACY_KEY = "tempo.packs.v2", LEGACY_FILE = "tempo-packs-v2.json";
/** which pack the editors plan against. Persisted separately so choosing one sticks across reloads. */
const ACTIVE_KEY = "tempo.packs.active.v1", ACTIVE_FILE = "tempo-pack-active-v1.json";
/**
 * the default packs this storage has been given, by id. A default not listed
 * is added on load, which is how a pack added to the manifest reaches existing
 * storage; a listed one that is gone was deleted and stays deleted.
 */
const OFFERED_KEY = "tempo.packs.defaults.v1", OFFERED_FILE = "tempo-pack-defaults-v1.json";

/**
 * true when `packs` holds no copy of the default pack `preset`: no pack with
 * its id, which an edit or a rename keeps, and no pack whose TOML is the
 * default's as shipped.
 */
export function isDefaultPackMissing(packs: Record<string, PackDoc>, preset: PackDoc): boolean {
  return !Object.hasOwn(packs, preset.id) && !Object.values(packs).some((doc) => doc.toml === preset.toml);
}

/** a fresh stored copy of a default pack, tracking the text it shipped with. */
export const defaultPackCopy = (preset: PackDoc, now = Date.now()): PackDoc =>
  ({ ...structuredClone(preset), presetSource: preset.toml, createdAt: now, updatedAt: now });

/**
 * a pack with its defaults filled in. The core reads `fieldCenterM` only with
 * a corner origin; with a center origin the center is (0, 0) whatever the
 * key says (rust/core/src/field.rs), and every flip and mirror here pivots on
 * the same point.
 */
export function normalizePack(p: GamePack): GamePack {
  const origin = p.origin ?? "alwaysBlue";
  const fieldCenter: [number, number] = origin === "fieldCenter" ? [0, 0] : p.fieldCenter ?? [p.fieldLen / 2, p.fieldWid / 2];
  const fieldImage = p.fieldImage ? { opacity: 0.6, locked: false, ...p.fieldImage } : p.fieldImage;
  return { ...p, origin, fieldCenter, fieldImage };
}

/**
 * one stored pack from the pre-TOML shape model.
 *
 * the conversion is the same emitter the export button uses, so a migrated
 * pack is byte-identical to that pack's own export.
 */
export function packDocFromGamePack(p: GamePack): PackDoc {
  return {
    id: p.id,
    toml: emitPackToml(normalizePack(p)),
    fieldImage: p.fieldImage ?? null,
    createdAt: p.createdAt ?? Date.now(),
    updatedAt: p.updatedAt ?? Date.now(),
  };
}

/** true when a persisted record predates the TOML document. */
export function isLegacyPackRecord(value: unknown): value is GamePack {
  return !!value && typeof value === "object" && Array.isArray((value as GamePack).shapes) && typeof (value as PackDoc).toml !== "string";
}

interface PackState {
  packs: Record<string, PackDoc>;
  activePackId: string | null;
  hydrated: boolean;
  newPack: (name: string) => PackDoc;
  addPack: (doc: PackDoc) => PackDoc;
  /** import: a TOML document straight in, no shape model in between. */
  addPackToml: (toml: string) => PackDoc;
  renamePack: (id: string, name: string) => void;
  /** a new pack copied from `source` under `name`: its TOML, backdrop and tags, with no preset tracking. */
  duplicatePack: (source: PackDoc, name: string) => PackDoc;
  deletePack: (id: string) => void;
  setPackToml: (id: string, toml: string, draft?: boolean) => void;
  setFieldImage: (id: string, image: FieldImage | null) => void;
  setPackTags: (id: string, tags: PackTags | null) => void;
  setActivePack: (id: string | null) => void;
  /** TOML for the active pack, ready for PlannerService.loadPack. Null when no pack is active. */
  getActivePackToml: () => string | null;
  replaceAll: (packs: Record<string, PackDoc>) => void;
  /**
   * adds back each default in `defaults` that `isDefaultPackMissing` finds
   * missing, and makes the season's default active when no pack is. Returns the ids added.
   */
  restoreDefaults: (defaults: readonly PackDoc[]) => string[];
  hydrate: () => Promise<void>;
}

/** The artifact default activated when no persisted selection exists. */
export const DEFAULT_ACTIVE_PACK_ID = `preset-${DEFAULT_BUNDLED_PACK.id}`;

/** the active pack document, or null when none is set. */
export const selectActivePackDoc = (st: Pick<PackState, "packs" | "activePackId">): PackDoc | null =>
  st.activePackId ? st.packs[st.activePackId] ?? null : null;

/**
 * the active pack as geometry, or null when none is set or its TOML does not
 * parse. Callers that draw a field want this; callers that hand TOML to the
 * core want `getActivePackToml`.
 */
export const selectActivePack = (st: Pick<PackState, "packs" | "activePackId">): GamePack | null => {
  const doc = selectActivePackDoc(st);
  return doc ? packDocView(doc) : null;
};

/** the active pack's coordinate origin; a corner origin with no active pack. */
export const activePackOrigin = (): GamePack["origin"] => selectActivePack(usePackStore.getState())?.origin ?? "alwaysBlue";

// a stored doc is replaced rather than mutated, so one view per doc object
// stays correct and keeps the identity that canvas effects compare.
const docViews = new WeakMap<PackDoc, GamePack | null>();

/** the geometry view of one stored pack, id and backdrop carried over. */
export const packDocView = (doc: PackDoc): GamePack | null => {
  const cached = docViews.get(doc);
  if (cached !== undefined) return cached;
  const view = packView(doc.toml);
  const result = view ? { ...view, id: doc.id, fieldImage: doc.fieldImage ?? null, updatedAt: doc.updatedAt } : null;
  docViews.set(doc, result);
  return result;
};

export const usePackStore = create<PackState>((set, get) => {
  const persist = () => save(KEY, FILE, get().packs);
  const persistActive = () => save(ACTIVE_KEY, ACTIVE_FILE, get().activePackId);
  const touch = (id: string, patch: Partial<PackDoc>) => {
    if (!get().packs[id]) return;
    set((st) => ({ packs: { ...st.packs, [id]: { ...st.packs[id], ...patch, updatedAt: Date.now() } } }));
    persist();
  };
  return {
    packs: {},
    activePackId: null,
    hydrated: false,
    newPack: (name) => {
      const now = Date.now();
      // no backdrop: a new pack is an empty field. Tracing this season over
      // last season's render hides which shapes belong to the new field, so the
      // reference image is chosen per pack.
      const doc: PackDoc = { id: uid("pack"), toml: newPackToml(name), fieldImage: null, createdAt: now, updatedAt: now };
      set((st) => ({ packs: { ...st.packs, [doc.id]: doc } }));
      persist();
      return get().packs[doc.id];
    },
    addPack: (doc) => {
      set((st) => ({ packs: { ...st.packs, [doc.id]: doc } }));
      persist();
      return get().packs[doc.id];
    },
    addPackToml: (toml) => {
      const now = Date.now();
      // an imported pack gets its season's bundled render to check itself
      // against, when that season has one facing the pack's way. A `[meta] fieldImage` loads
      // only onto an empty backdrop, so a pack naming one starts without the render.
      const view = packView(toml);
      const fieldImage = view && !view.links?.fieldImage && BUILTIN_FIELDS_BY_YEAR[view.year]
        ? bundledFieldImage(view, view.year) : null;
      const doc: PackDoc = { id: uid("pack"), toml, fieldImage, createdAt: now, updatedAt: now };
      set((st) => ({ packs: { ...st.packs, [doc.id]: doc } }));
      persist();
      return get().packs[doc.id];
    },
    renamePack: (id, name) => {
      const doc = get().packs[id];
      if (!doc) return;
      touch(id, { toml: renameToml(doc.toml, name) });
    },
    duplicatePack: (source, name) => {
      const now = Date.now();
      const doc: PackDoc = {
        id: uid("pack"), toml: renameToml(source.toml, name), fieldImage: source.fieldImage ?? null,
        ...(source.tags ? { tags: source.tags } : {}), createdAt: now, updatedAt: now,
      };
      set((st) => ({ packs: { ...st.packs, [doc.id]: doc } }));
      persist();
      return get().packs[doc.id];
    },
    deletePack: (id) => {
      set((st) => {
        const packs = { ...st.packs };
        delete packs[id];
        return { packs, activePackId: st.activePackId === id ? null : st.activePackId };
      });
      persist();
      persistActive();
    },
    setPackToml: (id, toml, draft = false) => touch(id, { toml, tomlDraft: draft || undefined }),
    setFieldImage: (id, fieldImage) => touch(id, { fieldImage }),
    setPackTags: (id, tags) => touch(id, { tags }),
    setActivePack: (activePackId) => { set({ activePackId }); persistActive(); },
    // inches and the editor's own [meta] links are authoring conveniences the
    // core does not know; they are undone on the way out.
    getActivePackToml: () => {
      const toml = selectActivePackDoc(get())?.toml;
      return toml === undefined ? null : packTomlForCore(toml);
    },
    replaceAll: (packs) => {
      set((st) => ({ packs, activePackId: packs[st.activePackId ?? ""] ? st.activePackId : null }));
      persist();
    },
    restoreDefaults: (defaults) => {
      const packs = { ...get().packs };
      const added: string[] = [];
      const now = Date.now();
      for (const preset of defaults) {
        if (!isDefaultPackMissing(packs, preset)) continue;
        packs[preset.id] = defaultPackCopy(preset, now);
        added.push(preset.id);
      }
      if (added.length === 0) return added;
      // with no pack active, the season's default becomes the active one, as on a first start.
      const activate = get().activePackId === null && Object.hasOwn(packs, DEFAULT_ACTIVE_PACK_ID);
      set(activate ? { packs, activePackId: DEFAULT_ACTIVE_PACK_ID } : { packs });
      persist();
      if (activate) persistActive();
      return added;
    },
    hydrate: async () => {
      const stored = await loadPersisted<Record<string, PackDoc>>(KEY, FILE);
      if (stored !== null) {
        // upgrade unchanged builtin documents while preserving local edits.
        const { PRESETS, PRESET_DOCS } = await import("./presets");
        const packs = { ...stored };
        let refreshed = false;
        // storage from before the offered list records nothing, and a default
        // missing from it then was deleted only when nothing at all is stored.
        const offered = await loadPersisted<string[]>(OFFERED_KEY, OFFERED_FILE);
        const given = new Set(Array.isArray(offered) ? offered
          : Object.keys(stored).length === 0 ? PRESET_DOCS.map((doc) => doc.id) : []);
        for (const preset of PRESET_DOCS) {
          if (given.has(preset.id) || !isDefaultPackMissing(packs, preset)) continue;
          packs[preset.id] = defaultPackCopy(preset);
          refreshed = true;
        }
        for (const preset of PRESETS) {
          const doc = packs[preset.id];
          const shipped = PRESET_DOCS.find((doc) => doc.id === preset.id)!.toml;
          if (!doc || doc.toml === shipped) continue;
          // A difference from the stored preset text identifies local edits.
          if (doc.presetSource !== undefined && doc.toml !== doc.presetSource) continue;
          // without the original preset text, preserve a separate copy before upgrading.
          if (doc.presetSource === undefined) {
            const baseId = `${preset.id}-previous`;
            let keptId = baseId, suffix = 2;
            while (Object.hasOwn(packs, keptId)) keptId = `${baseId}-${suffix++}`;
            packs[keptId] = {
              ...doc, id: keptId,
              toml: renameToml(doc.toml, `${packDocName(doc)} (before update)`),
            };
          }
          packs[preset.id] = { ...doc, toml: shipped, presetSource: shipped, updatedAt: Date.now() };
          refreshed = true;
        }
        // legacy whole-image alignment ignores the render's surround and offsets
        // field geometry by about 3%. Source-tracked documents preserve local text
        // and image edits; adjusted alignment is preserved in every document.
        for (const preset of PRESETS) {
          const doc = packs[preset.id];
          if (doc?.presetSource !== undefined && doc.toml !== doc.presetSource) continue;
          const img = doc?.fieldImage, shipped = preset.fieldImage;
          if (!img || !shipped) continue;
          if (doc.presetSource !== undefined && img.dataUrl !== shipped.dataUrl) continue;
          const field = fieldBounds(preset.fieldLen, preset.fieldWid, preset.origin);
          const claimsWholeImage = img.align.p0[0] === field.minX && img.align.p0[1] === field.minY
            && Math.abs(img.align.p1[0] - field.maxX) < 1e-6 && Math.abs(img.align.p1[1] - field.maxY) < 1e-3;
          // a render with no surround is correctly aligned to its whole image.
          const shippedFillsImage = shipped.align.p0[0] === field.minX && shipped.align.p0[1] === field.minY;
          if (!claimsWholeImage || shippedFillsImage) continue;
          packs[preset.id] = { ...doc, fieldImage: { ...img, align: shipped.align }, updatedAt: Date.now() };
          refreshed = true;
        }
        set({ packs });
        if (refreshed || JSON.stringify(stored) !== JSON.stringify(get().packs)) persist();
        // written after the packs, in the same ordered queue, so a default is never recorded as offered before it is stored.
        if (!Array.isArray(offered) || PRESET_DOCS.some((doc) => !given.has(doc.id))) {
          save(OFFERED_KEY, OFFERED_FILE, [...new Set([...given, ...PRESET_DOCS.map((doc) => doc.id)])]);
        }
      } else {
        // Migrate stored shape models to TOML. If conversion fails, retain an
        // empty pack with its original name.
        const legacy = await loadPersisted<Record<string, GamePack>>(LEGACY_KEY, LEGACY_FILE);
        // imported here rather than at module scope: presets.ts parses its TOML
        // through parseToml, which needs this module initialized first.
        const { PRESETS, PRESET_DOCS } = await import("./presets");
        const hasLegacy = legacy !== null && Object.keys(legacy).length > 0;
        const source = hasLegacy
          ? Object.values(legacy)
          : PRESETS.map((p) => structuredClone(p));
        const docs: Record<string, PackDoc> = {};
        for (const p of source) {
          try {
            const doc = hasLegacy ? packDocFromGamePack(p) : structuredClone(PRESET_DOCS.find((doc) => doc.id === p.id)!);
            // remember what shipped, so a later correction can tell this copy
            // from one the owner has since edited.
            docs[p.id] = hasLegacy ? doc : { ...doc, presetSource: doc.toml };
          } catch {
            docs[p.id] = {
              id: p.id, toml: newPackToml(p.name ?? "Recovered pack"),
              fieldImage: p.fieldImage ?? null, createdAt: p.createdAt ?? Date.now(), updatedAt: Date.now(),
            };
          }
        }
        // a legacy store gets the defaults it lacks beside what it carried.
        if (hasLegacy) {
          for (const preset of PRESET_DOCS) if (isDefaultPackMissing(docs, preset)) docs[preset.id] = defaultPackCopy(preset);
        }
        set({ packs: docs });
        persist();
        save(OFFERED_KEY, OFFERED_FILE, PRESET_DOCS.map((doc) => doc.id));
      }
      // something must be active for the routed preview: the last saved choice,
      // else the default pack for WPILib 2026, else whatever pack exists.
      const saved = await loadPersisted<string | null>(ACTIVE_KEY, ACTIVE_FILE);
      const st = get();
      const current = saved && st.packs[saved] ? saved : st.activePackId;
      if (!current || !st.packs[current]) {
        set({ activePackId: st.packs[DEFAULT_ACTIVE_PACK_ID] ? DEFAULT_ACTIVE_PACK_ID : Object.keys(st.packs)[0] ?? null });
      } else if (current !== st.activePackId) {
        set({ activePackId: current });
      }
      set({ hydrated: true });
    },
  };
});

/** display name for a stored pack. */
export const packDocName = (doc: PackDoc): string => packName(doc.toml);
