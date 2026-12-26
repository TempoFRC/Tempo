import { readFileSync } from "node:fs";
import { resolve } from "node:path";
import { beforeAll, beforeEach, describe, expect, it } from "vitest";
import { wasmPackageDir } from "../../test/paths";
import {
  BUILTIN_FIELD_IMAGE_2026, DEFAULT_ACTIVE_PACK_ID, ensureShapeUids, fieldImageSourceIssue,
  newShapeUid, packDocFromGamePack, packDocName, selectActivePack, usePackStore, type GamePack, type PackShape,
} from "./packStore";
import { packName, packView } from "./packDoc";
import { PRESETS, PRESET_DOCS } from "./presets";

beforeEach(() => {
  localStorage.clear();
  usePackStore.setState(usePackStore.getInitialState(), true);
});

test("a new pack is TOML that parses, with the name it was given", () => {
  const doc = usePackStore.getState().newPack("My Field");
  expect(packDocName(doc)).toBe("My Field");
  const view = packView(doc.toml)!;
  expect(view.symmetry).toBe("rotational");
  expect(view.fieldLen).toBeCloseTo(16.541);
  expect(view.fieldWid).toBeCloseTo(8.0693);
  expect(view.shapes).toEqual([]);
  expect(usePackStore.getState().packs[doc.id]).toBeDefined();
  expect(JSON.parse(localStorage.getItem("tempo.packs.v3")!)[doc.id].toml).toContain('name = "My Field"');
});

test("a new pack starts with an empty field, not last season's backdrop", () => {
  // tracing a new season over the bundled 2026 render hides which shapes
  // belong to the new field and which are the picture.
  const doc = usePackStore.getState().newPack("My Field");
  expect(doc.fieldImage).toBeNull();
  expect(packView(doc.toml)!.shapes).toEqual([]);
});

test("the TOML is the document: editing it is the whole edit", () => {
  const doc = usePackStore.getState().newPack("Edit me");
  const next = `${doc.toml}\n[[obstacles]]\nid = "wall"\nshape = "rectangle"\nminM = [1.0, 1.0]\nmaxM = [2.0, 2.0]\nalliance = "blue"\n`;
  usePackStore.getState().setPackToml(doc.id, next);
  const stored = usePackStore.getState().packs[doc.id];
  expect(stored.toml).toBe(next);
  expect(packView(stored.toml)!.shapes.map((s) => s.id)).toContain("wall");
});

test("renaming edits [meta] name rather than a second copy of it", () => {
  const doc = usePackStore.getState().newPack("Before");
  usePackStore.getState().renamePack(doc.id, "After");
  const stored = usePackStore.getState().packs[doc.id];
  expect(packName(stored.toml)).toBe("After");
  expect(stored.toml).toContain('name = "After"');
  expect(stored.toml).not.toContain('name = "Before"');
});

test("the active pack hands its TOML straight to the planner", () => {
  const doc = usePackStore.getState().newPack("Active");
  usePackStore.getState().setActivePack(doc.id);
  expect(usePackStore.getState().getActivePackToml()).toBe(doc.toml);
  expect(selectActivePack(usePackStore.getState())!.id).toBe(doc.id);
});

test("the active pack survives a reload", async () => {
  const doc = usePackStore.getState().newPack("Mine");
  usePackStore.getState().setActivePack(doc.id);
  usePackStore.setState(usePackStore.getInitialState(), true);
  await usePackStore.getState().hydrate();
  expect(usePackStore.getState().activePackId).toBe(doc.id);
});

test("hydrate seeds the presets and activates the builtin when nothing is stored", async () => {
  await usePackStore.getState().hydrate();
  expect(Object.keys(usePackStore.getState().packs).length).toBe(PRESETS.length);
  expect(usePackStore.getState().activePackId).toBe(DEFAULT_ACTIVE_PACK_ID);
});

test("an explicitly empty pack registry does not restore legacy packs or presets", async () => {
  localStorage.setItem("tempo.packs.v3", "{}");
  localStorage.setItem("tempo.packs.v2", JSON.stringify({ old: PRESETS[0] }));
  await usePackStore.getState().hydrate();
  expect(usePackStore.getState().packs).toEqual({});
  expect(usePackStore.getState().activePackId).toBeNull();
  expect(localStorage.getItem("tempo.packs.v3")).toBe("{}");
});

test("a shape-model pack the emitter refuses survives as a named empty pack", async () => {
  const broken = {
    id: "pack-broken", name: "Broken Field", year: 2026, version: 1,
    fieldLen: 16.0, fieldWid: 8.0, origin: "alwaysBlue", symmetry: "diagonal",
    fieldCenter: [8, 4], shapes: [], createdAt: 5, updatedAt: 6,
  };
  localStorage.setItem("tempo.packs.v2", JSON.stringify({ [broken.id]: broken }));

  await usePackStore.getState().hydrate();

  const doc = usePackStore.getState().packs["pack-broken"];
  expect(doc).toBeDefined();
  expect(packDocName(doc)).toBe("Broken Field");
  expect(doc.createdAt).toBe(5);
  expect(packView(doc.toml)!.shapes).toEqual([]);
  // recovered, not converted: the unconvertible field dimensions are gone.
  expect(packView(doc.toml)!.fieldLen).toBeCloseTo(16.541);
});

test("hydrate migrates packs stored as a shape model, keeping their shapes", async () => {
  // the pre-TOML store: a pack authored against it survives the change of
  // document shape.
  const legacy: GamePack = {
    id: "pack-legacy", name: "Legacy Field", year: 2026, version: 1,
    fieldLen: 16.0, fieldWid: 8.0, origin: "alwaysBlue", symmetry: "rotational",
    fieldCenter: [8, 4],
    shapes: [{ id: "hub", bucket: "obstacle", alliance: "blue", geom: { kind: "rect", minM: [1, 1], maxM: [2, 2] } }],
    createdAt: 5, updatedAt: 6,
  };
  localStorage.setItem("tempo.packs.v2", JSON.stringify({ [legacy.id]: legacy }));

  await usePackStore.getState().hydrate();

  const doc = usePackStore.getState().packs["pack-legacy"];
  expect(doc).toBeDefined();
  expect(typeof doc.toml).toBe("string");
  expect(packDocName(doc)).toBe("Legacy Field");
  // round-trips: the migrated text parses back to the same shape.
  const view = packView(doc.toml)!;
  expect(view.shapes.map((s) => s.id)).toEqual(["hub"]);
  expect(view.fieldLen).toBeCloseTo(16.0);
});

test("packDocFromGamePack round-trips a shape model through the text", () => {
  const pack = PRESETS[0];
  const doc = packDocFromGamePack(structuredClone(pack));
  const view = packView(doc.toml)!;
  expect(view.shapes.length).toBe(pack.shapes.length);
  expect(view.symmetry).toBe(pack.symmetry);
});

test("importing stores the text that was pasted, byte for byte", () => {
  const toml = `[meta]\nname = "Pasted"\nyear = 2027\nversion = 1\n\n[field]\nlengthM = 10.0\nwidthM = 5.0\n`;
  const doc = usePackStore.getState().addPackToml(toml);
  expect(usePackStore.getState().packs[doc.id].toml).toBe(toml);
  expect(packDocName(doc)).toBe("Pasted");
});

test("deleting the active pack clears the activation", () => {
  const doc = usePackStore.getState().newPack("Doomed");
  usePackStore.getState().setActivePack(doc.id);
  usePackStore.getState().deletePack(doc.id);
  expect(usePackStore.getState().activePackId).toBeNull();
});

test("field image data URLs are bounded", () => {
  expect(fieldImageSourceIssue(BUILTIN_FIELD_IMAGE_2026)).toBeNull();
  expect(fieldImageSourceIssue("not-a-data-url")).toMatch(/data URL/);
  expect(fieldImageSourceIssue(`data:image/png;base64,${"a".repeat(9 * 1024 * 1024)}`)).toMatch(/limit/);
});

test("ensureShapeUids fills gaps and keeps existing identity", () => {
  const withUid: PackShape = { uid: "keep", id: "a", bucket: "obstacle", alliance: "blue", geom: { kind: "circle", centerM: [0, 0], radiusM: 1 } };
  const without: PackShape = { id: "b", bucket: "obstacle", alliance: "blue", geom: { kind: "circle", centerM: [0, 0], radiusM: 1 } };
  const out = ensureShapeUids([withUid, without]);
  expect(out[0].uid).toBe("keep");
  expect(out[1].uid).toBeTruthy();
  expect(newShapeUid()).not.toBe(newShapeUid());
});

describe("a corrected builtin pack reaches an install that already has the old one", () => {
  const OLD = '[meta]\nname = "REBUILT 2026"\nyear = 2026\nversion = 1\n\n[field]\nlengthM = 16.541\nwidthM = 8.0693\norigin = "alwaysBlue"\nsymmetry = "rotational"\n\n[[obstacles]]\nid = "trenchNear"\nshape = "rectangle"\nminM = [1.0, 1.0]\nmaxM = [2.0, 2.0]\n';

  const hydrateWith = async (doc: Record<string, unknown>) => {
    localStorage.setItem("tempo.packs.v3", JSON.stringify(doc));
    // every default already offered, so the store holds only the documents under test.
    localStorage.setItem("tempo.packs.defaults.v1", JSON.stringify(PRESET_DOCS.map((preset) => preset.id)));
    usePackStore.setState(usePackStore.getInitialState(), true);
    await usePackStore.getState().hydrate();
    return usePackStore.getState().packs["preset-rebuilt-2026"];
  };

  it("replaces a preset the owner never edited", async () => {
    // the shipped pack renamed its trenches. An install seeded before that
    // would otherwise plan against the old field forever.
    const got = await hydrateWith({
      "preset-rebuilt-2026": { id: "preset-rebuilt-2026", toml: OLD, fieldImage: null, createdAt: 1, updatedAt: 1 },
    });
    expect(got.toml).not.toContain("trenchNear");
    expect(got.toml).toContain("trenchRight");
    expect(got.presetSource).toBe(got.toml);

    // A copy stored before presetSource existed cannot prove it was unedited,
    // so the text it had is kept rather than thrown away.
    const kept = usePackStore.getState().packs["preset-rebuilt-2026-previous"];
    expect(kept.toml).toContain("trenchNear");
    expect(packDocName(kept)).toContain("before update");
  });

  it("leaves a preset the owner has edited exactly as it is", async () => {
    // presetSource records what shipped; a toml that has moved away from it is
    // the owner's work and is never overwritten.
    const mine = OLD.replace("REBUILT 2026", "My Field");
    const got = await hydrateWith({
      "preset-rebuilt-2026": {
        id: "preset-rebuilt-2026", toml: mine, presetSource: OLD,
        fieldImage: null, createdAt: 1, updatedAt: 2,
      },
    });
    expect(got.toml).toBe(mine);
  });

  it("adopts the current preset only when the saved source is unchanged", async () => {
    const doc = {
      id: DEFAULT_ACTIVE_PACK_ID, toml: OLD, presetSource: OLD,
      fieldImage: null, createdAt: 1, updatedAt: 2,
    };
    const got = await hydrateWith({ [doc.id]: doc });
    const shipped = PRESET_DOCS[0].toml;
    expect(got.toml).toBe(shipped);
    expect(got.presetSource).toBe(shipped);
    expect(got.createdAt).toBe(1);
    expect(Object.keys(usePackStore.getState().packs)).toEqual([doc.id]);
    const persisted = localStorage.getItem("tempo.packs.v3");
    usePackStore.setState(usePackStore.getInitialState(), true);
    await usePackStore.getState().hydrate();
    expect(localStorage.getItem("tempo.packs.v3")).toBe(persisted);
    expect(usePackStore.getState().packs[doc.id]).toEqual(got);
  });

  it("preserves every existing backup when an untracked preset needs another copy", async () => {
    const firstId = `${DEFAULT_ACTIVE_PACK_ID}-previous`;
    const secondId = `${firstId}-2`;
    const current = {
      id: DEFAULT_ACTIVE_PACK_ID, toml: OLD.replace("REBUILT 2026", "Custom current"),
      fieldImage: null, createdAt: 1, updatedAt: 2,
    };
    const first = { ...current, id: firstId, toml: OLD.replace("REBUILT 2026", "First backup") };
    const second = { ...current, id: secondId, toml: OLD.replace("REBUILT 2026", "Second backup") };
    await hydrateWith({ [current.id]: current, [firstId]: first, [secondId]: second });
    const packs = usePackStore.getState().packs;
    expect(packs[firstId]).toEqual(first);
    expect(packs[secondId]).toEqual(second);
    const keptId = `${firstId}-3`;
    expect(packs[keptId]).toEqual({
      ...current, id: keptId,
      toml: current.toml.replace("Custom current", "Custom current (before update)"),
    });
    expect(packs[current.id].toml).toBe(PRESET_DOCS[0].toml);
    expect(JSON.parse(localStorage.getItem("tempo.packs.v3")!)).toEqual(packs);
  });

  it.each([
    { p0: [-1, -1], p1: [18, 9] },
    { p0: [0, 0], p1: [16.541, 8.0693] },
  ])("preserves custom preset text, backdrop, tags, and activation with alignment %j", async (align) => {
    const doc = {
      id: DEFAULT_ACTIVE_PACK_ID,
      toml: OLD.replace("REBUILT 2026", "Custom saved field"),
      presetSource: OLD, createdAt: 1, updatedAt: 2,
      fieldImage: { dataUrl: "data:image/png;base64,custom", align, opacity: 0.25, locked: true },
      tags: { source: "survey.json", points: [{ id: 1, x: 2, y: 3 }], fieldLen: 16.541, fieldWid: 8.0693 },
    };
    localStorage.setItem("tempo.packs.active.v1", JSON.stringify(doc.id));
    await hydrateWith({ [doc.id]: doc });
    expect(usePackStore.getState().packs).toEqual({ [doc.id]: doc });
    expect(usePackStore.getState().activePackId).toBe(doc.id);
    expect(JSON.parse(localStorage.getItem("tempo.packs.v3")!)).toEqual({ [doc.id]: doc });
  });

  it("preserves a custom backdrop when the preset text is unchanged", async () => {
    const toml = PRESET_DOCS[0].toml;
    const doc = {
      id: DEFAULT_ACTIVE_PACK_ID, toml, presetSource: toml,
      createdAt: 1, updatedAt: 2,
      fieldImage: {
        dataUrl: "data:image/png;base64,custom",
        align: { p0: [0, 0], p1: [16.541, 8.0693] },
        opacity: 0.25, locked: true,
      },
    };
    await hydrateWith({ [doc.id]: doc });
    expect(usePackStore.getState().packs).toEqual({ [doc.id]: doc });
    expect(JSON.parse(localStorage.getItem("tempo.packs.v3")!)).toEqual({ [doc.id]: doc });
  });

  it("leaves a pack the owner authored alone", async () => {
    localStorage.setItem("tempo.packs.v3", JSON.stringify({
      "pack-mine": { id: "pack-mine", toml: OLD, fieldImage: null, createdAt: 1, updatedAt: 1 },
    }));
    usePackStore.setState(usePackStore.getInitialState(), true);
    await usePackStore.getState().hydrate();
    expect(usePackStore.getState().packs["pack-mine"].toml).toBe(OLD);
  });
});

describe("a pack written with quoted keys, literal strings and type", () => {
  let parseCore: (toml: string) => string;
  beforeAll(async () => {
    const generated = await import("@pkg/wasm.js");
    generated.initSync({ module: readFileSync(resolve(wasmPackageDir, "wasm_bg.wasm")) });
    parseCore = generated.parse_pack;
  });
  const AUTHORED = `[meta]\n"name" = 'Practice'\nyear = 2026\nversion = 1\n'fieldImage' = '/fields/practice.png'\n\n[field]\n"lengthIn" = 651.22\nwidthM = 8.069\norigin = 'alwaysBlue'\nsymmetry = "rotational"\n\n[[obstacles]]\n'id' = 'post'\ntype = 'circle'\n"centerIn" = [100, 100]\n'radiusIn' = 10\n`;

  it("keeps it loadable by the core through import, rename, duplicate and the copy for the robot", () => {
    const store = usePackStore.getState();
    const imported = store.addPackToml(AUTHORED);
    expect(packDocName(imported)).toBe("Practice");
    store.setActivePack(imported.id);
    const loads = (toml: string) => JSON.parse(parseCore(toml)).shapes.map((shape: { id: string }) => shape.id);
    expect(loads(usePackStore.getState().getActivePackToml()!)).toEqual(["post", "post"]);
    store.renamePack(imported.id, "Week 1");
    const renamed = usePackStore.getState().packs[imported.id];
    expect(packDocName(renamed)).toBe("Week 1");
    expect(renamed.toml.match(/name/g)).toHaveLength(1);
    expect(loads(usePackStore.getState().getActivePackToml()!)).toEqual(["post", "post"]);
    const copy = usePackStore.getState().duplicatePack(renamed, "Week 2");
    expect(packDocName(copy)).toBe("Week 2");
    expect(packView(copy.toml)?.shapes.map((shape) => shape.geom)).toEqual([{ kind: "circle", centerM: [2.54, 2.54], radiusM: 0.254 }]);
    usePackStore.getState().setActivePack(copy.id);
    expect(loads(usePackStore.getState().getActivePackToml()!)).toEqual(["post", "post"]);
  });
});
