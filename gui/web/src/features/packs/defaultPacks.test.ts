import { beforeEach, expect, test, vi } from "vitest";
import { DEFAULT_ACTIVE_PACK_ID, defaultPackCopy, packDocName, usePackStore, type PackDoc } from "./packStore";
import { missingDefaultPacks, restoreDefaultPacks } from "./defaultPacks";
import { PRESET_DOCS } from "./presets";
import { renameToml } from "./packDoc";

const OFFERED = "tempo.packs.defaults.v1";
const reload = async () => {
  usePackStore.setState(usePackStore.getInitialState(), true);
  await usePackStore.getState().hydrate();
  return usePackStore.getState().packs;
};
const own = (id: string, toml: string): PackDoc => ({ id, toml, fieldImage: null, createdAt: 1, updatedAt: 1 });

beforeEach(() => {
  localStorage.clear();
  usePackStore.setState(usePackStore.getInitialState(), true);
});

test("an edited default keeps its edits and its id across reloads, with nothing added beside it", async () => {
  await reload();
  const [preset] = PRESET_DOCS;
  const edited = `${renameToml(preset.toml, "Practice field")}\n# measured 2026-11-20\n`;
  usePackStore.getState().setPackToml(preset.id, edited);
  const packs = await reload();
  expect(packs[preset.id].toml).toBe(edited);
  expect(Object.keys(packs).sort()).toEqual(PRESET_DOCS.map((doc) => doc.id).sort());
  expect(missingDefaultPacks(packs)).toEqual(PRESET_DOCS.filter((doc) => doc.id !== preset.id && !packs[doc.id]));
});

test("a deleted default stays deleted until Restore default packs adds it back as shipped", async () => {
  await reload();
  const preset = PRESET_DOCS.find((doc) => doc.id === DEFAULT_ACTIVE_PACK_ID)!;
  const ids = PRESET_DOCS.map((doc) => doc.id);
  for (const id of ids) usePackStore.getState().deletePack(id);
  expect((await reload())[preset.id]).toBeUndefined();
  expect(missingDefaultPacks(usePackStore.getState().packs).map((doc) => doc.id)).toEqual(ids);
  expect(usePackStore.getState().activePackId).toBeNull();
  expect(restoreDefaultPacks()).toEqual(ids);
  expect(usePackStore.getState().activePackId).toBe(DEFAULT_ACTIVE_PACK_ID);
  const restored = usePackStore.getState().packs[preset.id];
  expect(restored.toml).toBe(preset.toml);
  expect(restored.presetSource).toBe(preset.toml);
  expect(restored.fieldImage).toEqual(preset.fieldImage);
  expect(restoreDefaultPacks()).toEqual([]);
  expect((await reload())[preset.id].toml).toBe(preset.toml);
});

test("restore leaves every stored pack as it is", async () => {
  const [preset] = PRESET_DOCS;
  // an edited and renamed default, a pack of the user's own under the default's
  // name, and an untouched copy of a default stored under another id.
  const edited = { ...defaultPackCopy(preset, 5), toml: renameToml(preset.toml, "Practice field"), updatedAt: 6 };
  usePackStore.setState({ packs: { [preset.id]: edited } });
  expect(restoreDefaultPacks().includes(preset.id)).toBe(false);
  expect(usePackStore.getState().packs[preset.id]).toEqual(edited);

  const sameName = own("pack-mine", renameToml("[meta]\nname = \"x\"\nyear = 2026\nversion = 1\n\n[field]\nlengthM = 10\nwidthM = 5\n", packDocName(preset)));
  const copy = own("pack-copy", preset.toml);
  usePackStore.setState({ packs: { [sameName.id]: sameName } });
  expect(restoreDefaultPacks()).toContain(preset.id);
  expect(usePackStore.getState().packs[sameName.id]).toEqual(sameName);
  expect(packDocName(usePackStore.getState().packs[preset.id])).toBe(packDocName(preset));

  usePackStore.setState({ packs: { [copy.id]: copy } });
  expect(restoreDefaultPacks().includes(preset.id)).toBe(false);
  expect(usePackStore.getState().packs).toEqual(expect.objectContaining({ [copy.id]: copy }));
});

test("storage from the read-only bundled pack loads with its packs as they were and no duplicate", async () => {
  const [preset] = PRESET_DOCS;
  // the stored editable copy, edited, and the copy "Use this pack" stored for the bundled pack.
  const edited = { ...defaultPackCopy(preset, 1), toml: `${preset.toml}\n# edited\n` };
  const used = own("pack-used", preset.toml);
  const stored = { [edited.id]: edited, [used.id]: used,
    ...Object.fromEntries(PRESET_DOCS.slice(1).map((doc) => [doc.id, defaultPackCopy(doc, 1)])) };
  localStorage.setItem("tempo.packs.v3", JSON.stringify(stored));
  localStorage.setItem("tempo.packs.active.v1", JSON.stringify(`bundled:${preset.id.replace(/^preset-/, "")}`));
  const packs = await reload();
  expect(packs).toEqual(stored);
  expect(usePackStore.getState().activePackId).toBe(DEFAULT_ACTIVE_PACK_ID);
  expect(JSON.parse(localStorage.getItem(OFFERED)!)).toEqual(PRESET_DOCS.map((doc) => doc.id));
  // a default deleted after the migration stays deleted.
  usePackStore.getState().deletePack(edited.id);
  usePackStore.getState().deletePack(used.id);
  expect((await reload())[preset.id]).toBeUndefined();
});

test("storage from before the offered list gets a default it lacks, unless nothing at all is stored", async () => {
  const mine = own("pack-mine", "[meta]\nname = \"Mine\"\nyear = 2026\nversion = 1\n\n[field]\nlengthM = 10\nwidthM = 5\n");
  localStorage.setItem("tempo.packs.v3", JSON.stringify({ [mine.id]: mine }));
  expect(Object.keys(await reload()).sort()).toEqual([mine.id, ...PRESET_DOCS.map((doc) => doc.id)].sort());

  localStorage.clear();
  localStorage.setItem("tempo.packs.v3", "{}");
  expect(await reload()).toEqual({});
  expect(JSON.parse(localStorage.getItem(OFFERED)!)).toEqual(PRESET_DOCS.map((doc) => doc.id));
});

test("an edited default keeps its edits through a workspace export, import and reload", async () => {
  const { applyWorkspace, parseWorkspace, serializeWorkspace } = await import("../../workspace/workspace");
  await reload();
  const preset = PRESET_DOCS.find((doc) => doc.id === DEFAULT_ACTIVE_PACK_ID)!;
  const edited = `${preset.toml}\n# measured 2026-11-20\n`;
  usePackStore.getState().setPackToml(preset.id, edited);
  const parsed = parseWorkspace(serializeWorkspace(0));
  expect(parsed.ok).toBe(true);
  if (!parsed.ok) return;
  expect(parsed.bundle.packs[preset.id].presetSource).toBe(preset.toml);
  await applyWorkspace(parsed.bundle);
  const packs = await reload();
  expect(packs[preset.id].toml).toBe(edited);
  expect(Object.keys(packs).some((id) => id.endsWith("-previous"))).toBe(false);
});

test("the offered list is written after the packs it records", async () => {
  const order: string[] = [];
  const setItem = Storage.prototype.setItem;
  const spy = vi.spyOn(Storage.prototype, "setItem").mockImplementation(function (this: Storage, key: string, value: string) {
    order.push(key);
    setItem.call(this, key, value);
  });
  try {
    localStorage.setItem("tempo.packs.v3", JSON.stringify({ mine: own("mine", "[meta]\nname = \"Mine\"\nyear = 2026\nversion = 1\n\n[field]\nlengthM = 10\nwidthM = 5\n") }));
    order.length = 0;
    await reload();
  } finally { spy.mockRestore(); }
  expect(order.indexOf("tempo.packs.v3")).toBeGreaterThanOrEqual(0);
  expect(order.indexOf("tempo.packs.v3")).toBeLessThan(order.indexOf(OFFERED));
});
