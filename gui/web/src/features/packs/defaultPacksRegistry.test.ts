import { beforeEach, expect, test } from "vitest";

// the manifest's rows are seeded, offered to existing storage and restored from
// the registry with no other change.
const { usePackStore, packDocName } = await import("./packStore");
const { PRESET_DOCS } = await import("./presets");
const { missingDefaultPacks, restoreDefaultPacks } = await import("./defaultPacks");

const OFFERED = "tempo.packs.defaults.v1";
const ALL = ["preset-rebuilt-2026", "preset-reefscape-2025", "preset-crescendo-2024",
  "preset-rebuilt-2026-center", "preset-reefscape-2025-center", "preset-crescendo-2024-center"];
const reload = async () => {
  usePackStore.setState(usePackStore.getInitialState(), true);
  await usePackStore.getState().hydrate();
  return usePackStore.getState().packs;
};

beforeEach(() => {
  localStorage.clear();
  usePackStore.setState(usePackStore.getInitialState(), true);
});

test("every registered pack is a default", () => {
  expect(PRESET_DOCS.map((doc) => doc.id)).toEqual(ALL);
  expect(PRESET_DOCS.map(packDocName)).toEqual(["REBUILT 2026", "REEFSCAPE 2025", "CRESCENDO 2024",
    "REBUILT 2026 (field center)", "REEFSCAPE 2025 (field center)", "CRESCENDO 2024 (field center)"]);
});

test("a fresh install seeds every default", async () => {
  const packs = await reload();
  expect(Object.keys(packs)).toEqual(ALL);
  expect(JSON.parse(localStorage.getItem(OFFERED)!)).toEqual(ALL);
});

test("storage offered only the first default gets the others on load, once", async () => {
  const [rebuilt] = PRESET_DOCS;
  localStorage.setItem("tempo.packs.v3", JSON.stringify({ [rebuilt.id]: { ...rebuilt, presetSource: rebuilt.toml } }));
  localStorage.setItem(OFFERED, JSON.stringify([rebuilt.id]));
  const packs = await reload();
  expect(packs["preset-reefscape-2025"].toml).toBe(PRESET_DOCS[1].toml);
  expect(packs["preset-crescendo-2024"].toml).toBe(PRESET_DOCS[2].toml);
  usePackStore.getState().deletePack("preset-crescendo-2024");
  expect((await reload())["preset-crescendo-2024"]).toBeUndefined();
});

test("restore adds back each missing default and nothing else", async () => {
  await reload();
  const edited = `${PRESET_DOCS[0].toml}\n# edited\n`;
  usePackStore.getState().setPackToml("preset-rebuilt-2026", edited);
  usePackStore.getState().deletePack("preset-crescendo-2024");
  expect(missingDefaultPacks(usePackStore.getState().packs).map((doc) => doc.id)).toEqual(["preset-crescendo-2024"]);
  expect(restoreDefaultPacks()).toEqual(["preset-crescendo-2024"]);
  expect(usePackStore.getState().packs["preset-rebuilt-2026"].toml).toBe(edited);
  usePackStore.setState({ packs: {} });
  expect(restoreDefaultPacks()).toEqual(ALL);
});

test("restore makes the season's default active when no pack is, even when that default was already stored", async () => {
  await reload();
  usePackStore.getState().deletePack("preset-crescendo-2024");
  usePackStore.getState().setActivePack(null);
  expect(restoreDefaultPacks()).toEqual(["preset-crescendo-2024"]);
  expect(usePackStore.getState().activePackId).toBe("preset-rebuilt-2026");
});

test("a default whose render fills its image keeps its stored record across loads", async () => {
  await reload();
  const before = usePackStore.getState().packs["preset-reefscape-2025"];
  expect((await reload())["preset-reefscape-2025"]).toEqual(before);
});
