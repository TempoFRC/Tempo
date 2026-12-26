import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { useBindingsStore } from "../features/bindings/bindingsStore";
import { MAX_FIELD_IMAGE_DATA_URL_LENGTH, usePackStore } from "../features/packs/packStore";
import { DEFAULT_ROBOT, useRobotStore } from "../features/robot/robotStore";
import { useSettingsStore } from "../features/settings/settingsStore";
import { loadPersisted, RecordAccessError, save, setAsideRecord, StoredRecordError } from "./persist";
import { useProjectStore, type PathProject } from "./projectStore";
import {
  applyWorkspace, buildWorkspace, parseWorkspace, recoverWorkspaceImport, serializeWorkspace, WORKSPACE_JOURNAL_FILE, WORKSPACE_JOURNAL_KEY,
} from "./workspace";

/** the shell's read_file and write_file over an in-memory app data folder; `refused` names a file no write gets into. */
function desktopFiles(files: Map<string, string>, refused: () => string | null = () => null): void {
  (window as unknown as { __TAURI__: unknown }).__TAURI__ = { core: { invoke: async (command: string, args: { path: string; contents?: string }) => {
    if (command === "read_file") {
      if (!files.has(args.path)) throw `read ${args.path}: No such file or directory (os error 2)`;
      return files.get(args.path);
    }
    if (command === "write_file") {
      if (args.path === refused()) throw `write /data/${args.path}: No space left on device (os error 28)`;
      files.set(args.path, args.contents!);
      return undefined;
    }
    throw new Error(`unexpected command ${command}`);
  } } };
}

const path = (id: string, name: string): PathProject => ({
  id, name, createdAt: 0, updatedAt: 0, waypoints: [{ x: 1, y: 1, heading: { fixedRad: 0 } }, { x: 2, y: 2, heading: { fixedRad: 0 } }],
  fieldLen: 16.541, fieldWid: 8.069, maxV: 4.5, maxA: 3, maxC: 8.1, thumb: null,
});

function freshEditor(): void {
  useProjectStore.setState(useProjectStore.getInitialState(), true);
  usePackStore.setState({ packs: {}, activePackId: null });
  useBindingsStore.setState(useBindingsStore.getInitialState(), true);
  useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT), hydrated: true });
  useSettingsStore.setState(useSettingsStore.getInitialState(), true);
}

/** how a start of the app ends: bootstrap shows the load error when import recovery rejects. */
const start = () => recoverWorkspaceImport().then(() => "started", (error: unknown) => `load error: ${error instanceof Error ? error.message : String(error)}`);

beforeEach(() => { vi.restoreAllMocks(); localStorage.clear(); freshEditor(); });
afterEach(() => { delete (window as unknown as { __TAURI__?: unknown }).__TAURI__; });

describe("starting the desktop app after an import journal write did not finish", () => {
  it.each(["", "{\"version\":1,", "\0".repeat(64)])("starts when the journal file holds %j", async (left) => {
    desktopFiles(new Map([[WORKSPACE_JOURNAL_FILE, left]]));
    expect(await start()).toBe("started");
    expect(await start()).toBe("started");
  });

  it("finishes the import from the recovery copy when the journal file is cut short", async () => {
    useProjectStore.setState({ paths: { kept: path("kept", "From the import") } });
    const journal = JSON.stringify({ version: 1, bundle: buildWorkspace(0), activePackId: null });
    freshEditor();
    const files = new Map([[WORKSPACE_JOURNAL_FILE, journal.slice(0, 100)]]);
    localStorage.setItem(WORKSPACE_JOURNAL_KEY, journal);
    desktopFiles(files);
    expect(await start()).toBe("started");
    expect(Object.keys(JSON.parse(files.get("tempo-paths-v2.json")!))).toEqual(["kept"]);
    expect(files.get(WORKSPACE_JOURNAL_FILE)).toBe("null");
    expect([...files.keys()].some((name) => name.startsWith("tempo-workspace-import-v1.damaged-"))).toBe(true);
  });
});

describe("importing a workspace on desktop", () => {
  it("imports over a cut-short settings file and starts afterwards", async () => {
    const files = new Map([["tempo-settings-v2.json", "{\"team\":\"10"]]);
    desktopFiles(files);
    useProjectStore.setState({ paths: { p1: path("p1", "Out") } });
    const parsed = parseWorkspace(serializeWorkspace(0));
    if (!parsed.ok) throw new Error(parsed.error);
    freshEditor();
    await applyWorkspace(parsed.bundle);
    expect(useBindingsStore.getState().recoveryRequired).toBe(false);
    expect(JSON.parse(files.get(WORKSPACE_JOURNAL_FILE)!)).toBeNull();
    expect(JSON.parse(files.get("tempo-settings-v2.json")!)).toMatchObject({ maxV: useSettingsStore.getState().maxV });
    expect(await start()).toBe("started");
  });

  it("imports a workspace with a field image larger than the browser copy holds, and starts afterwards", async () => {
    // jsdom's storage quota is 5,000,000 code units for the origin; the webviews' are of the same order.
    const dataUrl = `data:image/png;base64,${"A".repeat(3_000_000)}`;
    expect(dataUrl.length).toBeLessThan(MAX_FIELD_IMAGE_DATA_URL_LENGTH);
    desktopFiles(new Map());
    const pack = usePackStore.getState().newPack("Practice field");
    usePackStore.getState().setFieldImage(pack.id, { dataUrl, align: { p0: [0, 0], p1: [1000, 500] }, opacity: 0.6, locked: false });
    const exported = serializeWorkspace(0);

    localStorage.clear();
    freshEditor();
    const files = new Map<string, string>();
    desktopFiles(files);
    const parsed = parseWorkspace(exported);
    if (!parsed.ok) throw new Error(parsed.error);
    await applyWorkspace(parsed.bundle);
    expect(useBindingsStore.getState().recoveryRequired).toBe(false);
    expect(JSON.parse(files.get("tempo-packs-v3.json")!)[pack.id].fieldImage.dataUrl).toBe(dataUrl);
    expect(files.get(WORKSPACE_JOURNAL_FILE)).toBe("null");
    for (let attempt = 0; attempt < 2; attempt++) {
      freshEditor();
      expect(await start()).toBe("started");
    }
  });
});

describe("saving on desktop when the browser copy does not fit", () => {
  it("writes the file and drops the older browser copy, so a later fallback cannot load it", async () => {
    const files = new Map<string, string>();
    desktopFiles(files);
    localStorage.setItem("tempo.packs.v3", JSON.stringify({ old: true }));
    const setItem = Storage.prototype.setItem;
    vi.spyOn(Storage.prototype, "setItem").mockImplementation(function (this: Storage, key: string, value: string) {
      if (key === "tempo.packs.v3") throw new DOMException("quota", "QuotaExceededError");
      setItem.call(this, key, value);
    });
    save("tempo.packs.v3", "tempo-packs-v3.json", { fresh: true });
    await vi.waitFor(() => expect(files.get("tempo-packs-v3.json")).toBe(JSON.stringify({ fresh: true })));
    expect(localStorage.getItem("tempo.packs.v3")).toBeNull();
    files.set("tempo-packs-v3.json", "");
    expect(await loadPersisted("tempo.packs.v3", "tempo-packs-v3.json")).toBeNull();
  });
});

describe("an import journal that cannot be completed", () => {
  it("names the journal file, and once it is discarded the app starts with paths and autos as saved", async () => {
    const paths = JSON.stringify({ p1: path("p1", "Saved before") });
    const journal = JSON.stringify({ version: 99 });
    const files = new Map([[WORKSPACE_JOURNAL_FILE, journal], ["tempo-paths-v2.json", paths]]);
    desktopFiles(files);
    const failure = await recoverWorkspaceImport().catch((error: unknown) => error);
    expect(failure).toBeInstanceOf(StoredRecordError);
    expect(failure).toMatchObject({ file: WORKSPACE_JOURNAL_FILE, key: WORKSPACE_JOURNAL_KEY });
    expect(await start()).toMatch(/journal version/);

    await setAsideRecord(WORKSPACE_JOURNAL_KEY, WORKSPACE_JOURNAL_FILE);
    expect(await start()).toBe("started");
    expect(files.get("tempo-paths-v2.json")).toBe(paths);
    expect([...files.entries()].filter(([name]) => name.startsWith("tempo-workspace-import-v1.set-aside-")).map(([, text]) => text)).toEqual([journal]);
  });

  it("is discarded in the browser too, keeping its copy under a set-aside key", async () => {
    const journal = JSON.stringify({ version: 99 });
    localStorage.setItem(WORKSPACE_JOURNAL_KEY, journal);
    expect(await start()).toMatch(/journal version/);
    await setAsideRecord(WORKSPACE_JOURNAL_KEY, WORKSPACE_JOURNAL_FILE);
    expect(await start()).toBe("started");
    expect(localStorage.getItem(`${WORKSPACE_JOURNAL_KEY}.set-aside`)).toBe(journal);
  });
});

describe("a record file a write left damaged", () => {
  it("is kept aside once, however often the app starts before the record is saved again", async () => {
    const cut = "{\"p1\":{\"id\":\"p1\",\"na";
    const files = new Map([["tempo-paths-v2.json", cut]]);
    const recovery = { p1: path("p1", "From the browser copy") };
    localStorage.setItem("tempo.paths.v2", JSON.stringify(recovery));
    desktopFiles(files);
    let now = 1_733_000_000_000;
    vi.spyOn(Date, "now").mockImplementation(() => now);
    const copies = () => [...files.keys()].filter((name) => name.startsWith("tempo-paths-v2.damaged-"));
    for (let launch = 0; launch < 3; launch++) {
      now += 60_000;
      expect(await loadPersisted("tempo.paths.v2", "tempo-paths-v2.json")).toEqual(recovery);
    }
    expect(copies()).toHaveLength(1);
    expect(files.get(copies()[0])).toBe(cut);
    // the damaged text is in its copy, and the file reads as no file until the record is saved.
    expect(files.get("tempo-paths-v2.json")).toBe("");
  });

  it("still loads the browser copy when the damaged file cannot be emptied", async () => {
    const files = new Map([["tempo-paths-v2.json", "{\"p1\":"]]);
    const recovery = { p1: path("p1", "From the browser copy") };
    localStorage.setItem("tempo.paths.v2", JSON.stringify(recovery));
    desktopFiles(files, () => "tempo-paths-v2.json");
    expect(await loadPersisted("tempo.paths.v2", "tempo-paths-v2.json")).toEqual(recovery);
    expect([...files.keys()].filter((name) => name.startsWith("tempo-paths-v2.damaged-"))).toHaveLength(1);
  });
});

describe("an import the workspace files stop partway", () => {
  /** an import journal as an interrupted import leaves it, holding one path. */
  function pendingImport(): string {
    useProjectStore.setState({ paths: { kept: path("kept", "From the import") } });
    const journal = JSON.stringify({ version: 1, bundle: buildWorkspace(0), activePackId: null });
    freshEditor();
    return journal;
  }

  it("names the file that could not be written, keeps the journal, and finishes on a retry once it can", async () => {
    const journal = pendingImport();
    const files = new Map([[WORKSPACE_JOURNAL_FILE, journal]]);
    let full = true;
    desktopFiles(files, () => full ? "tempo-robot-v3.json" : null);
    const failure = await recoverWorkspaceImport().catch((error: unknown) => error);
    // paths and autos are already the import's, so discarding the journal here would leave half an import.
    expect(Object.keys(JSON.parse(files.get("tempo-paths-v2.json")!))).toEqual(["kept"]);
    expect(failure).toBeInstanceOf(RecordAccessError);
    expect(failure).not.toBeInstanceOf(StoredRecordError);
    expect(failure).toMatchObject({ file: "tempo-robot-v3.json", key: "tempo.robot.v3", message: expect.stringContaining("No space left on device") });
    expect(JSON.parse(files.get(WORKSPACE_JOURNAL_FILE)!)).toMatchObject({ version: 1 });

    full = false;
    expect(await start()).toBe("started");
    expect(files.get(WORKSPACE_JOURNAL_FILE)).toBe("null");
    expect(files.has("tempo-robot-v3.json")).toBe(true);
    expect(files.has("tempo-poses-v1.json")).toBe(true);
  });

  it("names a settings file that is not a settings record", async () => {
    const files = new Map([[WORKSPACE_JOURNAL_FILE, pendingImport()], ["tempo-settings-v2.json", "[]"]]);
    desktopFiles(files);
    const failure = await recoverWorkspaceImport().catch((error: unknown) => error);
    expect(failure).toBeInstanceOf(RecordAccessError);
    expect(failure).toMatchObject({ file: "tempo-settings-v2.json", key: "tempo.settings.v2" });
    expect(JSON.parse(files.get(WORKSPACE_JOURNAL_FILE)!)).toMatchObject({ version: 1 });
  });

  it("names the journal when the write that clears it fails", async () => {
    const journal = pendingImport();
    const files = new Map([[WORKSPACE_JOURNAL_FILE, journal]]);
    let writes = 0;
    // the journal is written once before the sections and once, cleared, after them.
    desktopFiles(files, () => ++writes > 2 ? WORKSPACE_JOURNAL_FILE : null);
    const failure = await recoverWorkspaceImport().catch((error: unknown) => error);
    expect(failure).toBeInstanceOf(RecordAccessError);
    expect(failure).toMatchObject({ file: WORKSPACE_JOURNAL_FILE });
  });
});
