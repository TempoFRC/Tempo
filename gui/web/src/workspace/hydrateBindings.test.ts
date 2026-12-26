import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { BINDINGS_STORAGE_FILE, BINDINGS_STORAGE_KEY, persistBindings, useBindingsStore } from "../features/bindings/bindingsStore";
import { EMPTY_WORKSPACE_BINDINGS } from "../features/bindings/bindingsModel";
import { DEFAULT_ROBOT, useRobotStore } from "../features/robot/robotStore";
import { BINDINGS_JOURNAL_FILE, BINDINGS_JOURNAL_KEY, hydrateBindings } from "./hydrateBindings";
import { RecordAccessError, setAsideRecord, StoredRecordError } from "./persist";

/** the storage key and file older builds kept their state-machine documents under. */
const FSM_KEY = "tempo.fsms.v1";
const FSM_FILE = "tempo-fsms-v1.json";

function storedStateMachine() {
  return {
    version: 2, id: "auto", name: "Auto", semanticRevision: 0,
    sensors: [{ id: "ready", name: "Ready", predicate: "isReady" }],
    states: [{ id: "start", name: "Start", commandId: null, driving: null, terminal: false, timeout: null,
      transitions: [{ id: "t", guard: { kind: "sensor", sensorId: "ready" }, targetStateId: "start" }] }],
    machineInterrupts: [], composites: [], parallel: null, initialStateId: "start", alliance: "blue",
    preview: { gamePackId: null, pose: { xM: 0, yM: 0, headingRad: 0 }, timestepS: 0.02 },
  };
}

const shoot = {
  id: "shoot", label: "Shoot", effect: { kind: "none" as const }, driveOwnership: "none" as const,
  codeRefs: { java: "shootCommand", python: "shoot_command", cpp: "makeShootCommand" },
};
const storedSensor = {
  id: "legacy-sensor:ready", label: "Ready", codeRefs: { java: "isReady", python: "", cpp: "" },
  legacy: { documentId: "auto", sensorId: "ready", predicate: "isReady", unverified: true },
};
/** the sensor as the editor holds it once loaded: its blank code names spelled from its name. */
const loadedSensor = { ...storedSensor, codeRefs: { java: "isReady", python: "ready", cpp: "ready" } };

beforeEach(() => {
  vi.restoreAllMocks();
  localStorage.clear();
  useBindingsStore.setState(useBindingsStore.getInitialState(), true);
  useRobotStore.setState({ config: structuredClone(DEFAULT_ROBOT), hydrated: true });
});
afterEach(() => { delete (window as unknown as { __TAURI__?: unknown }).__TAURI__; });

describe("bindings hydration", () => {
  it("builds the registry from legacy robot commands once and publishes it", async () => {
    useRobotStore.setState({ config: { ...DEFAULT_ROBOT, commands: [shoot] } });
    await hydrateBindings();
    const bindings = useBindingsStore.getState();
    expect(bindings.migrationError).toBeNull();
    expect(bindings.bindings).toEqual({ version: 1, commands: [shoot], sensors: [] });
    expect(JSON.parse(localStorage.getItem(BINDINGS_STORAGE_KEY)!)).toEqual(bindings.bindings);
    expect(useRobotStore.getState().config.commands).toBeUndefined();
  });

  it("keeps an explicit empty command registry authoritative across reloads", async () => {
    useRobotStore.setState({ config: { ...DEFAULT_ROBOT, commands: [{ id: "old", name: "old", effect: { kind: "none" } }] } });
    localStorage.setItem(BINDINGS_STORAGE_KEY, JSON.stringify({ version: 1, commands: [], sensors: [] }));
    await hydrateBindings();
    expect(useBindingsStore.getState().bindings.commands).toEqual([]);
    expect(useRobotStore.getState().config.commands).toBeUndefined();
  });

  it("loads a stored registry with its sensors and skips an entry no sensor can be made of", async () => {
    const stored = JSON.stringify({ version: 1, commands: [shoot], sensors: [storedSensor, { id: "", label: 4 }] });
    localStorage.setItem(BINDINGS_STORAGE_KEY, stored);
    await hydrateBindings();
    expect(useBindingsStore.getState().migrationError).toBeNull();
    expect(useBindingsStore.getState().bindings).toEqual({ version: 1, commands: [shoot], sensors: [loadedSensor] });
    expect(localStorage.getItem(BINDINGS_STORAGE_KEY)).toBe(stored);
  });

  it("neither reads nor writes a stored state-machine collection, whatever it holds", async () => {
    for (const collection of [
      { auto: storedStateMachine() },
      { auto: { ...storedStateMachine(), version: 99 } },
      { auto: storedStateMachine(), invalid: { ...storedStateMachine(), id: "wrong-key" } },
      "not a collection",
    ]) {
      localStorage.clear();
      useBindingsStore.setState(useBindingsStore.getInitialState(), true);
      const raw = JSON.stringify(collection);
      localStorage.setItem(FSM_KEY, raw);
      const setItem = vi.spyOn(Storage.prototype, "setItem");
      const getItem = vi.spyOn(Storage.prototype, "getItem");
      await hydrateBindings();
      expect(getItem.mock.calls.filter(([key]) => key === FSM_KEY)).toEqual([]);
      expect(setItem.mock.calls.filter(([key]) => key === FSM_KEY)).toEqual([]);
      vi.restoreAllMocks();
      expect(useBindingsStore.getState().migrationError).toBeNull();
      expect(useBindingsStore.getState().bindings).toEqual(EMPTY_WORKSPACE_BINDINGS);
      expect(localStorage.getItem(FSM_KEY)).toBe(raw);
    }
  });

  it("does not open the desktop state-machine file", async () => {
    const files = new Map([[FSM_FILE, JSON.stringify({ auto: storedStateMachine() })]]);
    const touched: string[] = [];
    (window as unknown as { __TAURI__: unknown }).__TAURI__ = { core: { invoke: async (command: string, args: { path: string; contents?: string }) => {
      touched.push(args.path);
      if (command === "read_file") {
        if (!files.has(args.path)) throw "read: missing (os error 2)";
        return files.get(args.path);
      }
      files.set(args.path, args.contents!);
    } } };
    useRobotStore.setState({ config: { ...DEFAULT_ROBOT, commands: [shoot] } });
    await hydrateBindings();
    expect(useBindingsStore.getState().migrationError).toBeNull();
    expect(useBindingsStore.getState().bindings.commands).toEqual([shoot]);
    expect(touched).not.toContain(FSM_FILE);
    expect(JSON.parse(files.get(BINDINGS_STORAGE_FILE)!)).toEqual({ version: 1, commands: [shoot], sensors: [] });
  });

  it("recovers the bindings of an interrupted journal that also carries state machines", async () => {
    localStorage.setItem(BINDINGS_JOURNAL_KEY, JSON.stringify({
      version: 1,
      bindings: { version: 1, commands: [shoot], sensors: [storedSensor] },
      fsms: { auto: storedStateMachine(), broken: { version: 99 } },
    }));
    const setItem = vi.spyOn(Storage.prototype, "setItem");
    await hydrateBindings();
    expect(useBindingsStore.getState().migrationError).toBeNull();
    expect(useBindingsStore.getState().bindings).toEqual({ version: 1, commands: [shoot], sensors: [loadedSensor] });
    expect(JSON.parse(localStorage.getItem(BINDINGS_STORAGE_KEY)!)).toEqual({ version: 1, commands: [shoot], sensors: [storedSensor] });
    expect(localStorage.getItem(BINDINGS_JOURNAL_KEY)).toBe("null");
    expect(localStorage.getItem(FSM_KEY)).toBeNull();
    expect(setItem.mock.calls.map(([key]) => key)).not.toContain(FSM_KEY);
  });

  it("rejects an invalid pending journal before changing normal persistence", async () => {
    localStorage.setItem(BINDINGS_JOURNAL_KEY, JSON.stringify({ version: 99 }));
    await hydrateBindings();
    expect(useBindingsStore.getState().migrationError).toContain("journal");
    expect(localStorage.getItem(BINDINGS_STORAGE_KEY)).toBeNull();
    expect(JSON.parse(localStorage.getItem(BINDINGS_JOURNAL_KEY)!)).toEqual({ version: 99 });
  });

  it("keeps a replayable journal and publishes nothing if clearing the journal fails", async () => {
    const journal = { version: 1, bindings: { version: 1, commands: [shoot], sensors: [] }, fsms: {} };
    localStorage.setItem(BINDINGS_JOURNAL_KEY, JSON.stringify(journal));
    const originalSet = Storage.prototype.setItem;
    vi.spyOn(Storage.prototype, "setItem").mockImplementation(function (this: Storage, key, value) {
      if (key === BINDINGS_JOURNAL_KEY && value === "null") throw new Error("clear failed");
      originalSet.call(this, key, value);
    });
    await hydrateBindings();
    expect(useBindingsStore.getState().migrationError).toContain("clear failed");
    expect(useBindingsStore.getState().bindings).toEqual(EMPTY_WORKSPACE_BINDINGS);
    expect(JSON.parse(localStorage.getItem(BINDINGS_JOURNAL_KEY)!)).toEqual(journal);
    vi.restoreAllMocks();
    await hydrateBindings();
    expect(useBindingsStore.getState().migrationError).toBeNull();
    expect(useBindingsStore.getState().bindings.commands).toEqual([shoot]);
    expect(localStorage.getItem(BINDINGS_JOURNAL_KEY)).toBe("null");
  });

  it("finishes an ordinary registry write before recovering a journal", async () => {
    const files = new Map([[BINDINGS_JOURNAL_FILE, JSON.stringify({
      version: 1, bindings: { version: 1, commands: [shoot], sensors: [] }, fsms: {},
    })]]);
    const writes: string[] = [];
    let finishFirst!: () => void;
    let first = true;
    (window as unknown as { __TAURI__: unknown }).__TAURI__ = { core: { invoke: async (command: string, args: { path: string; contents?: string }) => {
      if (command === "read_file") {
        if (!files.has(args.path)) throw "read: missing (os error 2)";
        return files.get(args.path);
      }
      writes.push(args.path);
      if (first) {
        first = false;
        await new Promise<void>(resolve => { finishFirst = resolve; });
      }
      files.set(args.path, args.contents!);
    } } };
    const ordinary = persistBindings({ version: 1, commands: [], sensors: [] });
    await vi.waitFor(() => expect(finishFirst).toBeTypeOf("function"));
    const hydration = hydrateBindings();
    await new Promise((resolve) => setTimeout(resolve, 0));
    expect(writes).toEqual([BINDINGS_STORAGE_FILE]);
    finishFirst();
    await ordinary;
    await hydration;
    expect(writes).toEqual([BINDINGS_STORAGE_FILE, BINDINGS_STORAGE_FILE, BINDINGS_JOURNAL_FILE]);
    expect(files.get(BINDINGS_JOURNAL_FILE)).toBe("null");
    expect(useBindingsStore.getState().bindings.commands).toEqual([shoot]);
  });
});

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

describe("a bindings write the disk refuses at start", () => {
  const registry = { version: 1, commands: [shoot], sensors: [] };

  it("names the registry file without offering to set the team's commands aside, and starts on a retry", async () => {
    const files = new Map<string, string>();
    let full = true;
    desktopFiles(files, () => full ? BINDINGS_STORAGE_FILE : null);
    // a first start writes the registry it built from the robot's commands.
    useRobotStore.setState({ config: { ...DEFAULT_ROBOT, commands: [shoot] } });
    const failure = await hydrateBindings();
    expect(failure).toBeInstanceOf(RecordAccessError);
    expect(failure).toMatchObject({ file: BINDINGS_STORAGE_FILE, key: BINDINGS_STORAGE_KEY, message: expect.stringContaining("No space left on device") });
    expect(useBindingsStore.getState().migrationError).toContain("No space left on device");

    full = false;
    useBindingsStore.setState(useBindingsStore.getInitialState(), true);
    expect(await hydrateBindings()).toBeNull();
    expect(JSON.parse(files.get(BINDINGS_STORAGE_FILE)!)).toEqual(registry);
  });

  it("keeps an unfinished registry write in its journal when the registry cannot be written", async () => {
    const journal = JSON.stringify({ version: 1, bindings: registry, fsms: {} });
    const files = new Map([[BINDINGS_JOURNAL_FILE, journal]]);
    desktopFiles(files, () => BINDINGS_STORAGE_FILE);
    const failure = await hydrateBindings();
    expect(failure).toBeInstanceOf(RecordAccessError);
    expect(failure).toMatchObject({ file: BINDINGS_STORAGE_FILE });
    expect(files.get(BINDINGS_JOURNAL_FILE)).toBe(journal);
  });

  it("still names a journal it cannot read as one to set aside", async () => {
    desktopFiles(new Map([[BINDINGS_JOURNAL_FILE, JSON.stringify({ version: 99 })]]));
    const failure = await hydrateBindings();
    expect(failure).toBeInstanceOf(StoredRecordError);
    expect(failure).toMatchObject({ file: BINDINGS_JOURNAL_FILE });
  });
});

describe("a desktop bindings file a failed write left behind", () => {
  const registry = { version: 1, commands: [shoot], sensors: [] };
  it.each([["empty", ""], ["cut short", JSON.stringify(registry).slice(0, 40)], ["zero-filled", "\0".repeat(64)]])(
    "loads the commands from the recovery copy when the file is %s, on every start", async (_what, left) => {
      const files = new Map([[BINDINGS_STORAGE_FILE, left]]);
      localStorage.setItem(BINDINGS_STORAGE_KEY, JSON.stringify(registry));
      desktopFiles(files);
      for (let start = 0; start < 2; start++) {
        useBindingsStore.setState(useBindingsStore.getInitialState(), true);
        expect(await hydrateBindings()).toBeNull();
        expect(useBindingsStore.getState().migrationError).toBeNull();
        expect(useBindingsStore.getState().bindings.commands.map((command) => command.id)).toEqual(["shoot"]);
      }
    });

  it("keeps a cut-short file beside it under a damaged name before the record is written again", async () => {
    const cut = JSON.stringify(registry).slice(0, 40);
    const files = new Map([[BINDINGS_STORAGE_FILE, cut]]);
    desktopFiles(files);
    useRobotStore.setState({ config: { ...DEFAULT_ROBOT, commands: [shoot] } });
    expect(await hydrateBindings()).toBeNull();
    const damaged = [...files.keys()].filter((name) => /^tempo-bindings-v1\.damaged-\d+\.json$/.test(name));
    expect(damaged).toHaveLength(1);
    expect(files.get(damaged[0])).toBe(cut);
    expect(JSON.parse(files.get(BINDINGS_STORAGE_FILE)!)).toEqual(registry);
  });

  it("names a file it cannot use, and starts once that file is set aside, keeping both copies", async () => {
    const newer = JSON.stringify({ version: 99, commands: [] });
    const paths = JSON.stringify({ p: { id: "p" } });
    const files = new Map([[BINDINGS_STORAGE_FILE, newer], ["tempo-paths-v2.json", paths]]);
    localStorage.setItem(BINDINGS_STORAGE_KEY, JSON.stringify(registry));
    desktopFiles(files);
    const failure = await hydrateBindings();
    expect(failure).toMatchObject({ file: BINDINGS_STORAGE_FILE, key: BINDINGS_STORAGE_KEY });
    expect(files.get(BINDINGS_STORAGE_FILE)).toBe(newer);

    await setAsideRecord(failure!.key, failure!.file);
    useBindingsStore.setState(useBindingsStore.getInitialState(), true);
    expect(await hydrateBindings()).toBeNull();
    const kept = (kind: string) => [...files.entries()].filter(([name]) => name.startsWith(`tempo-bindings-v1.${kind}-`)).map(([, text]) => text);
    expect(kept("set-aside")).toEqual([newer]);
    expect(kept("browser-copy")).toEqual([JSON.stringify(registry)]);
    expect(files.get("tempo-paths-v2.json")).toBe(paths);
  });
});
