import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { EMPTY_WORKSPACE_BINDINGS } from "./bindingsModel";
import { BINDINGS_STORAGE_KEY, loadBindings, persistBindings, useBindingsStore } from "./bindingsStore";
import { hydrateBindings } from "../../workspace/hydrateBindings";

beforeEach(() => {
  vi.restoreAllMocks();
  localStorage.clear();
  useBindingsStore.setState(useBindingsStore.getInitialState(), true);
});

afterEach(() => { delete (window as unknown as { __TAURI__?: unknown }).__TAURI__; });

function desktop(invoke: (command: string, args?: Record<string, unknown>) => Promise<unknown>): void {
  (window as unknown as { __TAURI__: unknown }).__TAURI__ = { core: { invoke } };
}

describe("bindings persistence", () => {
  it("distinguishes missing and explicitly empty registries", async () => {
    expect(await loadBindings()).toBeUndefined();
    await persistBindings(EMPTY_WORKSPACE_BINDINGS);
    expect(await loadBindings()).toEqual(EMPTY_WORKSPACE_BINDINGS);
  });

  it("persists and migrates extension quantities on the same grid as the store", async () => {
    for (let index = 1; index <= 32; index++) {
      const value = index * 0.123456789;
      const bindings = { ...EMPTY_WORKSPACE_BINDINGS, commands: [{ id: "intake", label: "Intake", name: "intake",
        effect: { kind: "set" as const, target: { inline: { frontM: value, backM: value, leftM: value, rightM: value } } },
        codeRefs: { java: "intake", python: "intake", cpp: "intake" }, driveOwnership: "none" as const }] };
      await persistBindings(bindings);
      const rounded = Number(value.toFixed(3));
      expect(await loadBindings()).toMatchObject({ commands: [{ effect: { target: { inline: {
        frontM: rounded, backM: rounded, leftM: rounded, rightM: rounded,
      } } } }] });
      for (const hydrate of [useBindingsStore.getState().hydrate, hydrateBindings]) {
        localStorage.setItem(BINDINGS_STORAGE_KEY, JSON.stringify(bindings));
        await hydrate();
        expect(await loadBindings()).toEqual(useBindingsStore.getState().bindings);
        const once = localStorage.getItem(BINDINGS_STORAGE_KEY);
        await hydrate();
        expect(localStorage.getItem(BINDINGS_STORAGE_KEY)).toBe(once);
      }
    }
  });

  it("surfaces corrupt persistence without substituting defaults", async () => {
    localStorage.setItem(BINDINGS_STORAGE_KEY, "{");
    await expect(loadBindings()).rejects.toThrow();
    await useBindingsStore.getState().hydrate();
    expect(useBindingsStore.getState().migrationError).not.toBeNull();
    expect(localStorage.getItem(BINDINGS_STORAGE_KEY)).toBe("{");
  });

  it("awaits storage failure and permits a later retry", async () => {
    vi.spyOn(Storage.prototype, "setItem").mockImplementationOnce(() => { throw new Error("quota"); });
    await expect(persistBindings(EMPTY_WORKSPACE_BINDINGS)).rejects.toThrow("quota");
    expect(localStorage.getItem(BINDINGS_STORAGE_KEY)).toBeNull();
    await persistBindings(EMPTY_WORKSPACE_BINDINGS);
    expect(await loadBindings()).toEqual(EMPTY_WORKSPACE_BINDINGS);
  });

  it("validates before publishing or persisting replacements", () => {
    const before = useBindingsStore.getState().bindings;
    expect(() => useBindingsStore.getState().replaceAll({ ...EMPTY_WORKSPACE_BINDINGS, version: 2 } as never)).toThrow();
    expect(useBindingsStore.getState().bindings).toBe(before);
    expect(localStorage.getItem(BINDINGS_STORAGE_KEY)).toBeNull();
  });

  it("does not let a mutating invalid updater alter the current state", () => {
    const before = useBindingsStore.getState().bindings;
    expect(() => useBindingsStore.getState().setBindings(bindings => {
      bindings.version = 2 as never;
      return bindings;
    })).toThrow();
    expect(useBindingsStore.getState().bindings).toBe(before);
    expect(before.version).toBe(1);
  });

  it("uses the browser copy for a missing desktop file, and throws for one that cannot be read", async () => {
    localStorage.setItem(BINDINGS_STORAGE_KEY, JSON.stringify(EMPTY_WORKSPACE_BINDINGS));
    desktop(async () => { throw "read bindings: No such file or directory (os error 2)"; });
    expect(await loadBindings()).toEqual(EMPTY_WORKSPACE_BINDINGS);
    desktop(async () => { throw "read bindings: Permission denied (os error 13)"; });
    await expect(loadBindings()).rejects.toBe("read bindings: Permission denied (os error 13)");
  });

  describe("a desktop file a write left empty or damaged", () => {
    const shoot = { id: "shoot", label: "Shoot", effect: { kind: "none" as const }, driveOwnership: "none" as const,
      codeRefs: { java: "shoot", python: "shoot", cpp: "Shoot" } };
    const saved = { ...EMPTY_WORKSPACE_BINDINGS, commands: [shoot] };
    const newer = { ...EMPTY_WORKSPACE_BINDINGS, commands: [shoot, { ...shoot, id: "intake", label: "Intake" }] };
    const FILE = "tempo-bindings-v1.json";

    /** the app data folder; a write in `cut` writes the first 40 characters and then fails, as a full disk does. */
    function folder(cut = new Set<string>()) {
      const files = new Map<string, string>();
      desktop(async (command, args) => {
        const path = args!.path as string;
        if (command === "read_file") {
          if (!files.has(path)) throw `read ${path}: No such file or directory (os error 2)`;
          return files.get(path);
        }
        if (cut.has(path)) { files.set(path, (args!.contents as string).slice(0, 40)); throw `write ${path}: No space left on device (os error 28)`; }
        files.set(path, args!.contents as string);
      });
      return files;
    }
    const damagedCopies = (files: Map<string, string>) => [...files].filter(([name]) => name.startsWith("tempo-bindings-v1.damaged-")).map(([, text]) => text);

    it("loads the last registry whose save finished, keeps the damaged text aside once and empties the file", async () => {
      const cut = new Set<string>();
      const files = folder(cut);
      await persistBindings(saved);
      // the browser copy is written only once the file write succeeds, so a failed save leaves it at the last one that finished.
      cut.add(FILE);
      await expect(persistBindings(newer)).rejects.toMatch(/No space left/);
      cut.clear();
      const torn = files.get(FILE)!;
      expect(() => JSON.parse(torn)).toThrow();
      expect(await loadBindings()).toEqual(saved);
      expect(damagedCopies(files)).toEqual([torn]);
      expect(files.get(FILE)).toBe("");
      // an emptied file reads as none, so the next start keeps no second copy.
      expect(await loadBindings()).toEqual(saved);
      expect(damagedCopies(files)).toHaveLength(1);
    });

    it("loads no registry rather than an older one when the browser could not keep the copy of the last save", async () => {
      const files = folder();
      await persistBindings(saved);
      const setItem = Storage.prototype.setItem;
      vi.spyOn(Storage.prototype, "setItem").mockImplementation(function (this: Storage, key: string, value: string) {
        if (key === BINDINGS_STORAGE_KEY) throw new DOMException("quota", "QuotaExceededError");
        setItem.call(this, key, value);
      });
      await persistBindings(newer);
      vi.restoreAllMocks();
      expect(localStorage.getItem(BINDINGS_STORAGE_KEY)).toBeNull();
      files.set(FILE, "\0".repeat(64));
      expect(await loadBindings()).toBeUndefined();
    });

    it("throws and leaves the file as it is when its damaged text cannot be kept aside", async () => {
      localStorage.setItem(BINDINGS_STORAGE_KEY, JSON.stringify(saved));
      const files = new Map([[FILE, "{\"version\":1,"]]);
      desktop(async (command, args) => {
        if (command === "read_file") return files.get(args!.path as string);
        throw `write ${String(args!.path)}: Permission denied (os error 13)`;
      });
      await expect(loadBindings()).rejects.toMatch(/Permission denied/);
      expect(files.get(FILE)).toBe("{\"version\":1,");
    });
  });

  it("does not publish the browser copy before desktop persistence completes", async () => {
    let finish!: () => void;
    desktop(() => new Promise<void>(resolve => { finish = resolve; }));
    const pending = persistBindings(EMPTY_WORKSPACE_BINDINGS);
    await vi.waitFor(() => expect(finish).toBeTypeOf("function"));
    expect(localStorage.getItem(BINDINGS_STORAGE_KEY)).toBeNull();
    finish();
    await pending;
    expect(JSON.parse(localStorage.getItem(BINDINGS_STORAGE_KEY)!)).toEqual(EMPTY_WORKSPACE_BINDINGS);
  });

  it("leaves browser recovery data intact if desktop persistence fails", async () => {
    desktop(async () => { throw new Error("disk full"); });
    await expect(persistBindings(EMPTY_WORKSPACE_BINDINGS)).rejects.toThrow("disk full");
    expect(localStorage.getItem(BINDINGS_STORAGE_KEY)).toBeNull();
  });
});
