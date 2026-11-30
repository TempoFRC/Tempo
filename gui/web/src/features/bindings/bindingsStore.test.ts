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

  it("uses browser fallback only for a missing desktop file", async () => {
    localStorage.setItem(BINDINGS_STORAGE_KEY, JSON.stringify(EMPTY_WORKSPACE_BINDINGS));
    desktop(async () => { throw "read bindings: No such file or directory (os error 2)"; });
    expect(await loadBindings()).toEqual(EMPTY_WORKSPACE_BINDINGS);
    desktop(async () => { throw "read bindings: Permission denied (os error 13)"; });
    await expect(loadBindings()).rejects.toBe("read bindings: Permission denied (os error 13)");
  });

  it("does not replace an empty or corrupt desktop file with a stale browser registry", async () => {
    localStorage.setItem(BINDINGS_STORAGE_KEY, JSON.stringify(EMPTY_WORKSPACE_BINDINGS));
    desktop(async () => "");
    await expect(loadBindings()).rejects.toThrow();
    desktop(async () => "{");
    await expect(loadBindings()).rejects.toThrow();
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
