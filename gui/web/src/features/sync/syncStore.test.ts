import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { liveOn, liveScopeOf, migrateLiveV2, readBackFile, readBackOf, readBackOn, sameFileScope, useCodeSyncStore } from "./syncStore";
import type { CodeDestinations, Piece } from "../robotCode/destinations";
import { INSERTED_DESTINATIONS } from "../../test/destinations";

const KEY = "tempo.codeSync.v3";
const V2 = "tempo.codeSync.v2";

async function reloadStore() {
  vi.resetModules();
  return (await import("./syncStore")).useCodeSyncStore;
}

beforeEach(() => localStorage.clear());
afterEach(() => localStorage.clear());

describe("saved Live update", () => {
  it("keeps each file's switch, scope, last backup and read-back switch across reload", async () => {
    const store = await reloadStore();
    store.getState().put("autos", { enabled: true, scope: "autos scope", backupPath: "/backups/Autos.java" });
    store.getState().put("setup", { enabled: false, scope: "config scope", readBack: false });
    store.getState().put("poses", { enabled: false, scope: "s" });
    store.getState().setMaster(false);
    const reloaded = await reloadStore();
    expect(reloaded.getState().master).toBe(false);
    expect(reloaded.getState().live).toEqual({
      autos: { enabled: true, scope: "autos scope", backupPath: "/backups/Autos.java" },
      setup: { enabled: false, scope: "config scope", readBack: false },
      poses: { enabled: false, scope: "s" },
    });
  });

  it("pauses one file with a message and keeps the scope", async () => {
    const store = await reloadStore();
    store.getState().put("autos", { enabled: true, scope: "scope" });
    store.getState().put("poses", { enabled: true, scope: "scope" });
    store.getState().setPending({ autos: 5, poses: 5 });
    store.getState().pause("autos", "Live update off");
    expect(store.getState().live.autos).toEqual({ enabled: false, scope: "scope" });
    expect(store.getState().live.poses).toEqual({ enabled: true, scope: "scope" });
    expect(store.getState().pending).toEqual({ poses: 5 });
    expect(store.getState().status.autos).toEqual({ state: "idle", message: "Live update off" });
    expect(JSON.parse(localStorage.getItem(KEY)!).files.autos.enabled).toBe(false);
  });

  it("ignores malformed entries", async () => {
    localStorage.setItem(KEY, JSON.stringify({ version: 3, master: true,
      files: { autos: { enabled: "yes", scope: "s" }, poses: { enabled: true }, other: { enabled: true, scope: "s" } } }));
    expect((await reloadStore()).getState().live).toEqual({});
    localStorage.setItem(KEY, "not json");
    expect((await reloadStore()).getState().live).toEqual({});
  });

  it("writes a file only while the switch for every file and its own are on", () => {
    const live = { autos: { enabled: true, scope: "" }, poses: { enabled: false, scope: "" }, setup: { enabled: true, scope: "" } };
    expect(liveOn({ master: true, live }, "autos")).toBe(true);
    expect(liveOn({ master: false, live }, "autos")).toBe(false);
    expect(liveOn({ master: true, live }, "poses")).toBe(false);
    expect(liveOn({ master: true, live }, "setup")).toBe(true);
  });
});

describe("Live update saved per kind", () => {
  it("carries each kind's switch, scope, pause and backup to the files it wrote", async () => {
    localStorage.setItem(V2, JSON.stringify({
      autos: { enabled: true, scope: "autos scope", backupPath: "/backups/RobotContainer.java" },
      config: { enabled: false, scope: "config scope", paused: "scope" },
    }));
    const store = await reloadStore();
    expect(store.getState().master).toBe(true);
    expect(store.getState().live).toEqual({
      autos: { enabled: true, scope: "autos scope", backupPath: "/backups/RobotContainer.java" },
      poses: { enabled: true, scope: "autos scope", backupPath: "/backups/RobotContainer.java" },
      setup: { enabled: false, scope: "config scope", paused: "scope" },
    });
    // the kinds' entries stay where they were; the first change saves the per-file form.
    store.getState().put("poses", { enabled: false, scope: "autos scope" });
    expect(JSON.parse(localStorage.getItem(V2)!).autos.enabled).toBe(true);
    const saved = JSON.parse(localStorage.getItem(KEY)!);
    expect(saved).toMatchObject({ version: 3, master: true, files: { autos: { enabled: true }, poses: { enabled: false }, setup: { enabled: false } } });
    expect((await reloadStore()).getState().live.poses).toEqual({ enabled: false, scope: "autos scope" });
  });

  it("leaves every file off when no kind was on, and ignores a malformed kind", () => {
    expect(migrateLiveV2(null)).toEqual({ master: true, files: {} });
    expect(migrateLiveV2({ autos: { enabled: "on", scope: "s" }, config: { enabled: true, scope: "c" } })).toEqual({ master: true,
      files: { setup: { enabled: true, scope: "c" } } });
  });

  it("prefers the per-file form once it is saved", async () => {
    localStorage.setItem(V2, JSON.stringify({ autos: { enabled: true, scope: "s" } }));
    localStorage.setItem(KEY, JSON.stringify({ version: 3, master: false, files: { poses: { enabled: true, scope: "p" } } }));
    const store = await reloadStore();
    expect(store.getState().master).toBe(false);
    expect(store.getState().live).toEqual({ poses: { enabled: true, scope: "p" } });
  });
});

describe("read-back per file", () => {
  it("reports on the autos file, the poses file and the setup file, and not on the field copy", () => {
    expect(readBackOf("autos")).toBe("autos");
    expect(readBackOf("poses")).toBe("poses");
    expect(readBackOf("setup")).toBe("config");
    expect(readBackOf("deploy")).toBeNull();
    expect(readBackFile("autos")).toBe("autos");
    expect(readBackFile("poses")).toBe("poses");
    expect(readBackFile("config")).toBe("setup");
  });

  it("skips the setup with Read edits back off, and nothing else", () => {
    expect(readBackOn({ live: {} }, "config")).toBe(true);
    expect(readBackOn({ live: { setup: { enabled: true, scope: "", readBack: false } } }, "config")).toBe(false);
    // Read edits back belongs to the setup only.
    expect(readBackOn({ live: { autos: { enabled: true, scope: "", readBack: false } } }, "autos")).toBe(true);
    expect(readBackOn({ live: { autos: { enabled: false, scope: "" } } }, "autos")).toBe(true);
  });
});

describe("Live update scope", () => {
  const destinations: CodeDestinations = INSERTED_DESTINATIONS;
  /** the destinations with some pieces given another home, or none. */
  const moved = (homes: CodeDestinations["homes"], without: readonly Piece[] = []): CodeDestinations => {
    const next = { ...destinations.homes, ...homes };
    for (const piece of without) delete next[piece];
    return { ...destinations, homes: next };
  };
  const scopeOf = (value: CodeDestinations) => liveScopeOf("/robot", "java", value);

  it("ignores the order the homes were saved in and whether autos join the chooser", () => {
    const { setup, autos, poses } = destinations.homes;
    expect(scopeOf({ homes: { poses, autos, setup } })).toBe(scopeOf(destinations));
    expect(scopeOf({ ...destinations, chooser: false })).toBe(scopeOf(destinations));
  });

  it("changes with the folder, the language, or any piece's file or the way it is held there", () => {
    const scope = scopeOf(destinations);
    expect(liveScopeOf("/other", "java", destinations)).not.toBe(scope);
    expect(liveScopeOf("/robot", "python", destinations)).not.toBe(scope);
    for (const change of [
      moved({ setup: { path: "RobotSetup.java", kind: "file" } }), moved({ autos: { path: "Autos.java", kind: "block" } }),
      moved({ autos: { path: "RobotContainer.java", kind: "file" } }), moved({ poses: { path: "Poses.java", kind: "file" } }),
      moved({}, ["setup"]), moved({}, ["autos"]), moved({}, ["poses"]),
    ]) expect(scopeOf(change)).not.toBe(scope);
  });

  it("keeps a file's scope while only another piece's file changes", () => {
    const scope = scopeOf(destinations);
    const setup = { path: "RobotSetup.java", kind: "file" } as const, autos = { path: "Autos.java", kind: "block" } as const, poses = { path: "Poses.java", kind: "file" } as const;
    expect(sameFileScope("setup", scope, scopeOf(moved({ autos, poses })))).toBe(true);
    expect(sameFileScope("setup", scope, scopeOf(moved({}, ["autos", "poses"])))).toBe(true);
    expect(sameFileScope("setup", scope, scopeOf(moved({ setup })))).toBe(false);
    expect(sameFileScope("setup", scope, scopeOf(moved({ setup: { path: "TempoSetup.java", kind: "block" } })))).toBe(false);
    expect(sameFileScope("autos", scope, scopeOf(moved({ setup, poses })))).toBe(true);
    expect(sameFileScope("autos", scope, scopeOf(moved({ autos })))).toBe(false);
    expect(sameFileScope("autos", scope, scopeOf(moved({ autos: { path: "RobotContainer.java", kind: "file" } })))).toBe(false);
    expect(sameFileScope("autos", scope, scopeOf(moved({}, ["autos"])))).toBe(false);
    expect(sameFileScope("poses", scope, scopeOf(moved({ setup, autos })))).toBe(true);
    expect(sameFileScope("poses", scope, scopeOf(moved({ poses })))).toBe(false);
    expect(sameFileScope("poses", scope, scopeOf(moved({}, ["poses"])))).toBe(false);
    for (const id of ["autos", "poses", "setup"] as const) {
      expect(sameFileScope(id, scope, liveScopeOf("/other", "java", destinations))).toBe(false);
      expect(sameFileScope(id, scope, liveScopeOf("/robot", "python", destinations))).toBe(false);
    }
  });
});

describe("removing a file's Live update", () => {
  it("forgets its switch, its pending write and its status, and leaves the other files", () => {
    useCodeSyncStore.setState({
      live: { autos: { enabled: true, scope: "s" }, poses: { enabled: true, scope: "s" } },
      pending: { autos: 1, poses: 2 }, status: { autos: { state: "pending", message: "" }, poses: { state: "pending", message: "" } },
    });
    useCodeSyncStore.getState().remove("autos");
    const state = useCodeSyncStore.getState();
    expect(Object.keys(state.live)).toEqual(["poses"]);
    expect(Object.keys(state.pending)).toEqual(["poses"]);
    expect(Object.keys(state.status)).toEqual(["poses"]);
    expect(JSON.parse(localStorage.getItem(KEY)!).files).toEqual({ poses: { enabled: true, scope: "s" } });
  });
});
