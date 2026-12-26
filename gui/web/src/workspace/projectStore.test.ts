import { quantizeDocument } from "../units/documentPrecision";
import { beforeEach, vi } from "vitest";
import { followOtherTabs, migrateFolders, useProjectStore, type PathProject } from "./projectStore";
import { settleWorkspaceWrites } from "./persist";
import { useSettingsStore } from "../features/settings/settingsStore";

const reset = () => {
  localStorage.clear();
  useProjectStore.setState(useProjectStore.getInitialState(), true);
  useSettingsStore.setState(useSettingsStore.getInitialState(), true);
};
beforeEach(reset);

test("newPath snapshots settings defaults and persists", () => {
  useSettingsStore.getState().update({ fieldLen: 10, maxV: 9 });
  const p = useProjectStore.getState().newPath("My Path");
  expect(p.name).toBe("My Path");
  expect(p.fieldLen).toBe(10);
  expect(p.maxV).toBe(9);
  expect(p.resetOdometry).toBe(true);
  expect(p.waypoints).toEqual([]);
  expect(useProjectStore.getState().paths[p.id]).toBeDefined();
  expect(JSON.parse(localStorage.getItem("tempo.paths.v2")!)[p.id].name).toBe("My Path");
});

test("ensureWaypointIds gives a saved path's missing waypoint ids once, and keeps its updatedAt and thumbnail", () => {
  const thumb = { samples: [1, 2] };
  useProjectStore.setState({ paths: { p: {
    id: "p", name: "Bare", createdAt: 1, updatedAt: 2, fieldLen: 16.541, fieldWid: 8.069, maxV: 4, maxA: 3, maxC: 8, thumb,
    waypoints: [{ x: 1, y: 2, heading: "any" }, { id: "kept", x: 3, y: 2, heading: "any" }],
  } } });
  const store = useProjectStore.getState();
  const given = store.ensureWaypointIds("p")!;
  expect(given.waypoints[0].id).toMatch(/^wp-/);
  expect(given.waypoints[1].id).toBe("kept");
  expect(given).toMatchObject({ updatedAt: 2, thumb });
  expect(useProjectStore.getState().paths.p).toBe(given);
  expect(JSON.parse(localStorage.getItem("tempo.paths.v2")!).p.waypoints[0].id).toBe(given.waypoints[0].id);
  // a path with every id is returned as it is, and one that is not saved is not made.
  expect(store.ensureWaypointIds("p")).toBe(given);
  expect(store.ensureWaypointIds("missing")).toBeUndefined();
});

test("duplicatePath copies the route into the same folder under a free name", () => {
  const store = useProjectStore.getState();
  const p = store.newPath("Depot Run");
  store.updatePath(p.id, { waypoints: [{ x: 1, y: 2, heading: "any" }, { x: 3, y: 2, heading: "any" }],
    folder: "Practice", codeName: "depotRun", mirrorOf: "other" });
  const first = store.duplicatePath(p.id)!;
  const second = store.duplicatePath(p.id)!;
  expect([first.name, second.name]).toEqual(["Depot Run copy", "Depot Run copy 2"]);
  expect(first.id).not.toBe(p.id);
  expect(first).toMatchObject({ folder: "Practice", waypoints: useProjectStore.getState().paths[p.id].waypoints });
  expect(first.codeName).toBeUndefined();
  expect(first.mirrorOf).toBeUndefined();
  // the copy owns its waypoints; editing it leaves the original alone.
  expect(first.waypoints).not.toBe(useProjectStore.getState().paths[p.id].waypoints);
  expect(JSON.parse(localStorage.getItem("tempo.paths.v2")!)[first.id].name).toBe("Depot Run copy");
  expect(store.duplicatePath("missing")).toBeNull();
  // each copy lists right after the path it copies.
  expect(Object.keys(useProjectStore.getState().paths)).toEqual([p.id, second.id, first.id]);
});

test("duplicateAuto copies the steps under a free name without the code name", () => {
  const store = useProjectStore.getState();
  const a = store.newAuto("Two Piece");
  store.updateAuto(a.id, { codeName: "twoPiece", root: { kind: "group", id: "root", type: "sequence", children: [
    { kind: "wait", id: "w", seconds: 1 },
  ] } });
  const copy = store.duplicateAuto(a.id)!;
  const original = useProjectStore.getState().autos[a.id].root;
  expect(copy.name).toBe("Two Piece copy");
  // the same steps under new ids: connecting drives are looked up by step id across nested autos.
  expect(copy.root).toMatchObject({ kind: "group", type: "sequence", children: [{ kind: "wait", seconds: 1 }] });
  expect(copy.root.id).not.toBe(original.id);
  expect(copy.root.children[0].id).not.toBe("w");
  expect(original.children[0].id).toBe("w");
  expect(copy.codeName).toBeUndefined();
  expect(JSON.parse(localStorage.getItem("tempo.autos.v2")!)[copy.id].name).toBe("Two Piece copy");
  expect(store.duplicateAuto("missing")).toBeNull();
});

test("deleteProjects removes several paths or autos and saves once", () => {
  const store = useProjectStore.getState();
  const [a, b, c] = ["A", "B", "C"].map((name) => store.newPath(name));
  const auto = store.newAuto("Auto");
  const setItem = vi.spyOn(Storage.prototype, "setItem");
  store.deleteProjects("paths", [a.id, c.id]);
  expect(Object.keys(useProjectStore.getState().paths)).toEqual([b.id]);
  expect(setItem.mock.calls.filter(([key]) => key === "tempo.paths.v2")).toHaveLength(1);
  store.deleteProjects("autos", [auto.id]);
  expect(useProjectStore.getState().autos).toEqual({});
  setItem.mockRestore();
});

test("renamePath updates name and bumps updatedAt", () => {
  const p = useProjectStore.getState().newPath("A");
  const before = useProjectStore.getState().paths[p.id].updatedAt;
  useProjectStore.getState().renamePath(p.id, "B");
  const after = useProjectStore.getState().paths[p.id];
  expect(after.name).toBe("B");
  expect(after.updatedAt).toBeGreaterThanOrEqual(before);
});

test.each<Partial<PathProject>>([
  { waypoints: [{ x: 2, y: 3, heading: "any" }] },
  { fieldLen: 18 }, { fieldWid: 9 }, { maxV: 3 }, { maxA: 2 }, { maxC: 4 },
  { rotTargets: [] }, { constraintZones: [] }, { endVel: 1 }, { origin: "red" },
])("route edits invalidate the saved thumbnail: %o", (patch) => {
  const path = useProjectStore.getState().newPath("Route");
  useProjectStore.getState().updatePath(path.id, { thumb: { samples: [0, 1, 2, 0, 0] } });
  useProjectStore.getState().updatePath(path.id, patch);
  expect(useProjectStore.getState().paths[path.id].thumb).toBeNull();
  expect(JSON.parse(localStorage.getItem("tempo.paths.v2")!)[path.id].thumb).toBeNull();
});

test("a fresh thumbnail survives a route save and metadata-only edits", () => {
  const path = useProjectStore.getState().newPath("Route");
  const thumb = { samples: [0, 1, 2, 0, 0] };
  useProjectStore.getState().updatePath(path.id, { waypoints: [{ x: 1, y: 2, heading: "any" }], thumb });
  useProjectStore.getState().renamePath(path.id, "Renamed");
  useProjectStore.getState().updatePath(path.id, { lang: "python", resetOdometry: false });
  useProjectStore.getState().moveToFolder("paths", path.id, "Practice");
  expect(useProjectStore.getState().paths[path.id].thumb).toBe(thumb);
});

test("moving a linked pose clears only thumbnails that use that pose", () => {
  const path = useProjectStore.getState().newPath("Linked route");
  const other = useProjectStore.getState().newPath("Other route");
  const thumb = { samples: [0, 1, 2, 0, 0] };
  useProjectStore.getState().updatePath(path.id, { waypoints: [{ x: 1, y: 2, heading: "any", poseId: "shared" }], thumb });
  useProjectStore.getState().updatePath(other.id, { thumb });
  useProjectStore.getState().applyPose({ id: "shared", x: 4, y: 3, headingRad: 0 });
  expect(useProjectStore.getState().paths[path.id].thumb).toBeNull();
  expect(useProjectStore.getState().paths[other.id].thumb).toBe(thumb);
});

test("deletePath removes the definition while preserving dangling Setlist references", () => {
  const p = useProjectStore.getState().newPath("P");
  const a = useProjectStore.getState().newAuto("A");
  const root = { kind: "group" as const, id: "g", type: "sequence" as const,
    children: [{ kind: "composer" as const, id: "n1", composerId: p.id }] };
  useProjectStore.setState((s) => ({ autos: { ...s.autos, [a.id]: { ...s.autos[a.id], root } } }));
  useProjectStore.getState().deletePath(p.id);
  expect(useProjectStore.getState().paths[p.id]).toBeUndefined();
  const kids = (useProjectStore.getState().autos[a.id].root as any).children;
  expect(kids).toEqual([{ kind: "composer", id: "n1", composerId: p.id }]);
});

test("a new install starts empty: no sample paths or autos", async () => {
  await useProjectStore.getState().hydrate();
  const s = useProjectStore.getState();
  expect(Object.keys(s.paths)).toEqual([]);
  expect(Object.keys(s.autos)).toEqual([]);
  expect(s.hydrated).toBe(true);
});

test("hydrate restores persisted paths", async () => {
  localStorage.setItem("tempo.paths.v2", JSON.stringify({ x: { id: "x", name: "X", createdAt: 1, updatedAt: 1, waypoints: [], fieldLen: 16, fieldWid: 8, maxV: 4, maxA: 3, maxC: 8, thumb: null } }));
  localStorage.setItem("tempo.autos.v2", JSON.stringify({ y: { id: "y", name: "Y", createdAt: 1, updatedAt: 1, pathRefs: ["x"] } }));
  await useProjectStore.getState().hydrate();
  expect(Object.keys(useProjectStore.getState().paths)).toEqual(["x"]);
  expect(Object.keys(useProjectStore.getState().autos)).toEqual(["y"]);
});

test("hydrate clears ignored target depth and preserves automatic crossing bytes", async () => {
  const p = useProjectStore.getState().newPath("Crossing");
  const automatic = { terrainId: "bump", allowanceM: 0.123456789 };
  const target = { terrainId: "ramp", allowanceM: 0.0004, target: { xM: 4, yM: 2, headingRad: 0, poseId: "center", usePoseHeading: true } };
  localStorage.setItem("tempo.paths.v2", JSON.stringify({ [p.id]: { ...p, waypoints: [
    { x: 1, y: 2, heading: { fixedRad: 0 } }, { x: 7, y: 2, heading: "any", crossings: [automatic, target] },
  ] } }));
  await useProjectStore.getState().hydrate();
  expect(useProjectStore.getState().paths[p.id].waypoints[1].crossings).toEqual(quantizeDocument([automatic, { ...target, allowanceM: 0 }]));
});

test("corrupt JSON is discarded rather than crashing the load", async () => {
  localStorage.setItem("tempo.paths.v2", "{not json");
  await useProjectStore.getState().hydrate();
  expect(useProjectStore.getState().paths).toEqual({});
  expect(useProjectStore.getState().hydrated).toBe(true);
});

test("folder hydration retains empty folders, reconstructs older document membership, and drops a stored fsms list", async () => {
  const path = useProjectStore.getState().newPath("Route");
  useProjectStore.getState().updatePath(path.id, { folder: "Legacy paths" });
  localStorage.setItem("tempo.folders.v1", JSON.stringify({ paths: [], autos: ["Empty"], fsms: ["Cycles"] }));
  useProjectStore.setState(useProjectStore.getInitialState(), true);
  await useProjectStore.getState().hydrate();
  expect(useProjectStore.getState().folders).toEqual({ paths: ["Legacy paths"], autos: ["Empty"] });
});

test("folder migration accepts older registries and rejects malformed metadata without invoking accessors", () => {
  expect(migrateFolders({ paths: ["Practice"], autos: [] }, { autos: [{ folder: "Cycles" }] }))
    .toEqual({ paths: ["Practice"], autos: ["Cycles"] });
  expect(migrateFolders({ paths: ["Practice"], autos: [], fsms: ["Cycles", 4, "x".repeat(4097)] }))
    .toEqual({ paths: ["Practice"], autos: [] });
  expect(() => migrateFolders({ paths: {}, autos: [] })).toThrow("bounded array");
  expect(() => migrateFolders({ autos: ["x".repeat(4097)] })).toThrow("bounded");
  expect(() => migrateFolders({ autos: Array(1025).fill("Folder") })).toThrow("bounded");
  const names: string[] = [];
  Object.defineProperty(names, "0", { get() { throw new Error("Accessor was invoked"); } });
  expect(() => migrateFolders({ autos: names })).toThrow("bounded array");
  expect(migrateFolders({ paths: [], autos: [], fsms: names })).toEqual({ paths: [], autos: [] });
});

describe("two tabs of the browser build", () => {
  /** what another tab's save of `key` delivers to this one. */
  const otherTabSaved = (key: string, value: unknown) => {
    const newValue = JSON.stringify(value);
    localStorage.setItem(key, newValue);
    window.dispatchEvent(new StorageEvent("storage", { key, newValue, storageArea: localStorage }));
  };

  test("a delayed storage event cannot undo a newer local save", () => {
    const stop = followOtherTabs();
    try {
      const store = useProjectStore.getState();
      const { id } = store.newAuto("Original");
      const key = "tempo.autos.v2";
      const earlier = JSON.stringify({ [id]: { ...JSON.parse(localStorage.getItem(key)!)[id], name: "Other tab" } });
      localStorage.setItem(key, earlier);
      store.renameAuto(id, "Latest");
      window.dispatchEvent(new StorageEvent("storage", { key, newValue: earlier, storageArea: localStorage }));
      store.newAuto("Next");
      expect(JSON.parse(localStorage.getItem(key)!)[id].name).toBe("Latest");
    } finally {
      stop();
    }
  });

  test("a save between two queued events keeps the other tab's latest folders", () => {
    const stop = followOtherTabs();
    try {
      const key = "tempo.folders.v1";
      const earlier = JSON.stringify({ paths: ["A"], autos: [] });
      localStorage.setItem(key, earlier);
      localStorage.setItem(key, JSON.stringify({ paths: ["A", "B"], autos: [] }));
      window.dispatchEvent(new StorageEvent("storage", { key, newValue: earlier, storageArea: localStorage }));
      useProjectStore.getState().createFolder("paths", "C");
      expect(JSON.parse(localStorage.getItem(key)!).paths).toEqual(["A", "B", "C"]);
    } finally {
      stop();
    }
  });

  test("a path made in another tab survives a path made in this one", () => {
    const stop = followOtherTabs();
    const mine = useProjectStore.getState().newPath("Bravo");
    const theirs = { ...useProjectStore.getState().paths[mine.id], id: "alpha", name: "Alpha" };
    otherTabSaved("tempo.paths.v2", { ...JSON.parse(localStorage.getItem("tempo.paths.v2")!), alpha: theirs });
    const unchanged = useProjectStore.getState().paths[mine.id];
    useProjectStore.getState().newPath("Charlie");
    stop();
    const saved = Object.values(JSON.parse(localStorage.getItem("tempo.paths.v2")!) as Record<string, PathProject>).map((path) => path.name);
    expect(saved.sort()).toEqual(["Alpha", "Bravo", "Charlie"]);
    // a path the other tab saved unchanged keeps this tab's object.
    expect(useProjectStore.getState().paths[mine.id]).toBe(unchanged);
  });

  test("an auto and a folder made in another tab are kept, and nothing is followed once stopped", () => {
    const stop = followOtherTabs();
    const auto = useProjectStore.getState().newAuto("Mine");
    const theirs = { ...JSON.parse(localStorage.getItem("tempo.autos.v2")!)[auto.id], id: "theirs", name: "Theirs" };
    otherTabSaved("tempo.autos.v2", { ...JSON.parse(localStorage.getItem("tempo.autos.v2")!), theirs });
    otherTabSaved("tempo.folders.v1", { paths: ["Shared"], autos: [] });
    expect(Object.keys(useProjectStore.getState().autos).sort()).toEqual([auto.id, "theirs"].sort());
    expect(useProjectStore.getState().folders.paths).toEqual(["Shared"]);
    stop();
    otherTabSaved("tempo.autos.v2", {});
    expect(Object.keys(useProjectStore.getState().autos)).toHaveLength(2);
  });
});


test("desktop save stays pending until disk acknowledges it and a failed edit can retry", async () => {
  let rejectWrite: (error: Error) => void = () => {};
  let signal: () => void = () => {};
  const started = new Promise<void>((resolve) => { signal = resolve; });
  const invoke = vi.fn().mockImplementationOnce(() => new Promise<void>((_resolve, reject) => {
    rejectWrite = reject;
    signal();
  })).mockResolvedValue(undefined);
  vi.stubGlobal("__TAURI__", { core: { invoke } });
  try {
    const store = useProjectStore.getState();
    const path = store.newPath("Unsaved route");
    expect(useProjectStore.getState().saving.paths).toEqual({ pending: true });
    await started;
    rejectWrite(new Error("Disk full"));
    await settleWorkspaceWrites();
    expect(useProjectStore.getState().saving.paths).toEqual({ pending: false, error: "Disk full" });
    expect(useProjectStore.getState().paths[path.id].name).toBe("Unsaved route");
    store.retrySave("paths");
    await settleWorkspaceWrites();
    expect(useProjectStore.getState().saving.paths).toBeUndefined();
    expect(invoke).toHaveBeenCalledTimes(2);
  } finally { vi.unstubAllGlobals(); }
});

test("retry preserves local failed edits and does not overwrite another tab's later save", () => {
  const state = useProjectStore.getState();
  const path = state.newPath("Saved");
  const key = "tempo.paths.v2";
  const original = localStorage.getItem(key);
  const setItem = vi.spyOn(Storage.prototype, "setItem").mockImplementation(() => { throw new Error("Disk full"); });
  state.renamePath(path.id, "Unsaved locally");
  setItem.mockRestore();
  expect(localStorage.getItem(key)).toBe(original);
  const other = JSON.stringify({ [path.id]: { ...path, name: "Saved elsewhere" } });
  const stop = followOtherTabs();
  try {
    localStorage.setItem(key, other);
    window.dispatchEvent(new StorageEvent("storage", { storageArea: localStorage, key, newValue: other }));
    state.retrySave("paths");
    expect(localStorage.getItem(key)).toBe(other);
    expect(useProjectStore.getState().paths[path.id].name).toBe("Unsaved locally");
    expect(useProjectStore.getState().saving.paths).toMatchObject({ pending: false, error: expect.stringContaining("Another tab") });
  } finally { stop(); }
});
