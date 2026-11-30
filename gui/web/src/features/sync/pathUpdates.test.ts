import { quantizeDocument } from "../../units/documentPrecision";
import { beforeEach, expect, it, vi } from "vitest";
import { persistChecked } from "../../workspace/persist";
import { useProjectStore, type PathProject } from "../../workspace/projectStore";
import { beginBindingsReplacement, endBindingsReplacement, enqueueBindingsPersistence } from "../bindings/bindingsStore";
import { useEditorStore } from "../paths/pathEditorStore";
import { usePoseStore } from "../poses/poseStore";
import { applyImportedPaths } from "./pathUpdates";

vi.mock("../../workspace/persist", async (importOriginal) => ({
  ...await importOriginal<typeof import("../../workspace/persist")>(),
  persistChecked: vi.fn(),
}));

const savedPath = (id: string): PathProject => ({
  id, name: id, codeName: id, createdAt: 100, updatedAt: 200, folder: "Routes", lang: "java",
  fieldLen: 16, fieldWid: 8, maxV: 4, maxA: 3, maxC: 8, origin: "blue", thumb: { samples: [1, 2] },
  waypoints: [
    { id: `${id}-start`, x: 1, y: 2, heading: { fixedRad: 0 }, poseId: "shared" },
    { id: `${id}-end`, x: 4, y: 3, heading: "any", poseId: "end", events: [{ id: "event", name: "Collect", phase: "after" }] },
  ],
  rotTargets: [{ id: "rotation", kind: "angle", segment: 1, at: 0.5, rad: 30 * (Math.PI / 180) }],
  constraintZones: [{ id: "zone", name: "Slow", startT: 0, endT: 1, maxVel: 2 }],
});

function imported(id = "route", x = 3): PathProject {
  const current = useProjectStore.getState().paths[id];
  return { ...current, waypoints: current.waypoints.map((point, index) => index === 0 ? { ...point, x } : point) };
}

function deferred() {
  let resolve!: () => void;
  let reject!: (error: Error) => void;
  const promise = new Promise<void>((accept, decline) => { resolve = accept; reject = decline; });
  return { promise, resolve, reject };
}

beforeEach(() => {
  localStorage.clear();
  vi.clearAllMocks();
  useProjectStore.setState(useProjectStore.getInitialState(), true);
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  usePoseStore.setState(usePoseStore.getInitialState(), true);
  useProjectStore.setState({ paths: { route: savedPath("route"), other: savedPath("other"), third: savedPath("third") } });
  usePoseStore.setState({ poses: {
    shared: { id: "shared", name: "Shared", kind: "waypoint", x: 1, y: 2, headingRad: 0, createdAt: 100, updatedAt: 200 },
    end: { id: "end", name: "End", kind: "waypoint", x: 4, y: 3, headingRad: 0, createdAt: 100, updatedAt: 200 },
  } });
  useEditorStore.getState().loadProject(useProjectStore.getState().paths.route);
  useEditorStore.getState().setScreen({ view: "path", id: "route" });
  useEditorStore.getState().setOpenPath("route");
  vi.mocked(persistChecked).mockImplementation(async (key, _file, value) => { localStorage.setItem(key, JSON.stringify(value)); });
});

it("publishes a batch only after durable storage and preserves unrelated paths and metadata", async () => {
  const persistence = deferred();
  vi.mocked(persistChecked).mockImplementationOnce(() => persistence.promise);
  const before = useProjectStore.getState().paths;
  const editorBefore = useEditorStore.getState();
  const operation = applyImportedPaths([
    { ...imported(), createdAt: 999, folder: "Other", lang: "cpp" }, imported("other", 5),
  ], () => true);
  expect(useProjectStore.getState().paths).toBe(before);
  expect(useEditorStore.getState()).toBe(editorBefore);
  await vi.waitFor(() => expect(persistChecked).toHaveBeenCalledOnce());
  persistence.resolve();
  await operation;
  const paths = useProjectStore.getState().paths;
  expect(persistChecked).toHaveBeenCalledOnce();
  expect(persistChecked).toHaveBeenCalledWith("tempo.paths.v2", "tempo-paths-v2.json", paths);
  expect(paths.route).toMatchObject({ createdAt: 100, folder: "Routes", lang: "java", thumb: null });
  expect(paths.route.updatedAt).toBeGreaterThan(200);
  expect(paths.other.waypoints[0].x).toBe(5);
  expect(paths.third).toBe(before.third);
  expect(useEditorStore.getState()).toMatchObject({ dirty: false, waypoints: paths.route.waypoints });
});

it("imports the open path as one undo step, preserves selections and clears stale playback", async () => {
  useEditorStore.getState().setPathName("Draft name");
  useEditorStore.setState({ selected: 1, multi: [0], selectedRot: "rotation", selectedZone: "zone",
    selectedHook: { index: 1, eventId: "event" }, playing: true, cursorT: 1, planStamp: "old",
    plan: { samples: new Float64Array(10), stride: 5, count: 2, duration: 1 } });
  const before = useEditorStore.getState();
  await applyImportedPaths([{ ...imported(), name: "Draft name", origin: "red", fieldLen: 17 }], () => true);
  const current = useEditorStore.getState();
  expect(current.past).toHaveLength(before.past.length + 1);
  expect(current.past[0]).toBe(before.past[0]);
  expect(current).toMatchObject({ selected: 1, multi: [0], selectedRot: "rotation", selectedZone: "zone",
    selectedHook: { index: 1, eventId: "event" }, playing: false, cursorT: 0, planStamp: null, plan: null, dirty: false });
  expect(current.planEpoch).toBe(before.planEpoch + 1);
  expect(current.currentProject()?.origin).toBe("red");
  current.undo();
  expect(useEditorStore.getState()).toMatchObject({ pathName: "Draft name", waypoints: before.waypoints, fieldLen: 16, dirty: true });
  expect(useEditorStore.getState().currentProject()?.origin).toBe("blue");
  useEditorStore.getState().redo();
  expect(useEditorStore.getState().waypoints[0].x).toBe(3);
  expect(useEditorStore.getState().currentProject()?.origin).toBe("red");
  expect(useEditorStore.getState().fieldLen).toBe(17);
});

it("retains selections by waypoint identity and clears references removed by the import", async () => {
  useEditorStore.setState({ selected: 1, multi: [0], selectedRot: "rotation", selectedZone: "zone", selectedHook: { index: 1, eventId: "event" } });
  const next = imported();
  await applyImportedPaths([{ ...next, waypoints: [next.waypoints[1]], rotTargets: [], constraintZones: [] }], () => true);
  expect(useEditorStore.getState()).toMatchObject({ selected: 0, multi: [], selectedRot: null, selectedZone: null,
    selectedHook: { index: 0, eventId: "event" } });
});

it("detaches changed shared positions and preserves unchanged links without moving other paths", async () => {
  const other = useProjectStore.getState().paths.other;
  const poses = usePoseStore.getState().poses;
  await applyImportedPaths([imported()], () => true);
  expect(useProjectStore.getState().paths.route.waypoints[0].poseId).toBeNull();
  expect(useProjectStore.getState().paths.route.waypoints[1].poseId).toBe("end");
  expect(useProjectStore.getState().paths.other).toBe(other);
  expect(usePoseStore.getState().poses).toBe(poses);
  usePoseStore.getState().updatePose("shared", { x: 7, headingRad: 0.5 });
  const otherAfterPoseMove = useProjectStore.getState().paths.other;
  const posesAfterMove = usePoseStore.getState().poses;
  useEditorStore.getState().undo();
  expect(useEditorStore.getState().waypoints[0]).toMatchObject({ x: 7, heading: { fixedRad: 0.5 }, poseId: "shared" });
  expect(useProjectStore.getState().paths.other).toBe(otherAfterPoseMove);
  expect(usePoseStore.getState().poses).toBe(posesAfterMove);
  useEditorStore.getState().redo();
  expect(useEditorStore.getState().waypoints[0]).toMatchObject({ x: 3, poseId: null });
  expect(useProjectStore.getState().paths.other).toBe(otherAfterPoseMove);
});

it("detaches changed linked headings and crossing targets but keeps links for limit-only changes", async () => {
  const path = useProjectStore.getState().paths.other;
  path.waypoints[0].crossings = [{ terrainId: "terrain", allowanceM: 0, target: { xM: 1, yM: 2, poseId: "shared", usePoseHeading: true, headingRad: 0 } }];
  const heading = { ...path, waypoints: [{ ...path.waypoints[0], heading: { fixedRad: 1 },
    crossings: [{ ...path.waypoints[0].crossings[0], target: { ...path.waypoints[0].crossings[0].target!, xM: 2 } }] }, path.waypoints[1]] };
  await applyImportedPaths([heading, { ...useProjectStore.getState().paths.third, maxV: 2 }], () => true);
  expect(useProjectStore.getState().paths.other.waypoints[0].poseId).toBeNull();
  expect(useProjectStore.getState().paths.other.waypoints[0].crossings?.[0].target).toEqual({ xM: 2, yM: 2, poseId: null, headingRad: 0 });
  expect(useProjectStore.getState().paths.third.waypoints[0].poseId).toBe("shared");
});

it("does not change memory or history when persistence fails", async () => {
  const before = useProjectStore.getState().paths;
  const editor = useEditorStore.getState();
  vi.mocked(persistChecked).mockRejectedValueOnce(new Error("Disk full"));
  await expect(applyImportedPaths([imported()], () => true)).rejects.toThrow("Disk full");
  expect(useProjectStore.getState().paths).toBe(before);
  expect(useEditorStore.getState()).toBe(editor);
  expect(persistChecked).toHaveBeenLastCalledWith("tempo.paths.v2", "tempo-paths-v2.json", before);
});

it("restores the latest saved paths after an interrupted write without clobbering the live draft", async () => {
  const persistence = deferred();
  vi.mocked(persistChecked).mockImplementationOnce(() => persistence.promise);
  let current = true;
  const operation = applyImportedPaths([imported()], () => current);
  await vi.waitFor(() => expect(persistChecked).toHaveBeenCalledOnce());
  useEditorStore.getState().setConstraints({ maxV: 2 });
  useProjectStore.getState().renamePath("other", "Renamed");
  current = false;
  const paths = useProjectStore.getState().paths;
  const editor = useEditorStore.getState();
  persistence.resolve();
  await expect(operation).rejects.toThrow("workspace changed");
  expect(useProjectStore.getState().paths).toBe(paths);
  expect(useEditorStore.getState()).toBe(editor);
  expect(persistChecked).toHaveBeenLastCalledWith("tempo.paths.v2", "tempo-paths-v2.json", paths);
});

it("refreshes a matching editor opened while persistence is pending", async () => {
  useEditorStore.getState().setScreen({ view: "home" });
  const persistence = deferred();
  vi.mocked(persistChecked).mockImplementationOnce(() => persistence.promise);
  const operation = applyImportedPaths([imported("other", 5)], () => true);
  await vi.waitFor(() => expect(persistChecked).toHaveBeenCalledOnce());
  useEditorStore.getState().loadProject(useProjectStore.getState().paths.other);
  useEditorStore.getState().setScreen({ view: "path", id: "other" });
  useEditorStore.getState().setOpenPath("other");
  persistence.resolve();
  await operation;
  expect(useEditorStore.getState()).toMatchObject({ pathId: "other", dirty: false });
  expect(useEditorStore.getState().waypoints[0].x).toBe(5);
});

it.each(["codeBlocked", "_gesture"] as const)("preserves an active %s edit across a pending write", async (flag) => {
  const persistence = deferred();
  vi.mocked(persistChecked).mockImplementationOnce(() => persistence.promise);
  const operation = applyImportedPaths([imported()], () => true);
  await vi.waitFor(() => expect(persistChecked).toHaveBeenCalledOnce());
  useEditorStore.setState({ [flag]: true });
  const editor = useEditorStore.getState();
  persistence.resolve();
  await expect(operation).rejects.toThrow("workspace changed");
  expect(useEditorStore.getState()).toBe(editor);
});

it("rejects stale or duplicate paths before writing", async () => {
  await expect(applyImportedPaths([imported()], () => false)).rejects.toThrow("workspace changed");
  await expect(applyImportedPaths([imported(), imported()], () => true)).rejects.toThrow("unique saved path");
  expect(persistChecked).not.toHaveBeenCalled();
});

it("persists a source-only path without replacing saved paths", async () => {
  const before = useProjectStore.getState().paths;
  await applyImportedPaths([{ ...imported(), id: "new-source", codeName: "newSource" }], () => true);
  expect(useProjectStore.getState().paths["new-source"].codeName).toBe("newSource");
  for (const [id, path] of Object.entries(before)) expect(useProjectStore.getState().paths[id]).toBe(path);
});

it("validates freshness even when the import contains no path changes", async () => {
  await expect(applyImportedPaths([], () => false)).rejects.toThrow("workspace changed");
  await expect(applyImportedPaths([], () => true)).resolves.toBeUndefined();
  expect(persistChecked).not.toHaveBeenCalled();
});

it("preserves a changed pose link even when its emitted coordinates remain identical", async () => {
  usePoseStore.setState((state) => ({ poses: { ...state.poses, coincident: { ...state.poses.shared, id: "coincident", name: "Coincident" } } }));
  const persistence = deferred();
  vi.mocked(persistChecked).mockImplementationOnce(() => persistence.promise);
  const paths = useProjectStore.getState().paths;
  const operation = applyImportedPaths([imported()], () => true);
  await vi.waitFor(() => expect(persistChecked).toHaveBeenCalledOnce());
  useEditorStore.getState().updateWaypoint(0, { poseId: "coincident" });
  const editor = useEditorStore.getState();
  expect(editor.waypoints[0]).toMatchObject({ x: 1, y: 2, heading: { fixedRad: 0 }, poseId: "coincident" });
  persistence.resolve();
  await expect(operation).rejects.toThrow("workspace changed");
  expect(useEditorStore.getState()).toBe(editor);
  expect(useProjectStore.getState().paths).toBe(paths);
  expect(persistChecked).toHaveBeenLastCalledWith("tempo.paths.v2", "tempo-paths-v2.json", paths);
});

it("allows selection, hover and playback changes while persistence is pending", async () => {
  const persistence = deferred();
  vi.mocked(persistChecked).mockImplementationOnce(() => persistence.promise);
  const operation = applyImportedPaths([imported()], () => true);
  await vi.waitFor(() => expect(persistChecked).toHaveBeenCalledOnce());
  useEditorStore.getState().select(1);
  useEditorStore.getState().setHover({ kind: "wp", index: 1 });
  useEditorStore.getState().setPlaying(true);
  useEditorStore.getState().setCursorT(0.5);
  persistence.resolve();
  await operation;
  expect(useEditorStore.getState()).toMatchObject({ selected: 1, dirty: false, playing: false, cursorT: 0 });
  expect(useEditorStore.getState().waypoints[0].x).toBe(3);
});

it("preserves edits to a path opened while its import is being persisted", async () => {
  const persistence = deferred();
  vi.mocked(persistChecked).mockImplementationOnce(() => persistence.promise);
  const operation = applyImportedPaths([imported("other", 5)], () => true);
  await vi.waitFor(() => expect(persistChecked).toHaveBeenCalledOnce());
  useEditorStore.getState().loadProject(useProjectStore.getState().paths.other);
  useEditorStore.getState().setScreen({ view: "path", id: "other" });
  useEditorStore.getState().setOpenPath("other");
  useEditorStore.getState().updateWaypoint(0, { poseId: null });
  const editor = useEditorStore.getState();
  persistence.resolve();
  await expect(operation).rejects.toThrow("workspace changed");
  expect(useEditorStore.getState()).toBe(editor);
});

it("keeps positional pose links when the imported heading is independent of the pose", async () => {
  const current = useProjectStore.getState().paths.route;
  await applyImportedPaths([{ ...current, waypoints: current.waypoints.map((point) => ({ ...point, heading: "any" })) }], () => true);
  expect(useProjectStore.getState().paths.route.waypoints.map((point) => point.poseId)).toEqual(["shared", "end"]);
});

it("finishes interrupted import recovery before a queued workspace replacement writes paths", async () => {
  const persistence = deferred();
  vi.mocked(persistChecked).mockImplementationOnce(() => persistence.promise);
  let current = true;
  const operation = applyImportedPaths([imported()], () => current);
  await vi.waitFor(() => expect(persistChecked).toHaveBeenCalledOnce());
  const replacementPaths = quantizeDocument({ replacement: savedPath("replacement") });
  current = false;
  beginBindingsReplacement();
  const replacement = enqueueBindingsPersistence(async () => {
    await persistChecked("tempo.paths.v2", "tempo-paths-v2.json", replacementPaths);
    useProjectStore.setState({ paths: replacementPaths });
  }).finally(endBindingsReplacement);
  persistence.resolve();
  await expect(operation).rejects.toThrow("workspace changed");
  await replacement;
  expect(useProjectStore.getState().paths).toEqual(quantizeDocument(replacementPaths));
  expect(JSON.parse(localStorage.getItem("tempo.paths.v2")!)).toEqual(quantizeDocument(replacementPaths));
  expect(persistChecked).toHaveBeenLastCalledWith("tempo.paths.v2", "tempo-paths-v2.json", replacementPaths);
});
