import { quantizeDocument } from "../../units/documentPrecision";
import { beforeEach, describe, expect, it } from "vitest";
import { detachLandmarkLinks, usePoseStore, usesOfPose, nextPoseName, migrateNamedPose } from "./poseStore";
import { useProjectStore, type PathProject } from "../../workspace/projectStore";
import { useEditorStore } from "../paths/pathEditorStore";
import { generatePathCode } from "../../code/codegen";

const path = (id: string, name: string, waypoints: PathProject["waypoints"]): PathProject => ({
  id, name, createdAt: 0, updatedAt: 0, waypoints, fieldLen: 16.541, fieldWid: 8.069, maxV: 4, maxA: 3, maxC: 8,
} as PathProject);

beforeEach(() => {
  localStorage.clear();
  usePoseStore.setState({ poses: {}, hydrated: true });
  useEditorStore.setState(useEditorStore.getInitialState(), true);
  useProjectStore.setState({ paths: {}, autos: {}, hydrated: true });
});

describe("landmarks", () => {
  it("hydrate clears a waypoint's link to a landmark and keeps its coordinates and heading", async () => {
    localStorage.setItem("tempo.poses.v1", JSON.stringify({
      depot: { id: "depot", name: "Depot", kind: "waypoint", x: 1, y: 2, headingRad: 0.75, createdAt: 1, updatedAt: 1 },
      hub: { id: "hub", name: "Hub", kind: "landmark", x: 8, y: 4, createdAt: 2, updatedAt: 2 },
    }));
    const linked = path("p1", "Linked", [
      { id: "a", x: 1, y: 2, heading: { fixedRad: 0.75 }, poseId: "depot" },
      { id: "b", x: 8, y: 4, heading: { fixedRad: 1.2 }, poseId: "hub" },
    ]);
    const plain = path("p2", "Plain", [{ id: "c", x: 1, y: 2, heading: { fixedRad: 0 }, poseId: "depot" }]);
    useProjectStore.setState({ paths: { p1: linked, p2: plain } });
    usePoseStore.setState({ poses: {}, hydrated: false });
    await usePoseStore.getState().hydrate();
    const [start, end] = useProjectStore.getState().paths.p1.waypoints;
    expect(start.poseId).toBe("depot");
    expect(end).toMatchObject({ x: 8, y: 4, heading: { fixedRad: 1.2 }, poseId: null });
    expect(useProjectStore.getState().paths.p2).toBe(plain);
  });

  it("detachLandmarkLinks leaves paths without landmark links as they are", () => {
    const paths = { p1: path("p1", "Linked", [{ id: "a", x: 1, y: 2, heading: "any", poseId: "depot" }]) };
    expect(detachLandmarkLinks(paths, {})).toBe(paths);
    const poses = { hub: migrateNamedPose({ id: "hub", name: "Hub", kind: "landmark", x: 8, y: 4 }) };
    expect(detachLandmarkLinks(paths, poses).p1).toBe(paths.p1);
  });

  it("are saved points without a heading that heading edits leave alone", () => {
    const landmark = usePoseStore.getState().newLandmark("", { x: 8, y: 4 });
    expect(landmark).toMatchObject({ kind: "landmark", name: "Landmark 1", x: 8, y: 4 });
    expect("headingRad" in landmark).toBe(false);
    usePoseStore.getState().updatePose(landmark.id, { x: 9, headingRad: 1 });
    const stored = usePoseStore.getState().poses[landmark.id];
    expect(stored).toMatchObject({ kind: "landmark", x: 9, y: 4 });
    expect("headingRad" in stored).toBe(false);
  });

  it("hydrate keeps the heading of entries saved before landmarks existed", async () => {
    localStorage.setItem("tempo.poses.v1", JSON.stringify({
      depot: { id: "depot", name: "Depot", x: 1, y: 2, headingRad: 0.75, createdAt: 1, updatedAt: 1 },
      hub: { id: "hub", name: "Hub", kind: "landmark", x: 8, y: 4, createdAt: 2, updatedAt: 2 },
    }));
    usePoseStore.setState({ poses: {}, hydrated: false });
    await usePoseStore.getState().hydrate();
    expect(usePoseStore.getState().poses).toEqual({
      depot: { id: "depot", name: "Depot", kind: "waypoint", x: 1, y: 2, headingRad: 0.75, createdAt: 1, updatedAt: 1 },
      hub: { id: "hub", name: "Hub", kind: "landmark", x: 8, y: 4, createdAt: 2, updatedAt: 2 },
    });
  });

  it("migrateNamedPose drops a heading from a landmark and defaults a waypoint's to zero", () => {
    expect(migrateNamedPose({ id: "a", name: "A", kind: "landmark", x: 1, y: 2, headingRad: 3 }))
      .toEqual({ id: "a", name: "A", kind: "landmark", x: 1, y: 2, createdAt: 0, updatedAt: 0 });
    expect(migrateNamedPose({ id: "b", name: "B", x: 1, y: 2 }))
      .toEqual({ id: "b", name: "B", kind: "waypoint", x: 1, y: 2, headingRad: 0, createdAt: 0, updatedAt: 0 });
  });
});

describe("named poses", () => {
  it("dragging a linked waypoint updates every path and undoes the entire gesture together", () => {
    const pose = usePoseStore.getState().newPose("Depot", { x: 1, y: 1, headingRad: 0 });
    const a = path("a", "A", [{ x: 0, y: 0, heading: "any" },
      { x: 1, y: 1, heading: { fixedRad: 0 }, poseId: pose.id }]);
    const b = path("b", "B", [{ x: 1, y: 1, heading: "any", poseId: pose.id },
      { x: 1, y: 1, heading: { facePoint: { x: 7, y: 7 } }, poseId: pose.id }]);
    const c = path("c", "C", [{ x: 9, y: 9, heading: "any" }]);
    useProjectStore.getState().replaceAll({ a, b, c }, {});
    useEditorStore.getState().loadProject(a);
    const unchanged = useProjectStore.getState().paths.c;
    const editor = useEditorStore.getState();
    editor.beginGesture();
    editor.moveWaypoint(1, 3, 2);
    editor.moveWaypoint(1, 4, 5);
    editor.endGesture();
    expect(useEditorStore.getState().past).toHaveLength(1);
    expect(usePoseStore.getState().poses[pose.id]).toMatchObject({ x: 4, y: 5 });
    expect(useProjectStore.getState().paths.b.waypoints).toMatchObject([
      { x: 4, y: 5, heading: "any" }, { x: 4, y: 5, heading: { facePoint: { x: 7, y: 7 } } },
    ]);
    expect(useProjectStore.getState().paths.c).toBe(unchanged);
    for (const language of ["java", "python", "cpp"] as const) {
      expect(generatePathCode(useEditorStore.getState().currentProject()!, language)).toContain("4, 5");
    }
    editor.undo();
    expect(usePoseStore.getState().poses[pose.id]).toMatchObject({ x: 1, y: 1 });
    expect(useProjectStore.getState().paths.b.waypoints.every((w) => w.x === 1 && w.y === 1)).toBe(true);
    expect(useEditorStore.getState().waypoints[1]).toMatchObject({ x: 1, y: 1, poseId: pose.id });
    editor.redo();
    expect(usePoseStore.getState().poses[pose.id]).toMatchObject({ x: 4, y: 5 });
    expect(useProjectStore.getState().paths.b.waypoints.every((w) => w.x === 4 && w.y === 5)).toBe(true);
  });

  it("editing linked coordinates and rotation in source updates the registry and saved references", () => {
    const pose = usePoseStore.getState().newPose("Depot", { x: 1, y: 1, headingRad: 0 });
    const a = path("a", "A", [{ x: 0, y: 0, heading: "any" },
      { x: 1, y: 1, heading: { fixedRad: 0 }, poseId: pose.id }]);
    useProjectStore.getState().replaceAll({ a, b: { ...a, id: "b" } }, {});
    const editor = useEditorStore.getState();
    editor.loadProject(a);
    editor.replaceFromProject({ ...a, waypoints: [a.waypoints[0], { ...a.waypoints[1], x: 3, heading: { fixedRad: 1 } }] });
    expect(usePoseStore.getState().poses[pose.id]).toMatchObject({ x: 3, y: 1, headingRad: 1 });
    expect(useProjectStore.getState().paths.b.waypoints[1]).toMatchObject({ x: 3, heading: { fixedRad: 1 } });
    editor.undo();
    expect(usePoseStore.getState().poses[pose.id]).toMatchObject({ x: 1, headingRad: 0 });
    expect(useProjectStore.getState().paths.b.waypoints[1]).toMatchObject({ x: 1, heading: { fixedRad: 0 } });
  });

  it("nudge moves a shared link once, while pasted and unlinked waypoints move independently", () => {
    const pose = usePoseStore.getState().newPose("Depot", { x: 1, y: 1, headingRad: 0 });
    const w = { x: 1, y: 1, heading: "any" as const, poseId: pose.id };
    useEditorStore.setState({ waypoints: [{ ...w }, { ...w }], selected: 0, multi: [1] });
    const editor = useEditorStore.getState();
    editor.nudgeSelection(1, 0);
    expect(usePoseStore.getState().poses[pose.id].x).toBe(2);
    expect(useEditorStore.getState().waypoints.map((w) => w.x)).toEqual([2, 2]);
    editor.copySelection();
    editor.pasteClipboard();
    expect(useEditorStore.getState().waypoints.slice(2).every((w) => !w.poseId)).toBe(true);
    editor.updateWaypoint(0, { poseId: null });
    editor.moveWaypoint(0, 9, 8);
    expect(usePoseStore.getState().poses[pose.id].x).toBe(2);
    expect(useEditorStore.getState().waypoints[1]).toMatchObject({ x: 2, y: 1, poseId: pose.id });
  });
  it("crossing links without heading provenance retain their stored heading intent", () => {
    const pose = usePoseStore.getState().newPose("Bump center", { x: 4, y: 2, headingRad: 1.2 });
    const waypoints: PathProject["waypoints"] = [{ x: 1, y: 2, heading: "any" }, {
      x: 9, y: 2, heading: "any", crossings: [
        { terrainId: "bump", allowanceM: 0, target: { xM: 4, yM: 2, poseId: pose.id } },
        { terrainId: "bump", allowanceM: 0, target: { xM: 4, yM: 2, poseId: pose.id, headingRad: 0.4 } },
      ],
    }];
    useProjectStore.getState().replaceAll({ a: path("a", "A", waypoints) }, {});
    useEditorStore.setState({ waypoints });
    usePoseStore.getState().updatePose(pose.id, { x: 4.5, y: 3, headingRad: 2.7 });
    for (const points of [useProjectStore.getState().paths.a.waypoints, useEditorStore.getState().waypoints]) {
      expect(points[1].crossings?.map((c) => c.target)).toEqual([
        { xM: 4.5, yM: 3, poseId: pose.id }, { xM: 4.5, yM: 3, poseId: pose.id, headingRad: 0.4 },
      ]);
      expect(points[1]).toMatchObject({ x: 9, y: 2, heading: "any" });
    }
    expect(usesOfPose(useProjectStore.getState().paths, pose.id)).toEqual([{ id: "a", name: "A", count: 2 }]);
    usePoseStore.getState().deletePose(pose.id);
    for (const points of [useProjectStore.getState().paths.a.waypoints, useEditorStore.getState().waypoints]) {
      expect(points[1].crossings?.map((c) => c.target)).toEqual([
        { xM: 4.5, yM: 3, poseId: null }, { xM: 4.5, yM: 3, poseId: null, headingRad: 0.4 },
      ]);
    }
  });

  it("pose-heading targets follow live rotation while overrides and detached targets retain their headings", () => {
    const pose = usePoseStore.getState().newPose("Bump center", { x: 4, y: 2, headingRad: 1.2 });
    const waypoints: PathProject["waypoints"] = [{ x: 1, y: 2, heading: "any" }, {
      x: 9, y: 2, heading: "any", crossings: [
        { terrainId: "bump", allowanceM: 0, target: { xM: 4, yM: 2, poseId: pose.id, headingRad: 1.2, usePoseHeading: true } },
        { terrainId: "bump", allowanceM: 0, target: { xM: 4, yM: 2, poseId: pose.id, headingRad: 0, usePoseHeading: false } },
      ],
    }];
    useProjectStore.getState().replaceAll({ a: path("a", "A", waypoints) }, {});
    useEditorStore.setState({ waypoints });
    usePoseStore.getState().updatePose(pose.id, { x: 4.5, y: 3, headingRad: 2.7 });
    for (const points of [useProjectStore.getState().paths.a.waypoints, useEditorStore.getState().waypoints]) {
      expect(points[1].crossings?.map((c) => c.target)).toEqual([
        { xM: 4.5, yM: 3, poseId: pose.id, headingRad: 2.7, usePoseHeading: true },
        { xM: 4.5, yM: 3, poseId: pose.id, headingRad: 0, usePoseHeading: false },
      ]);
    }
    usePoseStore.getState().deletePose(pose.id);
    for (const points of [useProjectStore.getState().paths.a.waypoints, useEditorStore.getState().waypoints]) {
      expect(points[1].crossings?.map((c) => c.target)).toEqual([
        { xM: 4.5, yM: 3, poseId: null, headingRad: 2.7 },
        { xM: 4.5, yM: 3, poseId: null, headingRad: 0 },
      ]);
    }
  });

  it("an explicitly empty pose registry does not restore legacy linked waypoints", async () => {
    localStorage.setItem("tempo.poses.v1", "{}");
    localStorage.setItem("tempo.linked.v1", JSON.stringify({ old: { x: 3, y: 4 } }));
    await usePoseStore.getState().hydrate();
    expect(usePoseStore.getState().poses).toEqual({});
    expect(localStorage.getItem("tempo.poses.v1")).toBe("{}");
  });

  it("names new poses Waypoint N, skipping taken names", () => {
    const store = usePoseStore.getState();
    store.newPose("Waypoint 1");
    expect(nextPoseName(usePoseStore.getState().poses)).toBe("Waypoint 2");
    store.newPose("");
    expect(usePoseStore.getState().poses[Object.keys(usePoseStore.getState().poses)[1]].name).toBe("Waypoint 2");
  });

  it("moving a pose moves every saved waypoint set from it, in every path; the heading follows where it is fixed", () => {
    const pose = usePoseStore.getState().newPose("Depot", { x: 1, y: 1, headingRad: 0 });
    useProjectStore.getState().replaceAll({
      a: path("a", "A", [{ x: 1, y: 1, heading: { fixedRad: 0 }, poseId: pose.id }, { x: 3, y: 3, heading: "any" }]),
      b: path("b", "B", [{ x: 0, y: 0, heading: "any" }, { x: 1, y: 1, heading: "any", poseId: pose.id }]),
      c: path("c", "C", [{ x: 9, y: 9, heading: "any" }]),
    }, {});
    usePoseStore.getState().updatePose(pose.id, { x: 4, y: 5, headingRad: Math.PI / 2 });
    const paths = useProjectStore.getState().paths;
    expect(paths.a.waypoints[0]).toMatchObject(quantizeDocument({ x: 4, y: 5, heading: { fixedRad: Math.PI / 2 }, poseId: pose.id }));
    expect(paths.a.waypoints[1]).toMatchObject({ x: 3, y: 3 });
    expect(paths.b.waypoints[1]).toMatchObject({ x: 4, y: 5, heading: "any" });
    expect(paths.c.waypoints[0]).toMatchObject({ x: 9, y: 9 });
    expect(usesOfPose(paths, pose.id)).toEqual([{ id: "a", name: "A", count: 1 }, { id: "b", name: "B", count: 1 }]);
  });

  it("deleting a pose leaves its waypoints where they are, as custom points", () => {
    const pose = usePoseStore.getState().newPose("Depot", { x: 2, y: 2, headingRad: 0 });
    useProjectStore.getState().replaceAll({ a: path("a", "A", [{ x: 2, y: 2, heading: "any", poseId: pose.id }]) }, {});
    usePoseStore.getState().deletePose(pose.id);
    expect(usePoseStore.getState().poses[pose.id]).toBeUndefined();
    expect(useProjectStore.getState().paths.a.waypoints[0]).toMatchObject({ x: 2, y: 2, poseId: null });
  });

  it("a pre-pose project's linked waypoints become poses on hydrate", async () => {
    localStorage.setItem("tempo.linked.v1", JSON.stringify({ corner: { x: 3, y: 4 } }));
    useProjectStore.getState().replaceAll({
      a: path("a", "A", [{ x: 3, y: 4, heading: "any", linkedName: "corner" } as never, { x: 5, y: 5, heading: "any" }]),
    }, {});
    usePoseStore.setState({ poses: {}, hydrated: false });
    await usePoseStore.getState().hydrate();
    const poses = Object.values(usePoseStore.getState().poses);
    expect(poses).toHaveLength(1);
    expect(poses[0]).toMatchObject({ name: "corner", x: 3, y: 4, headingRad: 0 });
    const w = useProjectStore.getState().paths.a.waypoints[0] as { poseId?: string; linkedName?: string };
    expect(w.poseId).toBe(poses[0].id);
    expect(w.linkedName).toBeUndefined();
  });
});
